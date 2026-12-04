// Fixed-point LDC1612 touch detector shared by V4 (G431) and V3 (F042).
//
// Detects nozzle-bed contact from the frequency slope break:
//   1. Estimates the per-tap noise/ripple floor from 2nd-difference jitter,
//      decaying 8/16-sample chord curvature, and linear prediction residual.
//   2. Tracks a lagged 16-sample approach slope against a 2-sample fast slope.
//   3. When the fast slope drops during a steady descent, freezes the
//      projected free-air line and integrates deficit (pred_anchor - center)
//      until it exceeds a noise-scaled margin set by Klipper's `threshold`.
//
// Caller contracts:
//   - End-of-travel deceleration also looks like a slope break; the host must
//     reject triggers inside the planned deceleration ramp.
//   - When `d->fault` latches, halt motion immediately (non-ENDSTOP_HIT
//     trsync trigger) rather than continuing to z_min.
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h>
#include "cartographer_touch.h"

// Window geometry (in LDC1612 conversions: ~1.65 ms on V4, ~1.46 ms on V3)
#define CARTO_TOUCH_FAST_SPAN           2      // 2-sample fast corner slope (~3 ms)
#define CARTO_TOUCH_SLOPE_LAG           4      // Lag before baseline window so contact doesn't dilute it
#define CARTO_TOUCH_SLOPE_SPAN          16     // Smooth approach slope span (~23-26 ms)
#define CARTO_TOUCH_WARMUP_SAMPLES      (4u + CARTO_TOUCH_SLOPE_SPAN + CARTO_TOUCH_SLOPE_LAG)
#define CARTO_TOUCH_STARTUP_SAMPLES     60u    // First ~90-100 ms use stricter gating while EMAs settle

// Arming, deficit, and confirmation tuning (all dimensionless ratios against live noise floor)
#define CARTO_TOUCH_ARM_GATE_STEADY     2      // Steady-state min SNR gate: slope > 2 * (noise / 8)
#define CARTO_TOUCH_ARM_GATE_STARTUP    5      // Stricter arming gate during startup accel/settle
#define CARTO_TOUCH_DEFICIT_SCALE       26     // Base deficit multiplier (need = noise * scale * thresh_scale / 1024)
#define CARTO_TOUCH_STARTUP_EXTRA_SCALE 24     // Extra deficit scale during startup (26+24 = 50)
#define CARTO_TOUCH_SLOPE_MARGIN_DIV    32     // Subtract noise/32 from frozen slope so tiny drift stays <= 0
#define CARTO_TOUCH_STARTUP_MARGIN_DIV  6      // Larger slope margin during unverified startup
#define CARTO_TOUCH_CONFIRM_HIGH_SNR    1      // Confirm samples (after arm tick) when slope >= 4 * noise
#define CARTO_TOUCH_CONFIRM_LOW_SNR     2      // Extra confirm sample when slope < 4 * noise
#define CARTO_TOUCH_CANCEL_NOISE_MULT   1      // Cancel candidate if deficit swings below -1 * noise
#define CARTO_TOUCH_CAND_MAX_AGE        112u   // Max candidate lifetime (~163-185 ms) before re-arming
#define CARTO_TOUCH_MAX_INTERP_GAP      2u     // Linearly bridge up to 2 lost/bad conversions without losing contact
#define CARTO_TOUCH_MAX_BAD_STREAK      10u    // >10 consecutive bad/missed conversions latches fault
#define CARTO_TOUCH_MAX_TOTAL_BAD       20u    // >20 cumulative bad/missed conversions in one move latches fault

// Valid LDC1612 channel readings are strictly non-zero 28-bit values (< 0x0FFFFFFF).
#define CARTO_TOUCH_MAX_RAW             0x0FFFFFFFu

// Shared index `ring_idx` wraps modulo CARTO_TOUCH_AVG_RING_SIZE; every ring
// buffer size must be a power of two that divides CARTO_TOUCH_AVG_RING_SIZE.
_Static_assert((CARTO_TOUCH_AVG_RING_SIZE & (CARTO_TOUCH_AVG_RING_SIZE - 1u)) == 0u,
               "avg4_ring size must be power of two");
_Static_assert((CARTO_TOUCH_AVG_RING_SIZE % 4u) == 0u, "raw_ring must divide avg4_ring");
_Static_assert((CARTO_TOUCH_AVG_RING_SIZE % 8u) == 0u, "noise_hist must divide avg4_ring");
_Static_assert(CARTO_TOUCH_SLOPE_LAG + CARTO_TOUCH_SLOPE_SPAN < CARTO_TOUCH_AVG_RING_SIZE,
               "avg4_ring too small for slope window");

static inline int32_t
carto_ring_get(const int32_t *ring, unsigned mask, unsigned idx, unsigned offset)
{
    return ring[(idx - offset) & mask];
}

static inline int32_t
carto_abs(int32_t v)
{
    return v >= 0 ? v : -v;
}

static inline int32_t
carto_max(int32_t a, int32_t b)
{
    return a > b ? a : b;
}

static inline int32_t
carto_clamp(int32_t v, int32_t lo, int32_t hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static void
carto_touch_reset_continuity(struct carto_touch *d)
{
    // Break contiguous ring history on a large gap (>=3 missed/bad) in free air,
    // while keeping learned noise estimates and total_samples.
    d->seq_samples = 0;
    d->cand_age = 0;
    d->confirm_count = 0;
    d->pending_bad = 0;
}

void
carto_touch_init(struct carto_touch *d, uint32_t threshold)
{
    memset(d, 0, sizeof(*d));
    // Quantized, nondecreasing, division-free multiplier (avoids Cortex-M0 64-bit
    // and unsigned divide helpers): flat floor 240 for T <= 271, steps by +1 per
    // 16 threshold units (T=500 -> 255, T=5000 -> 536, saturates at T=10000 -> 849).
    uint32_t t = threshold > 10000u ? 10000u : threshold;
    uint16_t q = (uint16_t)(224u + (t >> 4));
    d->thresh_scale = q < 240u ? 240u : q;
}

// Process one contiguous sample (either real or linearly interpolated across a
// 1-2 sample loss). Relies on GCC arithmetic right shift on signed int32_t.
static int
carto_touch_step(struct carto_touch *d, int32_t x)
{
    unsigned i = (d->ring_idx + 1u) & CARTO_TOUCH_AVG_RING_MASK;
    d->ring_idx = (uint8_t)i;
    d->raw_ring[i & 3u] = x;
    if (d->seq_samples < 255u)
        d->seq_samples++;
    if (d->total_samples < 255u)
        d->total_samples++;
    if (d->seq_samples < 4u) {
        if (d->total_samples == 1u) {
            d->noise_err_ema = 1;
            d->accel_ema = 1;
        }
        return 0;
    }

    int32_t x1 = carto_ring_get(d->raw_ring, 3u, i, 1u);
    int32_t x2 = carto_ring_get(d->raw_ring, 3u, i, 2u);
    int32_t x3 = carto_ring_get(d->raw_ring, 3u, i, 3u);

    // `center` is the 2-sample midpoint (centroid at k - 0.5); `avg4` smooths
    // high-frequency sensor noise for approach-slope estimation.
    int32_t center = (x + x1) >> 1;
    d->avg4_ring[i] = (x + x1 + x2 + x3) >> 2;
    int32_t d2 = carto_abs((x - x1) - (x1 - x2));
    d->accel_ema += (d2 - d->accel_ema) >> 4;

    // Chord-curvature ripple envelope: zero on a linear descent, proportional
    // to peak amplitude on sinusoidal ripple. Combining 8-sample (~25-60 Hz)
    // and 0.75x-weighted 16-sample (~10-25 Hz) chords tracks Z-axis vibration.
    if (d->seq_samples >= 12u) {
        int32_t m0 = d->avg4_ring[i];
        int32_t mid8 = carto_ring_get(d->avg4_ring, CARTO_TOUCH_AVG_RING_MASK, i, 4u);
        int32_t m8 = carto_ring_get(d->avg4_ring, CARTO_TOUCH_AVG_RING_MASK, i, 8u);
        int32_t ripple = carto_abs(mid8 - (m0 + m8) / 2);
        if (d->seq_samples >= 20u) {
            int32_t m16 = carto_ring_get(d->avg4_ring, CARTO_TOUCH_AVG_RING_MASK, i, 16u);
            int32_t raw16 = carto_abs(m8 - (m0 + m16) / 2);
            int32_t ripple16 = raw16 - (raw16 >> 2);
            if (ripple16 > ripple)
                ripple = ripple16;
        }
        d->ripple_env = carto_max(ripple, d->ripple_env - (d->ripple_env >> 5) - 1);
    } else if (d->total_samples < 12u) {
        d->ripple_env = 0;
    }

    int32_t noise_now = carto_max(4, carto_max(d->noise_err_ema,
                                  carto_max(d->ripple_env, d->accel_ema / 3)));
    // Reading noise_hist[i & 7] BEFORE writing it yields the exact 8-sample
    // delayed snapshot so the contact corner itself does not inflate the noise
    // floor right before a candidate opens.
    int32_t noise_delayed = d->noise_hist[i & 7u];
    d->noise_hist[i & 7u] = noise_now;

    if (d->seq_samples < CARTO_TOUCH_WARMUP_SAMPLES)
        return 0;

    int32_t m_recent = carto_ring_get(d->avg4_ring, CARTO_TOUCH_AVG_RING_MASK,
                                      i, CARTO_TOUCH_SLOPE_LAG);
    int32_t m_mid = carto_ring_get(d->avg4_ring, CARTO_TOUCH_AVG_RING_MASK,
                                   i, CARTO_TOUCH_SLOPE_LAG + CARTO_TOUCH_SLOPE_SPAN / 2);
    int32_t m_old = carto_ring_get(d->avg4_ring, CARTO_TOUCH_AVG_RING_MASK,
                                   i, CARTO_TOUCH_SLOPE_LAG + CARTO_TOUCH_SLOPE_SPAN);
    int32_t raw_slope = (m_recent - m_old) / CARTO_TOUCH_SLOPE_SPAN;

    if (d->seq_samples == CARTO_TOUCH_WARMUP_SAMPLES) {
        d->slope_ema = raw_slope;
        d->pred_bias_ema = 0;
    } else {
        d->slope_ema += (raw_slope - d->slope_ema) >> 3;
    }
    int32_t slope = d->slope_ema;

    // `center` is at k - 0.5 and `m_recent` is at k - SLOPE_LAG - 1.5 -> span is SLOPE_LAG + 1.
    int32_t pred_center = m_recent + (CARTO_TOUCH_SLOPE_LAG + 1) * slope;
    int32_t fast_slope = (center - ((x2 + x3) >> 1)) / CARTO_TOUCH_FAST_SPAN;
    int32_t pred_err = pred_center - center;
    int32_t residual = carto_abs(pred_err - d->pred_bias_ema);
    d->pred_bias_ema += (pred_err - d->pred_bias_ema) >> 4;

    // During startup (<60 samples, ~90-100 ms), motion may still be accelerating
    // from rest and EMAs are settling. Startup uses a stricter arming gate,
    // fast-drop limit (slope/3), and deficit scale (50 vs 26). `clear_startup`
    // relaxes only the noise snapshot (delayed) and slope margin (noise/32) when
    // four quarters are already cleanly monotonic, keeping short 0.4 mm probes fast.
    int startup = d->total_samples < CARTO_TOUCH_STARTUP_SAMPLES;
    int32_t m_q1 = carto_ring_get(d->avg4_ring, CARTO_TOUCH_AVG_RING_MASK,
                                  i, CARTO_TOUCH_SLOPE_LAG + 4u);
    int32_t m_q3 = carto_ring_get(d->avg4_ring, CARTO_TOUCH_AVG_RING_MASK,
                                  i, CARTO_TOUCH_SLOPE_LAG + 12u);
    int clear_startup = startup && slope > 0 && (slope / 2) > noise_delayed
        && (m_recent - m_q1) > slope && (m_q1 - m_mid) > slope
        && (m_mid - m_q3) > slope && (m_q3 - m_old) > slope;
    int32_t noise = (clear_startup || (!startup && (slope / 8) > noise_delayed))
                    ? noise_delayed : noise_now;
    d->last_noise = noise;

    // Bound slope and noise inputs so all downstream 32-bit products stay < 2^31.
    slope = carto_clamp(slope, -1048576, 1048576);
    if (!d->cand_age) {
        // After a hard gap reset (seq_samples restarted while total_samples >= 60),
        // wait 4 ticks for slope_ema to settle before arming under steady-state rules.
        int reseed_ready = startup
            || d->seq_samples >= (uint8_t)(CARTO_TOUCH_WARMUP_SAMPLES + 4u);
        int32_t arm_gate = startup ? CARTO_TOUCH_ARM_GATE_STARTUP
                                   : CARTO_TOUCH_ARM_GATE_STEADY;
        int32_t fast_drop_limit = startup ? (slope / 3) : (slope - (slope >> 2));
        if (reseed_ready && slope > arm_gate * (noise / 8)
            && m_recent > m_mid && m_mid > m_old
            && fast_slope < fast_drop_limit) {
            int32_t margin_div = (startup && !clear_startup)
                                 ? CARTO_TOUCH_STARTUP_MARGIN_DIV
                                 : CARTO_TOUCH_SLOPE_MARGIN_DIV;
            d->cand_slope = slope - carto_max(1, noise / margin_div);
            d->cand_pred_anchor = clear_startup
                                  ? carto_ring_get(d->avg4_ring,
                                                   CARTO_TOUCH_AVG_RING_MASK, i, 2u)
                                    + 3 * slope
                                  : pred_center;
            int32_t scale = startup
                            ? (CARTO_TOUCH_DEFICIT_SCALE + CARTO_TOUCH_STARTUP_EXTRA_SCALE)
                            : CARTO_TOUCH_DEFICIT_SCALE;
            // Exact 32-bit split for ((int64_t)v * scale * thresh_scale) >> 10.
            // Max v = 8,388,607 -> (v >> 10) <= 8191, k <= 50 * 849 = 42,450 -> prod <= 3.48e8.
            int32_t v = carto_clamp(noise, 4, 8388607);
            int32_t k = scale * (int32_t)d->thresh_scale;
            d->cand_deficit_need = (v >> 10) * k + (((v & 1023) * k) >> 10);
            d->confirm_needed = d->cand_slope < 4 * noise
                                ? CARTO_TOUCH_CONFIRM_LOW_SNR
                                : CARTO_TOUCH_CONFIRM_HIGH_SNR;
            d->cand_age = 1;
        }
    }

    if (d->cand_age) {
        int32_t deficit = d->cand_pred_anchor - center;
        // Never fire on the arming tick (cand_age == 1): a single outlier sample
        // can simultaneously dip fast_slope and spike pred_center - center.
        // Require cand_age >= 2 so at least one independent follow-up sample
        // confirms both cumulative deficit and sustained slope drop (< 75%).
        if (d->cand_age >= 2u && deficit > d->cand_deficit_need
            && fast_slope < d->cand_slope - (d->cand_slope >> 2)) {
            if (++d->confirm_count >= d->confirm_needed) {
                d->fired = 1;
                // Stiff-bed onset offset (deficit / cand_slope) in 1/16
                // samples before `center` (k - 0.5).
                int32_t denom = d->cand_slope > 1 ? d->cand_slope : 1;
                int32_t cap = ((int32_t)d->cand_age + 2) * 16;
                int32_t pos_def = deficit > 0 ? deficit : 0;
                int32_t k16 = pos_def > (0x7fffffff / 16)
                              ? cap : (pos_def * 16) / denom;
                if (k16 > cap)
                    k16 = cap;
                if (k16 > 65535)
                    k16 = 65535;
                d->onset_ofs16 = (uint16_t)k16;
                return 1;
            }
        } else {
            d->confirm_count = 0;
        }

        if (deficit < -(noise * CARTO_TOUCH_CANCEL_NOISE_MULT)
            || d->cand_age >= CARTO_TOUCH_CAND_MAX_AGE) {
            d->cand_age = 0;
            d->confirm_count = 0;
        } else {
            d->cand_age++;
            d->cand_pred_anchor += d->cand_slope;
        }
    }

    d->noise_err_ema += (carto_clamp(residual, 0, 8388607) - d->noise_err_ema) >> 4;
    return 0;
}

static int
carto_touch_record_loss(struct carto_touch *d, uint8_t count)
{
    uint32_t streak = (uint32_t)d->bad_streak + count;
    uint32_t total = (uint32_t)d->total_bad + count;
    d->bad_streak = streak > 255u ? 255u : (uint8_t)streak;
    d->total_bad = total > 255u ? 255u : (uint8_t)total;
    if (streak > CARTO_TOUCH_MAX_BAD_STREAK || total > CARTO_TOUCH_MAX_TOTAL_BAD) {
        d->fault = 1;
        return 1;
    }
    return 0;
}

// `missed` is the number of conversions lost immediately preceding this tick.
int
carto_touch_tick(struct carto_touch *d, uint32_t raw, uint8_t valid,
                 uint8_t missed)
{
    if (d->fault || d->fired)
        return d->fired;

    // 1. Account for any timing-gap losses preceding this sample first.
    if (missed > 0u) {
        if (carto_touch_record_loss(d, missed))
            return 0;
    }

    // 2. Check current sample validity (STATUS errors, 0, or 28-bit over-range).
    if (!valid || raw == 0u || raw >= CARTO_TOUCH_MAX_RAW) {
        if (carto_touch_record_loss(d, 1u))
            return 0;
        uint32_t gap = (uint32_t)d->pending_bad + missed + 1u;
        if (gap <= CARTO_TOUCH_MAX_INTERP_GAP && d->seq_samples >= 1u) {
            // Defer bridging up to 2 isolated bad reads until the next valid sample.
            d->pending_bad = (uint8_t)gap;
        } else if (d->cand_age) {
            // Unrecoverable gap while a contact candidate is active: fault so
            // the caller halts motion immediately instead of going blind on the bed.
            d->fault = 1;
        } else {
            carto_touch_reset_continuity(d);
        }
        return 0;
    }

    // 3. Valid sample arrived: bridge short gaps (1-2 samples) by linear
    //    interpolation so a single missed/bad conversion near contact never
    //    erases the contact corner; reset or fault on larger gaps.
    uint32_t total_gap = (uint32_t)d->pending_bad + missed;
    d->pending_bad = 0;
    d->bad_streak = 0;

    int32_t x = (int32_t)raw;
    int32_t prev = d->raw_ring[d->ring_idx & 3u];
    int32_t step = (total_gap == 1u) ? ((x - prev) >> 1) : ((x - prev) / 3);
    uint32_t n_steps = 1u;
    if (total_gap > 0u) {
        if (total_gap <= CARTO_TOUCH_MAX_INTERP_GAP && d->seq_samples >= 1u) {
            n_steps = total_gap + 1u;
        } else if (d->cand_age) {
            // Large gap (>=3 samples) while contact candidate is open -> fault-halt.
            d->fault = 1;
            return 0;
        } else {
            carto_touch_reset_continuity(d);
        }
    }

    for (uint32_t k = 1u; k <= n_steps; k++) {
        int32_t sample = (k == n_steps) ? x : (prev + (int32_t)k * step);
        if (carto_touch_step(d, sample)) {
            uint32_t adj = (uint32_t)d->onset_ofs16 + (n_steps - k) * 16u;
            d->onset_ofs16 = adj > 65535u ? 65535u : (uint16_t)adj;
            return 1;
        }
    }
    return 0;
}
