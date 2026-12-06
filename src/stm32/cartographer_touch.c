// Fixed-point LDC1612 touch detector shared by V4 (G431) and V3 (F042).
//
// This file may be distributed under the terms of the GNU GPLv3 license.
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

#include <string.h>
#include "cartographer_touch.h"

// Window geometry (in LDC1612 conversions: ~1.65 ms on V4, ~1.46 ms on V3)
#define CARTO_TOUCH_FAST_SPAN_SHIFT     1
#define CARTO_TOUCH_SLOPE_LAG           4u
#define CARTO_TOUCH_SLOPE_SPAN_SHIFT    4
#define CARTO_TOUCH_SLOPE_SPAN          (1u << CARTO_TOUCH_SLOPE_SPAN_SHIFT)
#define CARTO_TOUCH_STARTUP_SAMPLES     60u   // Stricter gating for ~90-100 ms

// Arming, deficit, and confirmation tuning (dimensionless ratios vs noise)
#define CARTO_TOUCH_ARM_GATE_STEADY     2     // Steady SNR: slope > 2*(noise>>3)
#define CARTO_TOUCH_ARM_GATE_STARTUP    5     // Stricter gate during startup
#define CARTO_TOUCH_DEFICIT_SCALE       26    // Base deficit scale
#define CARTO_TOUCH_STARTUP_EXTRA_SCALE 24    // Extra startup scale (26+24=50)
#define CARTO_TOUCH_SLOPE_MARGIN_DIV    32    // Drift margin: noise/32
#define CARTO_TOUCH_STARTUP_MARGIN_DIV  6     // Larger startup drift margin
#define CARTO_TOUCH_CONFIRM_HIGH_SNR    1u    // Confirm ticks if slope>=4*noise
#define CARTO_TOUCH_CONFIRM_LOW_SNR     2u    // Confirm ticks if slope<4*noise
#define CARTO_TOUCH_CANCEL_NOISE_MULT   1     // Cancel if deficit < -1*noise
#define CARTO_TOUCH_CAND_MAX_AGE        112u  // Max candidate age (~163-185 ms)
#define CARTO_TOUCH_MAX_INTERP_GAP      2u    // Bridge 1-2 lost/bad conversions
#define CARTO_TOUCH_MAX_STARTUP_RESETS  3u    // >=3 pre-warmup resets -> fault

_Static_assert(CARTO_TOUCH_SLOPE_LAG + CARTO_TOUCH_SLOPE_SPAN
               < CARTO_TOUCH_AVG_RING_SIZE,
               "avg4_ring too small for slope window");
_Static_assert(CARTO_TOUCH_WARMUP_SAMPLES
               == 4u + CARTO_TOUCH_SLOPE_SPAN + CARTO_TOUCH_SLOPE_LAG,
               "warmup count must match avg4 + slope window");

static inline int32_t
raw_at(const struct carto_touch *d, unsigned idx, unsigned off)
{
    return d->raw_ring[(idx - off) & CARTO_TOUCH_RAW_RING_MASK];
}

static inline int32_t
avg_at(const struct carto_touch *d, unsigned idx, unsigned off)
{
    return d->avg4_ring[(idx - off) & CARTO_TOUCH_AVG_RING_MASK];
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

static inline void
carto_touch_cancel(struct carto_touch *d)
{
    d->cand_age = 0;
    d->cand_slope = 0;
    d->confirm_count = 0;
}

static void
carto_touch_handle_large_gap(struct carto_touch *d)
{
    // Once warmed up, an unbridgeable gap (>=3 lost/bad conversions, ~5 ms)
    // could obscure a real bed contact; latch fault immediately so the host
    // halts motion safely instead of going blind for another 24-sample warmup.
    if (d->total_samples >= CARTO_TOUCH_WARMUP_SAMPLES
        || ++d->startup_resets >= CARTO_TOUCH_MAX_STARTUP_RESETS) {
        d->fault = 1;
        return;
    }
    d->seq_samples = 0;
    d->pending_bad = 0;
    carto_touch_cancel(d);
}

void
carto_touch_init(struct carto_touch *d, uint32_t threshold)
{
    memset(d, 0, sizeof(*d));
    d->noise_err_ema = 1;
    d->accel_ema = 1;
    // Quantized, nondecreasing multiplier (no int64 or unsigned-divide
    // helpers): flat floor 240 for T <= 271, steps by +1 per 16 threshold
    // units (T=500 -> 255, T=5000 -> 536, T=10000 -> 849).
    uint32_t t = threshold > 10000u ? 10000u : threshold;
    uint16_t q = (uint16_t)(224u + (t >> 4));
    d->thresh_scale = q < 240u ? 240u : q;
}

// Process one contiguous sample (either real or linearly interpolated across a
// 1-2 sample loss). Uses GCC arithmetic right shift for all power-of-two
// divisions on signed int32_t; `/` is reserved for non-power-of-two divisors.
// `allow_confirm` is 0 for interpolated points (and for the recovery sample if
// an interpolated point opened the candidate), preventing a single noisy
// recovery reading from both arming and confirming contact.
static int
carto_touch_step(struct carto_touch *d, int32_t x, int allow_confirm)
{
    unsigned i = (d->ring_idx + 1u) & CARTO_TOUCH_AVG_RING_MASK;
    d->ring_idx = (uint8_t)i;
    d->raw_ring[i & CARTO_TOUCH_RAW_RING_MASK] = x;
    if (d->seq_samples < 255u)
        d->seq_samples++;
    if (d->total_samples < 255u)
        d->total_samples++;
    if (d->seq_samples < 4u)
        return 0;

    int32_t x1 = raw_at(d, i, 1u);
    int32_t x2 = raw_at(d, i, 2u);
    int32_t x3 = raw_at(d, i, 3u);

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
        int32_t mid8 = avg_at(d, i, 4u);
        int32_t m8 = avg_at(d, i, 8u);
        int32_t ripple = carto_abs(mid8 - ((m0 + m8) >> 1));
        if (d->seq_samples >= 20u) {
            int32_t m16 = avg_at(d, i, 16u);
            int32_t raw16 = carto_abs(m8 - ((m0 + m16) >> 1));
            int32_t ripple16 = raw16 - (raw16 >> 2);
            if (ripple16 > ripple)
                ripple = ripple16;
        }
        d->ripple_env = carto_max(ripple,
                                  d->ripple_env - (d->ripple_env >> 5) - 1);
    }

    int32_t noise_now = carto_max(4, carto_max(d->noise_err_ema,
                                  carto_max(d->ripple_env, d->accel_ema / 3)));
    // Reading noise_hist[i & mask] BEFORE writing it yields the exact 8-sample
    // delayed snapshot so the contact corner itself does not inflate the noise
    // floor right before a candidate opens.
    int32_t noise_delayed = d->noise_hist[i & CARTO_TOUCH_NOISE_HIST_MASK];
    d->noise_hist[i & CARTO_TOUCH_NOISE_HIST_MASK] = noise_now;

    if (d->seq_samples < CARTO_TOUCH_WARMUP_SAMPLES)
        return 0;

    int32_t m_recent = avg_at(d, i, CARTO_TOUCH_SLOPE_LAG);
    int32_t m_mid = avg_at(d, i, CARTO_TOUCH_SLOPE_LAG
                                 + (CARTO_TOUCH_SLOPE_SPAN >> 1));
    int32_t m_old = avg_at(d, i, CARTO_TOUCH_SLOPE_LAG
                                 + CARTO_TOUCH_SLOPE_SPAN);
    int32_t raw_slope = (m_recent - m_old) >> CARTO_TOUCH_SLOPE_SPAN_SHIFT;

    if (d->seq_samples == CARTO_TOUCH_WARMUP_SAMPLES) {
        d->slope_ema = raw_slope;
        d->pred_bias_ema = 0;
    } else {
        d->slope_ema += (raw_slope - d->slope_ema) >> 3;
    }
    int32_t slope = d->slope_ema;

    // `center` is at k - 0.5 and `m_recent` is at k - SLOPE_LAG - 1.5, so the
    // forward span is SLOPE_LAG + 1.
    int32_t pred_center = m_recent + (int32_t)(CARTO_TOUCH_SLOPE_LAG + 1u) * slope;
    int32_t fast_slope = (center - ((x2 + x3) >> 1))
                         >> CARTO_TOUCH_FAST_SPAN_SHIFT;
    int32_t pred_err = pred_center - center;
    int32_t residual = carto_abs(pred_err - d->pred_bias_ema);
    d->pred_bias_ema += (pred_err - d->pred_bias_ema) >> 4;

    // During startup (<60 samples, ~90-100 ms), motion may still be
    // accelerating from rest and EMAs are settling. Startup uses a stricter
    // arming gate, fast-drop limit (slope/3), and deficit scale (50 vs 26).
    // `clear_startup` relaxes only the noise snapshot (delayed) and slope
    // margin (noise/32) when four quarters are already cleanly monotonic,
    // keeping short 0.4 mm probes fast.
    int startup = d->total_samples < CARTO_TOUCH_STARTUP_SAMPLES;
    int32_t m_q1 = avg_at(d, i, CARTO_TOUCH_SLOPE_LAG + 4u);
    int32_t m_q3 = avg_at(d, i, CARTO_TOUCH_SLOPE_LAG + 12u);
    int clear_startup = startup && slope > 0 && (slope >> 1) > noise_delayed
        && (m_recent - m_q1) > slope && (m_q1 - m_mid) > slope
        && (m_mid - m_q3) > slope && (m_q3 - m_old) > slope;
    int32_t noise = (clear_startup || (!startup && (slope >> 3) > noise_delayed))
                    ? noise_delayed : noise_now;
    d->last_noise = noise;

    // Bound slope and noise so all downstream 32-bit products stay < 2^31.
    slope = carto_clamp(slope, -1048576, 1048576);
    if (!d->cand_age) {
        int32_t arm_gate = startup ? CARTO_TOUCH_ARM_GATE_STARTUP
                                   : CARTO_TOUCH_ARM_GATE_STEADY;
        int32_t fast_drop_limit = startup ? (slope / 3)
                                          : (slope - (slope >> 2));
        if (slope > arm_gate * (noise >> 3)
            && m_recent > m_mid && m_mid > m_old
            && fast_slope < fast_drop_limit) {
            int32_t margin_div = (startup && !clear_startup)
                                 ? CARTO_TOUCH_STARTUP_MARGIN_DIV
                                 : CARTO_TOUCH_SLOPE_MARGIN_DIV;
            d->cand_slope = slope - carto_max(1, noise / margin_div);
            d->cand_pred_anchor = clear_startup
                ? avg_at(d, i, 2u) + 3 * slope
                : pred_center;
            int32_t scale = startup
                ? (CARTO_TOUCH_DEFICIT_SCALE + CARTO_TOUCH_STARTUP_EXTRA_SCALE)
                : CARTO_TOUCH_DEFICIT_SCALE;
            // Exact 32-bit split for ((int64_t)v * scale * thresh_scale) >> 10.
            // v <= 8,388,607 -> (v >> 10) <= 8191, k <= 50 * 849 = 42,450 ->
            // product <= 3.48e8.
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
        // Require cand_age >= 2 AND an independent real conversion so neither
        // a single outlier nor a single post-gap recovery reading can both arm
        // and confirm contact.
        if (allow_confirm && d->cand_age >= 2u && deficit > d->cand_deficit_need
            && fast_slope < d->cand_slope - (d->cand_slope >> 2)) {
            if (++d->confirm_count >= d->confirm_needed) {
                d->fired = 1;
                // Stiff-bed onset offset (deficit / cand_slope) in 1/16
                // samples before `center` (k - 0.5). Here deficit > 24 and
                // cap <= (112 + 2) * 16 = 1824.
                int32_t denom = d->cand_slope > 1 ? d->cand_slope : 1;
                int32_t cap = ((int32_t)d->cand_age + 2) << 4;
                int32_t k16 = deficit > (0x7fffffff >> 4)
                              ? cap : (deficit << 4) / denom;
                if (k16 > cap)
                    k16 = cap;
                d->onset_ofs16 = (uint16_t)k16;
                return 1;
            }
        } else if (allow_confirm) {
            d->confirm_count = 0;
        }

        if (deficit < -(noise * CARTO_TOUCH_CANCEL_NOISE_MULT)
            || d->cand_age >= CARTO_TOUCH_CAND_MAX_AGE) {
            carto_touch_cancel(d);
        } else {
            d->cand_age++;
            d->cand_pred_anchor += d->cand_slope;
        }
    }

    d->noise_err_ema += (carto_clamp(residual, 0, 8388607)
                         - d->noise_err_ema) >> 4;
    return 0;
}

static int
carto_touch_record_streak(struct carto_touch *d, uint8_t count)
{
    d->bad_streak += count;
    if (d->bad_streak > CARTO_TOUCH_MAX_BAD_STREAK) {
        d->fault = 1;
        return 1;
    }
    return 0;
}

int
carto_touch_tick(struct carto_touch *d, uint32_t raw, uint8_t valid,
                 uint8_t missed)
{
    if (d->fault || d->fired)
        return d->fired;

    // 1. Account for any timing-gap losses preceding this sample first.
    if (missed > 0u && carto_touch_record_streak(d, missed))
        return 0;

    // 2. Check current sample validity (STATUS errors, 0, or 28-bit rail).
    // Before the first valid sample (seq_samples == 0) there is no anchor to
    // interpolate from, so each bad read resets via startup_resets (3 -> fault).
    if (!valid || raw == 0u || raw >= CARTO_TOUCH_MAX_RAW) {
        if (carto_touch_record_streak(d, 1u))
            return 0;
        uint32_t gap = (uint32_t)d->pending_bad + missed + 1u;
        if (gap <= CARTO_TOUCH_MAX_INTERP_GAP && d->seq_samples >= 1u)
            d->pending_bad = (uint8_t)gap;
        else
            carto_touch_handle_large_gap(d);
        return 0;
    }

    // 3. Valid sample arrived: bridge short gaps (1-2 samples) by linear
    //    interpolation; fault immediately on unbridgeable gaps once warmed up.
    uint32_t total_gap = (uint32_t)d->pending_bad + missed;
    d->pending_bad = 0;
    d->bad_streak = 0;

    int32_t x = (int32_t)raw;
    int32_t prev = 0;
    int32_t step = 0;
    uint32_t n_steps = 1u;
    if (total_gap > 0u) {
        if (total_gap <= CARTO_TOUCH_MAX_INTERP_GAP && d->seq_samples >= 1u) {
            prev = d->raw_ring[d->ring_idx & CARTO_TOUCH_RAW_RING_MASK];
            step = (total_gap == 1u) ? ((x - prev) >> 1) : ((x - prev) / 3);
            n_steps = total_gap + 1u;
        } else {
            carto_touch_handle_large_gap(d);
            if (d->fault)
                return 0;
        }
    }

    // Interpolated points never confirm; if an interpolated point opens a new
    // candidate (including after cancelling an earlier one), require a
    // subsequent independent real sample to confirm.
    int armed_on_interp = 0;
    for (uint32_t k = 1u; k <= n_steps; k++) {
        int is_real = (k == n_steps);
        int prev_cand = d->cand_age != 0u;
        int32_t sample = is_real ? x : (prev + (int32_t)k * step);
        int allow_confirm = is_real && !armed_on_interp;
        if (carto_touch_step(d, sample, allow_confirm))
            return 1;
        if (!is_real && !prev_cand && d->cand_age != 0u)
            armed_on_interp = 1;
    }
    return 0;
}
