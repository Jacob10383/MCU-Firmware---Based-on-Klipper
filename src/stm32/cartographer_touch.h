// Fixed-point LDC1612 touch detector shared by V4 (G431) and V3 (F042).
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#ifndef __STM32_CARTOGRAPHER_TOUCH_H
#define __STM32_CARTOGRAPHER_TOUCH_H

#include <stdint.h>

// Ring buffer sizes (powers of two dividing CARTO_TOUCH_AVG_RING_SIZE).
// AVG_RING_SIZE must cover SLOPE_LAG (4) + SLOPE_SPAN (16) = 20 samples.
#define CARTO_TOUCH_RAW_RING_SIZE   4u
#define CARTO_TOUCH_RAW_RING_MASK   (CARTO_TOUCH_RAW_RING_SIZE - 1u)
#define CARTO_TOUCH_NOISE_HIST_SIZE 8u
#define CARTO_TOUCH_NOISE_HIST_MASK (CARTO_TOUCH_NOISE_HIST_SIZE - 1u)
#define CARTO_TOUCH_AVG_RING_SIZE   32u
#define CARTO_TOUCH_AVG_RING_MASK   (CARTO_TOUCH_AVG_RING_SIZE - 1u)

// Shared limits between detector and poll-task callers.
#define CARTO_TOUCH_WARMUP_SAMPLES  24u
#define CARTO_TOUCH_MAX_BAD_STREAK  10u
#define CARTO_TOUCH_MAX_RAW         0x0FFFFFFFu

// Self-calibrating fixed-point LDC1612 touch detector state.
// Shared unchanged between V4 (STM32G431, 606.94 Hz) and V3 (STM32F042,
// 685.48 Hz).
//
// Sign convention: raw 28-bit LDC1612 counts MUST rise as the nozzle
// approaches the conductive bed (standard Cartographer3D LDC1612 output).
struct carto_touch {
    int32_t raw_ring[CARTO_TOUCH_RAW_RING_SIZE];
    int32_t avg4_ring[CARTO_TOUCH_AVG_RING_SIZE];
    int32_t noise_hist[CARTO_TOUCH_NOISE_HIST_SIZE];
    int32_t noise_err_ema;      // EMA of prediction residual |pred - center|
    int32_t accel_ema;          // EMA of 2nd diff |x[0] - 2*x[1] + x[2]|
    int32_t ripple_env;         // Decaying envelope of 8/16-sample chord ripple
    int32_t slope_ema_q3;       // Q3 EMA of lagged 16-sample approach slope
    int32_t pred_bias_ema;      // EMA of signed pred bias (df/dz curvature)
    int32_t cand_slope;         // Frozen slope (with margin) at candidate open
    int32_t cand_deficit_need;  // Noise-scaled deficit required to confirm
    int32_t cand_pred_anchor;   // Extrapolated free-air trajectory anchor
    int32_t last_noise;         // Noise floor snapshot on last evaluated sample
    uint16_t thresh_scale;      // Deficit multiplier / 1024 (240..849)
    uint16_t onset_ofs16;       // Onset offset before center (k-0.5), 1/16 samp
    uint8_t ring_idx;           // Monotonic index masked into ring buffers
    uint8_t seq_samples;        // Contiguous samples since start/startup reset
    uint8_t total_samples;      // Total processed samples in this touch move
    uint8_t cand_age;           // Samples since candidate opened (0 = inactive)
    uint8_t cand_holdoff;       // Real ticks remaining before confirm allowed
    uint8_t bad_streak;         // Consecutive bad/missed reads (>10 fault)
    uint8_t startup_resets;     // Pre-warmup gap/bad-start resets (>=3 fault)
    uint8_t pending_bad;        // 1-2 bad reads awaiting linear interpolation
    uint8_t confirm_mask;       // Post-holdoff fast-slope pass history (bit0=t)
    uint8_t confirm_req_mask;   // Required mask bits (0x01 high SNR, 0x0C low)
    uint8_t fired;              // Latched 1 once contact is confirmed
    uint8_t fault;              // Latched 1 on unrecoverable sensor loss
};

// Initialize/reset detector state for a new touch move. `threshold` is
// Klipper's configured touch threshold (clamped to [0, 10000]; <=271 uses the
// base multiplier 240/1024).
void carto_touch_init(struct carto_touch *d, uint32_t threshold);

// Feed one LDC1612 conversion slot into the detector.
//   raw:    28-bit LDC1612 channel reading (must rise toward the bed).
//   valid:  1 if LDC1612 STATUS had no error bits (UR/OR/WD), 0 otherwise.
//   missed: number of lost conversion periods immediately preceding this tick.
// Returns 1 once contact is confirmed (latching `d->fired = 1` and populating
// `d->onset_ofs16`), or 0 otherwise. Callers must check `d->fault` after a 0
// return and halt motion immediately (non-ENDSTOP_HIT trsync trigger) if set.
int carto_touch_tick(struct carto_touch *d, uint32_t raw, uint8_t valid,
                     uint8_t missed);

#endif // __STM32_CARTOGRAPHER_TOUCH_H
