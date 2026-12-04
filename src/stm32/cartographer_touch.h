#ifndef __STM32_CARTOGRAPHER_TOUCH_H
#define __STM32_CARTOGRAPHER_TOUCH_H

#include <stdint.h>

// Ring buffer size (power of two) for 4-sample moving-average history.
// Must cover SLOPE_LAG (4) + SLOPE_SPAN (16) = 20 samples.
#define CARTO_TOUCH_AVG_RING_SIZE  32u
#define CARTO_TOUCH_AVG_RING_MASK  (CARTO_TOUCH_AVG_RING_SIZE - 1u)

// Self-calibrating fixed-point LDC1612 touch detector state.
// Shared unchanged between V4 (STM32G431, 606.94 Hz) and V3 (STM32F042, 685.48 Hz).
//
// Sign convention: raw 28-bit LDC1612 counts MUST rise as the nozzle approaches
// the conductive bed (standard Cartographer3D LDC1612 channel output).
struct carto_touch {
    int32_t raw_ring[4];
    int32_t avg4_ring[CARTO_TOUCH_AVG_RING_SIZE];
    int32_t noise_hist[8];
    int32_t noise_err_ema;      // EMA of linear prediction residual |pred - center|
    int32_t accel_ema;          // EMA of 2nd difference |x[0] - 2*x[1] + x[2]|
    int32_t ripple_env;         // Decaying envelope of 8/16-sample chord ripple
    int32_t slope_ema;          // EMA of lagged 16-sample approach slope
    int32_t pred_bias_ema;      // EMA of signed prediction bias (tracks mild df/dz curvature)
    int32_t cand_slope;         // Frozen approach slope (with drift margin) when candidate opens
    int32_t cand_deficit_need;  // Noise-scaled cumulative deficit required to confirm contact
    int32_t cand_pred_anchor;   // Extrapolated free-air frequency advanced by cand_slope/sample
    int32_t last_noise;         // Noise floor snapshot on the most recent evaluated sample
    uint16_t thresh_scale;      // Deficit multiplier divided by 1024 (T<=256 -> 240, T=500 -> 255, T=5000 -> 536)
    uint16_t onset_ofs16;       // Stiff-bed onset offset (deficit/cand_slope) before center (k-0.5), in 1/16 samples
    uint8_t ring_idx;           // Monotonic index masked into raw_ring/avg4_ring/noise_hist
    uint8_t seq_samples;        // Contiguous samples since start or last hard gap reset
    uint8_t total_samples;      // Total processed samples in this touch move (controls startup phase)
    uint8_t cand_age;           // Samples elapsed since candidate opened (0 = no active candidate)
    uint8_t bad_streak;         // Consecutive bad/missed conversions (>10 latches fault)
    uint8_t total_bad;          // Cumulative bad/missed conversions in this move (>20 latches fault)
    uint8_t pending_bad;        // 1-2 isolated bad reads awaiting linear interpolation on next valid read
    uint8_t confirm_count;      // Consecutive ticks (cand_age >= 2) meeting deficit & slope-drop checks
    uint8_t confirm_needed;     // Required confirm_count (1 in clean SNR, 2 in low SNR)
    uint8_t fired;              // Latched 1 once contact is confirmed
    uint8_t fault;              // Latched 1 on sustained/unrecoverable sensor loss (caller must halt motion)
};

void carto_touch_init(struct carto_touch *d, uint32_t threshold);
int carto_touch_tick(struct carto_touch *d, uint32_t raw, uint8_t valid,
                     uint8_t missed);

#endif // __STM32_CARTOGRAPHER_TOUCH_H
