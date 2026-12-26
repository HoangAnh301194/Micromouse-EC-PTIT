#ifndef DIAGONAL_TYPE6_CORE_H
#define DIAGONAL_TYPE6_CORE_H

#include <stdint.h>
#include "flash_legacy_types.h"
#include "longitudinal_cal_core.h"

#ifndef IR_CALIB_MAGIC
#define IR_CALIB_MAGIC 0xCAU
#endif

/*
 * Type6-inspired Diagonal Corridor Controller & Post-Corner Pose Anchor (Pure C).
 *
 * Sign conventions (matching MazePath / Mode 7 DIAG / PathMotion_StraightStep):
 *   - ADC input order: [0]=L45, [1]=R45, [2]=L0, [3]=R0, [4]=L90, [5]=R90.
 *   - cross_mm       : RIGHT-positive (+ = shifted toward Right posts, - = Left).
 *   - yaw_error_deg  : RIGHT-positive (CW heading error = start_yaw - yaw - hd).
 *   - correction_deg : Added to CCW target_yaw in DriveHeading_Steer():
 *                      +correction_deg steers LEFT (CCW), - steers RIGHT (CW).
 *   - delta_cross_mm : Added to caller's RIGHT-positive cross estimate
 *                      (shifts estimated pose (x,y) along right-normal).
 *   - delta_yaw_deg  : Added to caller's CCW yaw origin (start_yaw / north_yaw)
 *                      to cancel gyro / post-turn heading drift along corridor.
 *   - delta_along_mm : Added along forward tangent when a map-verified post
 *                      falling edge anchors longitudinal position (50% rule).
 */

#define DIAG_T6_HALF_PERIOD_MM   127.2792206f  /* 90 * sqrt(2) mm (L<->R post spacing) */
#define DIAG_T6_FULL_PERIOD_MM   254.5584412f  /* 180 * sqrt(2) mm (same-side spacing) */

typedef struct {
    uint16_t open_adc[6];         /* L45, R45, L0, R0, L90, R90 open baseline */
    uint16_t center_peak_adc[4];  /* L45, R45, L0, R0 peak ADC when centered (0 mm) */
    uint16_t post_on_adc[2];      /* L0, R0 hysteresis rising threshold for post pulse */
    uint16_t post_off_adc[2];     /* L0, R0 hysteresis falling threshold for post edge */
    uint16_t front_blank_adc[2];  /* L90, R90 threshold to blank same-side lateral IR */
    float scale_mm[4];            /* Logarithmic mm sensitivity for L45, R45, L0, R0 */
    uint8_t from_flash;           /* Bitmask: bit0=IR_CAL, bit1=DW_CENTER, bit2=LC_POST, bit3=FA */
} DiagT6_Calib;

typedef struct {
    uint32_t last_scan;
    /* L0/R0 post pulse detector (Step 2) */
    uint8_t post_seen_open[2];
    uint8_t post_open_cnt[2];
    uint8_t post_active[2];
    uint8_t post_hi_cnt[2];
    uint8_t post_lo_cnt[2];
    uint16_t post_peak_adc[2];
    float post_start_s[2];
    float post_peak_s[2];
    float post_fall_s[2];
    float post_peak_est_cross[2];
    float post_peak_cum_corr[2];

    /* Recent L45/R45 lead peak memory (32 mm ahead of L0/R0) */
    uint8_t lead45_seen_open[2];
    uint16_t lead45_peak_adc[2];
    float lead45_peak_s[2];

    /* Corridor anchor memory & bounded cumulative pose adjustments */
    float last_anchor_s;
    float last_anchor_meas_cross;
    float last_anchor_est_cross;
    float last_anchor_cum_corr;
    float phase_origin_s;         /* Locked modulo-127.28 mm post grid phase */
    uint8_t has_anchor;
    uint8_t has_phase_lock;
    uint8_t last_post_side;       /* 0=L, 1=R, 255=none */
    uint16_t post_count;

    float cum_cross_corr_mm;
    float cum_yaw_corr_deg;
    float cum_along_corr_mm;
    float filtered_push_mm;
} DiagT6_State;

typedef struct {
    /* Continuous Step 1 outputs */
    float d_err_mm[4];            /* Signed distance delta vs centered peak (<0 = closer) */
    float left_close_mm;          /* Rectified <= 0 mm when closer to Left post */
    float right_close_mm;         /* Rectified <= 0 mm when closer to Right post */
    float ir_cross_push_mm;       /* RIGHT-positive continuous push (+ steers Left) */
    float correction_deg;         /* Heading correction deg (+ steers Left / CCW) */
    float speed_scale;            /* 1.00 normal; gentle 0.80..1.00 only on <4mm hazard */

    /* Incremental pose updates for this tick (caller applies to (x,y), yaw0) */
    float delta_cross_mm;         /* Shift cross estimate (+ = right-normal) */
    float delta_yaw_deg;          /* Shift yaw origin (+ = CCW) to kill heading drift */
    float delta_along_mm;         /* Shift forward progress (+ = forward tangent) */

    /* Step 2 post event telemetry (non-zero on the tick a post falling edge fires) */
    uint8_t post_event_mask;      /* bit0 = Left post edge, bit1 = Right post edge */
    uint8_t post_side;            /* 0 = Left, 1 = Right */
    uint16_t post_peak_adc;
    float post_edge_s_mm;
    float post_width_mm;
    float post_meas_cross_mm;     /* True lateral offset measured at post tip (+R) */
    uint8_t front_blank_mask;     /* bit0 = Left blanked by L90, bit1 = Right by R90 */
    uint8_t conflict;
} DiagT6_Output;

/* Populate Fomex + white-post baseline defaults (matches DiagLut_Fomex + Mode 1). */
void DiagT6_DefaultCalib(DiagT6_Calib *cal);

/* Adapt baseline calibration to any competition/test map using stationary Mode 1
 * IR WALL/OPEN, optional Side Center (dw_l0/r0 > 0), optional LC Post Sweep,
 * and optional Front Center (fa_l90/r90 > 0). Zero diagonal ruler sweep needed. */
void DiagT6_BuildCalib(DiagT6_Calib *cal,
                       const IR_Simple_Calib_t *ir_cal,
                       uint16_t dw_center_l0,
                       uint16_t dw_center_r0,
                       const LC_Config *lc_cfg,
                       uint16_t fa_l90,
                       uint16_t fa_r90);

void DiagT6_Reset(DiagT6_State *st);

/* Execute 1 ms tick of Type6 diagonal corridor control + post-edge localization.
 * If has_expected_post_s != 0, expected_post_s_mm is used for map-verified 50%
 * longitudinal edge correction; otherwise Post #1 locks the 127.28 mm post grid
 * phase and subsequent posts apply bounded longitudinal phase-lock correction. */
DiagT6_Output DiagT6_Step(DiagT6_State *st,
                          const DiagT6_Calib *cal,
                          uint8_t ir_enabled,
                          uint32_t scan_count,
                          const uint16_t adc[6],
                          float distance_mm,
                          float remaining_mm,
                          float cross_mm,
                          float yaw_error_deg,
                          float gz_dps,
                          uint8_t has_expected_post_s,
                          float expected_post_s_mm);

#endif /* DIAGONAL_TYPE6_CORE_H */
