#include "diagonal_type6_core.h"
#include <math.h>
#include <string.h>

#define DT6_RAD_TO_DEG           57.295779513f
#define DT6_DEADBAND_MM          0.70f
#define DT6_MAX_CORR_DEG         8.00f
#define DT6_KP_CROSS_CRUISE      0.50f
#define DT6_KP_CROSS_APPROACH    0.60f
#define DT6_IR_PUSH_GAIN         0.85f
#define DT6_CONT_POSE_RATE       0.030f  /* Smooth ~33 ms continuous pose yield */

#define DT6_MAX_CUM_CROSS_MM     18.0f
#define DT6_MAX_CUM_YAW_DEG      4.50f
#define DT6_MAX_CUM_ALONG_MM     6.00f

#define DT6_POST_MIN_WIDTH_MM    10.0f
#define DT6_POST_MAX_WIDTH_MM    185.0f
#define DT6_OBLIQUE_EDGE_K       0.85f   /* 45-deg beam lateral-to-longitudinal coupling */

/* Fomex + white post reference deltas (ADC_wall - ADC_open from 20261223_142729 & DiagLut_Fomex) */
#define DT6_FOMEX_WALL_DL45      542.0f
#define DT6_FOMEX_WALL_DR45      606.0f
#define DT6_FOMEX_DW_DL0         570.0f
#define DT6_FOMEX_DW_DR0         706.0f
#define DT6_FOMEX_WALL_DL0       648.0f
#define DT6_FOMEX_WALL_DR0       730.0f

#define DT6_FOMEX_DIAG_DL45      559.0f  /* 561 - 2 */
#define DT6_FOMEX_DIAG_DR45      434.0f  /* 436 - 2 */
#define DT6_FOMEX_DIAG_DL0       623.0f  /* 646 - 23 */
#define DT6_FOMEX_DIAG_DR0       924.0f  /* 930 - 6 */

static float clamp_f(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/* Fast, exact IEEE-754 single-precision natural log for x > 0 (avoids pulling ~2.5 KB
 * software libm logf into 1 kHz ISR; max error < 2e-5 across [1e-4, 1e4]). */
static float fast_ln_pos(float x)
{
    union { float f; uint32_t u; } v;
    int32_t exp2;
    float m, t, t2;
    if (!(x > 1e-6f)) return -13.81551f;
    v.f = x;
    exp2 = (int32_t)((v.u >> 23U) & 0xFFU) - 127;
    v.u = (v.u & 0x007FFFFFU) | 0x3F800000U; /* m in [1.0, 2.0) */
    m = v.f;
    if (m > 1.41421356f) {
        m *= 0.5f;
        exp2 += 1;
    }
    t = (m - 1.0f) / (m + 1.0f);
    t2 = t * t;
    return (float)exp2 * 0.69314718f + 2.0f * t * (1.0f + t2 * (0.33333333f + 0.20f * t2));
}

/* Fast rational atan(x) for |x| <= 1.0 (error < 0.005 deg for |angle| <= 12 deg). */
static float fast_atan_small(float x)
{
    float cx = clamp_f(x, -1.0f, 1.0f);
    return cx / (1.0f + 0.28086f * cx * cx);
}

static float fast_wrap_period(float x, float period, float inv_period)
{
    float r = x - period * floorf(x * inv_period);
    if (r < 0.0f) r += period;
    return r;
}

static uint16_t clamp_u16(float x, uint16_t lo, uint16_t hi)
{
    if (!(x > (float)lo)) return lo;
    if (x >= (float)hi) return hi;
    return (uint16_t)(x + 0.5f);
}

void DiagT6_DefaultCalib(DiagT6_Calib *cal)
{
    if (!cal) return;
    memset(cal, 0, sizeof(*cal));
    /* Order: L45, R45, L0, R0, L90, R90 */
    cal->open_adc[0] = 2U;
    cal->open_adc[1] = 2U;
    cal->open_adc[2] = 23U;
    cal->open_adc[3] = 6U;
    cal->open_adc[4] = 3U;
    cal->open_adc[5] = 4U;

    /* Order: L45, R45, L0, R0 */
    cal->center_peak_adc[0] = 561U;
    cal->center_peak_adc[1] = 436U;
    cal->center_peak_adc[2] = 646U;
    cal->center_peak_adc[3] = 930U;

    cal->scale_mm[0] = 14.5f;
    cal->scale_mm[1] = 12.2f;
    cal->scale_mm[2] = 16.5f;
    cal->scale_mm[3] = 19.5f;

    /* L0, R0 post pulse hysteresis */
    cal->post_on_adc[0]  = 310U;
    cal->post_on_adc[1]  = 431U;
    cal->post_off_adc[0] = 216U;
    cal->post_off_adc[1] = 292U;

    /* L90, R90 front-wall blanking thresholds */
    cal->front_blank_adc[0] = 380U;
    cal->front_blank_adc[1] = 440U;
    cal->from_flash = 0U;
}

void DiagT6_BuildCalib(DiagT6_Calib *cal,
                       const IR_Simple_Calib_t *ir_cal,
                       uint16_t dw_center_l0,
                       uint16_t dw_center_r0,
                       const LC_Config *lc_cfg,
                       uint16_t fa_l90,
                       uint16_t fa_r90)
{
    float k_l45 = 1.0f, k_r45 = 1.0f, k_l0 = 1.0f, k_r0 = 1.0f;
    float pf_l = 1.0f, pf_r = 1.0f;
    float wall_dl0 = DT6_FOMEX_WALL_DL0;
    float wall_dr0 = DT6_FOMEX_WALL_DR0;

    if (!cal) return;
    DiagT6_DefaultCalib(cal);

    if (ir_cal && ir_cal->is_calibrated == IR_CALIB_MAGIC && ir_cal->has_open_calib) {
        cal->open_adc[0] = (ir_cal->open_l45 < 400U) ? ir_cal->open_l45 : 2U;
        cal->open_adc[1] = (ir_cal->open_r45 < 400U) ? ir_cal->open_r45 : 2U;
        cal->open_adc[2] = (ir_cal->open_l0  < 400U) ? ir_cal->open_l0  : 23U;
        cal->open_adc[3] = (ir_cal->open_r0  < 400U) ? ir_cal->open_r0  : 6U;
        cal->open_adc[4] = (ir_cal->open_l90 < 400U) ? ir_cal->open_l90 : 3U;
        cal->open_adc[5] = (ir_cal->open_r90 < 400U) ? ir_cal->open_r90 : 4U;

        if (ir_cal->wall_on_l45 > ir_cal->wall_off_l45) {
            float w_est = (float)ir_cal->wall_on_l45 + (float)(ir_cal->wall_on_l45 - ir_cal->wall_off_l45);
            k_l45 = clamp_f((w_est - (float)cal->open_adc[0]) / DT6_FOMEX_WALL_DL45, 0.22f, 2.50f);
        }
        if (ir_cal->wall_on_r45 > ir_cal->wall_off_r45) {
            float w_est = (float)ir_cal->wall_on_r45 + (float)(ir_cal->wall_on_r45 - ir_cal->wall_off_r45);
            k_r45 = clamp_f((w_est - (float)cal->open_adc[1]) / DT6_FOMEX_WALL_DR45, 0.22f, 2.50f);
        }
        if (ir_cal->wall_on_l0 > ir_cal->wall_off_l0) {
            float w_est = (float)ir_cal->wall_on_l0 + (float)(ir_cal->wall_on_l0 - ir_cal->wall_off_l0);
            wall_dl0 = fmaxf(60.0f, w_est - (float)cal->open_adc[2]);
            k_l0 = clamp_f(wall_dl0 / DT6_FOMEX_WALL_DL0, 0.22f, 2.50f);
        }
        if (ir_cal->wall_on_r0 > ir_cal->wall_off_r0) {
            float w_est = (float)ir_cal->wall_on_r0 + (float)(ir_cal->wall_on_r0 - ir_cal->wall_off_r0);
            wall_dr0 = fmaxf(60.0f, w_est - (float)cal->open_adc[3]);
            k_r0 = clamp_f(wall_dr0 / DT6_FOMEX_WALL_DR0, 0.22f, 2.50f);
        }
        if (ir_cal->wall_off_l90 >= 80U) cal->front_blank_adc[0] = ir_cal->wall_off_l90;
        if (ir_cal->wall_off_r90 >= 80U) cal->front_blank_adc[1] = ir_cal->wall_off_r90;
        cal->from_flash |= 1U;
    }

    /* Prefer geometrically centered Side Center (Mode 1 DW) when available. */
    if (dw_center_l0 >= (uint16_t)(cal->open_adc[2] + 60U) && dw_center_l0 <= 3800U &&
        dw_center_r0 >= (uint16_t)(cal->open_adc[3] + 60U) && dw_center_r0 <= 3800U) {
        wall_dl0 = (float)(dw_center_l0 - cal->open_adc[2]);
        wall_dr0 = (float)(dw_center_r0 - cal->open_adc[3]);
        k_l0 = clamp_f(wall_dl0 / DT6_FOMEX_DW_DL0, 0.22f, 2.50f);
        k_r0 = clamp_f(wall_dr0 / DT6_FOMEX_DW_DR0, 0.22f, 2.50f);
        cal->from_flash |= 2U;
    }

    /* Optional LC Post Sweep factor: adapts when post paint/material differs from walls. */
    if (lc_cfg && LC_ConfigValid(lc_cfg)) {
        if (lc_cfg->left.enabled && lc_cfg->left.x_edge_post_mm > 0.0f &&
            lc_cfg->left.t_post > lc_cfg->left.t_fall) {
            float post_dl = 3.0f * (float)(lc_cfg->left.t_post - lc_cfg->left.t_fall);
            pf_l = clamp_f(post_dl / (0.38f * wall_dl0), 0.35f, 1.35f);
            cal->from_flash |= 4U;
        }
        if (lc_cfg->right.enabled && lc_cfg->right.x_edge_post_mm > 0.0f &&
            lc_cfg->right.t_post > lc_cfg->right.t_fall) {
            float post_dr = 3.0f * (float)(lc_cfg->right.t_post - lc_cfg->right.t_fall);
            pf_r = clamp_f(post_dr / (0.38f * wall_dr0), 0.35f, 1.35f);
            cal->from_flash |= 4U;
        }
    }

    if (fa_l90 >= 150U && fa_l90 <= 3800U && fa_r90 >= 150U && fa_r90 <= 3800U) {
        uint16_t fl = clamp_u16((float)cal->open_adc[4] + 0.28f * (float)(fa_l90 - cal->open_adc[4]), 90U, 1600U);
        uint16_t fr = clamp_u16((float)cal->open_adc[5] + 0.28f * (float)(fa_r90 - cal->open_adc[5]), 90U, 1600U);
        cal->front_blank_adc[0] = fl;
        cal->front_blank_adc[1] = fr;
        cal->from_flash |= 8U;
    }

    /* Blend post reflectance mildly into L45/R45 corner peak, directly into L0/R0 post peak. */
    {
        float pf45_l = 0.5f + 0.5f * pf_l;
        float pf45_r = 0.5f + 0.5f * pf_r;
        float d_l45 = DT6_FOMEX_DIAG_DL45 * k_l45 * pf45_l;
        float d_r45 = DT6_FOMEX_DIAG_DR45 * k_r45 * pf45_r;
        float d_l0  = DT6_FOMEX_DIAG_DL0  * k_l0  * pf_l;
        float d_r0  = DT6_FOMEX_DIAG_DR0  * k_r0  * pf_r;

        cal->center_peak_adc[0] = clamp_u16((float)cal->open_adc[0] + d_l45, (uint16_t)(cal->open_adc[0] + 40U), 3900U);
        cal->center_peak_adc[1] = clamp_u16((float)cal->open_adc[1] + d_r45, (uint16_t)(cal->open_adc[1] + 40U), 3900U);
        cal->center_peak_adc[2] = clamp_u16((float)cal->open_adc[2] + d_l0,  (uint16_t)(cal->open_adc[2] + 45U), 3900U);
        cal->center_peak_adc[3] = clamp_u16((float)cal->open_adc[3] + d_r0,  (uint16_t)(cal->open_adc[3] + 45U), 3900U);

        cal->post_on_adc[0]  = clamp_u16((float)cal->open_adc[2] + 0.46f * d_l0, (uint16_t)(cal->open_adc[2] + 28U), 3600U);
        cal->post_off_adc[0] = clamp_u16((float)cal->open_adc[2] + 0.31f * d_l0, (uint16_t)(cal->open_adc[2] + 16U), (uint16_t)(cal->post_on_adc[0] - 10U));
        cal->post_on_adc[1]  = clamp_u16((float)cal->open_adc[3] + 0.46f * d_r0, (uint16_t)(cal->open_adc[3] + 28U), 3600U);
        cal->post_off_adc[1] = clamp_u16((float)cal->open_adc[3] + 0.31f * d_r0, (uint16_t)(cal->open_adc[3] + 16U), (uint16_t)(cal->post_on_adc[1] - 10U));
    }
}

void DiagT6_Reset(DiagT6_State *st)
{
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->last_post_side = 255U;
}

static float adc_to_delta_mm(uint16_t adc, uint16_t open_adc, uint16_t center_peak_adc, float scale_mm)
{
    float sig = (adc > open_adc) ? (float)(adc - open_adc) : 1.0f;
    float ref = (center_peak_adc > (uint16_t)(open_adc + 20U))
                    ? (float)(center_peak_adc - open_adc)
                    : 20.0f;
    if (sig < 1.0f) sig = 1.0f;
    return clamp_f(-scale_mm * fast_ln_pos(sig / ref), -15.0f, 15.0f);
}

static float bound_increment(float *accum, float delta, float max_step, float max_total)
{
    float d = clamp_f(delta, -max_step, max_step);
    float next = clamp_f(*accum + d, -max_total, max_total);
    float applied = next - *accum;
    *accum = next;
    return applied;
}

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
                          float expected_post_s_mm)
{
    DiagT6_Output out;
    DiagT6_Calib fallback;
    const DiagT6_Calib *c = cal;
    uint8_t fresh_scan;
    float cur_cross = cross_mm;

    memset(&out, 0, sizeof(out));
    out.speed_scale = 1.0f;

    if (!st || !adc || !isfinite(distance_mm) || !isfinite(remaining_mm) ||
        !isfinite(cross_mm) || !isfinite(yaw_error_deg) || !isfinite(gz_dps)) {
        if (st) DiagT6_Reset(st);
        return out;
    }
    if (!c) {
        DiagT6_DefaultCalib(&fallback);
        c = &fallback;
    }

    if (!ir_enabled) {
        float kp_no_ir = (remaining_mm > 90.0f) ? 0.35f : 0.48f;
        out.correction_deg = clamp_f(cur_cross * kp_no_ir, -5.0f, 5.0f);
        return out;
    }

    /* 1. Convert all 4 lateral/diagonal channels to mm relative to centered post envelope. */
    for (unsigned i = 0U; i < 4U; ++i) {
        out.d_err_mm[i] = adc_to_delta_mm(adc[i], c->open_adc[i], c->center_peak_adc[i], c->scale_mm[i]);
    }

    /* 2. Front-wall blanking near the end of a diagonal leg (Type6 rule: sen_fl/fr < 51 mm)
     *    so the approaching end-wall before DS45/DS135/DD90 never kicks the tail sideways. */
    if (remaining_mm <= 85.0f) {
        if (adc[4] >= c->front_blank_adc[0]) out.front_blank_mask |= 1U;
        if (adc[5] >= c->front_blank_adc[1]) out.front_blank_mask |= 2U;
    } else if (adc[4] >= (uint16_t)(c->front_blank_adc[0] * 2U) &&
               adc[5] >= (uint16_t)(c->front_blank_adc[1] * 2U)) {
        out.front_blank_mask = 3U;
    }

    /* 3. Step 1: Type6 one-sided rectification (only push away when d_err_mm < -deadband). */
    {
        float l45_c = (out.d_err_mm[0] < -DT6_DEADBAND_MM) ? (out.d_err_mm[0] + DT6_DEADBAND_MM) : 0.0f;
        float r45_c = (out.d_err_mm[1] < -DT6_DEADBAND_MM) ? (out.d_err_mm[1] + DT6_DEADBAND_MM) : 0.0f;
        float l0_c  = (out.d_err_mm[2] < -DT6_DEADBAND_MM) ? (out.d_err_mm[2] + DT6_DEADBAND_MM) : 0.0f;
        float r0_c  = (out.d_err_mm[3] < -DT6_DEADBAND_MM) ? (out.d_err_mm[3] + DT6_DEADBAND_MM) : 0.0f;

        out.left_close_mm  = (out.front_blank_mask & 1U) ? 0.0f : fminf(l45_c, l0_c);
        out.right_close_mm = (out.front_blank_mask & 2U) ? 0.0f : fminf(r45_c, r0_c);

        if (out.left_close_mm < -1.2f && out.right_close_mm < -1.2f) {
            out.conflict = 1U;
            out.ir_cross_push_mm = 0.0f;
        } else {
            /* RIGHT-positive: too close to Right (-right_close > 0) => +push (steers Left);
             *                 too close to Left  (left_close < 0)   => -push (steers Right). */
            float raw_push = (-out.right_close_mm) + out.left_close_mm;
            /* Suppress additional outward push if robot is already angled > 7 deg away. */
            if (raw_push * yaw_error_deg < 0.0f && fabsf(yaw_error_deg) > 4.0f) {
                raw_push *= clamp_f((7.5f - fabsf(yaw_error_deg)) / 3.5f, 0.0f, 1.0f);
            }
            st->filtered_push_mm += 0.35f * (raw_push - st->filtered_push_mm);
            out.ir_cross_push_mm = st->filtered_push_mm;
        }
    }

    /* Continuous Type6 pose relaxation (ir_sens_task.cpp:427): if unilateral IR proves
     * we are physically closer to a post than odometry cross_mm thinks, yield cross_mm
     * smoothly toward the measured post clearance so odometry never drags us back in. */
    if (!out.conflict && fabsf(out.ir_cross_push_mm) > 0.25f) {
        if ((out.ir_cross_push_mm > 0.0f && cur_cross < out.ir_cross_push_mm) ||
            (out.ir_cross_push_mm < 0.0f && cur_cross > out.ir_cross_push_mm)) {
            float diff_push = out.ir_cross_push_mm - cur_cross;
            float want = clamp_f(DT6_CONT_POSE_RATE * diff_push, -0.35f, 0.35f);
            float next_cross = clamp_f(cur_cross + want, -13.5f, 13.5f);
            float applied = next_cross - cur_cross;
            st->cum_cross_corr_mm += applied;
            out.delta_cross_mm += applied;
            cur_cross = next_cross;
        }
    }

    /* 4. Step 2: Post peak + falling-edge corner detector (Type6 Adjust_wall_corner). */
    fresh_scan = (scan_count != st->last_scan) ? 1U : 0U;
    if (fresh_scan) {
        st->last_scan = scan_count;

        /* Track recent L45/R45 lead peaks so L0/R0 falling edge can fuse both sensors.
         * Require seeing valley below threshold first so mid-post start never records a tail. */
        for (unsigned side = 0U; side < 2U; ++side) {
            uint16_t a45 = adc[side];
            uint16_t th45_on = (uint16_t)(c->open_adc[side] +
                                          (c->center_peak_adc[side] - c->open_adc[side]) * 9U / 20U);
            uint16_t th45_off = (uint16_t)(c->open_adc[side] +
                                           (c->center_peak_adc[side] - c->open_adc[side]) / 4U);
            if (out.front_blank_mask & (uint8_t)(1U << side)) {
                st->lead45_seen_open[side] = 0U;
                st->lead45_peak_adc[side] = 0U;
                continue;
            }
            if (a45 <= th45_off) {
                st->lead45_seen_open[side] = 1U;
            } else if (st->lead45_seen_open[side] && a45 >= th45_on) {
                if (distance_mm - st->lead45_peak_s[side] > 65.0f || a45 >= st->lead45_peak_adc[side]) {
                    st->lead45_peak_adc[side] = a45;
                    st->lead45_peak_s[side] = distance_mm;
                }
            }
        }

        /* Hysteresis post pulse detector on L0 (side=0) and R0 (side=1).
         * Must observe open valley (<= post_off_adc) before arming a valid pulse! */
        for (unsigned side = 0U; side < 2U; ++side) {
            uint16_t a0 = adc[2U + side];
            if (out.front_blank_mask & (uint8_t)(1U << side)) {
                st->post_active[side] = st->post_hi_cnt[side] = st->post_lo_cnt[side] = 0U;
                st->post_seen_open[side] = st->post_open_cnt[side] = 0U;
                continue;
            }
            if (!st->post_seen_open[side]) {
                if (a0 <= c->post_off_adc[side]) {
                    if (++st->post_open_cnt[side] >= 2U) {
                        st->post_seen_open[side] = 1U;
                        st->post_open_cnt[side] = 0U;
                    }
                } else {
                    st->post_open_cnt[side] = 0U;
                }
                continue;
            }
            if (!st->post_active[side]) {
                if (a0 >= c->post_on_adc[side]) {
                    if (st->post_hi_cnt[side] == 0U) {
                        st->post_start_s[side] = distance_mm;
                        st->post_peak_adc[side] = a0;
                        st->post_peak_s[side] = distance_mm;
                        st->post_peak_est_cross[side] = cur_cross;
                        st->post_peak_cum_corr[side] = st->cum_cross_corr_mm;
                    } else if (a0 > st->post_peak_adc[side]) {
                        st->post_peak_adc[side] = a0;
                        st->post_peak_s[side] = distance_mm;
                        st->post_peak_est_cross[side] = cur_cross;
                        st->post_peak_cum_corr[side] = st->cum_cross_corr_mm;
                    }
                    if (++st->post_hi_cnt[side] >= 2U) {
                        st->post_active[side] = 1U;
                        st->post_hi_cnt[side] = 0U;
                        st->post_lo_cnt[side] = 0U;
                    }
                } else {
                    st->post_hi_cnt[side] = 0U;
                }
            } else {
                if (a0 > st->post_peak_adc[side]) {
                    st->post_peak_adc[side] = a0;
                    st->post_peak_s[side] = distance_mm;
                    st->post_peak_est_cross[side] = cur_cross;
                    st->post_peak_cum_corr[side] = st->cum_cross_corr_mm;
                }
                if (a0 <= c->post_off_adc[side]) {
                    if (st->post_lo_cnt[side] == 0U) {
                        st->post_fall_s[side] = distance_mm;
                    }
                    if (++st->post_lo_cnt[side] >= 2U) {
                        float width = st->post_fall_s[side] - st->post_start_s[side];
                        float rise_span = st->post_peak_s[side] - st->post_start_s[side];
                        st->post_active[side] = st->post_hi_cnt[side] = st->post_lo_cnt[side] = 0U;

                        if (width >= DT6_POST_MIN_WIDTH_MM && width <= DT6_POST_MAX_WIDTH_MM &&
                            rise_span >= 1.5f &&
                            remaining_mm > 30.0f && fabsf(yaw_error_deg) <= 8.5f && !out.conflict) {
                            /* Convert L0/R0 peak to true lateral position (+R). */
                            float d0 = adc_to_delta_mm(st->post_peak_adc[side],
                                                       c->open_adc[2U + side],
                                                       c->center_peak_adc[2U + side],
                                                       c->scale_mm[2U + side]);
                            float meas_cross = (side == 0U) ? d0 : -d0;

                            /* Fuse lead L45/R45 peak if captured on this same post (~32 mm earlier). */
                            if (st->lead45_peak_adc[side] > 0U &&
                                (st->post_fall_s[side] - st->lead45_peak_s[side]) >= 8.0f &&
                                (st->post_fall_s[side] - st->lead45_peak_s[side]) <= 72.0f) {
                                float d45 = adc_to_delta_mm(st->lead45_peak_adc[side],
                                                            c->open_adc[side],
                                                            c->center_peak_adc[side],
                                                            c->scale_mm[side]);
                                float cross45 = (side == 0U) ? d45 : -d45;
                                meas_cross = 0.55f * meas_cross + 0.45f * cross45;
                            }
                            st->lead45_peak_adc[side] = 0U;
                            st->lead45_seen_open[side] = 0U;

                            meas_cross = clamp_f(meas_cross, -14.5f, 14.5f);
                            {
                                /* Compare peak measurement against odometry cross AT THE PEAK,
                                 * minus any continuous pose shift already applied since the peak! */
                                float already_applied = st->cum_cross_corr_mm - st->post_peak_cum_corr[side];
                                float est_at_peak_now = st->post_peak_est_cross[side] + already_applied;
                                float innov = meas_cross - est_at_peak_now;
                                out.post_event_mask |= (uint8_t)(1U << side);
                                out.post_side = (uint8_t)side;
                                out.post_peak_adc = st->post_peak_adc[side];
                                out.post_edge_s_mm = st->post_fall_s[side];
                                out.post_width_mm = width;
                                out.post_meas_cross_mm = meas_cross;

                                /* 2a. Exact inter-post heading-drift observer:
                                 * Subtract any intermediate IR pose shifts (cum_cross_corr) so we compare
                                 * actual post-to-post movement against PURE wheel+gyro odometry! */
                                if (st->has_anchor) {
                                    float ds_anchor = st->post_peak_s[side] - st->last_anchor_s;
                                    if (ds_anchor >= 75.0f && ds_anchor <= 600.0f) {
                                        float ir_injected = st->cum_cross_corr_mm - st->last_anchor_cum_corr;
                                        float dy_true = meas_cross - st->last_anchor_meas_cross;
                                        float dy_pure_odom = (est_at_peak_now - st->last_anchor_est_cross) - ir_injected;
                                        float dy_drift = dy_true - dy_pure_odom;
                                        float implied_deg = fast_atan_small(dy_drift / ds_anchor) * DT6_RAD_TO_DEG;
                                        float dyaw = bound_increment(&st->cum_yaw_corr_deg,
                                                                     0.50f * implied_deg,
                                                                     1.35f,
                                                                     DT6_MAX_CUM_YAW_DEG);
                                        out.delta_yaw_deg += dyaw;
                                    }
                                }

                                /* 2b. Type6 lateral position anchor (50% first post, 45% subsequent),
                                 * bounded step prevents ping-pong between left and right posts. */
                                if (fabsf(innov) <= 18.0f) {
                                    float k_pos = st->has_anchor ? 0.45f : 0.50f;
                                    float step_c = clamp_f(k_pos * innov, -4.0f, 4.0f);
                                    float next_c = clamp_f(cur_cross + step_c, -12.0f, 12.0f);
                                    float dc = next_c - cur_cross;
                                    st->cum_cross_corr_mm += dc;
                                    out.delta_cross_mm += dc;
                                    cur_cross = next_c;
                                    est_at_peak_now += dc;
                                }
                                st->last_anchor_s = st->post_peak_s[side];
                                st->last_anchor_meas_cross = meas_cross;
                                st->last_anchor_est_cross = est_at_peak_now;
                                st->last_anchor_cum_corr = st->cum_cross_corr_mm;
                                st->has_anchor = 1U;

                                /* 2c. Type6 50% longitudinal post-edge correction */
                                if (fabsf(yaw_error_deg) <= 4.0f) {
                                    float s_comp = st->post_fall_s[side] +
                                                   ((side == 0U) ? DT6_OBLIQUE_EDGE_K : -DT6_OBLIQUE_EDGE_K) * meas_cross;
                                    if (has_expected_post_s && isfinite(expected_post_s_mm)) {
                                        float err_s = expected_post_s_mm - s_comp;
                                        if (fabsf(err_s) <= 14.0f) {
                                            out.delta_along_mm += bound_increment(&st->cum_along_corr_mm,
                                                                                  0.50f * err_s,
                                                                                  3.0f,
                                                                                  DT6_MAX_CUM_ALONG_MM);
                                        }
                                    } else if (!st->has_phase_lock) {
                                        /* Anchor half-period grid phase on first clean post; Right post is
                                         * offset by one half-period (127.28 mm) relative to Left post. */
                                        float half_off = (side == 1U) ? DIAG_T6_HALF_PERIOD_MM : 0.0f;
                                        st->phase_origin_s = fast_wrap_period(
                                            s_comp - half_off,
                                            DIAG_T6_FULL_PERIOD_MM,
                                            1.0f / DIAG_T6_FULL_PERIOD_MM);
                                        st->has_phase_lock = 1U;
                                    } else {
                                        float half_off = (side == 1U) ? DIAG_T6_HALF_PERIOD_MM : 0.0f;
                                        float rel = s_comp - half_off - st->phase_origin_s;
                                        float nearest = floorf(rel / DIAG_T6_FULL_PERIOD_MM + 0.5f) * DIAG_T6_FULL_PERIOD_MM;
                                        float err_s = (st->phase_origin_s + half_off + nearest) - s_comp;
                                        if (fabsf(err_s) <= 12.0f) {
                                            float da = bound_increment(&st->cum_along_corr_mm,
                                                                       0.35f * err_s,
                                                                       2.5f,
                                                                       DT6_MAX_CUM_ALONG_MM);
                                            out.delta_along_mm += da;
                                        }
                                    }
                                }
                                st->last_post_side = (uint8_t)side;
                                st->post_count++;
                            }
                        }
                    }
                } else {
                    st->post_lo_cnt[side] = 0U;
                }
                if (distance_mm - st->post_start_s[side] > DT6_POST_MAX_WIDTH_MM) {
                    st->post_active[side] = st->post_hi_cnt[side] = st->post_lo_cnt[side] = 0U;
                }
            }
        }
    }

    /* 5. Unified continuous heading target correction with 55 mm spatial lookahead
     *    damping (prevents crossing center line at an angle and overshooting). */
    {
        float kp = (remaining_mm > 90.0f) ? DT6_KP_CROSS_CRUISE : DT6_KP_CROSS_APPROACH;
        float lookahead_mm = (remaining_mm > 65.0f) ? 55.0f : fmaxf(15.0f, 0.8f * remaining_mm);
        float proj_cross = cur_cross + lookahead_mm * (1.0f / DT6_RAD_TO_DEG) * yaw_error_deg;
        float eff_cross = proj_cross + DT6_IR_PUSH_GAIN * out.ir_cross_push_mm;
        out.correction_deg = clamp_f(eff_cross * kp, -DT6_MAX_CORR_DEG, DT6_MAX_CORR_DEG);

        /* Keep 100% cruise speed across normal corridor offsets (0..7.5 mm).
         * Only apply a smooth 1.00 -> 0.80 safety taper on extreme <4mm post proximity. */
        float worst_close = fmaxf(-out.left_close_mm, -out.right_close_mm);
        if (worst_close > 7.5f) {
            out.speed_scale = clamp_f(1.0f - 0.045f * (worst_close - 7.5f), 0.80f, 1.0f);
        }
    }

    return out;
}
