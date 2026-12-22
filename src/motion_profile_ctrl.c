#include "motion_profile_ctrl.h"

#include <math.h>
#include <string.h>

#define MPROF_PI 3.14159265358979323846f

static int16_t Abs16(int16_t v)
{
    return (v < 0) ? (int16_t)(-v) : v;
}

static float ClampF(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float WrapRad(float r)
{
    while (r > MPROF_PI) r -= 2.0f * MPROF_PI;
    while (r < -MPROF_PI) r += 2.0f * MPROF_PI;
    return r;
}

void MProf_DefaultParams(MProfParams *p)
{
    if (!p) return;
    p->meters_per_count = 0.000397079f; /* pi * 0.034 / 269 */

    p->max_linear_accel_m_s2 = 3.20f;
    p->max_lat_accel_m_s2 = 2.70f;
    p->max_yaw_accel_rad_s2 = 45.0f;

    p->kp_pos_m_s_per_m = 9.00f;
    p->kp_lat_rad_per_m2 = 14.0f;
    p->kp_yaw_straight = 5.50f;
    p->kp_yaw_pivot = 7.50f;
    p->kp_pos_pivot = 5.00f;

    p->max_v_corr_m_s = 0.30f;
    p->max_w_corr_rad_s = 4.50f;
    p->max_v_settle_m_s = 0.35f;
    p->max_w_settle_rad_s = 5.00f;

    p->settle_entry_dist_m = 0.010f;    /* 10 mm (gentle trim for 2-Box overshoot) */
    p->settle_entry_yaw_rad = 0.030f;   /* ~1.7 deg */
    p->pos_tol_m = 0.002f;              /* 2.0 mm */
    p->yaw_tol_rad = 0.014f;            /* ~0.8 deg */
    p->v_stop_tol_m_s = 0.035f;
    p->w_stop_tol_rad_s = 0.16f;
    p->settle_hold_ticks = 30U;
    p->settle_timeout_ms = 240U;

    p->error_limit = 1000U;
}

void MProf_Init(MProfState *st, const MProfParams *params, const InvDynParams *inner_params)
{
    if (!st) return;
    memset(st, 0, sizeof(*st));
    if (params) {
        st->params = *params;
    } else {
        MProf_DefaultParams(&st->params);
    }
    InvDyn_Init(&st->inner, inner_params);
    MProf_Reset(st);
}

void MProf_Reset(MProfState *st)
{
    if (!st) return;
    InvDyn_Reset(&st->inner);
    memset(&st->pose, 0, sizeof(st->pose));
    st->primitive = MPROF_PRIM_IDLE;
    st->phase = MPROF_PHASE_IDLE;
    st->status = MPROF_STATUS_IDLE;
    st->s_ref_m = 0.0f;
    st->x_ref_m = 0.0f;
    st->y_ref_m = 0.0f;
    st->theta_ref_rad = 0.0f;
    st->v_prof_m_s = 0.0f;
    st->w_prof_rad_s = 0.0f;
    st->ext_e_lat_m = 0.0f;
    st->ext_e_theta_rad = 0.0f;
    st->ext_weight = 0.0f;
    st->settle_ok_ticks = 0U;
    st->settle_elapsed_ms = 0U;
    st->hold_remaining_ms = 0U;
    st->error_counter = 0;
}

void MProf_SetWallCorrection(MProfState *st, float e_lat_m, float e_theta_rad, float weight)
{
    if (!st || !isfinite(e_lat_m) || !isfinite(e_theta_rad) || !isfinite(weight)) return;
    st->ext_e_lat_m = e_lat_m;
    st->ext_e_theta_rad = e_theta_rad;
    st->ext_weight = ClampF(weight, 0.0f, 1.0f);
}

static void SeedPoseEx(MProfState *st,
                       int32_t cnt_l,
                       int32_t cnt_r,
                       float yaw_rad,
                       float ref_yaw_rad,
                       uint8_t reset_inner)
{
    if (reset_inner) {
        InvDyn_Reset(&st->inner);
    }
    st->pose.start_cnt_l = cnt_l;
    st->pose.start_cnt_r = cnt_r;
    st->pose.prev_dl = 0;
    st->pose.prev_dr = 0;
    st->pose.prev_raw_yaw_rad = yaw_rad;
    st->pose.init_theta_rad = ref_yaw_rad;
    st->pose.s_meas_m = 0.0f;
    st->pose.x_meas_m = 0.0f;
    st->pose.y_meas_m = 0.0f;
    st->pose.theta_meas_rad = reset_inner ? 0.0f : WrapRad(yaw_rad - ref_yaw_rad);

    st->s_ref_m = 0.0f;
    st->x_ref_m = 0.0f;
    st->y_ref_m = 0.0f;
    st->theta_ref_rad = 0.0f;
    st->v_prof_m_s = 0.0f;
    st->w_prof_rad_s = 0.0f;
    st->settle_ok_ticks = 0U;
    st->settle_elapsed_ms = 0U;
    st->error_counter = 0;
}

static void SeedPose(MProfState *st, int32_t cnt_l, int32_t cnt_r, float yaw_rad)
{
    SeedPoseEx(st, cnt_l, cnt_r, yaw_rad, yaw_rad, 1U);
}

static uint8_t StartStraightInternal(MProfState *st,
                                     int32_t cur_cnt_l,
                                     int32_t cur_cnt_r,
                                     float cur_yaw_rad,
                                     float ref_yaw_rad,
                                     uint8_t reset_inner,
                                     float dist_m,
                                     float v_start_m_s,
                                     float v_max_m_s,
                                     float v_end_m_s,
                                     float accel_m_s2,
                                     float decel_m_s2)
{
    if (!st || !isfinite(cur_yaw_rad) || !isfinite(ref_yaw_rad) ||
        !isfinite(dist_m) || fabsf(dist_m) < 1e-4f ||
        !isfinite(v_start_m_s) || !isfinite(v_max_m_s) || !isfinite(v_end_m_s) ||
        !isfinite(accel_m_s2) || !isfinite(decel_m_s2) ||
        v_max_m_s <= 0.02f || v_start_m_s < 0.0f || v_end_m_s < 0.0f ||
        accel_m_s2 <= 0.05f || decel_m_s2 <= 0.05f) {
        if (st) st->status = MPROF_STATUS_FAULT_ARG;
        return 0U;
    }
    SeedPoseEx(st, cur_cnt_l, cur_cnt_r, cur_yaw_rad, ref_yaw_rad, reset_inner);
    st->primitive = MPROF_PRIM_STRAIGHT;
    st->phase = MPROF_PHASE_CRUISE;
    st->status = MPROF_STATUS_RUNNING;
    st->target_dist_m = dist_m;
    st->target_yaw_rad = 0.0f;
    st->v_max_m_s = v_max_m_s;
    st->v_end_m_s = (v_end_m_s <= v_max_m_s) ? v_end_m_s : v_max_m_s;
    st->a_acc_m_s2 = ClampF(accel_m_s2, 0.1f, st->params.max_linear_accel_m_s2);
    st->a_dec_m_s2 = ClampF(decel_m_s2, 0.1f, st->params.max_linear_accel_m_s2 * 1.25f);
    st->v_prof_m_s = ClampF(v_start_m_s, 0.0f, v_max_m_s);
    st->stop_at_end = (st->v_end_m_s <= 1e-4f) ? 1U : 0U;
    return 1U;
}

uint8_t MProf_StartStraight(MProfState *st,
                            int32_t cur_cnt_l,
                            int32_t cur_cnt_r,
                            float cur_yaw_rad,
                            float dist_m,
                            float v_start_m_s,
                            float v_max_m_s,
                            float v_end_m_s,
                            float accel_m_s2,
                            float decel_m_s2)
{
    return StartStraightInternal(st, cur_cnt_l, cur_cnt_r, cur_yaw_rad, cur_yaw_rad, 1U,
                                 dist_m, v_start_m_s, v_max_m_s, v_end_m_s,
                                 accel_m_s2, decel_m_s2);
}

uint8_t MProf_ChainStraight(MProfState *st,
                            int32_t cur_cnt_l,
                            int32_t cur_cnt_r,
                            float cur_yaw_rad,
                            float ref_yaw_rad,
                            float dist_m,
                            float v_start_m_s,
                            float v_max_m_s,
                            float v_end_m_s,
                            float accel_m_s2,
                            float decel_m_s2)
{
    return StartStraightInternal(st, cur_cnt_l, cur_cnt_r, cur_yaw_rad, ref_yaw_rad, 0U,
                                 dist_m, v_start_m_s, v_max_m_s, v_end_m_s,
                                 accel_m_s2, decel_m_s2);
}

uint8_t MProf_StartPivot(MProfState *st,
                         int32_t cur_cnt_l,
                         int32_t cur_cnt_r,
                         float cur_yaw_rad,
                         float delta_yaw_rad,
                         float w_max_rad_s,
                         float alpha_acc_rad_s2,
                         float alpha_dec_rad_s2)
{
    if (!st || !isfinite(cur_yaw_rad) || !isfinite(delta_yaw_rad) ||
        fabsf(delta_yaw_rad) < 1e-3f || !isfinite(w_max_rad_s) ||
        !isfinite(alpha_acc_rad_s2) || !isfinite(alpha_dec_rad_s2) ||
        w_max_rad_s <= 0.1f || alpha_acc_rad_s2 <= 0.5f || alpha_dec_rad_s2 <= 0.5f) {
        if (st) st->status = MPROF_STATUS_FAULT_ARG;
        return 0U;
    }
    SeedPose(st, cur_cnt_l, cur_cnt_r, cur_yaw_rad);
    st->primitive = MPROF_PRIM_PIVOT;
    st->phase = MPROF_PHASE_TURN;
    st->status = MPROF_STATUS_RUNNING;
    st->target_dist_m = 0.0f;
    st->target_yaw_rad = delta_yaw_rad;
    st->w_max_rad_s = w_max_rad_s;
    st->alpha_acc_rad_s2 = ClampF(alpha_acc_rad_s2, 1.0f, st->params.max_yaw_accel_rad_s2);
    st->alpha_dec_rad_s2 = ClampF(alpha_dec_rad_s2, 1.0f, st->params.max_yaw_accel_rad_s2 * 1.25f);
    st->stop_at_end = 1U;
    return 1U;
}

static uint8_t StartArcInternal(MProfState *st,
                                int32_t cur_cnt_l,
                                int32_t cur_cnt_r,
                                float cur_yaw_rad,
                                float ref_yaw_rad,
                                uint8_t reset_inner,
                                float entry_m,
                                float delta_yaw_rad,
                                float r_min_m,
                                float exit_m,
                                float v_turn_m_s,
                                float accel_m_s2,
                                uint8_t stop_at_end)
{
    float v_lat_cap;
    float v_eff;
    float abs_yaw;
    float w_peak_abs;
    float t_turn;
    float alpha_peak;

    if (!st || !isfinite(cur_yaw_rad) || !isfinite(ref_yaw_rad) ||
        !isfinite(entry_m) || !isfinite(delta_yaw_rad) ||
        !isfinite(r_min_m) || !isfinite(exit_m) || !isfinite(v_turn_m_s) || !isfinite(accel_m_s2) ||
        entry_m < 0.0f || exit_m < 0.0f || fabsf(delta_yaw_rad) < 0.05f ||
        r_min_m < 0.025f || v_turn_m_s <= 0.05f || accel_m_s2 <= 0.1f) {
        if (st) st->status = MPROF_STATUS_FAULT_ARG;
        return 0U;
    }
    SeedPoseEx(st, cur_cnt_l, cur_cnt_r, cur_yaw_rad, ref_yaw_rad, reset_inner);

    /* Enforce friction-circle lateral acceleration cap: v^2 / R_min <= max_lat_accel */
    v_lat_cap = sqrtf(st->params.max_lat_accel_m_s2 * r_min_m);
    v_eff = (v_turn_m_s < v_lat_cap) ? v_turn_m_s : v_lat_cap;

    /* Raised-cosine bell omega(t) = w_peak * sin^2(pi * t / T):
     *   integral = 0.5 * w_peak * T = delta_yaw
     *   instantaneous min radius at peak = v_eff / |w_peak| = r_min_m => |w_peak| = v_eff / r_min_m
     *   peak |alpha| = |w_peak| * pi / T */
    abs_yaw = fabsf(delta_yaw_rad);
    w_peak_abs = v_eff / r_min_m;
    t_turn = (2.0f * abs_yaw) / w_peak_abs;
    alpha_peak = (w_peak_abs * MPROF_PI) / t_turn;
    if (alpha_peak > st->params.max_yaw_accel_rad_s2) {
        /* Widen turn duration so peak angular accel obeys max_yaw_accel_rad_s2 */
        t_turn = sqrtf((2.0f * MPROF_PI * abs_yaw) / st->params.max_yaw_accel_rad_s2);
        w_peak_abs = (2.0f * abs_yaw) / t_turn;
    }

    st->primitive = MPROF_PRIM_ARC;
    st->phase = (entry_m > 1e-4f) ? MPROF_PHASE_ENTRY : MPROF_PHASE_TURN;
    st->status = MPROF_STATUS_RUNNING;
    st->entry_m = entry_m;
    st->exit_m = exit_m;
    st->target_yaw_rad = delta_yaw_rad;
    st->v_max_m_s = v_eff;
    st->v_end_m_s = stop_at_end ? 0.0f : v_eff;
    st->a_acc_m_s2 = ClampF(accel_m_s2, 0.2f, st->params.max_linear_accel_m_s2);
    st->a_dec_m_s2 = st->a_acc_m_s2;
    st->turn_duration_s = t_turn;
    st->turn_elapsed_s = 0.0f;
    st->turn_w_peak_rad_s = (delta_yaw_rad >= 0.0f) ? w_peak_abs : -w_peak_abs;
    st->arc_stage_start_s_m = 0.0f;
    st->v_prof_m_s = stop_at_end ? 0.0f : v_eff; /* Start from rest if standalone bounded test */
    st->stop_at_end = stop_at_end ? 1U : 0U;
    return 1U;
}

uint8_t MProf_StartArc(MProfState *st,
                       int32_t cur_cnt_l,
                       int32_t cur_cnt_r,
                       float cur_yaw_rad,
                       float entry_m,
                       float delta_yaw_rad,
                       float r_min_m,
                       float exit_m,
                       float v_turn_m_s,
                       float accel_m_s2,
                       uint8_t stop_at_end)
{
    return StartArcInternal(st, cur_cnt_l, cur_cnt_r, cur_yaw_rad, cur_yaw_rad, 1U,
                            entry_m, delta_yaw_rad, r_min_m, exit_m,
                            v_turn_m_s, accel_m_s2, stop_at_end);
}

uint8_t MProf_ChainArc(MProfState *st,
                       int32_t cur_cnt_l,
                       int32_t cur_cnt_r,
                       float cur_yaw_rad,
                       float ref_yaw_rad,
                       float entry_m,
                       float delta_yaw_rad,
                       float r_min_m,
                       float exit_m,
                       float v_turn_m_s,
                       float accel_m_s2,
                       uint8_t stop_at_end)
{
    return StartArcInternal(st, cur_cnt_l, cur_cnt_r, cur_yaw_rad, ref_yaw_rad, 0U,
                            entry_m, delta_yaw_rad, r_min_m, exit_m,
                            v_turn_m_s, accel_m_s2, stop_at_end);
}

uint8_t MProf_StartHold(MProfState *st,
                        int32_t cur_cnt_l,
                        int32_t cur_cnt_r,
                        float cur_yaw_rad,
                        uint16_t hold_ms)
{
    if (!st || !isfinite(cur_yaw_rad)) {
        if (st) st->status = MPROF_STATUS_FAULT_ARG;
        return 0U;
    }
    SeedPose(st, cur_cnt_l, cur_cnt_r, cur_yaw_rad);
    st->primitive = MPROF_PRIM_HOLD;
    st->phase = MPROF_PHASE_SETTLE;
    st->status = MPROF_STATUS_RUNNING;
    st->hold_remaining_ms = (hold_ms > 0U) ? hold_ms : 100U;
    st->stop_at_end = 1U;
    return 1U;
}

static void UpdatePose(MProfState *st, int32_t cnt_l, int32_t cnt_r, float raw_yaw_rad)
{
    int32_t dl = cnt_l - st->pose.start_cnt_l;
    int32_t dr = cnt_r - st->pose.start_cnt_r;
    int32_t d_sum = (dl - st->pose.prev_dl) + (dr - st->pose.prev_dr);
    float ds_m = 0.5f * (float)d_sum * st->params.meters_per_count;
    float d_yaw = WrapRad(raw_yaw_rad - st->pose.prev_raw_yaw_rad);
    float theta_prev = st->pose.theta_meas_rad;
    float theta_new = theta_prev + d_yaw;
    float theta_mid = 0.5f * (theta_prev + theta_new);

    st->pose.prev_dl = dl;
    st->pose.prev_dr = dr;
    st->pose.prev_raw_yaw_rad = raw_yaw_rad;

    st->pose.s_meas_m += ds_m;
    st->pose.x_meas_m += ds_m * cosf(theta_mid);
    st->pose.y_meas_m += ds_m * sinf(theta_mid);
    st->pose.theta_meas_rad = theta_new;
}

static void CheckSettleDone(MProfState *st,
                            float pos_err_m,
                            float yaw_err_rad,
                            float v_meas_m_s,
                            float w_meas_rad_s,
                            float dt_s)
{
    uint16_t dt_ms = (uint16_t)(dt_s * 1000.0f + 0.5f);
    if (dt_ms == 0U) dt_ms = 1U;
    st->settle_elapsed_ms = (uint16_t)(st->settle_elapsed_ms + dt_ms);

    if (fabsf(pos_err_m) <= st->params.pos_tol_m &&
        fabsf(yaw_err_rad) <= st->params.yaw_tol_rad &&
        fabsf(v_meas_m_s) <= st->params.v_stop_tol_m_s &&
        fabsf(w_meas_rad_s) <= st->params.w_stop_tol_rad_s) {
        if (++st->settle_ok_ticks >= st->params.settle_hold_ticks) {
            st->phase = MPROF_PHASE_DONE;
            st->status = MPROF_STATUS_DONE;
        }
    } else {
        st->settle_ok_ticks = 0U;
    }

    if (st->status == MPROF_STATUS_RUNNING &&
        st->settle_elapsed_ms >= st->params.settle_timeout_ms) {
        st->phase = MPROF_PHASE_DONE;
        st->status = MPROF_STATUS_DONE;
    }
}

void MProf_Step(MProfState *st,
                int32_t cur_cnt_l,
                int32_t cur_cnt_r,
                float v_meas_m_s,
                float cur_yaw_rad,
                float omega_meas_rad_s,
                const VMCompState *vm_state,
                uint32_t now_ms,
                float dt_s,
                MProfOutput *out)
{
    const MProfParams *p;
    float v_ff = 0.0f;
    float a_ff = 0.0f;
    float w_ff = 0.0f;
    float alpha_ff = 0.0f;
    float v_in = 0.0f;
    float w_in = 0.0f;
    float e_along = 0.0f;
    float e_lat = 0.0f;
    float e_theta = 0.0f;

    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!st || !isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.05f ||
        !isfinite(v_meas_m_s) || !isfinite(cur_yaw_rad) || !isfinite(omega_meas_rad_s)) {
        out->status = MPROF_STATUS_FAULT_ARG;
        out->phase = MPROF_PHASE_FAULT;
        out->inner_out.fault = 1U;
        return;
    }

    if (st->status != MPROF_STATUS_RUNNING) {
        out->phase = st->phase;
        out->status = st->status;
        return;
    }

    p = &st->params;
    UpdatePose(st, cur_cnt_l, cur_cnt_r, cur_yaw_rad);

    /* ================= 1. STRAIGHT PRIMITIVE ================= */
    if (st->primitive == MPROF_PRIM_STRAIGHT) {
        float dir = (st->target_dist_m >= 0.0f) ? 1.0f : -1.0f;
        float total_d = fabsf(st->target_dist_m);
        float prog = dir * st->pose.s_meas_m;
        float rem = total_d - prog;

        if (st->phase != MPROF_PHASE_SETTLE) {
            if (st->stop_at_end && rem <= p->settle_entry_dist_m) {
                st->phase = MPROF_PHASE_SETTLE;
                st->v_prof_m_s = 0.0f;
                st->s_ref_m = st->target_dist_m;
                st->x_ref_m = st->target_dist_m;
                st->y_ref_m = 0.0f;
            } else if (!st->stop_at_end && rem <= 0.0f) {
                st->phase = MPROF_PHASE_DONE;
                st->status = MPROF_STATUS_DONE;
            } else {
                float rem_pos = (rem > 0.0f) ? rem : 0.0f;
                float v_dec = sqrtf(st->v_end_m_s * st->v_end_m_s + 2.0f * st->a_dec_m_s2 * rem_pos);
                float v_ceil = (st->v_max_m_s < v_dec) ? st->v_max_m_s : v_dec;
                float v_prev = st->v_prof_m_s;
                float v_next;

                if (v_prev < v_ceil) {
                    v_next = v_prev + st->a_acc_m_s2 * dt_s;
                    if (v_next > v_ceil) v_next = v_ceil;
                } else {
                    v_next = v_prev - st->a_dec_m_s2 * dt_s;
                    if (v_next < st->v_end_m_s) v_next = st->v_end_m_s;
                }
                st->v_prof_m_s = v_next;
                v_ff = dir * v_next;
                a_ff = dir * ((v_next - v_prev) / dt_s);

                st->s_ref_m += v_ff * dt_s;
                if (fabsf(st->s_ref_m) > total_d) st->s_ref_m = st->target_dist_m;
                st->x_ref_m = st->s_ref_m;
                st->y_ref_m = 0.0f;
                st->theta_ref_rad = st->target_yaw_rad;
            }
        }

        e_along = st->s_ref_m - st->pose.s_meas_m;
        e_lat = (0.0f - st->pose.y_meas_m) * (1.0f - st->ext_weight) + st->ext_e_lat_m * st->ext_weight;
        e_theta = (st->target_yaw_rad - st->pose.theta_meas_rad) * (1.0f - st->ext_weight)
                + st->ext_e_theta_rad * st->ext_weight;

        if (st->phase == MPROF_PHASE_SETTLE) {
            v_in = ClampF(p->kp_pos_m_s_per_m * (st->target_dist_m - st->pose.s_meas_m),
                          -p->max_v_settle_m_s, p->max_v_settle_m_s);
            w_in = ClampF(p->kp_yaw_straight * e_theta,
                          -p->max_w_settle_rad_s, p->max_w_settle_rad_s);
            CheckSettleDone(st, st->target_dist_m - st->pose.s_meas_m, e_theta,
                            v_meas_m_s, omega_meas_rad_s, dt_s);
        } else if (st->status == MPROF_STATUS_RUNNING) {
            v_in = v_ff + ClampF(p->kp_pos_m_s_per_m * e_along, -p->max_v_corr_m_s, p->max_v_corr_m_s);
            w_in = ClampF(p->kp_yaw_straight * e_theta + p->kp_lat_rad_per_m2 * v_ff * e_lat,
                          -p->max_w_corr_rad_s, p->max_w_corr_rad_s);
        }
    }

    /* ================= 2. PIVOT PRIMITIVE ================= */
    else if (st->primitive == MPROF_PRIM_PIVOT) {
        float dir = (st->target_yaw_rad >= 0.0f) ? 1.0f : -1.0f;
        float total_a = fabsf(st->target_yaw_rad);
        float prog = dir * st->pose.theta_meas_rad;
        float rem = total_a - prog;

        if (st->phase != MPROF_PHASE_SETTLE) {
            if (rem <= p->settle_entry_yaw_rad) {
                st->phase = MPROF_PHASE_SETTLE;
                st->w_prof_rad_s = 0.0f;
                st->theta_ref_rad = st->target_yaw_rad;
            } else {
                float rem_pos = (rem > 0.0f) ? rem : 0.0f;
                float w_dec = sqrtf(2.0f * st->alpha_dec_rad_s2 * rem_pos);
                float w_ceil = (st->w_max_rad_s < w_dec) ? st->w_max_rad_s : w_dec;
                float w_prev = st->w_prof_rad_s;
                float w_next;

                if (w_prev < w_ceil) {
                    w_next = w_prev + st->alpha_acc_rad_s2 * dt_s;
                    if (w_next > w_ceil) w_next = w_ceil;
                } else {
                    w_next = w_prev - st->alpha_dec_rad_s2 * dt_s;
                    if (w_next < 0.0f) w_next = 0.0f;
                }
                st->w_prof_rad_s = w_next;
                w_ff = dir * w_next;
                alpha_ff = dir * ((w_next - w_prev) / dt_s);
                st->theta_ref_rad += w_ff * dt_s;
                if (fabsf(st->theta_ref_rad) > total_a) st->theta_ref_rad = st->target_yaw_rad;
            }
        }

        e_along = 0.0f - st->pose.s_meas_m;
        e_theta = st->theta_ref_rad - st->pose.theta_meas_rad;

        if (st->phase == MPROF_PHASE_SETTLE) {
            float final_e_yaw = st->target_yaw_rad - st->pose.theta_meas_rad;
            v_in = ClampF(p->kp_pos_pivot * e_along, -p->max_v_settle_m_s, p->max_v_settle_m_s);
            w_in = ClampF(p->kp_yaw_pivot * final_e_yaw, -p->max_w_settle_rad_s, p->max_w_settle_rad_s);
            e_theta = final_e_yaw;
            CheckSettleDone(st, e_along, final_e_yaw, v_meas_m_s, omega_meas_rad_s, dt_s);
        } else {
            v_in = ClampF(p->kp_pos_pivot * e_along, -p->max_v_corr_m_s, p->max_v_corr_m_s);
            w_in = w_ff + ClampF(p->kp_yaw_pivot * e_theta, -p->max_w_corr_rad_s, p->max_w_corr_rad_s);
        }
    }

    /* ================= 3. SLALOM / CURVED ARC PRIMITIVE ================= */
    else if (st->primitive == MPROF_PRIM_ARC) {
        if (st->phase == MPROF_PHASE_ENTRY) {
            float rem_entry = st->entry_m - st->s_ref_m;
            float v_prev = st->v_prof_m_s;
            float v_next = v_prev + st->a_acc_m_s2 * dt_s;
            if (v_next > st->v_max_m_s) v_next = st->v_max_m_s;
            st->v_prof_m_s = v_next;
            v_ff = v_next;
            a_ff = (v_next - v_prev) / dt_s;
            if (rem_entry <= v_next * dt_s) {
                st->phase = MPROF_PHASE_TURN;
                st->turn_elapsed_s = 0.0f;
            }
        } else if (st->phase == MPROF_PHASE_TURN) {
            float v_prev = st->v_prof_m_s;
            float v_next = (v_prev < st->v_max_m_s) ? fminf(st->v_max_m_s, v_prev + st->a_acc_m_s2 * dt_s) : st->v_max_m_s;
            float tau;
            float s_bell;
            st->v_prof_m_s = v_next;
            v_ff = v_next;
            a_ff = (v_next - v_prev) / dt_s;

            st->turn_elapsed_s += dt_s;
            tau = ClampF(st->turn_elapsed_s / st->turn_duration_s, 0.0f, 1.0f);
            s_bell = sinf(MPROF_PI * tau);
            w_ff = st->turn_w_peak_rad_s * (s_bell * s_bell);
            alpha_ff = st->turn_w_peak_rad_s * (MPROF_PI / st->turn_duration_s) * sinf(2.0f * MPROF_PI * tau);

            if (st->turn_elapsed_s >= st->turn_duration_s) {
                st->theta_ref_rad = st->target_yaw_rad;
                st->arc_stage_start_s_m = st->s_ref_m;
                if (st->exit_m > 1e-4f) {
                    st->phase = MPROF_PHASE_EXIT;
                } else if (st->stop_at_end) {
                    st->phase = MPROF_PHASE_SETTLE;
                    st->v_prof_m_s = 0.0f;
                } else {
                    st->phase = MPROF_PHASE_DONE;
                    st->status = MPROF_STATUS_DONE;
                }
            }
        } else if (st->phase == MPROF_PHASE_EXIT) {
            float exit_prog_ref = st->s_ref_m - st->arc_stage_start_s_m;
            float rem_exit = st->exit_m - exit_prog_ref;
            if (st->stop_at_end && rem_exit <= p->settle_entry_dist_m) {
                st->phase = MPROF_PHASE_SETTLE;
                st->v_prof_m_s = 0.0f;
            } else if (!st->stop_at_end && rem_exit <= 0.0f) {
                st->phase = MPROF_PHASE_DONE;
                st->status = MPROF_STATUS_DONE;
            } else {
                float rem_pos = (rem_exit > 0.0f) ? rem_exit : 0.0f;
                float v_prev = st->v_prof_m_s;
                float v_next = st->v_max_m_s;
                if (st->stop_at_end) {
                    float v_dec = sqrtf(2.0f * st->a_dec_m_s2 * rem_pos);
                    if (v_dec < v_prev) {
                        v_next = fmaxf(0.0f, v_prev - st->a_dec_m_s2 * dt_s);
                        if (v_next > v_dec) v_next = v_dec;
                    } else {
                        v_next = fminf(st->v_max_m_s, v_prev + st->a_acc_m_s2 * dt_s);
                    }
                }
                st->v_prof_m_s = v_next;
                v_ff = v_next;
                a_ff = ClampF((v_next - v_prev) / dt_s,
                              -p->max_linear_accel_m_s2 * 1.35f,
                              p->max_linear_accel_m_s2 * 1.35f);
            }
        }

        /* Integrate ideal 2D curve reference (x_ref, y_ref, theta_ref) */
        if (st->phase == MPROF_PHASE_ENTRY || st->phase == MPROF_PHASE_TURN || st->phase == MPROF_PHASE_EXIT) {
            float th_prev = st->theta_ref_rad;
            float th_new = th_prev + w_ff * dt_s;
            float th_mid = 0.5f * (th_prev + th_new);
            float ds_ref = v_ff * dt_s;
            st->s_ref_m += ds_ref;
            st->x_ref_m += ds_ref * cosf(th_mid);
            st->y_ref_m += ds_ref * sinf(th_mid);
            if (st->phase == MPROF_PHASE_TURN) {
                st->theta_ref_rad = th_new;
            } else if (st->phase == MPROF_PHASE_EXIT) {
                st->theta_ref_rad = st->target_yaw_rad;
            }
        }

        /* Body-frame Kanayama tracking errors */
        {
            float dx = st->x_ref_m - st->pose.x_meas_m;
            float dy = st->y_ref_m - st->pose.y_meas_m;
            float c = cosf(st->pose.theta_meas_rad);
            float s = sinf(st->pose.theta_meas_rad);
            e_along =  dx * c + dy * s;
            e_lat   = -dx * s + dy * c;
            e_theta = WrapRad(st->theta_ref_rad - st->pose.theta_meas_rad);
        }

        if (st->phase == MPROF_PHASE_SETTLE) {
            v_in = ClampF(p->kp_pos_m_s_per_m * e_along, -p->max_v_settle_m_s, p->max_v_settle_m_s);
            w_in = ClampF(p->kp_yaw_straight * e_theta, -p->max_w_settle_rad_s, p->max_w_settle_rad_s);
            CheckSettleDone(st, e_along, e_theta, v_meas_m_s, omega_meas_rad_s, dt_s);
        } else if (st->status == MPROF_STATUS_RUNNING) {
            v_in = v_ff * cosf(e_theta) + ClampF(p->kp_pos_m_s_per_m * e_along, -p->max_v_corr_m_s, p->max_v_corr_m_s);
            w_in = w_ff + ClampF(p->kp_lat_rad_per_m2 * v_ff * e_lat + p->kp_yaw_straight * sinf(e_theta),
                                 -p->max_w_corr_rad_s, p->max_w_corr_rad_s);
        }
    }

    /* ================= 4. STATIONARY HOLD PRIMITIVE ================= */
    else if (st->primitive == MPROF_PRIM_HOLD) {
        uint16_t dt_ms = (uint16_t)(dt_s * 1000.0f + 0.5f);
        if (dt_ms == 0U) dt_ms = 1U;
        e_along = 0.0f - st->pose.s_meas_m;
        e_theta = 0.0f - st->pose.theta_meas_rad;
        v_in = ClampF(p->kp_pos_m_s_per_m * e_along, -p->max_v_settle_m_s, p->max_v_settle_m_s);
        w_in = ClampF(p->kp_yaw_straight * e_theta, -p->max_w_settle_rad_s, p->max_w_settle_rad_s);
        if (st->hold_remaining_ms <= dt_ms) {
            st->hold_remaining_ms = 0U;
            st->phase = MPROF_PHASE_DONE;
            st->status = MPROF_STATUS_DONE;
        } else {
            st->hold_remaining_ms = (uint16_t)(st->hold_remaining_ms - dt_ms);
        }
    }

    /* If primitive just completed on this tick, output clean 0 command. */
    if (st->status == MPROF_STATUS_DONE) {
        out->s_ref_m = st->s_ref_m;
        out->x_ref_m = st->x_ref_m;
        out->y_ref_m = st->y_ref_m;
        out->theta_ref_rad = st->theta_ref_rad;
        out->e_along_m = e_along;
        out->e_lat_m = e_lat;
        out->e_theta_rad = e_theta;
        out->phase = st->phase;
        out->status = st->status;
        out->error_counter = (uint16_t)st->error_counter;
        return;
    }

    /* ================= 5. INNER INVERSE DYNAMICS + VM COMP ================= */
    out->inner_ref.v_ref_m_s = v_in;
    out->inner_ref.a_ref_m_s2 = a_ff;
    out->inner_ref.omega_ref_rad_s = w_in;
    out->inner_ref.alpha_ref_rad_s2 = alpha_ff;

    InvDyn_Step(&st->inner,
                &out->inner_ref,
                v_meas_m_s,
                omega_meas_rad_s,
                vm_state,
                now_ms,
                dt_s,
                &out->inner_out);

    /* ================= 6. TYPE6-STYLE STALL / CRASH WATCHDOG ================= */
    {
        int32_t prev_err = st->error_counter;
        if (fabsf(v_in) >= 0.15f && fabsf(v_in - v_meas_m_s) >= 0.65f) {
            st->error_counter += 25;
        }
        if (fabsf(v_in) >= 0.18f && fabsf(v_meas_m_s) < 0.15f * fabsf(v_in) &&
            (Abs16(out->inner_out.pwm_l) >= 350 || Abs16(out->inner_out.pwm_r) >= 350)) {
            st->error_counter += 25;
        }
        if (fabsf(w_in) >= 2.0f && fabsf(w_in - omega_meas_rad_s) >= 8.0f &&
            (Abs16(out->inner_out.pwm_l) >= 350 || Abs16(out->inner_out.pwm_r) >= 350)) {
            st->error_counter += 20;
        }
        if (st->error_counter == prev_err && st->error_counter > 0) {
            st->error_counter -= 2;
            if (st->error_counter < 0) st->error_counter = 0;
        }
        if (p->error_limit > 0U && st->error_counter >= (int32_t)p->error_limit) {
            st->phase = MPROF_PHASE_FAULT;
            st->status = MPROF_STATUS_FAULT_STALL;
            memset(&out->inner_out, 0, sizeof(out->inner_out));
            out->inner_out.fault = 1U;
        }
    }

    out->s_ref_m = st->s_ref_m;
    out->x_ref_m = st->x_ref_m;
    out->y_ref_m = st->y_ref_m;
    out->theta_ref_rad = st->theta_ref_rad;
    out->v_ff_m_s = v_ff;
    out->a_ff_m_s2 = a_ff;
    out->omega_ff_rad_s = w_ff;
    out->alpha_ff_rad_s2 = alpha_ff;
    out->e_along_m = e_along;
    out->e_lat_m = e_lat;
    out->e_theta_rad = e_theta;
    out->phase = st->phase;
    out->status = st->status;
    out->error_counter = (uint16_t)st->error_counter;
}
