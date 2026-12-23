#include "front_align_core.h"
#include <math.h>

/* Tuned for enc-269 (453 counts/180 mm = 0.39735 mm/cnt, 130 g):
 * brisk 1350 PPS (~0.54 m/s, >2.2x legacy 239 mm/s) approach + exact 453/2410 SI-scaled gains near setpoint. */
const FA_Config FA_Default = {950.0f, 70.0f, 15.0f, 700.0f, 10.5f, 0.85f, 1350U, 650U, 1U};

static float clip(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }

uint8_t FA_ConfigValid(const FA_Config *c)
{
    return c &&
           isfinite(c->kp_dist) && c->kp_dist >= 0.0f && c->kp_dist <= 9500.0f &&
           isfinite(c->ki_dist) && c->ki_dist >= 0.0f && c->ki_dist <= 4000.0f &&
           isfinite(c->kd_dist) && c->kd_dist >= 0.0f && c->kd_dist <= 500.0f &&
           isfinite(c->kp_yaw)  && c->kp_yaw  >= 0.0f && c->kp_yaw  <= 9500.0f &&
           isfinite(c->kd_yaw)  && c->kd_yaw  >= 0.0f && c->kd_yaw  <= 500.0f &&
           isfinite(c->kg)      && c->kg      >= 0.0f && c->kg      <= 30.0f &&
           c->max_pps >= 200U && c->max_pps <= 6000U &&
           c->max_pwm >= 150U && c->max_pwm <= 850U &&
           c->hold <= 1U;
}

void FA_Reset(FA_Core *s)
{
    if (s) *s = (FA_Core){0};
}

uint8_t FA_Step(FA_Core *s, const FA_Config *c,
                uint16_t l90, uint16_t r90,
                uint16_t ref_l90, uint16_t ref_r90,
                float gz_dps, float dt)
{
    float cap, v_cmd = 0.0f, w_cmd = 0.0f, v_lim;
    uint8_t dist_ok, yaw_ok;

    if (!s) return 0U;
    if (!FA_ConfigValid(c) || l90 > 4095U || r90 > 4095U ||
        !ref_l90 || !ref_r90 || ref_l90 > 4095U || ref_r90 > 4095U ||
        !isfinite(gz_dps) || !(dt >= 0.001f && dt <= 0.02f)) {
        FA_Reset(s);
        return 0U;
    }

    /* Per-channel relative error handles L90/R90 optical gain asymmetry. */
    s->err_l = ((float)l90 - (float)ref_l90) / ((float)l90 + (float)ref_l90 + 32.0f);
    s->err_r = ((float)r90 - (float)ref_r90) / ((float)r90 + (float)ref_r90 + 32.0f);
    /* Too far (lower ADC) -> err_dist > 0 -> drive forward (+v). */
    s->err_dist = -0.5f * (s->err_l + s->err_r);
    /* Nose rotated right (L90 closer > R90) -> err_yaw > 0 -> turn left (+w). */
    s->err_yaw = s->err_l - s->err_r;

    if (s->initialized) {
        s->d_dist = 0.75f * s->d_dist + 0.25f * ((s->err_dist - s->prev_dist) / dt);
        s->d_yaw  = 0.75f * s->d_yaw  + 0.25f * ((s->err_yaw  - s->prev_yaw)  / dt);
    } else {
        s->d_dist = 0.0f;
        s->d_yaw  = 0.0f;
    }
    s->prev_dist = s->err_dist;
    s->prev_yaw  = s->err_yaw;
    s->initialized = 1U;

    cap = (float)c->max_pps;
    float tol_d = s->aligned ? FA_TOL_DIST_EXIT : FA_TOL_DIST;
    float tol_y = s->aligned ? FA_TOL_YAW_EXIT  : FA_TOL_YAW;
    float tol_g = s->aligned ? FA_TOL_GYRO_EXIT_DPS : FA_TOL_GYRO_DPS;
    dist_ok = (fabsf(s->err_dist) <= tol_d) ? 1U : 0U;
    yaw_ok  = (fabsf(s->err_yaw)  <= tol_y && fabsf(gz_dps) <= tol_g) ? 1U : 0U;

    if (dist_ok) {
        s->i_dist = 0.0f;
        v_cmd = 0.0f;
    } else {
        float p_d = c->kp_dist * s->err_dist;
        float d_d = c->kd_dist * s->d_dist;
        float next_i = (c->ki_dist > 0.0f)
                           ? clip(s->i_dist + c->ki_dist * s->err_dist * dt, -cap, cap)
                           : 0.0f;
        float trial = p_d + next_i + d_d;
        if (!((trial > cap && s->err_dist > 0.0f) || (trial < -cap && s->err_dist < 0.0f))) {
            s->i_dist = next_i;
        }
        v_cmd = clip(p_d + s->i_dist + d_d, -cap, cap);
    }

    if (yaw_ok) {
        w_cmd = 0.0f;
    } else {
        /* +gz_dps is CCW/left rotation; subtract kg*gz_dps to damp overshoot. */
        float raw_w = c->kp_yaw * s->err_yaw + c->kd_yaw * s->d_yaw - c->kg * gz_dps;
        w_cmd = clip(raw_w, -cap, cap);
    }

    if (dist_ok && yaw_ok) {
        s->aligned = 1U;
        if (s->settle_ticks < 65535U) s->settle_ticks++;
    } else {
        s->aligned = 0U;
        s->settle_ticks = 0U;
    }

    /* Steering-priority desaturation keeps both wheel commands within +/-max_pps. */
    v_lim = cap - fabsf(w_cmd);
    if (v_lim < 0.0f) {
        v_cmd = 0.0f;
    } else {
        v_cmd = clip(v_cmd, -v_lim, v_lim);
    }
    s->v_ref = v_cmd;
    s->w_ref = w_cmd;
    s->left_ref  = v_cmd - w_cmd;
    s->right_ref = v_cmd + w_cmd;
    return 1U;
}

int16_t FA_StepWheelPid(OneBoxSpeedPid *s, float reference, float measured, float max_pwm)
{
    static const OneBoxGains gains = {1500U, 5000U, 25U};
    float abs_ref = fabsf(reference);
    /* Taper breakaway KS below FA_FF_KNEE_PPS so tiny corrections do not slap the chassis. */
    float ks = (abs_ref < FA_FF_KNEE_PPS) ? (FA_FF_KS * (abs_ref / FA_FF_KNEE_PPS)) : FA_FF_KS;
    WheelFF ff = {ks, FA_FF_KV};
    return OneBoxSpeedPid_StepSignedFFCap(s, &gains, &ff, reference, measured, max_pwm);
}
