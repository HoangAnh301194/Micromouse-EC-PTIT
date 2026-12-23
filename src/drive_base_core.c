#include "drive_base_core.h"
#include <math.h>
#include <stddef.h>

#if defined(USE_MPROF_CONTROLLER)
/* Rescaled smooth acceleration/deceleration profile for enc-269 (0.39735 mm/cnt, 130 g):
 *   ramp_ticks=420 (~2.38 m/s^2 at 1.0 m/s, ~3.57 m/s^2 at 1.5 m/s)
 *   decel_counts=360 (~143 mm braking window on 5-cell corridor)
 *   min_decel_win=110 (~44 mm minimum on 1-cell moves)
 *   min_end_pps=380 (~0.15 m/s brisk glide into FrontAlign instead of crawling) */
const DriveProfile_Config DriveProfile_CorridorDefault = {
    420U,   /* ramp_ticks */
    360L,   /* decel_counts */
    110L,   /* min_decel_win */
    0.05f,  /* min_start_frac */
    380.0f  /* min_end_pps */
};
#else
const DriveProfile_Config DriveProfile_CorridorDefault = {
    180U,   /* ramp_ticks */
    95L,    /* decel_counts */
    25L,    /* min_decel_win */
    0.03f,  /* min_start_frac */
    220.0f  /* min_end_pps */
};
#endif

const DriveWheel_Config DriveWheel_CorridorDefault = {
    {ONEBOX_DEFAULT_P, ONEBOX_DEFAULT_I, ONEBOX_DEFAULT_D},
    {ONEBOX_KS_PM, ONEBOX_KV_PM_PER_PPS},
    1000.0f
};

static float clamp_f(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

float DriveProfile_Ramp(const DriveProfile_Config *cfg,
                        uint32_t ticks,
                        int32_t target_counts,
                        int32_t remaining_counts,
                        float base_pps)
{
    if (!cfg || target_counts <= 0L || !isfinite(base_pps) || base_pps <= 0.0f) {
        return 0.0f;
    }

    int32_t rem = (remaining_counts > 0L) ? remaining_counts : 0L;
    int32_t decel_win = target_counts / 4L;
    if (decel_win > cfg->decel_counts) decel_win = cfg->decel_counts;
    if (decel_win < cfg->min_decel_win) decel_win = cfg->min_decel_win;

    float start_frac = clamp_f(cfg->min_start_frac, 0.0f, 1.0f);
    float accel_scale = 1.0f;
    if (cfg->ramp_ticks > 0U && ticks < cfg->ramp_ticks) {
        accel_scale = start_frac + (1.0f - start_frac) * (float)ticks / (float)cfg->ramp_ticks;
    }

    float min_frac = (base_pps > cfg->min_end_pps && cfg->min_end_pps >= 0.0f)
                         ? (cfg->min_end_pps / base_pps)
                         : 1.0f;
    float decel_scale = 1.0f;
    if (decel_win > 0L && rem < decel_win) {
        decel_scale = min_frac + (1.0f - min_frac) * (float)rem / (float)decel_win;
    }
    if (decel_scale < min_frac) decel_scale = min_frac;

    return (accel_scale < decel_scale) ? accel_scale : decel_scale;
}

float DriveProfile_ExplorePps(float desired_pps, float end_pps,
                             int32_t remaining_counts, float prev_pps,
                             float accel_pps2, float decel_pps2, float dt_s)
{
    if (!isfinite(desired_pps) || !isfinite(end_pps) || !isfinite(prev_pps) ||
        !isfinite(accel_pps2) || !isfinite(decel_pps2) || !isfinite(dt_s) ||
        desired_pps <= 0.0f || end_pps < 0.0f || accel_pps2 <= 0.0f ||
        decel_pps2 <= 0.0f || dt_s <= 0.0f || dt_s > 0.02f) return 0.0f;
    float remaining = (float)(remaining_counts > 0L ? remaining_counts : 0L);
    float brake_cap = sqrtf(end_pps * end_pps + 2.0f * decel_pps2 * remaining);
    float rise_cap = fmaxf(0.0f, prev_pps) + accel_pps2 * dt_s;
    return fminf(desired_pps, fminf(brake_cap, rise_cap));
}

void DriveBase_DesaturateDiff(float base_pps,
                              float steer_pps,
                              float max_wheel_pps,
                              float min_wheel_pps,
                              float *left_pps,
                              float *right_pps)
{
    if (!left_pps || !right_pps) return;
    if (!isfinite(base_pps) || !isfinite(steer_pps) ||
        !isfinite(max_wheel_pps) || !isfinite(min_wheel_pps)) {
        *left_pps = 0.0f;
        *right_pps = 0.0f;
        return;
    }

    float ref_l = base_pps + steer_pps;
    float ref_r = base_pps - steer_pps;
    if (ref_l > max_wheel_pps) {
        ref_r -= (ref_l - max_wheel_pps);
        ref_l = max_wheel_pps;
        if (ref_r < min_wheel_pps) ref_r = min_wheel_pps;
    } else if (ref_r > max_wheel_pps) {
        ref_l -= (ref_r - max_wheel_pps);
        ref_r = max_wheel_pps;
        if (ref_l < min_wheel_pps) ref_l = min_wheel_pps;
    }
    *left_pps = ref_l;
    *right_pps = ref_r;
}

void DriveWheel_Reset(DriveWheel_Pair *wheels)
{
    if (!wheels) return;
    OneBoxSpeedPid_Reset(&wheels->left);
    OneBoxSpeedPid_Reset(&wheels->right);
}

static void step_wheel_pair(DriveWheel_Pair *wheels,
                            const DriveWheel_Config *cfg,
                            float ref_left_pps,
                            float ref_right_pps,
                            float meas_left_pps,
                            float meas_right_pps,
                            uint8_t is_signed,
                            int16_t *pwm_left_out,
                            int16_t *pwm_right_out)
{
    int16_t pl = 0;
    int16_t pr = 0;
    if (wheels && cfg) {
        if (is_signed) {
            pl = OneBoxSpeedPid_StepSignedFFCap(&wheels->left, &cfg->gains, &cfg->ff,
                                                ref_left_pps, meas_left_pps, cfg->max_pwm);
            pr = OneBoxSpeedPid_StepSignedFFCap(&wheels->right, &cfg->gains, &cfg->ff,
                                                ref_right_pps, meas_right_pps, cfg->max_pwm);
        } else {
            pl = OneBoxSpeedPid_StepFFCap(&wheels->left, &cfg->gains, &cfg->ff,
                                          ref_left_pps, meas_left_pps, cfg->max_pwm);
            pr = OneBoxSpeedPid_StepFFCap(&wheels->right, &cfg->gains, &cfg->ff,
                                          ref_right_pps, meas_right_pps, cfg->max_pwm);
        }
    }
    if (pwm_left_out) *pwm_left_out = pl;
    if (pwm_right_out) *pwm_right_out = pr;
}

void DriveWheel_StepForward(DriveWheel_Pair *wheels,
                            const DriveWheel_Config *cfg,
                            float ref_left_pps,
                            float ref_right_pps,
                            float meas_left_pps,
                            float meas_right_pps,
                            int16_t *pwm_left_out,
                            int16_t *pwm_right_out)
{
    step_wheel_pair(wheels, cfg, ref_left_pps, ref_right_pps,
                    meas_left_pps, meas_right_pps, 0U,
                    pwm_left_out, pwm_right_out);
}

void DriveWheel_StepForwardReserve(DriveWheel_Pair *wheels,
                                    const DriveWheel_Config *cfg,
                                    float reserve_pwm,
                                    float ref_left_pps, float ref_right_pps,
                                    float meas_left_pps, float meas_right_pps,
                                    int16_t *pwm_left_out, int16_t *pwm_right_out)
{
    int16_t pl = 0, pr = 0;
    if (wheels && cfg && isfinite(cfg->max_pwm) && cfg->max_pwm > 0.0f &&
        isfinite(reserve_pwm) && reserve_pwm >= 0.0f &&
        isfinite(ref_left_pps) && isfinite(ref_right_pps)) {
        float nominal = clamp_f(cfg->max_pwm, 0.0f, 1000.0f);
        float reserve = clamp_f(reserve_pwm, 0.0f, 1000.0f - nominal);
        float diff = ref_left_pps - ref_right_pps;
        float extra = reserve * clamp_f(fabsf(diff) / 1000.0f, 0.0f, 1.0f);
        float cap_l = nominal + (diff > 0.0f ? extra : 0.0f);
        float cap_r = nominal + (diff < 0.0f ? extra : 0.0f);
        pl = OneBoxSpeedPid_StepFFCap(&wheels->left, &cfg->gains, &cfg->ff,
                                     ref_left_pps, meas_left_pps, cap_l);
        pr = OneBoxSpeedPid_StepFFCap(&wheels->right, &cfg->gains, &cfg->ff,
                                     ref_right_pps, meas_right_pps, cap_r);
    } else if (wheels) {
        DriveWheel_Reset(wheels);
    }
    if (pwm_left_out) *pwm_left_out = pl;
    if (pwm_right_out) *pwm_right_out = pr;
}

void DriveWheel_StepSigned(DriveWheel_Pair *wheels,
                           const DriveWheel_Config *cfg,
                           float ref_left_pps,
                           float ref_right_pps,
                           float meas_left_pps,
                           float meas_right_pps,
                           int16_t *pwm_left_out,
                           int16_t *pwm_right_out)
{
    step_wheel_pair(wheels, cfg, ref_left_pps, ref_right_pps,
                    meas_left_pps, meas_right_pps, 1U,
                    pwm_left_out, pwm_right_out);
}

uint8_t DriveWall_PresenceStep(uint8_t current,
                               uint16_t adc,
                               uint16_t on_th,
                               uint16_t off_th,
                               uint16_t *debounce_count,
                               uint16_t required_samples)
{
    uint16_t req = (required_samples > 0U) ? required_samples : DRIVE_WALL_DEBOUNCE_DEFAULT;
    uint8_t next = current ? (adc > off_th) : (adc >= on_th);
    if (!debounce_count) return next;
    if (next == current) {
        *debounce_count = 0U;
        return current;
    }
    if (++(*debounce_count) >= req) {
        *debounce_count = 0U;
        return next;
    }
    return current;
}

uint8_t DriveWall_Mask(uint16_t left_adc,
                       uint16_t right_adc,
                       uint16_t th_left,
                       uint16_t th_right)
{
    return (uint8_t)((left_adc >= th_left ? 1U : 0U) |
                     (right_adc >= th_right ? 2U : 0U));
}

uint8_t DriveCal_Summarize(uint16_t *samples,
                           uint16_t count,
                           uint16_t min_p10_adc,
                           uint16_t *med_out,
                           uint16_t *p10_out,
                           uint16_t *p90_out)
{
    if (!samples || count < 2U) return 0U;

    for (uint16_t i = 1U; i < count; i++) {
        uint16_t a = samples[i];
        uint16_t j = i;
        while (j > 0U && samples[j - 1U] > a) {
            samples[j] = samples[j - 1U];
            j--;
        }
        samples[j] = a;
    }

    uint16_t med = (uint16_t)(((uint32_t)samples[(count - 1U) / 2U] +
                               (uint32_t)samples[count / 2U]) / 2U);
    uint16_t p10_idx = (count >= 10U) ? (uint16_t)(count / 10U - 1U) : 0U;
    uint16_t p90_idx = (count >= 10U) ? (uint16_t)(count * 9U / 10U - 1U) : (uint16_t)(count - 1U);
    uint16_t p10 = samples[p10_idx];
    uint16_t p90 = samples[p90_idx];

    if (med_out) *med_out = med;
    if (p10_out) *p10_out = p10;
    if (p90_out) *p90_out = p90;

    return (p10 >= min_p10_adc && (uint32_t)(p90 - p10) <= (uint32_t)(med / 4U)) ? 1U : 0U;
}

float DriveHeading_WrapDeg(float deg)
{
    if (!isfinite(deg)) return 0.0f;
    deg = fmodf(deg + 180.0f, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    return deg - 180.0f;
}

float DriveHeading_Steer(float target_yaw_deg,
                         float current_yaw_deg,
                         float gz_dps,
                         float heading_kp,
                         float gyro_kd,
                         float cap_pps)
{
    if (!isfinite(target_yaw_deg) || !isfinite(current_yaw_deg) || !isfinite(gz_dps) ||
        !isfinite(heading_kp) || !isfinite(gyro_kd) || !isfinite(cap_pps) ||
        heading_kp < 0.0f || gyro_kd < 0.0f || cap_pps <= 0.0f) {
        return 0.0f;
    }
    float yaw_err = DriveHeading_WrapDeg(current_yaw_deg - target_yaw_deg);
    float raw = heading_kp * yaw_err + gyro_kd * gz_dps;
    return clamp_f(raw, -cap_pps, cap_pps);
}

float DriveDiag_PostSteer(uint16_t l45_adc,
                          uint16_t r45_adc,
                          uint16_t post_th_l45,
                          uint16_t post_th_r45,
                          float post_kp,
                          float post_cap_pps)
{
    if (l45_adc > 4095U || r45_adc > 4095U ||
        !isfinite(post_kp) || !isfinite(post_cap_pps) ||
        post_kp <= 0.0f || post_cap_pps <= 0.0f) {
        return 0.0f;
    }
    float ex_l = (post_th_l45 > 0U && l45_adc > post_th_l45) ? (float)(l45_adc - post_th_l45) : 0.0f;
    float ex_r = (post_th_r45 > 0U && r45_adc > post_th_r45) ? (float)(r45_adc - post_th_r45) : 0.0f;
    return clamp_f(post_kp * (ex_l - ex_r), -post_cap_pps, post_cap_pps);
}
