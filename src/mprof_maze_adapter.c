#include "mprof_maze_adapter.h"
#include "encoder_onebox_core.h"
#include "front_align_core.h"
#include "ir_sensor.h"
#include "motion_profiles.h"
#include "system_timer.h"
#include <math.h>
#include <string.h>

#define MPROF_DRIVE_TRACK_M    0.084f
#define MPROF_DRIVE_DEG_TO_RAD (3.14159265359f / 180.0f)
#define MPROF_MAX_A_REF_M_S2   4.50f
#define MPROF_MAX_ALPHA_RAD_S2 55.0f

static MProfMazeAdapter g_mprof_drive;
static int8_t g_fa_v_sign, g_fa_w_sign;
static uint8_t g_drive_fault;
#if defined(MAZE_MPROF_DEBUG)
static MProfDriveDebug g_drive_debug;
void MProfDrive_GetDebug(MProfDriveDebug *out)
{
    if (out) *out = g_drive_debug;
}
#endif

static float ClampF(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static void SyncMassParams(MProfMazeAdapter *ad)
{
    uint16_t cur_mass = InvDyn_GetMassG();
    if (ad->applied_mass_g != cur_mass) {
        InvDynParams tmp;
        InvDyn_DefaultParams(&tmp);
        ad->inner.params.kA_long_v_s2_rad = tmp.kA_long_v_s2_rad;
        ad->applied_mass_g = cur_mass;
    }
}

void MProfMaze_Init(MProfMazeAdapter *ad, float nominal_vm_v)
{
    InvDynParams p;
    if (!ad) return;
    memset(ad, 0, sizeof(*ad));

    VMComp_Init(&ad->vm, VM_COMP_DEFAULT_ALPHA,
                (nominal_vm_v > 1.0f) ? nominal_vm_v : VM_COMP_DEFAULT_NOMINAL_V);

    InvDyn_DefaultParams(&p);
    /* Match validated smooth floor gains from include/motion_profiles.h (23/12/2026) */
    p.kp_v = 2.80f;
    p.ki_v = 14.0f;
    p.kp_w = 0.25f;
    p.ki_w = 1.40f;
    InvDyn_Init(&ad->inner, &p);

    ad->e_lat_filt_m = 0.0f;
    ad->kp_lat_rad_m2 = 14.0f;     /* Same Kanayama gain validated in v18 SS90 runs */
    ad->max_w_corr_rad_s = 3.00f;  /* Safe limit inside corridor */
    ad->applied_mass_g = InvDyn_GetMassG();
    ad->has_prev_ref = 0U;
    ad->initialized = 1U;
}

void MProfMaze_Reset(MProfMazeAdapter *ad)
{
    if (!ad) return;
    InvDyn_Reset(&ad->inner);
    ad->e_lat_filt_m = 0.0f;
    ad->prev_v_ref_m_s = 0.0f;
    ad->prev_w_ref_rad_s = 0.0f;
    ad->a_ref_filt_m_s2 = 0.0f;
    ad->alpha_ref_filt_rad_s2 = 0.0f;
    ad->has_prev_ref = 0U;
}

void MProfMaze_UpdateVmMv(MProfMazeAdapter *ad, uint16_t vm_raw_mv, uint32_t now_ms)
{
    if (!ad || !ad->initialized || vm_raw_mv == 0U) return;
    VMComp_UpdateMv(&ad->vm, vm_raw_mv, now_ms);
}

void MProfMaze_StepStraight(MProfMazeAdapter *ad,
                            float v_ref_m_s,
                            float omega_ref_rad_s,
                            float v_meas_m_s,
                            float omega_meas_rad_s,
                            float ir_e_lat_m,
                            uint8_t ir_wall_valid,
                            uint32_t now_ms,
                            float dt_s,
                            int16_t *pwm_l_out,
                            int16_t *pwm_r_out)
{
    InvDynRef ref;
    InvDynOutput out;
    if (ad == &g_mprof_drive) g_drive_fault = 1U;
    float w_ir_corr = 0.0f;
    float w_cmd;

    if (!pwm_l_out || !pwm_r_out) return;
    if (!ad || !ad->initialized || !isfinite(v_ref_m_s) || !isfinite(omega_ref_rad_s) ||
        !isfinite(v_meas_m_s) || !isfinite(omega_meas_rad_s) ||
        !isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.05f) {
        *pwm_l_out = 0;
        *pwm_r_out = 0;
        return;
    }

    SyncMassParams(ad);

    if (ir_wall_valid && isfinite(ir_e_lat_m)) {
        float clamped = ClampF(ir_e_lat_m, -0.015f, 0.015f);
        ad->e_lat_filt_m += 0.25f * (clamped - ad->e_lat_filt_m);
        w_ir_corr = ClampF(ad->kp_lat_rad_m2 * fabsf(v_ref_m_s) * ad->e_lat_filt_m,
                           -ad->max_w_corr_rad_s, ad->max_w_corr_rad_s);
    } else {
        /* Smoothly bleed out lateral correction when corridor walls open */
        ad->e_lat_filt_m *= 0.85f;
    }

    w_cmd = omega_ref_rad_s + w_ir_corr;
    if (!ad->has_prev_ref) {
        ad->prev_v_ref_m_s = v_ref_m_s;
        ad->prev_w_ref_rad_s = w_cmd;
        ad->a_ref_filt_m_s2 = 0.0f;
        ad->alpha_ref_filt_rad_s2 = 0.0f;
        ad->has_prev_ref = 1U;
    } else {
        float raw_a = ClampF((v_ref_m_s - ad->prev_v_ref_m_s) / dt_s,
                             -MPROF_MAX_A_REF_M_S2, MPROF_MAX_A_REF_M_S2);
        float raw_alpha = ClampF((w_cmd - ad->prev_w_ref_rad_s) / dt_s,
                                 -MPROF_MAX_ALPHA_RAD_S2, MPROF_MAX_ALPHA_RAD_S2);
        ad->a_ref_filt_m_s2 += 0.25f * (raw_a - ad->a_ref_filt_m_s2);
        ad->alpha_ref_filt_rad_s2 += 0.25f * (raw_alpha - ad->alpha_ref_filt_rad_s2);
        ad->prev_v_ref_m_s = v_ref_m_s;
        ad->prev_w_ref_rad_s = w_cmd;
    }

    ref.v_ref_m_s = v_ref_m_s;
    ref.a_ref_m_s2 = ad->a_ref_filt_m_s2;
    ref.omega_ref_rad_s = w_cmd;
    ref.alpha_ref_rad_s2 = ad->alpha_ref_filt_rad_s2;

    InvDyn_Step(&ad->inner, &ref, v_meas_m_s, omega_meas_rad_s,
                &ad->vm, now_ms, dt_s, &out);
    if (ad == &g_mprof_drive) g_drive_fault = out.fault;

#if defined(MAZE_MPROF_DEBUG)
    if (ad == &g_mprof_drive) {
        g_drive_debug.ref = ref;
        g_drive_debug.out = out;
        g_drive_debug.int_v_v = ad->inner.int_v_v;
        g_drive_debug.int_w_v = ad->inner.int_w_v;
        g_drive_debug.vm_fresh = VMComp_IsFresh(&ad->vm, now_ms);
        g_drive_debug.vm_age_ms = ad->vm.initialized ? (int32_t)(now_ms-ad->vm.last_valid_ms) : -1;
        g_drive_debug.valid = 1U;
    }
#endif
    *pwm_l_out = out.pwm_l;
    *pwm_r_out = out.pwm_r;
}

static void EnsureGlobalDrive(void)
{
    if (!g_mprof_drive.initialized) {
        MProfMaze_Init(&g_mprof_drive, 7.40f);
    }
}

void MProfDrive_ResetYawIntegral(void)
{
    g_mprof_drive.inner.int_w_v = 0.0f;
}

void MProfDrive_Reset(void)
{
    EnsureGlobalDrive();
    MProfMaze_Reset(&g_mprof_drive);
    g_fa_v_sign = g_fa_w_sign = 0;
    g_drive_fault = 0U;
#if defined(MAZE_MPROF_DEBUG)
    g_drive_debug = (MProfDriveDebug){0};
#endif
}

void MProfDrive_StepPPS(float ref_l_pps,
                        float ref_r_pps,
                        float meas_l_pps,
                        float meas_r_pps,
                        float gz_dps_scaled,
                        uint8_t has_gz,
                        float ir_e_lat_m,
                        uint8_t ir_wall_valid,
                        float max_pwm,
                        int16_t *pwm_l_out,
                        int16_t *pwm_r_out)
{
    const float m_per_cnt = MOTION_MM_PER_COUNT * 0.001f;
    float v_ref_m_s, w_ref_rad_s, v_meas_m_s, w_meas_rad_s;
    uint32_t now_ms;
    int16_t pl = 0, pr = 0;

    if (!pwm_l_out || !pwm_r_out) return;
    EnsureGlobalDrive();

    now_ms = millis();
    uint16_t raw_mv = IR_GetVbatInstantMv();
#if defined(MAZE_MPROF_DEBUG)
    g_drive_debug.valid = 0U;
    g_drive_debug.ref_l_pps = ref_l_pps;
    g_drive_debug.ref_r_pps = ref_r_pps;
    g_drive_debug.vm_raw_mv = raw_mv;
    g_drive_debug.has_gz = has_gz && isfinite(gz_dps_scaled);
    g_drive_debug.pwm_scaled = 0U;
    g_drive_debug.fa_assist = g_drive_debug.fa_reset = 0U;
#endif
    MProfMaze_UpdateVmMv(&g_mprof_drive, raw_mv, now_ms);

    v_ref_m_s = 0.5f * (ref_l_pps + ref_r_pps) * m_per_cnt;
    w_ref_rad_s = (ref_r_pps - ref_l_pps) * m_per_cnt / MPROF_DRIVE_TRACK_M;
    v_meas_m_s = 0.5f * (meas_l_pps + meas_r_pps) * m_per_cnt;
    if (has_gz && isfinite(gz_dps_scaled)) {
        w_meas_rad_s = gz_dps_scaled * MPROF_DRIVE_DEG_TO_RAD;
    } else {
        w_meas_rad_s = (meas_r_pps - meas_l_pps) * m_per_cnt / MPROF_DRIVE_TRACK_M;
    }

    MProfMaze_StepStraight(&g_mprof_drive, v_ref_m_s, w_ref_rad_s,
                           v_meas_m_s, w_meas_rad_s,
                           ir_e_lat_m, ir_wall_valid,
                           now_ms, 0.001f, &pl, &pr);

    if (isfinite(max_pwm) && max_pwm >= 0.0f && max_pwm < 1000.0f) {
        float peak = fmaxf(fabsf((float)pl), fabsf((float)pr));
        if (peak > max_pwm && peak > 0.0f) {
#if defined(MAZE_MPROF_DEBUG)
            g_drive_debug.pwm_scaled = 1U;
#endif
            float scale = max_pwm / peak;
            pl = (int16_t)lroundf((float)pl * scale);
            pr = (int16_t)lroundf((float)pr * scale);
        }
    }

    *pwm_l_out = pl;
    *pwm_r_out = pr;
}

void MProfDrive_StepFrontAlignPPS(float ref_l_pps, float ref_r_pps,
                                 float meas_l_pps, float meas_r_pps,
                                 float gz_dps_scaled, uint8_t has_gz,
                                 float max_pwm, int16_t *pwm_l_out,
                                 int16_t *pwm_r_out)
{
    if (!pwm_l_out || !pwm_r_out) return;
    if (!isfinite(ref_l_pps) || !isfinite(ref_r_pps) ||
        !isfinite(meas_l_pps) || !isfinite(meas_r_pps) ||
        !isfinite(max_pwm) || max_pwm <= 0.0f) {
        *pwm_l_out = *pwm_r_out = 0;
        return;
    }
    EnsureGlobalDrive();
    float v_ref = 0.5f*(ref_l_pps+ref_r_pps);
    float w_ref = 0.5f*(ref_r_pps-ref_l_pps);
    float v_meas = 0.5f*(meas_l_pps+meas_r_pps);
    float w_meas = 0.5f*(meas_r_pps-meas_l_pps);
    if (has_gz && isfinite(gz_dps_scaled)) {
        w_meas = gz_dps_scaled*MPROF_DRIVE_DEG_TO_RAD*MPROF_DRIVE_TRACK_M/
                 (2.0f*MOTION_MM_PER_COUNT*0.001f);
    }

    /* At a settled zero target hold must not preserve residual PI voltage.
     * Keep normal closed-loop braking if wheels are still moving. */
    if (fabsf(ref_l_pps)<1.0f && fabsf(ref_r_pps)<1.0f &&
        fabsf(meas_l_pps)<30.0f && fabsf(meas_r_pps)<30.0f &&
        fabsf(w_meas)<30.0f) {
        MProfDrive_Reset();
        *pwm_l_out = *pwm_r_out = 0;
#if defined(MAZE_MPROF_DEBUG)
        g_drive_debug.fa_reset = 3U;
#endif
        return;
    }

    uint8_t reset_v = FA_ResetAxisIntegral(v_ref, v_meas, &g_fa_v_sign);
    uint8_t reset_w = FA_ResetAxisIntegral(w_ref, w_meas, &g_fa_w_sign);
    if (reset_v) g_mprof_drive.inner.int_v_v = 0.0f;
    if (reset_w) g_mprof_drive.inner.int_w_v = 0.0f;
    MProfDrive_StepPPS(ref_l_pps, ref_r_pps, meas_l_pps, meas_r_pps,
                      gz_dps_scaled, has_gz, 0.0f, 0U, max_pwm,
                      pwm_l_out, pwm_r_out);
    if (!g_drive_fault) {
        float vm_v = VMComp_GetEffectiveV(&g_mprof_drive.vm,millis());
        int16_t old_l = *pwm_l_out, old_r = *pwm_r_out;
        *pwm_l_out = FA_BreakawayAssist(ref_l_pps,meas_l_pps,old_l,vm_v,max_pwm);
        *pwm_r_out = FA_BreakawayAssist(ref_r_pps,meas_r_pps,old_r,vm_v,max_pwm);
#if defined(MAZE_MPROF_DEBUG)
        g_drive_debug.fa_assist = (old_l != *pwm_l_out ? 1U : 0U) |
                                  (old_r != *pwm_r_out ? 2U : 0U);
#endif
    }
#if defined(MAZE_MPROF_DEBUG)
    g_drive_debug.fa_reset = reset_v | (reset_w << 1U);
#endif
}
