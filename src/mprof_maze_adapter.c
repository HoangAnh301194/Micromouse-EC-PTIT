#include "mprof_maze_adapter.h"
#include "encoder_onebox_core.h"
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

    *pwm_l_out = out.pwm_l;
    *pwm_r_out = out.pwm_r;
}

static void EnsureGlobalDrive(void)
{
    if (!g_mprof_drive.initialized) {
        MProfMaze_Init(&g_mprof_drive, 7.40f);
    }
}

void MProfDrive_Reset(void)
{
    EnsureGlobalDrive();
    MProfMaze_Reset(&g_mprof_drive);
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
    MProfMaze_UpdateVmMv(&g_mprof_drive, IR_GetVbatInstantMv(), now_ms);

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
            float scale = max_pwm / peak;
            pl = (int16_t)lroundf((float)pl * scale);
            pr = (int16_t)lroundf((float)pr * scale);
        }
    }

    *pwm_l_out = pl;
    *pwm_r_out = pr;
}
