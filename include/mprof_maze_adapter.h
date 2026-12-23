#ifndef MPROF_MAZE_ADAPTER_H
#define MPROF_MAZE_ADAPTER_H

#include <stdint.h>
#include "inverse_dynamics_ctrl.h"
#include "vm_comp.h"

/*
 * Opt-in adapter connecting Layer 3-5 (VMComp + InvDyn live 120g/130g mass +
 * filtered a_ref/alpha_ref inertia FF + Kanayama IR lateral hook) into all
 * MazeRun modes and Mode 7 motion tests when USE_MPROF_CONTROLLER is set.
 *
 * Note on gyro scaling: callers pass omega_meas_rad_s / gz_dps_scaled ALREADY
 * scaled once at the IMU read boundary (DriveBase_ReadIMU or direct snapshot)
 * so MPROF_GYRO_Z_SCALE is never applied twice.
 *
 * Active only under -DUSE_MPROF_CONTROLLER=1.
 */

typedef struct {
    VMCompState vm;
    InvDynState inner;
    float e_lat_filt_m;          /* EMA-filtered IR lateral error (m, + = left of center) */
    float kp_lat_rad_m2;         /* Kanayama lateral gain (rad / m^2) */
    float max_w_corr_rad_s;      /* Safety clamp on IR lateral yaw correction (rad/s) */
    float prev_v_ref_m_s;        /* Previous linear velocity reference (m/s) */
    float prev_w_ref_rad_s;      /* Previous angular velocity reference (rad/s) */
    float a_ref_filt_m_s2;       /* EMA-filtered linear acceleration FF (m/s^2) */
    float alpha_ref_filt_rad_s2; /* EMA-filtered angular acceleration FF (rad/s^2) */
    uint16_t applied_mass_g;     /* Last synced robot mass from InvDyn_GetMassG() */
    uint8_t has_prev_ref;
    uint8_t initialized;
} MProfMazeAdapter;

/* Initialize adapter with validated Phase 1.1/2/2.2 InvDyn + Type6 VMComp defaults. */
void MProfMaze_Init(MProfMazeAdapter *ad, float nominal_vm_v);

/* Reset PI integrators, derivative history and filtered IR lateral error. */
void MProfMaze_Reset(MProfMazeAdapter *ad);

/* Update battery voltage EMA filter with raw millivolt reading (e.g. IR_GetVbatInstantMv()). */
void MProfMaze_UpdateVmMv(MProfMazeAdapter *ad, uint16_t vm_raw_mv, uint32_t now_ms);

/* Compute VM-compensated PWM pair from SI linear/angular velocity references
 * (omega_meas_rad_s must already include MPROF_GYRO_Z_SCALE). */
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
                            int16_t *pwm_r_out);

/* Shared global 1 kHz physics controller instance for mutually-exclusive
 * MazeRun (STRAIGHT/ARC/SMOOTH_PATH/PIVOT/ALIGN) and Mode 7 motion tests. */
void MProfDrive_Reset(void);
/* Discard braking yaw integral once, at low-rate arc terminal transition. */
void MProfDrive_ResetYawIntegral(void);

/* Step shared 1 kHz physics controller from wheel PPS references & measurements.
 * - Auto-syncs live SPP robot mass (120g/130g) and battery VM (IR_GetVbatInstantMv).
 * - Falls back to encoder differential omega if has_gz == 0.
 * - Proportionally scales (pwm_l, pwm_r) if max(|pwm_l|, |pwm_r|) > max_pwm. */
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
                        int16_t *pwm_r_out);

/* Dedicated stationary/low-speed alignment path; all other motions keep
 * the shared original StepPPS behavior. */
void MProfDrive_StepFrontAlignPPS(float ref_l_pps, float ref_r_pps,
                                 float meas_l_pps, float meas_r_pps,
                                 float gz_dps_scaled, uint8_t has_gz,
                                 float max_pwm, int16_t *pwm_l_out,
                                 int16_t *pwm_r_out);

#if defined(MAZE_MPROF_DEBUG)
typedef struct {
    InvDynRef ref;
    InvDynOutput out;
    float ref_l_pps, ref_r_pps, int_v_v, int_w_v;
    uint16_t vm_raw_mv;
    int32_t vm_age_ms;
    uint8_t valid, has_gz, vm_fresh, pwm_scaled, fa_assist, fa_reset;
} MProfDriveDebug;
void MProfDrive_GetDebug(MProfDriveDebug *out);
#endif

#endif
 /* MPROF_MAZE_ADAPTER_H */
