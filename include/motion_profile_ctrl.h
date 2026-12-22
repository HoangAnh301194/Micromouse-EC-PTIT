#ifndef MOTION_PROFILE_CTRL_H
#define MOTION_PROFILE_CTRL_H

#include <stdint.h>
#include "inverse_dynamics_ctrl.h"
#include "vm_comp.h"

/*
 * Outer Closed-Loop Trajectory Profiler & Pose/Kanayama Controller (Layer 5).
 *
 * Adapted from satoshihamasuna/micromouse_type6 (Motion::SetIdeal_*, path_follow_class,
 * CtrlTask::motion_post_control) with PTIT improvements:
 *   1. Continuous distance/angle kinematic braking envelope + active settle lock
 *      (eliminates Type6's 0.15 m/s terminal cliff & open-loop pivot undershoot).
 *   2. Raised-cosine C1 smooth angular velocity slalom generator (omega & alpha_ff
 *      both continuous at entry/exit, friction-circle a_lat <= a_lat_max enforced).
 *   3. Body-frame Kanayama (x, y, theta) outer tracking law feeding directly into
 *      Inner Loop InvDyn_Step() + VMComp_VoltageToPwm().
 *   4. Unwrapped radians pose odometry (no +-320 deg yaw_cd clip) + optional IR
 *      lateral/heading error hook ready for Layer 6 wall centering.
 *   5. Type6-style stall/crash error_counter watchdog.
 *
 * Pure-C, SI units (m, s, rad, V), standalone opt-in module.
 */

typedef enum {
    MPROF_PRIM_IDLE     = 0,
    MPROF_PRIM_STRAIGHT = 1,
    MPROF_PRIM_PIVOT    = 2,
    MPROF_PRIM_ARC      = 3,
    MPROF_PRIM_HOLD     = 4
} MProfPrimitive;

typedef enum {
    MPROF_PHASE_IDLE   = 0,
    MPROF_PHASE_ENTRY  = 1,
    MPROF_PHASE_CRUISE = 2,
    MPROF_PHASE_TURN   = 3,
    MPROF_PHASE_EXIT   = 4,
    MPROF_PHASE_SETTLE = 5,
    MPROF_PHASE_DONE   = 6,
    MPROF_PHASE_FAULT  = 7
} MProfPhase;

typedef enum {
    MPROF_STATUS_IDLE        = 0,
    MPROF_STATUS_RUNNING     = 1,
    MPROF_STATUS_DONE        = 2,
    MPROF_STATUS_FAULT_ARG   = 3,
    MPROF_STATUS_FAULT_STALL = 4
} MProfStatus;

typedef struct {
    /* Encoder geometry */
    float meters_per_count;     /* 0.000397079 m/cnt (D=34 mm, 269 PPR) */

    /* Dynamic safety envelopes (from Phase 2 & 2.3 floor slip measurements) */
    float max_linear_accel_m_s2;/* default 3.2 m/s^2 */
    float max_lat_accel_m_s2;   /* default 2.7 m/s^2 (friction circle v*w) */
    float max_yaw_accel_rad_s2; /* default 45.0 rad/s^2 (~2580 deg/s^2) */

    /* Outer closed-loop position / Kanayama gains */
    float kp_pos_m_s_per_m;     /* Along-track / settle distance P (1/s) */
    float kp_lat_rad_per_m2;    /* Kanayama lateral gain K_y (rad / m^2) */
    float kp_yaw_straight;      /* Heading P during straight/arc (1/s) */
    float kp_yaw_pivot;         /* Angle P during in-place pivot (1/s) */
    float kp_pos_pivot;         /* Anti-creep longitudinal lock during pivot (1/s) */

    /* Outer correction clamps */
    float max_v_corr_m_s;
    float max_w_corr_rad_s;
    float max_v_settle_m_s;
    float max_w_settle_rad_s;

    /* Terminal settle thresholds & gate */
    float settle_entry_dist_m;  /* Switch to active position lock below this rem (m) */
    float settle_entry_yaw_rad; /* Switch to active angle lock below this rem (rad) */
    float pos_tol_m;            /* Done position tolerance (default 0.002 m = 2 mm) */
    float yaw_tol_rad;          /* Done heading tolerance (default ~0.8 deg) */
    float v_stop_tol_m_s;       /* Done linear speed tolerance (default 0.03 m/s) */
    float w_stop_tol_rad_s;     /* Done yaw rate tolerance (default 0.15 rad/s) */
    uint16_t settle_hold_ticks; /* Consecutive ticks in tolerance before DONE */
    uint16_t settle_timeout_ms; /* Max time spent in SETTLE before finishing */

    /* Type6-style crash / stall watchdog */
    uint16_t error_limit;       /* Trips FAULT_STALL at >= error_limit (default 1000) */
} MProfParams;

typedef struct {
    int32_t start_cnt_l;
    int32_t start_cnt_r;
    int32_t prev_dl;
    int32_t prev_dr;
    float prev_raw_yaw_rad;
    float init_theta_rad;

    float s_meas_m;             /* Integrated longitudinal arc length from start */
    float x_meas_m;             /* Local frame X (m, + along initial heading) */
    float y_meas_m;             /* Local frame Y (m, +90 deg CCW from X) */
    float theta_meas_rad;       /* Unwrapped local heading relative to init (rad) */
} MProfPose;

typedef struct {
    float s_ref_m;
    float x_ref_m;
    float y_ref_m;
    float theta_ref_rad;
    float v_ff_m_s;
    float a_ff_m_s2;
    float omega_ff_rad_s;
    float alpha_ff_rad_s2;

    float e_along_m;
    float e_lat_m;
    float e_theta_rad;

    InvDynRef inner_ref;
    InvDynOutput inner_out;
    uint8_t phase;
    uint8_t status;
    uint16_t error_counter;
} MProfOutput;

typedef struct {
    MProfParams params;
    MProfPose pose;
    InvDynState inner;

    uint8_t primitive;
    uint8_t phase;
    uint8_t status;

    /* Commanded primitive parameters */
    float target_dist_m;
    float target_yaw_rad;
    float v_max_m_s;
    float v_end_m_s;
    float a_acc_m_s2;
    float a_dec_m_s2;
    float w_max_rad_s;
    float alpha_acc_rad_s2;
    float alpha_dec_rad_s2;

    /* Slalom / Arc parameters */
    float entry_m;
    float exit_m;
    float turn_duration_s;
    float turn_elapsed_s;
    float turn_w_peak_rad_s;
    float arc_stage_start_s_m;
    uint8_t stop_at_end;

    /* Running ideal reference state */
    float s_ref_m;
    float x_ref_m;
    float y_ref_m;
    float theta_ref_rad;
    float v_prof_m_s;
    float w_prof_rad_s;

    /* Optional Layer 6 IR wall correction hook */
    float ext_e_lat_m;
    float ext_e_theta_rad;
    float ext_weight;

    /* Settle & watchdog counters */
    uint16_t settle_ok_ticks;
    uint16_t settle_elapsed_ms;
    uint16_t hold_remaining_ms;
    int32_t error_counter;
} MProfState;

/* Populate default outer + inner parameters derived from PTIT floor tests. */
void MProf_DefaultParams(MProfParams *p);

/* Initialize outer + inner controller states. */
void MProf_Init(MProfState *st, const MProfParams *params, const InvDynParams *inner_params);

/* Reset active motion and inner PI integrators. */
void MProf_Reset(MProfState *st);

/* Optional Layer 6 hook: inject IR wall lateral/heading error (weight 0..1). */
void MProf_SetWallCorrection(MProfState *st, float e_lat_m, float e_theta_rad, float weight);

/* Start closed-loop straight segment (+dist forward, -dist reverse).
 * Carry over v_start_m_s >= 0 and v_end_m_s >= 0 (v_end == 0 stops & settles). */
uint8_t MProf_StartStraight(MProfState *st,
                            int32_t cur_cnt_l,
                            int32_t cur_cnt_r,
                            float cur_yaw_rad,
                            float dist_m,
                            float v_start_m_s,
                            float v_max_m_s,
                            float v_end_m_s,
                            float accel_m_s2,
                            float decel_m_s2);

/* Continuous carry-over straight: preserves InvDyn PI integrators and aligns
 * local heading to ref_yaw_rad (global target heading) instead of resetting
 * to drifted cur_yaw_rad. */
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
                            float decel_m_s2);

/* Start closed-loop in-place pivot (+delta_yaw_rad CCW, -delta_yaw_rad CW). */
uint8_t MProf_StartPivot(MProfState *st,
                         int32_t cur_cnt_l,
                         int32_t cur_cnt_r,
                         float cur_yaw_rad,
                         float delta_yaw_rad,
                         float w_max_rad_s,
                         float alpha_acc_rad_s2,
                         float alpha_dec_rad_s2);

/* Start Type6-style 3-stage smooth raised-cosine Slalom / Curved Arc:
 *   entry_m straight -> smooth bell turn of delta_yaw_rad at min radius R_min_m -> exit_m straight.
 * Automatically caps v_turn to obey max_lat_accel_m_s2 (friction circle). */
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
                       uint8_t stop_at_end);

/* Continuous carry-over arc: preserves InvDyn PI integrators and aligns
 * local heading to ref_yaw_rad (global heading entering the arc). */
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
                       uint8_t stop_at_end);

/* Start active stationary brake hold (v=0, w=0 position+heading lock) for hold_ms. */
uint8_t MProf_StartHold(MProfState *st,
                        int32_t cur_cnt_l,
                        int32_t cur_cnt_r,
                        float cur_yaw_rad,
                        uint16_t hold_ms);

/* Advance 1 ms closed-loop tick: Pose -> Profiler -> Outer P/Kanayama -> InvDyn + VMComp. */
void MProf_Step(MProfState *st,
                int32_t cur_cnt_l,
                int32_t cur_cnt_r,
                float v_meas_m_s,
                float cur_yaw_rad,
                float omega_meas_rad_s,
                const VMCompState *vm_state,
                uint32_t now_ms,
                float dt_s,
                MProfOutput *out);

#endif /* MOTION_PROFILE_CTRL_H */
