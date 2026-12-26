#ifndef TURN_ARC_CORE_H
#define TURN_ARC_CORE_H

#include "drive_base_core.h"
#include "robot_physics.h"
#include <stdint.h>

#define TURN_ARC_WHEEL_DIA_MM   WHEEL_DIAMETER_MM
#define TURN_ARC_WHEEL_BASE_MM  WHEEL_BASE_MM
#define TURN_ARC_COUNTS_PER_MM  ((float)ONEBOX_TARGET_L / ONEBOX_CELL_MM)
#define TURN_ARC_WHEEL_MAX_PPS  8000.0f
#define TURN_ARC_DT_S           0.001f
#define TURN_ARC_MAZE_SPEED_MM_S 450.0f
#define TURN_ARC_MAZE_SEARCH_SPEED_MM_S 425.0f
#define TURN_ARC_OUT_MAX_MM (0.75f * ONEBOX_CELL_MM)

typedef enum {
    TURN_ARC_SS90E = 0,
    TURN_ARC_SS90F = 1,
    TURN_ARC_SS180 = 2,
    TURN_ARC_SD45  = 3,
    TURN_ARC_DS45  = 4,
    TURN_ARC_SD135 = 5,
    TURN_ARC_DS135 = 6,
    TURN_ARC_DD90  = 7,
    TURN_ARC_KIND_COUNT = 8
} TurnArc_Kind;

typedef enum {
    TURN_ARC_PHASE_IDLE   = 0,
    TURN_ARC_PHASE_ENTRY  = 1,
    TURN_ARC_PHASE_ACCEL  = 2,
    TURN_ARC_PHASE_CRUISE = 3,
    TURN_ARC_PHASE_DECEL  = 4,
    TURN_ARC_PHASE_EXIT   = 5
} TurnArc_Phase;

typedef struct {
    uint8_t kind;
    int8_t dir;            /* +1 Left (CCW), -1 Right (CW) */
    float speed_mm_s;
    float max_w_dps;
    float alpha_dps2;
    float entry_mm;
    float exit_mm;
    float angle_kp;
    float gyro_rate_kp;
    float heading_kp;
    uint16_t max_pwm;
    uint8_t measured_brake; /* Shared measured MProf braking / terminal settle. */
} TurnArc_Config;

typedef enum {
    TURN_ARC_EXIT_NONE=0, TURN_ARC_EXIT_YAW_GZ=1, TURN_ARC_EXIT_DISTANCE=2,
    TURN_ARC_EXIT_TIMEOUT=3, TURN_ARC_EXIT_INVALID=4
} TurnArc_ExitReason;

typedef struct {
    uint8_t phase;
    uint8_t initialized;
    uint8_t done;
    uint8_t timed_out;
    uint8_t exit_reason; /* Diagnostic only; does not enter the control law. */
    uint8_t terminal_settle; /* Latched when measured yaw rate is low near target. */
    float target_angle_deg;
    float prev_yaw_deg;
    float rel_yaw_deg;
    float angle_error_deg;
    float elapsed_s;
    float timeout_s;
    float exit_start_mm;
    float v_ref_mm_s;
    float w_target_dps;
    float w_cmd_dps;
    float left_ref_pps;
    float right_ref_pps;
    float spatial_rate; /* filtered measured/reference forward speed */
} TurnArc_State;

/* Populate factory-calibrated clothoid turn arc preset for 180 mm cell geometry. */
void TurnArc_GetPreset(uint8_t kind, int8_t dir, TurnArc_Config *out);

/* Shared calibrated maze SS90E/F configuration. mode_mm_s is the requested
 * straight travel speed, not the capped arc speed. chained selects short entry.
 * Returns 0 if unsupported kind or requested straight speed is too low. */
uint8_t TurnArc_GetMaze90Config(uint8_t kind, int8_t dir, float mode_mm_s,
                               uint8_t chained, uint8_t mprof, TurnArc_Config *out);

/* Shared Mode 5 / Mode 7 path presets and ideal kinematic integration.
 * The model is not physical acceptance; it uses the very same 1 ms law. */
void TurnArc_GetPathPreset(uint8_t kind, int8_t dir, TurnArc_Config *out);
typedef struct { float s_mm, yaw_deg, gz_dps, forward_mm, left_mm; } TurnArc_IdealPose;
uint8_t TurnArc_IdealStep(TurnArc_State *s, const TurnArc_Config *c,
                          TurnArc_IdealPose *p, float dt_s);
uint8_t TurnArc_PathModel(const TurnArc_Config *c, TurnArc_IdealPose *p);
/* Non-timed path SS180: match angular rate to measured encoder speed.
 * Keep the nominal translational reference and timeout/pose checks. */
uint8_t TurnArc_StepSpatial(TurnArc_State *s,const TurnArc_Config *c,
    float dist_mm,float yaw_deg,float gz_dps,float v_meas_mm_s,float dt_s);
uint8_t TurnArc_PathTrackingOK(const TurnArc_State *s,const TurnArc_Config *c,
                               float dist_mm,float planned_mm);
uint8_t TurnArc_PathExitOK(const TurnArc_State *s,const TurnArc_Config *c,
                           float dx_mm,float dy_mm);

/* Convert nominal differential to measured B_eff, preserving common speed.
 * Apply once to already wheel-limited references, only for measured MProf arcs. */
void TurnArc_MProfWheelRefs(const TurnArc_Config *c, float *left_pps, float *right_pps);

/* Measured mode may not treat distance fallback as angular success. */
uint8_t TurnArc_ExitSettled(const TurnArc_State *s, const TurnArc_Config *c);
/* Project axle distance onto the initial and outgoing orthogonal axes.
 * Callers choose origin (maze cell center vs test arc-entry); delta math shared. */
void TurnArc_ProjectDelta(float ds_mm,float prev_rel_deg,float rel_deg,int8_t dir,
                          float *forward_mm,float *outgoing_mm);

/* Return human-readable preset code ("SS90E", ..., "DD90"). */
const char *TurnArc_KindName(uint8_t kind);

/* Signed nominal target turn angle in degrees (+CCW left, -CW right). */
float TurnArc_TargetAngleDeg(uint8_t kind, int8_t dir);

/* Return 1 when all TurnArc_Config parameters are finite and within safe physical bounds. */
uint8_t TurnArc_ConfigValid(const TurnArc_Config *c);

/* Initialize turn arc state machine at initial_yaw_deg. */
void TurnArc_Start(TurnArc_State *s, const TurnArc_Config *c, float initial_yaw_deg);

/* Reset state machine to idle. */
void TurnArc_Reset(TurnArc_State *s);

/* Advance 5-phase clothoid turn arc controller by dt_s; returns 1 while valid. */
uint8_t TurnArc_Step(TurnArc_State *s,
                     const TurnArc_Config *c,
                     float dist_mm,
                     float yaw_deg,
                     float gz_dps,
                     float dt_s);

#endif
