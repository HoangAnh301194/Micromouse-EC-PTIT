#ifndef DIAGONAL_BENCH_H
#define DIAGONAL_BENCH_H
#include <stdint.h>
#include "diag_cal_profile.h"
/* Experimental thresholds from centered Fomex LUT max(median+2*spread).
 * L45/R45: 736.54/618.24; L0/R0: 802.19/1041.77.
 * These are proximity triggers, not calibrated metric distances.
 * Front L90/R90 are additional early-warning cues in B2/B3.
 * Positive differential PPS = turn right (left wheel faster). */
#define DB_SCHEMA 5U
#define DB_RECOVERY_GAIN 0.50f
#define DB_RECOVERY_LOOKAHEAD_MM 75.0f
#define DB_RECOVERY_MAX_DEG 5.0f
#define DB_RECOVERY_SETTLE_YAW_DEG 1.0f
#define DB_RECOVERY_CLEAR_MS 50U
#define DB_RECOVERY_SETTLE_MS 100U
#define DB_RECOVERY_SPEED_SCALE 0.65f
#define DB_RECOVERY_MAX_MM 300.0f
#define DB_RECOVERY_MAX_MS 4500U
#define DB_PRIORITY_PPS 100.0f
#define DB_STRONG_PPS 250.0f
#define DB_APPROACH_MM 90.0f
#define DB_PLANNER_MIN_MM_S 200.0f
#define DB_FRONT_L_ON 100U
#define DB_FRONT_R_ON 100U
#define DB_DIAG_TEST_FRONT_ON 60U
#define DB_STEER_MAX_PPS 650.0f
#define DB_STEER_SLEW_PPS 12.0f
#define DB_DIAG_L_ON 740U
#define DB_DIAG_R_ON 620U
#define DB_SIDE_L_ON 810U
#define DB_SIDE_R_ON 1050U
#define DB_POST_L_ON 350U
#define DB_POST_R_ON 450U
#define DB_POST_L_OFF 150U
#define DB_POST_R_OFF 180U
#define DB_MAX_PPS 4000U
/* Calibration must measure the signed along-track axle offset relative to
 * the geometric post projection at the falling edge, for each sensor.
 * Default is deliberately capture-only; do not use unanchored LUT phase. */
#ifndef DB_POST_CAL_VALID
#define DB_POST_CAL_VALID 0
#endif
#if DB_POST_CAL_VALID
#if !defined(DB_POST_L_EDGE_MM) || !defined(DB_POST_R_EDGE_MM)
#error "B3 requires measured left/right post falling-edge offsets"
#endif
#else
#define DB_POST_L_EDGE_MM 0.0f
#define DB_POST_R_EDGE_MM 0.0f
#endif
/* Pure correction gate; no pose mutation in the controller module. */
float DB_PostCorrection(unsigned calibrated,unsigned unique_isolated,
                        float error,float cumulative,float cross,float heading_error);
typedef struct {
    uint8_t active[6],on_count[6],off_count[6];
    uint8_t post_active[2],post_high[2],post_low[2];
    uint16_t peak[2];
    float first_low_s[2],post_start[2],post_peak_s[2];
    float steer_pps;
    uint32_t scan;
} DB_State;
typedef struct {
    uint8_t event_mask,diag_mask,side_mask,front_mask,conflict,priority,entry_blocked;
    int8_t hold_dir; /* Direction away from the last unilateral cue, right positive. */
    uint16_t peak[2];
    float edge_s[2],peak_s[2],width[2];
    float steer_pps,diag_pps,side_pps,front_pps,speed_scale,cue_pps;
} DB_Output;
typedef enum {DB_TRACKING=0,DB_AVOIDANCE=1,DB_RECOVERY=2} DB_Mode;
typedef struct {
    uint8_t mode;
    int8_t hold_dir;
    uint16_t clear_ticks,settle_ticks,elapsed_ticks;
    float start_mm;
} DB_Recovery;
typedef struct {
    float correction_deg,speed_scale;
    uint8_t mode,blocked,timeout;
} DB_RecoveryOutput;
void DB_RecoveryReset(DB_Recovery *r);
/* cross and yaw_error are RIGHT-positive. correction is added to CCW yaw
 * reference. method selects enabled IR pairs. variant: 0 schema4, 1 high gain,
 * 2 recovery, 3 recovery + error scheduled slowdown. Called once per 1ms. */
DB_RecoveryOutput DB_RecoveryStep(DB_Recovery *r,DB_Output *o,unsigned method,
    unsigned variant,float distance,float remaining,float cross,float yaw_error,float gz);
void DB_Reset(DB_State *s);
float DB_CombineSteer(const DB_Output *o,float heading_pps,float cap_pps);
/* Shared 1 ms speed ramp: ordinary 2.0 mm/s, recovery rise 0.5 mm/s per tick. */
float DB_DiagRampSpeed(float base,float target,float speed_scale,uint8_t *resume_ramp);
/* Scale steering that would increase lateral departure from the diagonal line. */
float DB_CorridorSteerScale(float cross, float yaw_error, float steer_pps);
/* ADC: L45,R45,L0,R0,L90,R90. Fresh scan advances hysteresis only once.
 * remaining/yaw safety and the motor controller remain caller-owned. */
DB_Output DB_Step(DB_State *s,unsigned method,uint32_t scan,const uint16_t adc[6],
                  float distance,float remaining,float yaw_error);
DB_RecoveryOutput DB_DiagTestStep(DB_State *s, DB_Recovery *r, DB_Output *out,
    unsigned method, unsigned variant, uint32_t scan, const uint16_t adc[6],
    float distance, float remaining, float cross, float yaw_error, float gz);
/* Profile is loaded and validated once before motion. Preserve DB legacy
 * thresholds, gains and hysteresis by converting raw to equivalent ADC. */
static inline DB_RecoveryOutput DB_DiagProfileStep(DB_State *s,DB_Recovery *r,DB_Output *out,
    const DiagCalProfile *profile,unsigned method,unsigned variant,uint32_t scan,const uint16_t raw[6],
    float distance,float remaining,float cross,float yaw_error,float gz){
    const uint16_t on[6]={DB_DIAG_L_ON,DB_DIAG_R_ON,DB_SIDE_L_ON,DB_SIDE_R_ON,
        DB_DIAG_TEST_FRONT_ON,DB_DIAG_TEST_FRONT_ON};
    uint16_t adc[6];
    for(unsigned k=0;k<6;k++)adc[k]=DGC_Normalize(profile,k,raw[k],on[k]);
    return DB_DiagTestStep(s,r,out,method,variant,scan,adc,distance,remaining,cross,yaw_error,gz);
}
#endif
