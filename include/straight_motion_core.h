#ifndef STRAIGHT_MOTION_CORE_H
#define STRAIGHT_MOTION_CORE_H

#include "double_wall_core.h"
#include "drive_base_core.h"
#include "longitudinal_cal_core.h"
#include <stdint.h>

/* Shared MProf straight kinematic limits (decoded encoder counts/s^2). */
#define STRAIGHT_ACCEL_PPS2 6000.0f
#define STRAIGHT_DECEL_PPS2 6000.0f
#define STRAIGHT_SEARCH_RAMP_MS 200U
#define STRAIGHT_FAST_RAMP_MS 420U
#define STRAIGHT_SPEED_RAMP_MS 400U
#define STRAIGHT_SPEED_ACCEL_PPS2 9000.0f
#define STRAIGHT_SPEED_DECEL_PPS2 9000.0f

static inline uint32_t StraightMotion_RampMs(uint8_t profile,uint8_t preplanned){
    return profile==2U?STRAIGHT_SPEED_RAMP_MS:
           profile==0U && !preplanned?STRAIGHT_SEARCH_RAMP_MS:STRAIGHT_FAST_RAMP_MS;
}
static inline float StraightMotion_AccelPps2(uint8_t profile){
    return profile==2U?STRAIGHT_SPEED_ACCEL_PPS2:STRAIGHT_ACCEL_PPS2;
}
static inline float StraightMotion_DecelPps2(uint8_t profile){
    return profile==2U?STRAIGHT_SPEED_DECEL_PPS2:STRAIGHT_DECEL_PPS2;
}

/* Shared 1 kHz MProf straight reference generator. The callers own
 * route/cell updates, motion guards and turn/align transitions. */
typedef struct {
    float steer_pps, previous_pps;
    uint8_t signature, slew_ticks;
} StraightMotion_State;

typedef enum { STRAIGHT_FRONT_CLEAR, STRAIGHT_FRONT_END, STRAIGHT_FRONT_FAULT } StraightMotion_Front;

void StraightMotion_Reset(StraightMotion_State *s, float entry_pps);
float StraightMotion_ProfileCap(const DW_Config *cfg, uint8_t profile);
uint8_t StraightMotion_WallMask(uint8_t *left, uint8_t *right,
                                uint16_t *deb_l, uint16_t *deb_r,
                                uint16_t adc_l, uint16_t adc_r,
                                uint16_t on_l, uint16_t off_l,
                                uint16_t on_r, uint16_t off_r);
uint8_t StraightMotion_Steer(StraightMotion_State *s, DW_Core *dw, const DW_Config *cfg,
                             uint8_t profile, uint8_t mask, uint8_t near_turn,
                             uint8_t arc_armed, uint16_t l, uint16_t r,
                             uint16_t ref_l, uint16_t ref_r, float heading_deg,
                             float yaw_deg, float gz_dps);
/* Preplanned envelope is an explicit task boundary (e.g. approach to next arc).
 * In normal straight mode use a physical remaining-distance brake envelope. */
void StraightMotion_References(StraightMotion_State *s, uint8_t profile,
                               uint32_t ticks, int32_t remaining_counts,
                               float base_pps, float steer_pps,
                               uint8_t preplanned, float *left_pps, float *right_pps);
StraightMotion_Front StraightMotion_FrontGate(int32_t remaining_counts,
                     uint16_t fl,uint16_t fr,uint16_t ref_l,uint16_t ref_r,
                     uint8_t allow_end_wall,uint8_t strict_saturation);
float StraightMotion_FrontApproachLimit(uint16_t fl,uint16_t fr,
                                        uint16_t ref_l,uint16_t ref_r,
                                        uint16_t open_l,uint16_t open_r,
                                        float base_limit_pps,float decel_pps2);

/* Both callers use identical LC freshness, +/-12 mm bound and invalid-sample
 * handling. Consumed=0 means no fresh scan; result describes accepted/rejected. */
uint8_t StraightMotion_LCStep(LC_State *lc,const LC_Config *cfg,const LC_Input *in,
                              uint32_t scan,uint32_t *last_scan,LC_StepResult *out,
                              float *previous_corr);
#endif
