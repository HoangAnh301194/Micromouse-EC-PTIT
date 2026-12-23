#ifndef FRONT_ALIGN_MOTION_CORE_H
#define FRONT_ALIGN_MOTION_CORE_H
#include "front_align_core.h"

typedef enum {
    FA_MOTION_ACTIVE = 0,
    FA_MOTION_SETTLED,
    FA_MOTION_WALL_LOST,
    FA_MOTION_TIMEOUT,
    FA_MOTION_RANGE,
    FA_MOTION_INVALID
} FA_MotionResult;

/* Finite MProf alignment; both front channels must see the wall.
 * Call at 1 kHz with encoder deltas measured from alignment entry and
 * yaw error measured against the intended straight heading. */
uint8_t FA_MotionFrontVisible(uint16_t l90, uint16_t r90,
                             uint16_t ref_l90, uint16_t ref_r90,
                             uint16_t open_l90,uint16_t open_r90,
                             uint16_t off_l90,uint16_t off_r90);
FA_MotionResult FA_MotionStep(FA_Core *s,const FA_Config *cfg,uint32_t ticks,
                             uint16_t l90,uint16_t r90,
                             uint16_t ref_l90,uint16_t ref_r90,
                             uint16_t open_l90,uint16_t open_r90,
                             uint16_t off_l90,uint16_t off_r90,
                             float gz_dps,int32_t dl,int32_t dr,float yaw_err);
#endif
