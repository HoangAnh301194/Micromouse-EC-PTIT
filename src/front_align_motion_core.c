#include "front_align_motion_core.h"
#include <math.h>

uint8_t FA_MotionFrontVisible(uint16_t l90, uint16_t r90,
                             uint16_t ref_l90, uint16_t ref_r90,
                             uint16_t open_l90,uint16_t open_r90,
                             uint16_t off_l90,uint16_t off_r90)
{
    uint16_t th_l=open_l90<ref_l90?(uint16_t)(open_l90+(ref_l90-open_l90)/6U):(uint16_t)(off_l90/2U);
    uint16_t th_r=open_r90<ref_r90?(uint16_t)(open_r90+(ref_r90-open_r90)/6U):(uint16_t)(off_r90/2U);
    return l90>=th_l && r90>=th_r;
}

FA_MotionResult FA_MotionStep(FA_Core *s,const FA_Config *cfg,uint32_t ticks,
                             uint16_t l90,uint16_t r90,
                             uint16_t ref_l90,uint16_t ref_r90,
                             uint16_t open_l90,uint16_t open_r90,
                             uint16_t off_l90,uint16_t off_r90,
                             float gz_dps,int32_t dl,int32_t dr,float yaw_err)
{
    if(!s || !FA_ConfigValid(cfg) || cfg->hold || !isfinite(yaw_err) ||
       !isfinite(gz_dps) || l90>4095U || r90>4095U ||
       !ref_l90 || !ref_r90 || ref_l90>4095U || ref_r90>4095U)
        return FA_MOTION_INVALID;
    if(dl>750 || dl< -750 || dr>750 || dr< -750 || fabsf(yaw_err)>30.0f)
        return FA_MOTION_RANGE;
    if(!FA_MotionFrontVisible(l90,r90,ref_l90,ref_r90,open_l90,open_r90,off_l90,off_r90))
        return FA_MOTION_WALL_LOST;
    if(ticks>4000U) return FA_MOTION_TIMEOUT;
    if(ticks==1U || ticks%2U==0U){
        if(!FA_Step(s,cfg,l90,r90,ref_l90,ref_r90,gz_dps,FA_DT))return FA_MOTION_INVALID;
        if(s->settle_ticks>=FA_SETTLE_TICKS)return FA_MOTION_SETTLED;
    }
    return FA_MOTION_ACTIVE;
}
