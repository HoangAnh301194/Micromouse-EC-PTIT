#ifndef PATH_MOTION_CORE_H
#define PATH_MOTION_CORE_H
/* Shared Mode5 / Mode7 MProf path law. Map ownership, planner, fixture
 * geometry and motor/IR guards remain in their respective callers. */
#include <math.h>
#include "diagonal_bench.h"
#include "turn_arc_core.h"

#define PATH_MPROF_ACCEL_MM_S2 2000.0f
#define PATH_MPROF_START_ACCEL_MM_S2 1800.0f
#define PATH_MPROF_HEADING_KP 38.0f
#define PATH_MPROF_GYRO_KD 8.5f
#define PATH_MPROF_STEER_CAP_PPS 2500.0f
#define PATH_MPROF_ENTRY_RESERVE_MM 20.0f
#define PATH_MPROF_STOP_RESERVE_MM 16.0f
typedef struct {
    float left_pps,right_pps,heading_pps,steer_pps,correction_deg,corridor_scale;
} PathMotion_Refs;
static inline float PathMotion_Clamp(float v,float lo,float hi)
{ return fminf(hi,fmaxf(lo,v)); }
static inline uint8_t PathMotion_ArcEntryOK(float speed,float end_speed,float cross,
    float heading_error,float gz,const DB_Output *o,const DB_RecoveryOutput *r)
{
    return end_speed>0.0f && speed>=0.75f*end_speed && speed<=1.25f*end_speed &&
        fabsf(cross)<=12.0f && fabsf(heading_error)<=5.0f && fabsf(gz)<=30.0f &&
        (!o || !o->entry_blocked) && (!r || !r->blocked);
}
static inline uint8_t PathMotion_EndOK(float cross,float heading_error,
    const DB_Output *o,const DB_RecoveryOutput *r)
{
    return fabsf(cross)<=3.0f && fabsf(heading_error)<=2.0f &&
        (!o || !o->entry_blocked) && (!r || !r->blocked);
}
static inline PathMotion_Refs PathMotion_StraightStep(float remaining,float cross,
    float heading_error,float target_yaw,float yaw,float gz,float max_speed,float end_speed,
    uint8_t first,uint8_t diagonal,float heading_kp,float gyro_kd,float cap_pps,
    const DB_Output *o,const DB_RecoveryOutput *r,uint8_t *resume,float *speed)
{
    PathMotion_Refs z={0};
    float accel=first?PATH_MPROF_START_ACCEL_MM_S2:PATH_MPROF_ACCEL_MM_S2;
    float target;
    if(end_speed>0.0f){
        float rem=fmaxf(0.0f,remaining-PATH_MPROF_ENTRY_RESERVE_MM);
        target=fmaxf(38.0f,fminf(max_speed,sqrtf(end_speed*end_speed+2.0f*accel*rem)));
    }else if(remaining>PATH_MPROF_STOP_RESERVE_MM){
        float rem=remaining-PATH_MPROF_STOP_RESERVE_MM;
        target=fminf(max_speed,sqrtf(38.0f*38.0f+2.0f*accel*rem));
    }else{
        target=PathMotion_Clamp(remaining*(38.0f/PATH_MPROF_STOP_RESERVE_MM),0.0f,38.0f);
    }
    if(diagonal && r){
        target=end_speed>0.0f?fmaxf(38.0f,target*r->speed_scale):target*r->speed_scale;
        *speed=DB_DiagRampSpeed(*speed,target,r->speed_scale,resume);
    }else{
        float up_change=accel*TURN_ARC_DT_S;
        float dn_change=(end_speed<=0.0f?1.60f:1.35f)*accel*TURN_ARC_DT_S;
        *speed+=PathMotion_Clamp(target-*speed,-dn_change,up_change);
    }
    float stop_taper=(end_speed<=0.0f && remaining<30.0f)
                         ?PathMotion_Clamp(remaining/30.0f,0.15f,1.0f):1.0f;
    float base=*speed*TURN_ARC_COUNTS_PER_MM;
    float cap=fminf(cap_pps,0.4f*base)*stop_taper;
    z.correction_deg=(diagonal && r?r->correction_deg:PathMotion_Clamp(cross*0.4f,-5.0f,5.0f))*stop_taper;
    z.heading_pps=DriveHeading_Steer(target_yaw+z.correction_deg,yaw,gz,heading_kp,gyro_kd,cap);
    z.steer_pps=z.heading_pps;z.corridor_scale=1.0f;
    if(diagonal && o){
        z.steer_pps=DB_CombineSteer(o,z.heading_pps,cap);
        z.corridor_scale=DB_CorridorSteerScale(cross,heading_error,z.steer_pps);
        z.steer_pps*=z.corridor_scale;
    }
    DriveBase_DesaturateDiff(base,z.steer_pps,TURN_ARC_WHEEL_MAX_PPS,
                             fminf(300.0f,0.5f*base),&z.left_pps,&z.right_pps);
    return z;
}
#endif
