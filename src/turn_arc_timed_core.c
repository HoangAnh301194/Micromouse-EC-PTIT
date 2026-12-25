#include "turn_arc_timed_core.h"
#include <math.h>
#include <string.h>
#define PI_F 3.14159265358979323846f
#define AREA 0.7f
#define RAMP 0.3f
/* Raised-cosine rise/fall, constant plateau. Q16 angular rate and
 * normalized cumulative angle, 404 bytes in Flash; no stored x/y path. */
static const uint16_t profile[101][2]={
    {0U,0U},
    {180U,1U},
    {716U,7U},
    {1604U,23U},
    {2833U,54U},
    {4390U,105U},
    {6258U,181U},
    {8417U,286U},
    {10842U,423U},
    {13507U,597U},
    {16384U,810U},
    {19440U,1066U},
    {22642U,1366U},
    {25955U,1713U},
    {29342U,2108U},
    {32767U,2552U},
    {36193U,3044U},
    {39580U,3585U},
    {42893U,4175U},
    {46095U,4810U},
    {49151U,5491U},
    {52028U,6214U},
    {54693U,6976U},
    {57118U,7775U},
    {59277U,8607U},
    {61145U,9468U},
    {62702U,10353U},
    {63931U,11258U},
    {64819U,12178U},
    {65355U,13108U},
    {65535U,14043U},
    {65535U,14979U},
    {65535U,15916U},
    {65535U,16852U},
    {65535U,17788U},
    {65535U,18724U},
    {65535U,19660U},
    {65535U,20597U},
    {65535U,21533U},
    {65535U,22469U},
    {65535U,23405U},
    {65535U,24342U},
    {65535U,25278U},
    {65535U,26214U},
    {65535U,27150U},
    {65535U,28086U},
    {65535U,29023U},
    {65535U,29959U},
    {65535U,30895U},
    {65535U,31831U},
    {65535U,32768U},
    {65535U,33704U},
    {65535U,34640U},
    {65535U,35576U},
    {65535U,36512U},
    {65535U,37449U},
    {65535U,38385U},
    {65535U,39321U},
    {65535U,40257U},
    {65535U,41193U},
    {65535U,42130U},
    {65535U,43066U},
    {65535U,44002U},
    {65535U,44938U},
    {65535U,45874U},
    {65535U,46811U},
    {65535U,47747U},
    {65535U,48683U},
    {65535U,49619U},
    {65535U,50556U},
    {65535U,51492U},
    {65355U,52427U},
    {64819U,53357U},
    {63931U,54277U},
    {62702U,55182U},
    {61145U,56067U},
    {59277U,56928U},
    {57118U,57760U},
    {54693U,58559U},
    {52028U,59321U},
    {49151U,60044U},
    {46095U,60725U},
    {42893U,61360U},
    {39580U,61950U},
    {36193U,62491U},
    {32768U,62983U},
    {29342U,63427U},
    {25955U,63822U},
    {22642U,64169U},
    {19440U,64469U},
    {16384U,64725U},
    {13507U,64938U},
    {10842U,65112U},
    {8417U,65249U},
    {6258U,65354U},
    {4390U,65430U},
    {2833U,65481U},
    {1604U,65512U},
    {716U,65528U},
    {180U,65534U},
    {0U,65535U}
};
static float clamp_t(float a,float lo,float hi){return fmaxf(lo,fminf(a,hi));}
static float wrap_t(float a){while(a>180.0f)a-=360.0f;while(a<-180.0f)a+=360.0f;return a;}
static float lookup(float u,unsigned col){
    float z=100.0f*clamp_t(u,0.0f,1.0f);
    unsigned i=(unsigned)z;
    if(i>=100U)return profile[100][col]/65535.0f;
    return (profile[i][col]+(z-i)*((float)profile[i+1][col]-profile[i][col]))/65535.0f;
}
void TurnArc_GetTimedPreset(uint8_t kind,int8_t dir,TurnArc_Config *out){
    if(!out || kind>=TURN_ARC_KIND_COUNT)return;
    TurnArc_GetPathPreset(kind,dir,out);
    out->measured_brake=1U;
    /* Fit endpoints offline to the existing Mode 5 geometric model.
       SS90E/F target out 75 mm; SS180 target sideways 180 mm.
       These are kinematic candidates, not floor-validated presets. */
    switch(kind){
    case TURN_ARC_SS90E:case TURN_ARC_SS90F:
        out->speed_mm_s=320.0f*1.40f;out->max_w_dps=347.8f*1.40f;out->alpha_dps2=7500.0f*1.40f*1.40f;
        out->entry_mm=3.5f;out->exit_mm=4.0f;break;
    case TURN_ARC_SS180:
        out->speed_mm_s=273.3f*1.20f;out->max_w_dps=181.5f*1.20f;out->alpha_dps2=1100.0f*1.20f*1.20f;
        out->entry_mm=5.17f;out->exit_mm=5.0f;out->heading_kp*=2.40f;break;
    case TURN_ARC_SD45:case TURN_ARC_DS45:
        out->speed_mm_s=246.4f*1.50f;out->max_w_dps=244.5f*1.50f;out->alpha_dps2=4917.8f*1.50f*1.50f;
        out->entry_mm=26.59f;out->exit_mm=15.0f;break;
    case TURN_ARC_SD135:case TURN_ARC_DS135:
        out->speed_mm_s=225.0f*1.50f;out->max_w_dps=263.0f*1.50f;out->alpha_dps2=1896.7f*1.50f*1.50f;
        out->entry_mm=11.8f;out->exit_mm=10.0f;out->heading_kp*=1.35f;break;
    case TURN_ARC_DD90:
        out->speed_mm_s=230.0f*1.50f;out->max_w_dps=315.5f*1.50f;out->alpha_dps2=4094.3f*1.50f*1.50f;
        out->entry_mm=22.28f;out->exit_mm=5.0f;break;
    default:break;
    }
}
uint8_t TurnArc_TimedStart(TurnArc_Timed *t,const TurnArc_Config *c){
    if(!t)return 0U;
    memset(t,0,sizeof(*t));
    if(!TurnArc_ConfigValid(c))return 0U;
    float angle=fabsf(TurnArc_TargetAngleDeg(c->kind,c->dir));
    /* Limit both peak angular rate and peak slope of the raised cosine. */
    float alpha_cap=sqrtf(2.0f*RAMP*angle*c->alpha_dps2/(PI_F*AREA));
    t->peak_dps=fminf(c->max_w_dps,alpha_cap);
    t->duration_s=angle/(AREA*t->peak_dps);
    return isfinite(t->duration_s) && t->duration_s>0.0f;
}
static void wheel_ref(TurnArc_State *s){
    float base=s->v_ref_mm_s*TURN_ARC_COUNTS_PER_MM;
    float diff=0.5f*TURN_ARC_WHEEL_BASE_MM*s->w_cmd_dps*(PI_F/180.0f)*TURN_ARC_COUNTS_PER_MM;
    float budget=fmaxf(0.0f,TURN_ARC_WHEEL_MAX_PPS-fabsf(diff));
    base=clamp_t(base,-budget,budget);
    s->left_ref_pps=clamp_t(base-diff,-TURN_ARC_WHEEL_MAX_PPS,TURN_ARC_WHEEL_MAX_PPS);
    s->right_ref_pps=clamp_t(base+diff,-TURN_ARC_WHEEL_MAX_PPS,TURN_ARC_WHEEL_MAX_PPS);
}
uint8_t TurnArc_TimedStep(TurnArc_Timed *t,TurnArc_State *s,const TurnArc_Config *c,
                          float dist_mm,float yaw_deg,float gz_dps,float dt_s){
    if(!t || !s || !s->initialized || !TurnArc_ConfigValid(c) || !(t->duration_s>0.0f) ||
        !isfinite(dist_mm) || !isfinite(yaw_deg) || !isfinite(gz_dps) ||
        !(dt_s>=0.0005f && dt_s<=0.02f))return 0U;
    if(s->done || s->timed_out || s->phase==TURN_ARC_PHASE_EXIT || s->phase==TURN_ARC_PHASE_IDLE)
        return TurnArc_Step(s,c,dist_mm,yaw_deg,gz_dps,dt_s);
    if(!t->running && s->phase==TURN_ARC_PHASE_ENTRY && dist_mm<c->entry_mm)
        return TurnArc_Step(s,c,dist_mm,yaw_deg,gz_dps,dt_s);
    t->running=1U;
    s->rel_yaw_deg+=wrap_t(yaw_deg-s->prev_yaw_deg);
    s->prev_yaw_deg=yaw_deg;
    s->elapsed_s+=dt_s;
    s->angle_error_deg=s->target_angle_deg-s->rel_yaw_deg;
    if(s->elapsed_s>=s->timeout_s){
        s->timed_out=1U;s->exit_reason=TURN_ARC_EXIT_TIMEOUT;s->phase=TURN_ARC_PHASE_IDLE;
        s->v_ref_mm_s=s->w_target_dps=s->w_cmd_dps=s->left_ref_pps=s->right_ref_pps=0.0f;
        return 1U;
    }
    /* Reference at the middle of this interval preserves the area on a 1ms tick. */
    float u=(t->turn_s+0.5f*dt_s)/t->duration_s;
    if(t->turn_s>=t->duration_s){
        s->phase=TURN_ARC_PHASE_EXIT;s->exit_start_mm=dist_mm;
        s->w_target_dps=0.0f;
        s->v_ref_mm_s=c->speed_mm_s*(fabsf(s->angle_error_deg)>1.5f?0.25f:0.7f);
        s->w_cmd_dps=clamp_t(c->heading_kp*s->angle_error_deg-c->gyro_rate_kp*gz_dps,-c->max_w_dps,c->max_w_dps);
        wheel_ref(s);return 1U;
    }
    float planned_yaw=s->target_angle_deg*lookup(t->turn_s/t->duration_s,1U);
    s->phase=u<RAMP?TURN_ARC_PHASE_ACCEL:u>1.0f-RAMP?TURN_ARC_PHASE_DECEL:TURN_ARC_PHASE_CRUISE;
    s->v_ref_mm_s=c->speed_mm_s;
    s->w_target_dps=c->dir*t->peak_dps*lookup(u,0U);
    /* Existing inner loop tracks omega. Bounded outer heading correction
       follows the planned angle without re-solving curve length online. */
    float corr=clamp_t(c->heading_kp*(planned_yaw-s->rel_yaw_deg),-0.35f*t->peak_dps,0.35f*t->peak_dps);
    s->w_cmd_dps=clamp_t(s->w_target_dps+corr,-c->max_w_dps,c->max_w_dps);
    wheel_ref(s);
    t->turn_s+=dt_s;
    return 1U;
}
uint8_t TurnArc_TimedModel(const TurnArc_Config *c,TurnArc_IdealPose *p){
    if(!p)return 0U;
    memset(p,0,sizeof(*p));
    TurnArc_Timed t;TurnArc_State s;
    if(!TurnArc_TimedStart(&t,c))return 0U;
    TurnArc_Start(&s,c,0.0f);
    for(unsigned i=0;i<5000U;i++){
        if(!TurnArc_TimedStep(&t,&s,c,p->s_mm,p->yaw_deg,p->gz_dps,TURN_ARC_DT_S))return 0U;
        if(s.timed_out)return 0U;
        if(s.done)return TurnArc_ExitSettled(&s,c);
        float dyaw=s.w_cmd_dps*TURN_ARC_DT_S;
        float ds=s.v_ref_mm_s*TURN_ARC_DT_S;
        float heading=(p->yaw_deg+0.5f*dyaw)*PI_F/180.0f;
        p->forward_mm+=ds*cosf(heading);p->left_mm+=ds*sinf(heading);
        p->s_mm+=ds;p->yaw_deg+=dyaw;p->gz_dps=s.w_cmd_dps;
    }
    return 0U;
}
