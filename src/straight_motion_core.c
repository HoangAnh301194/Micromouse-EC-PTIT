#include "straight_motion_core.h"
#include <math.h>

#define STRAIGHT_DT_S 0.001f
#define STRAIGHT_WALL_DB 5U
#define STRAIGHT_LC_LIMIT_MM 12.0f

static float clampf_local(float x,float lo,float hi){return fminf(hi,fmaxf(lo,x));}

void StraightMotion_Reset(StraightMotion_State *s,float entry_pps){
    if(s)*s=(StraightMotion_State){0.0f,fmaxf(0.0f,entry_pps),0xFFU,0U};
}

float StraightMotion_ProfileCap(const DW_Config *cfg,uint8_t profile){
    if(!cfg)return 0.0f;
    float cap=profile==2U?cfg->cap:fminf(cfg->cap,(profile==0U?0.28f:0.22f)*(float)cfg->speed_pps);
    return fminf(cap,fminf(0.55f*cfg->speed_pps,fmaxf(0.0f,DW_WHEEL_MAX-cfg->speed_pps)));
}

static uint16_t side_on(uint16_t on,uint16_t off){
    return on>=off?(uint16_t)(on-(on-off)/5U):on;
}
uint8_t StraightMotion_WallMask(uint8_t *left,uint8_t *right,uint16_t *deb_l,uint16_t *deb_r,
                                uint16_t adc_l,uint16_t adc_r,
                                uint16_t on_l,uint16_t off_l,uint16_t on_r,uint16_t off_r){
    if(!left || !right || !deb_l || !deb_r)return 0U;
    *left=DriveWall_PresenceStep(*left,adc_l,side_on(on_l,off_l),off_l,deb_l,STRAIGHT_WALL_DB);
    *right=DriveWall_PresenceStep(*right,adc_r,side_on(on_r,off_r),off_r,deb_r,STRAIGHT_WALL_DB);
    return (uint8_t)(*left|(*right<<1));
}

uint8_t StraightMotion_Steer(StraightMotion_State *s,DW_Core *dw,const DW_Config *cfg,
                             uint8_t profile,uint8_t mask,uint8_t near_turn,uint8_t arc_armed,
                             uint16_t l,uint16_t r,uint16_t ref_l,uint16_t ref_r,
                             float heading_deg,float yaw_deg,float gz_dps){
    if(!s || !dw || !DW_ConfigValid(cfg) || profile>=DW_PROFILE_COUNT)return 0U;
    DW_Config effective=*cfg;
    effective.cap=StraightMotion_ProfileCap(cfg,profile);
    /* Immediate falling-edge cliff guard: drop a collapsing channel before
     * WallMask finishes its 5-tick debounce, preventing full-cap kicks. */
    uint8_t use_mask=mask&3U;
    if((use_mask&1U) && ref_l>0U && (uint32_t)l*100U<(uint32_t)ref_l*55U)use_mask&=(uint8_t)~1U;
    if((use_mask&2U) && ref_r>0U && (uint32_t)r*100U<(uint32_t)ref_r*55U)use_mask&=(uint8_t)~2U;
    uint8_t fusion=(uint8_t)(use_mask && !near_turn);
    if(fusion){
        if(!DW_StepFusion(dw,&effective,l,r,ref_l,ref_r,gz_dps,STRAIGHT_DT_S,use_mask))return 0U;
        float e=DriveHeading_WrapDeg(heading_deg-yaw_deg);
        float excess=e>0.5f?e-0.5f:e<-0.5f?e+0.5f:0.0f;
        /* In single-wall mode, suppress negative-going IR dips at cell post
         * seams so d(error)/dt never yanks the robot into the tracked wall,
         * while keeping 100% derivative braking when approaching the wall. */
        float d_eff=dw->d;
        if(use_mask==1U && dw->derivative<0.0f)
            d_eff=(dw->error>-0.05f)?0.0f:0.25f*dw->d;
        else if(use_mask==2U && dw->derivative>0.0f)
            d_eff=(dw->error<0.05f)?0.0f:0.25f*dw->d;
        float wall_raw=clampf_local(dw->p+dw->i+d_eff+effective.kg*gz_dps,
                                    -effective.cap,effective.cap);
        /* Taper gyro heading counter-pull when significantly off-center
         * (|dw->error|>=0.18) so the robot can angle back to corridor center. */
        float pull_scale=fmaxf(0.0f,1.0f-fabsf(dw->error)/0.18f);
        float wall_scale=(use_mask==3U)?1.20f:1.05f;
        float heading_k=55.0f;
        dw->output=clampf_local(wall_raw*wall_scale-heading_k*excess*pull_scale,
                                -effective.cap,effective.cap);
    }else if(!DW_StepHeading(dw,&effective,heading_deg,yaw_deg,gz_dps,45.0f))return 0U;
    uint8_t signature=(uint8_t)((use_mask&3U)|(fusion?4U:0U)|(arc_armed?8U:0U));
    if(s->signature==0xFFU){s->steer_pps=dw->output;s->slew_ticks=0U;}
    else if(signature!=s->signature)s->slew_ticks=25U;
    s->signature=signature;
    if(s->slew_ticks){s->steer_pps+=clampf_local(dw->output-s->steer_pps,-35.0f,35.0f);s->slew_ticks--;}
    else s->steer_pps=dw->output;
    return 1U;
}

void StraightMotion_References(StraightMotion_State *s,uint8_t profile,uint32_t ticks,
                               int32_t remaining_counts,float base_pps,float steer_pps,
                               uint8_t preplanned,float *left_pps,float *right_pps){
    if(!left_pps || !right_pps)return;
    if(!s || !isfinite(base_pps) || base_pps<=0.0f || !isfinite(steer_pps)){
        *left_pps=*right_pps=0.0f;return;
    }
    const DriveProfile_Config startup={StraightMotion_RampMs(profile,preplanned),340L,110L,0.05f,380.0f};
    float desired=base_pps*DriveProfile_Ramp(&startup,ticks,ONEBOX_TARGET_L,ONEBOX_TARGET_L,base_pps);
    float end_pps=profile==0U?380.0f:480.0f;
    float out=preplanned?fminf(desired,s->previous_pps+StraightMotion_AccelPps2(profile)*STRAIGHT_DT_S):
        DriveProfile_ExplorePps(desired,end_pps,remaining_counts,s->previous_pps,
                                StraightMotion_AccelPps2(profile),StraightMotion_DecelPps2(profile),STRAIGHT_DT_S);
    s->previous_pps=out;
    DriveBase_DesaturateDiff(out,steer_pps*(out/base_pps),DW_WHEEL_MAX,200.0f,left_pps,right_pps);
}

StraightMotion_Front StraightMotion_FrontGate(int32_t rem,uint16_t fl,uint16_t fr,
                                             uint16_t ref_l,uint16_t ref_r,
                                             uint8_t allow_end_wall,uint8_t strict_saturation){
    uint8_t calibrated=ref_l>0U && ref_r>0U;
    uint8_t at_ref=calibrated && fl>=ref_l && fr>=ref_r;
    if(allow_end_wall && rem<=ONEBOX_TARGET_L/2L && at_ref &&
       (!strict_saturation || (fl<3900U && fr<3900U)))return STRAIGHT_FRONT_END;
    if((at_ref && (rem>ONEBOX_TARGET_L/2L || !allow_end_wall)) ||
       (calibrated && fl>(uint32_t)ref_l*22U/10U && fr>(uint32_t)ref_r*22U/10U) ||
       fl>=3900U || fr>=3900U)return STRAIGHT_FRONT_FAULT;
    return STRAIGHT_FRONT_CLEAR;
}

float StraightMotion_FrontApproachLimit(uint16_t fl,uint16_t fr,
                                        uint16_t ref_l,uint16_t ref_r,
                                        uint16_t open_l,uint16_t open_r,
                                        float base_limit_pps,float decel_pps2){
    if(ref_l<100U || ref_r<100U || decel_pps2<=0.0f)return base_limit_pps;
    uint32_t th_l=(uint32_t)open_l+40U;
    uint32_t th_r=(uint32_t)open_r+40U;
    uint32_t pct_l=(uint32_t)ref_l/10U;
    uint32_t pct_r=(uint32_t)ref_r/10U;
    if(pct_l>th_l)th_l=pct_l;
    if(pct_r>th_r)th_r=pct_r;
    if((uint32_t)fl<th_l || (uint32_t)fr<th_r)return base_limit_pps;
    /* Map stronger normalized front-wall IR reading to remaining mm before ref.
     * Calibrated against 2026-12-23 logs (ref ~ 481/527, d0 = 37 mm):
     * ADC ~ 50 -> ~70 mm, 115 -> ~39 mm, 270 -> ~12 mm, >=ref -> 0 mm. */
    float norm_l=(float)fl/(float)ref_l;
    float norm_r=(float)fr/(float)ref_r;
    float r=norm_l>norm_r?norm_l:norm_r;
    if(r>=1.0f)return fminf(base_limit_pps,260.0f);
    float est_mm=fmaxf(0.0f,37.0f*(1.0f/sqrtf(r)-1.0f));
    float est_counts=est_mm/MOTION_MM_PER_COUNT;
    const float term_pps=260.0f;
    float ir_limit=sqrtf(term_pps*term_pps+2.0f*decel_pps2*est_counts);
    return fminf(base_limit_pps,ir_limit);
}

uint8_t StraightMotion_LCStep(LC_State *lc,const LC_Config *cfg,const LC_Input *in,
                              uint32_t scan,uint32_t *last_scan,LC_StepResult *out,float *previous){
    if(!lc || !last_scan || !out || !previous || scan==*last_scan)return 0U;
    *last_scan=scan;
    *previous=lc->cumulative_corr_mm;
    int32_t last_cell=lc->last_applied_cell;
    if(LC_Step(lc,cfg,in,out)){
        if(out->correction_valid){
            lc->cumulative_corr_mm=clampf_local(lc->cumulative_corr_mm,-STRAIGHT_LC_LIMIT_MM,STRAIGHT_LC_LIMIT_MM);
            out->dx_err_mm=lc->cumulative_corr_mm-*previous;
            out->x_corrected_mm=out->x_est_before_mm+out->dx_err_mm;
        }
    }else{
        lc->cumulative_corr_mm=*previous;lc->last_applied_cell=last_cell;
    }
    return 1U;
}
