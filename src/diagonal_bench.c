#include "diagonal_bench.h"
#include <math.h>
#include <string.h>

static float clip(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}
static const uint16_t default_on[6]={DB_DIAG_L_ON,DB_DIAG_R_ON,DB_SIDE_L_ON,DB_SIDE_R_ON,
                                    DB_FRONT_L_ON,DB_FRONT_R_ON};
static const uint16_t diag_test_on[6]={DB_DIAG_L_ON,DB_DIAG_R_ON,DB_SIDE_L_ON,DB_SIDE_R_ON,
                                      DB_DIAG_TEST_FRONT_ON,DB_DIAG_TEST_FRONT_ON};
static const uint16_t post_on[2]={DB_POST_L_ON,DB_POST_R_ON};
static const uint16_t post_off[2]={DB_POST_L_OFF,DB_POST_R_OFF};
static const float corridor_taper_mm = 3.0f;
static const float corridor_limit_mm = 6.0f;

static float projected_cross(float cross, float yaw_error)
{
    return cross + DB_RECOVERY_LOOKAHEAD_MM * 0.01745329252f * yaw_error;
}
void DB_Reset(DB_State *s){memset(s,0,sizeof *s);}
static void hysteresis(DB_State *s,unsigned k,uint16_t a,uint16_t on){
    if(!s->active[k]){
        s->off_count[k]=0;
        if(a>=on){if(++s->on_count[k]>=2){s->active[k]=1;s->on_count[k]=0;}}
        else s->on_count[k]=0;
    }else{
        s->on_count[k]=0;
        if(a<=(uint32_t)on*4U/5U){if(++s->off_count[k]>=2){s->active[k]=0;s->off_count[k]=0;}}
        else s->off_count[k]=0;
    }
}
/* One-sided proximity only. Both active => ambiguous; no differential ADC.
 * No integral memory. Independent thresholds account for sensor asymmetry. */
static float pair_bias(const DB_State *s,const uint16_t a[6],const uint16_t on[6],
                       unsigned k,float gain,float cap){
    if(s->active[k]==s->active[k+1])return 0;
    unsigned j=s->active[k]?k:k+1;
    /* A lower test threshold starts steering earlier at the same PPS/ADC slope. */
    float e=clip(((float)a[j]-(float)on[j])/(float)default_on[j],0,2);
    return (j==k?1.0f:-1.0f)*clip(gain*e,0,cap);
}
static DB_Output step_with_thresholds(DB_State *s,unsigned method,uint32_t scan,const uint16_t adc[6],
                                      float distance,float remaining,float yaw_error,const uint16_t on[6]){
    DB_Output o={0};o.speed_scale=1.0f;
    if(method>3 || !isfinite(distance)||!isfinite(remaining)||!isfinite(yaw_error)){
        DB_Reset(s);return o;
    }
    if(scan!=s->scan){
        s->scan=scan;
        for(unsigned k=0;k<6;k++)hysteresis(s,k,adc[k],on[k]);
        if(method==3){
            for(unsigned j=0;j<2;j++){
                uint16_t a=adc[j+2];
                if(!s->post_active[j]){
                    if(a>=post_on[j]){
                        if(!s->post_high[j]){s->post_start[j]=distance;s->peak[j]=a;s->post_peak_s[j]=distance;}
                        if(a>s->peak[j]){s->peak[j]=a;s->post_peak_s[j]=distance;}
                        if(++s->post_high[j]>=2){s->post_active[j]=1;s->post_high[j]=0;s->post_low[j]=0;}
                    }else s->post_high[j]=0;
                }else{
                    if(a>s->peak[j]){s->peak[j]=a;s->post_peak_s[j]=distance;}
                    if(a<=post_off[j]){
                        if(!s->post_low[j])s->first_low_s[j]=distance;
                        if(++s->post_low[j]>=2){
                            float w=s->first_low_s[j]-s->post_start[j];
                            if(w>=5 && w<=110){
                                o.event_mask|=(uint8_t)(1U<<j);
                                o.edge_s[j]=s->first_low_s[j];o.peak_s[j]=s->post_peak_s[j];
                                o.peak[j]=s->peak[j];o.width[j]=w;
                            }
                            s->post_active[j]=s->post_high[j]=s->post_low[j]=0;
                        }
                    }else s->post_low[j]=0;
                    if(distance-s->post_start[j]>110){s->post_active[j]=s->post_high[j]=s->post_low[j]=0;}
                }
            }
        }
    }
    o.diag_mask=s->active[0]|(s->active[1]<<1);
    o.side_mask=s->active[2]|(s->active[3]<<1);
    o.front_mask=s->active[4]|(s->active[5]<<1);
    o.diag_pps=method>=1?pair_bias(s,adc,on,0,450.0f,550.0f):0;
    o.side_pps=method>=2?pair_bias(s,adc,on,2,350.0f,450.0f):0;
    o.front_pps=method>=2?pair_bias(s,adc,on,4,350.0f,650.0f):0;
    /* Strongest same-direction cue, never sum dissimilar ADC channels. */
    float pos=fmaxf(0,fmaxf(o.diag_pps,fmaxf(o.side_pps,o.front_pps)));
    float neg=fminf(0,fminf(o.diag_pps,fminf(o.side_pps,o.front_pps)));
    o.conflict=(pos>0 && neg<0) || (method>=1 && o.diag_mask==3) ||
        (method>=2 && (o.side_mask==3 || o.front_mask==3));
    float target=o.conflict?0:pos+neg;
    o.cue_pps=target;
    o.priority=(uint8_t)(!o.conflict && fabsf(target)>=DB_PRIORITY_PPS);
    o.entry_blocked=(uint8_t)(method && (o.conflict || fabsf(target)>=DB_STRONG_PPS));
    if(method && (o.entry_blocked || (remaining<=DB_APPROACH_MM && o.priority)))o.speed_scale=0.65f;
    /* Do not command further departure once already turning away by 8 deg.
       Slowdown remains active even when steering is suppressed. */
    if(target*yaw_error>0)target*=clip((8.0f-fabsf(yaw_error))/3.0f,0,1);
    if(o.conflict)s->steer_pps=0;
    else {
        /* Never retain stale opposite steering when a new cue changes side. */
        if(target*s->steer_pps<0)s->steer_pps=0;
        s->steer_pps+=clip(target-s->steer_pps,-DB_STEER_SLEW_PPS,DB_STEER_SLEW_PPS);
    }
    o.steer_pps=clip(s->steer_pps,-DB_STEER_MAX_PPS,DB_STEER_MAX_PPS);
    return o;
}

DB_Output DB_Step(DB_State *s,unsigned method,uint32_t scan,const uint16_t adc[6],
                  float distance,float remaining,float yaw_error){
    return step_with_thresholds(s,method,scan,adc,distance,remaining,yaw_error,default_on);
}

/* Preserve the protected side both during a live cue and while waiting
 * for the IR release to be confirmed. Caps are caller-owned. */
float DB_CombineSteer(const DB_Output *o,float heading_pps,float cap_pps){
    if(!o || !isfinite(heading_pps)||!isfinite(cap_pps)||cap_pps<=0)return 0;
    float h=heading_pps,ir=o->steer_pps;
    if(o->priority && h*o->cue_pps<0)
        h=clip(h,-0.5f*fabsf(ir),0.5f*fabsf(ir));
    float steer=h+ir;
    if(steer*o->hold_dir<0)return 0;
    return clip(steer,-cap_pps,cap_pps);
}

float DB_DiagRampSpeed(float base,float target,float speed_scale,uint8_t *resume_ramp)
{
    if(speed_scale<1.0f)*resume_ramp=1U;
    uint8_t resuming=*resume_ramp && speed_scale>=1.0f;
    float next=base+clip(target-base,-2.0f,resuming?0.5f:2.0f);
    if(resuming && next>=target)*resume_ramp=0U;
    return next;
}

float DB_CorridorSteerScale(float cross, float yaw_error, float steer_pps)
{
    if (steer_pps == 0.0f) return 1.0f;
    /* Keep room to return before the axle follows its current heading
       into the opposite side. Never attenuate steering toward the center. */
    float dir = steer_pps > 0.0f ? 1.0f : -1.0f;
    if (dir * cross < 0.0f) return 1.0f;
    float outward = fmaxf(dir * cross, dir * projected_cross(cross, yaw_error));
    return clip((corridor_limit_mm - outward) / (corridor_limit_mm - corridor_taper_mm),
                0.0f, 1.0f);
}

float DB_PostCorrection(unsigned calibrated,unsigned unique_isolated,
                        float error,float cumulative,float cross,float heading_error){
    if(!calibrated || !unique_isolated || !isfinite(error)||!isfinite(cumulative)||
       !isfinite(cross)||!isfinite(heading_error)||fabsf(error)>8 || fabsf(cross)>5 ||
       fabsf(heading_error)>5 || fabsf(cumulative)>6) return 0;
    return clip(clip(0.5f*error,-2,2),-6-cumulative,6-cumulative);
}

void DB_RecoveryReset(DB_Recovery *r){memset(r,0,sizeof *r);}
DB_RecoveryOutput DB_RecoveryStep(DB_Recovery *r,DB_Output *o,unsigned method,
    unsigned variant,float distance,float remaining,float cross,float yaw_error,float gz){
    DB_RecoveryOutput a={0,1,DB_TRACKING,0,0};
    if(!isfinite(distance)||!isfinite(remaining)||!isfinite(cross)||
       !isfinite(yaw_error)||!isfinite(gz)||variant>3){
        a.blocked=a.timeout=1;return a;
    }
    o->hold_dir=0;
    float gain=remaining>90?0.15f:0.4f;
    a.speed_scale=o->speed_scale;
    if(variant==1)gain=DB_RECOVERY_GAIN;
    if(variant>=2 && method){
        /* Wait for ALL enabled pairs to release before steering back toward a post.
           Hysteresis is updated by DB_Step only on genuinely new scans. */
        uint8_t active=o->diag_mask;
        if(method>=2)active|=o->side_mask|o->front_mask;
        uint8_t hazard=o->conflict || o->priority || active;
        if(r->mode==DB_TRACKING && (o->priority||o->conflict ||
             (variant==3 && fabsf(cross)>4))){
            r->start_mm=distance;r->elapsed_ticks=0;
            r->mode=hazard?DB_AVOIDANCE:DB_RECOVERY;
        }
        if(r->mode!=DB_TRACKING){
            if(r->elapsed_ticks<65535U)r->elapsed_ticks++;
            if(hazard){
                r->mode=DB_AVOIDANCE;r->clear_ticks=r->settle_ticks=0;
                if(o->conflict)r->hold_dir=0;
                else if(fabsf(o->cue_pps)>1){
                    /* A fresh opposite cue replaces the remembered side. */
                    r->hold_dir=o->cue_pps>0?1:-1;
                    o->priority=1;
                }else if(active)r->hold_dir=active==1?1:(active==2?-1:0);
            }else{
                if(r->clear_ticks<DB_RECOVERY_CLEAR_MS)r->clear_ticks++;
                if(r->clear_ticks>=DB_RECOVERY_CLEAR_MS){
                    r->mode=DB_RECOVERY;r->hold_dir=0;
                }
            }
            a.speed_scale=fminf(a.speed_scale,DB_RECOVERY_SPEED_SCALE);
            if(r->mode==DB_RECOVERY){
                gain=DB_RECOVERY_GAIN;
                /* Straight tracking guards keep the angle small. Project the
                   lateral drift before the axle crosses the reference line. */
                float projected=projected_cross(cross,yaw_error);
                if(fabsf(cross)<=3 && fabsf(projected)<=3 &&
                   fabsf(yaw_error)<=DB_RECOVERY_SETTLE_YAW_DEG && fabsf(gz)<=15){
                    if(r->settle_ticks<DB_RECOVERY_SETTLE_MS)r->settle_ticks++;
                    if(r->settle_ticks>=DB_RECOVERY_SETTLE_MS){
                        DB_RecoveryReset(r);a.speed_scale=o->speed_scale;
                        gain=remaining>90?0.15f:0.4f;
                    }
                }else r->settle_ticks=0;
                if(r->mode==DB_RECOVERY)cross=projected;
            }
            if(r->mode!=DB_TRACKING &&
              (distance-r->start_mm>DB_RECOVERY_MAX_MM || r->elapsed_ticks>=DB_RECOVERY_MAX_MS))
                a.timeout=1;
        }
        if(variant==3 && r->mode==DB_RECOVERY)
            a.speed_scale=fminf(a.speed_scale,clip(1.0f-0.04f*fabsf(cross),0.50f,0.65f));
        a.mode=r->mode;
        a.blocked=(uint8_t)(r->mode!=DB_TRACKING);
        if(r->mode==DB_AVOIDANCE)o->hold_dir=r->hold_dir;
    }
    a.correction_deg=clip(cross*gain,-DB_RECOVERY_MAX_DEG,DB_RECOVERY_MAX_DEG);
    return a;
}

DB_RecoveryOutput DB_DiagTestStep(DB_State *s, DB_Recovery *r, DB_Output *out,
    unsigned method, unsigned variant, uint32_t scan, const uint16_t adc[6],
    float distance, float remaining, float cross, float yaw_error, float gz)
{
    *out = step_with_thresholds(s, method, scan, adc, distance, remaining, yaw_error, diag_test_on);
    DB_RecoveryOutput recovery = DB_RecoveryStep(r, out, method, variant, distance, remaining,
                                                cross, yaw_error, gz);
    if (recovery.mode == DB_RECOVERY) recovery.speed_scale = 1.0f;
    return recovery;
}
