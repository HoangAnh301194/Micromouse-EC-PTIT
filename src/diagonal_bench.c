#include "diagonal_bench.h"
#include <math.h>
#include <string.h>

static float clip(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}
static const uint16_t on[4]={DB_DIAG_L_ON,DB_DIAG_R_ON,DB_SIDE_L_ON,DB_SIDE_R_ON};
static const uint16_t post_on[2]={DB_POST_L_ON,DB_POST_R_ON};
static const uint16_t post_off[2]={DB_POST_L_OFF,DB_POST_R_OFF};
void DB_Reset(DB_State *s){memset(s,0,sizeof *s);}
static void hysteresis(DB_State *s,unsigned k,uint16_t a){
    if(!s->active[k]){
        s->off_count[k]=0;
        if(a>=on[k]){if(++s->on_count[k]>=2){s->active[k]=1;s->on_count[k]=0;}}
        else s->on_count[k]=0;
    }else{
        s->on_count[k]=0;
        if(a<=(uint32_t)on[k]*4U/5U){if(++s->off_count[k]>=2){s->active[k]=0;s->off_count[k]=0;}}
        else s->off_count[k]=0;
    }
}
/* One-sided proximity only. Both active => ambiguous; no differential ADC.
 * No integral memory. Independent thresholds account for sensor asymmetry. */
static float pair_bias(const DB_State *s,const uint16_t a[4],unsigned k,float gain,float cap){
    if(s->active[k]==s->active[k+1])return 0;
    unsigned j=s->active[k]?k:k+1;
    float e=clip(((float)a[j]-(float)on[j])/(float)on[j],0,2);
    return (j==k?-1.0f:1.0f)*clip(gain*e,0,cap);
}
DB_Output DB_Step(DB_State *s,unsigned method,uint32_t scan,const uint16_t adc[4],
                  float distance,float remaining,float yaw_error){
    DB_Output o={0};
    if(method>3 || !isfinite(distance)||!isfinite(remaining)||!isfinite(yaw_error)){
        DB_Reset(s);return o;
    }
    /* Suppress assistance during arc approach and large yaw errors. */
    if(remaining<=90.0f || fabsf(yaw_error)>8.0f){
        DB_Reset(s);s->scan=scan;return o;
    }
    if(scan!=s->scan){
        s->scan=scan;
        for(unsigned k=0;k<4;k++)hysteresis(s,k,adc[k]);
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
    float diag=method>=1?pair_bias(s,adc,0,3.0f,3.0f):0;
    float side=method>=2?pair_bias(s,adc,2,2.0f,2.0f):0;
    /* Diagonal pair first. If either enabled pair is ambiguous or the
     * two pairs disagree, do not choose a side from conflicting cues. */
    float target=(method>=1 && o.diag_mask==3) || (method>=2 && o.side_mask==3) ||
                 (diag*side<0)?0:(diag!=0?diag:side);
    /* 1 kHz call: 0.04 deg/tick -> 40 deg/s. No abrupt steering at post edges. */
    s->bias+=clip(target-s->bias,-.04f,.04f);
    o.bias=s->bias;o.diag_bias=diag;o.side_bias=side;
    return o;
}

float DB_PostCorrection(unsigned calibrated,unsigned unique_isolated,
                        float error,float cumulative,float cross,float heading_error){
    if(!calibrated || !unique_isolated || !isfinite(error)||!isfinite(cumulative)||
       !isfinite(cross)||!isfinite(heading_error)||fabsf(error)>8 || fabsf(cross)>5 ||
       fabsf(heading_error)>5 || fabsf(cumulative)>6) return 0;
    return clip(clip(0.5f*error,-2,2),-6-cumulative,6-cumulative);
}
