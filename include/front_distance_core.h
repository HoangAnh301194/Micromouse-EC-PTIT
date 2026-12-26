#ifndef FRONT_DISTANCE_CORE_H
#define FRONT_DISTANCE_CORE_H
#include <stdint.h>
#include <math.h>
#define FD_BINS 13U
#define FD_PASSES 6U
#define FD_START_MM 43.0f
#define FD_STEP_MM 10.0f
#define FD_SWEEP_MM 120.0f
typedef struct {uint16_t adc[2][FD_BINS];} FrontDistanceLut;
typedef struct {uint32_t sum[FD_PASSES][2][FD_BINS];uint16_t count[FD_PASSES][FD_BINS];} FrontDistanceCapture;
static inline uint8_t FD_Valid(const FrontDistanceLut *t){
    if(!t)return 0;
    for(unsigned s=0;s<2;s++)for(unsigned i=0;i<FD_BINS;i++){
        if(t->adc[s][i]>=3900U||t->adc[s][i]<5U)return 0;
        if(i&&t->adc[s][i]+2U>t->adc[s][i-1])return 0;
    }return 1;
}
static inline float FD_Range(const FrontDistanceLut *t,unsigned s,uint16_t a){
    if(!t||s>1||a>t->adc[s][0]||a<t->adc[s][FD_BINS-1])return -1;
    for(unsigned i=1;i<FD_BINS;i++)if(a>=t->adc[s][i]){
        float dd=(float)t->adc[s][i-1]-t->adc[s][i];if(dd<=0)return -1;
        return FD_START_MM+FD_STEP_MM*((i-1)+(t->adc[s][i-1]-a)/dd);
    }return -1;
}
static inline void FD_Add(FrontDistanceCapture *c,unsigned pass,float backward,uint16_t left,uint16_t right){
    if(!c||pass>=FD_PASSES||!isfinite(backward)||backward< -1.5f||backward>121.5f||left>=3900||right>=3900)return;
    int i=(int)lroundf(backward/FD_STEP_MM);
    if(i<0||i>=(int)FD_BINS||fabsf(backward-i*FD_STEP_MM)>1.5f||c->count[pass][i]>=1000)return;
    c->sum[pass][0][i]+=left;c->sum[pass][1][i]+=right;c->count[pass][i]++;
}
/* Fit round trips 1/2, validate round trip 3 within 6 mm at interior bins.
 * Endpoint repeatability checked in ADC; no extrapolation. */
static inline uint8_t FD_Fit(const FrontDistanceCapture *c,FrontDistanceLut *t,float *max_error){
    *max_error=0;
    for(unsigned i=0;i<FD_BINS;i++){
        for(unsigned p=0;p<FD_PASSES;p++)if(c->count[p][i]<2)return 0;
        for(unsigned s=0;s<2;s++){
            float x=0;for(unsigned p=0;p<4;p++)x+=(float)c->sum[p][s][i]/c->count[p][i];
            t->adc[s][i]=(uint16_t)lroundf(x*0.25f);
        }
    }
    if(!FD_Valid(t))return 0;
    for(unsigned p=4;p<6;p++)for(unsigned s=0;s<2;s++)for(unsigned i=0;i<FD_BINS;i++){
        uint16_t a=(uint16_t)lroundf((float)c->sum[p][s][i]/c->count[p][i]);
        if(i==0||i==FD_BINS-1){if(fabsf((float)a-t->adc[s][i])>fmaxf(6,0.08f*t->adc[s][i]))return 0;continue;}
        float d=FD_Range(t,s,a);if(d<0)return 0;
        float e=fabsf(d-(FD_START_MM+i*FD_STEP_MM));if(e>*max_error)*max_error=e;
        if(e>6)return 0;
    }return 1;
}
/* One physical retreat; odd/even samples within each bin form two
 * interleaved groups. This is an internal consistency check, not a second run. */
static inline void FD_AddOneWay(FrontDistanceCapture *c,float backward,uint16_t l,uint16_t r){
    if(!c||!isfinite(backward)||backward< -1.5f||backward>121.5f)return;
    int i=(int)lroundf(backward/FD_STEP_MM);
    if(i<0||i>=(int)FD_BINS)return;
    unsigned group=(c->count[0][i]+c->count[1][i])&1U;
    FD_Add(c,group,backward,l,r);
}
static inline uint8_t FD_FitOneWay(const FrontDistanceCapture *c,FrontDistanceLut *t,float *max_error){
    *max_error=0;
    for(unsigned i=0;i<FD_BINS;i++){
        unsigned n0=c->count[0][i],n1=c->count[1][i];
        if(n0<2||n1<2)return 0;
        for(unsigned side=0;side<2;side++)
            t->adc[side][i]=(uint16_t)lroundf((float)(c->sum[0][side][i]+c->sum[1][side][i])/(n0+n1));
    }
    if(!FD_Valid(t))return 0;
    for(unsigned g=0;g<2;g++)for(unsigned side=0;side<2;side++)for(unsigned i=0;i<FD_BINS;i++){
        uint16_t a=(uint16_t)lroundf((float)c->sum[g][side][i]/c->count[g][i]);
        if(i==0||i==FD_BINS-1){if(fabsf((float)a-t->adc[side][i])>fmaxf(6,0.08f*t->adc[side][i]))return 0;continue;}
        float d=FD_Range(t,side,a);if(d<0)return 0;
        float e=fabsf(d-(FD_START_MM+i*FD_STEP_MM));if(e>*max_error)*max_error=e;
        if(e>6)return 0;
    }
    return 1;
}
#endif

