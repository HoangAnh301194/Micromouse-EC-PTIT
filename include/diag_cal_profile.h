#ifndef DIAG_CAL_PROFILE_H
#define DIAG_CAL_PROFILE_H
#include <stdint.h>
#define DGC_VERSION 1U
#define DGC_CHANNELS 6U
#define DGC_BINS 102U
#define DGC_SWEEP_MM 509U
#define DGC_FULL_MASK 1023U
#define DGC_CENTER_MASK ((1U<<2)|(1U<<7))
/* ADC order L45,R45,L0,R0,L90,R90; centered reference is a robust
 * spatial percentile, not a metric distance calibration. */
typedef struct {
    uint32_t version, ir_sequence;
    uint16_t open[6], span[6], sweep_mask;
    uint16_t reference[10][6]; /* P98 ADC, by offset and direction */
} DiagCalProfile;
static inline uint8_t DGC_Valid(const DiagCalProfile *p){
    if(!p || p->version!=DGC_VERSION || !p->ir_sequence ||
       (p->sweep_mask!=DGC_CENTER_MASK && p->sweep_mask!=DGC_FULL_MASK))return 0U;
    for(unsigned k=0;k<6;k++){
        if(p->open[k]>=4000U || p->span[k]<(k<4?40U:12U) ||
           (uint32_t)p->open[k]+p->span[k]>=3900U)return 0U;
        for(unsigned j=0;j<10;j++)if((p->sweep_mask&(1U<<j)) && p->reference[j][k]>=3900U)return 0U;
    }
    return 1U;
}
/* Convert to the controller's legacy-equivalent ADC scale. The reference
 * trigger is one normalized unit; raw near/saturation guards stay separate. */
static inline uint16_t DGC_Normalize(const DiagCalProfile *p,unsigned k,uint16_t raw,uint16_t trigger){
    if(!p || k>=6 || !p->span[k])return raw;
    if(raw<=p->open[k])return 0U;
    uint32_t a=(uint32_t)(raw-p->open[k])*trigger/p->span[k];
    return (uint16_t)(a>4095U?4095U:a);
}
/* Centered sweep quantiles F/R must agree within factor two for side/diag.
 * Use 10% headroom above the larger centered P98 for side/diag;
 * front triggers at half the smaller F/R peak above open, minimum 12 ADC.
 * Experimental starting point, must be verified at low speed. */
static inline uint8_t DGC_Fit(DiagCalProfile *p,uint16_t mask){
    p->version=DGC_VERSION;p->sweep_mask=mask;
    for(unsigned k=0;k<6;k++){
        uint32_t f=p->reference[2][k]>p->open[k]?(uint32_t)p->reference[2][k]-p->open[k]:0U;
        uint32_t r=p->reference[7][k]>p->open[k]?(uint32_t)p->reference[7][k]-p->open[k]:0U;
        uint32_t lo=f<r?f:r,hi=f>r?f:r;
        if(k<4 && (lo<40U || hi>2U*lo))return 0U;
        if(k>=4 && (lo<24U || hi>2U*lo))return 0U;
        /* Front cues must trigger early, below the measured post peak. */
        uint32_t span=k<4?(hi*110U+99U)/100U:(lo+1U)/2U;
        if(span<12U)span=12U;
        if(span>4095U)return 0U;
        p->span[k]=(uint16_t)span;
    }
    return DGC_Valid(p);
}
#endif
