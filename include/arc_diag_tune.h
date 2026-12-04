#ifndef ARC_DIAG_TUNE_H
#define ARC_DIAG_TUNE_H
#include <stdint.h>

/* A deliberately small experiment grid, not a general-purpose PID writer.
 * Values are tenths of mm. Caller must enforce idle, motor lock, Mode 3,
 * Level 3, no pending export and a supervised START for non-defaults.
 */
typedef enum { AD_TUNE_OK=0, AD_TUNE_FORMAT=1, AD_TUNE_RANGE=2 } AD_TuneResult;
static inline AD_TuneResult AD_TuneParse(const char *p, unsigned n, uint8_t out[3]){
    if(!p || !out || n!=7U || p[0]!='T')return AD_TUNE_FORMAT;
    unsigned v[3]={0U,0U,0U};
    for(unsigned i=1U;i<7U;i++){
        if(p[i]<'0'||p[i]>'9')return AD_TUNE_FORMAT;
        v[(i-1U)/2U]=v[(i-1U)/2U]*10U+(unsigned)(p[i]-'0');
    }
    if((v[0]!=30U && v[0]!=35U) || v[1]!=25U || (v[2]!=70U && v[2]!=80U && v[2]!=90U))
        return AD_TUNE_RANGE;
    for(unsigned i=0;i<3U;i++)out[i]=(uint8_t)v[i];
    return AD_TUNE_OK;
}
#endif
