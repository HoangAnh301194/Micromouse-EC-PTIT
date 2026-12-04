#include <assert.h>
#include <stdio.h>
#include "arc_diag_tune.h"
int main(void){
    const char *good[]={"T352570","T352580","T352590","T302570","T302580","T302590"};
    uint8_t v[3]={0};
    for(unsigned i=0;i<6;i++){
        assert(AD_TuneParse(good[i],7,v)==AD_TUNE_OK);
        assert(v[0]==(i<3?35:30)&&v[1]==25&&v[2]==70+10*(i%3));
    }
    assert(AD_TuneParse("T352599",7,v)==AD_TUNE_RANGE);
    assert(AD_TuneParse("T352069",7,v)==AD_TUNE_RANGE);
    assert(AD_TuneParse("T3525x0",7,v)==AD_TUNE_FORMAT);
    assert(AD_TuneParse("T352570",6,v)==AD_TUNE_FORMAT);
    assert(AD_TuneParse("T3525700",8,v)==AD_TUNE_FORMAT);
    assert(AD_TuneParse("A352570",7,v)==AD_TUNE_FORMAT);
    assert(v[0]==30 && v[1]==25 && v[2]==90);
    puts("Geometry command parser PASS");
    return 0;
}
