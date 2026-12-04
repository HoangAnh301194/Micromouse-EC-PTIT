#include <assert.h>
#include <stdio.h>
#include "arc_diag_tune.h"
int main(void){
    const char *good[]={"T352570","T352580","T352590","T353570","T353580","T353590","T354570","T354580"};
    uint8_t v[3]={0};
    for(unsigned i=0;i<8;i++){
        assert(AD_TuneParse(good[i],7,v)==AD_TUNE_OK);
        assert(v[0]==35 && v[1]==25+10*(i/3) && v[2]==70+10*(i%3));
    }
    assert(AD_TuneParse("T354590",7,v)==AD_TUNE_RANGE);
    assert(AD_TuneParse("T352599",7,v)==AD_TUNE_RANGE);
    assert(AD_TuneParse("T302570",7,v)==AD_TUNE_RANGE);
    assert(AD_TuneParse("T352069",7,v)==AD_TUNE_RANGE);
    assert(AD_TuneParse("T3525x0",7,v)==AD_TUNE_FORMAT);
    assert(AD_TuneParse("T352570",6,v)==AD_TUNE_FORMAT);
    assert(AD_TuneParse("T3525700",8,v)==AD_TUNE_FORMAT);
    assert(AD_TuneParse("A352570",7,v)==AD_TUNE_FORMAT);
    assert(v[0]==35 && v[1]==45 && v[2]==80);
    assert(AD_TuneParse("T3525100",8,v)==AD_TUNE_OK);
    assert(v[0]==35 && v[1]==25 && v[2]==100);
    assert(AD_TuneParse("T3535100",8,v)!=AD_TUNE_OK);
    assert(AD_TuneParse("T3525110",8,v)!=AD_TUNE_OK);
    puts("V3 geometry envelope parser PASS");
    return 0;
}
