#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "diagonal_bench.h"
static DB_Output step(DB_State *s,unsigned method,uint32_t scan,uint16_t *adc,float d){
    return DB_Step(s,method,scan,adc,d,200,0);
}
int main(void){
    DB_State s;DB_Output o;
    uint16_t a[6]={600,0,0,0,0,0};
    for(unsigned method=0;method<4;method++){
        DB_Reset(&s);step(&s,method,1,a,0);
        o=step(&s,method,1,a,.2f);assert(o.front_mask==0);
        o=step(&s,method,2,a,1);assert(o.front_mask==1);
        assert(method?o.bias<0:o.bias==0);
        for(unsigned i=3;i<200;i++)o=step(&s,method,i,a,i*.2f);
        assert(o.bias>=-3.001f);
        o=DB_Step(&s,method,200,a,40,89,0);assert(o.bias==0);
    }
    DB_Reset(&s);a[0]=0;a[1]=600;
    step(&s,1,1,a,0);o=step(&s,1,2,a,1);assert(o.bias>0);
    DB_Reset(&s);a[0]=a[1]=600;
    step(&s,2,1,a,0);o=step(&s,2,2,a,1);assert(o.bias==0&&o.front_mask==3);
    DB_Reset(&s);a[0]=a[1]=0;a[2]=1200;
    step(&s,1,1,a,0);o=step(&s,1,2,a,1);assert(o.bias==0);
    DB_Reset(&s);step(&s,2,1,a,0);o=step(&s,2,2,a,1);assert(o.bias<0&&o.side_mask==1);
    DB_Reset(&s);a[2]=0;a[4]=600;
    step(&s,3,1,a,0);step(&s,3,2,a,1);
    a[4]=1000;step(&s,3,3,a,10);
    a[4]=20;step(&s,3,4,a,20);
    o=step(&s,3,5,a,21);assert(o.event_mask==1&&o.edge_s[0]==20&&o.peak[0]==1000&&o.peak_s[0]==10);
    o=step(&s,3,5,a,21);assert(o.event_mask==0);
    assert(DB_PostCorrection(0,1,4,0,0,0)==0);
    assert(DB_PostCorrection(1,0,4,0,0,0)==0);
    assert(DB_PostCorrection(1,1,9,0,0,0)==0);
    assert(DB_PostCorrection(1,1,4,0,6,0)==0);
    assert(DB_PostCorrection(1,1,4,0,0,6)==0);
    assert(DB_PostCorrection(1,1,4,5,0,0)==1);
    assert(DB_PostCorrection(1,1,-4,0,0,0)==-2);
    assert(DB_PostCorrection(1,1,NAN,0,0,0)==0);
    puts("DIAGONAL_BENCH_PASS: modes, signs, fresh scan hysteresis, cap, edge, correction gates");
    return 0;
}
