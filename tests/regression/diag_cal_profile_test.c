#include "diagonal_bench.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static DiagCalProfile fixture(unsigned gain,unsigned offset){
    DiagCalProfile p={0};p.ir_sequence=9;
    for(unsigned k=0;k<6;k++){
        p.open[k]=(uint16_t)(offset+k*2U);
        unsigned a=(k<4?200U:40U)*gain;
        p.reference[2][k]=(uint16_t)(p.open[k]+a);
        p.reference[7][k]=(uint16_t)(p.open[k]+a);
    }
    return p;
}
int main(void){
    DiagCalProfile a=fixture(1,10),b=fixture(2,60);
    assert(DGC_Fit(&a,DGC_CENTER_MASK) && DGC_Fit(&b,DGC_CENTER_MASK));
    assert(a.span[4]==20 && b.span[4]==40);
    assert(a.open[4]+a.span[4]!=60 && b.open[4]+b.span[4]!=60);
    assert(DGC_Normalize(&a,4,a.open[4],60)==0);
    assert(DGC_Normalize(&a,4,a.open[4]+a.span[4],60)==60);
    assert(DGC_Normalize(&a,4,a.open[4]+a.span[4]-1,60)<60);
    assert(DGC_Normalize(&b,4,b.open[4]+b.span[4],60)==60);
    DB_State s1,s2; DB_Recovery r1,r2;DB_Output o1,o2;
    DB_Reset(&s1);DB_Reset(&s2);DB_RecoveryReset(&r1);DB_RecoveryReset(&r2);
    uint16_t x[6],y[6];memcpy(x,a.open,sizeof x);memcpy(y,b.open,sizeof y);
    x[4]+=a.span[4]+10;y[4]+=b.span[4]+20;
    for(unsigned i=1;i<=3;i++){
        DB_DiagProfileStep(&s1,&r1,&o1,&a,2,2,i,x,100,300,0,0,0);
        DB_DiagProfileStep(&s2,&r2,&o2,&b,2,2,i,y,100,300,0,0,0);
        assert(o1.front_mask==o2.front_mask && o1.front_pps==o2.front_pps);
    }
    assert(o1.front_mask==1 && o1.front_pps>0);
    memcpy(x,a.open,sizeof x);
    for(unsigned i=4;i<=5;i++)DB_DiagProfileStep(&s1,&r1,&o1,&a,2,2,i,x,100,300,0,0,0);
    assert(o1.front_mask==0);
    DiagCalProfile bad=fixture(1,10);bad.reference[7][4]=bad.open[4]+2;
    assert(!DGC_Fit(&bad,DGC_CENTER_MASK));
    bad=fixture(1,10);bad.reference[7][1]=3900;assert(!DGC_Fit(&bad,DGC_CENTER_MASK));
    bad=a;bad.ir_sequence=0;assert(!DGC_Valid(&bad));
    puts("PASS front baseline, independent thresholds, scale invariance, hysteresis, invalid profiles");
    return 0;
}
