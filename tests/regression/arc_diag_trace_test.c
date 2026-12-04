#include "arc_diag_trace.h"
#include <assert.h>
#include <stdio.h>
static AD_Trace t;
static uint32_t tick;
static void push(unsigned n) {
    AD_Sample s={0};
    for (unsigned j=0;j<n;j++) {s.timestamp_us=++tick*1000U;AD_Push(&t,&s);}
}
int main(void) {
    AD_Reset(&t);
    assert(!AD_Trigger(&t,1,0));
    push(80);
    assert(AD_Trigger(&t,1,0));
    push(10); assert(AD_Trigger(&t,2,0)); push(40);
    assert(t.windows[0].count==100 && t.windows[0].pre_count==50);
    assert(t.windows[0].reason_mask==3 && t.merged==1);
    assert(t.windows[0].samples[0].timestamp_us==31000);
    assert(t.windows[0].samples[99].timestamp_us==130000);
    for(unsigned i=1;i<AD_NORMAL;i++){assert(AD_Trigger(&t,1,0));push(50);}
    assert(!AD_Trigger(&t,1,0) && t.dropped==1);
    for(unsigned i=0;i<3;i++){assert(AD_Trigger(&t,4,1));push(50);}
    assert(t.replaced==1 && t.windows[0].reason_mask==3);
    AD_DebugSample s={0};
    for(unsigned i=0;i<220;i++){s.fast.timestamp_us=i;AD_PushDebug(&t,&s);}
    assert(AD_DebugAt(&t,0)->fast.timestamp_us==20);
    AD_FreezeDebug(&t,2);s.fast.timestamp_us=999;AD_PushDebug(&t,&s);
    assert(AD_DebugAt(&t,199)->fast.timestamp_us==219);
    AD_ResumeDebug(&t);assert(!AD_DebugAt(&t,0));
    AD_Reset(&t);push(4);assert(AD_Trigger(&t,1,1));push(50);
    assert(t.windows[8].count==54 && t.windows[8].pre_count==4);
    printf("ARC_DIAG_NATIVE_PASS bytes=%zu\n",sizeof t);
}
