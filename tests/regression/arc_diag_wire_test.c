#include "arc_diag_wire.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static AD_Trace t;
int main(void){
    assert(AD_Crc16((const uint8_t*)"123456789",9)==0x29b1);
    AD_Reset(&t);
    AD_Sample s={.timestamp_us=1000,.enc_l=-123,.arc_id=1};
    AD_Push(&t,&s);assert(AD_Trigger(&t,1,0));
    s.timestamp_us=2000;AD_Push(&t,&s);
    AD_DebugSample d={0};d.fast=s;AD_PushDebug(&t,&d);
    AD_Export e,next,retry;uint8_t b[AD_WIRE_MAX],copy[AD_WIRE_MAX];
    AD_ExportStart(&e,0x12345678);
    unsigned types[7]={1,2,3,3,4,5,0};
    for(unsigned i=0;i<6;i++){
        unsigned n=AD_ExportFrame(&t,&e,&next,b);
        assert(n>=16 && n<=AD_WIRE_MAX && b[3]==types[i] && b[10]==i);
        assert(n==AD_ExportFrame(&t,&e,&retry,copy) && !memcmp(b,copy,n));
        assert(AD_Crc16(b,n-2)==(uint16_t)(b[n-2]|(b[n-1]<<8)));
        e=next;
    }
    assert(!AD_ExportFrame(&t,&e,&next,b));
    AD_Reset(&t);AD_ExportStart(&e,1);
    assert(AD_ExportFrame(&t,&e,&next,b)&&b[3]==1);e=next;
    assert(AD_ExportFrame(&t,&e,&next,b)&&b[3]==5);e=next;
    assert(!AD_ExportFrame(&t,&e,&next,b));
    puts("ARC_DIAG_WIRE_NATIVE_PASS");
}
