#include "arc_diag_wire.h"
#include <string.h>
static void u16(uint8_t **p,uint16_t x){*(*p)++=(uint8_t)x;*(*p)++=(uint8_t)(x>>8);}
static void u32(uint8_t **p,uint32_t x){u16(p,(uint16_t)x);u16(p,(uint16_t)(x>>16));}
uint16_t AD_Crc16(const uint8_t *data,uint16_t n){
    uint16_t crc=0xffffU;
    for(uint16_t i=0;i<n;i++){
        crc^=(uint16_t)data[i]<<8;
        for(unsigned b=0;b<8;b++)crc=(uint16_t)((crc<<1)^((crc&0x8000U)?0x1021U:0U));
    }
    return crc;
}
static void sample(uint8_t **p,const AD_Sample *s){
    u32(p,s->timestamp_us);u32(p,(uint32_t)s->enc_l);u32(p,(uint32_t)s->enc_r);
    u16(p,(uint16_t)s->yaw_cd);u16(p,(uint16_t)s->gz_d10);
    u16(p,(uint16_t)s->w_ref_d10);u16(p,(uint16_t)s->w_cmd_d10);
    u16(p,s->l0);u16(p,s->r0);u16(p,(uint16_t)s->pwm_l);u16(p,(uint16_t)s->pwm_r);
    *(*p)++=s->phase;*(*p)++=s->flags;u16(p,s->arc_id);
}
static void debug_sample(uint8_t **p,const AD_DebugSample *s){
    sample(p,&s->fast);
    u16(p,s->l45);u16(p,s->r45);u16(p,s->l90);u16(p,s->r90);
    u16(p,(uint16_t)s->sp_l);u16(p,(uint16_t)s->sp_r);
    u16(p,(uint16_t)s->ref_l);u16(p,(uint16_t)s->ref_r);
    u16(p,(uint16_t)s->fwd_d10);u16(p,(uint16_t)s->out_d10);
    u16(p,(uint16_t)s->lat_d10);u16(p,(uint16_t)s->steer_d10);
    u16(p,s->ir_scan);u16(p,s->imu_seq);u16(p,s->valid);u16(p,s->reserved);
}
void AD_ExportStart(AD_Export *e,uint32_t run){memset(e,0,sizeof *e);e->run=run;e->stage=AD_WIRE_BEGIN;}
uint16_t AD_ExportFrame(const AD_Trace *t,const AD_Export *e,AD_Export *next,uint8_t out[AD_WIRE_MAX]){
    if(!e->stage)return 0;
    *next=*e;
    uint8_t kind=e->stage,*p=out+14;
    if(kind==AD_WIRE_BEGIN){
        uint16_t count=0,total=0;
        for(unsigned i=0;i<AD_WINDOWS;i++)if(t->windows[i].count){count++;total+=t->windows[i].count;}
        u16(&p,count);u16(&p,t->debug_count);u16(&p,total);
        u32(&p,t->dropped);u32(&p,t->merged);u32(&p,t->replaced);
        next->stage=AD_WIRE_WINDOW;next->slot=0;next->index=0;
    }else{
        while(kind==AD_WIRE_WINDOW && next->slot<AD_WINDOWS && !t->windows[next->slot].count)next->slot++;
        if(kind==AD_WIRE_WINDOW && next->slot>=AD_WINDOWS)kind=AD_WIRE_DEBUG;
        if(kind==AD_WIRE_DEBUG && next->index>=t->debug_count)kind=AD_WIRE_END;
        if(kind==AD_WIRE_WINDOW){
            const AD_Window *w=&t->windows[next->slot];
            *p++=next->slot;u16(&p,w->count);u16(&p,w->pre_count);
            u16(&p,w->reason_mask);*p++=w->fault;*p++=w->active;
            next->stage=AD_WIRE_SAMPLE;next->index=0;
        }else if(kind==AD_WIRE_SAMPLE){
            const AD_Window *w=&t->windows[next->slot];
            *p++=next->slot;u16(&p,next->index);
            sample(&p,&w->samples[next->index++]);
            if(next->index>=w->count){next->slot++;next->index=0;next->stage=AD_WIRE_WINDOW;}
        }else if(kind==AD_WIRE_DEBUG){
            u16(&p,next->index);debug_sample(&p,AD_DebugAt(t,next->index++));next->stage=AD_WIRE_DEBUG;
        }else if(kind==AD_WIRE_END){
            u32(&p,e->seq);next->stage=0;
        }else return 0;
    }
    uint16_t payload=(uint16_t)(p-(out+14));
    out[0]=0xb5;out[1]=0xa7;out[2]=1;out[3]=kind;
    uint8_t *q=out+4;u16(&q,payload);u32(&q,e->run);u32(&q,e->seq);
    uint16_t crc=AD_Crc16(out,(uint16_t)(p-out));u16(&p,crc);
    next->seq=e->seq+1U;
    return (uint16_t)(p-out);
}
