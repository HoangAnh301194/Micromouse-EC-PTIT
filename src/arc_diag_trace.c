#include "arc_diag_trace.h"

void AD_Reset(AD_Trace *t)
{
    t->pre_head=t->pre_count=t->debug_head=t->debug_count=0;
    t->debug_frozen=t->debug_priority=0;
    t->active_slot=0xff;
    t->dropped=t->merged=t->replaced=0;
    for (unsigned i=0;i<AD_WINDOWS;i++) {
        AD_Window *w=&t->windows[i];
        w->count=w->pre_count=w->reason_mask=0;
        w->fault=w->active=0;
    }
}

void AD_Push(AD_Trace *t, const AD_Sample *s)
{
    for (unsigned i=0;i<AD_WINDOWS;i++) {
        AD_Window *w=&t->windows[i];
        if (w->active) {
            w->samples[w->count++]=*s;
            if (w->count>=w->pre_count+AD_POST) w->active=0;
        }
    }
    t->pre[t->pre_head]=*s;
    t->pre_head=(uint16_t)((t->pre_head+1U)%AD_PRE);
    if (t->pre_count<AD_PRE) t->pre_count++;
}

uint8_t AD_Trigger(AD_Trace *t, uint16_t reason_mask, uint8_t fault)
{
    if (!reason_mask || !t->pre_count) return 0;
    unsigned begin=fault?AD_NORMAL:0U, end=fault?AD_WINDOWS:AD_NORMAL;
    unsigned slot=end;
    for (unsigned i=begin;i<end;i++) {
        AD_Window *w=&t->windows[i];
        if (w->active) {
            /* Coalesce overlapping triggers; the first trigger anchors the window. */
            w->reason_mask|=reason_mask;
            t->merged++;
            return 1;
        }
        if (!w->count && slot==end) slot=i;
    }
    if (slot==end && fault) {
        /* Compare modular microsecond age relative to newest pre sample. */
        uint32_t now=t->pre[(t->pre_head+AD_PRE-1U)%AD_PRE].timestamp_us;
        slot=begin;
        for (unsigned i=begin+1U;i<end;i++) {
            if (now-t->windows[i].samples[0].timestamp_us >
                now-t->windows[slot].samples[0].timestamp_us) slot=i;
        }
        t->replaced++;
    }
    if (slot==end && !fault) {
        /* Protect actual entry/exit and short-gap handoffs from auxiliary triggers. */
        unsigned incoming=(reason_mask&32U)?2U:((reason_mask&3U)?1U:0U);
        unsigned lowest=incoming;
        for(unsigned i=begin;i<end;i++){
            unsigned p=(t->windows[i].reason_mask&32U)?2U:((t->windows[i].reason_mask&3U)?1U:0U);
            if(p<lowest){lowest=p;slot=i;}
        }
        if(slot!=end)t->replaced++;
    }
    if (slot==end) {t->dropped++; return 0;}
    AD_Window *w=&t->windows[slot];
    w->count=w->pre_count=t->pre_count;
    w->reason_mask=reason_mask;
    w->fault=(uint8_t)(fault!=0);
    w->active=1;
    uint16_t start=(uint16_t)((t->pre_head+AD_PRE-t->pre_count)%AD_PRE);
    for (unsigned j=0;j<t->pre_count;j++)
        w->samples[j]=t->pre[(start+j)%AD_PRE];
    return 1;
}

void AD_PushDebug(AD_Trace *t, const AD_DebugSample *s)
{
    if (t->debug_frozen) return;
    t->debug[t->debug_head]=*s;
    t->debug_head=(uint16_t)((t->debug_head+1U)%AD_DEBUG);
    if (t->debug_count<AD_DEBUG) t->debug_count++;
}

void AD_FreezeDebug(AD_Trace *t, uint8_t priority)
{
    t->debug_frozen=1;
    if (priority>t->debug_priority) t->debug_priority=priority;
}
void AD_ResumeDebug(AD_Trace *t)
{
    t->debug_frozen=t->debug_priority=0;
    t->debug_head=t->debug_count=0;
}
const AD_DebugSample *AD_DebugAt(const AD_Trace *t, uint16_t index)
{
    if (index>=t->debug_count) return NULL;
    return &t->debug[(t->debug_head+AD_DEBUG-t->debug_count+index)%AD_DEBUG];
}
