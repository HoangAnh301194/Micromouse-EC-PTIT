#ifndef ARC_DIAG_TRACE_H
#define ARC_DIAG_TRACE_H
#include <stdint.h>
#include <stddef.h>

#define AD_PRE 50U
#define AD_POST 50U
#define AD_WINDOW (AD_PRE + AD_POST)
#define AD_NORMAL 8U
#define AD_FAULT 2U
#define AD_WINDOWS (AD_NORMAL + AD_FAULT)
#define AD_DEBUG 200U

/* Producer is the 1 kHz control context; inspect/export only after capture stops.
 * All units and validity bits must be defined by the integrating caller.
 * Wire encoding is separate; never transmit native padding. */
typedef struct {
    uint32_t timestamp_us;
    int32_t enc_l, enc_r;
    int16_t yaw_cd, gz_d10, w_ref_d10, w_cmd_d10;
    uint16_t l0, r0;
    int16_t pwm_l, pwm_r;
    uint8_t phase, flags;
    uint16_t arc_id;
} AD_Sample;

typedef struct {
    AD_Sample fast;
    uint16_t l45, r45, l90, r90;
    int16_t sp_l, sp_r, ref_l, ref_r;
    int16_t fwd_d10, out_d10, lat_d10, steer_d10;
    uint16_t ir_scan, imu_seq, valid, reserved;
} AD_DebugSample;

typedef struct {
    AD_Sample samples[AD_WINDOW];
    uint16_t count, pre_count, reason_mask;
    uint8_t fault, active;
} AD_Window;

typedef struct {
    AD_Window windows[AD_WINDOWS];
    AD_Sample pre[AD_PRE];
    AD_DebugSample debug[AD_DEBUG];
    uint16_t pre_head, pre_count, debug_head, debug_count;
    uint8_t debug_frozen, debug_priority, active_slot;
    uint32_t dropped, merged, replaced;
} AD_Trace;

_Static_assert(sizeof(AD_Sample)==32, "AD_Sample size");
_Static_assert(sizeof(AD_DebugSample)==64, "AD_DebugSample size");

/* Reset only metadata, never clear the large sample payload in ISR. */
void AD_Reset(AD_Trace *t);
void AD_Push(AD_Trace *t, const AD_Sample *s);
/* Call after pushing the trigger tick. Trigger tick is last pre sample.
 * Normal windows retain first eight, faults retain latest two.
 * A fault may merge with a fault window, never with a normal window. */
uint8_t AD_Trigger(AD_Trace *t, uint16_t reason_mask, uint8_t fault);
void AD_PushDebug(AD_Trace *t, const AD_DebugSample *s);
/* Freeze currently available debug history; greater priority can replace it
 * only after explicit unfreeze by caller (future integration policy). */
void AD_FreezeDebug(AD_Trace *t, uint8_t priority);
void AD_ResumeDebug(AD_Trace *t);
const AD_DebugSample *AD_DebugAt(const AD_Trace *t, uint16_t index);
#endif
