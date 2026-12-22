#include "vm_comp.h"

#include <math.h>

static float ClampF(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static uint8_t IsFiniteValid(float v, float lo, float hi)
{
    return (uint8_t)(isfinite(v) && v >= lo && v <= hi);
}

void VMComp_Init(VMCompState *st, float alpha, float nominal_v)
{
    if (!st) return;
    st->alpha = (isfinite(alpha) && alpha > 0.0f && alpha <= 1.0f)
                    ? alpha
                    : VM_COMP_DEFAULT_ALPHA;
    st->nominal_v = IsFiniteValid(nominal_v, VM_COMP_MIN_VALID_V, VM_COMP_MAX_VALID_V)
                        ? nominal_v
                        : VM_COMP_DEFAULT_NOMINAL_V;
    st->min_valid_v = VM_COMP_MIN_VALID_V;
    st->max_valid_v = VM_COMP_MAX_VALID_V;
    st->max_age_ms = VM_COMP_DEFAULT_MAX_AGE_MS;

    st->vm_filtered_v = 0.0f;
    st->last_valid_ms = 0U;
    st->initialized = 0U;
    st->fault_latched = 0U;
}

uint8_t VMComp_Update(VMCompState *st, float vm_raw_v, uint32_t now_ms)
{
    if (!st) return 0U;
    if (!IsFiniteValid(vm_raw_v, st->min_valid_v, st->max_valid_v)) {
        st->fault_latched = 1U;
        return 0U;
    }
    if (!st->initialized) {
        st->vm_filtered_v = vm_raw_v;
        st->initialized = 1U;
    } else {
        st->vm_filtered_v += st->alpha * (vm_raw_v - st->vm_filtered_v);
    }
    st->last_valid_ms = now_ms;
    st->fault_latched = 0U;
    return 1U;
}

uint8_t VMComp_UpdateMv(VMCompState *st, uint16_t vm_raw_mv, uint32_t now_ms)
{
    return VMComp_Update(st, (float)vm_raw_mv * 0.001f, now_ms);
}

uint8_t VMComp_IsFresh(const VMCompState *st, uint32_t now_ms)
{
    if (!st || !st->initialized) return 0U;
    return (uint8_t)((uint32_t)(now_ms - st->last_valid_ms) <= st->max_age_ms);
}

float VMComp_GetEffectiveV(const VMCompState *st, uint32_t now_ms)
{
    if (!st) return VM_COMP_DEFAULT_NOMINAL_V;
    if (!VMComp_IsFresh(st, now_ms)) {
        return st->nominal_v;
    }
    if (!IsFiniteValid(st->vm_filtered_v, st->min_valid_v, st->max_valid_v)) {
        return st->nominal_v;
    }
    return st->vm_filtered_v;
}

int16_t VMComp_VoltageToPwm(float voltage_v, float vm_v)
{
    float duty;
    if (!isfinite(voltage_v) || !isfinite(vm_v) || vm_v <= 0.0f) {
        return 0;
    }
    duty = ClampF(voltage_v / vm_v, -1.0f, 1.0f);
    return (int16_t)lroundf(duty * 1000.0f);
}

int16_t VMComp_ScalePermille(float pwm_permille, float vm_v, float v_nom_v)
{
    float scaled;
    if (!isfinite(pwm_permille) || !isfinite(vm_v) || !isfinite(v_nom_v) ||
        vm_v <= 0.0f || v_nom_v <= 0.0f) {
        return 0;
    }
    scaled = ClampF(pwm_permille * (v_nom_v / vm_v), -1000.0f, 1000.0f);
    return (int16_t)lroundf(scaled);
}

float VMComp_AvailableFeedbackV(float vm_v, float u_ff_l_v, float u_ff_r_v)
{
    float ctrl_bat;
    float ff_l;
    float ff_r;
    float ff_max;
    if (!isfinite(vm_v) || !isfinite(u_ff_l_v) || !isfinite(u_ff_r_v)) {
        return 0.0f;
    }
    ctrl_bat = (vm_v < VM_COMP_AW_FLOOR_V) ? VM_COMP_AW_FLOOR_V : vm_v;
    ff_l = fabsf(u_ff_l_v);
    ff_r = fabsf(u_ff_r_v);
    ff_max = (ff_l > ff_r) ? ff_l : ff_r;
    return (ff_max < ctrl_bat) ? (ctrl_bat - ff_max) : 0.0f;
}
