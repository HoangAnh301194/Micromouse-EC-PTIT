#ifndef VM_COMP_H
#define VM_COMP_H

#include <stdint.h>

/*
 * Opt-in Battery Voltage (VM) Compensation & Headroom Anti-Windup helper.
 *
 * Follows Type6's voltage-domain compensation pattern:
 *   1. EMA filter on measured VM (default alpha = 0.05f at 1 kHz, tau ~19.5 ms).
 *   2. Voltage-to-PWM: pwm = 1000 * sat(voltage_v / vm_filtered_v, -1, 1).
 *   3. Anti-windup headroom: u_fb_avail = max(0, max(vm, 3.30f) - max(|u_ff_l|, |u_ff_r|)).
 *
 * Adds safety guards not present in Type6:
 *   - Rejects NaN/Inf/zero/out-of-range ADC samples and stale sample ages.
 *   - Falls back cleanly to nominal voltage (or 0 PWM if invalid) when VM is unusable.
 *   - Standalone opt-in module: does NOT alter existing controllers unless called.
 */

#define VM_COMP_DEFAULT_ALPHA       0.05f
#define VM_COMP_DEFAULT_NOMINAL_V   7.40f
#define VM_COMP_MIN_VALID_V         5.00f
#define VM_COMP_MAX_VALID_V         9.50f
#define VM_COMP_AW_FLOOR_V          3.30f
#define VM_COMP_DEFAULT_MAX_AGE_MS  50U

typedef struct {
    float alpha;
    float nominal_v;
    float min_valid_v;
    float max_valid_v;
    uint32_t max_age_ms;

    float vm_filtered_v;
    uint32_t last_valid_ms;
    uint8_t initialized;
    uint8_t fault_latched;
} VMCompState;

/* Initialize state with safe defaults (alpha=0.05, nominal=7.4 V, range 5.0..9.5 V). */
void VMComp_Init(VMCompState *st, float alpha, float nominal_v);

/* Update EMA filter with a raw voltage sample (Volt) at timestamp now_ms.
 * Returns 1 if the sample was accepted, 0 if rejected (filter retains last valid value). */
uint8_t VMComp_Update(VMCompState *st, float vm_raw_v, uint32_t now_ms);

/* Convenience wrapper for millivolt integer telemetry (e.g., IR_GetVbatInstantMv()). */
uint8_t VMComp_UpdateMv(VMCompState *st, uint16_t vm_raw_mv, uint32_t now_ms);

/* Returns filtered VM if fresh and valid; otherwise returns nominal_v fallback. */
float VMComp_GetEffectiveV(const VMCompState *st, uint32_t now_ms);

/* Returns 1 if VM filter has a valid sample within max_age_ms of now_ms. */
uint8_t VMComp_IsFresh(const VMCompState *st, uint32_t now_ms);

/* Convert desired motor voltage (Volt) to PWM permille [-1000, +1000] with full guards. */
int16_t VMComp_VoltageToPwm(float voltage_v, float vm_v);

/* Scale an existing PWM permille command tuned at v_nom_v to current vm_v [-1000, +1000]. */
int16_t VMComp_ScalePermille(float pwm_permille, float vm_v, float v_nom_v);

/* Type6-style available feedback voltage headroom after feedforward (Volt). */
float VMComp_AvailableFeedbackV(float vm_v, float u_ff_l_v, float u_ff_r_v);

#endif /* VM_COMP_H */
