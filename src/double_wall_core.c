#include "double_wall_core.h"
#include "drive_base_core.h"
#include "encoder_onebox_core.h"
#include <math.h>
/* Locked SEARCH v4 default for enc-269 (0.39735 mm/cnt, 130 g): e_rms=0.096, e_max=0.260, pwm_pk=496. */
const DW_Config DW_Default = {1100.0f, 0.0f, 15.0f, 300.0f, 1130U, 5U, 4.5f};
void DW_ProfileDefaults(DW_ProfileBank *bank) {
    static const DW_ProfileBank defaults={1U,{
        {110000U,0U,1500U,300U,1130U,5U,3U,450U,1U,1U},
        {95000U,0U,1800U,420U,2517U,5U,3U,380U,1U,1U},
        {85000U,0U,1600U,520U,3775U,5U,3U,320U,1U,1U}
    }};
    if(bank)*bank=defaults;
}
uint8_t DW_ProfileDecode(const uint32_t *v,DW_Config *cfg,uint8_t *rounds,uint8_t *fa,uint8_t *gyro) {
    if(!v || !cfg || v[0]>300000U || v[1]>100000U || v[2]>10000U ||
       v[3]>3500U || v[4]<DW_SPEED_MIN_PPS || v[4]>DW_SPEED_MAX_PPS ||
       v[5]<1U || v[5]>15U || v[6]<1U || v[6]>10U || v[7]>2000U || v[8]>1U || v[9]>1U)return 0U;
    *cfg=(DW_Config){v[0]/100.0f,v[1]/100.0f,v[2]/100.0f,(float)v[3],(uint16_t)v[4],(uint8_t)v[5],v[7]/100.0f};
    if(rounds)*rounds=(uint8_t)v[6];
    if(fa)*fa=(uint8_t)v[8];
    if(gyro)*gyro=(uint8_t)v[9];
    return DW_ConfigValid(cfg);
}
uint8_t DW_ProfileBankValid(const DW_ProfileBank *bank) {
    DW_Config c;
    if(!bank || bank->version!=1U)return 0U;
    for(unsigned i=0;i<DW_PROFILE_COUNT;i++)if(!DW_ProfileDecode(bank->field[i],&c,0,0,0))return 0U;
    return 1U;
}
static float clip(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
uint8_t DW_ConfigValid(const DW_Config *c) {
    return c && c->kp >= 0 && c->kp <= 3000 && c->ki >= 0 && c->ki <= 1000 &&
           c->kd >= 0 && c->kd <= 100 && c->kg >= 0 && c->kg <= 20 &&
           c->cap >= 0 && c->cap <= 3500 &&
           c->speed_pps >= DW_SPEED_MIN_PPS && c->speed_pps <= DW_SPEED_MAX_PPS &&
           c->cells >= 1 && c->cells <= 15;
}
void DW_Reset(DW_Core *s) { if (s) *s = (DW_Core){0}; }
uint8_t DW_StepFusion(DW_Core *s, const DW_Config *c, uint16_t l, uint16_t r, uint16_t lr, uint16_t rr, float gz_dps, float dt, uint8_t mask) {
    if (!s) return 0;
    if (!DW_ConfigValid(c) || mask < 1U || mask > 3U || l > 4095 || r > 4095 || !lr || !rr || lr > 4095 || rr > 4095 || !isfinite(gz_dps) || !(dt >= 0.001f && dt <= 0.02f)) {
        DW_Reset(s);
        return 0;
    }
    /* Reset derivative and integral when the observed wall set changes. */
    if (s->wall_mask != mask) DW_Reset(s);
    s->wall_mask = mask;
    s->base = (float)c->speed_pps;
    float cap = clip(c->cap, 0, 0.55f * s->base);
    cap = clip(cap, 0, DW_WHEEL_MAX - s->base);
    s->error_l = ((float)l - lr) / ((float)l + lr + 32);
    s->error_r = ((float)r - rr) / ((float)r + rr + 32);
    s->error = (mask & 1U ? s->error_l : 0.0f) - (mask & 2U ? s->error_r : 0.0f);
    s->derivative = s->initialized ? 0.75f * s->derivative + 0.25f * (s->error - s->previous) / dt : 0;
    s->previous = s->error;
    s->initialized = 1;
    s->p = c->kp * s->error;
    s->d = c->kd * s->derivative;
    float gyro_damp = c->kg * gz_dps;
    float next = c->ki > 0 ? clip(s->integral + c->ki * s->error * dt, -cap, cap) : 0;
    float trial = s->p + next + s->d + gyro_damp;
    if (!((trial > cap && s->error > 0) || (trial < -cap && s->error < 0))) s->integral = next;
    if (c->ki == 0) s->integral = 0;
    s->i = s->integral;
    s->raw = s->p + s->i + s->d + gyro_damp;
    s->output = clip(s->raw, -cap, cap);
    s->left = s->base + s->output;
    s->right = s->base - s->output;
    return 1;
}
uint8_t DW_StepWalls(DW_Core *s, const DW_Config *c, uint16_t l, uint16_t r, uint16_t lr, uint16_t rr, float dt, uint8_t mask) {
    return DW_StepFusion(s, c, l, r, lr, rr, 0.0f, dt, mask);
}
uint8_t DW_Step(DW_Core *s, const DW_Config *c, uint16_t l, uint16_t r, uint16_t lr, uint16_t rr, float dt) {
    return DW_StepFusion(s, c, l, r, lr, rr, 0.0f, dt, 3U);
}
uint8_t DW_StepHeading(DW_Core *s, const DW_Config *c, float target_yaw_deg, float current_yaw_deg, float gz_dps, float heading_kp) {
    if (!s) return 0;
    if (!DW_ConfigValid(c) || !isfinite(target_yaw_deg) || !isfinite(current_yaw_deg) ||
        !isfinite(gz_dps) || !isfinite(heading_kp) || heading_kp < 0.0f) {
        DW_Reset(s);
        return 0;
    }
    DW_Reset(s);
    s->wall_mask = 0U;
    s->base = (float)c->speed_pps;
    float cap = clip(c->cap, 0.0f, 0.55f * s->base);
    cap = clip(cap, 0.0f, DW_WHEEL_MAX - s->base);
    float yaw_err = DriveHeading_WrapDeg(current_yaw_deg - target_yaw_deg);
    s->error = yaw_err * 0.01f;
    s->p = heading_kp * yaw_err;
    s->d = c->kg * gz_dps;
    s->raw = s->p + s->d;
    s->output = (cap > 0.0f) ? DriveHeading_Steer(target_yaw_deg, current_yaw_deg, gz_dps, heading_kp, c->kg, cap) : 0.0f;
    s->left = s->base + s->output;
    s->right = s->base - s->output;
    return 1;
}
void DW_LossRamp(DW_Core *s, float initial_base, float initial_output, uint16_t missing) {
    if (!s) return;
    float scale = clip(1.0f - (float)missing / DW_LOSS_TICKS, 0.0f, 1.0f);
    DW_Reset(s);
    s->base = initial_base * scale;
    s->output = initial_output * scale;
    s->left = s->base + s->output;
    s->right = s->base - s->output;
}
int16_t DW_FeedforwardPWM(float reference, float ks, float kv) {
    if (!(reference > 0.0f) || !isfinite(reference) || !isfinite(ks) || !isfinite(kv) || ks < 0.0f || kv < 0.0f) return 0;
    return (int16_t)(clip(ks + kv * reference, 0.0f, (float)DW_MAX_PWM) + 0.5f);
}
