#include "turn_arc_core.h"
#include <math.h>
#include <string.h>

#define TURN_ARC_PI_F         3.14159265f
#define TURN_ARC_DEG_TO_RAD_F (TURN_ARC_PI_F / 180.0f)
/* MProf SS90E/F high-speed braking and terminal settle parameters. */
#define TURN_ARC_BRAKE_ALPHA 7500.0f
#define TURN_ARC_BRAKE_LAG_S 0.020f
#define TURN_ARC_BRAKE_V_MIN_RATIO 0.70f
#define TURN_ARC_SETTLE_V_RATIO 0.70f
#define TURN_ARC_SETTLE_ZONE_DEG 8.0f
#define TURN_ARC_SETTLE_RATE_DPS 45.0f
#define TURN_ARC_SETTLE_MIN_W_DPS 75.0f

static float clamp_f(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static float wrap_angle(float deg)
{
    if (!isfinite(deg)) return 0.0f;
    deg = fmodf(deg + 180.0f, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    return deg - 180.0f;
}

const char *TurnArc_KindName(uint8_t kind)
{
    static const char *const names[TURN_ARC_KIND_COUNT] = {
        "SS90E", "SS90F", "SS180", "SD45", "DS45", "SD135", "DS135", "DD90"
    };
    return (kind < TURN_ARC_KIND_COUNT) ? names[kind] : "INVALID";
}

float TurnArc_TargetAngleDeg(uint8_t kind, int8_t dir)
{
    float s = (dir < 0) ? -1.0f : 1.0f;
    switch (kind) {
    case TURN_ARC_SS180: return s * 180.0f;
    case TURN_ARC_SD45:
    case TURN_ARC_DS45:  return s * 45.0f;
    case TURN_ARC_SD135:
    case TURN_ARC_DS135: return s * 135.0f;
    default:             return s * 90.0f;
    }
}

void TurnArc_GetPreset(uint8_t kind, int8_t dir, TurnArc_Config *out)
{
    if (!out) return;
    if (kind >= TURN_ARC_KIND_COUNT) kind = TURN_ARC_SS90E;
    out->kind = kind;
    out->dir = (dir < 0) ? -1 : 1;
    out->angle_kp = 6.5f;
    out->gyro_rate_kp = 0.58f;
    out->heading_kp = 6.0f;
    out->max_pwm = 1000U;
    out->measured_brake = 0U;

    switch (kind) {
    case TURN_ARC_SS90F:
        out->angle_kp = 10.5f;
        out->speed_mm_s = 550.0f;
        out->max_w_dps = 476.7f;
        out->alpha_dps2 = 6200.0f;
        out->entry_mm = 8.0f;
        out->exit_mm = 8.0f;
        out->gyro_rate_kp = 0.95f;
        out->heading_kp = 14.0f;
        break;
    case TURN_ARC_SS180:
        out->speed_mm_s = 215.0f;
        out->max_w_dps = 175.0f;
        out->alpha_dps2 = 1100.0f;
        out->entry_mm = 1.0f;
        out->exit_mm = 5.0f;
        break;
    case TURN_ARC_SD45:
    case TURN_ARC_DS45:
        out->angle_kp = 10.0f;
        out->speed_mm_s = 246.4f;
        out->max_w_dps = 291.2f;
        out->alpha_dps2 = 2007.0f;
        out->entry_mm = 20.0f;
        out->exit_mm = 15.0f;
        break;
    case TURN_ARC_SD135:
    case TURN_ARC_DS135:
        out->angle_kp = 10.0f;
        out->speed_mm_s = 225.0f;
        out->max_w_dps = 235.0f;
        out->alpha_dps2 = 1550.0f;
        out->entry_mm = 5.0f;
        out->exit_mm = 10.0f;
        break;
    case TURN_ARC_DD90:
        out->angle_kp = 10.0f;
        out->speed_mm_s = 230.0f;
        out->max_w_dps = 368.0f;
        out->alpha_dps2 = 2645.0f;
        out->entry_mm = 24.0f;
        out->exit_mm = 5.0f;
        break;
    case TURN_ARC_SS90E:
    default:
        out->speed_mm_s = 180.0f;
        out->max_w_dps = 300.0f;
        out->alpha_dps2 = 2000.0f;
        out->entry_mm = 32.0f;
        out->exit_mm = 5.0f;
        break;
    }
}

uint8_t TurnArc_GetMaze90Config(uint8_t kind, int8_t dir, float mode_mm_s,
                               uint8_t chained, uint8_t mprof, TurnArc_Config *out)
{
    if (!out || (kind != TURN_ARC_SS90E && kind != TURN_ARC_SS90F) ||
        !isfinite(mode_mm_s)) return 0U;
    TurnArc_GetPreset(kind, dir, out);
    if (mode_mm_s < out->speed_mm_s && !(mprof && mode_mm_s >= 400.0f)) return 0U;
    const float angle_kp = mprof ? 10.5f : 13.5f;
    if (mode_mm_s >= 400.0f) {
        const float target = mprof ? (kind == TURN_ARC_SS90E ? TURN_ARC_MAZE_SEARCH_SPEED_MM_S : TURN_ARC_MAZE_SPEED_MM_S) : 400.0f;
        out->speed_mm_s = fminf(mode_mm_s, target);
        const float scale = out->speed_mm_s / 400.0f;
        out->max_w_dps = 380.0f * scale;
        out->alpha_dps2 = 7500.0f * scale * scale;
        out->entry_mm = chained ? 2.5f : 3.5f;
        out->exit_mm = 4.0f;
        out->gyro_rate_kp = mprof ? 0.90f : 0.55f;
    } else {
        float ratio = mode_mm_s / out->speed_mm_s;
        float max_w = fminf(600.0f, out->max_w_dps * ratio);
        float w_pps_per_dps = 0.5f * TURN_ARC_WHEEL_BASE_MM *
                              TURN_ARC_DEG_TO_RAD_F * TURN_ARC_COUNTS_PER_MM;
        float wheel_cap_w = (TURN_ARC_WHEEL_MAX_PPS -
                             mode_mm_s * TURN_ARC_COUNTS_PER_MM - 80.0f) / w_pps_per_dps;
        out->speed_mm_s = mode_mm_s;
        out->max_w_dps = fmaxf(120.0f, fminf(max_w, wheel_cap_w));
        out->alpha_dps2 = fminf(7500.0f, out->alpha_dps2 * ratio * ratio);
    }
    out->angle_kp = angle_kp;
    out->heading_kp = 9.0f;
    out->measured_brake = mprof ? 1U : 0U;
    return TurnArc_ConfigValid(out);
}

void TurnArc_MProfWheelRefs(const TurnArc_Config *c, float *left_pps, float *right_pps)
{
    if (!c || !left_pps || !right_pps || !c->measured_brake) return;
    if (c->kind == TURN_ARC_SS180) return;
    float mid_ref = 0.5f * (*left_pps + *right_pps);
    float diff_ref = 0.5f * (*right_pps - *left_pps) * (77.3f / 84.0f);
    *left_pps = mid_ref - diff_ref;
    *right_pps = mid_ref + diff_ref;
}

uint8_t TurnArc_ExitSettled(const TurnArc_State *s, const TurnArc_Config *c)
{
    return s && c && s->done && !s->timed_out &&
           (!c->measured_brake || s->exit_reason == TURN_ARC_EXIT_YAW_GZ);
}

void TurnArc_ProjectDelta(float ds_mm,float prev_rel_deg,float rel_deg,int8_t dir,
                          float *forward_mm,float *outgoing_mm)
{
    float mid=0.5f*(prev_rel_deg+rel_deg)*TURN_ARC_DEG_TO_RAD_F;
    if(forward_mm)*forward_mm+=ds_mm*cosf(mid);
    if(outgoing_mm)*outgoing_mm+=(float)dir*ds_mm*sinf(mid);
}

uint8_t TurnArc_ConfigValid(const TurnArc_Config *c)
{
    return c &&
           c->kind < TURN_ARC_KIND_COUNT &&
           (c->dir == 1 || c->dir == -1) &&
           isfinite(c->speed_mm_s) && c->speed_mm_s >= 80.0f && c->speed_mm_s <= 1000.0f &&
           isfinite(c->max_w_dps) && c->max_w_dps >= 60.0f && c->max_w_dps <= 1200.0f &&
           isfinite(c->alpha_dps2) && c->alpha_dps2 >= 200.0f && c->alpha_dps2 <= 15000.0f &&
           isfinite(c->entry_mm) && c->entry_mm >= 0.0f && c->entry_mm <= 120.0f &&
           isfinite(c->exit_mm) && c->exit_mm >= 0.0f && c->exit_mm <= 120.0f &&
           isfinite(c->angle_kp) && c->angle_kp >= 1.0f && c->angle_kp <= 20.0f &&
           isfinite(c->gyro_rate_kp) && c->gyro_rate_kp >= 0.0f && c->gyro_rate_kp <= 5.0f &&
           isfinite(c->heading_kp) && c->heading_kp >= 0.5f && c->heading_kp <= 20.0f &&
           c->max_pwm >= 200U && c->max_pwm <= 1000U &&
           c->measured_brake <= 1U;
}

void TurnArc_Reset(TurnArc_State *s)
{
    if (s) memset(s, 0, sizeof(*s));
}

void TurnArc_Start(TurnArc_State *s, const TurnArc_Config *c, float initial_yaw_deg)
{
    if (!s) return;
    TurnArc_Reset(s);
    if (!TurnArc_ConfigValid(c) || !isfinite(initial_yaw_deg)) return;

    s->target_angle_deg = TurnArc_TargetAngleDeg(c->kind, c->dir);
    s->prev_yaw_deg = initial_yaw_deg;
    s->angle_error_deg = s->target_angle_deg;
    s->timeout_s = (fabsf(s->target_angle_deg) > 100.0f) ? 3.5f : 2.8f;
    if (c->speed_mm_s < 140.0f) s->timeout_s += 1.0f;
    s->phase = (c->entry_mm > 0.5f) ? TURN_ARC_PHASE_ENTRY : TURN_ARC_PHASE_ACCEL;
    s->spatial_rate = 1.0f;
    s->initialized = 1U;
}

static void cmd_vel_to_wheels(float v_mm_s,
                              float w_dps,
                              float *left_pps,
                              float *right_pps)
{
    float v_pps = v_mm_s * TURN_ARC_COUNTS_PER_MM;
    float diff_pps = 0.5f * TURN_ARC_WHEEL_BASE_MM * (w_dps * TURN_ARC_DEG_TO_RAD_F) *
                     TURN_ARC_COUNTS_PER_MM;
    /* Preserve steering differential within +/-TURN_ARC_WHEEL_MAX_PPS; allow inner
     * wheel reversal only if needed on tight high-w arcs without exceeding bounds. */
    float raw_l = v_pps - diff_pps;
    float raw_r = v_pps + diff_pps;
    if (raw_l > TURN_ARC_WHEEL_MAX_PPS) {
        raw_r -= (raw_l - TURN_ARC_WHEEL_MAX_PPS);
        raw_l = TURN_ARC_WHEEL_MAX_PPS;
    } else if (raw_r > TURN_ARC_WHEEL_MAX_PPS) {
        raw_l -= (raw_r - TURN_ARC_WHEEL_MAX_PPS);
        raw_r = TURN_ARC_WHEEL_MAX_PPS;
    }
    *left_pps = clamp_f(raw_l, -TURN_ARC_WHEEL_MAX_PPS, TURN_ARC_WHEEL_MAX_PPS);
    *right_pps = clamp_f(raw_r, -TURN_ARC_WHEEL_MAX_PPS, TURN_ARC_WHEEL_MAX_PPS);
}

uint8_t TurnArc_Step(TurnArc_State *s,
                     const TurnArc_Config *c,
                     float dist_mm,
                     float yaw_deg,
                     float gz_dps,
                     float dt_s)
{
    if (!s || !s->initialized || !TurnArc_ConfigValid(c) ||
        !isfinite(dist_mm) || !isfinite(yaw_deg) || !isfinite(gz_dps) ||
        !(dt_s >= 0.0005f && dt_s <= 0.02f)) {
        if (s) TurnArc_Reset(s);
        return 0U;
    }
    if (s->done || s->timed_out || s->phase == TURN_ARC_PHASE_IDLE) return 1U;

    s->rel_yaw_deg += wrap_angle(yaw_deg - s->prev_yaw_deg);
    s->prev_yaw_deg = yaw_deg;
    s->elapsed_s += dt_s;

    if (s->elapsed_s >= s->timeout_s) {
        s->timed_out = 1U;
        s->exit_reason = TURN_ARC_EXIT_TIMEOUT;
        s->phase = TURN_ARC_PHASE_IDLE;
        s->v_ref_mm_s = s->w_target_dps = s->w_cmd_dps = 0.0f;
        s->left_ref_pps = s->right_ref_pps = 0.0f;
        return 1U;
    }

    float dir = (float)c->dir;
    float err_deg = s->target_angle_deg - s->rel_yaw_deg;
    float rem_mag = dir * err_deg;
    s->angle_error_deg = err_deg;
    /* Only latch after measured braking brought yaw rate down. Do not
     * re-arm this on noise; terminal yaw correction owns the last degrees. */
    if (c->measured_brake &&
        (s->phase == TURN_ARC_PHASE_DECEL || s->phase == TURN_ARC_PHASE_EXIT) &&
        fabsf(err_deg) <= TURN_ARC_SETTLE_ZONE_DEG && fabsf(gz_dps) <= TURN_ARC_SETTLE_RATE_DPS)
        s->terminal_settle = 1U;

    if (s->phase == TURN_ARC_PHASE_ENTRY) {
        if (dist_mm >= c->entry_mm) {
            s->phase = TURN_ARC_PHASE_ACCEL;
        } else {
            float heading_err = s->rel_yaw_deg;
            s->v_ref_mm_s = c->speed_mm_s;
            s->w_target_dps = 0.0f;
            s->w_cmd_dps = clamp_f(-c->heading_kp * heading_err - c->gyro_rate_kp * gz_dps,
                                   -c->max_w_dps, c->max_w_dps);
            cmd_vel_to_wheels(s->v_ref_mm_s, s->w_cmd_dps, &s->left_ref_pps, &s->right_ref_pps);
            return 1U;
        }
    }

    if (s->phase == TURN_ARC_PHASE_ACCEL ||
        s->phase == TURN_ARC_PHASE_CRUISE ||
        s->phase == TURN_ARC_PHASE_DECEL) {
        if (rem_mag <= 2.0f) {
            s->phase = TURN_ARC_PHASE_EXIT;
            s->exit_start_mm = dist_mm;
            s->w_target_dps = 0.0f;
        } else {
            float w_mag = fabsf(s->w_target_dps);
            float theta_decel = (w_mag * w_mag) / (2.0f * c->alpha_dps2);
            if (s->phase == TURN_ARC_PHASE_ACCEL) {
                w_mag += c->alpha_dps2 * dt_s;
                if (w_mag >= c->max_w_dps) {
                    w_mag = c->max_w_dps;
                    s->phase = TURN_ARC_PHASE_CRUISE;
                }
                theta_decel = (w_mag * w_mag) / (2.0f * c->alpha_dps2);
                if (rem_mag <= theta_decel) s->phase = TURN_ARC_PHASE_DECEL;
            } else if (s->phase == TURN_ARC_PHASE_CRUISE) {
                w_mag = c->max_w_dps;
                if (rem_mag <= theta_decel) s->phase = TURN_ARC_PHASE_DECEL;
            }

            float brake_alpha = fminf(c->alpha_dps2, TURN_ARC_BRAKE_ALPHA);
            /* At 425/450 grid SS90, earlier measured-rate braking than the
             * original 7500 cap; leave 295 linked-path model untouched. */
            if(c->measured_brake && c->kind<=TURN_ARC_SS90F && c->speed_mm_s>=425.0f)
                brake_alpha=fminf(brake_alpha,6000.0f);
            if (c->measured_brake) {
                /* Use the faster of current demand and actual rate toward the goal.
                 * A rate away from the goal does not contribute to stopping distance. */
                float w_stop = fmaxf(w_mag, dir * gz_dps);
                float theta_stop = w_stop * TURN_ARC_BRAKE_LAG_S +
                                   w_stop * w_stop / (2.0f * brake_alpha);
                if (rem_mag <= theta_stop) s->phase = TURN_ARC_PHASE_DECEL;
            }

            if (s->phase == TURN_ARC_PHASE_DECEL) {
                float w_env = sqrtf(2.0f * c->alpha_dps2 * rem_mag);
                if (c->measured_brake) {
                    /* Solve rem >= w*lag + w^2/(2*alpha) for the rate cap. */
                    float alag = brake_alpha * TURN_ARC_BRAKE_LAG_S;
                    w_env = sqrtf(alag * alag + 2.0f * brake_alpha * rem_mag) - alag;
                }
                float w_prop = rem_mag * c->angle_kp;
                float min_w = (c->kind == TURN_ARC_SD45 || c->kind == TURN_ARC_DS45 ||
                               c->kind == TURN_ARC_SD135 || c->kind == TURN_ARC_DS135 ||
                               c->kind == TURN_ARC_DD90) ? 45.0f : 25.0f;
                if (c->measured_brake && s->terminal_settle)
                    min_w = fminf(TURN_ARC_SETTLE_MIN_W_DPS, w_env);
                w_mag = clamp_f((w_env < w_prop) ? w_env : w_prop, min_w, c->max_w_dps);
            }

            s->v_ref_mm_s = c->speed_mm_s;
            if (c->measured_brake && s->phase == TURN_ARC_PHASE_DECEL) {
                /* Avoid widening the turn excessively when angular speed drops. */
                s->v_ref_mm_s *= s->terminal_settle ? TURN_ARC_SETTLE_V_RATIO :
                    clamp_f(w_mag / c->max_w_dps, TURN_ARC_BRAKE_V_MIN_RATIO, 1.0f);
            }
            s->w_target_dps = dir * w_mag;
            s->w_cmd_dps = clamp_f(s->w_target_dps + c->gyro_rate_kp * (s->w_target_dps - gz_dps),
                                   -900.0f, 900.0f);
            cmd_vel_to_wheels(s->v_ref_mm_s, s->w_cmd_dps, &s->left_ref_pps, &s->right_ref_pps);
            return 1U;
        }
    }

    if (s->phase == TURN_ARC_PHASE_EXIT) {
        float exit_traveled = dist_mm - s->exit_start_mm;
        float exit_err = s->rel_yaw_deg - s->target_angle_deg;
        s->angle_error_deg = -exit_err;
        if (exit_traveled >= c->exit_mm &&
            ((fabsf(gz_dps) <= 45.0f && fabsf(exit_err) <= 1.5f) || exit_traveled >= c->exit_mm + 20.0f)) {
            s->exit_reason = (fabsf(gz_dps) <= 45.0f && fabsf(exit_err) <= 1.5f)
                ? TURN_ARC_EXIT_YAW_GZ : TURN_ARC_EXIT_DISTANCE;
            s->done = 1U;
            s->phase = TURN_ARC_PHASE_IDLE;
            s->v_ref_mm_s = s->w_target_dps = s->w_cmd_dps = 0.0f;
            s->left_ref_pps = s->right_ref_pps = 0.0f;
            return 1U;
        }
        s->v_ref_mm_s = c->speed_mm_s;
        if (c->measured_brake) {
            uint8_t aligned = fabsf(gz_dps) <= 45.0f && fabsf(exit_err) <= 1.5f;
            /* P0.2: Two-tier EXIT speed control. Keep smooth 0.70x momentum
             * only when yaw error is already inside 1.5 deg; otherwise brake
             * forward speed so the turn finishes settling before running out
             * of exit distance. */
            if (!aligned) {
                if (fabsf(exit_err) > 1.5f) {
                    s->v_ref_mm_s *= (exit_traveled >= c->exit_mm) ? 0.0f : 0.25f;
                } else {
                    s->v_ref_mm_s *= TURN_ARC_SETTLE_V_RATIO;
                }
            }
        }
        s->w_target_dps = 0.0f;
        if(c->measured_brake && c->kind<=TURN_ARC_SS90F && c->speed_mm_s>=425.0f){
            /* Tail log 151717: avoid commanding a large second corrective
             * turn on high measured angular momentum. */
            float damp=clamp_f(-(c->gyro_rate_kp*1.25f)*gz_dps,-45.0f,45.0f);
            float cmd=clamp_f(-c->heading_kp*exit_err+damp,-90.0f,90.0f);
            float step=8000.0f*dt_s;
            s->w_cmd_dps=clamp_f(s->w_cmd_dps+clamp_f(cmd-s->w_cmd_dps,-step,step),-90.0f,90.0f);
        }else{
            s->w_cmd_dps = clamp_f(-c->heading_kp * exit_err - (c->gyro_rate_kp * 1.25f) * gz_dps,
                                   -c->max_w_dps, c->max_w_dps);
        }
        if (c->measured_brake && s->terminal_settle &&
            fabsf(exit_err) > 1.5f && fabsf(gz_dps) < 25.0f &&
            fabsf(s->w_cmd_dps) < 30.0f) {
            /* Bounded breakaway yaw request (not a relaxed pose criterion). */
            s->w_cmd_dps = (exit_err > 0.0f ? -30.0f : 30.0f);
        }
        cmd_vel_to_wheels(s->v_ref_mm_s, s->w_cmd_dps, &s->left_ref_pps, &s->right_ref_pps);
    }

    return 1U;
}

/* A single kinematic model for the route planner and diagonal chain fixture.
 * In measured mode the commanded speed changes during braking/settling;
 * integrating the old constant-speed nominal geometry would be inconsistent. */
uint8_t TurnArc_StepSpatial(TurnArc_State *s,const TurnArc_Config *c,
    float dist_mm,float yaw_deg,float gz_dps,float v_meas_mm_s,float dt_s){
    if(!s || !c || c->kind!=TURN_ARC_SS180 || !c->measured_brake)
        return TurnArc_Step(s,c,dist_mm,yaw_deg,gz_dps,dt_s);
    if(!isfinite(v_meas_mm_s) || !isfinite(dt_s) || dt_s<0.0005f || dt_s>0.02f)
        return 0U;
    /* Compare with prior requested forward speed. Freeze during braking,
     * when ref deceleration and plant lag can corrupt this ratio. */
    if(s->phase==TURN_ARC_PHASE_ACCEL || s->phase==TURN_ARC_PHASE_CRUISE){
        float ref=s->v_ref_mm_s>80.0f?s->v_ref_mm_s:c->speed_mm_s;
        if(v_meas_mm_s>=80.0f){
            float r=clamp_f(v_meas_mm_s/ref,0.80f,1.08f);
            s->spatial_rate+=(r-s->spatial_rate)*dt_s/(0.025f+dt_s);
        }
    }
    float r=clamp_f(s->spatial_rate,0.80f,1.08f);
    TurnArc_Config adjusted=*c;
    adjusted.max_w_dps=c->max_w_dps*r;
    adjusted.alpha_dps2=c->alpha_dps2*r*r;
    adjusted.angle_kp=c->angle_kp*r;
    /* Forward reference stays nominal. Ideal model remains unchanged. */
    return TurnArc_Step(s,&adjusted,dist_mm,yaw_deg,gz_dps,dt_s);
}
uint8_t TurnArc_IdealStep(TurnArc_State *s,const TurnArc_Config *c,
                          TurnArc_IdealPose *p,float dt_s)
{
    if(!p || !TurnArc_Step(s,c,p->s_mm,p->yaw_deg,p->gz_dps,dt_s) || s->timed_out)
        return 0U;
    if(s->done) return 1U;
    float w=s->w_cmd_dps, ds=(c->measured_brake?s->v_ref_mm_s:c->speed_mm_s)*dt_s;
    if(c->measured_brake){
        /* Inverse of nominal wheel conversion, including wheel-limit clipping.
         * The real MProf wheel differential is then scaled by measured B_eff. */
        ds=0.5f*(s->left_ref_pps+s->right_ref_pps)/TURN_ARC_COUNTS_PER_MM*dt_s;
        w=(s->right_ref_pps-s->left_ref_pps)/(TURN_ARC_COUNTS_PER_MM*
            TURN_ARC_WHEEL_BASE_MM*TURN_ARC_DEG_TO_RAD_F);
    }
    float delta=w*dt_s, mid=(p->yaw_deg+0.5f*delta)*TURN_ARC_DEG_TO_RAD_F;
    p->forward_mm+=ds*cosf(mid);p->left_mm+=ds*sinf(mid);
    p->yaw_deg+=delta;p->gz_dps=w;p->s_mm+=ds;
    return 1U;
}
uint8_t TurnArc_PathModel(const TurnArc_Config *c,TurnArc_IdealPose *p)
{
    if(!p || !TurnArc_ConfigValid(c))return 0U;
    *p=(TurnArc_IdealPose){0};
    TurnArc_State s;TurnArc_Start(&s,c,0.0f);
    float dt=c->measured_brake?TURN_ARC_DT_S:0.002f;
    for(unsigned i=0;i<5000U;i++){
        if(!TurnArc_IdealStep(&s,c,p,dt))return 0U;
        if(s.done)return TurnArc_ExitSettled(&s,c);
    }
    return 0U;
}
void TurnArc_GetPathPreset(uint8_t kind,int8_t dir,TurnArc_Config *out)
{
    TurnArc_GetPreset(kind,dir,out);
#if defined(USE_MPROF_CONTROLLER)
    if(!out || kind>=TURN_ARC_KIND_COUNT)return;
    out->measured_brake=1U;
    /* Measured-law ideal fit; separate conservative speed for short path links.
     * Planner and executor share these exact presets, including gains. */
    if(kind==TURN_ARC_SS180){out->speed_mm_s=400.0f;out->max_w_dps=269.2f;out->alpha_dps2=1500.0f;out->entry_mm=6.6f;out->exit_mm=5.0f;}
    else if(kind==TURN_ARC_SS90F){out->speed_mm_s=400.0f;out->max_w_dps=553.220f;out->alpha_dps2=4044.815f;out->entry_mm=2.5f;out->exit_mm=4.0f;out->angle_kp=14.237f;out->gyro_rate_kp=0.20f;out->heading_kp=10.847f;}
    else if(kind==TURN_ARC_DD90){out->speed_mm_s=400.0f;out->max_w_dps=640.0f;out->alpha_dps2=7200.0f;out->entry_mm=22.0f;out->exit_mm=1.0f;out->angle_kp=17.391f;out->heading_kp=10.435f;}
    else if(kind==TURN_ARC_SS90E)out->measured_brake=0U;
#endif
}
uint8_t TurnArc_PathTrackingOK(const TurnArc_State *s,const TurnArc_Config *c,
                               float dist_mm,float planned_mm)
{
    float dist_margin=(c && c->kind==TURN_ARC_SS180)?45.0f:30.0f;
    return s && c && isfinite(dist_mm) && isfinite(planned_mm) &&
        !s->timed_out && dist_mm>=-2.0f && dist_mm<=planned_mm+dist_margin &&
        c->dir*s->rel_yaw_deg>=-8.0f && c->dir*s->angle_error_deg>=-8.0f;
}
uint8_t TurnArc_PathExitOK(const TurnArc_State *s,const TurnArc_Config *c,
                           float dx_mm,float dy_mm)
{
    if(!TurnArc_ExitSettled(s,c))return 0U;
    float max_err2=(c->kind==TURN_ARC_SD135 || c->kind==TURN_ARC_DS135 ||
                    c->kind==TURN_ARC_SS180)?900.0f:400.0f;
    return dx_mm*dx_mm+dy_mm*dy_mm<=max_err2 && fabsf(s->angle_error_deg)<=6.0f;
}
