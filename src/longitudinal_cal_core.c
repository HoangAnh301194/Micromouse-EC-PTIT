#include "longitudinal_cal_core.h"

#include <math.h>
#include <string.h>

typedef struct {
    uint8_t triggered;
    uint8_t accepted;
    LC_EdgeKind edge_kind;
    LC_RejectReason reject_reason;
    int32_t cell_index;
    float x_corrected_mm;
    float dx_err_mm;
    float abs_lateral_mm;
} LC_SideCandidate;

static uint16_t ClampAdc(uint16_t v)
{
    return (v > LC_ADC_MAX) ? LC_ADC_MAX : v;
}

static uint16_t Median3U16(uint16_t a, uint16_t b, uint16_t c)
{
    uint16_t tmp;
    if (a > b) { tmp = a; a = b; b = tmp; }
    if (b > c) { tmp = b; b = c; c = tmp; }
    if (a > b) { tmp = a; a = b; b = tmp; }
    (void)a;
    (void)c;
    return b;
}

static uint8_t SideConfigValid(const LC_SideConfig *sc, float cell_length_mm)
{
    if (!sc) return 0U;
    if (!sc->enabled) return 1U;
    if (sc->t_fall == 0U || sc->t_fall >= sc->t_post ||
        sc->t_post >= sc->t_wall || sc->t_wall > LC_ADC_MAX) {
        return 0U;
    }
    if (!isfinite(sc->x_edge_post_mm) || !isfinite(sc->x_edge_wall_mm) ||
        !isfinite(sc->x_edge_wall_enter_mm)) {
        return 0U;
    }
    if (sc->x_edge_post_mm < 0.0f || sc->x_edge_post_mm >= cell_length_mm ||
        sc->x_edge_wall_mm < 0.0f || sc->x_edge_wall_mm >= cell_length_mm ||
        sc->x_edge_wall_enter_mm < 0.0f || sc->x_edge_wall_enter_mm >= cell_length_mm) {
        return 0U;
    }
    return 1U;
}

static uint16_t ConditionSideSignal(LC_SideRuntime *rt, uint16_t raw, uint8_t use_median3)
{
    uint16_t s = ClampAdc(raw);
    rt->med_ring[rt->med_index] = s;
    rt->med_index = (uint8_t)((rt->med_index + 1U) % 3U);
    if (rt->med_count < 3U) {
        rt->med_count++;
    }
    if (use_median3 && rt->med_count == 3U) {
        s = Median3U16(rt->med_ring[0], rt->med_ring[1], rt->med_ring[2]);
    }
    rt->last_signal = s;
    return s;
}

static LC_EdgeKind StepSideStateMachine(LC_SideRuntime *rt,
                                        const LC_SideConfig *sc,
                                        uint16_t sig)
{
    LC_EdgeKind fired = LC_EDGE_NONE;

    if (!sc->enabled) {
        rt->state = LC_STATE_IDLE;
        rt->seen_open = 0U;
        return LC_EDGE_NONE;
    }

    if (sig > sc->t_wall) {
        if (rt->state != LC_STATE_SEEN_WALL && rt->seen_open) {
            fired = LC_EDGE_WALL_ENTER;
        }
        rt->state = LC_STATE_SEEN_WALL;
    } else if (sc->x_edge_post_mm > 0.0f && sig > sc->t_post && rt->state == LC_STATE_IDLE) {
        rt->state = LC_STATE_SEEN_POST;
    }

    if (sig < sc->t_fall) {
        if (rt->state != LC_STATE_IDLE) {
            fired = (rt->state == LC_STATE_SEEN_WALL) ? LC_EDGE_WALL : LC_EDGE_POST;
            rt->state = LC_STATE_IDLE;
        }
        rt->seen_open = 1U;
    }
    return fired;
}

static LC_SideCandidate EvaluateSideCandidate(const LC_Config *cfg,
                                              const LC_SideConfig *sc,
                                              LC_EdgeKind edge,
                                              float x_est_mm,
                                              float velocity_mm_s,
                                              float lateral_err_mm,
                                              uint8_t yaw_ok,
                                              int32_t last_applied_cell)
{
    LC_SideCandidate cand;
    float x_target;
    float n_f;
    int32_t cell_idx;
    float expected_edge_x;
    float gate_err_mm;
    float x_corrected_in_cell;
    float expected_corrected_x;

    memset(&cand, 0, sizeof(cand));
    cand.edge_kind = edge;
    cand.abs_lateral_mm = fabsf(lateral_err_mm);
    if (edge == LC_EDGE_NONE) {
        cand.reject_reason = LC_REJECT_NO_EDGE;
        return cand;
    }

    cand.triggered = 1U;
    if (!yaw_ok) {
        cand.reject_reason = LC_REJECT_YAW_GATE;
        return cand;
    }
    if (cfg->lateral_max_mm > 0.0f && cand.abs_lateral_mm > cfg->lateral_max_mm) {
        cand.reject_reason = LC_REJECT_LATERAL_GATE;
        return cand;
    }

    if (edge == LC_EDGE_WALL_ENTER) {
        x_target = sc->x_edge_wall_enter_mm;
    } else if (edge == LC_EDGE_WALL) {
        x_target = sc->x_edge_wall_mm;
    } else {
        x_target = sc->x_edge_post_mm;
    }

    /* Map cumulative x_est_mm onto the nearest physical cell landmark >= 0. */
    n_f = floorf((x_est_mm - x_target) / cfg->cell_length_mm + 0.5f);
    if (n_f < 0.0f) {
        n_f = 0.0f;
    }
    cell_idx = (int32_t)n_f;
    cand.cell_index = cell_idx;

    expected_edge_x = n_f * cfg->cell_length_mm + x_target;
    gate_err_mm = expected_edge_x - x_est_mm;
    if (fabsf(gate_err_mm) >= cfg->w_gate_mm) {
        cand.reject_reason = LC_REJECT_WINDOW_GATE;
        return cand;
    }

    if (cfg->one_correction_per_cell && cell_idx <= last_applied_cell) {
        cand.reject_reason = LC_REJECT_ALREADY_APPLIED;
        return cand;
    }

    /* Velocity lag compensation: x_corrected = X_target + v * t_delay. */
    x_corrected_in_cell = x_target + velocity_mm_s * cfg->t_delay_s;
    expected_corrected_x = n_f * cfg->cell_length_mm + x_corrected_in_cell;
    cand.x_corrected_mm = x_corrected_in_cell;
    cand.dx_err_mm = expected_corrected_x - x_est_mm;
    cand.accepted = 1U;
    cand.reject_reason = LC_REJECT_NONE;
    return cand;
}

static LC_RejectReason ChooseRejection(const LC_SideCandidate *l, const LC_SideCandidate *r)
{
    if (l->triggered && r->triggered) {
        return (l->reject_reason >= r->reject_reason) ? l->reject_reason : r->reject_reason;
    }
    if (l->triggered) return l->reject_reason;
    if (r->triggered) return r->reject_reason;
    return LC_REJECT_NO_EDGE;
}

uint16_t LC_SubtractAmbient(uint16_t s_on, uint16_t s_off)
{
    uint16_t on_c = ClampAdc(s_on);
    uint16_t off_c = ClampAdc(s_off);
    return (on_c > off_c) ? (uint16_t)(on_c - off_c) : 0U;
}

void LC_GetDefaultConfig(LC_Config *cfg)
{
    if (!cfg) return;

    /* Initialized from 180 mm static mapping (02/12/2026, L0/R0 side sensors,
     * wheel D=34mm, PPR=1430, side sensors 57 mm ahead of wheel axle).
     * t_delay_s and final x_edge_* require Stage 3 dynamic verification. */
    cfg->cell_length_mm = LC_CELL_LENGTH_DEFAULT_MM;
    cfg->w_gate_mm = 20.0f;
    cfg->yaw_max_deg = 8.0f;
    cfg->t_delay_s = 0.001f;
    cfg->dual_side_tol_mm = 3.0f;
    cfg->lateral_gain_cot_alpha = 0.0f;
    cfg->lateral_max_mm = 0.0f;
    cfg->use_median3 = 0U;
    cfg->one_correction_per_cell = 1U;

    cfg->left.t_fall = 72U;
    cfg->left.t_post = 100U;
    cfg->left.t_wall = 282U;
    cfg->left.x_edge_post_mm = 134.67f;
    cfg->left.x_edge_wall_mm = 133.33f;
    cfg->left.x_edge_wall_enter_mm = 120.0f;
    cfg->left.enabled = 1U;

    cfg->right.t_fall = 85U;
    cfg->right.t_post = 154U;
    cfg->right.t_wall = 395U;
    cfg->right.x_edge_post_mm = 133.89f;
    cfg->right.x_edge_wall_mm = 134.95f;
    cfg->right.x_edge_wall_enter_mm = 120.0f;
    cfg->right.enabled = 1U;
}

uint8_t LC_ConfigValid(const LC_Config *cfg)
{
    if (!cfg) return 0U;
    if (!isfinite(cfg->cell_length_mm) || cfg->cell_length_mm <= 10.0f || cfg->cell_length_mm > 1000.0f) {
        return 0U;
    }
    if (!isfinite(cfg->w_gate_mm) || cfg->w_gate_mm <= 0.0f || cfg->w_gate_mm > 0.5f * cfg->cell_length_mm) {
        return 0U;
    }
    if (!isfinite(cfg->yaw_max_deg) || cfg->yaw_max_deg <= 0.0f || cfg->yaw_max_deg > 90.0f) {
        return 0U;
    }
    if (!isfinite(cfg->t_delay_s) || cfg->t_delay_s < 0.0f || cfg->t_delay_s > 0.1f) {
        return 0U;
    }
    if (!isfinite(cfg->dual_side_tol_mm) || cfg->dual_side_tol_mm < 0.0f) {
        return 0U;
    }
    if (!isfinite(cfg->lateral_gain_cot_alpha) || !isfinite(cfg->lateral_max_mm) || cfg->lateral_max_mm < 0.0f) {
        return 0U;
    }
    if (!cfg->left.enabled && !cfg->right.enabled) {
        return 0U;
    }
    if (!SideConfigValid(&cfg->left, cfg->cell_length_mm) ||
        !SideConfigValid(&cfg->right, cfg->cell_length_mm)) {
        return 0U;
    }
    return 1U;
}

void LC_Reset(LC_State *st)
{
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->last_applied_cell = -1;
    st->initialized = 1U;
}

uint8_t LC_Step(LC_State *st,
                const LC_Config *cfg,
                const LC_Input *in,
                LC_StepResult *out)
{
    uint16_t sig_l, sig_r;
    LC_EdgeKind edge_l, edge_r;
    LC_SideCandidate cand_l, cand_r;
    float x_est_mm;
    uint8_t yaw_ok;

    if (out) {
        memset(out, 0, sizeof(*out));
        out->cell_index = -1;
    }
    if (!st || !out) return 0U;

    if (!LC_ConfigValid(cfg)) {
        LC_Reset(st);
        out->rejected_reason = LC_REJECT_INVALID_CONFIG;
        return 0U;
    }
    if (!in ||
        in->s_left > LC_ADC_MAX || in->s_right > LC_ADC_MAX ||
        !isfinite(in->x_enc_mm) || !isfinite(in->velocity_mm_s) ||
        !isfinite(in->yaw_deg) ||
        !isfinite(in->lateral_err_l_mm) || !isfinite(in->lateral_err_r_mm)) {
        LC_Reset(st);
        out->rejected_reason = LC_REJECT_INVALID_INPUT;
        return 0U;
    }

    if (!st->initialized) {
        LC_Reset(st);
    }

    x_est_mm = in->x_enc_mm + st->cumulative_corr_mm;
    out->x_est_before_mm = x_est_mm;

    /* Tier 1: Phase-preserving conditioning. */
    sig_l = ConditionSideSignal(&st->left, in->s_left, cfg->use_median3);
    sig_r = ConditionSideSignal(&st->right, in->s_right, cfg->use_median3);
    out->left_signal = sig_l;
    out->right_signal = sig_r;

    /* Tier 2: Independent hysteresis edge classification. */
    edge_l = StepSideStateMachine(&st->left, &cfg->left, sig_l);
    edge_r = StepSideStateMachine(&st->right, &cfg->right, sig_r);
    out->left_state = st->left.state;
    out->right_state = st->right.state;

    /* Tier 3 & Coupled Errors: Gate, compensate lag, and resolve L/R priority. */
    yaw_ok = (in->yaw_valid && fabsf(in->yaw_deg) <= cfg->yaw_max_deg) ? 1U : 0U;
    cand_l = EvaluateSideCandidate(cfg, &cfg->left, edge_l, x_est_mm,
                                   in->velocity_mm_s, in->lateral_err_l_mm,
                                   yaw_ok, st->last_applied_cell);
    cand_r = EvaluateSideCandidate(cfg, &cfg->right, edge_r, x_est_mm,
                                   in->velocity_mm_s, in->lateral_err_r_mm,
                                   yaw_ok, st->last_applied_cell);

    if (cand_l.accepted && cand_r.accepted) {
        float diff = fabsf(cand_l.dx_err_mm - cand_r.dx_err_mm);
        if (cand_l.cell_index != cand_r.cell_index) {
            if (fabsf(cand_l.abs_lateral_mm - cand_r.abs_lateral_mm) > 0.1f) {
                const LC_SideCandidate *best = (cand_l.abs_lateral_mm < cand_r.abs_lateral_mm) ? &cand_l : &cand_r;
                out->correction_valid = 1U;
                out->dx_err_mm = best->dx_err_mm;
                out->x_corrected_mm = best->x_corrected_mm;
                out->edge_kind = best->edge_kind;
                out->side_used = (best == &cand_l) ? LC_SIDE_LEFT : LC_SIDE_RIGHT;
                out->cell_index = best->cell_index;
                out->rejected_reason = LC_REJECT_NONE;
            } else {
                out->rejected_reason = LC_REJECT_DUAL_CONFLICT;
                out->cell_index = cand_l.cell_index;
            }
        } else if (diff <= cfg->dual_side_tol_mm) {
            float wl = 1.0f / (1.0f + cand_l.abs_lateral_mm);
            float wr = 1.0f / (1.0f + cand_r.abs_lateral_mm);
            float w_sum = wl + wr;
            out->correction_valid = 1U;
            out->dx_err_mm = (wl * cand_l.dx_err_mm + wr * cand_r.dx_err_mm) / w_sum;
            out->x_corrected_mm = (wl * cand_l.x_corrected_mm + wr * cand_r.x_corrected_mm) / w_sum;
            out->edge_kind = (cand_l.edge_kind == cand_r.edge_kind)
                                 ? cand_l.edge_kind
                                 : ((wl >= wr) ? cand_l.edge_kind : cand_r.edge_kind);
            out->side_used = LC_SIDE_BOTH;
            out->cell_index = cand_l.cell_index;
            out->rejected_reason = LC_REJECT_NONE;
        } else if (fabsf(cand_l.abs_lateral_mm - cand_r.abs_lateral_mm) > 0.1f) {
            const LC_SideCandidate *best = (cand_l.abs_lateral_mm < cand_r.abs_lateral_mm) ? &cand_l : &cand_r;
            out->correction_valid = 1U;
            out->dx_err_mm = best->dx_err_mm;
            out->x_corrected_mm = best->x_corrected_mm;
            out->edge_kind = best->edge_kind;
            out->side_used = (best == &cand_l) ? LC_SIDE_LEFT : LC_SIDE_RIGHT;
            out->cell_index = best->cell_index;
            out->rejected_reason = LC_REJECT_NONE;
        } else {
            out->rejected_reason = LC_REJECT_DUAL_CONFLICT;
            out->cell_index = cand_l.cell_index;
        }
    } else if (cand_l.accepted) {
        out->correction_valid = 1U;
        out->dx_err_mm = cand_l.dx_err_mm;
        out->x_corrected_mm = cand_l.x_corrected_mm;
        out->edge_kind = cand_l.edge_kind;
        out->side_used = LC_SIDE_LEFT;
        out->cell_index = cand_l.cell_index;
        out->rejected_reason = LC_REJECT_NONE;
    } else if (cand_r.accepted) {
        out->correction_valid = 1U;
        out->dx_err_mm = cand_r.dx_err_mm;
        out->x_corrected_mm = cand_r.x_corrected_mm;
        out->edge_kind = cand_r.edge_kind;
        out->side_used = LC_SIDE_RIGHT;
        out->cell_index = cand_r.cell_index;
        out->rejected_reason = LC_REJECT_NONE;
    } else {
        out->rejected_reason = ChooseRejection(&cand_l, &cand_r);
        if (cand_l.triggered) out->cell_index = cand_l.cell_index;
        else if (cand_r.triggered) out->cell_index = cand_r.cell_index;
    }

    if (out->correction_valid) {
        st->cumulative_corr_mm += out->dx_err_mm;
        st->last_applied_cell = out->cell_index;
    }
    return 1U;
}

uint8_t LC_StepRawOnOff(LC_State *st,
                        const LC_Config *cfg,
                        uint16_t l_on, uint16_t l_off,
                        uint16_t r_on, uint16_t r_off,
                        float x_enc_mm,
                        float velocity_mm_s,
                        float yaw_deg,
                        uint8_t yaw_valid,
                        float lateral_err_l_mm,
                        float lateral_err_r_mm,
                        LC_StepResult *out)
{
    LC_Input in;
    if (l_on > LC_ADC_MAX || l_off > LC_ADC_MAX ||
        r_on > LC_ADC_MAX || r_off > LC_ADC_MAX) {
        if (out) {
            memset(out, 0, sizeof(*out));
            out->cell_index = -1;
            out->rejected_reason = LC_REJECT_INVALID_INPUT;
        }
        if (st) LC_Reset(st);
        return 0U;
    }
    in.s_left = LC_SubtractAmbient(l_on, l_off);
    in.s_right = LC_SubtractAmbient(r_on, r_off);
    in.x_enc_mm = x_enc_mm;
    in.velocity_mm_s = velocity_mm_s;
    in.yaw_deg = yaw_deg;
    in.yaw_valid = yaw_valid;
    in.lateral_err_l_mm = lateral_err_l_mm;
    in.lateral_err_r_mm = lateral_err_r_mm;
    return LC_Step(st, cfg, &in, out);
}
