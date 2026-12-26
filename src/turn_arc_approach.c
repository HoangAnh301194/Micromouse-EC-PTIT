#include "turn_arc_approach.h"

#include <math.h>
#include <string.h>

#define TAA_STANDARD_START_FROM_CENTER_MM 105.0f
#define TAA_STANDARD_SEARCH_LIMIT_MM     280.0f
#define TAA_LANDMARK_WINDOW_MM            15.0f
#define TAA_MIN_LEAD_MM                    0.0f
#define TAA_MIN_ARM_DISTANCE_MM            3.0f
#define TAA_START_OVERRUN_MM               2.0f
#define TAA_YAW_MAX_DEG                    5.0f
#define TAA_OPEN_SAMPLES                   3U

uint8_t TAA_OpenGateStep(uint8_t *samples,uint8_t fresh,uint16_t raw,uint16_t filtered,
                         uint16_t fall,uint16_t off)
{
    if(!samples)return 0U;
    const uint16_t limit=off>fall?off:fall;
    if(!fall || raw>=limit || filtered>=limit)*samples=0U;
    else if(fresh && *samples<TAA_OPEN_SAMPLES)++*samples;
    return *samples>=TAA_OPEN_SAMPLES;
}

uint8_t TAA_ConfigValid(const TAA_Config *cfg)
{
    if (!cfg || (cfg->side != 1 && cfg->side != -1) ||
        cfg->feature > TAA_FEATURE_POST || !isfinite(cfg->landmark_mm) ||
        !isfinite(cfg->lead_mm)) {
        return 0U;
    }
    if (cfg->landmark_mm == 0.0f) return cfg->lead_mm == 0.0f;
    return cfg->landmark_mm > 0.0f && cfg->lead_mm >= TAA_MIN_LEAD_MM &&
           cfg->landmark_mm + cfg->lead_mm <= TAA_TRAVEL_LIMIT_MM;
}

uint8_t TAA_Start(TAA_State *s, const TAA_Config *cfg)
{
    if (!s) return 0U;
    memset(s, 0, sizeof(*s));
    s->cell = -1;
    if (!TAA_ConfigValid(cfg)) return 0U;

    s->cfg = *cfg;
    LC_GetDefaultConfig(&s->lc_cfg);
    s->lc_cfg.w_gate_mm = TAA_LANDMARK_WINDOW_MM;
    s->lc_cfg.yaw_max_deg = TAA_YAW_MAX_DEG;
    s->lc_cfg.use_median3 = 1U;
    s->lc_cfg.one_correction_per_cell = 0U;
    s->lc_cfg.left.enabled = cfg->side > 0;
    s->lc_cfg.right.enabled = cfg->side < 0;
    LC_Reset(&s->lc);
    /* Even the first marker requires at least two high samples. */
    s->lc.left.med_count = 2U;
    s->lc.right.med_count = 2U;
    s->initialized = 1U;
    return 1U;
}

static uint8_t matches_feature(uint8_t feature, LC_EdgeKind observed)
{
    if (observed == LC_EDGE_WALL) return feature != TAA_FEATURE_POST;
    if (observed == LC_EDGE_POST) return feature != TAA_FEATURE_WALL_EXIT;
    return 0U;
}

static float configured_lc_landmark(const TAA_State *s, const LC_SideConfig *side)
{
    if (s->cfg.feature == TAA_FEATURE_POST) return side->x_edge_post_mm;
    if (s->cfg.feature == TAA_FEATURE_WALL_EXIT) return side->x_edge_wall_mm;
    return 0.5f * (side->x_edge_wall_mm + side->x_edge_post_mm);
}

static uint8_t find_feature(TAA_State *s, const TAA_Input *in, const LC_SideConfig *side)
{
    float landmark_mm = s->cfg.landmark_mm;
    float pitch_mm = s->lc_cfg.cell_length_mm;
    LC_Input sample = {0};
    LC_StepResult feature;
    sample.s_left = in->raw_l0;
    sample.s_right = in->raw_r0;
    /* LC's origin is half a cell before the start axle. For a measured test
     * course, place the supplied landmark at the equivalent LC phase. */
    sample.x_enc_mm = in->dist_mm + 0.5f * pitch_mm;
    if (landmark_mm > 0.0f) {
        sample.x_enc_mm = in->dist_mm - landmark_mm + configured_lc_landmark(s, side);
    }
    sample.velocity_mm_s = in->velocity_mm_s;
    sample.yaw_deg = in->yaw_error_deg;
    sample.yaw_valid = 1U;
    /* Evaluate each candidate against the uncorrected approach odometry. An
     * ignored edge (including wall entry) must not move the next candidate. */
    s->lc.cumulative_corr_mm = 0.0f;
    if (!LC_Step(&s->lc, &s->lc_cfg, &sample, &feature)) return 0U;
    const LC_SideRuntime *rt = (s->cfg.side > 0) ? &s->lc.left : &s->lc.right;
    if (rt->state != LC_STATE_IDLE) s->seen_wall = 1U;
    if (!feature.correction_valid || !matches_feature(s->cfg.feature, feature.edge_kind)) {
        if (!feature.correction_valid && feature.rejected_reason != LC_REJECT_NONE) {
            if (feature.rejected_reason != LC_REJECT_NO_EDGE || s->last_lc_reject == 0U) {
                s->last_lc_reject = (uint8_t)feature.rejected_reason;
            }
        }
        return 1U;
    }

    if (landmark_mm > 0.0f) {
        if (fabsf(in->dist_mm - landmark_mm) >= TAA_LANDMARK_WINDOW_MM) return 1U;
        s->trigger_mm = in->dist_mm + s->cfg.lead_mm;
    } else {
        if (feature.cell_index < 0 || feature.cell_index > 1) return 1U;
        s->cell = feature.cell_index;
        s->trigger_mm = TAA_STANDARD_START_FROM_CENTER_MM +
                        (float)feature.cell_index * pitch_mm - feature.dx_err_mm;
    }
    s->event = feature.edge_kind;
    s->side = s->cfg.side;
    s->event_mm = in->dist_mm;
    return 1U;
}

TAA_Status TAA_Step(TAA_State *s, const TAA_Input *in, uint8_t fresh_ir)
{
    if (!s || !s->initialized) return TAA_INVALID;
    if (s->status != TAA_RUNNING) return s->status;
    if (!in || !isfinite(in->dist_mm) || !isfinite(in->velocity_mm_s) ||
        !isfinite(in->yaw_error_deg) || in->dist_mm < -2.0f ||
        (fresh_ir && (in->raw_l0 > LC_ADC_MAX || in->raw_r0 > LC_ADC_MAX))) {
        return s->status = TAA_INVALID;
    }
    if (fabsf(in->yaw_error_deg) > TAA_YAW_MAX_DEG) return s->status = TAA_YAW;

    const LC_SideConfig *side = (s->cfg.side > 0) ? &s->lc_cfg.left : &s->lc_cfg.right;
    if (s->event == LC_EDGE_NONE) {
        float search_end_mm = (s->cfg.landmark_mm > 0.0f)
                            ? s->cfg.landmark_mm + TAA_LANDMARK_WINDOW_MM
                            : TAA_STANDARD_SEARCH_LIMIT_MM;
        if (in->dist_mm >= search_end_mm || in->dist_mm >= TAA_TRAVEL_LIMIT_MM) {
            return s->status = TAA_NO_EVENT;
        }
        if (!fresh_ir) return TAA_RUNNING;
        if (!find_feature(s, in, side)) return s->status = TAA_INVALID;
        if (s->event == LC_EDGE_NONE) return TAA_RUNNING;
        if (s->trigger_mm > TAA_TRAVEL_LIMIT_MM ||
            s->trigger_mm - in->dist_mm < TAA_MIN_ARM_DISTANCE_MM) {
            return s->status = TAA_LATE;
        }
    }

    if (in->dist_mm > TAA_TRAVEL_LIMIT_MM ||
        in->dist_mm - s->trigger_mm > TAA_START_OVERRUN_MM) {
        return s->status = TAA_LATE;
    }
    if (fresh_ir) {
        uint16_t signal = (s->cfg.side > 0) ? in->raw_l0 : in->raw_r0;
        if (signal < side->t_fall) {
            if (s->open_samples < TAA_OPEN_SAMPLES) ++s->open_samples;
        } else {
            if (signal > side->t_wall) return s->status = TAA_LOST_OPEN;
            s->open_samples = 0U;
        }
        if (in->dist_mm >= s->trigger_mm) {
            return s->status = (s->open_samples == TAA_OPEN_SAMPLES)
                             ? TAA_START_ARC : TAA_LOST_OPEN;
        }
    }
    return TAA_RUNNING;
}
