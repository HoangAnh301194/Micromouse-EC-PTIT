#ifndef LONGITUDINAL_CAL_CORE_H
#define LONGITUDINAL_CAL_CORE_H

#include <stdint.h>

/* Portable, pure-C three-tier longitudinal calibration module (Stage 2).
 *
 * Implements:
 *   Tier 1: Ambient-light subtraction helper + optional 3-sample median filter
 *           (never high-order low-pass / EMA that distorts edge phase).
 *   Tier 2: Independent L/R hysteresis state machines distinguishing
 *           post-to-no-post (SEEN_POST) vs wall-to-no-wall (SEEN_WALL).
 *   Tier 3: Spatial window gating, yaw/lateral gating, velocity lag
 *           compensation (v * t_delay), dual-side conflict resolution, and
 *           non-disruptive dx_err output for remaining-distance adjustment
 *           (d_rem <- d_rem - dx_err).
 *
 * No hardware, ISR, motor, flash, or UART dependencies.
 */

#define LC_CELL_LENGTH_DEFAULT_MM 180.0f
#define LC_ADC_MAX                4095U

/* Measured chassis longitudinal geometry relative to rear drive wheel axle (x = 0). */
#define LC_AXLE_TO_TAIL_MM        42.0f
#define LC_AXLE_TO_FRONT_MM       63.0f
#define LC_SENSOR_SIDE_AHEAD_MM   57.0f  /* L0 / R0 side sensors ahead of axle */
#define LC_SENSOR_FRONT_AHEAD_MM  41.0f  /* L90 / R90 front sensors ahead of axle */

typedef enum {
    LC_STATE_IDLE = 0,
    LC_STATE_SEEN_POST = 1,
    LC_STATE_SEEN_WALL = 2
} LC_SideState;

typedef enum {
    LC_EDGE_NONE = 0,
    LC_EDGE_POST = 1,
    LC_EDGE_WALL = 2,
    LC_EDGE_WALL_ENTER = 3
} LC_EdgeKind;

typedef enum {
    LC_SIDE_NONE = 0,
    LC_SIDE_LEFT = 1,
    LC_SIDE_RIGHT = 2,
    LC_SIDE_BOTH = 3
} LC_SideMask;

typedef enum {
    LC_REJECT_NONE = 0,
    LC_REJECT_INVALID_CONFIG = 1,
    LC_REJECT_INVALID_INPUT = 2,
    LC_REJECT_NO_EDGE = 3,
    LC_REJECT_YAW_GATE = 4,
    LC_REJECT_LATERAL_GATE = 5,
    LC_REJECT_WINDOW_GATE = 6,
    LC_REJECT_DUAL_CONFLICT = 7,
    LC_REJECT_ALREADY_APPLIED = 8
} LC_RejectReason;

typedef struct {
    uint16_t t_fall;
    uint16_t t_post;
    uint16_t t_wall;
    float x_edge_post_mm;
    float x_edge_wall_mm;
    float x_edge_wall_enter_mm;
    uint8_t enabled;
} LC_SideConfig;

typedef struct {
    float cell_length_mm;
    float w_gate_mm;
    float yaw_max_deg;
    float t_delay_s;
    float dual_side_tol_mm;
    float lateral_gain_cot_alpha;
    float lateral_max_mm;
    uint8_t use_median3;
    uint8_t one_correction_per_cell;
    LC_SideConfig left;
    LC_SideConfig right;
} LC_Config;

typedef struct {
    LC_SideState state;
    uint16_t med_ring[3];
    uint8_t med_count;
    uint8_t med_index;
    uint8_t seen_open;
    uint16_t last_signal;
} LC_SideRuntime;

typedef struct {
    LC_SideRuntime left;
    LC_SideRuntime right;
    float cumulative_corr_mm;
    int32_t last_applied_cell;
    uint8_t initialized;
} LC_State;

typedef struct {
    uint16_t s_left;
    uint16_t s_right;
    float x_enc_mm;
    float velocity_mm_s;
    float yaw_deg;
    uint8_t yaw_valid;
    float lateral_err_l_mm;
    float lateral_err_r_mm;
} LC_Input;

typedef struct {
    uint8_t correction_valid;
    float dx_err_mm;
    float x_corrected_mm;
    float x_est_before_mm;
    LC_EdgeKind edge_kind;
    LC_SideMask side_used;
    LC_RejectReason rejected_reason;
    LC_SideState left_state;
    LC_SideState right_state;
    uint16_t left_signal;
    uint16_t right_signal;
    int32_t cell_index;
} LC_StepResult;

/* Tier 1 helper: ambient light rejection S = max(0, S_on - S_off), clamped to [0, 4095]. */
uint16_t LC_SubtractAmbient(uint16_t s_on, uint16_t s_off);

/* Populate structural defaults (thresholds and landmarks are uncalibrated placeholders). */
void LC_GetDefaultConfig(LC_Config *cfg);

/* Validate configuration bounds and threshold ordering: 0 < t_fall < t_post < t_wall <= 4095. */
uint8_t LC_ConfigValid(const LC_Config *cfg);

/* Reset hysteresis state machines, median buffers, and multi-cell correction accumulator. */
void LC_Reset(LC_State *st);

/* Execute one control-loop sample across Tiers 1-3.
 * Returns 1 when config and inputs are structurally valid (even if no edge fired);
 * returns 0 and resets state on invalid config/input.
 */
uint8_t LC_Step(LC_State *st,
                const LC_Config *cfg,
                const LC_Input *in,
                LC_StepResult *out);

/* Convenience wrapper accepting raw LED_ON / LED_OFF pairs and applying Tier 1 subtraction. */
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
                        LC_StepResult *out);

#endif /* LONGITUDINAL_CAL_CORE_H */
