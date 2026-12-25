#ifndef TURN_ARC_APPROACH_H
#define TURN_ARC_APPROACH_H

#include "longitudinal_cal_core.h"

/* Up to ~2.3 cell pitches (e.g. 360 mm + lead) with braking reserve. */
#define TAA_TRAVEL_LIMIT_MM 420.0f

enum {
    TAA_FEATURE_EITHER = 0,
    TAA_FEATURE_WALL_EXIT = 1,
    TAA_FEATURE_POST = 2
};

typedef enum {
    TAA_RUNNING = 0,
    TAA_START_ARC,
    TAA_NO_EVENT,
    TAA_LATE,
    TAA_LOST_OPEN,
    TAA_YAW,
    TAA_INVALID
} TAA_Status;

typedef struct {
    int8_t side;         /* +1 left L0, -1 right R0, in the approach heading. */
    uint8_t feature;     /* TAA_FEATURE_* */
    float landmark_mm;   /* Expected observation from the start axle, 0 for standard geometry. */
    float lead_mm;       /* Custom distance from the observation to arc start, 0 in standard mode. */
} TAA_Config;

typedef struct {
    float dist_mm;
    float velocity_mm_s;
    float yaw_error_deg;
    uint16_t raw_l0;
    uint16_t raw_r0;
} TAA_Input;

typedef struct {
    TAA_Config cfg;
    LC_Config lc_cfg;
    LC_State lc;
    TAA_Status status;
    LC_EdgeKind event;  /* Accepted LC edge, zero until observed. */
    int8_t side;        /* Accepted event side in the signed config convention. */
    int32_t cell;       /* Zero-based landmark index in standard mode, -1 otherwise. */
    float event_mm;     /* Encoder position at event acceptance. */
    float trigger_mm;   /* Encoder position to start the configured arc. */
    uint8_t open_samples;
    uint8_t last_lc_reject; /* Last LC_RejectReason (sticky for non-NO_EDGE). */
    uint8_t seen_wall;      /* 1 if target side ever saw wall/post state. */
    uint8_t initialized;
} TAA_State;

/* Independent current opening proof: only new IR scans count, closed resets. */
uint8_t TAA_OpenGateStep(uint8_t *samples,uint8_t fresh,uint16_t raw,uint16_t filtered,
                         uint16_t fall,uint16_t off);
uint8_t TAA_ConfigValid(const TAA_Config *cfg);
uint8_t TAA_Start(TAA_State *s, const TAA_Config *cfg);
TAA_Status TAA_Step(TAA_State *s, const TAA_Input *in, uint8_t fresh_ir);

#endif
