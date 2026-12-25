#ifndef TURN_ARC_TIMED_CORE_H
#define TURN_ARC_TIMED_CORE_H
#include "turn_arc_core.h"

/* Experimental normalized time law. No heap or trajectory buffer.
 * Existing measured ENTRY/EXIT guards and inverse-dynamics loop stay in use. */
typedef struct {
    float duration_s, peak_dps, turn_s;
    uint8_t running;
} TurnArc_Timed;
/* Offline fitted, experimental, 180-mm-cell presets for Mode 7 only. */
void TurnArc_GetTimedPreset(uint8_t kind,int8_t dir,TurnArc_Config *out);
uint8_t TurnArc_TimedStart(TurnArc_Timed *t,const TurnArc_Config *c);
uint8_t TurnArc_TimedStep(TurnArc_Timed *t,TurnArc_State *s,const TurnArc_Config *c,
                          float dist_mm,float yaw_deg,float gz_dps,float dt_s);
uint8_t TurnArc_TimedModel(const TurnArc_Config *c,TurnArc_IdealPose *pose);
#endif
