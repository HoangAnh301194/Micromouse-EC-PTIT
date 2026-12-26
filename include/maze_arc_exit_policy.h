#ifndef MAZE_ARC_EXIT_POLICY_H
#define MAZE_ARC_EXIT_POLICY_H
#include <math.h>
#include "turn_arc_core.h"
/* The strict 1.5 deg / 45 dps endpoint remains a diagnostic. Grid SS90
 * may hand off a small terminal rate transient to the straight loop.
 * Keep a separate gross yaw/rate and position envelope. */
typedef enum { MAZE_ARC_EXIT_POSITION=0, MAZE_ARC_EXIT_YAW=1,
               MAZE_ARC_EXIT_INVALID=2, MAZE_ARC_EXIT_NOMINAL=3,
               MAZE_ARC_EXIT_TRANSIENT=4 } MazeArcExitPolicy;
static inline MazeArcExitPolicy MazeArcExit_Check(const TurnArc_State *s,
    const TurnArc_Config *c,float yaw_err,float gyro,float forward,float out_raw,
    float out_effective,float center_tol){
    if(!s || !c || !s->done || s->timed_out || !isfinite(yaw_err) || !isfinite(gyro))
        return MAZE_ARC_EXIT_INVALID;
    if(!isfinite(forward) || !isfinite(out_raw) || !isfinite(out_effective) ||
       fabsf(forward-ONEBOX_CELL_MM)>center_tol || out_raw<=0.0f ||
       out_raw>TURN_ARC_OUT_MAX_MM || out_effective<=0.0f || out_effective>=ONEBOX_CELL_MM-20.0f)
        return MAZE_ARC_EXIT_POSITION;
    if(fabsf(yaw_err)>5.0f || fabsf(gyro)>90.0f) return MAZE_ARC_EXIT_YAW;
    if(!c->measured_brake || s->exit_reason==TURN_ARC_EXIT_YAW_GZ)
        return MAZE_ARC_EXIT_NOMINAL;
    if(s->exit_reason==TURN_ARC_EXIT_DISTANCE) return MAZE_ARC_EXIT_TRANSIENT;
    return MAZE_ARC_EXIT_INVALID;
}
#endif