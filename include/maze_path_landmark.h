#ifndef MAZE_PATH_LANDMARK_H
#define MAZE_PATH_LANDMARK_H
#include <math.h>
#include "maze_core.h"
#include "longitudinal_cal_core.h"

#define PATH_LC_MAX_YAW_DEG 3.0f
#define PATH_LC_MAX_GYRO_DPS 20.0f
#define PATH_LC_MAX_SPEED_MM_S 600.0f
#define PATH_LC_MAX_RAW_MM 12.0f
#define PATH_LC_MAX_LEG_MM 10.0f
#define PATH_LC_AXIS_OFFSET 16

static inline int PathLC_DX(uint8_t d){return d==1U?1:d==3U?-1:0;}
static inline int PathLC_DY(uint8_t d){return d==0U?1:d==2U?-1:0;}
static inline uint8_t PathLC_Cell(const MazeGrid *g,float x,float y,int *cx,int *cy){
    if(!g || !isfinite(x) || !isfinite(y))return 0U;
    *cx=(int)floorf((x+90.0f)/180.0f);
    *cy=(int)floorf((y+90.0f)/180.0f);
    return *cx>=0 && *cy>=0 && *cx<g->size && *cy<g->size;
}
static inline float PathLC_Progress(uint8_t d,float x,float y){
    return (float)PathLC_DX(d)*x+(float)PathLC_DY(d)*y+90.0f+PATH_LC_AXIS_OFFSET*180.0f;
}
static inline uint8_t PathLC_Wall(const MazeGrid *g,int x,int y,uint8_t side,uint8_t wall){
    if(x<0||y<0||x>=g->size||y>=g->size)return 0U;
    unsigned bit=1U<<side;
    return (g->known[y][x]&bit) && (!!(g->walls[y][x]&bit)==!!wall);
}
/* The calibrated side sensor is ahead of the axle, so the edge between
 * current and next cell's side wall appears before the axle crosses that cell.
 * Refuse unknown edges, contradictory geometry and standalone posts. */
static inline uint8_t PathLC_MappedEdge(const MazeGrid *g,uint8_t d,float x,float y,
                                      int32_t cell,LC_EdgeKind edge,LC_SideMask sides){
    int cx,cy;
    if(d>3U || !PathLC_Cell(g,x,y,&cx,&cy) ||
       cell!=PATH_LC_AXIS_OFFSET+cx*PathLC_DX(d)+cy*PathLC_DY(d) ||
       (edge!=LC_EDGE_WALL && edge!=LC_EDGE_WALL_ENTER) ||
       sides==LC_SIDE_NONE || sides>LC_SIDE_BOTH)return 0U;
    int nx=cx+PathLC_DX(d),ny=cy+PathLC_DY(d);
    if(!Maze_CanMove(g,(uint8_t)cx,(uint8_t)cy,d,MAZE_FLOOD_VERIFIED))return 0U;
    uint8_t before=edge==LC_EDGE_WALL,after=!before;
    if((sides&LC_SIDE_LEFT) &&
       (!PathLC_Wall(g,cx,cy,(d+3U)&3U,before)||!PathLC_Wall(g,nx,ny,(d+3U)&3U,after)))return 0U;
    if((sides&LC_SIDE_RIGHT) &&
       (!PathLC_Wall(g,cx,cy,(d+1U)&3U,before)||!PathLC_Wall(g,nx,ny,(d+1U)&3U,after)))return 0U;
    return 1U;
}
static inline uint8_t PathLC_PoseGate(float yaw,float gyro,float v){
    return isfinite(yaw)&&isfinite(gyro)&&isfinite(v)&&fabsf(yaw)<=PATH_LC_MAX_YAW_DEG&&
           fabsf(gyro)<=PATH_LC_MAX_GYRO_DPS&&v>=80.0f&&v<=PATH_LC_MAX_SPEED_MM_S;
}
/* Convert a resolved longitudinal landmark/pose residual into the length
 * of a straight pre/post-run. Do not move the reference curve itself.
 * Nominal endpoint remains fixed; only a bounded correction is permitted. */
static inline float PathLC_RunLength(float nominal,float traveled,float remaining){
    if(!isfinite(nominal)||!isfinite(traveled)||!isfinite(remaining)||
       nominal<0.0f||traveled<0.0f)return nominal;
    float lo=fmaxf(0.5f,nominal-6.0f),hi=nominal+6.0f;
    if(hi<lo)return nominal;
    return fmaxf(lo,fminf(hi,traveled+remaining));
}
/* Type6-style half correction; field Wall Enter is not yet validated, only
 * log it. No silent clipping of an implausible landmark into a valid one. */
static inline float PathLC_Delta(const LC_StepResult *r,uint8_t map_ok,float used){
    if(!r || !r->correction_valid || !map_ok || r->edge_kind!=LC_EDGE_WALL ||
       !isfinite(r->dx_err_mm)||!isfinite(used)||used<0.0f||
       fabsf(r->dx_err_mm)>PATH_LC_MAX_RAW_MM)return 0.0f;
    float d=0.5f*r->dx_err_mm;
    return used+fabsf(d)<=PATH_LC_MAX_LEG_MM?d:0.0f;
}
/* A side wall observed by the forward-mounted side sensor. Require a
 * continuous verified wall if the sensor sits within 20 mm of a cell seam. */
static inline uint8_t PathLC_SideWallAt(const MazeGrid *g,uint8_t d,float x,float y,uint8_t side){
    float sx=x+LC_SENSOR_SIDE_AHEAD_MM*PathLC_DX(d);
    float sy=y+LC_SENSOR_SIDE_AHEAD_MM*PathLC_DY(d);
    int cx,cy;
    if(d>3U || !PathLC_Cell(g,sx,sy,&cx,&cy) || !PathLC_Wall(g,cx,cy,side,1U))return 0U;
    float along=(sx-cx*180.0f)*PathLC_DX(d)+(sy-cy*180.0f)*PathLC_DY(d);
    if(along>70.0f)return PathLC_Wall(g,cx+PathLC_DX(d),cy+PathLC_DY(d),side,1U);
    if(along<-70.0f)return PathLC_Wall(g,cx-PathLC_DX(d),cy-PathLC_DY(d),side,1U);
    return 1U;
}
typedef struct {uint32_t scan;uint8_t target,open,closed;} PathIR_Link;
static inline void PathIR_Reset(PathIR_Link *s){s->scan=0;s->target=255U;s->open=0;s->closed=0;}
static inline void PathIR_Sample(PathIR_Link *s,uint8_t target,uint32_t scan,uint8_t aligned,
                                  uint16_t a0,uint16_t a45,uint16_t off0,uint16_t off45,
                                  uint16_t on0,uint16_t on45){
    if(s->target!=target){PathIR_Reset(s);s->target=target;}
    if(s->scan==scan)return;
    s->scan=scan;
    if(!aligned){s->open=s->closed=0U;return;}
    s->open=(a0<off0 && a45<off45)?(s->open<3U?s->open+1U:3U):0U;
    s->closed=(a0>=on0 && a45>=on45)?(s->closed<3U?s->closed+1U:3U):0U;
}
#endif
