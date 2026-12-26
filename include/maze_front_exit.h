#ifndef MAZE_FRONT_EXIT_H
#define MAZE_FRONT_EXIT_H
#include "maze_path_landmark.h"
#include "front_distance_core.h"
/* One-point front calibration: use only bounded, mutually consistent
 * innovations against a verified cardinal wall, never a collision override.
 * Axle at cell center: wall inner face 84 mm, front sensor 41 mm ahead. */
#define FRONT_EXIT_REF_MM (84.0f-LC_SENSOR_FRONT_AHEAD_MM)
#define FRONT_EXIT_MAX_DELTA_MM 3.0f
#define FRONT_EXIT_MAX_INNOV_MM 12.0f
#define FRONT_EXIT_MAX_RANGE_MM 160.0f
typedef struct {uint32_t scan;float innovation,expected,measured;int16_t wall;uint8_t count,used,reason;} FrontExitState;
static inline void FrontExit_Reset(FrontExitState *s){*s=(FrontExitState){0};s->wall=-1;}
static inline uint8_t FrontExit_Wall(const MazeGrid *g,uint8_t d,float x,float y,float *range,int16_t *id){
    int cx,cy;if(d>3U||!PathLC_Cell(g,x,y,&cx,&cy))return 0U;
    float fx=PathLC_DX(d),fy=PathLC_DY(d);
    if(fabsf((x-cx*180.0f)*fy-(y-cy*180.0f)*fx)>10.0f)return 0U;
    for(unsigned n=0;n<3U;n++){
        if(cx<0||cy<0||cx>=g->size||cy>=g->size)return 0U;
        float r=(cx*180.0f-x)*fx+(cy*180.0f-y)*fy+84.0f-LC_SENSOR_FRONT_AHEAD_MM;
        if(r>FRONT_EXIT_MAX_RANGE_MM)return 0U;
        if(PathLC_Wall(g,cx,cy,d,1U)){
            if(r<45.0f)return 0U;
            *range=r;*id=(int16_t)((cy*16+cx)*4+d);return 1U;
        }
        if(!Maze_CanMove(g,(uint8_t)cx,(uint8_t)cy,d,MAZE_FLOOD_VERIFIED))return 0U;
        cx+=(int)fx;cy+=(int)fy;
    }return 0U;
}
static inline float FrontExit_Range(uint16_t a,uint16_t open,uint16_t ref){
    if(ref<=open+100U||a<=open+40U||a>=3900U)return -1.0f;
    float q=(float)(a-open)/(float)(ref-open);
    if(q<0.07f||q>1.2f)return -1.0f;
    return FRONT_EXIT_REF_MM/sqrtf(q);
}
/* Reasons: 1 pose gate, 2 no mapped wall, 3 optical quality, 4 innovation,
 * 5 debounce, 6 accepted candidate. Only shorten in this first release. */
static inline float FrontExit_Sample(FrontExitState *s,const MazeGrid *g,uint8_t d,
    float x,float y,float he,float gz,float v,uint32_t scan,uint16_t fl,uint16_t fr,
    uint16_t ol,uint16_t or_,uint16_t rl,uint16_t rr,float *expected,float *measured,const FrontDistanceLut *lut){
    if(s->used||s->scan==scan)return 0.0f;
    s->scan=scan;s->expected=s->measured=*expected=*measured=0.0f;
    int16_t wall=-1;float innovation=0.0f;
    if(!PathLC_PoseGate(he,gz,v)){s->reason=1;goto reject;}
    if(!FrontExit_Wall(g,d,x,y,expected,&wall)){s->reason=2;goto reject;}
    s->expected=*expected;
    float l=lut?FD_Range(lut,0,fl):FrontExit_Range(fl,ol,rl),r=lut?FD_Range(lut,1,fr):FrontExit_Range(fr,or_,rr);
    if(l<0||r<0||fabsf(l-r)>6.0f){s->reason=3;goto reject;}
    *measured=0.5f*(l+r);s->measured=*measured;innovation=*expected-*measured;
    if(innovation<2.0f||innovation>FRONT_EXIT_MAX_INNOV_MM){s->reason=4;goto reject;}
    if(s->wall!=wall||fabsf(innovation-s->innovation)>3.0f)s->count=0;
    s->wall=wall;s->innovation=innovation;
    if(s->count<3U)s->count++;
    if(s->count<3U){s->reason=5;return 0.0f;}
    s->reason=6;return fminf(FRONT_EXIT_MAX_DELTA_MM,0.5f*innovation);
reject:
    s->count=0;s->wall=-1;s->innovation=innovation;return 0.0f;
}
static inline float FrontExit_Shorten(float nominal,float current,float delta){
    return fmaxf(0.0f,fminf(delta,current-fmaxf(0.5f,nominal-6.0f)));
}
#endif
