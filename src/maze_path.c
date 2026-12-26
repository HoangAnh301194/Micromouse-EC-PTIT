#include "maze_path.h"
#include "encoder_onebox_core.h"
#if defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
#include "turn_arc_timed_core.h"
#endif

#include <math.h>

#define DEG_RAD 0.01745329252f
#define WALL_HALF_MM 6.0f
#define PLAN_MARGIN_MM 5.0f
#define MAX_DIAGONAL_STRAIGHT_MM (3.0f * ONEBOX_CELL_MM * 1.41421356f)
#define SAMPLE_MM 2.0f
#define ARC_SAMPLES 184U
#define MAX_ARCS 3U

static const float vx[8]={0.0f,0.70710678f,1.0f,0.70710678f,0.0f,-0.70710678f,-1.0f,-0.70710678f};
static const float vy[8]={1.0f,0.70710678f,0.0f,-0.70710678f,-1.0f,-0.70710678f,0.0f,0.70710678f};

typedef struct { float forward, left, angle; } ArcPoint;
typedef struct { ArcPoint points[ARC_SAMPLES]; float length, speed; uint8_t count; } ArcModel;
static ArcModel models[TURN_ARC_KIND_COUNT];

typedef struct {
    float x,y,fx,fy,half_length,half_width,hx,hy;
} Footprint;

static uint8_t overlaps(const Footprint *p,float x,float y,float hx,float hy){
    float dx=x-p->x,dy=y-p->y,ax=fabsf(p->fx),ay=fabsf(p->fy);
    return fabsf(dx)<p->hx+hx && fabsf(dy)<p->hy+hy &&
           fabsf(dx*p->fx+dy*p->fy)<p->half_length+hx*ax+hy*ay &&
           fabsf(dx*p->fy-dy*p->fx)<p->half_width+hx*ay+hy*ax;
}

uint8_t MazePath_ClearPose(const MazeGrid *grid,float x,float y,float heading_deg,float margin_mm){
    if(!grid || grid->size<2U || grid->size>MAZE_MAX_SIZE || !isfinite(x) ||
       !isfinite(y) || !isfinite(heading_deg) || !isfinite(margin_mm) || margin_mm<0.0f)return 0U;
    float fx=sinf(heading_deg*DEG_RAD),fy=cosf(heading_deg*DEG_RAD);
    float length=52.5f+margin_mm,width=42.5f+margin_mm;
    Footprint p={x+10.5f*fx,y+10.5f*fy,fx,fy,length,width,
                 length*fabsf(fx)+width*fabsf(fy),length*fabsf(fy)+width*fabsf(fx)};
    float pitch=ONEBOX_CELL_MM,half=0.5f*pitch;
    float edge=half-WALL_HALF_MM;
    if(p.x-p.hx<-edge || p.y-p.hy<-edge ||
       p.x+p.hx>(grid->size-1U)*pitch+edge || p.y+p.hy>(grid->size-1U)*pitch+edge)return 0U;
    int min_x=(int)floorf((p.x-p.hx+half-WALL_HALF_MM)/pitch);
    int max_x=(int)floorf((p.x+p.hx+half+WALL_HALF_MM)/pitch);
    int min_y=(int)floorf((p.y-p.hy+half-WALL_HALF_MM)/pitch);
    int max_y=(int)floorf((p.y+p.hy+half+WALL_HALF_MM)/pitch);
    if(min_x<0)min_x=0;
    if(min_y<0)min_y=0;
    if(max_x>=grid->size)max_x=grid->size-1;
    if(max_y>=grid->size)max_y=grid->size-1;
    for(int j=min_y;j<=max_y;j++){
        for(int i=min_x;i<=max_x;i++){
            float cx=i*pitch,cy=j*pitch;
            if(overlaps(&p,cx-half,cy-half,WALL_HALF_MM,WALL_HALF_MM))return 0U;
            /* Treat unmeasured edges as solid. North/east duplicates are
             * unnecessary because the persisted map stores reciprocal edges. */
            uint8_t open=grid->known[j][i]&~grid->walls[j][i];
            if(!(open&WALL_W) && overlaps(&p,cx-half,cy,WALL_HALF_MM,half))return 0U;
            if(!(open&WALL_S) && overlaps(&p,cx,cy-half,half,WALL_HALF_MM))return 0U;
        }
    }
    return 1U;
}

static uint8_t model_arc(uint8_t kind,float speed,ArcModel *model){
    TurnArc_Config cfg;
#if defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
    TurnArc_Timed t;
    TurnArc_GetTimedPreset(kind,1,&cfg);
    (void)speed;
    if(!TurnArc_TimedStart(&t,&cfg)){model->count=0U;return 0U;}
#else
    TurnArc_GetPathPreset(kind,1,&cfg);
    if(speed>0.0f)cfg.speed_mm_s=speed;
#endif
    TurnArc_State arc;
    TurnArc_Start(&arc,&cfg,0.0f);
    TurnArc_IdealPose p={0};
    model->count=0U;
    model->speed=cfg.speed_mm_s;
    model->points[model->count++]=(ArcPoint){0.0f,0.0f,0.0f};
    const float sample_mm=(kind==TURN_ARC_SS180)?2.5f:SAMPLE_MM;
    float next_sample=sample_mm;
    const float dt=cfg.measured_brake?TURN_ARC_DT_S:0.002f;
    for(unsigned i=0;i<5000U;i++){
#if defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
        if(!TurnArc_TimedStep(&t,&arc,&cfg,p.s_mm,p.yaw_deg,p.gz_dps,dt))break;
        if(arc.timed_out)break;
        if(!arc.done){
            float dyaw=arc.w_cmd_dps*dt;
            float ds=arc.v_ref_mm_s*dt;
            float heading=(p.yaw_deg+0.5f*dyaw)*(3.14159265358979323846f/180.0f);
            p.forward_mm+=ds*cosf(heading);p.left_mm+=ds*sinf(heading);
            p.s_mm+=ds;p.yaw_deg+=dyaw;p.gz_dps=arc.w_cmd_dps;
        }
#else
        if(!TurnArc_IdealStep(&arc,&cfg,&p,dt))break;
#endif
        if(arc.done){
            if(!TurnArc_ExitSettled(&arc,&cfg))break;
            model->points[model->count++]=(ArcPoint){p.forward_mm,p.left_mm,p.yaw_deg};
            model->length=p.s_mm;
            return 1U;
        }
        if(p.s_mm>=next_sample){
            if(model->count>=ARC_SAMPLES-1U)break;
            model->points[model->count++]=(ArcPoint){p.forward_mm,p.left_mm,p.yaw_deg};
            next_sample+=sample_mm;
        }
    }
    model->count=0U;
    return 0U;
}

static void arc_point(float x,float y,uint8_t heading,int8_t turn,ArcPoint point,float *out_x,float *out_y){
    *out_x=x+vx[heading]*point.forward-turn*vy[heading]*point.left;
    *out_y=y+vy[heading]*point.forward+turn*vx[heading]*point.left;
}

typedef struct { uint8_t h[MAX_ARCS+1U],kind[MAX_ARCS]; int8_t turn[MAX_ARCS]; uint8_t arcs; } Pattern;
typedef struct {
    const MazeGrid *grid;
    float x,y,goal_x,goal_y,max_distance,speed,best;
    MazePath *out;
} Search;

static uint8_t trace(const Search *search,const Pattern *p,const float *straight,MazePath *plan){
    plan->count=0U;
    /* A DD90 can join two diagonal straights before the next cardinal stop. */
    float diagonal_mm=0.0f;
    for(uint8_t i=0;i<=p->arcs;i++){
        if(p->h[i]&1U)diagonal_mm+=straight[i];
    }
    if(diagonal_mm>MAX_DIAGONAL_STRAIGHT_MM)return 0U;

    float x=search->x,y=search->y;
    for(uint8_t i=0;i<=p->arcs;i++){
        uint8_t h=p->h[i];
        float nx=x+straight[i]*vx[h],ny=y+straight[i]*vy[h];
        for(float s=0.0f;s<straight[i];s+=SAMPLE_MM){
            if(!MazePath_ClearPose(search->grid,x+s*vx[h],y+s*vy[h],h*45.0f,PLAN_MARGIN_MM))return 0U;
        }
        if(!MazePath_ClearPose(search->grid,nx,ny,h*45.0f,PLAN_MARGIN_MM))return 0U;
        float speed=0.0f;
        if(i<p->arcs)speed=models[p->kind[i]].speed;
        if(i>0U && models[p->kind[i-1U]].speed>speed)speed=models[p->kind[i-1U]].speed;
        if(i>0U && (i<p->arcs || straight[i]>=120.0f)){
            float diag_top=fminf(search->speed,560.0f);
            if(diag_top>speed)speed=diag_top;
        }
        plan->legs[plan->count++]=(MazePathLeg){nx,ny,straight[i],speed,h,MAZE_PATH_STRAIGHT,0};
        x=nx;y=ny;
        if(i==p->arcs)break;
        const ArcModel *model=&models[p->kind[i]];
        for(uint8_t j=1U;j<model->count;j++){
            ArcPoint point=model->points[j];
            arc_point(x,y,h,p->turn[i],point,&nx,&ny);
            if(!MazePath_ClearPose(search->grid,nx,ny,h*45.0f-p->turn[i]*point.angle,PLAN_MARGIN_MM))return 0U;
        }
        plan->legs[plan->count++]=(MazePathLeg){nx,ny,model->length,model->speed,h,p->kind[i],p->turn[i]};
        x=nx;y=ny;
    }
    return 1U;
}

static void fit(Search *search,const Pattern *p){
    float rx=search->goal_x-search->x,ry=search->goal_y-search->y;
    float arc_distance=0.0f;
    float min_length[MAX_ARCS+1U];
    for(uint8_t i=0;i<p->arcs;i++){
        const ArcModel *model=&models[p->kind[i]];
        if(!model->count || model->speed>search->speed)return;
        float x,y;
        arc_point(0.0f,0.0f,p->h[i],p->turn[i],model->points[model->count-1U],&x,&y);
        rx-=x;ry-=y;arc_distance+=model->length;
    }
    for(uint8_t i=0;i<=p->arcs;i++)min_length[i]=5.0f;
#if defined(USE_MPROF_CONTROLLER)
    /* Measured arcs can leave at low translational speed. Reserve enough
     * straight to reach the next arc entry from rest, including brake reserve. */
    for(uint8_t i=0;i<p->arcs;i++){
        float v=models[p->kind[i]].speed;
        float a=i==0U?1800.0f:2000.0f;
        min_length[i]=20.0f+v*v/(2.0f*a);
    }
#endif
    /* Parallel U-turn lanes leave one free straight distance. The arc model
     * already matches one cell of lateral displacement. */
    if(p->arcs==1U){
        uint8_t h=p->h[0];
        if(fabsf(rx*vy[h]-ry*vx[h])>0.8f)return;
        float along=rx*vx[h]+ry*vy[h];
        for(float lead=45.0f+fmaxf(along,0.0f);lead<=search->max_distance;lead+=22.5f){
            float lens[2]={lead,lead-along};
            float cost=arc_distance+lens[0]+lens[1];
            if(cost>=search->best || cost>search->max_distance)break;
            MazePath candidate={0};
            if(trace(search,p,lens,&candidate)){*search->out=candidate;search->best=cost;break;}
        }
        return;
    }
    /* Solve two independent straight directions exactly. Search the free
     * lengths more finely when a diagonal-to-diagonal arc sweeps a post. */
    uint8_t a=0U,b=0U,free_index[2],free_count=0U;
    float det=0.0f;
    for(uint8_t i=0U;i<p->arcs;i++)for(uint8_t j=i+1U;j<=p->arcs;j++){
        float d=vx[p->h[i]]*vy[p->h[j]]-vy[p->h[i]]*vx[p->h[j]];
        if(fabsf(d)>fabsf(det)){det=d;a=i;b=j;}
    }
    if(fabsf(det)<0.5f)return;
    for(uint8_t i=0;i<=p->arcs;i++)if(i!=a && i!=b)free_index[free_count++]=i;
    uint8_t ha=p->h[a],hb=p->h[b];
    float spacing=p->arcs==3U?36.0f:24.0f;
    unsigned samples=p->arcs==3U?6U:(unsigned)fmaxf(12.0f,(search->max_distance-min_length[free_index[0]])/spacing);
    for(unsigned i=0;i<=samples;i++)for(unsigned j=0;j<=(free_count==2U?samples:0U);j++){
        uint8_t u=free_index[0];
        float lens[MAX_ARCS+1U]={0.0f};
        lens[u]=min_length[u]+i*spacing;
        float x=rx-lens[u]*vx[p->h[u]],y=ry-lens[u]*vy[p->h[u]];
        if(free_count==2U){
            uint8_t v=free_index[1];
            lens[v]=min_length[v]+j*spacing;
            x-=lens[v]*vx[p->h[v]];y-=lens[v]*vy[p->h[v]];
        }
        lens[a]=(x*vy[hb]-y*vx[hb])/det;
        lens[b]=(vx[ha]*y-vy[ha]*x)/det;
        if(lens[a]<min_length[a] || lens[b]<min_length[b])continue;
        float cost=arc_distance;
        for(uint8_t n=0;n<=p->arcs;n++)cost+=lens[n];
        if(cost>=search->best || cost>search->max_distance)continue;
        MazePath candidate={0};
        if(trace(search,p,lens,&candidate)){*search->out=candidate;search->best=cost;}
    }
}

/* Follow the verified cardinal turn sequence when a U-turn is adjacent
 * to a 90. Reuse the same swept footprint and length checks as all paths. */
#if defined(USE_MPROF_CONTROLLER) && !defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
static void fit_ortho_chain(Search *search,const uint8_t *route,uint8_t count){
    uint8_t h[6],n=0U; int8_t t[5];
    h[0]=(uint8_t)(route[0]*2U);
    for(uint8_t i=1U;i<count;i++){
        if(route[i]==route[i-1U])continue;
        uint8_t next=(uint8_t)(route[i]*2U),delta=(next+8U-h[n])&7U;
        if(n>=5U || (delta!=2U && delta!=6U))return;
        t[n]=(delta==2U)?-1:1;h[++n]=next;
    }
    if(n<3U || n>5U)return;
    for(uint8_t u=0U;u+1U<n;u++){
        if(t[u]!=t[u+1U])continue;
        Pattern p={0};p.h[0]=h[0];
        for(uint8_t i=0U;i<n;){
            if(p.arcs>=MAX_ARCS)break;
            uint8_t k=p.arcs++;
            p.turn[k]=t[i];p.kind[k]=(i==u)?TURN_ARC_SS180:TURN_ARC_SS90F;
            i+=(i==u)?2U:1U;p.h[k+1U]=h[i];
            if(i==n && p.arcs>=2U)fit(search,&p);
        }
    }
}
#endif
static void route_patterns(Search *search,uint8_t from,uint8_t to,uint8_t allow_3arc,uint8_t ortho_only){
    if(((to+8U-from)&7U)==4U){
        for(int8_t sign=-1;sign<=1;sign+=2){
            Pattern p={{from,to},{TURN_ARC_SS180},{sign},1U};
            fit(search,&p);
        }
    }
    if(ortho_only)return;
    for(uint8_t d=1U;d<8U;d+=2U){
        uint8_t entry=(uint8_t)((d+8U-from)&7U);
        for(uint8_t e=1U;e<8U;e+=2U){
            uint8_t delta=(uint8_t)((e+8U-d)&7U);
            if(delta==4U || (delta && !allow_3arc))continue;
            uint8_t exit=(uint8_t)((to+8U-e)&7U);
            Pattern p={
                {from,d,e,to},
                {entry==1U||entry==7U?TURN_ARC_SD45:TURN_ARC_SD135,
                 TURN_ARC_DD90, exit==1U||exit==7U?TURN_ARC_DS45:TURN_ARC_DS135},
                {entry<4U?-1:1,delta<4U?-1:1,exit<4U?-1:1},
                3U
            };
            if(!delta){
                p.h[2]=to;p.kind[1]=p.kind[2];p.turn[1]=p.turn[2];p.arcs=2U;
            }
            fit(search,&p);
        }
    }
}

static uint8_t maze_path_plan_impl(const MazeGrid *grid,uint8_t x,uint8_t y,uint8_t dir,
                                   const uint8_t *route,uint8_t cells,float speed_limit,
                                   uint8_t ortho_only,MazePath *out){
    if(!out)return 0U;
    out->count=0U;
    if(!grid || !route || cells<2U || cells>MAZE_PATH_MAX_CELLS || dir>3U ||
       route[0]!=dir || !isfinite(speed_limit) || speed_limit<200.0f)return 0U;
    uint8_t corners=0U;
    for(uint8_t i=1U;i<cells;i++)corners+=route[i]!=route[i-1U];
    if(corners<2U)return 0U;
    if(!models[TURN_ARC_DD90].count){
        for(uint8_t k=TURN_ARC_SS180;k<TURN_ARC_KIND_COUNT;k++)(void)model_arc(k,0.0f,&models[k]);
#if defined(USE_MPROF_CONTROLLER) && !defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
        (void)model_arc(TURN_ARC_SS90F,0.0f,&models[TURN_ARC_SS90F]);
#endif
        ArcModel *u=&models[TURN_ARC_SS180];
        if(u->count){
#if !defined(USE_MPROF_CONTROLLER)
            float lane_speed=u->speed*ONEBOX_CELL_MM/u->points[u->count-1U].left;
            if(!model_arc(TURN_ARC_SS180,lane_speed,u))u->count=0U;
#endif
            if(u->count && fabsf(u->points[u->count-1U].left-ONEBOX_CELL_MM)>0.8f)u->count=0U;
        }
    }
    Search search={grid,x*ONEBOX_CELL_MM,y*ONEBOX_CELL_MM,0.0f,0.0f,0.0f,speed_limit,0.0f,out};
    uint8_t cx[MAZE_PATH_MAX_CELLS],cy[MAZE_PATH_MAX_CELLS],cd[MAZE_PATH_MAX_CELLS],cch[MAZE_PATH_MAX_CELLS],ci[MAZE_PATH_MAX_CELLS];
    uint8_t n=0U,changes=0U;
    for(uint8_t i=0U;i<cells;i++){
        uint8_t d=route[i];
        if(!Maze_CanMove(grid,x,y,d,MAZE_FLOOD_VERIFIED))break;
        x=(uint8_t)(x+(int)vx[2U*d]);y=(uint8_t)(y+(int)vy[2U*d]);
        changes+=(i>0U && route[i-1U]!=d);
        if(changes<2U)continue;
        if(changes>4U && !(changes<=16U && i>=2U && route[i]==route[i-2U]))break;
        cx[n]=x;cy[n]=y;cd[n]=d;cch[n]=changes;ci[n]=i;n++;
    }
    for(int k=(int)n-1;k>=0;k--){
        uint8_t i=ci[k],d=cd[k];
        MazePath candidate={0};
        search.goal_x=cx[k]*ONEBOX_CELL_MM;search.goal_y=cy[k]*ONEBOX_CELL_MM;
        search.max_distance=(i+1U)*ONEBOX_CELL_MM+25.0f;
        search.best=search.max_distance+1.0f;
        search.out=&candidate;
        uint8_t allow_3=(cch[k]<=4U && !(i+1U<cells && i>=1U && route[i+1U]==route[i-1U] && route[i+1U]!=d));
        route_patterns(&search,dir*2U,d*2U,allow_3,ortho_only);
#if defined(USE_MPROF_CONTROLLER) && !defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
        fit_ortho_chain(&search,route,(uint8_t)(i+1U));
#endif
        if(candidate.count){
            candidate.x=cx[k];candidate.y=cy[k];candidate.dir=d;candidate.cells=i+1U;
            *out=candidate;
            return 1U;
        }
    }
    return 0U;
}

uint8_t MazePath_Plan(const MazeGrid *grid,uint8_t x,uint8_t y,uint8_t dir,
                      const uint8_t *route,uint8_t cells,float speed_limit,MazePath *out){
    return maze_path_plan_impl(grid,x,y,dir,route,cells,speed_limit,0U,out);
}

uint8_t MazePath_PlanOrtho180(const MazeGrid *grid,uint8_t x,uint8_t y,uint8_t dir,
                              const uint8_t *route,uint8_t cells,float speed_limit,MazePath *out){
    return maze_path_plan_impl(grid,x,y,dir,route,cells,speed_limit,1U,out);
}
