#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "path_motion_core.h"
#include "maze_path.h"

static void check_arcs(void){
    for(unsigned kind=TURN_ARC_SS180;kind<TURN_ARC_KIND_COUNT;kind++){
        TurnArc_Config l,r;TurnArc_IdealPose a,b;
        TurnArc_GetPathPreset(kind,1,&l);TurnArc_GetPathPreset(kind,-1,&r);
        assert(l.measured_brake && r.measured_brake);
        assert(TurnArc_PathModel(&l,&a)&&TurnArc_PathModel(&r,&b));
        assert(fabsf(a.left_mm+b.left_mm)<0.01f && fabsf(a.forward_mm-b.forward_mm)<0.01f);
        assert(fabsf(a.yaw_deg-TurnArc_TargetAngleDeg(kind,1))<=1.5f);
        if(kind==TURN_ARC_SS180)assert(fabsf(a.left_mm-180)<0.8f);
        TurnArc_State state={.done=1,.exit_reason=TURN_ARC_EXIT_DISTANCE};
        assert(!TurnArc_PathExitOK(&state,&l,0,0));
        state.exit_reason=TURN_ARC_EXIT_YAW_GZ;
        assert(TurnArc_PathExitOK(&state,&l,0,0));
        assert(!TurnArc_PathExitOK(&state,&l,31,0));
        assert(!TurnArc_PathTrackingOK(&state,&l,a.s_mm+30.1f,a.s_mm));
        float ll=500,rr=1000;TurnArc_MProfWheelRefs(&l,&ll,&rr);
        assert(fabsf((ll+rr)-1500)<0.01f && fabsf((rr-ll)-500*77.3f/84)<0.01f);
        printf("%s ideal dist %.2f, fwd %.2f, out %.2f, yaw %.2f\n",TurnArc_KindName(kind),
            a.s_mm,a.forward_mm,a.left_mm,a.yaw_deg);
    }
}

/* Synthetic command transport lag, not a real identified motor/traction model. */
static void check_lag(void){
    float max_pose=0;
    for(unsigned kind=TURN_ARC_SS180;kind<TURN_ARC_KIND_COUNT;kind++)for(int dir=-1;dir<=1;dir+=2)
    for(unsigned lag=20;lag<=30;lag+=10){
        TurnArc_Config c;TurnArc_GetPathPreset(kind,dir,&c);
        TurnArc_IdealPose p;assert(TurnArc_PathModel(&c,&p));
        TurnArc_State s;TurnArc_Start(&s,&c,0);
        float vs[30],ws[30];for(unsigned j=0;j<lag;j++){vs[j]=c.speed_mm_s;ws[j]=0;}
        float yaw=0,gz=0,d=0,x=0,y=0;
        for(unsigned i=0;i<5000;i++){
            assert(TurnArc_Step(&s,&c,d,yaw,gz,.001f));
            assert(TurnArc_PathTrackingOK(&s,&c,d,p.s_mm));
            if(s.done)break;
            unsigned j=i%lag;float v=vs[j];gz=ws[j];vs[j]=s.v_ref_mm_s;ws[j]=s.w_cmd_dps;
            float mid=(yaw+.0005f*gz)*.01745329252f;
            x+=v*.001f*cosf(mid);y+=v*.001f*sinf(mid);d+=v*.001f;yaw+=gz*.001f;
        }
        assert(TurnArc_PathExitOK(&s,&c,x-p.forward_mm,y-p.left_mm));
        max_pose=fmaxf(max_pose,hypotf(x-p.forward_mm,y-p.left_mm));
    }
    printf("24 synthetic lag cases 20/30 ms, max pose %.2f mm\n",max_pose);
}

static void check_plan(void){
    MazeGrid grid;MazePath path;
    assert(Maze_Init(&grid,6U,5U,5U,5U,5U,1U));
    for(uint8_t y=0;y<6;y++)for(uint8_t x=0;x<6;x++){
        if(y<5)assert(Maze_SetEdge(&grid,x,y,0,0));
        if(x<5)assert(Maze_SetEdge(&grid,x,y,1,0));
    }
    uint8_t route[10]={0,1,0,1,0,1,0,1,0,1};
    assert(MazePath_Plan(&grid,0,0,0,route,10,700,&path));
    assert(path.cells==10 && path.x==5 && path.y==5);
    float x=0,y=0;
    for(unsigned i=0;i<path.count;i++){
        const MazePathLeg *leg=&path.legs[i];
        if(leg->kind!=MAZE_PATH_STRAIGHT){
            TurnArc_Config c;TurnArc_IdealPose p;
            TurnArc_GetPathPreset(leg->kind,leg->turn,&c);c.speed_mm_s=leg->speed_mm_s;
            assert(TurnArc_PathModel(&c,&p));
            float h=leg->heading*45*0.01745329252f;
            assert(fabsf(p.s_mm-leg->length_mm)<0.01f);
            assert(fabsf(x+p.forward_mm*sinf(h)-p.left_mm*cosf(h)-leg->x)<0.05f);
            assert(fabsf(y+p.forward_mm*cosf(h)+p.left_mm*sinf(h)-leg->y)<0.05f);
            const MazePathLeg *prev=&path.legs[i-1];
            assert(prev->length_mm>=20+leg->speed_mm_s*leg->speed_mm_s/(2*(i==1?1800:2000))-0.01f);
        }
        x=leg->x;y=leg->y;
    }
    /* Narrow staircase may split more conservatively; every part must be valid. */
    for(unsigned mirror=0;mirror<2;mirror++){
        assert(Maze_Init(&grid,16,15,15,15,15,1U));
        uint8_t cx=mirror?8:7,cy=5,stair[16];
        for(unsigned i=0;i<16;i++){
            stair[i]=i%2?(mirror?3:1):0;
            assert(Maze_SetEdge(&grid,cx,cy,stair[i],0));
            if(i%2)cx=mirror?cx-1:cx+1;else cy++;
        }
        unsigned used=0;cx=mirror?8:7;cy=5;
        while(used<16){
            assert(MazePath_Plan(&grid,cx,cy,stair[used],stair+used,16-used,700,&path));
            assert(path.cells>0 && path.cells<=16-used);
            cx=path.x;cy=path.y;used+=path.cells;
        }
        assert(cy==13&&cx==(mirror?0:15));
    }
}
static void check_straight(void){
    DB_Output o={0};DB_RecoveryOutput r={.speed_scale=1};
    uint8_t resume=0;float speed=0;
    PathMotion_Refs z=PathMotion_StraightStep(100,0,0,0,0,0,560,246.4f,1,0,
        45,5,2500,0,0,&resume,&speed);
    assert(fabsf(speed-1.8f)<0.001f && z.left_pps==z.right_pps);
    speed=300;r.speed_scale=.65f;
    z=PathMotion_StraightStep(100,1,0,0,0,0,560,0,0,1,
        45,5,2500,&o,&r,&resume,&speed);
    assert(resume && isfinite(z.left_pps)&&isfinite(z.right_pps));
    assert(PathMotion_ArcEntryOK(246.4f,246.4f,0,0,0,&o,&r));
    r.blocked=1;assert(!PathMotion_ArcEntryOK(246.4f,246.4f,0,0,0,&o,&r));
    assert(!PathMotion_EndOK(0,0,&o,&r));
    assert(!PathMotion_ArcEntryOK(180,246.4f,0,0,0,0,0));
}
int main(void){check_arcs();check_lag();check_straight();check_plan();puts("MProf path native PASS");return 0;}
