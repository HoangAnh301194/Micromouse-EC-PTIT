"""Native geometry and speed acceptance for selective cardinal U/90 chain."""
import os, subprocess, tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
HARNESS=r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "maze_path.h"
static void open_grid(MazeGrid *g){
    assert(Maze_Init(g,12,11,11,11,11,1));
    for(int y=0;y<12;y++)for(int x=0;x<12;x++)for(int d=0;d<4;d++){
        int xx=x+(d==1)-(d==3),yy=y+(d==0)-(d==2);
        if(xx>=0&&yy>=0&&xx<12&&yy<12)assert(Maze_SetEdge(g,x,y,d,0));
    }
}
static void check(const uint8_t *r,int n,uint8_t first,uint8_t last){
    MazeGrid g;open_grid(&g);MazePath p={0};
    assert(MazePath_PlanOrtho180(&g,5,5,r[0],r,n,600,&p));
    assert(p.cells==n && p.count==5);
    assert(p.legs[1].kind==first && p.legs[3].kind==last);
    assert(p.legs[1].speed_mm_s==295.f && p.legs[3].speed_mm_s==295.f);
    assert(p.legs[2].kind==MAZE_PATH_STRAIGHT && p.legs[2].length_mm>=40.0f);
    // Verified blocked first edge must not produce a path.
    assert(Maze_SetEdge(&g,5,5,r[0],1));
    assert(!MazePath_PlanOrtho180(&g,5,5,r[0],r,n,600,&p));
}
int main(void){
    TurnArc_Config c;TurnArc_IdealPose q;
    assert(TurnArc_GetMaze90Config(TURN_ARC_SS90E,1,600,0,1,&c));
    assert(c.speed_mm_s==425.f && fabsf(c.max_w_dps-403.75f)<0.1f);
    assert(TurnArc_GetMaze90Config(TURN_ARC_SS90F,-1,800,1,1,&c));
    assert(c.speed_mm_s==450.f && fabsf(c.max_w_dps-427.5f)<0.1f);
    TurnArc_GetPathPreset(TURN_ARC_SS180,1,&c);
    assert(c.speed_mm_s==295.f && TurnArc_PathModel(&c,&q));
    assert(fabsf(q.left_mm-180.0f)<=0.8f);
    TurnArc_GetPathPreset(TURN_ARC_SS180,-1,&c);
    assert(TurnArc_PathModel(&c,&q) && fabsf(q.left_mm+180.f)<=0.8f);
    const uint8_t a[]={0,0,1,2,2,1,1},b[]={0,0,3,2,2,3,3},c1[]={0,0,1,1,2,3,3},d[]={0,0,3,3,2,1,1};
    check(a,sizeof a,TURN_ARC_SS180,TURN_ARC_SS90F);check(b,sizeof b,TURN_ARC_SS180,TURN_ARC_SS90F);
    check(c1,sizeof c1,TURN_ARC_SS90F,TURN_ARC_SS180);check(d,sizeof d,TURN_ARC_SS90F,TURN_ARC_SS180);
    puts("MAZE_ORTHO_CHAIN_PASS: 4 mirrored plans, blocked map rejects, 295 U lane, 425/450 grid targets");return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
    p=Path(d);(p/'test.c').write_text(HARNESS);exe=p/('test.exe' if os.name=='nt' else 'test')
    subprocess.run([os.environ.get('CC','gcc'),'-std=c99','-O2','-Wall','-Wextra','-Werror','-DUSE_MPROF_CONTROLLER','-I'+str(ROOT/'include'),str(p/'test.c'),*[str(ROOT/'src'/n) for n in ['maze_path.c','maze_core.c','turn_arc_core.c','drive_base_core.c','encoder_onebox_core.c']],'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
