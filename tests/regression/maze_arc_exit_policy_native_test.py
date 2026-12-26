"""Replay benign measured grid arc exits; preserve real pose/invalid faults."""
import os, subprocess, tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
HARNESS=r"""
#include <assert.h>
#include <stdio.h>
#include "maze_arc_exit_policy.h"
int main(void){
    TurnArc_State s={0}; TurnArc_Config c={0};
    s.done=1; c.measured_brake=1; s.exit_reason=TURN_ARC_EXIT_DISTANCE;
    const float tol=240.0f*180.0f/459.0f;
    assert(MazeArcExit_Check(&s,&c,0.2f,57.9f,184.6f,82.3f,84.6f,tol)==MAZE_ARC_EXIT_TRANSIENT);
    assert(MazeArcExit_Check(&s,&c,0.1f,51.1f,190.9f,80.8f,79.4f,tol)==MAZE_ARC_EXIT_TRANSIENT);
    assert(MazeArcExit_Check(&s,&c,-0.6f,-68.2f,193.2f,86.8f,86.3f,tol)==MAZE_ARC_EXIT_TRANSIENT);
    assert(MazeArcExit_Check(&s,&c,0.2f,51.1f,180.0f,136.0f,136.0f,tol)==MAZE_ARC_EXIT_POSITION);
    assert(MazeArcExit_Check(&s,&c,0.2f,51.1f,180.0f,-1.0f,8.0f,tol)==MAZE_ARC_EXIT_POSITION);
    assert(MazeArcExit_Check(&s,&c,6.0f,51.1f,180.0f,80.0f,80.0f,tol)==MAZE_ARC_EXIT_YAW);
    assert(MazeArcExit_Check(&s,&c,0.2f,100.0f,180.0f,80.0f,80.0f,tol)==MAZE_ARC_EXIT_YAW);
    s.exit_reason=TURN_ARC_EXIT_YAW_GZ;
    assert(MazeArcExit_Check(&s,&c,0.2f,20.0f,180.0f,80.0f,80.0f,tol)==MAZE_ARC_EXIT_NOMINAL);
    s.timed_out=1;
    assert(MazeArcExit_Check(&s,&c,0.2f,20.0f,180.0f,80.0f,80.0f,tol)==MAZE_ARC_EXIT_INVALID);
    puts("MAZE_ARC_EXIT_POLICY_PASS: 3 measured transients, hard pose/yaw/timeout retained");
    return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
    p=Path(d); (p/'test.c').write_text(HARNESS); exe=p/('test.exe' if os.name=='nt' else 'test')
    subprocess.run([os.environ.get('CC','gcc'),'-std=c99','-Wall','-Wextra','-Werror','-I'+str(ROOT/'include'),str(p/'test.c'),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)