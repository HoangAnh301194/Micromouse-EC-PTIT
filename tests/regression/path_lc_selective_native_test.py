"""Native acceptance: mapped cardinal LC and bounded run length, independent of arc law."""
from pathlib import Path
import tempfile,subprocess,os
ROOT=Path(__file__).resolve().parents[2]
HARNESS=r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "maze_path_landmark.h"
int main(void){
    MazeGrid g;
    assert(Maze_Init(&g,6,5,5,5,5,1));
    assert(Maze_SetEdge(&g,2,2,0,0));
    assert(Maze_SetEdge(&g,2,2,3,1));
    assert(Maze_SetEdge(&g,2,3,3,0));
    assert(PathLC_MappedEdge(&g,0,360,360,18,LC_EDGE_WALL,LC_SIDE_LEFT));
    assert(!PathLC_MappedEdge(&g,0,360,360,19,LC_EDGE_WALL,LC_SIDE_LEFT));
    assert(!PathLC_MappedEdge(&g,0,360,360,18,LC_EDGE_WALL,LC_SIDE_RIGHT));
    assert(!PathLC_MappedEdge(&g,0,360,360,18,LC_EDGE_WALL_ENTER,LC_SIDE_LEFT));
    LC_StepResult r={0};r.correction_valid=1;r.edge_kind=LC_EDGE_WALL;r.dx_err_mm=4;
    assert(PathLC_Delta(&r,1,0)==2);assert(PathLC_Delta(&r,0,0)==0);assert(PathLC_Delta(&r,1,PATH_LC_MAX_LEG_MM-1.0f)==0);
    r.dx_err_mm=-4;assert(PathLC_Delta(&r,1,0)==-2);r.dx_err_mm=PATH_LC_MAX_RAW_MM+1.0f;assert(PathLC_Delta(&r,1,0)==0);
    r.dx_err_mm=PATH_LC_MAX_RAW_MM;assert(PathLC_Delta(&r,1,0)==0.5f*PATH_LC_MAX_RAW_MM);
    r.dx_err_mm=4;r.edge_kind=LC_EDGE_WALL_ENTER;assert(PathLC_Delta(&r,1,0)==0);
    /* Peer updated correction to +/-6mm; exercise both actual boundaries. */
    assert(PathLC_RunLength(8,2,20)==14);assert(PathLC_RunLength(8,2,0)==2);
    assert(PathLC_PoseGate(1,10,400));assert(!PathLC_PoseGate(4,10,400));assert(!PathLC_PoseGate(1,21,400));
    assert(!PathLC_PoseGate(1,10,700));
    puts("PATH_LC_MAPPED_HALF_CORRECTION_PASS");return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
    p=Path(d);(p/'test.c').write_text(HARNESS);exe=p/('test.exe' if os.name=='nt' else 'test')
    subprocess.run([os.environ.get('CC','gcc'),'-std=c99','-Wall','-Wextra','-Werror','-I'+str(ROOT/'include'),str(p/'test.c'),str(ROOT/'src/maze_core.c'),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
