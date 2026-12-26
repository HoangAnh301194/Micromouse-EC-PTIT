"""Front exit: mapped cardinal wall, optical agreement, debounce, bounded shortening."""
from pathlib import Path
import tempfile,subprocess,os
ROOT=Path(__file__).resolve().parents[2]
HARNESS=r'''
#include <assert.h>
#include <stdio.h>
#include "maze_front_exit.h"
int main(void){
    MazeGrid g;assert(Maze_Init(&g,6,5,5,5,5,1));
    assert(Maze_SetEdge(&g,0,1,1,0));assert(Maze_SetEdge(&g,1,1,1,1));
    float exp=0,meas=0;int16_t w=-1;
    assert(FrontExit_Wall(&g,1,100,180,&exp,&w));assert(fabsf(exp-123)<.01f);
    assert(FrontExit_Wall(&g,1,80,180,&exp,&w));assert(fabsf(exp-143)<.01f);
    assert(!FrontExit_Wall(&g,1,100,195,&exp,&w));
    assert(!FrontExit_Wall(&g,0,100,180,&exp,&w));
    FrontExitState s;FrontExit_Reset(&s);
    #define SAMPLE(scan,fl,fr,he,gz) FrontExit_Sample(&s,&g,1,100,180,he,gz,295,scan,fl,fr,32,32,1214,1242,&exp,&meas,NULL)
    assert(SAMPLE(1,197,201,0,0)==0&&s.count==1);
    assert(SAMPLE(1,197,201,0,0)==0&&s.count==1);
    assert(SAMPLE(2,197,201,0,0)==0&&s.count==2);
    float d=SAMPLE(3,197,201,0,0);assert(d>2.9f&&d<=3.0f);
    assert(FrontExit_Shorten(4,4,d)==3);
    assert(FrontExit_Shorten(4,1,d)==0.5f);
    s.used=1;assert(SAMPLE(4,197,201,0,0)==0);
    FrontExit_Reset(&s);assert(SAMPLE(1,197,201,4,0)==0&&s.reason==1);
    assert(SAMPLE(2,197,201,0,21)==0&&s.reason==1);
    assert(SAMPLE(3,197,480,0,0)==0&&s.reason==3);
    assert(SAMPLE(4,3900,3900,0,0)==0&&s.reason==3);
    assert(SAMPLE(5,1000,1000,0,0)==0&&s.reason==4);
    assert(SAMPLE(6,153,156,0,0)==0&&s.reason==4); /* wall farther, don't lengthen */
    assert(Maze_SetEdge(&g,1,1,1,0));assert(SAMPLE(7,197,201,0,0)==0&&s.reason==2);
    puts("FRONT_EXIT_MAP_OPTICS_DEBOUNCE_PASS");return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
    p=Path(d);(p/'test.c').write_text(HARNESS);exe=p/('test.exe' if os.name=='nt' else 'test')
    subprocess.run([os.environ.get('CC','gcc'),'-std=c99','-Wall','-Wextra','-Werror','-I'+str(ROOT/'include'),str(p/'test.c'),str(ROOT/'src/maze_core.c'),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
