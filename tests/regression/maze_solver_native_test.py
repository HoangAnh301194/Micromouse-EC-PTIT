"""Hardware-independent maze regression; gcc and libm required."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
TEST = r'''
#include "maze_core.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static MazeGrid g,truth,restored;
static MazePlannerWorkspace ws;
static MazeSegment path[1024];
static const int dx[]={0,1,0,-1},dy[]={1,0,-1,0};
static void open_all(MazeGrid *m){for(uint8_t y=0;y<m->size;y++)for(uint8_t x=0;x<m->size;x++){if(x+1<m->size)assert(Maze_SetEdge(m,x,y,1,0));if(y+1<m->size)assert(Maze_SetEdge(m,x,y,0,0));}}
static void solve(uint8_t n,uint8_t a,uint8_t b){uint8_t x=0,y=0,d=0,returning=0,hit=0;unsigned step,back=0;assert(Maze_Init(&g,n,a,a,b,b,1));assert(Maze_Init(&truth,n,a,a,b,b,1));open_all(&truth);/* North entry leads to a dead end; force an actual U-turn. */assert(Maze_SetEdge(&truth,0,1,0,1));assert(Maze_SetEdge(&truth,0,1,1,1));for(step=0;step<512;step++){for(uint8_t k=0;k<4;k++)assert(Maze_SetEdge(&g,x,y,k,!!(truth.walls[y][x]&(1u<<k))));g.visited[y][x]=1;if(!returning&&Maze_InGoal(&g,x,y)){hit=1;returning=1;}if(returning&&x==0&&y==0)break;assert(Maze_FloodFill(&g,MAZE_FLOOD_OPTIMISTIC,returning));uint8_t next=Maze_NextExploreDir(&g,x,y,d,returning);assert(next<4);assert(Maze_CanMove(&truth,x,y,next,MAZE_FLOOD_VERIFIED));if(((next-d)&3u)==2)back++;x=(uint8_t)(x+dx[next]);y=(uint8_t)(y+dy[next]);d=next;}assert(hit&&step<512&&back);assert(Maze_IsOptimalConverged(&g));printf("PASS explore/return %ux%u, steps=%u, U-turns=%u\n",n,n,step,back);}
static void solve_full_frontier(void){uint8_t x=0,y=0,d=0,returning=0,full_done=0,hit=0;unsigned step;assert(Maze_Init(&g,5,4,4,4,4,2));assert(Maze_Init(&truth,5,4,4,4,4,2));open_all(&truth);assert(Maze_SetEdge(&truth,1,0,0,1));assert(Maze_SetEdge(&truth,2,1,1,1));for(step=0;step<512;step++){for(uint8_t k=0;k<4;k++)assert(Maze_SetEdge(&g,x,y,k,!!(truth.walls[y][x]&(1u<<k))));g.visited[y][x]=1;if(!returning&&Maze_InGoal(&g,x,y)){hit=1;returning=1;}uint8_t next=MAZE_NO_DIR;if(returning&&!full_done){assert(Maze_FloodFillFrontier(&g,MAZE_FLOOD_OPTIMISTIC));if(g.flood[y][x]!=MAZE_INF&&g.flood[y][x]>0)next=Maze_NextExploreDir(&g,x,y,d,1);else full_done=1;}if(next>=4){if(returning&&full_done&&x==0&&y==0)break;assert(Maze_FloodFill(&g,MAZE_FLOOD_OPTIMISTIC,returning));next=Maze_NextExploreDir(&g,x,y,d,returning);}assert(next<4);assert(Maze_CanMove(&truth,x,y,next,MAZE_FLOOD_VERIFIED));x=(uint8_t)(x+dx[next]);y=(uint8_t)(y+dy[next]);d=next;}assert(hit&&full_done&&step<512);for(uint8_t yy=0;yy<5;yy++)for(uint8_t xx=0;xx<5;xx++)assert(g.visited[yy][xx]&&g.known[yy][xx]==15u);printf("PASS full-map frontier return 5x5, steps=%u\n",step);}
static void validate_plan(const MazeGrid *m,size_t count){uint8_t x=0,y=0,d=0;for(size_t i=0;i<count;i++){MazeSegment s=path[i];if(s.kind==MAZE_SEG_PIVOT){assert(s.dir!=d);d=s.dir;}else if(s.kind==MAZE_SEG_FRONT_ALIGN){assert(s.dir==d);assert(m->walls[y][x]&(1u<<d));}else{assert(s.kind==MAZE_SEG_STRAIGHT&&s.dir==d&&s.cells);for(uint8_t k=0;k<s.cells;k++){assert(Maze_CanMove(m,x,y,d,MAZE_FLOOD_VERIFIED));x=(uint8_t)(x+dx[d]);y=(uint8_t)(y+dy[d]);}assert(s.end_front_wall==!!(m->walls[y][x]&(1u<<d)));}}assert(Maze_InGoal(m,x,y));}
static void astar_test(void){
    uint8_t route[512],x=0,y=0,d=0;size_t n;uint32_t cost;
    assert(Maze_Init(&g,16,15,15,15,15,1));
    assert(!Maze_PlanAStar(&g,0,0,0,0,&ws,route,512,&n,&cost)&&!n);
    open_all(&g);
    assert(!Maze_PlanAStar(&g,0,0,0,0,&ws,route,1,&n,&cost)&&!n);
    assert(Maze_PlanAStar(&g,0,0,0,0,&ws,route,512,&n,&cost)&&n==30&&cost==3220);
    for(size_t i=0;i<n;i++){d=route[i];assert(Maze_CanMove(&g,x,y,d,MAZE_FLOOD_VERIFIED));x=(uint8_t)(x+dx[d]);y=(uint8_t)(y+dy[d]);}
    assert(Maze_InGoal(&g,x,y));
    assert(Maze_PlanAStar(&g,x,y,d,1,&ws,route,512,&n,&cost)&&n==30);
    for(size_t i=0;i<n;i++){d=route[i];assert(Maze_CanMove(&g,x,y,d,MAZE_FLOOD_VERIFIED));x=(uint8_t)(x+dx[d]);y=(uint8_t)(y+dy[d]);}
    assert(!x&&!y);
    puts("PASS A* 16x16, heading costs, unknown edge, capacity, return");
}
int main(void){astar_test();uint8_t blob[MAZE_PERSIST_MAX];size_t count,len;uint32_t est;MazeTiming t={500,1500,350,650,80};assert(sizeof(MazeGrid)<4096);assert(Maze_Init(&g,5,4,4,4,4,1));assert(!Maze_SetEdge(&g,0,0,3,0));assert(g.walls[0][0]&WALL_W);assert(Maze_SetEdge(&g,1,1,1,1));assert(g.walls[1][2]&WALL_W);assert(g.known[1][2]&WALL_W);assert(Maze_SetEdge(&g,1,1,1,0));assert(!(g.walls[1][2]&WALL_W));assert(!Maze_IsOptimalConverged(&g));assert(!Maze_PlanCorridorDijkstra(&g,&t,&ws,path,1024,&count,&est));puts("PASS boundaries, symmetry, unknown-edge rejection");solve(5,4,4);solve(16,7,8);solve_full_frontier();
assert(Maze_Init(&g,5,4,4,4,4,1));open_all(&g);assert(Maze_PlanCorridorDijkstra(&g,&t,&ws,path,1024,&count,&est));validate_plan(&g,count);unsigned straight=0;for(size_t i=0;i<count;i++)if(path[i].kind==MAZE_SEG_STRAIGHT){assert(path[i].cells==4);straight++;}assert(straight==2);assert(Maze_StraightTimeMs(4,&t)<4*Maze_StraightTimeMs(1,&t));assert(!Maze_PlanCorridorDijkstra(&g,&t,&ws,path,1,&count,&est)&&count==0);puts("PASS verified Dijkstra, corridor merging, output capacity");
/* Two disjoint routes: 6 cells with 5 turns vs 8 cells with 2 turns. */
assert(Maze_Init(&g,5,3,3,3,3,1));
const uint8_t short_route[][2]={{0,0},{0,1},{1,1},{1,2},{2,2},{2,3},{3,3}};
const uint8_t long_route[][2]={{0,0},{1,0},{2,0},{3,0},{4,0},{4,1},{4,2},{4,3},{3,3}};
for(unsigned r=0;r<2;r++){const uint8_t (*p)[2]=r?long_route:short_route;unsigned n=r?9:7;for(unsigned i=1;i<n;i++)for(uint8_t d=0;d<4;d++)if((int)p[i-1][0]+dx[d]==p[i][0]&&(int)p[i-1][1]+dy[d]==p[i][1])assert(Maze_SetEdge(&g,p[i-1][0],p[i-1][1],d,0));}
t.turn_90_ms=1800;t.turn_180_ms=3600;assert(Maze_PlanCorridorDijkstra(&g,&t,&ws,path,1024,&count,&est));validate_plan(&g,count);unsigned cells=0;for(size_t i=0;i<count;i++)if(path[i].kind==MAZE_SEG_STRAIGHT)cells+=path[i].cells;assert(cells==8);puts("PASS longer corridor beats shorter zig-zag");
assert(!Maze_IsOptimalConverged(&g) || g.flood[0][0]==6);
/* Isolate one eastward route, with walls ahead at start and goal. */
assert(Maze_Init(&g,3,2,0,2,0,1));assert(Maze_SetEdge(&g,0,0,0,1));assert(Maze_SetEdge(&g,0,0,1,0));assert(Maze_SetEdge(&g,1,0,1,0));
t.turn_90_ms=350;t.turn_180_ms=650;
assert(Maze_PlanCorridorDijkstra(&g,&t,&ws,path,1024,&count,&est));validate_plan(&g,count);
assert(count==4&&path[0].kind==MAZE_SEG_FRONT_ALIGN&&path[1].kind==MAZE_SEG_PIVOT&&path[2].cells==2&&path[3].kind==MAZE_SEG_FRONT_ALIGN);
assert(est==2*t.align_ms+t.turn_90_ms+Maze_StraightTimeMs(2,&t));puts("PASS front-align ordering and exact estimated cost");
assert(Maze_Init(&g,16,7,7,8,8,1));open_all(&g);assert(Maze_IsOptimalConverged(&g));g.explore_runs=513;len=Maze_SerializePersist(&g,blob,sizeof blob);assert(len==528);assert(Maze_DeserializePersist(&restored,blob,len));assert(restored.explore_runs==513&&restored.solved_flag);assert(!memcmp(g.walls,restored.walls,sizeof g.walls));assert(!memcmp(g.known,restored.known,sizeof g.known));blob[16]=255;assert(!Maze_DeserializePersist(&restored,blob,len));assert(restored.explore_runs==513);len=Maze_ExportMap1(&g,blob,sizeof blob);assert(len==264&&!memcmp(blob,"MAP1",4)&&blob[6]==0&&blob[7]==0);assert(Maze_DeserializePersist(&restored,blob,len));assert(!Maze_CanMove(&restored,0,0,0,MAZE_FLOOD_VERIFIED));assert(!Maze_IsOptimalConverged(&restored));puts("PASS MZP1, MAP1 conservative fallback, corruption rejection");printf("MazeGrid=%zu bytes; planner scratch=%zu bytes\n",sizeof(MazeGrid),sizeof(MazePlannerWorkspace));return 0;}
'''

if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / 'test.c'
        exe = Path(tmp) / 'test'
        src.write_text(TEST, encoding='utf-8')
        subprocess.run(['gcc', '-std=c99', '-O2', '-Wall', '-Wextra', '-Werror', '-I'+str(ROOT/'include'), str(src), str(ROOT/'src/maze_core.c'), '-lm', '-o', str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
