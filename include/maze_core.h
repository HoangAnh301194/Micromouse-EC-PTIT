#ifndef MAZE_CORE_H
#define MAZE_CORE_H
#include <stdint.h>
#include <stddef.h>
#define MAZE_MAX_SIZE 16u
#define MAZE_INF UINT16_MAX
#define MAZE_MAX_CELLS 256u
#define MAZE_MAX_STATES 1024u
#define MAZE_PERSIST_MAX 528u
#define MAZE_MAP1_MAX 264u
#define MAZE_NO_DIR 255u
#define WALL_N 1u
#define WALL_E 2u
#define WALL_S 4u
#define WALL_W 8u
typedef enum { MAZE_FLOOD_OPTIMISTIC, MAZE_FLOOD_VERIFIED } MazeFloodMode;
typedef struct { uint8_t size,gx1,gy1,gx2,gy2,end_mode,solved_flag; uint16_t explore_runs; uint8_t walls[16][16],known[16][16],visited[16][16]; uint16_t flood[16][16]; } MazeGrid;
typedef enum { MAZE_SEG_STRAIGHT, MAZE_SEG_FRONT_ALIGN, MAZE_SEG_PIVOT } MazeSegmentKind;
typedef struct { uint8_t kind,cells,dir,end_front_wall; } MazeSegment;
typedef struct { float cruise_mm_s,acc_mm_s2; uint32_t turn_90_ms,turn_180_ms,align_ms; } MazeTiming;
/* Caller owns scratch; never allocate this workspace on the ISR stack. */
typedef struct { uint32_t dist[MAZE_MAX_STATES]; uint16_t prev[MAZE_MAX_STATES]; uint8_t used[MAZE_MAX_STATES],length[MAZE_MAX_STATES]; uint16_t reverse[MAZE_MAX_STATES]; } MazePlannerWorkspace;
uint8_t Maze_Init(MazeGrid *g,uint8_t size,uint8_t gx1,uint8_t gy1,uint8_t gx2,uint8_t gy2,uint8_t end_mode);
uint8_t Maze_SetGoal(MazeGrid *g,uint8_t gx1,uint8_t gy1,uint8_t gx2,uint8_t gy2);
uint8_t Maze_InGoal(const MazeGrid *g,uint8_t x,uint8_t y);
uint8_t Maze_SetEdge(MazeGrid *g,uint8_t x,uint8_t y,uint8_t dir,uint8_t wall);
uint8_t Maze_CanMove(const MazeGrid *g,uint8_t x,uint8_t y,uint8_t dir,MazeFloodMode mode);
uint8_t Maze_FloodFill(MazeGrid *g,MazeFloodMode mode,uint8_t to_start);
uint8_t Maze_FloodFillFrontier(MazeGrid *g,MazeFloodMode mode);
uint8_t Maze_NextExploreDir(const MazeGrid *g,uint8_t x,uint8_t y,uint8_t dir,uint8_t frontier);
uint8_t Maze_IsOptimalConverged(MazeGrid *g);
uint32_t Maze_StraightTimeMs(uint8_t cells,const MazeTiming *timing);
/* Returns 1 only if a complete verified plan fits out_cap. On failure out_count=0. */
uint8_t Maze_PlanCorridorDijkstra(const MazeGrid *g,const MazeTiming *timing,MazePlannerWorkspace *ws,MazeSegment *out,size_t out_cap,size_t *out_count,uint32_t *est_ms);
/* A* port of main Maze_CalculateOptimalPath: verified edges, dynamic goal,
 * heading-aware costs (forward 100, quarter turn 220). Output absolute directions. */
uint8_t Maze_PlanAStar(const MazeGrid *g,uint8_t x,uint8_t y,uint8_t dir,uint8_t to_start,MazePlannerWorkspace *ws,uint8_t *out,size_t cap,size_t *count,uint32_t *cost);
size_t Maze_ExportMap1(const MazeGrid *g,uint8_t *out,size_t cap);
size_t Maze_SerializePersist(const MazeGrid *g,uint8_t *out,size_t cap);
uint8_t Maze_DeserializePersist(MazeGrid *g,const uint8_t *in,size_t len);
#endif
