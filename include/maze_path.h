#ifndef MAZE_PATH_H
#define MAZE_PATH_H

#include "maze_core.h"
#include "turn_arc_core.h"

#define MAZE_PATH_MAX_CELLS 16U
#define MAZE_PATH_MAX_LEGS 7U
#define MAZE_PATH_STRAIGHT UINT8_MAX

/* Headings are clockwise in 45-degree units, starting at north. Positions
 * are millimetres from the axle at the center of cell (0,0). */
typedef struct {
    float x, y, length_mm, speed_mm_s;
    uint8_t heading, kind;
    int8_t turn;
} MazePathLeg;

typedef struct {
    MazePathLeg legs[MAZE_PATH_MAX_LEGS];
    uint8_t count, cells, x, y, dir;
} MazePath;

uint8_t MazePath_Plan(const MazeGrid *grid, uint8_t x, uint8_t y, uint8_t dir,
                      const uint8_t *route, uint8_t cells, float speed_limit, MazePath *out);
uint8_t MazePath_PlanOrtho180(const MazeGrid *grid, uint8_t x, uint8_t y, uint8_t dir,
                              const uint8_t *route, uint8_t cells, float speed_limit, MazePath *out);
uint8_t MazePath_ClearPose(const MazeGrid *grid, float x, float y, float heading_deg, float margin_mm);

#endif
