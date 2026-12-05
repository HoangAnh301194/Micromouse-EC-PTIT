"""Exercise Speedrun's planned diagonal distance limit with the C planner."""

import os
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]
HARNESS = r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "maze_path.h"

static void open_grid(MazeGrid *grid, uint8_t size)
{
    assert(Maze_Init(grid, size, size - 1U, size - 1U, size - 1U, size - 1U, 1U));
    for (uint8_t y = 0U; y < size; ++y) {
        for (uint8_t x = 0U; x < size; ++x) {
            if (y + 1U < size) assert(Maze_SetEdge(grid, x, y, 0U, 0U));
            if (x + 1U < size) assert(Maze_SetEdge(grid, x, y, 1U, 0U));
        }
    }
}

static float check_path(const MazePath *path, uint8_t x, uint8_t y, const uint8_t *route)
{
    const int8_t dx[] = {0, 1, 0, -1}, dy[] = {1, 0, -1, 0};
    assert(path->count && path->cells);
    for (uint8_t i = 0U; i < path->cells; ++i) {
        x = (uint8_t)(x + dx[route[i]]);
        y = (uint8_t)(y + dy[route[i]]);
    }
    assert(path->x == x && path->y == y && path->dir == route[path->cells - 1U]);
    const MazePathLeg *last = &path->legs[path->count - 1U];
    assert(last->kind == MAZE_PATH_STRAIGHT && last->heading == path->dir * 2U);
    assert(fabsf(last->x - x * ONEBOX_CELL_MM) < 0.1f);
    assert(fabsf(last->y - y * ONEBOX_CELL_MM) < 0.1f);

    float diagonal_mm = 0.0f;
    for (uint8_t i = 0U; i < path->count; ++i) {
        const MazePathLeg *leg = &path->legs[i];
        if (leg->kind == MAZE_PATH_STRAIGHT && (leg->heading & 1U)) {
            diagonal_mm += leg->length_mm;
        }
    }
    assert(diagonal_mm > 0.0f && diagonal_mm <= 4.0f * ONEBOX_CELL_MM * sqrtf(2.0f));
    return diagonal_mm;
}

int main(void)
{
    MazeGrid grid;
    MazePath plan;
    const float speed = 7500.0f / TURN_ARC_COUNTS_PER_MM;
    uint8_t route[MAZE_PATH_MAX_CELLS];
    /* Verify only the staircase edges to require an earlier diagonal exit. */
    for (unsigned mirror = 0U; mirror < 2U; ++mirror) {
        assert(Maze_Init(&grid, 16U, 15U, 15U, 15U, 15U, 1U));
        const uint8_t x = mirror ? 8U : 7U, y = 5U;
        uint8_t end_x = x, end_y = y;
        for (uint8_t i = 0U; i < sizeof route; ++i) {
            route[i] = (i & 1U) ? (mirror ? 3U : 1U) : 0U;
            assert(Maze_SetEdge(&grid, end_x, end_y, route[i], 0U));
            if (i & 1U) end_x = (uint8_t)(mirror ? end_x - 1U : end_x + 1U);
            else ++end_y;
        }
        assert(MazePath_Plan(&grid, x, y, route[0], route, sizeof route, speed, &plan));
        const float diagonal_mm = check_path(&plan, x, y, route);
        assert(plan.cells >= 10U && plan.cells < sizeof route);
        printf("%s: %.2f mm, %u of %u edges\n", mirror ? "west" : "east",
               diagonal_mm, (unsigned)plan.cells, (unsigned)sizeof route);

        const uint8_t used = plan.cells;
        const uint8_t next_x = plan.x, next_y = plan.y;
        assert(MazePath_Plan(&grid, next_x, next_y, route[used], route + used,
                            sizeof route - used, speed, &plan));
        check_path(&plan, next_x, next_y, route + used);
        assert(used + plan.cells == sizeof route && plan.x == end_x && plan.y == end_y);
    }

    /* The ten-edge 6x6 staircase fits just below the cap. */
    open_grid(&grid, 6U);
    for (uint8_t i = 0U; i < 10U; ++i) route[i] = i & 1U;
    assert(MazePath_Plan(&grid, 0U, 0U, route[0], route, 10U, speed, &plan));
    assert(plan.cells == 10U);
    const float diagonal_mm = check_path(&plan, 0U, 0U, route);
    assert(diagonal_mm > 1000.0f);
    printf("6x6: %.2f mm, all 10 edges\n", diagonal_mm);
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="maze-path-") as directory:
        harness = Path(directory) / "maze_path_test.c"
        binary = Path(directory) / "maze_path_test.exe"
        harness.write_text(HARNESS, encoding="utf-8")
        subprocess.run(
            [os.environ.get("CC", "gcc"), "-std=c99", "-Wall", "-Wextra", "-Werror",
             "-O2", "-I", str(ROOT / "include"), str(harness),
             str(ROOT / "src/maze_path.c"), str(ROOT / "src/maze_core.c"),
             str(ROOT / "src/turn_arc_core.c"), "-lm", "-o", str(binary)],
            check=True,
        )
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
