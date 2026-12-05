"""Exercise source C routing, persistence and smooth path generation on fixed grids."""

import ctypes as C

from analyze_logs import write_csv
from benchmark_arc import NAMES, default_arc, simulate
from native import Grid, MazeSegment, MazeTiming, PathPlan, PlannerWorkspace, U8, U32, firmware


N, E, S, W = range(4)
DX, DY = (0, 1, 0, -1), (1, 0, -1, 0)
VERIFIED, OPTIMISTIC = 1, 0


def build_grid(lib, size, goal, include_edge):
    grid = Grid()
    assert lib.Maze_Init(C.byref(grid), size, *goal, *goal, 2)
    edges = ((x, y, d) for y in range(size) for x in range(size)
             for d in (N, E) if x + DX[d] < size and y + DY[d] < size)
    for x, y, d in edges:
        if include_edge(x, y, d):
            assert lib.Maze_SetEdge(C.byref(grid), x, y, d, 0)
    return grid


def follow(lib, grid, route, x=0, y=0):
    for d in route:
        assert lib.Maze_CanMove(C.byref(grid), x, y, d, VERIFIED)
        x, y = x + DX[d], y + DY[d]
    return x, y


def flood_route(lib, grid, to_start, x, y, direction):
    assert lib.Maze_FloodFill(C.byref(grid), VERIFIED, to_start)
    if grid.flood[y][x] == 65535:
        return []
    route = []
    while grid.flood[y][x] and len(route) < 256:
        direction = lib.Maze_NextExploreDir(C.byref(grid), x, y, direction, to_start)
        if direction > 3 or not lib.Maze_CanMove(C.byref(grid), x, y, direction, VERIFIED):
            break
        route.append(direction)
        x, y = x + DX[direction], y + DY[direction]
    return route


def astar_route(lib, grid, start_x, start_y, direction, to_start):
    route = (U8 * 256)()
    ws, n, cost = PlannerWorkspace(), C.c_size_t(), U32()
    success = lib.Maze_PlanAStar(C.byref(grid), start_x, start_y, direction, to_start,
                                C.byref(ws), route, len(route), C.byref(n), C.byref(cost))
    return list(route[:n.value]) if success else [], cost.value if success else None


def dijkstra_route(lib, grid):
    ws, n, cost = PlannerWorkspace(), C.c_size_t(), U32()
    t = MazeTiming(7500 / lib.AuditConstants(0), 16000 / lib.AuditConstants(0), 650, 1100, 700)
    segments = (MazeSegment * 256)()
    ok = lib.Maze_PlanCorridorDijkstra(C.byref(grid), C.byref(t), C.byref(ws), segments, len(segments),
                                      C.byref(n), C.byref(cost))
    return ([s.dir for s in segments[:n.value] if s.kind == 0 for _ in range(s.cells)] if ok else [],
            cost.value if ok else None)


def persist(lib, grid):
    encoded = (U8 * 528)()
    n = lib.Maze_SerializePersist(C.byref(grid), encoded, len(encoded))
    loaded = Grid()
    assert n > 0 and lib.Maze_DeserializePersist(C.byref(loaded), encoded, n)
    assert loaded.size == grid.size and loaded.end_mode == grid.end_mode
    assert bytes(loaded.known) == bytes(grid.known) and bytes(loaded.walls) == bytes(grid.walls)
    return n


def plan(lib, grid, x, y, route):
    if not route:
        return None
    c_route = (U8 * len(route))(*route)
    result = PathPlan()
    ok = lib.MazePath_Plan(C.byref(grid), x, y, route[0], c_route, len(route),
                          7500 / lib.AuditConstants(0), C.byref(result))
    return result if ok else None


def names(result):
    return [NAMES[l.kind] if l.kind != 255 else "DIAG" if l.heading & 1 else "STRAIGHT"
            for l in result.legs[:result.count]]


def mode_grid_checks(lib):
    rows = []
    for size in (5, 6):
        goal = (size - 1, size - 1)
        zigzag = {(i, i, N) for i in range(size - 1)} | {(i, i + 1, E) for i in range(size - 1)}
        for kind, rule in (
            ("complete_open", lambda x, y, d: True),
            ("partial_verified_staircase_only", lambda x, y, d: (x, y, d) in zigzag),
            ("partial_gap", lambda x, y, d: (x, y, d) in zigzag and (x, y, d) != (1, 1, N)),
        ):
            grid = build_grid(lib, size, goal, rule)
            assert lib.Maze_FloodFillFrontier(C.byref(grid), OPTIMISTIC)
            frontier_origin = grid.flood[0][0]
            known = sum(grid.known[y][x] == 15 for y in range(size) for x in range(size))
            n = persist(lib, grid)
            if kind == "complete_open":
                assert frontier_origin == 65535 and known == size * size
            row = {"size": size, "map_fixture": kind, "known_four_edges": known,
                   "mode2_frontier_finite_from_origin": int(frontier_origin != 65535),
                   "mode2_frontier_distance_origin": frontier_origin, "persist_length": n,
                   "mode2_return_from_goal_cells": len(flood_route(lib, grid, 1, *goal, N))}
            for mode, out, cost in (
                (3, *dijkstra_route(lib, grid)), (4, *astar_route(lib, grid, 0, 0, N, 0)),
                (5, flood_route(lib, grid, 0, 0, 0, N), None)
            ):
                assert bool(out) != (kind == "partial_gap")
                row[f"mode{mode}_out"] = "".join("NESW"[d] for d in out)
                row[f"mode{mode}_cost_native_units"] = cost
                if not out:
                    continue
                assert follow(lib, grid, out) == goal
                back = astar_route(lib, grid, *goal, out[-1], 1)[0] if mode == 4 else flood_route(lib, grid, 1, *goal, out[-1])
                assert follow(lib, grid, back, *goal) == (0, 0)
                row[f"mode{mode}_return"] = "".join("NESW"[d] for d in back)
                if mode == 5 and (p := plan(lib, grid, 0, 0, out)):
                    row["mode5_smooth_motions"] = ">".join(names(p))
            rows.append(row)
    return rows


def path_checks(lib):
    rows = []
    fixtures = (
        (N, N, N, N, E, N), (N, N, N, N, E, S), (N, N, N, E, N, W),
        (N, N, E, N, W, S), (N, E, E, S, S, S), (N, E, N, E, N, E, N, E)
    )
    grid = build_grid(lib, 16, (15, 15), lambda x, y, d: True)
    by_kind = set()
    for side in (-1, 1):
        for fixture in fixtures:
            route = [d * side % 4 for d in fixture]
            p = plan(lib, grid, 7, 7, route)
            motions = names(p) if p else []
            by_kind.update(motions)
            if p:
                assert follow(lib, grid, route[:p.cells], 7, 7) == (p.x, p.y)
            rows.append({"route": "".join("NESW"[d] for d in route), "accepted": int(bool(p)),
                         "cells": p.cells if p else None, "sequence": ">".join(motions),
                         "length_mm": round(sum(l.length_mm for l in p.legs[:p.count]), 3) if p else None})
    for kind in range(2, 8):
        for side in (-1, 1):
            cfg = default_arc(lib, kind, side)
            trace, done = simulate(lib, cfg, "wheel_ideal_1ms")
            rows.append({"fixture": "core only", "motion": NAMES[kind], "side": side, "accepted": done,
                         "length_mm": round(float(trace[-1, 4]), 3),
                         "end_yaw_deg_ccw": round(float(trace[-1, 3]), 3)})
    return rows, by_kind


def main():
    with firmware() as lib:
        routes = mode_grid_checks(lib)
        paths, kinds = path_checks(lib)
    write_csv("PLANNER_GRID_CASES.csv", routes)
    write_csv("MOTION_TRANSITION_CASES.csv", paths)
    print(f"{len(routes)} grid fixtures, {len(paths)} path/core cases. Selected motions: {', '.join(sorted(kinds))}.")


if __name__ == "__main__":
    main()
