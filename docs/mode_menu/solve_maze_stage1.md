# Solve Maze – Stage 1 (C99 core only)
Target: `HoangAnh301194/Micromouse-EC-PTIT`, `giomuadongbac`.
Remote baseline inspected: `874299eb22db50a49b750d0e87a0831966756bcb`.

## Files and host test
- `include/maze_core.h`, `src/maze_core.c`: grid, flood fill, exploration direction, convergence criterion, verified corridor Dijkstra, MAP1/MZP1 serialization.
- `tests/regression/maze_solver_native_test.py`: host regression.

Run `python tests/regression/maze_solver_native_test.py` from the repository root with GCC available.

Observed host output:
```
PASS boundaries, symmetry, unknown-edge rejection
PASS explore/return 5x5, steps=18, U-turns=1
PASS explore/return 16x16, steps=30, U-turns=1
PASS verified Dijkstra, corridor merging, output capacity
PASS longer corridor beats shorter zig-zag
PASS front-align ordering and exact estimated cost
PASS MZP1, MAP1 conservative fallback, corruption rejection
MazeGrid=1290 bytes; planner scratch=10240 bytes
```

## Design decisions
- `walls[y][x]`, `known[y][x]`, `visited[y][x]`, `flood[y][x]`, north is +y. Unknown edges can propagate optimistic flood but actual motion candidates must have a verified-open immediate edge; caller must observe local edges and mark visits before choosing the direction.
- `Maze_IsOptimalConverged` updates `solved_flag` and leaves the flood field in VERIFIED mode. Recompute the appropriate flood after calling it before choosing exploration directions.
- `MazeGrid` is 1,290 bytes on host; separate planner workspace is 10,240 bytes. Caller allocates workspace and output statically and calls planner only from main context. Neither allocation nor hardware driver is inside the core.
- `MazeSegment.dir` is the target heading for pivot and the travel heading for straight; caller must distinguish kind. Each graph transition is a pivot if needed, a stop-to-stop straight, and front alignment if the destination faces a wall. Estimated time includes alignment with `align_ms`. No turn arc.
- `MZP1` header: magic [0..3], version [4], size [5], rectangle [6..9], end mode [10], solved [11], explore_runs uint16 little-endian [12..13], reserved zero [14..15]. Then walls and known row-major bottom-first. Old MAP1 imports wall bits only as verified, zero bits stay unknown; invalid boundary/asymmetry is rejected. No visited or speed persisted in this version.
- `solved_flag` means equal finite verified/optimistic cell distance, not merely existence of a verified route; Mode 4/5 preflight should test the verified route independently.
- Frontier is a tie-breaker only. It does not guarantee Adachi convergence in all mazes during one goal-return cycle; a full frontier policy needs the coordinator.

## Verification and integration blockers
Host C99 with gcc -std=c99 -O2 -Wall -Wextra -Werror: PASS for the provided scenarios. No PlatformIO build, existing regression suite, MCU integration or physical run verified for this change. No motor or pin changes. Stage 1 is not deployable Solve Maze firmware.
- Mode 3 decision coordinate 125–145 mm should be measured from previous cell center; check braking distance, IR sampling latency and scheduler deadline. Fall back to stopping before the decision deadline.
- Speed fields are absent from MZP1 header; agree on a versioned format or separate configuration storage.
- Verify flash diagnostic interoperability, IR detection, emergency stop, ISR/main exchange, autonomous resources and SPP UI/logger before physical testing.
