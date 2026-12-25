# Type6-inspired timed ARC qualification (2026-12-23)

Local experimental branch: `tmp/type6-timed-arc-20261223`. Source snapshot from
the active phys-modeling worktree; do not merge the entire snapshot over other
concurrent edits. No automatic deployment. The ordinary `mode_menu_mprof`
MazeRun still uses the existing measured turn law. Only Mode 7 standalone ARC
uses the new time law in `mode_menu_mprof_timed_arc`.

## Map-specific scope

Input: `maze_16x16_20261223_123017.map`, 16 x 16, goal (7,7)-(8,8), end_mode=1,
complete=0. Native Maze_FloodFill + Maze_NextExploreDir and MazePath_Plan on
ASCII walls as supplied: 72 cardinal edges outbound to (7,7), 72 return.
19 smooth path chunks at 5033 PPS, 23 diagonal straight legs, 38 cardinal
straight legs within those chunks. Arc counts: SD45 R3/L4; DS45 R4/L13;
SD135 R9/L3; DS135 R0/L2; DD90 R3/L1. Cardinal fallback turns remain.
SS180 is included despite not being selected in this specific model.
Incomplete map status means the physical route is not certified.

## Timed profiles

All eight enum kinds and both directions, normalized raised cosine with
0.30 rise, 0.40 plateau, 0.30 fall, analytic integral 0.70. Table is
101 x 2 x uint16 in Flash (404 bytes); no trajectory array in RAM.
Peak rate also bounded by configured angular acceleration.
The mode keeps measured ENTRY/EXIT, yaw/gyro checks, front and position
guards; planned yaw error correction is bounded, no IR wall PID mid-turn.

| Kind | v mm/s | peak deg/s | alpha deg/s^2 | entry mm | exit mm | ideal local fwd mm | ideal local left magnitude mm | curve time s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| SS90E/F | 320 | 347.8 | 7500 | 3.5 | 4 | 74.5 | 75.2 | .370 |
| SS180 | 273.3 | 181.5 | 1100 | 5.17 | 5 | 0.0 | 179.9 | 1.417 |
| SD45/DS45 | 246.4 | 244.5 | 4917.8 | 26.59 | 15 | 94.9 | 34.6 | .263 |
| SD135/DS135 | 225 | 263 | 1896.7 | 11.8 | 10 | 47.4 | 110.4 | .733 |
| DD90 | 230 | 315.5 | 4094.3 | 22.28 | 5 | 78.6 | 61.6 | .408 |

For SS90, the modeled start distance from the previous cell center is 105.5 mm
so center-relative fwd is about 180 mm. This is not the production fallback
115 mm entry, and must not be silently substituted into live MazeRun.
For diagonals the listed displacement is in the incoming heading frame,
not the projected outgoing-cell offset. Fitted to existing path model
endpoints within 1 mm in ideal native test. SS180 targets 180 mm lane pitch.

## P0 doorway proof

Independent proof of 3 fresh samples below calibrated L0/R0 falling threshold
and filtered open gate, resets when wall seen; no diagonal-only bypass in
SS90 MazeRun. Landmark edge itself is optional on the existing encoder
fallback. Failure at approach travel limit with no proof logs
TURN_SIDE_CLOSED, uses existing abort path. Existing LC re-anchors center
and arc origin, and measured entry lateral offset corrects outgoing
odometry. No new unvalidated IR correction inside the curve or new
diagonal doorway threshold; use existing calibrated approach for Mode 7.

## Acceptance sequence

1. Build (no upload): `pio run -e mode_menu_mprof_timed_arc`.
2. Mode 7: select each kind and direction, manually position a safe clear
   course with known marks for entry and exit. First try low-speed/clear
   setup; do not start on a crowded maze. Verify TURN,TIMED_CFG values
   and use approach mode if testing a known physical entry at cruise.
3. 5 samples per kind/direction (80 total): check yaw <=1.5 deg, no
   guard failures, gyro <=45 deg/s at accepted exit; record actual pose
   against a physical reference, speed/PWM/headroom and entry/exit timing.
   SS90 target local fwd 70-80 mm, out 70-80 mm; with external start
   anchor 105.5 mm center fwd 175-185 mm. Other kinds require measured
   endpoint within proposed 10 mm of table target.
4. After individual acceptance, test L-R / R-L / L-L / R-R, keep chain cap
   3 until measured. Then integrate timed controller and fitted entry
   anchor into MazeRun and regenerate Mode 5 path geometry together.
   Never raise chain cap, remove guards, or claim real-floor acceptance
   based on ideal model only.

Native results: gate (fresh-only reset) and 16/16 ideal profiles PASS;
MazePath regression PASS; TAA regression synchronized to snapshot's
new entry 115 mm & travel 420 mm and PASS. Both MProf builds PASS;
experimental RAM 115880/131072 and Flash 217884/262144 bytes.
