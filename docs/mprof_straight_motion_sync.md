# MProf motion parity — P0 Straight (first stage)

Base `abd7f55`. This change synchronizes the reference generator for the **MProf** Double Wall corridor and MazeRun STRAIGHT, not their complete state machines or all motion classes.

## Common execution and boundary

Both call the same portable `straight_motion_core.h/.c` functions:
- `StraightMotion_WallMask`: same L0/R0 acquisition hysteresis (on threshold reduced by 1/5 of band), five 1 ms debounced checks.
- `StraightMotion_Steer`: DW wall/gyro at 1 kHz, same profile cap at actual PPS, SEARCH 1.45 / FAST/SPEED 1.6 common wall gain, yaw counter-pull, 10-tick steering transition slew. Heading target is fixed to the leg heading, with gyro hold for no wall. Double Wall no longer adapts yaw target during an MProf leg.
- `StraightMotion_References`: shared physical stop envelope based on remaining distance and 5200 PPS/s upward slew, shared startup ramp, wheel desaturation, SEARCH terminal 380 PPS, FAST/SPEED 480 PPS. Arc approach/fast route lookahead still supplies an explicit preplanned envelope from MazeRun; no duplicate normal corridor ramp. Maze entry from previous arc seeds measured speed.
- `StraightMotion_FrontGate`: same front near/end/fault conditions; caller still decides whether to brake, align, or report an endpoint. Double Wall uses FA only when enabled and calibrated.
- `StraightMotion_LCStep`: same fresh scan condition, 2 ms call cadence, same bounded +/-12 mm accumulated correction and invalid-sample protection. Maze additionally reanchors its map/arc virtual origin; test corrects only its corridor target.
- `DriveBase_StepStraightPPS`: same MProf body velocity/yaw control, inverse dynamics, VM compensation, explicit gyro and output mixer. Only an armed approach can supply the extra lateral hook. Motor safety guards remain independent.

Inputs must match for a numerical comparison: same MProf firmware, selected Flash profile, actual PPS, gains, initial pose/heading, start/end boundary conditions, IR calibration and center reference, wheel/gyro measurements and LC calibration. Test mode's local wall-center calibration is still allowed; MazeRun uses its calibrated center reference. The standalone gyro-off checkbox is an intentional wall-loss diagnostic; MazeRun always uses gyro heading fallback. Default Maze speeds still come from Base/Fast PPS, not from the test profile's speed unless the operator sets matching PPS. The chosen profile caps and actual speed are printed by both modes.

## Telemetry

`DW,STRAIGHT_CFG` and `MAZE,STRAIGHT_CFG` include law=SHARED_MPROF_V1, profile ID, actual cap and speed. Double Wall `DW_CSV` ref_l/ref_r now report the actual post-envelope/desaturation reference, not raw DW target. `DW,STEER_SWITCH` and `DW,LC_REJECT` with `DW,LC_CONFIG` recorded in new per-run .events.txt sidecar; Maze analogous records already exist. Reopen Dashboard from updated checkout.

## Acceptance

1. Native parity test on SEARCH/FAST/SPEED, all four masks, shared gyro switch, rise limit, endpoint guard, LC duplicate scan and bad input. The test confirms both actual wrappers reference shared functions; replay is at the shared core, not HIL.
2. On robot: calibrate/save LC after last IR calibration; confirm enabled=1. Test SEARCH with 1130 PPS, 5 cells, same cap/profile as Maze Mode 2 at 1130 PPS, gyro fallback on. Compare measured PPS, actual wheel references, mask switches, LC correction, position error measured on floor. Repeat FAST/SPEED only at matched Maze PPS in safe corridor.
3. Run Maze straight-continuation and compare center-crossing slowdown; near an arc or end alignment expect legitimate task-boundary differences. Verify no new FRONT_TOO_CLOSE, no loss of wall tracking, correct final pose.
4. Do not claim same complete motion yet: Pivot, FA transition, standalone SS90E/F approach/handoff, and diagonal path still need separate shared-executor work. Legacy non-MProf execution remains on old paths.

No hardware motion or Flash write performed on cloud.
