# Diagonal recovery — Schema 5 test/acceptance

## Current decision

Keep SD45 and DS45 presets and Mode 5 planning. The existing System Test >
Motion Turn > DIAG option (9) uses the same Schema 5 test controller in
`mode_menu_96m`, shadow, and B0-B3 builds. `DIAG_TEST_RECOVERY` enables
standalone Mode 7 and the production Run Maze diagonal-straight controller.
B0-B3 remain independent opt-in Maze benchmark methods; shadow remains
non-controlling for Maze.
Default uses the same Cortex-M4F softfp build flags as the benchmark.
B2/B3 maze mode uses M2 experimentally; no hardware approval yet.

The native benchmark on commit 3f008636 (CI 47437519313) passed execution and
priority-sign invariants, all six firmware builds, and logger regression.
It did NOT pass the obstacle-pulse scenario acceptance:
540 total scenarios, 135 per variant, 45 without IR pulses and 90 with
repeated exogenous pulses. No-cue cases: 45/45 settled for every variant.
Cue cases: M0 0/90, M1 2/90, M2 2/90, M3 0/90 reached 509 mm; 0/90
settled for all variants. This synthetic pulse model is deliberately not
a calibrated optical/maze simulation. It does not establish collision rates.
Do not run repeated obstacle or Mode 5 trials on this basis.

## Existing DIAG panel

Build `mode_menu_96m` (default). Restart the Python dashboard after pull.
The B2 profile remains available for explicit experimental Maze comparisons.
ACK `DIAG,VALUES,...,schema=5,variant=2,chain=0,offset100=0`.

- M0 = Schema 4 arbitration, baseline cross gain.
- M1 = high cross gain 0.5 deg/mm.
- M2 = stateful Recovery with 0.5 deg/mm during Recovery.
- M3 = Recovery with an initial offset trigger. The shared Maze
  controller also applies lateral-error speed scheduling.
- IR checkbox selects B2 six-channel control when ON; OFF = no IR steering,
  front stop remains. Legacy Post Th/Kp have no effect in Schema 5 builds.
- Offset is RIGHT-positive, physical axle initial lateral offset relative
  to marked reference. Offset is a user measurement, not a sensor estimate.
- Mode 7 DIAG accepts 1000–8000 PPS. Firmware advertises this limit as
  `speed_max=8000` in `DIAG,VALUES`. The dashboard uses 4000 PPS for
  older Schema 5 firmware that omits the field. 8000 PPS is the wheel
  reference limit. Steering desaturation can lower the average requested
  speed. Maze Mode 5 benchmark has its own 4000 PPS limit.
- Chain=0: independent straight, initial offset +/-10 mm allowed.
- Chain=1: right SD45 and right DS45, chain=2: mirrored left.
- Chain requires centered start and speed >= preset 246.4 mm/s (~3300 PPS).
  90 mm approach and 90 mm exit are included; SD/DS geometry comes from the
  same ideal preset integration as planner. No map clearance check is
  available in standalone test. Use a measured, unobstructed fixture with
  stopping space, not an arbitrary maze start.
- At ARC boundaries, speed, heading, gyro, cross-track and IR/Recovery gates
  are enforced. A blocked transition is a failure, never an accepted run.

## Aligning with the original heading after avoidance

The 06:32–06:35 runs on 05/12/2026 exercised M2 at 4000 PPS over six
half-cells with real offsets. Four of 17 runs reported `DONE`. In
[06:35:20](../../logs/spp_runs/mode%207%20-%20motion%20turn/DIAG_6hc/20261205_063520_866000_COM5.events.txt),
Tracking resumed at +0.58 mm odometry cross-track and +1.52° yaw error.
At 1700 ms the robot had drifted to +1.27 mm and L45 triggered Avoidance
again. In [06:34:00](../../logs/spp_runs/mode%207%20-%20motion%20turn/DIAG_6hc/20261205_063400_998000_COM5.events.txt),
the mirrored heading error at release was −1.43°.

Recovery projects lateral error 75 mm ahead using the current heading
error. This tapers the turn as the axle approaches the reference line
and counters heading drift when it crosses. Return to Tracking requires
100 ms with lateral and projected errors each within 3 mm, heading
error within 1°, and gyro within 15°/s. Recovery begins after IR release
and caps heading correction at 5°. Production Mode 5 uses the same
100% Recovery scale and 65% Avoidance scale as Mode 7; B0-B3 keep their
original benchmark scheduling.
DIAG sidecars now include `rec_corr100`, the signed correction to the
heading reference in hundredths of a degree.

In a focused kinematic check with the IR clear, across four recorded
starting poses and motor lag of 20/40/80 ms, all 12 cases returned to
Tracking with absolute yaw error below 0.9°. The repeated-pulse
benchmark still had 0/90 settled for M2. Its fixed-input Schema 4 replay
flagged 37 timeout samples for M2, up from 7, because replay retains
the old trajectory while enforcing the stricter settling rule. Physical
acceptance of the new handoff is pending.

In the eight Mode 7 runs at 08:17–08:19 on the new firmware, four
reported `DONE`, two `END_NOT_SETTLED` and two `STRAIGHT_TRACKING`.
Seven Recovery → Tracking transitions had sampled absolute yaw error
at most 0.87°. The 08:18:01 run corrected yaw from −1.79° to −0.27°
between entry into Recovery and return to Tracking (250 ms). At 4000
PPS in the 08:19:27 run, gyro Z reached −84.71°/s during Recovery
with zero IR steering. The wheel differential still measured +314 PPS
while the reference had switched to −676 PPS. That run ended in
`STRAIGHT_TRACKING`. The logs establish neither a cause for the yaw
spike nor a qualification above 4000 PPS.

## Side protection while IR release is pending

The seven 08:27–08:28 runs on 05/12/2026 used 7500 PPS, eight half-cells,
M2 and zero configured offset. All seven finished with
`RECOVERY_TIMEOUT` before 4.5 s, so they hit the 300 mm recovery-distance
bound. The operator reported contact with the left wall. Absolute gyro Z
peaks ranged from 140.74 to 220.21°/s. At 08:28:03 the gyro peak was
+201.34°/s while the encoder differential implied −123.3°/s using an
84 mm wheelbase. A residual of this size is consistent with a disturbance
such as contact or slip. Gyro and encoder samples alone cannot identify
the side of contact or provide a collision count.

At 08:28:50, L45 reached 1965 ADC before the first strong IR correction.
At 1550 ms the controller was still in Avoidance but IR steering had
fallen to 0 PPS and total steering was −395 PPS toward the left. The
next sample recorded +160.38°/s gyro Z. The same return command appeared
in 08:28:21 and 08:28:37 while the release timer was still pending.

Avoidance now blocks commands toward the last unambiguous hazard side
until the existing 50 ms IR release check completes. A fresh opposite
cue takes over immediately, and conflicting cues clear the remembered
side. This gate applies to M2 and M3. The signed `hold_dir` is in
`DIAG_REC` and `MAZE,DB_SAMPLE`. A positive value protects the left
side and a negative value protects the right side. The unit regression
checks both signs, opposite-cue replacement and the exact release
boundary. Robot validation of this change is pending.

## Speed rebound after Recovery in Mode 7

Of eight 7000 PPS runs at 08:36–08:38 on 05/12/2026, the first two
reported `DONE`, one reached the endpoint with `END_NOT_SETTLED`, and
five reached `RECOVERY_TIMEOUT`. None of the sampled steering commands
opposed a nonzero `hold_dir`. In the 08:37:52 run the mean wheel command
rebounded from 4550 to 7000 PPS, then decreased to 4550 PPS again. At
1.700 s and 689.04 mm, during the second Recovery, gyro Z measured
+220.49°/s while the wheel differential implied −27.8°/s. The operator
reported contact in the six subsequent runs. The 50 ms gyro and encoder
samples show the yaw disturbance but leave its contact point and exact
timing unmeasured. The last run had no comparable large gyro residual.

Mode 7 DIAG now accelerates at 500 mm/s² when speed recovers from an IR
or Recovery slowdown. A 4550 to 7000 PPS command change takes about
366 ms at a constant target, versus 92 ms before. From rest and when
braking, the rate is 2000 mm/s². `resume_ramp=1` marks the slower return
in `DIAG_REC`. This addresses the speed rebound. Validation must also
check impacts that occur during Avoidance or Recovery before acceleration.

## Limit departure from the DIAG reference line

All eight 08:45–08:46 runs on 05/12/2026 used 7000 PPS, M2, and
`offset100=0`. None reported `DONE`. In 08:45:59 R45 reached 1065 ADC
when the axle was estimated just 1.37 mm left of the reference line.
The controller applied −315 PPS of steering, away from the right cue
and farther from the line. In the mirrored 08:45:30 case at 1.150 s,
the axle was 3.24 mm right of the line and pointed 3.44° right.
Avoidance was still commanding +331 PPS. These commands explain why
starting centered alone does not keep the robot on the line once a
wall or post produces a unilateral cue. The odometry does not measure
the distance to either wall.

For standalone DIAG M2/M3 with IR enabled, a command farther from the
reference line fades as the estimated outward position goes from
3 to 6 mm. The estimate uses the farther of the current axle position
and its projection 75 mm ahead along its current heading. Commands
toward the center keep their authority. At the recorded 08:45:30
sample, the projection is about 7.74 mm and the +331 PPS command
would be zeroed. `corridor100` records the applied scale in percent.
The 3 to 6 mm band is a control parameter. Physical clearance and the
effect of this change require validation on the robot. At 7000 PPS in
the kinematic simulation, all 15 no-cue cases settled before and
after the change. Both versions failed all 30 strong-pulse cases.

## Mode 7 front threshold and Recovery speed at 7000 PPS

With six-sensor IR enabled, standalone DIAG uses 60 ADC to assert
L90/R90 and 48 ADC to release them, both after two new scans. Front IR
steering still increases by 3.5 PPS per ADC above the new onset. The
reported Flash Wall Open baseline was 32 ADC for each channel at
calibration sequence 51. The existing Front Align stop guard remains
the reference for `FRONT_NEAR`. `DIAG,REC_START` reports `front_on=60`.

During Avoidance, confirmed hazards still use the 65% speed scale.
During Recovery, standalone DIAG returns to 100% of the selected speed
through the existing resume ramp and continues to correct heading.
For a 7000 PPS selection this is a 7000 PPS target subject to the
normal braking profile and per-wheel reference limits. Firmware logs
`recovery=2,scale100=100` in this state. The latest stored 7000 PPS
test logs had peak PWM 856‰ across all samples before this change.
The nine 09:16–09:18 runs at 7000 PPS recorded 2 DONE, 3 END_NOT_SETTLED,
3 RECOVERY_TIMEOUT and 1 STRAIGHT_TRACKING. All sampled Recovery states
had scale100=100, peak sampled PWM was 788 per mille across the nine runs,
and Avoidance remained at 65%. The slow resume ramp and corridor guard
are unchanged by this integration. Physical acceptance remains pending.

## Hardware acceptance sequence (pending physical operator)

1. First test in obstacle-free space, wheels safely clear for sign check
   only if necessary; then ground run with marked 509 mm reference and a
   clear stopping area. Chain 0, 4 half-cells, 2000 PPS, offset 0, M2,
   IR enabled. Verify stop and motor lock; abort if oscillation/incorrect
   signs. Measure actual endpoint independently.
2. Offset +/-5 mm, then +/-10 mm: set the actual measured initial offset
   before Apply. M0/M1/M2/M3 comparison if needed. No wall/post at this
   stage; do not interpret the odometry error as true error.
3. Only once a pose-dependent IR/geometry model or separate safe low-speed
   controlled hazard validation establishes a credible gate, test a post
   fixture. Begin one run at low speed with plenty of abort space; stop
   at any collision, recovery timeout, or incorrect steering.
4. Chain 1/2 in open space only, centered start, 3500 PPS, 4 half-cells;
   require SD45 and DS45 transition gates plus physical endpoint check.
5. Maze Mode 5 only after above tests and hazard response acceptance.

Do not recalibrate MPU/IR without evidence. Do not weaken safety guards to
improve DONE counts. All physical acceptance remains pending.

## Logging

The dashboard writes legacy DIAG CSV plus a companion events.txt under
`logs/spp_runs/mode 7 - motion turn/DIAG_4hc/`.
The sidecar contains DIAG,START, REC_START, DIAG_REC samples, CHAIN_PLAN,
REC_RESULT, RESULT. Stage 0=approach, 1=SD45, 2=DIAG, 3=DS45, 4=exit.
Cross100 and err_cd are right-positive odometry and heading errors.
REC_RESULT pose is at stopping decision, not independently measured
final pose after braking. Use video/physical ruler for ground truth.
The log sample period is 50 ms; no claim of 1ms measured reaction timing.

Offline: `python tools/diagonal_recovery_bench.py`.
Artifacts: results/diagonal_recovery_bench/{simulation,summary,replay,replay_summary}.csv.
Open-loop replay uses 282 samples from three actual schema4 runs; synthetic
motor lag 20,40,80 ms is a sensitivity sweep, not an identified motor model.

## Outstanding

- All software changes are experimental; hardware Task 04 pending.
- Strong/prolonged IR pulses still cause tracking-limit violations.
  Further work must examine avoidance angular envelope and pose-dependent
  hazard release before repeated maze trials.
- Earlier broader CI 47436937569 and 47436937513 also failed in
  turn_arc_approach_native_test.py (TAA_LATE), front_align_native_test.py
  (distance assertion) and maze_arc_native_test.py (unused now parameter).
  These are outside the focused diagonal suite; not claimed resolved.
- No changes to arc-debug, ARC presets, wheel gains or B3 calibration gate.

## Production Run Maze integration

The default profile uses M2 via `DB_DiagTestStep` on every odd-heading
straight leg in `step_smooth_path`. Current planner enters smooth paths
only in Mode 5. Mode 7 and production Maze share the 1 ms resume ramp,
60/48 ADC front threshold, Recovery speed scale, projected cross-track
correction, hold direction and corridor taper. TurnArc presets, map clearance,
front stop, route planner, Flash formats and per-leg speed profile are retained.
B0-B3 keep their original opt-in restrictions. `MAZE,DB_SAMPLE` additionally
reports `resume_ramp` and `corridor100`. Hardware acceptance is pending;
2/9 DONE at 7000 PPS in Mode 7 is not a Speedrun qualification.

Speedrun limits the sum of diagonal straight legs in each smooth path to
three diagonal cell pitches (about 764 mm). The sum includes both diagonal
straights when a DD90 joins them. The planner applies the cap before checking
clearance and can choose a shorter route prefix that ends at a cell center
with a cardinal heading. [Native planner regression](../../tests/regression/maze_path_native_test.py)
