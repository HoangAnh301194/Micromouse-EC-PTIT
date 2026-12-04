# Turn Arc Geometry Auto Tuning V2 — supervised experiment

## Scope

Mode 3 only, production `mode_menu_96m`. Keep the existing angular controller,
safety guards, CHAIN_ALIGN, LC calibration, Flash layout, outgoing clamp and
default 3.5/2.5/7 mm geometry unchanged. No automatic motor START, no writing
calibration or optimum to Flash. Experimental parameters are RAM-only and
revert after each Mode 3 result or power cycle. Non-defaults require Level 3,
fast_pps >= 4500, a recent Apply (120 s), and SPP START, not a physical key.
Existing geometry/arm/clearance guards remain; the bounded grid is not proof
of safe physical clearance.

Do not use the high-RAM diagonal shadow profile for this experiment. Production
regression previously failed TAA_LATE; no changes to that test or controller
were made to conceal it. Hardware/GUI qualification is still required.

## Operator procedure

1. Pull arc-debug, build and upload mode_menu_96m. Launch the matching
   `python tools/classic_spp_dashboard.py --port COM5` (adjust COM).
2. With motor outputs locked, verify SPP, STOP, geometry ACK and calibration.
   Select Mode 3 and apply the same verified map, goal, End=1, speeds and
   calibration for all trials. Use a clear controlled test setup. A changed
   route invalidates the comparison. Do not change the speed mid-session.
3. Apply Arc Diagnostic Level 3 and wait for acknowledgement.
4. Click New session. It proposes baseline 3.5/2.5/7 mm; wait for geometry
   acknowledgement. Place the robot at the same start pose. Confirm START.
5. After the run, wait until the binary export is saved and ACK clears
   pending. Click Next / Apply. The app automatically scores the saved
   evidence and selects the next candidate. Repeat, with physical supervision.
6. Any failed run, inconsistent parameters, incomplete data, changed route
   or worsened proximity proxy pauses the session. Review; do not bypass
   guards. Restore defaults returns to ordinary Mode 3. Use STOP if unsafe.
7. After 18 valid runs the JSON report ranks configurations by mean cost and
   standard deviation. It never applies the winner automatically. A separate
   independent validation set is needed before acceptance.

Grid: normal entry 3.5 then 3.0 mm; chained entry stays 2.5 mm; exit 7,8,9 mm.
Each candidate is repeated three times, baseline first. Restore defaults
requires an idle robot and no pending export. The firmware rejects arbitrary
values. For ordinary Mode 3 START the matching dashboard requires baseline ACK.
The session JSON is saved under logs/spp_runs. Restarting the app does not
automatically resume a previous experiment; use its report for offline review.

## Output

- Per run: existing diagnostic files, `.arc_tune_score.json`,
  `.arc_pose_shadow.csv`, optional `.arc_tune_pose.png` (matplotlib).
- Session: `arc_tuning_<timestamp>.json`, trial files, score breakdown,
  next candidate and final ranking. Click Next / Apply once after last run
  to produce the final report.
- Host-only identification:
  `python tools/arc_diag_tuning.py --identify logs/spp_runs/maze_runs`
- Host-only scoring:
  `python tools/arc_diag_tuning.py path/to/run.csv`
  (untagged legacy runs descriptive only, never candidates).

Dimensionless score = 0.25*yaw_RMS/1.5deg + 0.25*gyro_RMS/45dps +
0.20*forward_RMS/5mm + 0.15*unretained_offset_RMS/3mm +
0.15*mean_positive_normalized_side_IR/2. Lower is better.
These scales and weights are engineering choices, not calibrated truth.
Time and distance-limit fraction are reported separately. No speed reward.
A candidate is not admitted with missing/duplicate trace evidence, failed
arc, inconsistent route/configuration or side IR >=3900. Baseline three
valid trials required; later trials pause if wall coverage falls below
80% of baseline minimum or peak normalized proximity exceeds baseline
max by 0.5. Those thresholds are conservative proxies, not safety certification.

Shadow pose uses 20 Hz encoder/MPU local integration and interpolated arc
endpoints; assumed initial center is not measured. Cross-track and progress
relative to grid centerlines are descriptive only. Raw ADC is not a distance,
and a wall mask does not certify clearance. No pose feedback to motor control.

## System identification evidence

Independent CI run 47425881798 (70a9567) used four measured 1 kHz traces.
Whole-run holdout, first-order discrete rate response with input delay:
delay 17 ms, T 29.13–32.34 ms, gain 1.708–1.920.
One-step RMSE 1.585–1.842 dps; recorded-input rollout RMSE 7.31–11.67 dps.
The model is exploratory, fit from closed-loop selected transition windows,
not an independently excited plant. No offline geometry optimum, new
controller or Bayesian proposal can be trusted from this rate-only model.
Use the grid to gather measured parameter-response data before further
optimization. Adaptive Turn Arc and physical pose ground truth remain future work.

Previous independent CI passed; see the latest arc-diagnostic workflow for
current commit results. GUI interactions and experiments have not been tested
on the real robot by this implementation.
