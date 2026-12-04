# Fault-aware Transition Auto Tuning V3

## Scope and protection

Experimental branch arc-debug only. Mode 3, high-speed profile (fast PPS >=4500),
production mode_menu_96m, Level 3 diagnostics. No automatic START, no writes to
calibration or geometry Flash, no changes to the default angular controller,
CHAIN_ALIGN, outgoing clamp or existing motion safety guards. Trial parameters
are RAM-only and one-shot, including baseline. Require locked idle motor, no
pending export, verified planned route and fresh explicit SPP Apply; START
within 120 s. Reset to defaults after each run, mode switch away or power cycle.
The new Dashboard and firmware must be used together.

Nominal normal entry 3.5 mm. Chained entry 2.5/3.5/4.5 mm; exit 7/8/9 mm.
Only eight combinations: extra chain+exit <=3 mm relative to baseline
2.5+7. The nominal reference is 93.1 mm fallback start minus 86 mm applied
offset, so reserve at least 4.1 mm in this arithmetic. This does NOT prove
physical clearance: earlier landmark entry, pose error, clamp loss and slip
may consume the reserve. 10/11 mm and (4.5,9) are excluded in this revision.
No automatic widening or automatic deployment. Actual geometric ground truth
and hardware validation remain required.

Commands: jT<entry10><chain10><exit10>; fixed two digits each. jQ; query.
jD; restore and disarm. ACK includes grid=3, armed, fast_pps, planned route CRC.
Firmware freezes fast PPS at Apply and verifies route CRC again before START.
Dashboard freezes acknowledged size/goal/end/base/fast PPS, profile and Level
3; checks CRC at every Apply and run. Physical maze and calibration must remain
unchanged; this is not a full physical calibration fingerprint.

## Operator procedure

1. Pull arc-debug. Build/upload **mode_menu_96m** (not diag_shadow).
2. Open matching classic_spp_dashboard.py, check STOP and locked idle motor.
   Select Mode 3. Apply verified maze, fixed goal/end, base PPS and fast PPS
   (7500 for this planned experiment). Use supervised controlled setup.
3. Apply diagnostic Level 3. Click New session ONCE. Wait for V3 geometry ACK.
4. Place robot at same centered pose, confirm START manually. Observe safety;
   stop immediately if necessary. Wait for result and export ACK.
5. Click Next / Apply. It scores the saved trace and proposes next candidate.
   If ARC_EXIT_POSE or ARC_YAW_LIMIT occurred with valid evidence, the
   candidate is excluded (even if earlier repeats succeeded). Inspect robot,
   maze, trace, clearance and calibration; if collision, unsafe or unclear
   fault, choose No and stop. Only an explicit confirmation enables the next
   proposal. Other failures, missing evidence, changed config/profile/route,
   disconnect or missing metadata block session. Do not start a new session
   just to skip a safety problem.
6. First test exit 7/8/9 at chain 2.5. Then test allowed neighboring exits
   (within 1 mm of best completed stage-1 exit) with longer chain. If no
   stage-1 candidate has three successes, test remaining bounded candidates.
   Maximum 24 runs, generally fewer. Each rank needs three valid successes;
   excluded candidates never win. Score = V2 dimensionless cost;
   ranking = mean cost + 0.5 sample standard deviation. No speed reward.
   Proximity/coverage regressions against first valid success exclude the
   candidate, pending review. Success with different executed arc route or
   step count is not comparable and blocks the session.
7. Search complete / No feasible candidate: save manifest and push logs.
   Restore defaults. Winner is an experimental candidate only; independent
   ten-run validation and physical clearance check required.

## Evidence

Each ARC_SUMMARY includes cfg as entry10:exit10:speed10:w10:alpha:kp100:kg100:
kh100:pwm:chained and start_fwd10. cfg is effective, not requested. V3 scorer
requires complete tagged trace, no UART/tick/drop errors, sequential arcs,
correct per-arc profile and completed chain. Failed trials require valid
evidence too; old V2 logs cannot enter V3 ranks.
- .arc_tune_v3.json: trial result, evidence status, cost, effective configs,
  endpoint metrics, transition rows, raw IR trends.
- .arc_effective_config.csv, .arc_transition_metrics.csv,
  .arc_transition_arcs.csv, .arc_ir_trends.csv; optional
  .arc_transition_metrics.png with phase durations, gyro and IR.
- .arc_pose_shadow.csv includes raw/clamped/applied offset, signed clamp
  loss and quantization loss. Invalid offset not treated as zero.
- Session arc_tuning_*.json includes fixed config, planned route CRC,
  records, candidate ranking and operator fault-review confirmation.
- Offline: python tools/arc_diag_transition.py path/to/run.csv

Transition = previous Exit + actual inter-arc Gap + next Entry, for adjacent
successful predecessor/candidate pairs with matching headings, adjacent
cell origins (advance along predecessor incoming heading), gap <=100 ms.
This is a short-chain proxy, not a physical collision detector. IR trends
compare same-turn endpoint samples with same nonzero wall mask, raw ADC
only. Local odometry remains an estimate, not continuous ground-truth pose.

## Verified evidence / remaining work

Independent CI run 47432837245 (#715, bad05e9): V3 native geometry parser,
host regression, SPP/arc diagnostics and both firmware builds PASS.
mode_menu_96m RAM 107356/131072, Flash 165816/262144 bytes. Static RAM
remaining 23716 B is not stack measurement. Legacy trace 04:26:19: 9 short
transitions, mean 93.874 ms, ARC10 to ARC12 L0 +1571 ADC, L45 +1461 ADC;
not eligible as V3 evidence. Full production regression still fails at
TAA_LATE (existing blocker). Final implementation at 0f96a6e: independent CI #717 (47433119469)
PASS native/host regression and both firmware builds; same RAM/Flash usage. No V3 GUI/hardware validation, no optimal geometry claim,
no Bayesian/adaptive controller or merging to giomuadongbac.
