# Unified calibration — Mode 1
Calibration is now a submenu (Mode 2–7 retain their numbers). Mode 7's older Calibrate + Run tests remain available for regression, not prerequisites for this hub. All hub options keep motor outputs locked; no motor command is issued.

## Controls
On OLED: short PA0 / N = browse; long PA0 / K = select; second hold/K or G = start selected item. Stop/P cancels the active hub capture; in a manual sweep R (Retake) discards the selected case's RAM traces only, then G starts again. On the Classic SPP Dashboard click Calib Mode 1, choose an item in the right-side Calibration pane, Select, then Start/Save. Back returns to Main. During a capture, do not change modes.

| Option | Setup | Result |
|---|---|---|
| IR WALL/OPEN | stationary, wall on three sides, then open space as prompted | six-channel wall/no-wall thresholds in Flash |
| MPU Bias | stationary, no touch, wait warmup + 4000 samples | validated gyro Z bias, Flash record; boot still performs fresh bias calibration |
| Side Center | axle centered in a two-side-wall corridor | 150 samples, median L0/R0, quality checks, Flash tied to current IR sequence |
| Front Center | axle at center of cell facing end wall, perpendicular | 150 samples, median L90/R90, wall thresholds from IR calibration, existing FA Flash record |
| Post Sweep | isolated posts on both sides, no full wall | 3 manual passes |
| Wall Lost Sweep | continuous wall at start, open at end on both sides | 3 manual passes |
| Wall Enter Sweep | open at start, full wall at end on both sides | 3 manual passes |
| Save LC | all 9 successful passes acquired under same IR calibration | fit, validate, save LC record |
| Cal Status | no motion | IR, MPU, side/front references, LC, captured pass counts |
| Back | — | Main |

Order: IR WALL/OPEN -> MPU Bias -> Side Center -> Front Center -> 3x Post -> 3x Wall Lost -> 3x Wall Enter -> Save LC. Recalibrate front reference when redoing IR; the older FA record format has no IR-sequence linkage. A new IR sequence invalidates the saved Side Center and LC records. Do not erase Flash to retry; failed fit retains the previous committed record. Encoder scale remains 2410 counts/180 mm. For independent verification measure physical travel with a ruler; calibration does not estimate wheel scale or track width.

## Manual longitudinal sweeps
Use a straight 180 mm reference interval between consecutive cell boundaries. Align the wheel axle to x=0 at the beginning; mark x=180 mm on the floor independently of encoder readings. On the chosen lane arrange symmetric geometry on the left and right: isolated post only, full wall ending, or full wall beginning. Use a guide/marks to maintain centered heading. No motor power needed; keep motor VM off if practical while leaving MCU, encoder and IR powered. Select the case, press G, wait for LC_CAL,START (the firmware zeros relative encoder coordinates after a 1 s settling interval), then push slowly forward at about 30–80 mm/s without reversing, stopping at the physical 180 mm mark. The firmware accepts samples near the expected travel endpoint only if stationary for 300 ms and checks yaw (5 deg), wheel disagreement (6 mm), speed (120 mm/s maximum), timeout, coverage. It cannot independently certify physical endpoint or centeredness: operator must check both. If needed stop, reposition to the starting mark and repeat. Successful capture logs LC_CAL,RESULT,reason=DONE. Collect all three repetitions for each geometry without rebooting; Retake clears a single case. If any side has bad signal, redo capture; never invent a value.

LC_ManualFit uses 2 mm spatial bins, raw ambient-subtracted L0/R0 (not EMA), separate thresholds per side, robust minimum peak separation and open floor. It replays the same hysteresis semantics as the runtime LC state machine and requires exactly one correctly classified event per trace, crossing within 90–165 mm, and <=8 mm spread across the three traces. Candidate positions are the median of interpolated crossings. No forced rounding: baseline Wall Enter is 120 mm; saved positions come from measurements. Select Save LC only after successful passes. The default delay 1 ms and gate parameters are retained; manual low-speed fits do not identify speed-dependent lag.

Flash LC record is CRC-protected, versioned and bound to IR sequence. Run Slow and Double Wall read it before motion, emit LC_CONFIG src=FLASH on success, use existing baseline only when no LC record exists, disable LC on invalid/stale record. They do not silently overwrite it. Runtime still gates corrections and Run Slow clamps longitudinal correction to +/-15 mm per segment. Runtime coordinate x_enc_mm = avg_counts * 180/2410 + 90 at a center start; calibrated landmarks use the boundary-origin coordinate.

CSV and event sidecars: logs/spp_runs/calibration/longitudinal/{post,wall_lost,wall_enter}/. Raw six-channel ADC, relative counts, x100 (0.01 mm), yaw_cd, labeled case and repetition; firmware capture ~100 Hz, SPP telemetry up to 50 Hz. CALH,LC_VALUES reports thresholds and xpost100/xlost100/xenter100 for each side; CALH,LC_SAVE,status=0 confirms Flash write. Inspect log and independent physical reference before enabling high speed. Synthetic tests establish software behavior, not physical calibration quality.


## Experimental diagonal manual sweep (Mode 1)

This is data capture only: existing IR/MPU/DW/FA/LC Flash records and Speedrun steering are unchanged. No fitted profile is applied to the robot yet.

- Select **Diag F 0**, **Diag F -5**, **Diag F +5**, **Diag F -10**, **Diag F +10** (or the corresponding **Diag R** choices). F/R are operator labels for the two directions along the same physical diagonal corridor: in both cases orient the nose in the direction of travel and push forward. Offset sign is relative to the robot: negative left, positive right.
- Mark the wheel axle start and end at 764 mm apart on a straight 45-degree diagonal, with the same geometry/landmark phase for each run in a direction. Use a guide that does not reflect IR. Ensure the complete robot clears walls/posts at every offset; do not force a collision. Mark offset and heading independently; firmware cannot measure actual lateral offset.
- Keep motor outputs locked; preferably disconnect motor VM while MCU, IR, encoder and MPU remain powered. Check IR WALL/OPEN and MPU calibration first.
- Select the desired option, then press Start / G (or hold KEY again). Keep still for one second; wait for DGC,START, then push slowly, approximately 30–50 mm/s, without turning or reversing. Stop at the physical end marker and hold for at least 300 ms. Stop/P or KEY cancels; aborted data is retained for diagnosis. Retake/R starts another attempt after repositioning.
- Repeat each geometry at least 5 times. Start with F 0 and R 0 to verify placement and logger. The attempt number increments per label during the MCU session; the timestamp filename remains unique after reboot.
- Firmware checks yaw deviation (3 deg), wheel disagreement (6 mm), reverse motion (>2 mm), speed (>100 mm/s), stale IR and timeout (45 s). DGC,END contains samples, drops and max_gap100. DONE requires at least 100 transmitted samples, no rejected TX frames, maximum sampled distance gap <=5 mm, and endpoint/stationarity checks. DONE does not independently certify correct physical offset, yaw alignment or landmark phase.
- Live plot in the existing Calibration panel displays six EMA channels against encoder distance. CSV preserves raw uppercase L0/R0/L45/R45/L90/R90 and EMA lowercase l0/r0/l45/r45/l90/r90, relative counts, s100 (0.01 mm), yaw_cd (relative, 0.01 deg), gz_cd (0.01 deg/s), scan, direction and offset. 25 Hz nominal logging allows both raw and EMA channels at 115200 baud; actual sampling/transport must be checked on hardware.
- CSV and events: `logs/spp_runs/calibration/diagonal/{forward,reverse}/offset_*_mm/`. Do not use incomplete or failed sweeps for profile fitting.

Offline analysis (run from repository root):
```sh
python -m pip install matplotlib
python tools/diagonal_calibration_analysis.py
python tools/diagonal_calibration_analysis.py --raw --out results/diagonal_calibration_raw
```

The script saves one overlay per channel/direction and a summary.csv with software quality flags, coverage, maximum gap and peaks. By default plots exclude invalid runs; use --include-invalid to inspect failed runs (dashed lines). Analyze repeatability, phase and sensitivity before selecting a measurement model. No automatic Flash save or control changes in this phase.
