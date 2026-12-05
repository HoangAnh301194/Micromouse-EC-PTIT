# Arc Motion Diagnostic V1 — feature branch status

Branch: `arc-debug`. Base: `2cb1b65` on giomuadongbac.

**Engineering build, not hardware-qualified. Do not merge while full CI is red.**

## Use with Maze modes 2–5

- Reset defaults to OFF; always retain the extended 20 Hz Maze CSV.
- In Classic SPP Dashboard select the Maze mode, choose level 0–3, and apply it before START.
- 0: extended maze telemetry; 1: per-arc summary; 2: also 200 Hz debug; 3: also 1 kHz transition windows.
- Finish or STOP normally. High-rate binary export begins after output lock; no high-rate CSV over Bluetooth during motion.
- START is rejected while a Maze export is pending. Retry export if CRC/sequence/count checks fail, or explicitly cancel it. ACK follows verified host file save. Do not reset the MCU before exporting RAM.
- Dashboard automatically invokes offline analysis. Install matplotlib to generate PNG; CSV/JSON/Markdown analysis otherwise works without it.
- Offline replay: `python tools/arc_diag_analysis.py path/to/maze_run.csv`.

## Data contract

20 Hz Maze CSV adds cumulative run-relative encoder counts, arc ID, phase, wall mask and steering mode. Existing dl/dr remain leg-local. Older rows have blank optional columns, not fabricated values.

Arc summary: per-arc entry and exit, phase tick counts, absolute peak gyro, terminal error, profile tracking peak, IR at entry/exit, PWM cap ticks, lateral validity/age, geometry and offset fields where available. Geometry is not defined for all smooth-path motion primitives. Core exit reason: see TurnArc_ExitReason in include/turn_arc_core.h. A successful distance-limit exit is distinguishable from yaw/rate convergence.

Binary V1: magic B5 A7, little endian header, run ID, monotonic packet sequence, CRC16; BEGIN declares counts, END confirms sequence. Sample sizes: 32 and 64 bytes; transition windows store 50 pre and up to 50 post ticks. Trigger tick is included in prehistory. Early stop/short prehistory is marked as a partial capture, separate from transport integrity.

Reason mask: 1 exit, 2 entry, 4 wall change, 8 PWM saturation onset, 16 CHAIN_ALIGN, 32 short-gap arc handoff candidate, 0x8000 failure. Normal slots retain chain candidates above entry/exit above auxiliary events; overlapping triggers of the same class merge into the active window. Faults have two reserved slots. No capture can retain unlimited windows.

Flags (fast sample): bits 0–2 raw wall mask; bit 3 IR read valid; bit 4 MPU valid; bits 5–6 fresh IR/MPU; bit 7 failure. Debug valid: bit 0 lateral, 1 geometry, 2 rate reference, 3 wheel references, 4 integrated profile yaw reference, 5 steering; bits 6–7 saturation at absolute 1000 permille. Field reserved stores signed yaw reference centidegrees encoded as uint16 when bit 4 is set; never interpret without that bit.

## Budget / benchmark

AD_Trace native sizeof: 46,504 bytes (main payload 44,800, plus prehistory and metadata). The ring is static and shared by the maze observer; no dynamic allocation. Timestamp is MCU micros. Runtime recording is bounded; never formats text in the new trace ISR path. Actual capture at 1 kHz must be checked against tick timing and fresh sensor bits, not merely assumed from the nominal tick.

ARC_PERF reports measured maze-section ticks, elapsed microseconds summed/max, intervals >1.5 ms and outside ±50 us, and UART queue/drop/overrun statistics. This is a **maze-section** measurement, not a full TIM11 ISR or whole-CPU measurement. Compare all four levels under the same test course. The 2% overhead target and stack margin still require hardware data.

Output files: existing .csv and .events.txt; .arc_summary.csv; .arc_debug.csv; .arc_transition.csv; .arc_transfer.json; .odometry.csv; .performance.csv; .arc_analysis.json/.md; _arc_plots/ PNG. Only files supported by available data are generated.

## Outstanding scope / limits

- Mode 7 Motion Turn has its existing logger only, not the shared high-rate diagnostic integration.
- 200 Hz capture retains a rolling recent arc region, freezes on fault; a complete earlier chain is not guaranteed when later activity overwrites it. No additional full buffer is allocated without a RAM budget decision.
- Odometry is an estimate from encoder/MPU, not measured ground truth; 20 Hz gaps are flagged. No exact nominal geometric arc trajectory or physical lateral correction feasibility inferred without further reference and calibration data.
- Full TIM11/sensor/stack high-water benchmark and real SPP export/STOP/START tests require the board. Native regression does not qualify physical motion.
- Existing production regression fails at turn_arc_approach_native_test.py TAA_LATE expectation. Do not modify motion control or its test merely to hide the failure. Independent diagnostic CI compiles and tests the added modules.

## Hardware gate

First run motor locked, verify no unexpected output and export integrity. Then one left/right ARC90, two alternating, two same direction if course permits, four/six arc chains, then Modes 2/3/4/5. Compare OFF/1/2/3 with same speed/settings; log timer intervals, fresh sensor flags, UART losses, stop response, stack margin and completion. Preserve raw logs. Do not change control gains or Flash calibration in this diagnostic phase.
