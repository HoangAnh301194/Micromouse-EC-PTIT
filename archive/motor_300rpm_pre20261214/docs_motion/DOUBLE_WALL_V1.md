# Double Wall V1 — staged implementation

Stage 1 adds a pure C controller only. It is deliberately not wired to the
motor, menu, SPP or Flash yet. The default configuration is Kp=200, Ki=Kd=0,
120 PPS correction, 50% of 850 PPS, 3 cells. Configuration bounds are
preliminary: 42–100% base speed (at least 350 PPS), 1–15 cells, Kp/Ki 0–1000,
Kd 0–100, cap 0–400 PPS. The symmetric mixer additionally limits correction
to 45% of base and the 1100 PPS wheel ceiling. Invalid inputs reset output.
The caller must enforce valid/fresh IR, wall presence, reset on transitions,
and motor ownership. This module alone is not a motion safety controller.

Native test: python tests/regression/double_wall_native_test.py

Pending: center capture and persistent reference, wall-state management,
runtime safety, OLED menu, SPP parameters/CSV/plots, firmware build and
physical acceptance. Do not use this commit as evidence of runnable Double
Wall motion.

## Stage 2 firmware trial (not qualified)
Menu pages 5/6 IR/DW. N/K browse/select, G start, P stop, H heartbeat. w + six 6-digit unsigned fields + semicolon sets Kp*100,Ki*100,Kd*100,cap PPS,speed percent,cells. DW,VALUES is acknowledgement. DW,CAL_SAMPLE and DW_CSV are key/value telemetry; e is scaled 10000; p/i/d/u and yaw/gz scaled 100. Center record type 4 is bound to the sequence of the WALL/OPEN record; recalibrate Mode 1 to fix missing R90 threshold in old records. Center median uses EMA; old center is invalid after WALL/OPEN save. No motor activation on menu selection. Wall loss debounce 3 updates and grace 100 ms after detection; stale IR immediate stop. Expected encoder tracking guard 400 counts per wheel, preliminary. GUI and formal regression pending. Do not treat as hardware acceptance.
