# Diagonal environment calibration (experimental)
Branch: giomuadongbac-diag-calib. Do not merge before hardware verification.

## Quick
1. On the new maze, run IR WALL/OPEN calibration and save. This invalidates an older diagonal profile by IR record sequence. Recheck Side Center, Front Center, LC as needed; the new IR sequence also invalidates DW and LC records.
2. In Calibration, choose Diag F 0. Align the axle on the center line, face the forward direction, keep still until DGC,START, then push by hand 509 mm (four half-cell diagonals, 180/sqrt(2) mm each). Keep motor locked, yaw within 3 deg, wheel travel mismatch <=6 mm, speed <=100 mm/s; keep hands out of IR. Stop at 507–509 mm and hold still.
3. Turn robot to face the opposite direction at the other end; select Diag R 0, repeat with forward wheel movement. Both sweeps must pass spatial coverage and signal checks. After the second, DGC,PROFILE_SAVE,status=0,mask=132 means Quick saved. Check Cal Status for six DGC,PROFILE_CH records (k=0..5: L45,R45,L0,R0,L90,R90).
4. Start Mode 7 DIAG at low speed with IR enabled; inspect raw IR and PROFILE_CH; check front-mask, conflict, recovery and cross-track. Then test Mode 5 at low speed with verified route. No automatic change to motion gains/speed settings. Mode 5 shared controller and Mode 7 with IR enabled reject NEED_DIAG_CALIB if no matching profile; Mode 7 IR disabled remains encoder/MPU diagnostic.

## Full
Start with Diag F -10, then F -5, F 0, F +5, F +10, R -10, R -5, R 0, R +5, R +10, each as above. The center pair is auto-saved when ready; when all 10 distinct valid sweeps finish, DGC,PROFILE_SAVE,status=0,mask=1023. F -10 starts a fresh collection. After a completed center pair, starting F 0 or R 0 begins a new collection, so for full mode finish the remaining R +5/+10 first. Captures in RAM are lost on reset; the saved profile remains. Full stores the P98 for each offset/direction; current controller uses centered references only (not an offset-dependent LUT); offsets are available for analysis and later fitting.

## Thresholds
All six ADC channels use an independent open baseline from latest IR record and P98 of per-5-mm bin maxima from the centered sweeps. Side/diagonal threshold = open + 1.10*max(F/R peak above open). Front L90/R90 = open + 0.5*min(F/R peak above open), minimum 12 ADC; requires both centered front peak spans >=24 and ratio <=2. These are experimental heuristics, not proven safe detection distances. All six use legacy-equivalent normalized ADC, e.g. the previous 60/48 L90/R90 now means 1.0/0.8 of calibrated front span, not fixed raw ADC. Raw saturation and near-wall stop using Front Align remain unchanged. DGC log thresholds are nominal raw thresholds (integer normalization can shift release by a count). Do not interpret normalized values as calibrated distances.
 
The capture previously reported 764 mm while code stopped at 509 mm. This branch aligns OLED and DGC messages with existing actual 509 mm. SPP old dashboard labels may still show the old length; use firmware DGC,START/PROGRESS. Coverage is evaluated independent of Bluetooth log drops. Flash uses a new CRC-protected record type 7, bound to IR sequence; no automatic calibration sector erase. If write fails, older same-revision profile may remain, so verify save status. Always repeat IR WALL/OPEN after changing environment so stale profiles cannot arm. Flash cannot itself detect changes to wall material or lighting.

## Validation
CI: .github/workflows/diag-environment-calib.yml (native + firmware). Hardware validation and measured post detection distance are required before production merge. B0–B3 Maze benchmarks retain legacy thresholds. Post longitudinal correction is not newly calibrated by these sweeps.
