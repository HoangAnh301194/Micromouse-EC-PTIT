# Data & Firmware Audit — Phase 1 (`2026-12-17`)

## 1. Firmware Audit (`src/motor.c`, `src/control.c`, `src/encoder.c`, `src/ir_sensor.c`, `src/motor_load_test.c`)

1. **PWM Command vs Applied PWM:** `Motor_SetPairPermille()` writes `wheel.target`; `Motor_Update1ms()` applies slew-rate limiting (`rise_rate = 20‰/ms`, `fall_rate = 30‰/ms`, or `wheel` override in `MTEST` modes 10–11) to produce `wheel.applied`, returned by `Motor_GetAppliedPairPermille()`.
2. **Duty Cycle & Frequency:** `TIM2` runs at `30 kHz` (`MOTOR_PWM_FREQUENCY = 30000`), `PWM Mode 1` active-HIGH with `OCxPE` preload (`DutyFromCmd()` maps `1..1000‰` to `1..ARR`; `deadband = 0`).
3. **TB6612FNG Pin States & Switching Mode:**
   - **Active PWM (`applied != 0`):** `IN1 != IN2` (`HIGH/LOW` or `LOW/HIGH`); `PWM=HIGH` drives, `PWM=LOW` shorts motor to GND (**Drive / Short-Brake** mode). Ideal average terminal voltage $u \approx (PWM_{applied}/1000) \cdot V_M$.
   - **Hi-Z Coast (`Motor_Stop()`, `applied == 0`):** `IN1 = IN2 = LOW`, `TIM2->CCR = ARR + 1` (100% HIGH), putting TB6612FNG into **Hi-Z Stop ($i \approx 0$)**.
   - **Short Brake (`Motor_Brake()`):** `IN1 = IN2 = HIGH`, `CCR = ARR + 1` (not triggered during `T1..T4` or `SR_*`).
   - **1-ms Startup Guard (`motor.c:385-393`):** On transition from `applied == 0` to `!= 0`, `IN1=IN2=LOW` is held for 1 tick while `CCR` preloads.
4. **Reversal Dead-Time (`T3`):** `MOTOR_REVERSE_GAP_MS = 30 ms` Hi-Z neutral gap (`pwm_l = pwm_r = 0` at `t_ms = 501..530` in `T3`).
5. **1 kHz TIM11 Execution Order (`control.c:230-310`):**
   1. `Encoder_Update(0.001f)` reads `TIM3/TIM4` counts and updates `total_left/right` + EMA-filtered `speed_left/right_pps` (`SPEED_LPF_ALPHA = 0.10f`, ~9.5 ms lag).
   2. `Motor_Update1ms()` updates `wheel.applied` and `TIM2->CCR` / `GPIOB->BSRR`.
   3. `MTEST_Tick()` reads `IR_GetVbatInstantMv()`, computes command for the *next* tick (`Motor_SetPairPermille`), and logs `pwm_l/r`, `pps_l/r` (EMA 0.10), `cnt_l/r` (**raw unfiltered** cumulative counts), `vbat_mv` (unfiltered `ADC1->JDR1` with `VBAT_ADC_VREF_MV = 3300`, `10 kΩ / 4.7 kΩ`).

## 2. PA7 `VM` Measurement Bandwidth Uncertainty (`TASK 1.3`)

- Thévenin resistance: $R_{th} = \frac{10000 \times 4700}{10000 + 4700} \approx 3197.28\,\Omega$.
- Existing `PA7–GND` capacitor value is not yet measured directly (`C = 100 nF` → $\tau = 0.320\text{ ms}, f_c = 498\text{ Hz}$; `C = 1 µF` → $\tau = 3.197\text{ ms}, f_c = 49.8\text{ Hz}$). Prompt notes `104` (`100 nF`) capacitor in parallel with `PA7–GND`, giving $f_c \approx 498\text{ Hz}$ ($\tau_{ADC} \approx 0.32\text{ ms}$), fast enough for 1 kHz bus-sag tracking without inverse filtering.

## 3. CSV Quality Summary (Datasets A & B)

All 10 CSV files (`T1..T4`: `1200` samples each; `SR_1000..SR_5`: `600` samples each; total `8400` samples) passed audit with:
- **0 missing samples**, **0 duplicate timestamps**, **0 NaNs**, **0 ms timestamp jitter** (`dt = 1 ms` exact across all 10 files).
- Full per-file statistics are in [data_audit.csv](data_audit.csv).
