# RELEASE NOTES — Motor Physics Model v1.0 (`2026-12-17`)

**Branch:** `phys-modeling` | **Hardware Target:** Micromouse STM32F411CEU6 + TB6612FNG + 2× GA12-N20 (`1500 RPM`, `269 PPR`, `D = 34 mm`)

## Highlights
- **Physics-based Forward & Inverse Model (`MotorPhysicsModelV1`):** Verified at `1 kHz` across `94` real CSV experiments (`Dataset A`, `Slew Sweep`, `Staircase`, `Breakaway`, `Coast Multi`).
- **True Static Friction (`STICK/SLIP`) & Hysteresis:** Deadzone verified at `<= 100‰` (`<= 0.772 V` -> `0 PPS`), reliable breakaway at `125‰` (`0.965 V`), and hysteresis preserved on descending voltage runs.
- **External Load Interface (`external_load_torque_Nm`):** Ready to couple with **04. Robot Body Dynamics** and **05. Wheel–Ground Interaction** in Phase 2.
- **TB6612FNG Driver Parity (`TB6612DriverModel`):** Matches `src/motor.c` (`20/30‰/ms` slew, `30 ms` Hi-Z reversal dead-time, `1 ms` startup preload guard, `Motor_Stop()` Hi-Z, `Motor_Brake()` unvalidated ideal model).

## Known Limitations (Scope of v1.0)
1. **No-load only:** Identified with wheels lifted off the floor ($J_0 \approx 4.00\text{–}4.06 \times 10^{-6}\text{ kg}\cdot\text{m}^2$). Loaded prediction (`external_load_torque_Nm != 0`) is verified against synthetic analytical ODEs only, not on-floor.
2. **Armature inductance $L$:** `NOT IDENTIFIED` at `1 kHz` without a current sensor.
3. **SHORT_BRAKE:** Implemented as an ideal unvalidated state; no standalone Short-Brake hardware log collected in v1.0.
4. **Stochastic breakaway zone (`75–100‰`):** Real motors exhibit `33–67%` breakaway probability near `0.58–0.77 V`; deterministic model uses `0.90 V` midpoint threshold.
