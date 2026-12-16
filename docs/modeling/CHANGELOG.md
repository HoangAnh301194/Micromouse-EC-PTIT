# CHANGELOG — Motor Physics Model v1.0

## [1.0.0] - 2026-12-17
### Fixed
- Fixed critical static friction bug in `_rhs()` where `and` allowed breakaway at `c/a ≈ 0.23 V` (`PWM=50‰ -> 184/219 PPS`); replaced with explicit `STICK/SLIP` state machine governed by total net torque (`tau_em - tau_ext`) vs static threshold (`tau_static_equivalent`).
- Fixed `TB6612DriverModel` reversal guard so `forward -> zero -> reverse` and `stop -> restart` consistently enforce `30 ms` Hi-Z dead-time, added 1-ms startup Hi-Z guard (`motor.c:385-393`), and added `short_brake()` + 2-tick release guard.

### Added
- `external_load_torque_Nm` interface to both `MotorPhysicsModelV1.step()` and `MotorParams.feedforward_voltage()` (plus synthetic tests for resisting, assisting, step-varying, and stationary breakaway loads; marked unvalidated on-floor).
- Canonical single source of truth `motor_parameters.json` separating `tau_c_powered_Nm`, `tau_c_coast_Nm`, `tau_static_equivalent_Nm`, `v_breakaway_V`, `v_min_running_V` and tagging provenance (`MEASURED`, `IDENTIFIED`, `DERIVED`, `ASSUMED`, `NOT IDENTIFIED`).
- Full 94-CSV experimental validation suite (`tools/validate_motor_physics_model_v1.py`), `docs/modeling/MODEL_SPEC.md`, `docs/modeling/evidence_index.md`, updated `README.md`, and standalone `Motor_Physics_Model_v1.0.zip`.
