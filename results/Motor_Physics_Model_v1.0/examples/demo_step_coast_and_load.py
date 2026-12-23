#!/usr/bin/env python3
"""Standalone example: no-load step+coast vs loaded run + inverse feedforward."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from motor_physics_model_v1 import MotorParams, MotorPhysicsModelV1, TB6612DriverModel

params_l = MotorParams.from_json("L", ROOT / "motor_parameters.json")
drv = TB6612DriverModel()
sim_free = MotorPhysicsModelV1(params_l)
sim_load = MotorPhysicsModelV1(params_l)

for ms in range(1, 1201):
    pwm, st = drv.step_1ms(1000) if ms <= 600 else drv.stop_hiz()
    o0 = sim_free.step(0.001, pwm, 7.85, driver_state=st, external_load_torque_Nm=0.0)
    o1 = sim_load.step(0.001, pwm, 7.85, driver_state=st, external_load_torque_Nm=0.0010)
    if ms in (50, 200, 600, 900, 1200):
        print(f"t={ms:4d}ms | NoLoad={o0['pps']:7.1f} PPS | Load_1mNm={o1['pps']:7.1f} PPS")

v_ff = params_l.feedforward_voltage(omega_ref=120.0, alpha_ref=0.0, external_load_torque_Nm=0.0010)
print(f"Feedforward V for 120 rad/s @ 1.0 mNm load = {v_ff:.4f} V")
