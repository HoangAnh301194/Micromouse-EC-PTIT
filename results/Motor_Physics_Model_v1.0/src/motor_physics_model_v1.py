#!/usr/bin/env python3
"""Micromouse Motor Physics Model v1.0 (Digital Twin — Blocks 02 & 03).

Canonical grey-box physics model for left & right GA12-N20 (1500 RPM, ~9.6:1
nominal gearbox, 269 PPR wheel encoder, D=34 mm) driven by TB6612FNG @ 30 kHz.

All parameters load dynamically from the single canonical `motor_parameters.json`
and compute derived physical & feedforward coefficients without duplicate hard-coding.

NOTE ON VALIDATION SCOPE:
  - Powered & Hi-Z Coast no-load (lifted wheels) are experimentally validated.
  - SHORT_BRAKE is an ideal unvalidated model (no dedicated hardware brake log).
  - Loaded prediction (external_load_torque_Nm != 0) is NOT yet experimentally
    validated on the maze floor (reserved for Phase 2).
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Literal


DriverState = Literal["POWERED", "HIZ_COAST", "SHORT_BRAKE"]


def default_parameters_json_path() -> Path:
    """Locate canonical motor_parameters.json (adjacent first, then repo Phase 1.1)."""
    here = Path(__file__).resolve()
    candidates = [
        here.parent / "motor_parameters.json",
        here.parents[1] / "motor_parameters.json",
        here.parents[1] / "parameters/motor_parameters.json",
        here.parents[1] / "results/motor_system_identification_phase1_1/motor_parameters.json",
    ]
    for p in candidates:
        if p.exists():
            return p
    raise FileNotFoundError("Cannot locate canonical motor_parameters.json")


@dataclass(frozen=True)
class MotorParams:
    """Wheel-frame physical & lumped parameters derived from canonical JSON."""

    side: str
    name: str
    R_ohm: float
    cpr: int
    wheel_diameter_mm: float
    gearbox_nominal_ratio: float
    rotor_counts_per_rev: int

    # Identified grey-box ODE parameters:
    #   Powered: dw/dt = a*u - b*w - c*sgn(w) - tau_ext/J0
    #   Coast:   dw/dt = -p*w - q*sgn(w) - tau_ext/J0
    a: float
    b: float
    c: float
    p: float
    q: float

    # Measured friction bounds
    v_breakaway_pos_V: float
    v_breakaway_neg_V: float
    v_breakaway_onset_V: float
    v_breakaway_model_V: float
    v_min_running_pos_V: float
    v_min_running_neg_V: float

    # Provenance & scope metadata
    loaded_validated: bool = False
    short_brake_validated: bool = False

    @property
    def gear_ratio_encoder(self) -> float:
        return float(self.cpr) / float(self.rotor_counts_per_rev)

    @property
    def Ke_V_s_rad(self) -> float:
        return (self.b - self.p) / self.a

    @property
    def Kt_Nm_A(self) -> float:
        return self.Ke_V_s_rad  # Ideal SI conversion Kt = Ke

    @property
    def J0_kg_m2(self) -> float:
        return self.Kt_Nm_A / (self.R_ohm * self.a)

    @property
    def B_Nm_s_rad(self) -> float:
        return self.p * self.J0_kg_m2

    @property
    def tau_c_powered_Nm(self) -> float:
        return self.c * self.J0_kg_m2

    @property
    def tau_c_coast_Nm(self) -> float:
        return self.q * self.J0_kg_m2

    @property
    def tau_static_pos_Nm(self) -> float:
        return (self.Kt_Nm_A / self.R_ohm) * self.v_breakaway_model_V

    @property
    def tau_static_neg_Nm(self) -> float:
        return (self.Kt_Nm_A / self.R_ohm) * self.v_breakaway_model_V

    @property
    def kS_V(self) -> float:
        return self.c / self.a

    @property
    def kV_V_s_rad(self) -> float:
        return self.b / self.a

    @property
    def kA_V_s2_rad(self) -> float:
        return 1.0 / self.a

    @property
    def rad_per_count(self) -> float:
        return (2.0 * math.pi) / float(self.cpr)

    @property
    def meters_per_count(self) -> float:
        return (math.pi * (self.wheel_diameter_mm / 1000.0)) / float(self.cpr)

    @property
    def tau_m_s(self) -> float:
        return 1.0 / self.b

    def feedforward_voltage(
        self,
        omega_ref: float,
        alpha_ref: float = 0.0,
        external_load_torque_Nm: float = 0.0,
    ) -> float:
        """Inverse Motor Model: terminal voltage required for target trajectory + load.

        V_ff = kS*sgn(w_d) + kV*w_d + kA*alpha_d + (R / Kt) * tau_ext
        Note: external_load_torque_Nm term is physically derived but NOT yet
        experimentally validated on the floor.
        """
        load_comp = (self.R_ohm / self.Kt_Nm_A) * float(external_load_torque_Nm)
        if abs(omega_ref) < 1e-4 and abs(alpha_ref) < 1e-4:
            if abs(external_load_torque_Nm) < 1e-9:
                return 0.0
            return load_comp
        sgn = 1.0 if omega_ref > 0 else (-1.0 if omega_ref < 0 else (1.0 if alpha_ref > 0 else -1.0))
        return self.kS_V * sgn + self.kV_V_s_rad * omega_ref + self.kA_V_s2_rad * alpha_ref + load_comp

    @classmethod
    def from_json(cls, side: Literal["L", "R"], path: Path | str | None = None) -> "MotorParams":
        json_path = Path(path) if path is not None else default_parameters_json_path()
        raw = json.loads(json_path.read_text(encoding="utf-8"))
        m = raw["motors"][side]
        b = m["base"]
        return cls(
            side=side,
            name=m["name"],
            R_ohm=float(b["R_ohm"]["value"]),
            cpr=int(b["cpr"]["value"]),
            wheel_diameter_mm=float(b["wheel_diameter_mm"]["value"]),
            gearbox_nominal_ratio=float(b["gearbox_nominal_ratio"]["value"]),
            rotor_counts_per_rev=int(b["rotor_counts_per_rev"]["value"]),
            a=float(b["a_rad_s2_V"]["value"]),
            b=float(b["b_1_s"]["value"]),
            c=float(b["c_rad_s2"]["value"]),
            p=float(b["p_1_s"]["value"]),
            q=float(b["q_rad_s2"]["value"]),
            v_breakaway_pos_V=float(b["v_breakaway_pos_V"]["value"]),
            v_breakaway_neg_V=float(b["v_breakaway_neg_V"]["value"]),
            v_breakaway_onset_V=float(b["v_breakaway_onset_V"]["value"]),
            v_breakaway_model_V=float(b["v_breakaway_model_V"]["value"]),
            v_min_running_pos_V=float(b["v_min_running_pos_V"]["value"]),
            v_min_running_neg_V=float(b["v_min_running_neg_V"]["value"]),
        )


def load_default_params(side: Literal["L", "R"]) -> MotorParams:
    return MotorParams.from_json(side)


class TB6612DriverModel:
    """Faithful 1-ms discrete model of src/motor.c + TB6612FNG H-bridge.

    Mirrors:
      - Slew-rate limiter: rise_rate=20, fall_rate=30 permille/ms
      - Reversal Hi-Z dead-time: MOTOR_REVERSE_GAP_MS = 30 ms
      - Startup preload guard (motor.c:385-393): holds IN1=IN2=LOW (HIZ_COAST)
        for 1 tick when exiting applied==0 while TIM2->CCR transfers first duty
      - Motor_Stop() -> Hi-Z Coast + 30 ms reversal guard if previously moving
      - Motor_Brake() -> SHORT_BRAKE (unvalidated ideal) + 2-tick release guard
    """

    def __init__(
        self,
        rise_rate: int = 20,
        fall_rate: int = 30,
        reverse_gap_ms: int = 30,
        startup_guard_ticks: int = 1,
        brake_release_ticks: int = 2,
    ):
        self.rise_rate = int(rise_rate)
        self.fall_rate = int(fall_rate)
        self.reverse_gap_ms = int(reverse_gap_ms)
        self.startup_guard_ticks = int(startup_guard_ticks)
        self.brake_release_ticks_cfg = int(brake_release_ticks)
        self.reset()

    def reset(self) -> None:
        self.applied: int = 0
        self.last_direction: int = 0
        self.gap_remaining: int = 0
        self.startup_guard_pending: bool = False
        self.brake_latched: bool = False
        self.brake_release_remaining: int = 0

    @staticmethod
    def _sgn(v: int) -> int:
        return 1 if v > 0 else (-1 if v < 0 else 0)

    def stop_hiz(self) -> tuple[int, DriverState]:
        """Mirror Motor_Stop(): immediate Hi-Z Stop + reversal guard."""
        if self.applied != 0:
            self.last_direction = self._sgn(self.applied)
            self.gap_remaining = self.reverse_gap_ms
        self.applied = 0
        self.startup_guard_pending = False
        self.brake_latched = False
        self.brake_release_remaining = 0
        return 0, "HIZ_COAST"

    def short_brake(self) -> tuple[int, DriverState]:
        """Mirror Motor_Brake(): IN1=IN2=HIGH, CCR=ARR+1 (unvalidated ideal)."""
        self.applied = 0
        self.startup_guard_pending = False
        self.brake_latched = True
        self.gap_remaining = self.reverse_gap_ms
        return 0, "SHORT_BRAKE"

    def release_brake_to_drive(self) -> None:
        """Mirror Motor_SetPairPermille() brake release guard (2 ticks neutral)."""
        if self.brake_latched:
            self.brake_latched = False
            self.brake_release_remaining = self.brake_release_ticks_cfg

    def step_1ms(self, target_permille: int) -> tuple[int, DriverState]:
        """Advance 1 ms control tick. Returns (applied_permille, hbridge_state)."""
        target = max(-1000, min(1000, int(target_permille)))

        if self.brake_latched:
            self.release_brake_to_drive()
            if self.brake_release_remaining > 0:
                self.brake_release_remaining -= 1
                return 0, "HIZ_COAST"

        if self.brake_release_remaining > 0:
            self.brake_release_remaining -= 1
            return 0, "HIZ_COAST"

        if self.gap_remaining > 0:
            self.gap_remaining -= 1
            if self.gap_remaining == 0:
                self.last_direction = 0
            self.applied = 0
            return 0, "HIZ_COAST"

        prev_applied = self.applied
        was_stopped = (prev_applied == 0)
        t_sgn = self._sgn(target)
        a_sgn = self._sgn(self.applied)

        if a_sgn != 0 and t_sgn != 0 and a_sgn != t_sgn:
            step = self.fall_rate
            if abs(self.applied) <= step:
                self.applied = 0
                self.last_direction = a_sgn
                self.gap_remaining = max(0, self.reverse_gap_ms - 1)
                return 0, "HIZ_COAST"
            self.applied -= a_sgn * step
            return self.applied, "POWERED"

        if a_sgn == 0 and t_sgn != 0 and self.last_direction != 0 and t_sgn != self.last_direction:
            self.gap_remaining = max(0, self.reverse_gap_ms - 1)
            return 0, "HIZ_COAST"

        diff = target - self.applied
        if diff != 0:
            increasing = (a_sgn == 0 and t_sgn != 0) or (abs(target) > abs(self.applied) and t_sgn == a_sgn)
            lim = self.rise_rate if increasing else self.fall_rate
            if abs(diff) <= lim:
                self.applied = target
            else:
                self.applied += lim if diff > 0 else -lim

        if self.applied != 0:
            self.last_direction = self._sgn(self.applied)
            if was_stopped and self.startup_guard_ticks > 0:
                # 1-ms guard (motor.c:385-393): IN1=IN2=LOW while CCR transfers
                return self.applied, "HIZ_COAST"
            return self.applied, "POWERED"

        return 0, "HIZ_COAST"


class MotorPhysicsModelV1:
    """Single-wheel forward physics simulator with STICK/SLIP & external load."""

    def __init__(self, params: MotorParams | None = None, side: Literal["L", "R"] = "L"):
        self.params = params if params is not None else MotorParams.from_json(side)
        self.reset()

    def reset(self, theta0: float = 0.0, omega0: float = 0.0) -> None:
        self.theta = float(theta0)
        self.omega = float(omega0)
        self.omega_ema = float(omega0)
        self.driver_state: DriverState = "HIZ_COAST"
        self.is_sticking: bool = abs(self.omega) < 0.25

    def _net_static_torque(self, u: float, state: DriverState, tau_ext: float) -> float:
        """Net torque [N*m] attempting to break static friction at omega=0."""
        pr = self.params
        if state == "POWERED":
            tau_em = (pr.Kt_Nm_A / pr.R_ohm) * u
            return tau_em - tau_ext
        # HIZ_COAST or SHORT_BRAKE at omega=0 has zero electrical torque
        return -tau_ext

    def _static_threshold(self, tau_net: float) -> float:
        return self.params.tau_static_pos_Nm if tau_net >= 0.0 else self.params.tau_static_neg_Nm

    def _slip_accel(self, w: float, u: float, state: DriverState, tau_ext: float) -> float:
        pr = self.params
        ext_acc = tau_ext / pr.J0_kg_m2
        sgn_w = 1.0 if w > 0.0 else (-1.0 if w < 0.0 else 0.0)
        if state == "HIZ_COAST":
            return -pr.p * w - pr.q * sgn_w - ext_acc
        if state == "SHORT_BRAKE":
            # Ideal model (unvalidated on real hardware): u=0 with closed armature
            return -pr.b * w - pr.c * sgn_w - ext_acc
        return pr.a * u - pr.b * w - pr.c * sgn_w - ext_acc

    def step(
        self,
        dt_s: float,
        pwm_applied_permille: float,
        vbat_V: float,
        driver_state: DriverState | None = None,
        external_load_torque_Nm: float = 0.0,
        substeps: int = 4,
    ) -> dict[str, float | str | bool]:
        """Advance wheel physics by dt_s using RK4 with true STICK/SLIP logic."""
        if driver_state is None:
            driver_state = "POWERED" if abs(pwm_applied_permille) > 0 else "HIZ_COAST"
        self.driver_state = driver_state
        u = (float(pwm_applied_permille) / 1000.0) * float(vbat_V) if driver_state == "POWERED" else 0.0
        tau_ext = float(external_load_torque_Nm)

        h = dt_s / float(substeps)
        w, th = self.omega, self.theta

        for _ in range(substeps):
            if self.is_sticking:
                tau_net = self._net_static_torque(u, driver_state, tau_ext)
                tau_brk = self._static_threshold(tau_net)
                if abs(tau_net) <= tau_brk:
                    w = 0.0
                    continue
                # Breakaway occurs: accelerate using excess over dynamic Coulomb
                self.is_sticking = False
                acc0 = tau_net / self.params.J0_kg_m2
                c_dyn = self.params.c if driver_state != "HIZ_COAST" else self.params.q
                acc_slip = acc0 - c_dyn * (1.0 if tau_net > 0 else -1.0)
                if tau_net * acc_slip <= 0.0:
                    acc_slip = acc0 * 0.25
                w = w + h * acc_slip
                th = th + 0.5 * h * w
                continue

            # Currently slipping: RK4 step
            k1_w = self._slip_accel(w, u, driver_state, tau_ext)
            k1_th = w
            w2 = w + 0.5 * h * k1_w
            k2_w = self._slip_accel(w2, u, driver_state, tau_ext)
            w3 = w + 0.5 * h * k2_w
            k3_w = self._slip_accel(w3, u, driver_state, tau_ext)
            w4 = w + h * k3_w
            k4_w = self._slip_accel(w4, u, driver_state, tau_ext)

            w_next = w + (h / 6.0) * (k1_w + 2.0 * k2_w + 2.0 * k3_w + k4_w)
            th_next = th + (h / 6.0) * (k1_th + 2.0 * w2 + 2.0 * w3 + w4)

            if (w > 0.0 and w_next <= 0.0) or (w < 0.0 and w_next >= 0.0):
                tau_net = self._net_static_torque(u, driver_state, tau_ext)
                tau_brk = self._static_threshold(tau_net)
                if abs(tau_net) <= tau_brk:
                    w_next = 0.0
                    self.is_sticking = True
            w, th = w_next, th_next

        self.omega = w
        self.theta = th
        self.omega_ema += 0.10 * (w - self.omega_ema)

        bemf = self.params.Ke_V_s_rad * w
        if driver_state == "POWERED":
            i_hat = (u - bemf) / self.params.R_ohm
        elif driver_state == "SHORT_BRAKE":
            i_hat = -bemf / self.params.R_ohm
        else:
            i_hat = 0.0
        tau_hat = self.params.Kt_Nm_A * i_hat
        return {
            "u_V": u,
            "driver_state": driver_state,
            "is_sticking": self.is_sticking,
            "theta_rad": self.theta,
            "counts": self.theta / self.params.rad_per_count,
            "omega_rad_s": self.omega,
            "pps": self.omega / self.params.rad_per_count,
            "pps_ema": self.omega_ema / self.params.rad_per_count,
            "bemf_V": bemf,
            "i_hat_A": i_hat,
            "tau_hat_Nm": tau_hat,
            "p_cu_W": (i_hat ** 2) * self.params.R_ohm,
        }


def main() -> int:
    import argparse

    ap = argparse.ArgumentParser(description="Run Motor Physics Model v1.0 step + Hi-Z coast simulation")
    ap.add_argument("--side", choices=("L", "R"), default="L", help="Motor side (L or R)")
    ap.add_argument("--pwm", type=int, default=1000, help="Target PWM in permille (-1000..1000)")
    ap.add_argument("--vbat", type=float, default=7.85, help="Battery VM voltage [V]")
    ap.add_argument("--slew", type=int, default=20, help="Rise slew rate [permille/ms]")
    ap.add_argument("--drive-ms", type=int, default=600, help="Powered duration [ms]")
    ap.add_argument("--coast-ms", type=int, default=600, help="Hi-Z coast duration [ms]")
    ap.add_argument("--load-mnm", type=float, default=0.0, help="External load torque [mN*m]")
    ap.add_argument("--params-json", default=None, help="Optional path to motor_parameters.json")
    args = ap.parse_args()

    params = MotorParams.from_json(args.side, args.params_json)
    drv = TB6612DriverModel(rise_rate=args.slew, fall_rate=30, reverse_gap_ms=30)
    sim = MotorPhysicsModelV1(params)

    peak_pps = 0.0
    peak_i = 0.0
    end_out = None
    for ms in range(1, args.drive_ms + args.coast_ms + 1):
        pwm, st = drv.step_1ms(args.pwm) if ms <= args.drive_ms else drv.stop_hiz()
        out = sim.step(0.001, pwm, args.vbat, driver_state=st, external_load_torque_Nm=args.load_mnm / 1000.0)
        peak_pps = max(peak_pps, abs(float(out["pps"])))
        peak_i = max(peak_i, abs(float(out["i_hat_A"])))
        end_out = out
        if ms in (50, 100, 200, args.drive_ms, args.drive_ms + 300, args.drive_ms + args.coast_ms):
            print(
                f"t={ms:4d}ms state={out['driver_state']:9s} stick={str(out['is_sticking']):5s} pwm={pwm:5d} "
                f"pps={out['pps']:7.1f} cnt={out['counts']:7.1f} i_hat={out['i_hat_A']:+.3f}A"
            )

    print(
        f"[SUMMARY {params.name}] peak_pps={peak_pps:.1f} peak_i={peak_i:.3f}A "
        f"end_cnt={end_out['counts']:.1f} ({end_out['counts']*params.meters_per_count*1000:.1f} mm)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
