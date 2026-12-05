"""Replay logged arbitration and exercise the C Schema 5 core with a synthetic plant."""

import ctypes as C
import math

from analyze_logs import FIRST_PRIORITY, OUT, num, read_csv, write_csv
from native import DiagOutput, DiagState, F, RecoveryState, U8, U16, firmware


def replay_arbitration(lib):
    results = []
    rows = read_csv(OUT / "DIAGONAL_RECOVERY_ANALYSIS.csv")
    for row in rows:
        if row["run"] < FIRST_PRIORITY or not row["corridor100"]:
            continue
        o = DiagOutput()
        o.steer_pps = num(row, "irpps")
        o.priority = int(num(row, "priority"))
        o.cue_pps = num(row, "cuepps")
        o.hold_dir = int(num(row, "hold_dir"))
        cross, yaw = num(row, "cross100") / 100, num(row, "yawerr100") / 100
        heading = num(row, "headingpps")
        avg_ref = (num(row, "ref_l") + num(row, "ref_r")) / 2
        # Desaturation can reduce the wheel mean. Recover the smallest base
        # consistent with the log and use a wider cap when one wheel clipped.
        displayed_ref = [num(row, key) for key in ("ref_l", "ref_r")]
        cap = 2500.0 if max(displayed_ref) >= 7999 else min(2500.0, 0.4 * avg_ref)
        combined = lib.DB_CombineSteer(C.byref(o), heading, cap)
        scale = lib.DB_CorridorSteerScale(cross, yaw, combined)
        cause = "active steer"
        if combined == 0 and o.hold_dir != 0 and (heading + o.steer_pps) * o.hold_dir < 0:
            cause = "hold_dir"
        elif scale == 0 and combined != 0:
            cause = "corridor scale zero"
        elif combined == 0:
            cause = "zero candidate"
        results.append({
            "run": row["run"], "ms": row["ms"], "s_mm": num(row, "s100") / 100,
            "cross_mm": cross, "yawerr_deg": yaw, "projected_cross_mm": num(row, "projected_cross_mm"),
            "ir_pps": o.steer_pps, "heading_pps": heading, "hold_dir": o.hold_dir,
            "conflict": row["conflict"], "entry_blocked": row["entry_blocked"], "recovery": row["recovery"],
            "combined_pps_from_rounded_inputs": round(combined, 3),
            "corridor_pct_from_rounded_inputs": round(scale * 100, 2), "corridor_pct_logged": row["corridor100"],
            "final_pps_from_rounded_inputs": round(scale * combined, 3), "final_pps_logged": row["steerpps"],
            "replay_minus_logged_pps": round(scale * combined - num(row, "steerpps"), 3),
            "zero_cause": cause, "mean_ref_pps_logged": avg_ref,
            "mean_actual_pps_csv_approx": (num(row, "sp_l") + num(row, "sp_r")) / 2,
            "joined_csv_age_ms": row["csv_minus_db_ms"]
        })
    write_csv("DIAGONAL_ARBITRATION_REPLAY.csv", results)
    return results


def stimulus(s, t, direction, scene):
    base = [110, 110, 90, 90, 22, 22]
    i = 0 if direction > 0 else 1
    if scene in ("post", "two_posts", "lag_noise") and (140 <= s < 165 or scene == "two_posts" and 450 <= s < 475):
        base[i] = 1480 if i == 0 else 1240  # Symmetric normalized exceedance.
    if scene == "conflict" and 140 <= s < 165:
        base[:2] = [1480, 1240]
    if scene == "persistent" and s >= 140:
        base[i] = 1480 if i == 0 else 1240
    if scene == "lag_noise":
        noise = round(12 * math.sin(t * 0.51) + 6 * math.sin(t * 0.171))
        base = [min(4095, max(0, a + noise)) for a in base]
    return (U16 * 6)(*base)


def synthetic(lib, mode, base_pps, cross, yaw, direction, scene):
    """Bind real C controller, simulate a 1018 mm local leg with a wheel plant."""
    db, rec, o = DiagState(), RecoveryState(), DiagOutput()
    resume = U8()
    length = 1018.23
    counts, track, wheel_limit = (lib.AuditConstants(i) for i in (0, 1, 2))
    s, gz, ramp, actual_l, actual_r = (0.0,) * 5
    peak_cross, peak_yaw = abs(cross), abs(yaw)
    r_l, r_r = F(), F()
    transitions, seq, guard_zeros, hold_zeros, avoids = [], 0, 0, 0, 0
    first_delta, previous_mode = None, 0
    lag = .035 if scene == "lag_noise" else 0
    scan_period_ticks = 2
    previous_adc = stimulus(0, 0, direction, scene)
    outcome = "TIMEOUT_FIXTURE"
    for t in range(8000):
        remaining = length - s
        if abs(cross) > 15 or abs(yaw) > 15:
            outcome = "STRAIGHT_TRACKING"
            break
        if t % scan_period_ticks == 0:
            previous_adc = stimulus(s, t, direction, scene)
            seq += 1
        r = lib.DB_DiagTestStep(C.byref(db), C.byref(rec), C.byref(o), 2, 2, seq,
                               previous_adc, s, remaining, cross, yaw, gz)
        if r.mode != previous_mode:
            transitions.append(f"{t}:{r.mode}")
            avoids += r.mode == 1
            previous_mode = r.mode
        if r.timeout:
            outcome = "RECOVERY_TIMEOUT"
            break
        if remaining <= 0:
            outcome = "DONE" if abs(cross) <= 3 and abs(yaw) <= 2 and not r.blocked and not o.entry_blocked else "END_NOT_SETTLED"
            break
        target = max(38, min(base_pps / counts, math.sqrt(4000 * remaining)))
        scaled = target * r.speed_scale
        if mode == "maze":
            scaled = max(38, scaled)
        ramp = lib.DB_DiagRampSpeed(ramp, scaled, r.speed_scale, C.byref(resume))
        base = ramp * counts
        cap = min(2500, 0.4 * base)
        h = lib.DriveHeading_Steer(r.correction_deg, -yaw, gz, 45, 5, cap)
        u = lib.DB_CombineSteer(C.byref(o), h, cap)
        scale = lib.DB_CorridorSteerScale(cross, yaw, u)
        guard_zeros += scale == 0 and o.steer_pps != 0
        hold_zeros += u == 0 and o.hold_dir != 0 and (h + o.steer_pps) * o.hold_dir < 0
        lib.DriveBase_DesaturateDiff(base, scale * u, wheel_limit, min(1200, 0.6 * base),
                                    C.byref(r_l), C.byref(r_r))
        delta = r_l.value - r_r.value
        if first_delta is None and abs(delta) > .01:
            first_delta = delta
        alpha = 1 - math.exp(-.001 / lag) if lag else 1
        actual_l += alpha * (r_l.value / counts - actual_l)
        actual_r += alpha * (r_r.value / counts - actual_r)
        v = (actual_l + actual_r) / 2
        gz = math.degrees((actual_r - actual_l) / track)
        midpoint = math.radians(yaw - gz * .0005)
        cross += v * .001 * math.sin(midpoint)
        s += v * .001 * math.cos(midpoint)
        yaw -= gz * .001
        peak_cross, peak_yaw = max(peak_cross, abs(cross)), max(peak_yaw, abs(yaw))
    return {"caller_speed_formula": mode, "base_pps": base_pps, "scene": scene,
            "side": direction, "duration_ms": t, "outcome": outcome,
            "mode_transition_ms": ";".join(transitions), "avoidance_entries": avoids,
            "position_mm": round(s, 4), "final_cross_mm": round(cross, 4),
            "final_yaw_deg_right": round(yaw, 4), "peak_abs_cross_mm": round(peak_cross, 4),
            "peak_abs_yaw_deg": round(peak_yaw, 4), "first_nonzero_wheel_delta_pps": first_delta,
            "corridor_zero_with_ir_ticks": guard_zeros, "hold_zero_ticks": hold_zeros,
            "synthetic_scan_period_ms": scan_period_ticks, "wheel_lag_ms": round(lag * 1000)}


def mirror_checks(lib):
    # Direct sign tests isolate steady-state cue from initial pose errors.
    for side, slot in ((1, 0), (-1, 1)):
        db, rec, o = DiagState(), RecoveryState(), DiagOutput()
        adc = (U16 * 6)(110, 110, 90, 90, 22, 22)
        adc[slot] = 1480 if slot == 0 else 1240
        for t in range(1, 60):
            lib.DB_DiagTestStep(C.byref(db), C.byref(rec), C.byref(o), 2, 2, t, adc, 0, 500, 0, 0, 0)
        assert o.hold_dir == side and side * o.steer_pps > 0
        assert side * lib.DB_CombineSteer(C.byref(o), -side * 400, 2500) > 0
        assert lib.DB_CorridorSteerScale(6 * side, 2 * side, side * 500) == 0
        assert lib.DB_CorridorSteerScale(6 * side, 2 * side, -side * 500) == 1
        assert side * lib.DriveHeading_Steer(0.15 * side * 5, 0, 0, 45, 5, 2500) < 0


def main():
    with firmware() as lib:
        mirror_checks(lib)
        measurements = replay_arbitration(lib)
        cases = []
        for caller in ("mode7", "maze"):
            for pps in (4000, 5000, 6000, 7000, 7500):
                for sign in (-1, 1):
                    for cross, yaw, scene in (
                        (0, 0, "clear"), (2, 0, "clear"), (5, 0, "clear"), (10, 0, "clear"),
                        (0, 1, "clear"), (0, 3, "clear"), (0, 5, "clear"), (5, -3, "clear"),
                        (0, 0, "post"), (0, 0, "two_posts"), (0, 0, "conflict"),
                        (0, 0, "persistent"), (2, 1, "lag_noise")
                    ):
                        start = {"initial_cross_mm": sign * cross, "initial_yaw_deg_right": sign * yaw}
                        cases.append({**start, **synthetic(lib, caller, pps, sign * cross, sign * yaw, sign, scene)})
        n = 13
        worst_mirror_error = 0.0
        for i in range(0, len(cases), 2 * n):
            for a, b in zip(cases[i:i + n], cases[i + n:i + 2 * n]):
                error = abs(a["final_cross_mm"] + b["final_cross_mm"])
                worst_mirror_error = max(worst_mirror_error, error)
                assert error < .10 and a["outcome"] == b["outcome"], (a, b)
        write_csv("DIAGONAL_OFFLINE_CASES.csv", cases)
    print(f"{len(measurements)} logged samples replayed, {len(cases)} synthetic cases, "
          f"mirrored cross max difference {worst_mirror_error:.4f} mm.")


if __name__ == "__main__":
    main()
