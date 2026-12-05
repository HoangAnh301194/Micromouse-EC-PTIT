"""Audit SPP logs using device time. Run from any directory with Python 3."""

import csv
import json
import math
import re
import subprocess
from collections import Counter, defaultdict
from datetime import datetime
from pathlib import Path
from statistics import median

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
SPP = ROOT / "logs/spp_runs"
MAZE = SPP / "maze_runs"
COUNTS_PER_MM = 2410 / 180
CHANNELS = ("l45", "r45", "l0", "r0", "l90", "r90")
ON = dict(zip(CHANNELS, (740, 620, 810, 1050, 60, 60)))
RUN_NAME = re.compile(r"\d{8}_\d{6}_\d{6}_.+")
FIRST_PRIORITY = "20261205_092949"
HISTORICAL = "fdc82ac^"


def git(*args):
    return subprocess.check_output(["git", "-C", str(ROOT), *args]).decode("utf-8")


def read_csv(path):
    with path.open(encoding="utf-8-sig", errors="replace", newline="") as stream:
        return list(csv.DictReader(stream))


def write_csv(name, rows):
    if not rows:
        raise ValueError(f"No data for {name}")
    columns = list(dict.fromkeys(key for row in rows for key in row))
    with (OUT / name).open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def events(lines):
    parsed = []
    for line in lines:
        timestamp, sep, payload = line.strip().partition(" ")
        if not sep or not re.fullmatch(r"\d{4}-\d\d-\d\dT\S+", timestamp):
            payload, timestamp = line.strip(), ""
        parts = payload.split(",")
        if len(parts) < 2:
            continue
        event = {"host": timestamp, "channel": parts[0], "event": parts[1]}
        for field in parts[2:]:
            key, sep, value = field.partition("=")
            if sep:
                event[key] = value
        parsed.append(event)
    return parsed


def load_events(path):
    if not path.exists():
        return []
    return events(path.read_text(encoding="utf-8-sig", errors="replace").splitlines())


def num(row, key, default=math.nan):
    try:
        return float(row[key])
    except (KeyError, ValueError, TypeError):
        return default


def values(rows, key):
    return [value for row in rows if math.isfinite(value := num(row, key))]


def stats(out, rows, column, label=None):
    data = values(rows, column)
    if data:
        prefix = label or column
        out[f"{prefix}_min"] = round(min(data), 3)
        out[f"{prefix}_median"] = round(median(data), 3)
        out[f"{prefix}_max"] = round(max(data), 3)


def span_ms(first, last):
    if not first.get("host") or not last.get("host"):
        return None
    return round((datetime.fromisoformat(last["host"]) -
                  datetime.fromisoformat(first["host"])).total_seconds() * 1000, 1)


def counts_text(rows, key):
    return ";".join(f"{k}:{n}" for k, n in sorted(Counter(row.get(key, "") for row in rows).items()))


def motion_label(row):
    if row.get("kind") == "PIVOT" and "dir" in row and "target" in row:
        delta = (int(row["target"]) - int(row["dir"])) % 4
        return {0: "PIVOT_REHEADING", 1: "PIVOT90", 2: "PIVOT180", 3: "PIVOT90"}[delta]
    return row.get("preset", row.get("kind", "?"))


def wheel_distance(rows):
    """Trapezoid on sampled filtered PPS, valid adjacent samples only (<=250 ms)."""
    covered_ms = 0
    distance = 0.0
    for a, b in zip(rows, rows[1:]):
        dt = num(b, "ms") - num(a, "ms")
        speeds = [num(row, col) for row in (a, b) for col in ("sp_l", "sp_r")]
        if 0 < dt <= 250 and all(map(math.isfinite, speeds)):
            distance += abs(sum(speeds) / 4) * dt / 1000 / COUNTS_PER_MM
            covered_ms += dt
    return (round(distance, 2), round(covered_ms, 1)) if covered_ms else (None, None)


def summary(run, rows, ev):
    by_type = defaultdict(list)
    for e in ev:
        if e["channel"] == "MAZE":
            by_type[e["event"]].append(e)
    start = next(iter(by_type["START"]), {})
    result = next(iter(reversed(by_type["RESULT"])), {})
    plan = next(iter(by_type["PLAN"]), {})
    diag_config = next(iter(by_type["DB_CONFIG"]), {})
    diag_rows = by_type["DB_SAMPLE"]
    trace = by_type["TRACE"]
    motions = by_type["SEG"]
    finished = by_type["SEG_DONE"]
    decisions = by_type["ARC_DECISION"]
    arms = by_type["ARC_ARM"]
    aborted = [e for e in decisions if e.get("ok") == "0" and e.get("reason") != "DEFER_SPEED_HIGH"]
    t = values(rows, "ms")
    gaps = [b - a for a, b in zip(t, t[1:])]
    host_ms = span_ms(start, result)
    result_ms = num(result, "ms")
    dist, coverage = wheel_distance(rows)
    completed = result.get("reason") == "DONE" if result else None
    armed = [e for e in arms if e.get("armed") == "1"]
    declines = [e for e in arms if e.get("armed") == "0"]
    pivots = [e for e in motions if e.get("kind") == "PIVOT"]
    # Per-terminal outcome only: an observed arm/decision near a pivot is
    # evidence for triage, since intervening replans can change the target.
    last_gate = {}
    pivot_context = Counter()
    for e in ev:
        name = e["event"]
        if name in ("ARC_ARM", "ARC_DECISION"):
            last_gate = e
        elif name == "SEG" and e.get("kind") == "ARC":
            last_gate = {}
        elif name == "SEG" and e.get("kind") == "PIVOT":
            why = last_gate.get("reason", "NO_RECENT_GATE")
            if why == "OK":
                why = "ARMED_NO_TERMINAL_DECISION"
            pivot_context[why] += 1
            last_gate = {}
    s = {
        "run": run, "priority": int(run >= FIRST_PRIORITY), "mode": start.get("mode", rows[0].get("mode") if rows else ""),
        "start_host_local": start.get("host"), "result_host_local": result.get("host"),
        "size": start.get("size"), "end_mode": start.get("end_mode"), "speed_pps": start.get("speed_pps"),
        "fast_pps_stored": start.get("fast_pps"), "pwm_max": start.get("pwm_max"),
        "pwm_reserve": start.get("pwm_reserve"), "pivot_pwm_max": start.get("pivot_pwm_max"),
        "arc_safe_pps": start.get("arc_safe_pps"), "arc_speed10_global": start.get("arc_speed10"),
        "db_method": diag_config.get("b"), "db_schema": diag_config.get("schema"),
        "slow_recheck_event": next(iter(by_type["RECHECK"]), {}).get("enabled"),
        "result": result.get("reason"), "done": int(completed) if completed is not None else None,
        "solved_map": result.get("solved"), "steps": result.get("steps"), "plan_total_cells": plan.get("cells"),
        "plan_progress_pct": round(100 * int(result["steps"]) / int(plan["cells"]), 2)
        if result.get("steps") and plan.get("cells") and int(plan["cells"]) else None,
        "goal_reached_logged": int(bool(by_type["GOAL_REACHED"])), "end_x": result.get("x"), "end_y": result.get("y"),
        "end_dir": result.get("dir"), "device_result_ms": result.get("ms"), "host_start_to_result_ms": host_ms,
        "host_minus_device_ms": round(host_ms - result_ms, 1) if host_ms is not None and math.isfinite(result_ms) else None,
        "csv_rows": len(rows), "event_lines_parsed": len(ev), "first_device_sample_ms": t[0] if t else None,
        "last_device_sample_ms": t[-1] if t else None, "max_sample_gap_ms": max(gaps, default=None),
        "nonpositive_sample_gaps": sum(dt <= 0 for dt in gaps), "log_drops": result.get("drops"),
        "event_drops": result.get("ev_drops"), "distance_from_sampled_pps_mm": dist, "distance_coverage_ms": coverage,
        "motion_sequence_seg_events": ">".join(map(motion_label, motions)),
        "motion_sequence_seg_done_events": ">".join(map(motion_label, finished)),
        "arc_started": sum(e.get("kind") == "ARC" for e in motions),
        "arc_completed": sum(e.get("kind") == "ARC" for e in finished),
        "arc_armed": len(armed), "arc_arm_rejected": len(declines), "arc_start_rejected": len(aborted),
        "arc_start_deferred": sum(e.get("reason") == "DEFER_SPEED_HIGH" for e in decisions),
        "arc_arm_reasons": counts_text(declines, "reason"), "arc_start_reasons": counts_text(aborted, "reason"),
        "pivot": len(pivots), "pivot90": sum(motion_label(e) == "PIVOT90" for e in pivots),
        "pivot180": sum(motion_label(e) == "PIVOT180" for e in pivots),
        "pivot_reheading": sum(motion_label(e) == "PIVOT_REHEADING" for e in pivots),
        "pivot_preceding_gate_context": ";".join(f"{k}:{n}" for k, n in sorted(pivot_context.items())),
        "align": sum(e.get("kind") == "ALIGN" for e in motions),
        "lc_edge_modes": counts_text(by_type["LC"], "edge"),
        "reference_sample_basis": "DB_SAMPLE only" if diag_rows else "legacy CSV if present",
    }
    for column in ("sp_l", "sp_r", "pwm_l", "pwm_r", "gz_cd", *CHANNELS):
        stats(s, rows, column)
    for wheel in ("l", "r"):
        pwm = values(rows, f"pwm_{wheel}")
        threshold = num(start, "pwm_max")
        if pwm and math.isfinite(threshold):
            s[f"pwm_{wheel}_at_limit_pct"] = round(100 * sum(abs(a) >= threshold for a in pwm) / len(pwm), 2)
    for column in ("ref_l", "ref_r", "yawerr100", "cross100"):
        stats(s, diag_rows, column)
    if not diag_rows:
        for column in ("ref_l", "ref_r", "heading_err_cd", "cross100"):
            stats(s, rows, column)
    for column in ("yaw_err10", "dist10", "speed10", "gz10"):
        stats(s, decisions, column, f"arc_decision_{column}")
    stats(s, trace, "yaw_cd", "trace_absolute_yaw_cd")
    return s


def align_db(run, rows, ev):
    aligned = []
    for e in ev:
        if e["channel"] != "MAZE" or e["event"] != "DB_SAMPLE":
            continue
        ms = num(e, "ms")
        if not rows or not math.isfinite(ms):
            continue
        nearest = min(rows, key=lambda row: abs(num(row, "ms", 1e12) - ms))
        delta = num(nearest, "ms") - ms
        row = {"run": run, **e, "csv_minus_db_ms": delta}
        if abs(delta) <= 26:
            row.update({key: nearest.get(key) for key in (*CHANNELS, "sp_l", "sp_r", "pwm_l", "pwm_r", "gz_cd")})
        row["projected_cross_mm"] = round(num(e, "cross100") / 100 +
                                         75 * math.radians(num(e, "yawerr100") / 100), 4)
        aligned.append(row)
    return aligned


def plot_db(records):
    groups = defaultdict(list)
    for row in records:
        if row["run"] >= FIRST_PRIORITY:
            groups[row["run"]].append(row)
    for run, rows in groups.items():
        if not any(r.get("corridor100") for r in rows):
            continue
        for xcol, divisor, xlabel, suffix in (
            ("ms", 1000, "Device time (s)", "time"), ("s100", 100, "Distance along DIAG leg (mm)", "distance")
        ):
            x = np.array(values(rows, xcol)) / divisor
            fig, axes = plt.subplots(5, 1, figsize=(10, 10), sharex=True, layout="constrained")
            for ax, pair in zip(axes[:3], (CHANNELS[0:2], CHANNELS[2:4], CHANNELS[4:6])):
                for key, color in zip(pair, ("#2764a5", "#c94732")):
                    ax.plot(x, [num(r, key) for r in rows], ".-", color=color, label=key.upper())
                    ax.axhline(ON[key], color=color, alpha=.5, linestyle="--")
                ax.set_ylabel("ADC")
            for key, label in (("irpps", "IR"), ("headingpps", "Heading/Recovery"), ("steerpps", "Final steering")):
                axes[3].plot(x, [num(r, key) for r in rows], label=label)
            axes[3].set_ylabel("Steer (PPS)")
            scale = axes[3].twinx()
            scale.plot(x, [num(r, "corridor100") for r in rows], "k--", alpha=.55, label="Corridor")
            scale.set_ylabel("Corridor (%)")
            axes[4].plot(x, [num(r, "cross100") / 100 for r in rows], label="Cross-track (mm)")
            axes[4].plot(x, [num(r, "yawerr100") / 100 for r in rows], label="Heading (deg)")
            axes[4].set_ylabel("Error")
            for ax in axes:
                ax.grid(alpha=.2)
                ax.legend(loc="upper left", ncols=3)
            axes[-1].set_xlabel(xlabel)
            fig.suptitle(f"{run} | Schema 5 diagonal telemetry")
            fig.savefig(OUT / "plots" / f"{run}_{suffix}.png", dpi=140)
            plt.close(fig)


def calibration_audit():
    """Read all raw calibration CSV and quantify repeat structure on resampled data."""
    evidence = []
    for path in sorted(SPP.rglob("*.csv")):
        name = path.relative_to(SPP).as_posix()
        if name.startswith("maze_runs/") or not any(key in name.lower() for key in (
            "calibration", "mode 7 - motion turn", "mode 7 - ir test", "all sensors test", "mpu test"
        )):
            continue
        rows = read_csv(path)
        ev = load_events(path.with_suffix(".events.txt"))
        evidence.append(prior_row(name, rows, ev, "workspace"))
    # Read lost Mode 7 and diagonal calibration evidence out of the parent tree.
    previous_names = set(git("ls-tree", "-r", "--name-only", HISTORICAL, "--", "logs/spp_runs").splitlines())
    for name in sorted(previous_names):
        if not re.search(r"/(?:DIAG_[^/]+/|calibration/diagonal/).*20261205_\d+_\d+_COM\d+\.csv$", name):
            continue
        if (ROOT / name).is_file():
            continue
        rows = list(csv.DictReader(git("show", f"{HISTORICAL}:{name}").splitlines()))
        previous = name.removesuffix(".csv") + ".events.txt"
        ev = events(git("show", f"{HISTORICAL}:{previous}").splitlines()) if previous in previous_names else []
        evidence.append(prior_row(name, rows, ev, HISTORICAL))
    for path in sorted(SPP.glob("arc_tuning_*.json")):
        trace = json.loads(path.read_text(encoding="utf-8-sig"))
        row = {"source": path.relative_to(ROOT).as_posix(), "origin": "workspace", "json_keys": ",".join(trace)}
        for key in ("status", "reason", "success", "outcome", "stage", "schema"):
            if key in trace:
                row[key] = trace[key]
        for key, value in trace.items():
            if isinstance(value, list):
                row[f"{key}_count"] = len(value)
        evidence.append(row)
    write_csv("PRIOR_EVIDENCE.csv", evidence)

    resampled = ROOT / "results/diagonal_calibration/preprocessing/resampled.csv"
    groups = defaultdict(list)
    for row in read_csv(resampled):
        groups[row["run_id"]].append(row)
    metrics = []
    fig, axes = plt.subplots(3, 2, figsize=(11, 9), sharex=True, layout="constrained")
    for key, ax in zip(CHANNELS, axes.flat):
        for run, rows in groups.items():
            center = rows[0]["offset_mm"] == "0" and rows[0]["dir_physical"] == "0"
            period = 254.558
            s = np.array(values(rows, "s_mm"))
            arr = np.array([num(row, key) for row in rows])
            mask = np.isfinite(arr) & (s <= 500)
            ax.plot(s[mask], arr[mask], color="#2764a5" if center else "#8996a3", alpha=.7 if center else .19)
            y = arr[mask]
            shifted = np.interp(s[mask] + period, s[mask], y, right=np.nan)
            overlap = np.isfinite(shifted)
            corr = (np.corrcoef(y[overlap], shifted[overlap])[0, 1]
                    if sum(overlap) > 20 and np.std(y[overlap]) and np.std(shifted[overlap]) else math.nan)
            if len(y):
                metrics.append({"run": run, "channel": key, "center_forward": int(center),
                                "offset_mm": rows[0]["offset_mm"], "physical_dir": rows[0]["dir_physical"],
                                "reason": rows[0]["reason"], "n_spatial": len(y), "on_adc": ON[key],
                                "max_adc": round(max(y), 1), "pct_ge_on": round(100 * np.mean(y >= ON[key]), 3),
                                "corr_at_254_558_mm": round(float(corr), 4) if math.isfinite(corr) else None})
        ax.axhline(ON[key], color="#c94732", linestyle="--", label=f"Schema 5 on ({ON[key]} ADC)")
        ax.set(title=key.upper(), ylabel="EMA10 (ADC)")
        ax.grid(alpha=.2)
        ax.legend(loc="upper right")
    for ax in axes[-1]:
        ax.set_xlabel("Distance from individual sweep origin (mm)")
    fig.suptitle("Diagonal calibration | center-forward blue, other offsets/directions gray")
    fig.savefig(OUT / "plots" / "diagonal_calibration_spatial.png", dpi=150)
    plt.close(fig)
    write_csv("DIAGONAL_IR_CALIBRATION.csv", metrics)


def prior_row(name, rows, ev, origin):
    data = {"source": name, "origin": origin, "rows": len(rows), "events": len(ev)}
    e_start = next((e for e in ev if e["event"] == "START"), {})
    e_settings = next((e for e in ev if e["event"] == "REC_START"), {})
    e_result = next((e for e in reversed(ev) if e["event"] in ("REC_RESULT", "RESULT")), {})
    data["event_result"] = " ".join(f"{k}={v}" for k, v in e_result.items() if k != "host")
    for fields, prefix in ((e_start, "start"), (e_settings, "config")):
        data.update({f"{prefix}_{k}": v for k, v in fields.items() if k not in ("host", "channel", "event")})
    for key in (*CHANNELS, "delta", "sp_l", "sp_r", "pps_l", "pps_r", "pwm_l", "pwm_r", "s100", "yaw_cd", "gz_cd", "bias_dps"):
        stats(data, rows, key)
    if "stage" in (rows[0] if rows else {}):
        data["stages"] = counts_text(rows, "stage")
    return data


def main():
    (OUT / "plots").mkdir(exist_ok=True)
    inv, summaries, diagonal, arc_gates, arc_history, perf_history = [], [], [], [], [], []
    tracked = set(git("ls-files", "--", "logs/spp_runs/maze_runs").splitlines())
    primary = {}
    for path in sorted(MAZE.rglob("*")):
        name = path.relative_to(ROOT).as_posix()
        if path.suffix == ".csv":
            rows = read_csv(path)
            columns = "|".join(rows[0]) if rows else ""
            inv.append({"source": name, "type": "csv", "count": len(rows), "schema": columns,
                        "tracked": int(name in tracked)})
            if RUN_NAME.fullmatch(path.stem) and "." not in path.stem:
                primary[path.with_suffix("")] = rows
            elif path.name.endswith(".arc_summary.csv"):
                arc_history.extend({"source": name, **row} for row in rows)
            elif path.name.endswith(".performance.csv"):
                perf_history.extend({"source": name, **row} for row in rows)
        elif path.name.endswith(".events.txt"):
            lines = path.read_text(encoding="utf-8-sig", errors="replace").splitlines()
            ev = events(lines)
            inv.append({"source": name, "type": "events", "count": len(lines),
                        "schema": counts_text(ev, "event"), "tracked": int(name in tracked)})
            primary.setdefault(path.with_name(path.name.removesuffix(".events.txt")), [])
    for path, rows in sorted(primary.items()):
        ev = load_events(path.with_name(path.name + ".events.txt"))
        if not ev and not rows:
            continue
        summaries.append(summary(path.name, rows, ev))
        diagonal.extend(align_db(path.name, rows, ev))
        arc_gates.extend({"run": path.name, **e} for e in ev if e["channel"] == "MAZE" and
                         e["event"] in ("ARC_ARM", "ARC_DECISION", "ARC_EXIT", "LC", "PATH_FAULT"))
    write_csv("LOG_INVENTORY.csv", inv)
    write_csv("RUN_LOG_SUMMARY.csv", summaries)
    write_csv("DIAGONAL_RECOVERY_ANALYSIS.csv", diagonal)
    write_csv("ARC_EVENT_EVIDENCE.csv", arc_gates)
    write_csv("ARC_HISTORICAL_SUMMARIES.csv", arc_history)
    write_csv("ARC_HISTORICAL_TIMING.csv", perf_history)
    plot_db(diagonal)
    calibration_audit()
    priority = [s for s in summaries if s["priority"]]
    print("Files / CSV rows / event lines:", len(inv),
          sum(x["count"] for x in inv if x["type"] == "csv"),
          sum(x["count"] for x in inv if x["type"] == "events"))
    print("Primary runs / priority:", len(summaries), len(priority))
    for row in priority:
        print(*(row[k] for k in ("run", "mode", "speed_pps", "result", "steps", "device_result_ms",
                                 "arc_armed", "arc_started", "arc_completed", "pivot", "align",
                                 "distance_from_sampled_pps_mm", "host_minus_device_ms")))


if __name__ == "__main__":
    main()
