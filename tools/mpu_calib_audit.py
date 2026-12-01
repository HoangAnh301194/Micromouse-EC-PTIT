#!/usr/bin/env python3
"""MPU6050 calibration history logger and static-drift acceptance audit."""
from __future__ import annotations

import argparse
import csv
from datetime import datetime
import math
from pathlib import Path
from typing import Any

CAL_HISTORY_COLUMNS = (
    "host_time",
    "port",
    "event",
    "cal_ms",
    "bias_dps",
    "prev_bias_dps",
    "bias_delta_dps",
    "retries",
    "reason",
    "blocks",
    "max_std_dps",
    "span_dps",
    "mean_span_dps",
    "fresh",
    "errors",
    "timeouts",
    "busy",
)


def _parse_int_fields(parts: list[str]) -> dict[str, int]:
    out: dict[str, int] = {}
    for item in parts:
        key, sep, val = item.partition("=")
        if sep and key:
            try:
                out[key] = int(val)
            except ValueError:
                pass
    return out


def parse_mpu_cal_line(line: str) -> dict[str, Any] | None:
    """Parse TEST,MPU,READY,... or TEST,MPU,CAL,... status line."""
    text = line.strip()
    if text.startswith("TEST,MPU,READY,"):
        fields = _parse_int_fields(text.split(",")[3:])
        bias = fields["bias_mdps"] / 1000.0 if "bias_mdps" in fields else None
        prev = fields["prev_mdps"] / 1000.0 if "prev_mdps" in fields else None
        delta = (bias - prev) if (bias is not None and prev is not None) else None
        return {
            "event": "READY",
            "cal_ms": fields.get("cal_ms"),
            "bias_dps": bias,
            "prev_bias_dps": prev,
            "bias_delta_dps": delta,
            "retries": fields.get("retries"),
            "reason": 0,
            "blocks": fields.get("blocks"),
            "max_std_dps": fields["max_std_mdps"] / 1000.0 if "max_std_mdps" in fields else None,
            "span_dps": fields["span_mdps"] / 1000.0 if "span_mdps" in fields else None,
            "mean_span_dps": fields["mean_span_mdps"] / 1000.0 if "mean_span_mdps" in fields else None,
            "fresh": None,
            "errors": None,
            "timeouts": None,
            "busy": None,
        }
    if text.startswith("TEST,MPU,CAL,"):
        fields = _parse_int_fields(text.split(",")[3:])
        return {
            "event": "CAL",
            "state": fields.get("state"),
            "samples": fields.get("samples"),
            "retries": fields.get("retries"),
            "reason": fields.get("reason"),
            "fresh": fields.get("fresh"),
            "errors": fields.get("errors"),
            "timeouts": fields.get("timeouts"),
            "busy": fields.get("busy"),
        }
    return None


def _fmt(val: Any, fmt: str = "") -> str:
    if val is None:
        return ""
    return format(val, fmt) if fmt else str(val)


def record_mpu_cal_event(
    root: Path,
    line: str,
    port: str = "",
    host_time: str | None = None,
) -> Path | None:
    """Append READY (with metrics) or FAILED (state=4) MPU calibration event to CSV."""
    parsed = parse_mpu_cal_line(line)
    if parsed is None:
        return None
    if parsed["event"] == "READY" and parsed.get("cal_ms") is None and parsed.get("bias_dps") is None:
        return None
    if parsed["event"] == "CAL" and parsed.get("state") != 4:
        return None
    event_name = "READY" if parsed["event"] == "READY" else "FAILED"
    root.mkdir(parents=True, exist_ok=True)
    path = root / "mpu_calibration_history.csv"
    write_header = not path.exists() or path.stat().st_size == 0
    row = [
        host_time or datetime.now().isoformat(timespec="milliseconds"),
        port,
        event_name,
        _fmt(parsed.get("cal_ms")),
        _fmt(parsed.get("bias_dps"), ".3f"),
        _fmt(parsed.get("prev_bias_dps"), ".3f"),
        _fmt(parsed.get("bias_delta_dps"), "+.3f"),
        _fmt(parsed.get("retries")),
        _fmt(parsed.get("reason")),
        _fmt(parsed.get("blocks")),
        _fmt(parsed.get("max_std_dps"), ".3f"),
        _fmt(parsed.get("span_dps"), ".3f"),
        _fmt(parsed.get("mean_span_dps"), ".3f"),
        _fmt(parsed.get("fresh")),
        _fmt(parsed.get("errors")),
        _fmt(parsed.get("timeouts")),
        _fmt(parsed.get("busy")),
    ]
    with path.open("a", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        if write_header:
            writer.writerow(CAL_HISTORY_COLUMNS)
        writer.writerow(row)
    return path


def _shortest_delta_deg(curr: float, prev: float) -> float:
    return ((curr - prev + 180.0) % 360.0) - 180.0


def audit_mpu_csv(csv_path: Path) -> dict[str, Any]:
    """Compute static drift, noise, freshness, and acceptance status from MPU Test CSV."""
    rows: list[dict[str, str]] = []
    with csv_path.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            rows.append(row)

    total = len(rows)
    if total == 0:
        raise ValueError(f"Empty MPU CSV: {csv_path}")

    valid_rows: list[tuple[int | None, float, int | None, float | None]] = []
    invalid_rows = 0
    for row in rows:
        if row.get("valid") != "1" or not row.get("yaw_deg"):
            invalid_rows += 1
            continue
        mcu_ms = int(row["mcu_ms"]) if row.get("mcu_ms") else None
        yaw_deg = float(row["yaw_deg"])
        age_us = int(row["age_us"]) if row.get("age_us") else None
        gz_dps = float(row["gz_dps"]) if row.get("gz_dps") else None
        valid_rows.append((mcu_ms, yaw_deg, age_us, gz_dps))

    valid_count = len(valid_rows)
    valid_pct = 100.0 * valid_count / total
    if valid_count < 2:
        return {
            "path": str(csv_path),
            "total_rows": total,
            "valid_rows": valid_count,
            "invalid_rows": invalid_rows,
            "valid_pct": valid_pct,
            "verdict": "FAIL",
            "reason": "insufficient_valid_samples",
        }

    ms_vals = [r[0] for r in valid_rows if r[0] is not None]
    duration_s = (ms_vals[-1] - ms_vals[0]) / 1000.0 if len(ms_vals) >= 2 else 0.0
    sample_rate_hz = (valid_count - 1) / duration_s if duration_s > 0.0 else 0.0

    ages = sorted(r[2] for r in valid_rows if r[2] is not None)
    max_age_us = ages[-1] if ages else None
    p95_age_us = ages[min(len(ages) - 1, int(0.95 * (len(ages) - 1)))] if ages else None

    unwrapped_drift = 0.0
    for idx in range(1, valid_count):
        unwrapped_drift += _shortest_delta_deg(valid_rows[idx][1], valid_rows[idx - 1][1])
    yaw_start = valid_rows[0][1]
    yaw_end = valid_rows[-1][1]
    drift_deg_per_min = (unwrapped_drift / duration_s * 60.0) if duration_s > 0.0 else 0.0

    gz_vals = [r[3] for r in valid_rows if r[3] is not None]
    if gz_vals:
        gz_mean = sum(gz_vals) / len(gz_vals)
        gz_var = sum((g - gz_mean) ** 2 for g in gz_vals) / len(gz_vals)
        gz_std = math.sqrt(gz_var)
        gz_max_abs = max(abs(g) for g in gz_vals)
    else:
        gz_mean = gz_std = gz_max_abs = None

    checks = {
        "duration_ge_30s": duration_s >= 30.0,
        "valid_pct_ge_99": valid_pct >= 99.0,
        "max_age_le_3000us": (max_age_us is not None and max_age_us <= 3000),
        "drift_rate_le_0p5_deg_per_min": abs(drift_deg_per_min) <= 0.50,
        "gz_mean_le_0p05_dps": (gz_mean is None or abs(gz_mean) <= 0.05),
    }
    if not checks["valid_pct_ge_99"] or not checks["max_age_le_3000us"]:
        verdict = "FAIL"
    elif all(checks.values()):
        verdict = "PASS"
    else:
        verdict = "WARN"

    return {
        "path": str(csv_path),
        "total_rows": total,
        "valid_rows": valid_count,
        "invalid_rows": invalid_rows,
        "valid_pct": valid_pct,
        "duration_s": duration_s,
        "sample_rate_hz": sample_rate_hz,
        "max_age_us": max_age_us,
        "p95_age_us": p95_age_us,
        "yaw_start_deg": yaw_start,
        "yaw_end_deg": yaw_end,
        "yaw_drift_deg": unwrapped_drift,
        "drift_deg_per_min": drift_deg_per_min,
        "gz_mean_dps": gz_mean,
        "gz_std_dps": gz_std,
        "gz_max_abs_dps": gz_max_abs,
        "checks": checks,
        "verdict": verdict,
    }


def load_cal_history(history_path: Path) -> list[dict[str, str]]:
    if not history_path.is_file():
        return []
    with history_path.open("r", encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def _find_mpu_csvs(root: Path) -> list[Path]:
    return sorted(
        p for p in root.glob("Mode 7 - MPU Test - */continuous_data.csv")
        if not p.parent.name.startswith("Mode 7 - MPU Test - Pivot ")
    )


def _find_pivot_csvs(root: Path) -> list[Path]:
    return sorted(root.glob("Mode 7 - MPU Test - Pivot */continuous_data.csv"))


def audit_pivot_csv(csv_path: Path) -> dict[str, Any]:
    """Summarize Pivot relative angle vs target from PIVOT_CSV continuous_data.csv."""
    with csv_path.open("r", encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    total = len(rows)
    valid_rows = [r for r in rows if r.get("valid") == "1" and r.get("angle_deg")]
    if not valid_rows:
        return {"path": str(csv_path), "total_rows": total, "valid_rows": 0, "verdict": "FAIL"}
    target = float(valid_rows[-1]["target_deg"]) if valid_rows[-1].get("target_deg") else None
    final_angle = float(valid_rows[-1]["angle_deg"])
    ages = [int(r["age_us"]) for r in valid_rows if r.get("age_us")]
    ms_vals = [int(r["mcu_ms"]) for r in valid_rows if r.get("mcu_ms")]
    duration_s = (ms_vals[-1] - ms_vals[0]) / 1000.0 if len(ms_vals) >= 2 else 0.0
    max_age_us = max(ages) if ages else None
    err_deg = (final_angle - target) if target is not None else None
    valid_pct = 100.0 * len(valid_rows) / total if total else 0.0
    verdict = "PASS" if (valid_pct >= 99.0 and (max_age_us is None or max_age_us <= 3000) and (err_deg is None or abs(err_deg) <= 3.0)) else "WARN"
    return {
        "path": str(csv_path),
        "total_rows": total,
        "valid_rows": len(valid_rows),
        "valid_pct": valid_pct,
        "duration_s": duration_s,
        "target_deg": target,
        "final_angle_deg": final_angle,
        "error_deg": err_deg,
        "max_age_us": max_age_us,
        "verdict": verdict,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Audit MPU calibration history and static drift CSV logs.")
    parser.add_argument("--root", type=Path,
                        default=Path(__file__).resolve().parents[1] / "logs" / "spp_runs",
                        help="SPP logs root directory (default: logs/spp_runs)")
    parser.add_argument("--csv", type=Path, default=None,
                        help="Specific Mode 7 - MPU Test continuous_data.csv to audit")
    parser.add_argument("--all", action="store_true",
                        help="Audit all Mode 7 - MPU Test CSV files under --root")
    args = parser.parse_args(argv)

    history = load_cal_history(args.root / "mpu_calibration_history.csv")
    if history:
        print(f"=== MPU Calibration History ({len(history)} records) ===")
        for rec in history[-10:]:
            print(
                f"  {rec.get('host_time','')} | {rec.get('event','')} | "
                f"cal_ms={rec.get('cal_ms','')} | bias={rec.get('bias_dps','')} dps "
                f"(prev={rec.get('prev_bias_dps','')}, delta={rec.get('bias_delta_dps','')}) | "
                f"std={rec.get('max_std_dps','')} | span={rec.get('span_dps','')} | "
                f"mean_span={rec.get('mean_span_dps','')} | retries={rec.get('retries','')}"
            )
    else:
        print(f"No calibration history found at {args.root / 'mpu_calibration_history.csv'}")

    csvs = [args.csv] if args.csv else _find_mpu_csvs(args.root)
    if not csvs:
        print(f"No Mode 7 - MPU Test CSV files found under {args.root}")
        return 0
    if not args.csv and not args.all:
        csvs = [csvs[-1]]

    print("\n=== MPU Static Drift Audit ===")
    for path in csvs:
        res = audit_mpu_csv(path)
        print(f"File: {res['path']}")
        if "duration_s" not in res:
            print(f"  Verdict: {res['verdict']} ({res.get('reason', '')})")
            continue
        print(
            f"  Verdict: {res['verdict']} | duration={res['duration_s']:.2f}s | "
            f"samples={res['valid_rows']}/{res['total_rows']} ({res['valid_pct']:.2f}%) | "
            f"rate={res['sample_rate_hz']:.2f} Hz"
        )
        print(
            f"  Drift: {res['yaw_drift_deg']:+.3f} deg ({res['drift_deg_per_min']:+.3f} deg/min) | "
            f"yaw {res['yaw_start_deg']:.2f} -> {res['yaw_end_deg']:.2f} deg"
        )
        if res["gz_mean_dps"] is not None:
            print(
                f"  Gyro Z: mean={res['gz_mean_dps']:+.4f} dps | std={res['gz_std_dps']:.4f} dps | "
                f"max|gz|={res['gz_max_abs_dps']:.3f} dps"
            )
        print(
            f"  Freshness: max_age={res['max_age_us']} us | p95_age={res['p95_age_us']} us | "
            f"checks={res['checks']}"
        )

    if not args.csv:
        pivots = _find_pivot_csvs(args.root)
        if pivots:
            if not args.all:
                pivots = [pivots[-1]]
            print("\n=== MPU Pivot Telemetry Summary ===")
            for path in pivots:
                pr = audit_pivot_csv(path)
                if pr["valid_rows"] == 0:
                    print(f"File: {pr['path']}\n  Verdict: FAIL (no valid samples)")
                    continue
                print(
                    f"File: {pr['path']}\n"
                    f"  Verdict: {pr['verdict']} | target={pr['target_deg']:.0f} deg | "
                    f"final={pr['final_angle_deg']:+.2f} deg | err={pr['error_deg']:+.2f} deg | "
                    f"duration={pr['duration_s']:.2f}s | samples={pr['valid_rows']}/{pr['total_rows']} | "
                    f"max_age={pr['max_age_us']} us"
                )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
