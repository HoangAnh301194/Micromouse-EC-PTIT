#!/usr/bin/env python3
"""Regression tests for MPU recalibration controls, history CSV, and static drift audit."""
from __future__ import annotations

import csv
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from mpu_calib_audit import audit_mpu_csv, load_cal_history, parse_mpu_cal_line, record_mpu_cal_event


def main() -> None:
    ready_line = (
        "TEST,MPU,READY,START_ON_PC,cal_ms=9012,bias_mdps=-1234,prev_mdps=-1180,"
        "retries=0,blocks=8,max_std_mdps=185,span_mdps=920,mean_span_mdps=45"
    )
    parsed = parse_mpu_cal_line(ready_line)
    assert parsed is not None
    assert parsed["event"] == "READY"
    assert parsed["cal_ms"] == 9012
    assert abs(parsed["bias_dps"] - (-1.234)) < 1e-6
    assert abs(parsed["prev_bias_dps"] - (-1.180)) < 1e-6
    assert abs(parsed["bias_delta_dps"] - (-0.054)) < 1e-6
    assert abs(parsed["max_std_dps"] - 0.185) < 1e-6
    assert abs(parsed["span_dps"] - 0.920) < 1e-6
    assert abs(parsed["mean_span_dps"] - 0.045) < 1e-6

    cal_fail = "TEST,MPU,CAL,state=4,samples=500,retries=3,reason=1,fresh=2100,errors=0,timeouts=0,busy=0"
    parsed_cal = parse_mpu_cal_line(cal_fail)
    assert parsed_cal is not None and parsed_cal["state"] == 4 and parsed_cal["reason"] == 1

    with TemporaryDirectory() as tmp:
        root = Path(tmp)
        assert record_mpu_cal_event(root, "TEST,MPU,READY,START_ON_PC", port="COM16") is None
        assert record_mpu_cal_event(
            root,
            "TEST,MPU,CAL,state=2,samples=1500,retries=0,reason=0,fresh=1500,errors=0,timeouts=0,busy=0",
            port="COM16",
        ) is None

        h1 = record_mpu_cal_event(root, ready_line, port="COM16", host_time="2026-12-01T23:40:00.000")
        h2 = record_mpu_cal_event(root, cal_fail, port="COM16", host_time="2026-12-01T23:41:00.000")
        assert h1 is not None and h1 == h2 and h1.is_file()
        rows = load_cal_history(h1)
        assert len(rows) == 2
        assert rows[0]["event"] == "READY" and rows[0]["bias_dps"] == "-1.234"
        assert rows[0]["bias_delta_dps"] == "-0.054" and rows[0]["mean_span_dps"] == "0.045"
        assert rows[1]["event"] == "FAILED" and rows[1]["retries"] == "3" and rows[1]["reason"] == "1"

        # Static drift CSV spanning 40s across 360/0 wrap boundary (+0.20 deg total drift).
        drift_csv = root / "mpu_static.csv"
        with drift_csv.open("w", encoding="utf-8", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["timestamp", "mcu_ms", "valid", "yaw_deg", "age_us", "gz_dps"])
            for i in range(801):
                ms = i * 50
                yaw = (359.90 + 0.20 * (i / 800.0)) % 360.0
                writer.writerow(["2026-12-01T23:42:00.000", ms, 1, f"{yaw:.2f}", 500 + (i % 400), "0.00"])
        res = audit_mpu_csv(drift_csv)
        assert res["verdict"] == "PASS", res
        assert abs(res["duration_s"] - 40.0) < 1e-6
        assert abs(res["yaw_drift_deg"] - 0.20) < 0.03
        assert res["max_age_us"] == 899

        # Excessive drift triggers WARN.
        bad_drift_csv = root / "mpu_drift.csv"
        with bad_drift_csv.open("w", encoding="utf-8", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["timestamp", "mcu_ms", "valid", "yaw_deg", "age_us", "gz_dps"])
            for i in range(601):
                ms = i * 50
                yaw = (1.50 * (i / 600.0)) % 360.0
                writer.writerow(["2026-12-01T23:43:00.000", ms, 1, f"{yaw:.2f}", 600, "0.05"])
        res_warn = audit_mpu_csv(bad_drift_csv)
        assert res_warn["verdict"] == "WARN", res_warn

    main_src = (ROOT / "src" / "main_runtime.c").read_text(encoding="utf-8")
    dash_src = (ROOT / "tools" / "classic_spp_dashboard.py").read_text(encoding="utf-8")
    assert "command == 'C'" in main_src
    assert "!Motor_OutputsLocked()" in main_src
    assert 'text="Calib MPU"' in dash_src
    assert "send_mpu_calib" in dash_src
    assert 'send_menu(b"C")' in dash_src
    assert 'b"C"' in dash_src
    import queue
    from classic_spp_dashboard import SPPReader
    reader = SPPReader(queue.Queue())
    class _Alive:
        def is_alive(self): return True
    reader.thread = _Alive()
    assert reader.send_menu(b"C") is True
    assert reader.commands.get_nowait() == b"C"
    print("mpu_calib_audit_test: PASS")


if __name__ == "__main__":
    main()
