#!/usr/bin/env python3
"""Synthetic regression tests for tools/longitudinal_cal (Stage 1).

NOTE: Synthetic curves test software ingestion, binning, threshold extraction,
phase-shift estimation, and PNG/HTML/JSON/C output — NOT physical robot hardware.
"""
from __future__ import annotations

import csv
import datetime
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from longitudinal_cal import (  # noqa: E402
    DEFAULT_MM_PER_COUNT,
    analyze_static_mapping,
    export_report_bundle,
    load_static_runs,
)
from longitudinal_cal.cli import main as cli_main  # noqa: E402


def _sim_post_adc(x_mm: float, edge_mm: float = 126.0, peak: float = 420.0, floor: float = 20.0) -> int:
    rise = 0.5 * (1.0 + math.erf((x_mm - (edge_mm - 12.0)) / 3.5))
    fall = 0.5 * (1.0 + math.erf((edge_mm - x_mm) / 6.0))
    val = floor + (peak - floor) * rise * fall
    return int(round(max(0.0, min(4095.0, val))))


def _sim_wall_adc(x_mm: float, edge_mm: float = 126.0, peak: float = 750.0, floor: float = 20.0) -> int:
    fall = 0.5 * (1.0 + math.erf((edge_mm - x_mm) / 6.0))
    val = floor + (peak - floor) * fall
    return int(round(max(0.0, min(4095.0, val))))


def _write_mode7_all_csv(
    path: Path,
    passes: list[dict],
    step_mm: float = 0.5,
) -> None:
    """Write a synthetic Mode 7 All Sensors CSV supporting time gaps and slipped wheels."""
    path.parent.mkdir(parents=True, exist_ok=True)
    t_cur = datetime.datetime(2026, 12, 2, 1, 30, 0)
    enc_l_acc = 0.0
    enc_r_acc = 0.0
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow([
            "timestamp", "ENC_L", "ENC_R", "ir_valid",
            "L0", "L45", "L90", "R0", "R45", "R90",
            "mpu_valid", "yaw_cd", "gz_cd",
        ])
        for cfg in passes:
            t_cur += datetime.timedelta(seconds=cfg.get("gap_before_s", 0.0))
            if cfg.get("reset_enc", False):
                enc_l_acc = cfg.get("enc_offset", 0.0) / DEFAULT_MM_PER_COUNT
                enc_r_acc = enc_l_acc
            else:
                enc_l_acc += cfg.get("enc_offset", 0.0) / DEFAULT_MM_PER_COUNT
                enc_r_acc += cfg.get("enc_offset", 0.0) / DEFAULT_MM_PER_COUNT

            is_wall = cfg["is_wall"]
            yaw_start = cfg.get("yaw_start", 0.0)
            yaw_drift = cfg.get("yaw_drift", 0.0)
            lift_right = cfg.get("lift_right", False)
            wall_floor = cfg.get("wall_floor", 20.0)

            n_steps = int(round(164.0 / step_mm))
            base_l = enc_l_acc
            base_r = enc_r_acc
            for idx in range(n_steps):
                x = idx * step_mm
                dx_cnt = x / DEFAULT_MM_PER_COUNT
                cnt_l = int(round(base_l + dx_cnt))
                cnt_r = int(round(base_r)) if lift_right else int(round(base_r + dx_cnt))
                fn = _sim_wall_adc if is_wall else _sim_post_adc
                l0 = fn(x, 126.0, 760.0 if is_wall else 430.0, wall_floor if is_wall else 20.0)
                r0 = fn(x, 126.0, 740.0 if is_wall else 415.0, 20.0)
                l45 = fn(x, 114.0, 620.0 if is_wall else 390.0, 20.0)
                r45 = fn(x, 114.0, 610.0 if is_wall else 385.0, 20.0)
                yaw_now = yaw_start + yaw_drift * (x / 164.0)
                writer.writerow([
                    (t_cur + datetime.timedelta(milliseconds=50 * idx)).isoformat(timespec="milliseconds"),
                    cnt_l, cnt_r, 1,
                    l0, l45, 30, r0, r45, 28,
                    1, int(round(yaw_now * 100.0)), 0,
                ])
            enc_l_acc = base_l + 164.0 / DEFAULT_MM_PER_COUNT
            enc_r_acc = base_r if lift_right else base_r + 164.0 / DEFAULT_MM_PER_COUNT
            t_cur += datetime.timedelta(milliseconds=50 * n_steps)

        # Invalid IR sample must be ignored safely
        writer.writerow([
            (t_cur + datetime.timedelta(milliseconds=50)).isoformat(timespec="milliseconds"),
            0, 0, 0,
            4095, 4095, 4095, 4095, 4095, 4095, 1, 0, 0,
        ])


class LongitudinalCalLabTest(unittest.TestCase):
    def test_time_gap_split_relative_yaw_and_wheel_slip_rejection(self) -> None:
        with TemporaryDirectory() as tmp:
            p = Path(tmp) / "combined_start_stop.csv"
            _write_mode7_all_csv(
                p,
                passes=[
                    {"is_wall": False, "yaw_start": -11.0, "yaw_drift": 1.0, "gap_before_s": 0.0},
                    {"is_wall": False, "yaw_start": -10.5, "yaw_drift": 1.5, "gap_before_s": 5.0, "lift_right": True},
                    {"is_wall": True,  "yaw_start": -10.0, "yaw_drift": 10.0, "gap_before_s": 5.0},
                ],
            )
            # Run 1 kept despite -11 deg startup yaw offset; Run 2 dropped by wheel slip;
            # Run 3 drops tail rows past 8 deg relative yaw (~131..164 mm) while keeping 0..131 mm.
            runs, warnings = load_static_runs(
                [p],
                ("L0", "R0", "L45", "R45"),
                auto_split=True,
                time_gap_s=0.5,
                max_yaw_deg=8.0,
                yaw_mode="relative",
                max_lr_skew_mm=12.0,
                min_travel_mm=100.0,
            )
            self.assertEqual(len(runs), 2)
            self.assertEqual(runs[0].pass_index, 1)
            self.assertEqual(runs[1].pass_index, 3)
            self.assertTrue(any("wheel slip" in w for w in warnings))
            self.assertTrue(any("high-yaw" in w for w in warnings))

    def test_elevated_wall_tail_floor_keeps_t_fall_on_slope(self) -> None:
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            combined_csv = root / "all_runs.csv"
            out_dir = root / "out"

            # Single file containing 2 post runs (segs 1,2) and 2 wall runs (segs 3,4)
            # where L0 wall tail stays elevated at ~90 ADC (must not trap T_fall <= 90).
            _write_mode7_all_csv(
                combined_csv,
                passes=[
                    {"is_wall": False, "yaw_start": -12.0, "yaw_drift": 1.0, "gap_before_s": 0.0},
                    {"is_wall": False, "yaw_start": -11.5, "yaw_drift": -0.8, "gap_before_s": 4.0},
                    {"is_wall": True,  "yaw_start": -11.0, "yaw_drift": 0.6, "gap_before_s": 6.0, "wall_floor": 90.0},
                    {"is_wall": True,  "yaw_start": -10.8, "yaw_drift": -0.5, "gap_before_s": 4.0, "wall_floor": 90.0},
                ],
            )

            summary = analyze_static_mapping(
                [combined_csv],
                [combined_csv],
                channels=("L0", "R0", "L45", "R45"),
                cell_length_mm=165.0,
                bin_step_mm=1.0,
                auto_split=True,
                post_segments=(1, 2),
                wall_segments=(3, 4),
                max_yaw_deg=8.0,
            )
            self.assertEqual(summary.post_run_count, 2)
            self.assertEqual(summary.wall_run_count, 2)
            self.assertGreater(summary.channels["L0"].t_fall, 95)

            for ch in ("L0", "R0", "L45", "R45"):
                cal = summary.channels[ch]
                self.assertTrue(cal.quality_ok, f"{ch} failed: {cal.quality_notes}")
                self.assertLess(cal.t_fall, cal.t_post)
                self.assertLess(cal.t_post, cal.t_wall)
                self.assertIsNotNone(cal.dx_shift_mm)
                self.assertGreater(cal.dx_shift_mm, 1.0)
                self.assertLess(cal.dx_shift_mm, 15.0)

            files = export_report_bundle(summary, out_dir)
            for key in ("summary_json", "c_header", "viewer_html", "overlay_png"):
                self.assertTrue(files[key].is_file(), f"Missing {key}")
            self.assertTrue(files["overlay_png"].read_bytes().startswith(b"\x89PNG\r\n\x1a\n"))
            parsed = json.loads(files["summary_json"].read_text(encoding="utf-8"))
            self.assertEqual(parsed["post_run_count"], 2)
            self.assertIn("LC_STATIC_CANDIDATE", files["c_header"].read_text(encoding="utf-8"))

    def test_cli_inspect_and_analyze_single_combined_file(self) -> None:
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            combined = root / "all.csv"
            out_dir = root / "cli_out"
            _write_mode7_all_csv(
                combined,
                passes=[
                    {"is_wall": False, "gap_before_s": 0.0},
                    {"is_wall": True, "gap_before_s": 5.0},
                ],
            )
            self.assertEqual(cli_main(["inspect", str(combined), "--auto-split", "--empirical-165"]), 0)
            rc = cli_main([
                "analyze",
                "--post", str(combined), "--post-segs", "1",
                "--wall", str(combined), "--wall-segs", "2",
                "--out", str(out_dir),
                "--auto-split", "--wheel-source", "left", "--pair", "L0_R0",
            ])
            self.assertEqual(rc, 0)
            parsed = json.loads((out_dir / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(parsed["cell_length_mm"], 180.0)
            self.assertTrue((out_dir / "profile_overlay.png").is_file())


if __name__ == "__main__":
    unittest.main()
