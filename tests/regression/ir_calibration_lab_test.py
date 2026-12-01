#!/usr/bin/env python3
"""Synthetic regression for Classic SPP IR CSV ingestion and 3-model evaluation.

NOTE: Synthetic math curves only verify software fitting, monotonicity, holdout
scoring, and C header generation — NEVER treat as physical IR hardware evidence.
"""
from __future__ import annotations
import csv
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import ir_calibration_lab as lab


def _write_spp_csv(path: Path, l0_val: int, r0_val: int, n_valid: int = 40) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["valid", "L0", "L45", "L90", "R0", "R45", "R90"])
        # Stale/invalid rows must be ignored by open_trace_stats
        w.writerow(["0", "3999", "3999", "3999", "3999", "3999", "3999"])
        for k in range(n_valid):
            jitter = (k % 3) - 1
            w.writerow([
                "1",
                str(max(0, min(4095, l0_val + jitter))),
                "120",
                "15",
                str(max(0, min(4095, r0_val - jitter))),
                "130",
                "18",
            ])


def _write_uart_csv(path: Path, channel: str, ema10_val: float, n: int = 25) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["seq", "channel", "raw", "ema10"])
        for k in range(n):
            w.writerow([k, channel, int(ema10_val), f"{ema10_val + ((k % 3) - 1) * 0.2:.2f}"])


def main() -> None:
    with TemporaryDirectory() as tmp_str:
        tmp = Path(tmp_str)
        runs_dir = tmp / "spp_runs"

        # 1) Simulate L0 following Harrison rational law: adc = 42000 / (d + 4) - 80
        #    and R0 following power-law: adc = 180000 * (d ^ -1.45) + 25
        def sim_l0_adc(d_mm: float) -> int:
            return int(round(42000.0 / (d_mm + 4.0) - 80.0))

        def sim_r0_adc(d_mm: float) -> int:
            return int(round(180000.0 * (d_mm ** -1.45) + 25.0))

        train_distances = [15.0, 20.0, 25.0, 35.0, 45.0, 60.0, 75.0]
        test_distances = [18.0, 30.0, 40.0, 52.0, 68.0]

        manifest_rows = []
        idx = 0
        # Add one open/no-wall take
        nw_csv = runs_dir / "Mode 7 - IR Test - 000_nowall" / "continuous_data.csv"
        _write_spp_csv(nw_csv, l0_val=12, r0_val=19)

        for d in train_distances:
            for rep in (1, 2):
                idx += 1
                p = runs_dir / f"Mode 7 - IR Test - {idx:03d}" / "continuous_data.csv"
                offset = 2 if rep == 1 else -2
                _write_spp_csv(p, sim_l0_adc(d) + offset, sim_r0_adc(d) - offset)
                manifest_rows.append((p, d, f"tr_{int(d)}_{rep}", "train"))

        for d in test_distances:
            idx += 1
            p = runs_dir / f"Mode 7 - IR Test - {idx:03d}" / "continuous_data.csv"
            _write_spp_csv(p, sim_l0_adc(d), sim_r0_adc(d))
            manifest_rows.append((p, d, f"te_{int(d)}", "test"))

        # Test spp-manifest scaffolding first
        scaffold = tmp / "scaffold_manifest.csv"
        assert lab.main([
            "spp-manifest",
            "--runs-dir", str(runs_dir),
            "--output", str(scaffold),
            "--channels", "L0,R0",
        ]) == 0
        with scaffold.open(newline="", encoding="utf-8") as f:
            sc_rows = list(csv.DictReader(f))
        assert len(sc_rows) == (1 + len(manifest_rows)) * 2
        assert sc_rows[0]["median_adc_preview"] == "12.0"

        # Build labelled manifest leaving L45 unlabelled (blank distance_mm -> safely skipped)
        labelled = tmp / "labelled_manifest.csv"
        with labelled.open("w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=lab.FIELDS)
            w.writeheader()
            w.writerow({
                "trace_path": str(nw_csv), "channel": "L0", "distance_mm": "no_wall",
                "trial_id": "nw_1", "surface": "white_matte", "light": "room", "split": "no_wall",
            })
            w.writerow({
                "trace_path": str(nw_csv), "channel": "L45", "distance_mm": "",
                "trial_id": "blank_ignored", "surface": "white_matte", "light": "room", "split": "train",
            })
            for p, d, tid, sp in manifest_rows:
                for ch in ("L0", "R0"):
                    w.writerow({
                        "trace_path": str(p), "channel": ch, "distance_mm": str(d),
                        "trial_id": tid, "surface": "white_matte", "light": "room", "split": sp,
                    })

        out_dir = tmp / "out"
        assert lab.main(["fit", "--manifest", str(labelled), "--output", str(out_dir)]) == 0
        report = json.loads((out_dir / "calibration_report.json").read_text(encoding="utf-8"))
        assert report["evaluated_methods"] == ["pava_lut", "rational_harrison", "power_law"]
        assert set(report["channel_groups"].keys()) == {
            "L0::white_matte::room", "R0::white_matte::room",
        }

        for gkey in ("L0::white_matte::room", "R0::white_matte::room"):
            grp = report["channel_groups"][gkey]
            assert grp["any_method_gate_passed"] is True
            for mkey in ("pava_lut", "rational_harrison", "power_law"):
                m = grp["methods"][mkey]
                assert m["fitted"] is True
                assert m["holdout"]["evaluated_n"] == len(test_distances)
                assert m["holdout"]["unusable_n"] == 0
                assert m["offline_gate_passed"] is True, (gkey, mkey, m)

        # Analytic models should achieve sub-millimetre RMSE on smooth holdout midpoints
        l0_rat = report["channel_groups"]["L0::white_matte::room"]["methods"]["rational_harrison"]
        r0_pow = report["channel_groups"]["R0::white_matte::room"]["methods"]["power_law"]
        assert l0_rat["holdout"]["rmse_mm"] < 0.5, l0_rat
        assert r0_pow["holdout"]["rmse_mm"] < 0.5, r0_pow
        assert report["channel_groups"]["L0::white_matte::room"]["no_wall_adc_median"] == 12.0

        # Verify no extrapolation outside observed ADC support
        knots = report["channel_groups"]["L0::white_matte::room"]["knots"]
        assert lab.predict_mm(knots, 4095.0) is None
        assert lab.predict_mm(knots, 5.0) is None

        # Verify legacy UART ir_filter_trace.csv compatibility + rollover warning detection
        uart_manifest = tmp / "uart_manifest.csv"
        with uart_manifest.open("w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=lab.FIELDS)
            w.writeheader()
            # 10mm dips below 15mm -> near-range optical rollover must be flagged!
            rollover_curve = [(10.0, 1400.0), (15.0, 1800.0), (25.0, 1100.0), (40.0, 620.0), (60.0, 320.0)]
            for d, adc in rollover_curve:
                for rep in (1, 2):
                    up = tmp / "uart" / f"u_{int(d)}_{rep}.csv"
                    _write_uart_csv(up, "L90", adc)
                    w.writerow({
                        "trace_path": str(up), "channel": "L90", "distance_mm": str(d),
                        "trial_id": f"u_{int(d)}_{rep}", "surface": "white_matte",
                        "light": "room", "split": "train",
                    })
        out_uart = tmp / "out_uart"
        rep_uart = lab.analyze(uart_manifest, out_uart)
        l90_grp = rep_uart["channel_groups"]["L90::white_matte::room"]
        assert l90_grp["near_range_rollover_detected"] is True
        l90_warns = " | ".join(l90_grp["warnings"])
        assert "rollover/flatness" in l90_warns, l90_warns

        # Verify generated outputs exist and C header has descending knots + arena_scale helper
        assert (out_dir / "model_comparison.csv").is_file()
        assert (out_dir / "lut_candidates.csv").is_file()
        assert (out_dir / "calibration_viewer.html").is_file()
        c_hdr = (out_dir / "ir_lut_candidates.h").read_text(encoding="utf-8")
        assert "IR_LutAdcToMm" in c_hdr and "IR_LUT_KNOTS_L0__WHITE_MATTE__ROOM" in c_hdr

    print("ir_calibration_lab_test: PASS — SPP CSV + 3-model comparison verified")


if __name__ == "__main__":
    main()
