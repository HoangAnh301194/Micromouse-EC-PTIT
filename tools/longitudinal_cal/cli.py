"""Command-line interface for longitudinal static mapping analysis."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Sequence

from .analyzer import (
    ALL_CHANNELS,
    DEFAULT_BIN_STEP_MM,
    DEFAULT_CELL_LENGTH_MM,
    DEFAULT_CHANNELS,
    DEFAULT_MM_PER_COUNT,
    EMPIRICAL_MM_PER_COUNT,
    analyze_static_mapping,
    load_static_runs,
)
from .report import export_report_bundle


def _parse_channels(raw: str) -> tuple[str, ...]:
    items = tuple(part.strip() for part in raw.split(",") if part.strip())
    if not items:
        raise argparse.ArgumentTypeError("channels list cannot be empty")
    invalid = [ch for ch in items if ch not in ALL_CHANNELS]
    if invalid:
        raise argparse.ArgumentTypeError(f"unsupported channels: {invalid}")
    return items


def _parse_int_list(raw: str) -> tuple[int, ...]:
    items = tuple(int(part.strip()) for part in raw.split(",") if part.strip())
    if not items or any(i < 1 for i in items):
        raise argparse.ArgumentTypeError("segment indices must be 1-based positive integers")
    return items


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="longitudinal_cal",
        description="Static mapping & longitudinal edge calibration tool (Stage 1).",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    inspect_p = sub.add_parser("inspect", help="Inspect Mode 7 All Sensors or x_mm CSV runs.")
    inspect_p.add_argument("csv", nargs="+", help="One or more CSV paths.")
    inspect_p.add_argument("--channels", type=_parse_channels, default=DEFAULT_CHANNELS)
    inspect_p.add_argument("--mm-per-count", type=float, default=DEFAULT_MM_PER_COUNT)
    inspect_p.add_argument("--empirical-165", action="store_true", help="Use 165.0/2414 mm/count.")
    inspect_p.add_argument("--zero-mode", choices=("first", "min", "raw"), default="first")
    inspect_p.add_argument("--wheel-source", choices=("avg", "left", "right"), default="avg")
    inspect_p.add_argument("--auto-split", action="store_true")
    inspect_p.add_argument("--time-gap-s", type=float, default=0.5)
    inspect_p.add_argument("--max-lr-skew-mm", type=float, default=None)
    inspect_p.add_argument("--min-travel-mm", type=float, default=0.0)

    an_p = sub.add_parser("analyze", help="Analyze post-only vs wall+post runs and export thresholds.")
    an_p.add_argument("--post", nargs="+", required=True, help="Post-only CSV file(s).")
    an_p.add_argument("--wall", nargs="+", required=True, help="Wall+post CSV file(s).")
    an_p.add_argument("--post-segs", type=_parse_int_list, default=None, help="1-based segment indices for post runs.")
    an_p.add_argument("--wall-segs", type=_parse_int_list, default=None, help="1-based segment indices for wall runs.")
    an_p.add_argument("--out", required=True, help="Output directory for JSON/HTML/PNG/C header.")
    an_p.add_argument("--channels", type=_parse_channels, default=DEFAULT_CHANNELS)
    an_p.add_argument("--pair", choices=("L0_R0", "L45_R45", "L90_R90"), default=None)
    an_p.add_argument("--cell-mm", type=float, default=DEFAULT_CELL_LENGTH_MM)
    an_p.add_argument("--bin-mm", type=float, default=DEFAULT_BIN_STEP_MM)
    an_p.add_argument("--mm-per-count", type=float, default=DEFAULT_MM_PER_COUNT)
    an_p.add_argument("--empirical-165", action="store_true", help="Use 165.0/2414 mm/count.")
    an_p.add_argument("--zero-mode", choices=("first", "min", "raw"), default="first")
    an_p.add_argument("--yaw-mode", choices=("relative", "absolute"), default="relative")
    an_p.add_argument("--wheel-source", choices=("avg", "left", "right"), default="avg")
    an_p.add_argument("--max-yaw-deg", type=float, default=8.0)
    an_p.add_argument("--max-lr-skew-mm", type=float, default=12.0)
    an_p.add_argument("--min-travel-mm", type=float, default=100.0)
    an_p.add_argument("--auto-split", action="store_true")
    an_p.add_argument("--time-gap-s", type=float, default=0.5)

    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    mm_per_count = EMPIRICAL_MM_PER_COUNT if getattr(args, "empirical_165", False) else args.mm_per_count

    if args.command == "inspect":
        runs, warnings = load_static_runs(
            args.csv,
            args.channels,
            mm_per_count=mm_per_count,
            zero_mode=args.zero_mode,
            wheel_source=args.wheel_source,
            auto_split=args.auto_split,
            time_gap_s=args.time_gap_s,
            max_lr_skew_mm=args.max_lr_skew_mm,
            min_travel_mm=args.min_travel_mm,
        )
        payload = {
            "runs": [
                {
                    "source": run.source_path,
                    "pass_index": run.pass_index,
                    "samples": len(run.rows),
                    "x_min_mm": round(min(r.x_mm for r in run.rows), 2),
                    "x_max_mm": round(max(r.x_mm for r in run.rows), 2),
                    "max_lr_skew_mm": round(max(r.enc_diff_mm for r in run.rows), 2),
                    "peaks": {ch: max(r.channels[ch] for r in run.rows) for ch in args.channels},
                }
                for run in runs
            ],
            "warnings": warnings,
        }
        print(json.dumps(payload, indent=2))
        return 0

    summary = analyze_static_mapping(
        args.post,
        args.wall,
        channels=args.channels,
        cell_length_mm=args.cell_mm,
        bin_step_mm=args.bin_mm,
        mm_per_count=mm_per_count,
        zero_mode=args.zero_mode,
        max_yaw_deg=args.max_yaw_deg,
        yaw_mode=args.yaw_mode,
        wheel_source=args.wheel_source,
        max_lr_skew_mm=args.max_lr_skew_mm,
        auto_split=args.auto_split,
        time_gap_s=args.time_gap_s,
        post_segments=args.post_segs,
        wall_segments=args.wall_segs,
        min_travel_mm=args.min_travel_mm,
    )
    outputs = export_report_bundle(summary, Path(args.out), pair=args.pair)
    print(f"Recommended pair: {summary.recommended_pair}")
    for ch, cal in summary.channels.items():
        x_p = f"{cal.x_edge_post_mm:.2f}" if cal.x_edge_post_mm is not None else "N/A"
        x_w = f"{cal.x_edge_wall_mm:.2f}" if cal.x_edge_wall_mm is not None else "N/A"
        dx = f"{cal.dx_shift_mm:+.2f}" if cal.dx_shift_mm is not None else "N/A"
        print(
            f"  {ch}: ok={cal.quality_ok} peak_post={cal.peak_post:.1f} peak_wall={cal.peak_wall:.1f} "
            f"T=({cal.t_fall},{cal.t_post},{cal.t_wall}) X_post={x_p} X_wall={x_w} shift={dx}"
        )
    print("Artifacts:", {k: str(v) for k, v in outputs.items()})
    return 0
