#!/usr/bin/env python3
"""Step 1: inspect EVERY diagonal sweep, including aborted and stationary runs.

No phase alignment, averaging across runs, LUT fitting or firmware changes.
Dependencies: numpy, pandas, matplotlib.
Run from the repository root: python tools/diagonal_preprocessing.py
"""
from __future__ import annotations

import argparse
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
CHANNELS = ["L0", "R0", "L45", "R45", "L90", "R90"]
SIGNALS = CHANNELS + [c.lower() for c in CHANNELS] + ["yaw_deg", "gz_dps"]
REQUIRED = ["ms", "s100", "offset_mm", "dir", "repeat", "yaw_cd", "gz_cd"] + CHANNELS + [c.lower() for c in CHANNELS]
COLORS = {-10: "#2166ac", -5: "#67a9cf", 0: "#555555", 5: "#ef8a62", 10: "#b2182b"}


def event_fields(line):
    return dict(re.findall(r"(\w+)=([^,\s]+)", line))


def read_events(path):
    start, end, bad = {}, {}, {}
    if path.exists():
        for line in path.read_text(encoding="utf-8-sig", errors="replace").splitlines():
            if "DGC,START," in line:
                start = event_fields(line)
            elif "DGC,END," in line:
                end = event_fields(line)
            elif "DGC,BAD_PUSH," in line:
                bad = event_fields(line)
    return start, end, bad


def integer(value):
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def spatial_profile(df, step, max_gap, limit=None):
    """Keep forward progress in acquisition order, collapse repeated positions.
    Regressing samples stay in raw_all.csv but do not enter the spatial curve.
    Never extrapolate; do not interpolate across an excessive gap.
    """
    if df.empty:
        return pd.DataFrame(columns=["s_mm"] + SIGNALS), 0, 0.0
    s = df["s_mm"].to_numpy(float)
    keep = s >= np.maximum.accumulate(s)
    back = int((~keep).sum())
    unique = (df.loc[keep, ["s_mm"] + SIGNALS]
              .groupby("s_mm", sort=True, as_index=False).median())
    x = unique["s_mm"].to_numpy(float)
    if len(x) == 1:
        # A stationary or very short run is still useful for inspection.
        if limit is not None and x[0] > limit:
            return unique.iloc[:0], back, 0.0
        return unique, back, 0.0
    gap = float(np.diff(x).max())
    lo, hi = x[0], x[-1]
    if limit is not None:
        hi = min(hi, limit)
    if hi < lo:
        return unique.iloc[:0], back, gap
    grid = np.arange(np.ceil(lo / step), np.floor(hi / step) + 1) * step
    # Include actual endpoints, even for a sub-step sweep.
    grid = np.unique(np.r_[lo, grid, hi])
    j = np.clip(np.searchsorted(x, grid, side="left"), 1, len(x)-1)
    observed = np.isclose(grid, x[j], atol=1e-8, rtol=0) | np.isclose(grid, x[j-1], atol=1e-8, rtol=0)
    valid = observed | ((x[j] - x[j-1]) <= max_gap)
    result = pd.DataFrame({"s_mm": grid})
    for col in SIGNALS:
        z = np.interp(grid, x, unique[col].to_numpy(float))
        z[~valid] = np.nan
        result[col] = z
    return result, back, gap


def read_run(path, root, args):
    run_id = path.relative_to(root).as_posix()
    sidecar = path.with_suffix(".events.txt")
    start, end, bad = read_events(sidecar)
    meta = {"run_id": run_id, "reason": end.get("reason", "NO_END"),
            "bad_reason": bad.get("why", ""), "target_reported_mm": integer(start.get("target_mm")),
            "firmware_samples": integer(end.get("samples")), "drops": integer(end.get("drops")),
            "event_present": sidecar.exists(), "parse_error": ""}
    try:
        raw = pd.read_csv(path, encoding="utf-8-sig")
        if not set(REQUIRED).issubset(raw.columns):
            raise ValueError("missing columns: " + ", ".join(sorted(set(REQUIRED)-set(raw.columns))))
        meta["input_rows"] = len(raw)
        for c in REQUIRED:
            raw[c] = pd.to_numeric(raw[c], errors="coerce")
        good = np.isfinite(raw[REQUIRED].to_numpy(float)).all(axis=1)
        good &= raw[CHANNELS + [c.lower() for c in CHANNELS]].apply(
            lambda x: x.between(0, 4095)).all(axis=1).to_numpy()
        raw["valid_row"] = good
        clean = raw.loc[good].copy()
        if clean.empty:
            raise ValueError("no valid numeric sensor rows")
        off = int(clean["offset_mm"].iloc[0])
        recorded = int(clean["dir"].iloc[0])
        repeat = int(clean["repeat"].iloc[0])
        if any(clean[c].nunique() != 1 for c in ["offset_mm", "dir", "repeat"]):
            raise ValueError("mixed run labels")
        raw["s_mm"] = raw["s100"] / 100.0
        raw["yaw_deg"] = raw["yaw_cd"] / 100.0
        raw["gz_dps"] = raw["gz_cd"] / 100.0
        clean = raw.loc[good].copy()
        spatial, back, gap = spatial_profile(clean, args.step_mm, args.max_gap_mm, args.limit_mm)
        physical = 0 if args.direction == "all-forward" else recorded
        meta.update(offset_mm=off, dir_recorded=recorded, dir_physical=physical, repeat=repeat,
                    valid_rows=len(clean), invalid_rows=int((~good).sum()),
                    distance_min_mm=float(clean.s_mm.min()), distance_max_mm=float(clean.s_mm.max()),
                    unique_positions=int(clean.s_mm.nunique()), backtracking_rows=back,
                    max_gap_mm=gap, max_abs_yaw_deg=float(clean.yaw_deg.abs().max()),
                    resampled_rows=len(spatial), usable_spatial_rows=int(spatial[CHANNELS[0]].notna().sum()),
                    duration_s=float((clean.ms.max()-clean.ms.min())/1000),
                    sample_count_match=(meta["firmware_samples"] == len(raw)) if meta["firmware_samples"] is not None else None)
        # Coverage only; not a certification that a sweep is suitable for LUT training.
        meta["covers_0_to_500"] = bool(clean.s_mm.min() <= 0 and clean.s_mm.max() >= 500)
        meta["coverage_mm"] = max(0., min(500., float(clean.s_mm.max())) - max(0., float(clean.s_mm.min())))
        for frame in (raw, spatial):
            for k in ["run_id", "reason", "bad_reason", "dir_recorded", "dir_physical"]:
                frame[k] = meta[k]
            if frame is spatial:
                frame["repeat"] = repeat
                frame["offset_mm"] = off
        return meta, raw, spatial
    except (ValueError, OSError, pd.errors.ParserError) as exc:
        meta["parse_error"] = str(exc)
        return meta, None, None


def plot_runs(runs, column, output, ylabel="ADC", raw_column=None, xcol="s_mm"):
    fig, ax = plt.subplots(figsize=(12, 5))
    for meta, raw, spatial in runs:
        if spatial is None:
            continue
        frame = spatial if xcol == "s_mm" else raw.loc[raw.valid_row]
        if frame.empty:
            continue
        color = COLORS.get(meta["offset_mm"], "#8c6bb1")
        style = "-" if meta["covers_0_to_500"] else "--"
        x = frame[xcol]
        ax.plot(x, frame[column], color=color, alpha=.66, lw=1.1, ls=style,
                marker="o" if len(frame) < 4 else None, ms=3)
        if raw_column is not None:
            ax.plot(x, frame[raw_column], color=color, alpha=.32, lw=.8, ls=":")
    handles = [Line2D([0], [0], color=c, label=f"{o:+d} mm") for o,c in COLORS.items()]
    handles += [Line2D([0],[0],color="black",ls="-",label="covers 0–500 mm"),
                Line2D([0],[0],color="black",ls="--",label="partial / stationary")]
    if raw_column:
        handles.append(Line2D([0],[0],color="black",ls=":",label="raw IR"))
    ax.legend(handles=handles, ncol=4, fontsize=8)
    ax.set(xlabel="Distance (mm)" if xcol == "s_mm" else "Elapsed time (ms)",
           ylabel=ylabel, title=f"{column}: all sweeps, no phase alignment")
    ax.grid(alpha=.22)
    fig.tight_layout()
    fig.savefig(output, dpi=160)
    plt.close(fig)


def plot_raw_ema(runs, output):
    fig, axs = plt.subplots(2, 2, figsize=(13, 8), sharex=True)
    for ax, c in zip(axs.flat, CHANNELS[:4]):
        for meta, raw, spatial in runs:
            if spatial is None or spatial.empty:
                continue
            color = COLORS.get(meta["offset_mm"], "#8c6bb1")
            mark = "o" if len(spatial) < 4 else None
            ax.plot(spatial.s_mm, spatial[c], color=color, alpha=.35, ls=":", lw=.9, marker=mark)
            ax.plot(spatial.s_mm, spatial[c.lower()], color=color, alpha=.65, lw=1., marker=mark)
        ax.set(title=c, ylabel="ADC", xlabel="Distance (mm)")
        ax.grid(alpha=.2)
    fig.legend(handles=[Line2D([0],[0],color=c,label=f"{o:+d} mm") for o,c in COLORS.items()] +
               [Line2D([0],[0],color="black",ls=":",label="RAW"),
                Line2D([0],[0],color="black",label="EMA")], loc="upper center", ncol=7, fontsize=8)
    fig.tight_layout(rect=(0,0,1,.94))
    fig.savefig(output, dpi=160)
    plt.close(fig)


def plot_individual_runs(runs, out):
    """Preserve temporal evidence for STOP, YAW and other short runs."""
    out.mkdir(parents=True, exist_ok=True)
    for meta, raw, spatial in runs:
        if raw is None:
            continue
        frame = raw.loc[raw.valid_row]
        fig, axs = plt.subplots(3, 2, figsize=(12, 8), sharex=True)
        for ax, c in zip(axs.flat, CHANNELS):
            ax.plot(frame.ms, frame[c], color="#999999", lw=.8, label="RAW")
            ax.plot(frame.ms, frame[c.lower()], color=COLORS.get(meta["offset_mm"], "#2166ac"), lw=1.2, label="EMA")
            ax.set(title=c, ylabel="ADC", xlabel="Time (ms)")
            ax.grid(alpha=.2)
        axs.flat[0].legend(fontsize=8)
        fig.suptitle("{} | {} {}".format(meta["run_id"], meta["reason"], meta["bad_reason"]), fontsize=10)
        fig.tight_layout(rect=(0,0,1,.95))
        name = meta["run_id"].replace("/", "__").removesuffix(".csv")
        fig.savefig(out/(name+".png"), dpi=120)
        plt.close(fig)


def self_test():
    def frame(x):
        return pd.DataFrame({"s_mm": x, **{c: np.arange(len(x), dtype=float) for c in SIGNALS}})
    p, back, gap = spatial_profile(frame([0,0,2,1,4,12]), 2, 5)
    assert back == 1 and gap == 8
    assert p.loc[p.s_mm == 0, "L0"].iloc[0] == .5
    assert p.loc[p.s_mm == 6, "L0"].isna().all()
    assert p.loc[p.s_mm == 12, "L0"].notna().all()
    p, _, _ = spatial_profile(frame([0,0]), 2, 5)
    assert len(p) == 1 and p.s_mm.iloc[0] == 0
    p, _, _ = spatial_profile(frame([.3,1.1]), 2, 5)
    assert p.s_mm.tolist() == [.3,1.1]
    p, _, _ = spatial_profile(frame([0,2,4]), 2, 5, 3)
    assert p.s_mm.tolist() == [0,2,3]
    print("PASS: stationary, duplicate, backward, gap, partial and limit cases")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT/"logs/spp_runs/calibration/diagonal")
    parser.add_argument("--out", type=Path, default=ROOT/"results/diagonal_calibration/preprocessing")
    parser.add_argument("--step-mm", type=float, default=2.)
    parser.add_argument("--max-gap-mm", type=float, default=5.)
    parser.add_argument("--limit-mm", type=float, default=None, help="Optional upper plot/resampling limit; raw CSV always retained")
    parser.add_argument("--direction", choices=["all-forward","recorded"], default="all-forward",
                        help="Current Dec 5 data were physically Forward even when labelled Reverse. Use recorded for future mixed-direction data.")
    parser.add_argument("--per-run", action="store_true", help="Additional RAW/EMA time plots for each readable run")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return
    if not np.isfinite(args.step_mm) or not np.isfinite(args.max_gap_mm) or args.step_mm <= 0 or args.max_gap_mm <= 0:
        parser.error("step and max gap must be positive finite values")
    if args.limit_mm is not None and (not np.isfinite(args.limit_mm) or args.limit_mm < 0):
        parser.error("limit must be nonnegative and finite")
    paths = sorted(args.root.rglob("*.csv"))
    if not paths:
        parser.error(f"No CSV files found in {args.root}")
    args.out.mkdir(parents=True, exist_ok=True)
    runs = [read_run(p, args.root, args) for p in paths]
    summary = pd.DataFrame([m for m,_,_ in runs])
    summary.to_csv(args.out/"summary.csv", index=False)
    raw = [r for _,r,_ in runs if r is not None]
    spatial = [p for _,_,p in runs if p is not None]
    if not raw:
        raise SystemExit("No readable runs. Inspect summary.csv")
    pd.concat(raw, ignore_index=True).to_csv(args.out/"raw_all.csv", index=False)
    pd.concat(spatial, ignore_index=True).to_csv(args.out/"resampled.csv", index=False)
    for c in CHANNELS:
        plot_runs(runs, c.lower(), args.out/(c+".png"))
    plot_runs(runs, "yaw_deg", args.out/"yaw.png", "Yaw relative (deg)")
    plot_runs(runs, "gz_dps", args.out/"gyro_z.png", "Gyro Z (deg/s)")
    plot_raw_ema(runs, args.out/"raw_vs_ema.png")
    # All time samples remain visible, even when distance never changes.
    plot_runs(runs, "l45", args.out/"L45_time.png", xcol="ms")
    if args.per_run:
        plot_individual_runs(runs, args.out/"per_run")
    print(f"CSV discovered: {len(paths)}; readable: {len(raw)}; unreadable: {len(paths)-len(raw)}")
    print(f"Input rows retained: {sum(len(r) for r in raw)}")
    print(f"Resampled rows: {sum(len(p) for p in spatial)}")
    print(f"Direction policy: {args.direction}; no DONE filter")
    print(summary.groupby(["offset_mm","reason"], dropna=False).size().to_string())
    print(f"Outputs: {args.out}")
    if len(raw) != len(paths):
        print("WARNING: unreadable files listed in summary.csv; originals were not modified.")


if __name__ == "__main__":
    main()
