#!/usr/bin/env python3
"""Per-channel nonlinear ADC->mm IR calibration & 3-model benchmark lab.

Evaluates three monotone linearization methods on the SAME physical dataset
(Classic SPP `Mode 7 -> IR Test` CSVs or UART1 `ir_filter_trace.csv`):
  1. pava_lut          : Weighted Isotonic Regression (PAVA) + Piecewise Linear LUT
  2. rational_harrison : Peter Harrison inverse rational  d = a / (adc + b) + c
  3. power_law         : Benet/IEEE inverse power-law     d = a * (adc - y0)^(-p) + c

Does NOT assume identical gain for L/R or transfer side distances to front beams.
Never extrapolates beyond observed training support. Does NOT write MCU Flash.
"""
from __future__ import annotations
import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
import statistics
import sys

CHANNELS = ("L90", "L45", "L0", "R0", "R45", "R90")
FIELDS = ("trace_path", "channel", "distance_mm", "trial_id", "surface", "light", "split")
METHOD_ORDER = ("pava_lut", "rational_harrison", "power_law")
METHOD_LABELS = {
    "pava_lut": "PAVA Piecewise Linear LUT",
    "rational_harrison": "Rational (Harrison: a/(y+b)+c)",
    "power_law": "Power-Law (IEEE: a*(y-y0)^(-p)+c)",
}
MIN_POINTS = 5
MIN_REPEATS = 2
MAE_GATE_MM = 2.0
P95_GATE_MM = 5.0
LUT_EXPORT_KNOTS = 16
_GOLDEN_INV = (math.sqrt(5.0) - 1.0) / 2.0


def _quantile(sorted_vals: list[float], q: float) -> float:
    if not sorted_vals:
        return 0.0
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    pos = q * (len(sorted_vals) - 1)
    lo = int(math.floor(pos))
    hi = int(math.ceil(pos))
    if lo == hi:
        return sorted_vals[lo]
    return sorted_vals[lo] + (pos - lo) * (sorted_vals[hi] - sorted_vals[lo])


def open_trace_stats(path: Path, channel: str) -> dict:
    """Read stationary ADC samples for `channel` from SPP CSV or UART trace CSV."""
    if channel not in CHANNELS:
        raise ValueError(f"Unknown IR channel: {channel}")
    if not path.is_file():
        raise ValueError("Missing trace: " + str(path))

    values: list[float] = []
    source_format = "unknown"
    with path.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        headers = set(reader.fieldnames or ())
        if {"channel", "ema10"}.issubset(headers):
            source_format = "uart_ir_filter_trace"
            for r in reader:
                if r.get("channel") != channel:
                    continue
                x = float(r["ema10"])
                if not math.isfinite(x) or x < 0.0 or x > 4095.0:
                    raise ValueError("Invalid EMA10 ADC in " + str(path))
                values.append(x)
        elif set(CHANNELS).issubset(headers) and ("valid" in headers or "ir_valid" in headers or "stage" in headers):
            valid_col = "valid" if "valid" in headers else ("ir_valid" if "ir_valid" in headers else None)
            source_format = (
                "spp_ir_csv" if valid_col == "valid"
                else "spp_all_sensors_csv" if valid_col == "ir_valid"
                else "spp_mode1_cal_csv"
            )
            for r in reader:
                if valid_col is not None:
                    if str(r.get(valid_col, "")).strip() != "1":
                        continue
                elif str(r.get("stage", "")).strip() not in ("0", ""):
                    continue
                raw_cell = str(r.get(channel, "")).strip()
                if not raw_cell:
                    continue
                x = float(raw_cell)
                if not math.isfinite(x) or x < 0.0 or x > 4095.0:
                    raise ValueError(f"Invalid {channel} ADC in {path}")
                values.append(x)
        else:
            raise ValueError(
                f"Unsupported CSV schema in {path}: expected SPP (valid,L0..R90) or UART (channel,ema10)"
            )

    if len(values) < 10:
        raise ValueError(f"{path}: too few valid samples for {channel}: {len(values)}")

    sv = sorted(values)
    q25 = _quantile(sv, 0.25)
    q75 = _quantile(sv, 0.75)
    return {
        "adc": statistics.median(sv),
        "std": statistics.pstdev(sv) if len(sv) > 1 else 0.0,
        "iqr": q75 - q25,
        "min": sv[0],
        "max": sv[-1],
        "n": len(sv),
        "saturated": sum(1 for v in sv if v >= 4090.0),
        "format": source_format,
    }


def open_trace(path: Path, channel: str) -> float:
    """Backwards-compatible median ADC reader."""
    return open_trace_stats(path, channel)["adc"]


def generate_manifest(session: Path, out: Path) -> list[dict]:
    """Generate L0/R0 manifest from legacy UART qualification session."""
    rows = []
    for setup in sorted(session.rglob("setup.json")):
        data = setup.parent / "data" / "ir_filter_trace.csv"
        if not data.is_file():
            continue
        try:
            cfg = json.loads(setup.read_text(encoding="utf-8"))
        except ValueError:
            continue
        for c, key in (("L0", "distance_left_mm"), ("R0", "distance_right_mm")):
            dist = cfg.get(key)
            if dist is not None:
                rows.append({
                    "trace_path": str(data.resolve()),
                    "channel": c,
                    "distance_mm": dist,
                    "trial_id": str(cfg.get("trial", setup.parent.name)),
                    "surface": cfg.get("surface", "unknown"),
                    "light": cfg.get("light", "unknown"),
                    "split": "train",
                })
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    return rows


def generate_spp_manifest(
    runs_dir: Path,
    out: Path,
    channels: tuple[str, ...] = CHANNELS,
    surface: str = "white_matte",
    light: str = "room",
) -> list[dict]:
    """Scan Classic SPP IR CSV logs and emit a ready-to-fill manifest template.

    Rows left with blank `distance_mm` are ignored by `fit`, so the operator only
    needs to fill distances for the channels actually facing a wall in each take.
    """
    if not runs_dir.exists():
        raise ValueError(f"SPP runs directory does not exist: {runs_dir}")

    csv_files: list[Path] = []
    for candidate in sorted(runs_dir.rglob("*.csv")):
        try:
            with candidate.open("r", encoding="utf-8-sig", newline="") as f:
                hdr = set(next(csv.reader(f), ()))
        except OSError:
            continue
        if set(CHANNELS).issubset(hdr) and ("valid" in hdr or "ir_valid" in hdr):
            csv_files.append(candidate)

    rows = []
    ext_fields = FIELDS + ("median_adc_preview", "valid_samples")
    for idx, csv_path in enumerate(csv_files, 1):
        take_label = csv_path.parent.name if csv_path.name == "continuous_data.csv" else csv_path.stem
        trial_id = f"take_{idx:03d}_{take_label}"
        for ch in channels:
            try:
                st = open_trace_stats(csv_path, ch)
            except ValueError:
                continue
            rows.append({
                "trace_path": str(csv_path.resolve()),
                "channel": ch,
                "distance_mm": "",
                "trial_id": trial_id,
                "surface": surface,
                "light": light,
                "split": "train",
                "median_adc_preview": f"{st['adc']:.1f}",
                "valid_samples": str(st["n"]),
            })

    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=ext_fields)
        w.writeheader()
        w.writerows(rows)
    return rows


def read_manifest(path: Path) -> tuple[list[dict], list[dict]]:
    """Return `(labelled_distance_rows, no_wall_baseline_rows)`."""
    with path.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames or not set(FIELDS).issubset(reader.fieldnames):
            raise ValueError("Manifest columns required: " + ",".join(FIELDS))
        rows: list[dict] = []
        no_wall_rows: list[dict] = []
        for i, r in enumerate(reader, 2):
            raw_dist = (r.get("distance_mm") or "").strip()
            split_raw = (r.get("split") or "").strip().lower()
            if raw_dist == "" or raw_dist.lower() == "skip" or split_raw == "skip":
                continue
            c = (r.get("channel") or "").strip()
            if c not in CHANNELS:
                raise ValueError(f"row {i} invalid channel {c}")

            path_val = Path(r["trace_path"].strip())
            if not path_val.is_absolute():
                path_val = (path.parent / path_val).resolve()
            stats = open_trace_stats(path_val, c)

            if raw_dist.lower() in ("no_wall", "no-wall", "none", "open", "inf") or split_raw in ("no_wall", "no-wall"):
                no_wall_rows.append({
                    "channel": c,
                    "trial_id": r["trial_id"].strip(),
                    "surface": r["surface"].strip() or "none",
                    "light": r["light"].strip() or "room",
                    "trace_path": str(path_val),
                    **stats,
                })
                continue

            if split_raw not in ("train", "test"):
                raise ValueError(f"row {i}: split=train/test (or no_wall/skip)")
            try:
                dist = float(raw_dist)
            except ValueError as exc:
                raise ValueError(f"row {i}: invalid physical distance '{raw_dist}'") from exc
            if not (0.0 < dist < 500.0) or not math.isfinite(dist):
                raise ValueError(f"row {i}: invalid physical distance")

            rows.append({
                "channel": c,
                "split": split_raw,
                "distance_mm": dist,
                "trial_id": r["trial_id"].strip(),
                "surface": r["surface"].strip(),
                "light": r["light"].strip(),
                "trace_path": str(path_val),
                **stats,
            })

    if not rows:
        raise ValueError("Manifest contains no labelled distance rows (fill distance_mm first)")
    if len({(x["trace_path"], x["channel"], x["split"]) for x in rows}) != len(rows):
        raise ValueError("Duplicated trace/channel/split; independent trials required")
    return rows, no_wall_rows


def pava_nonincreasing(ys: list[float], weights: list[int]) -> list[float]:
    """Weighted isotonic regression (Pool-Adjacent-Violators Algorithm)."""
    blocks: list[list[float]] = []
    for i, (y, w) in enumerate(zip(ys, weights)):
        blocks.append([float(i), float(i), float(y) * w, float(w)])
        while len(blocks) > 1 and (blocks[-2][2] / blocks[-2][3]) < (blocks[-1][2] / blocks[-1][3]):
            b = blocks.pop()
            blocks[-1][1] = b[1]
            blocks[-1][2] += b[2]
            blocks[-1][3] += b[3]
    result = [0.0] * len(ys)
    for left, right, total, count in blocks:
        for i in range(int(left), int(right) + 1):
            result[i] = total / count
    return result


def predict_mm(knots: list[dict], adc: float) -> float | None:
    """Piecewise linear interpolation within observed amplitude/distance support."""
    if len(knots) < 2:
        return None
    if adc > knots[0]["adc"] or adc < knots[-1]["adc"]:
        return None
    for a, b in zip(knots, knots[1:]):
        if a["adc"] >= adc >= b["adc"]:
            if a["adc"] - b["adc"] < 1e-5:
                return None  # flat/ambiguous interval
            t = (a["adc"] - adc) / (a["adc"] - b["adc"])
            return a["distance_mm"] + (b["distance_mm"] - a["distance_mm"]) * t
    return None


def _ols_positive_slope(zs: list[float], ds: list[float]) -> tuple[float, float, float] | None:
    """Solve min_{a>0, c} sum (a * z_i + c - d_i)^2 in O(N)."""
    n = len(zs)
    if n < 2:
        return None
    mz = sum(zs) / n
    md = sum(ds) / n
    szz = 0.0
    szd = 0.0
    for z, d in zip(zs, ds):
        dz = z - mz
        szz += dz * dz
        szd += dz * (d - md)
    if szz <= 1e-18 or szd <= 0.0:
        return None
    a = szd / szz
    c = md - a * mz
    sse = 0.0
    for z, d in zip(zs, ds):
        err = (a * z + c) - d
        sse += err * err
    return a, c, sse


def _golden_min_1d(fn, lo: float, hi: float, steps: int = 56) -> tuple[float, float]:
    c = hi - _GOLDEN_INV * (hi - lo)
    d = lo + _GOLDEN_INV * (hi - lo)
    fc = fn(c)
    fd = fn(d)
    for _ in range(steps):
        if fc <= fd:
            hi, d, fd = d, c, fc
            c = hi - _GOLDEN_INV * (hi - lo)
            fc = fn(c)
        else:
            lo, c, fc = c, d, fd
            d = lo + _GOLDEN_INV * (hi - lo)
            fd = fn(d)
    return (c, fc) if fc <= fd else (d, fd)


def fit_rational_harrison(adcs: list[float], dists: list[float]) -> dict | None:
    """Fit Peter Harrison rational model: d(y) = a / (y + b) + c, with a > 0, y_min + b > 0."""
    if len(set(dists)) < 3 or len(adcs) < 3:
        return None
    ymin = min(adcs)
    ymax = max(adcs)
    if ymax - ymin < 1.0:
        return None

    # Parameterize delta = ymin + b > 0 so denominator (y + b) = (y - ymin + delta) >= delta > 0.
    log_lo = math.log(0.25)
    log_hi = math.log(max(8192.0, 4.0 * ymax))

    def loss_log_delta(log_delta: float) -> float:
        b = math.exp(log_delta) - ymin
        zs = [1.0 / (y + b) for y in adcs]
        sol = _ols_positive_slope(zs, dists)
        return sol[2] if sol is not None else 1e30

    grid_n = 240
    grid = [log_lo + (log_hi - log_lo) * i / (grid_n - 1) for i in range(grid_n)]
    losses = [loss_log_delta(g) for g in grid]
    best_idx = min(range(grid_n), key=lambda i: losses[i])
    if losses[best_idx] >= 1e29:
        return None

    left_g = grid[max(0, best_idx - 2)]
    right_g = grid[min(grid_n - 1, best_idx + 2)]
    best_log_delta, _ = _golden_min_1d(loss_log_delta, left_g, right_g, steps=60)
    b = math.exp(best_log_delta) - ymin
    sol = _ols_positive_slope([1.0 / (y + b) for y in adcs], dists)
    if sol is None:
        return None
    a, c, _ = sol
    return {
        "type": "rational_harrison",
        "formula": "d_mm = a / (adc + b) + c",
        "a": round(a, 6),
        "b": round(b, 6),
        "c": round(c, 6),
        "_a": a,
        "_b": b,
        "_c": c,
        "adc_support": [round(ymin, 4), round(ymax, 4)],
        "_ymin": ymin,
        "_ymax": ymax,
    }


def predict_rational_harrison(model: dict | None, adc: float, clamp: bool = False) -> float | None:
    if not model:
        return None
    ymin, ymax = model["_ymin"], model["_ymax"]
    if not clamp and (adc < ymin or adc > ymax):
        return None
    y = min(max(adc, ymin), ymax) if clamp else adc
    denom = y + model["_b"]
    if denom <= 1e-6:
        return None
    val = model["_a"] / denom + model["_c"]
    return val if val > 0.0 and math.isfinite(val) else None


def fit_power_law(adcs: list[float], dists: list[float]) -> dict | None:
    """Fit Benet/IEEE inverse power-law: d(y) = a * (y - y0)^(-p) + c, with a > 0, p > 0."""
    if len(set(dists)) < 3 or len(adcs) < 3:
        return None
    ymin = min(adcs)
    ymax = max(adcs)
    if ymax - ymin < 1.0:
        return None

    # Parameterize delta = ymin - y0 > 0 (so y - y0 >= delta > 0) and exponent p in [0.15, 3.0].
    log_d_lo = math.log(0.25)
    log_d_hi = math.log(max(4096.0, 2.0 * ymax))
    p_lo, p_hi = 0.15, 3.0

    def eval_pair(log_delta: float, p: float):
        y0 = ymin - math.exp(log_delta)
        try:
            us = [(y - y0) ** (-p) for y in adcs]
        except (OverflowError, ValueError):
            return None
        return _ols_positive_slope(us, dists)

    candidates: list[tuple[float, float, float]] = []
    n_d, n_p = 32, 32
    for i in range(n_d):
        ld = log_d_lo + (log_d_hi - log_d_lo) * i / (n_d - 1)
        for j in range(n_p):
            p = p_lo + (p_hi - p_lo) * j / (n_p - 1)
            sol = eval_pair(ld, p)
            if sol is not None:
                candidates.append((sol[2], ld, p))

    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0])

    best_sse = 1e30
    best_ld = candidates[0][1]
    best_p = candidates[0][2]
    step_ld = (log_d_hi - log_d_lo) / (n_d - 1) * 2.0
    step_p = (p_hi - p_lo) / (n_p - 1) * 2.0

    # Coordinate Golden-Section polish from top 3 distinct grid seeds.
    for _, seed_ld, seed_p in candidates[:3]:
        cur_ld, cur_p = seed_ld, seed_p
        w_ld, w_p = step_ld, step_p
        for _ in range(18):
            lo_ld = max(log_d_lo, cur_ld - w_ld)
            hi_ld = min(log_d_hi, cur_ld + w_ld)
            cur_ld, _ = _golden_min_1d(
                lambda ld: (eval_pair(ld, cur_p) or (0.0, 0.0, 1e30))[2],
                lo_ld, hi_ld, steps=24,
            )
            lo_p = max(p_lo, cur_p - w_p)
            hi_p = min(p_hi, cur_p + w_p)
            cur_p, cur_sse = _golden_min_1d(
                lambda p: (eval_pair(cur_ld, p) or (0.0, 0.0, 1e30))[2],
                lo_p, hi_p, steps=24,
            )
            w_ld *= 0.65
            w_p *= 0.65
        sol = eval_pair(cur_ld, cur_p)
        if sol is not None and sol[2] < best_sse:
            best_sse, best_ld, best_p = sol[2], cur_ld, cur_p

    final_sol = eval_pair(best_ld, best_p)
    if final_sol is None:
        return None
    a, c, _ = final_sol
    y0 = ymin - math.exp(best_ld)
    return {
        "type": "power_law",
        "formula": "d_mm = a * (adc - y0)^(-p) + c",
        "a": round(a, 6),
        "p": round(best_p, 6),
        "y0": round(y0, 6),
        "c": round(c, 6),
        "_a": a,
        "_p": best_p,
        "_y0": y0,
        "_c": c,
        "adc_support": [round(ymin, 4), round(ymax, 4)],
        "_ymin": ymin,
        "_ymax": ymax,
    }


def predict_power_law(model: dict | None, adc: float, clamp: bool = False) -> float | None:
    if not model:
        return None
    ymin, ymax = model["_ymin"], model["_ymax"]
    if not clamp and (adc < ymin or adc > ymax):
        return None
    y = min(max(adc, ymin), ymax) if clamp else adc
    shifted = y - model["_y0"]
    if shifted <= 1e-6:
        return None
    val = model["_a"] * (shifted ** (-model["_p"])) + model["_c"]
    return val if val > 0.0 and math.isfinite(val) else None


def p95(values: list[float]) -> float | None:
    if not values:
        return None
    s = sorted(values)
    return s[math.ceil(len(s) * 0.95) - 1]


def _score_predictions(points: list[dict], predictor) -> dict:
    residuals: list[float] = []
    point_details: list[dict] = []
    rejected = 0
    for p in points:
        pred = predictor(p["adc"])
        if pred is None:
            rejected += 1
            point_details.append({
                "distance_mm": p["distance_mm"],
                "adc": round(p["adc"], 3),
                "pred_mm": None,
                "error_mm": None,
                "trial_id": p["trial_id"],
            })
        else:
            err = pred - p["distance_mm"]
            residuals.append(err)
            point_details.append({
                "distance_mm": p["distance_mm"],
                "adc": round(p["adc"], 3),
                "pred_mm": round(pred, 4),
                "error_mm": round(err, 4),
                "trial_id": p["trial_id"],
            })
    abs_err = [abs(x) for x in residuals]
    rmse = math.sqrt(sum(x * x for x in residuals) / len(residuals)) if residuals else None
    mae = statistics.mean(abs_err) if abs_err else None
    p95_val = p95(abs_err)
    max_val = max(abs_err) if abs_err else None
    return {
        "evaluated_n": len(residuals),
        "unusable_n": rejected,
        "mae_mm": round(mae, 4) if mae is not None else None,
        "rmse_mm": round(rmse, 4) if rmse is not None else None,
        "p95_abs_mm": round(p95_val, 4) if p95_val is not None else None,
        "max_abs_mm": round(max_val, 4) if max_val is not None else None,
        "points": point_details,
    }


def _sample_curve_for_plot(predictor, adc_min: float, adc_max: float, n: int = 80) -> list[dict]:
    if adc_max <= adc_min:
        return []
    pts = []
    for i in range(n):
        adc = adc_max - (adc_max - adc_min) * i / (n - 1)
        mm = predictor(adc)
        if mm is not None and math.isfinite(mm):
            pts.append({"adc": round(adc, 3), "distance_mm": round(mm, 4)})
    return pts


def _export_c_lut_knots(predictor, knots_pava: list[dict], method_name: str, n_knots: int = LUT_EXPORT_KNOTS) -> list[dict]:
    """Generate monotone decreasing ADC->mm LUT knots for embedded C deployment."""
    if method_name == "pava_lut" or len(knots_pava) < 2:
        # Collapse flat ADC intervals if any so runtime denominator is strictly > 0.
        cleaned = []
        for k in knots_pava:
            if cleaned and abs(cleaned[-1]["adc"] - k["adc"]) < 1e-4:
                continue
            cleaned.append({"adc": round(k["adc"], 2), "distance_mm": round(k["distance_mm"], 3)})
        return cleaned

    adc_hi = knots_pava[0]["adc"]
    adc_lo = knots_pava[-1]["adc"]
    if adc_hi - adc_lo < 1.0:
        return []
    # Log-spaced ADC grid gives denser knots in the gentle far-wall region AND crisp steps near wall.
    shift = max(1.0, adc_lo)
    out = []
    for i in range(n_knots):
        t = i / (n_knots - 1)
        adc = (adc_hi + shift) * (((adc_lo + shift) / (adc_hi + shift)) ** t) - shift
        adc = min(max(adc, adc_lo), adc_hi)
        mm = predictor(adc)
        if mm is not None:
            out.append({"adc": round(adc, 2), "distance_mm": round(mm, 3)})
    return out


def build_c_header(reports: dict) -> str:
    """Emit candidate C header for STM32F411 piecewise linear LUT evaluation."""
    lines = [
        "/* AUTO-GENERATED CANDIDATE LUT BY tools/ir_calibration_lab.py */",
        "/* Review holdout MAE/RMSE/P95 in calibration_report.json before firmware integration. */",
        "#ifndef IR_LUT_CANDIDATES_H",
        "#define IR_LUT_CANDIDATES_H",
        "",
        "#include <stdint.h>",
        "",
        "typedef struct {",
        "    float adc;",
        "    float distance_mm;",
        "} IR_LutPoint_t;",
        "",
        "typedef struct {",
        "    const IR_LutPoint_t *knots; /* Strictly decreasing adc, increasing distance_mm */",
        "    uint8_t count;",
        "    float center_ref_adc;       /* Home calibration reference for 1-cell arena gain */",
        "} IR_ChannelLut_t;",
        "",
        "/* Piecewise-linear interpolation without powf/logf; returns -1.0f if out of range. */",
        "static inline float IR_LutAdcToMm(const IR_ChannelLut_t *lut, float adc, float arena_scale)",
        "{",
        "    uint8_t i;",
        "    float y;",
        "    if (!lut || !lut->knots || lut->count < 2U) return -1.0f;",
        "    y = adc * (arena_scale > 0.0f ? arena_scale : 1.0f);",
        "    if (y > lut->knots[0].adc) return lut->knots[0].distance_mm;",
        "    if (y < lut->knots[lut->count - 1U].adc) return -1.0f;",
        "    for (i = 0U; i + 1U < lut->count; ++i) {",
        "        float a0 = lut->knots[i].adc;",
        "        float a1 = lut->knots[i + 1U].adc;",
        "        if (a0 >= y && y >= a1) {",
        "            float span = a0 - a1;",
        "            if (span < 1e-4f) return lut->knots[i].distance_mm;",
        "            return lut->knots[i].distance_mm +",
        "                   ((a0 - y) / span) * (lut->knots[i + 1U].distance_mm - lut->knots[i].distance_mm);",
        "        }",
        "    }",
        "    return -1.0f;",
        "}",
        "",
    ]
    for key, r in sorted(reports.items()):
        safe = "".join(ch if ch.isalnum() else "_" for ch in key).upper()
        c_knots = r.get("recommended_c_lut_knots") or []
        winner = r.get("recommended_method") or "none"
        lines.append(f"/* Group: {key} | Winner: {winner} | Gate: {r['any_method_gate_passed']} */")
        if len(c_knots) >= 2:
            lines.append(f"static const IR_LutPoint_t IR_LUT_KNOTS_{safe}[{len(c_knots)}] = {{")
            for k in c_knots:
                lines.append(f"    {{ {k['adc']:.2f}f, {k['distance_mm']:.3f}f }},")
            lines.append("};")
        lines.append("")
    lines.append("#endif /* IR_LUT_CANDIDATES_H */")
    lines.append("")
    return "\n".join(lines)


def analyze(manifest: Path, out: Path) -> dict:
    samples, no_wall_samples = read_manifest(manifest)
    out.mkdir(parents=True, exist_ok=True)
    groups = defaultdict(list)
    for row in samples:
        groups[(row["channel"], row["surface"], row["light"])].append(row)
    no_wall_by_ch = defaultdict(list)
    for nw in no_wall_samples:
        no_wall_by_ch[nw["channel"]].append(nw["adc"])

    reports = {}
    all_knots = []
    comparison_rows = []

    for (channel, surface, light), sample in sorted(groups.items()):
        key = f"{channel}::{surface}::{light}"
        train = [x for x in sample if x["split"] == "train"]
        test = [x for x in sample if x["split"] == "test"]
        by_dist = defaultdict(list)
        for p in train:
            by_dist[p["distance_mm"]].append(p)
        distances = sorted(by_dist)
        repeats = {str(d): len(by_dist[d]) for d in distances}
        med = [statistics.median(x["adc"] for x in by_dist[d]) for d in distances]
        iso = pava_nonincreasing(med, [len(by_dist[d]) for d in distances])
        knots = [
            {
                "distance_mm": d,
                "adc": round(a, 4),
                "raw_adc_median": round(m, 4),
                "train_repeats": len(by_dist[d]),
            }
            for d, a, m in zip(distances, iso, med)
        ]

        # Physical anomaly checks (saturation & near-wall blind-spot rollover).
        near_rollover = False
        if len(med) >= 2 and med[0] <= med[1]:
            near_rollover = True
        non_monotone_steps = sum(1 for a, b in zip(med, med[1:]) if a <= b)
        saturated_trials = sum(1 for x in sample if x.get("saturated", 0) > 0)

        train_adcs = [x["adc"] for x in train]
        train_dists = [x["distance_mm"] for x in train]

        rational_fit = fit_rational_harrison(train_adcs, train_dists)
        power_fit = fit_power_law(train_adcs, train_dists)

        predictors = {
            "pava_lut": lambda y, kk=knots: predict_mm(kk, y),
            "rational_harrison": lambda y, m=rational_fit: predict_rational_harrison(m, y, clamp=False),
            "power_law": lambda y, m=power_fit: predict_power_law(m, y, clamp=False),
        }

        sufficient = len(distances) >= MIN_POINTS and all(len(by_dist[d]) >= MIN_REPEATS for d in distances)
        adc_hi = knots[0]["adc"] if knots else 0.0
        adc_lo = knots[-1]["adc"] if knots else 0.0

        methods_summary = {}
        for m_name in METHOD_ORDER:
            pred_fn = predictors[m_name]
            tr_score = _score_predictions(train, pred_fn)
            te_score = _score_predictions(test, pred_fn)
            held_out_ok = len(test) >= 2 and te_score["unusable_n"] == 0 and te_score["evaluated_n"] >= 2
            m_gate = (
                sufficient
                and held_out_ok
                and te_score["mae_mm"] is not None
                and te_score["mae_mm"] <= MAE_GATE_MM
                and te_score["p95_abs_mm"] is not None
                and te_score["p95_abs_mm"] <= P95_GATE_MM
            )
            params = (
                {"knots_count": len(knots)}
                if m_name == "pava_lut"
                else {k: v for k, v in (rational_fit or {}).items() if not k.startswith("_")}
                if m_name == "rational_harrison"
                else {k: v for k, v in (power_fit or {}).items() if not k.startswith("_")}
            )
            fitted_ok = (len(knots) >= 2) if m_name == "pava_lut" else bool(params)
            methods_summary[m_name] = {
                "method": m_name,
                "label": METHOD_LABELS[m_name],
                "fitted": fitted_ok,
                "parameters": params,
                "train": {k: v for k, v in tr_score.items() if k != "points"},
                "holdout": {k: v for k, v in te_score.items() if k != "points"},
                "holdout_points": te_score["points"],
                "curve": _sample_curve_for_plot(pred_fn, adc_lo, adc_hi) if fitted_ok else [],
                "offline_gate_passed": bool(m_gate),
            }

        # Rank all 3 models on the EXACT same holdout set (or provisional train RMSE if holdout missing).
        has_holdout = len(test) >= 1
        def _rank_key(m_name: str):
            ms = methods_summary[m_name]
            if not ms["fitted"]:
                return (3, 999, 1e9, 1e9, 1e9)
            if has_holdout:
                ho = ms["holdout"]
                rmse = ho["rmse_mm"] if ho["rmse_mm"] is not None else 1e9
                mae = ho["mae_mm"] if ho["mae_mm"] is not None else 1e9
                p95v = ho["p95_abs_mm"] if ho["p95_abs_mm"] is not None else 1e9
                return (0 if ms["offline_gate_passed"] else 1, ho["unusable_n"], rmse, mae, p95v)
            tr = ms["train"]
            return (2, tr["unusable_n"], tr["rmse_mm"] or 1e9, tr["mae_mm"] or 1e9, tr["p95_abs_mm"] or 1e9)

        ranking = sorted(METHOD_ORDER, key=_rank_key)
        winner = ranking[0] if methods_summary[ranking[0]]["fitted"] else None
        for rank_idx, m_name in enumerate(ranking, 1):
            ms = methods_summary[m_name]
            ms["rank"] = rank_idx
            comparison_rows.append({
                "group": key,
                "channel": channel,
                "surface": surface,
                "light": light,
                "method": m_name,
                "rank": rank_idx,
                "recommended": rank_idx == 1 and ms["fitted"],
                "gate_passed": ms["offline_gate_passed"],
                "train_n": ms["train"]["evaluated_n"],
                "train_mae_mm": ms["train"]["mae_mm"],
                "train_rmse_mm": ms["train"]["rmse_mm"],
                "holdout_n": ms["holdout"]["evaluated_n"],
                "holdout_unusable_n": ms["holdout"]["unusable_n"],
                "holdout_mae_mm": ms["holdout"]["mae_mm"],
                "holdout_rmse_mm": ms["holdout"]["rmse_mm"],
                "holdout_p95_abs_mm": ms["holdout"]["p95_abs_mm"],
                "holdout_max_abs_mm": ms["holdout"]["max_abs_mm"],
            })

        # Keep legacy top-level PAVA fields intact for 100% backwards compatibility.
        pava_ho = methods_summary["pava_lut"]["holdout"]
        pava_gate = sufficient and len(test) >= 2 and pava_ho["unusable_n"] == 0 and pava_ho["evaluated_n"] >= 2 and (pava_ho["p95_abs_mm"] is not None and pava_ho["p95_abs_mm"] <= P95_GATE_MM)

        warnings = []
        if not sufficient:
            warnings.append("Need >=5 independent distances and >=2 placements at every distance.")
        if len(test) < 2 or pava_ho["unusable_n"] > 0:
            warnings.append("Need >=2 held-out physical placements within observed ADC range.")
        if near_rollover:
            warnings.append(
                f"Near-range optical rollover/flatness detected at {distances[0]}..{distances[1]} mm; trim blind-zone distances."
            )
        if saturated_trials > 0:
            warnings.append(f"{saturated_trials} capture(s) reached ADC >= 4090 saturation; clip close-range bound.")
        if distances:
            warnings.append("No LUT extrapolation beyond observed ADC/mm range.")
        else:
            warnings.append("No training data.")

        nw_vals = no_wall_by_ch.get(channel, [])
        nw_med = round(statistics.median(nw_vals), 2) if nw_vals else None
        c_lut = _export_c_lut_knots(predictors[winner], knots, winner) if winner else []

        reports[key] = {
            "channel": channel,
            "surface": surface,
            "light": light,
            "train_placements": len(train),
            "test_placements": len(test),
            "unique_distances": len(distances),
            "repeats_per_distance": repeats,
            "knots": knots,
            "usable_mm_range": [min(distances), max(distances)] if distances else None,
            "usable_adc_range": [round(adc_lo, 2), round(adc_hi, 2)] if knots else None,
            "no_wall_adc_median": nw_med,
            "non_monotone_raw_intervals": non_monotone_steps,
            "near_range_rollover_detected": near_rollover,
            "saturated_captures": saturated_trials,
            "holdout_n": pava_ho["evaluated_n"],
            "holdout_unusable": pava_ho["unusable_n"],
            "holdout_mae_mm": pava_ho["mae_mm"],
            "holdout_rmse_mm": pava_ho["rmse_mm"],
            "holdout_p95_abs_mm": pava_ho["p95_abs_mm"],
            "offline_calibration_gate_passed": bool(pava_gate),
            "any_method_gate_passed": any(m["offline_gate_passed"] for m in methods_summary.values()),
            "ranking_basis": "holdout_gate_then_rmse_mm" if has_holdout else "PROVISIONAL_TRAIN_RMSE_NO_HOLDOUT",
            "method_ranking": ranking,
            "recommended_method": winner,
            "recommended_c_lut_knots": c_lut,
            "methods": methods_summary,
            "train_points_plot": [
                {"distance_mm": p["distance_mm"], "adc": round(p["adc"], 3), "trial_id": p["trial_id"]}
                for p in train
            ],
            "test_points_plot": [
                {"distance_mm": p["distance_mm"], "adc": round(p["adc"], 3), "trial_id": p["trial_id"]}
                for p in test
            ],
            "hardware_acceptance": "NOT_CERTIFIED_BY_OFFLINE_TOOL",
            "warnings": warnings,
        }
        all_knots.extend({"channel": channel, "surface": surface, "light": light, **k} for k in knots)

    report = {
        "manifest": str(manifest),
        "samples": len(samples),
        "no_wall_samples": len(no_wall_samples),
        "evaluated_methods": list(METHOD_ORDER),
        "gate_thresholds": {"holdout_mae_mm_max": MAE_GATE_MM, "holdout_p95_abs_mm_max": P95_GATE_MM},
        "physical_distance_reference": "operator_supplied_independent_measurement",
        "channel_groups": reports,
        "global_accepted": False,
        "note": "Offline 3-model benchmark & LUT candidates only. Side, diagonal and front sensors require separate physical geometry.",
    }

    (out / "calibration_report.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    with (out / "lut_candidates.csv").open("w", newline="", encoding="utf-8") as f:
        cols = ("channel", "surface", "light", "distance_mm", "adc", "raw_adc_median", "train_repeats")
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(all_knots)
    with (out / "model_comparison.csv").open("w", newline="", encoding="utf-8") as f:
        cols = (
            "group", "channel", "surface", "light", "method", "rank", "recommended", "gate_passed",
            "train_n", "train_mae_mm", "train_rmse_mm",
            "holdout_n", "holdout_unusable_n", "holdout_mae_mm", "holdout_rmse_mm",
            "holdout_p95_abs_mm", "holdout_max_abs_mm",
        )
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(comparison_rows)
    (out / "ir_lut_candidates.h").write_text(build_c_header(reports), encoding="utf-8")
    (out / "calibration_viewer.html").write_text(build_html(reports), encoding="utf-8")
    return report


def build_html(groups: dict) -> str:
    payload = json.dumps(groups, ensure_ascii=True).replace("<", "\\u003c")
    return """<!doctype html><html lang="vi"><meta charset="utf-8">
<title>IR 3-Model Linearization Lab</title>
<style>
body{background:#0f172a;color:#e2e8f0;font:14px/1.45 system-ui,-apple-system,sans-serif;padding:24px;max-width:1080px;margin:0 auto}
h1{margin:0 0 6px;font-size:22px}
.sub{color:#94a3b8;margin:0 0 16px}
.bar{display:flex;gap:12px;align-items:center;margin-bottom:14px;flex-wrap:wrap}
select{background:#1e293b;color:#f8fafc;border:1px solid #334155;border-radius:6px;padding:7px 12px;font-size:14px}
.legend{display:flex;gap:16px;font-size:13px;flex-wrap:wrap}
.dot{display:inline-block;width:12px;height:3px;vertical-align:middle;margin-right:5px}
canvas{width:100%;background:#1e293b;border-radius:8px;border:1px solid #334155;display:block;margin-bottom:14px}
#chart{height:400px}
#resid{height:210px}
table{width:100%;border-collapse:collapse;background:#1e293b;border-radius:8px;overflow:hidden;margin-bottom:14px;font-size:13px}
th,td{padding:8px 10px;border-bottom:1px solid #334155;text-align:right}
th:first-child,td:first-child,th:nth-child(2),td:nth-child(2){text-align:left}
tr.win{background:#17332b}
.badge{padding:2px 7px;border-radius:4px;font-weight:600;font-size:12px}
.pass{background:#065f46;color:#a7f3d0}.fail{background:#7f1d1d;color:#fecaca}
pre{background:#1e293b;border:1px solid #334155;border-radius:8px;padding:12px;white-space:pre-wrap;font-size:12.5px}
</style>
<h1>IR Sensor Linearization Benchmark — 3 Methods</h1>
<p class="sub">Cùng 1 bộ dữ liệu Classic SPP / UART: so sánh trực tiếp PAVA Piecewise LUT, Rational (Peter Harrison) và Power-Law (IEEE). Không ngoại suy ngoài vùng đo.</p>
<div class="bar">
  <label>Kênh / Điều kiện: <select id="group"></select></label>
  <div class="legend">
    <span><i class="dot" style="background:#38bdf8;height:3px"></i>PAVA LUT</span>
    <span><i class="dot" style="background:#fbbf24;height:3px"></i>Rational (Harrison)</span>
    <span><i class="dot" style="background:#f472b6;height:3px"></i>Power-Law (IEEE)</span>
    <span style="color:#4ade80">● Train placement</span>
    <span style="color:#fb923c">◆ Holdout Test</span>
  </div>
</div>
<canvas id="chart"></canvas>
<canvas id="resid"></canvas>
<table id="tbl"><thead><tr>
  <th>Hạng</th><th>Phương pháp</th><th>Công thức / Tham số</th>
  <th>Train RMSE (mm)</th><th>Holdout N</th><th>Holdout MAE (mm)</th>
  <th>Holdout RMSE (mm)</th><th>Holdout P95 (mm)</th><th>Holdout Max (mm)</th><th>Gate</th>
</tr></thead><tbody></tbody></table>
<pre id="summary"></pre>
<script>
const data=""" + payload + """,select=document.getElementById('group');
const COLORS={pava_lut:'#38bdf8',rational_harrison:'#fbbf24',power_law:'#f472b6'};
Object.keys(data).forEach(k=>{let o=document.createElement('option');o.value=k;o.textContent=k;select.appendChild(o)});
const fmt=v=>v===null||v===undefined?'—':Number(v).toFixed(3);
function paramText(m){
  const p=m.parameters||{};
  if(m.method==='pava_lut')return (p.knots_count||0)+' monotone knots';
  if(m.method==='rational_harrison')return p.a!==undefined?`a=${p.a.toFixed(1)}, b=${p.b.toFixed(2)}, c=${p.c.toFixed(2)}`:'unfitted';
  if(m.method==='power_law')return p.a!==undefined?`a=${p.a.toFixed(1)}, p=${p.p.toFixed(3)}, y0=${p.y0.toFixed(2)}, c=${p.c.toFixed(2)}`:'unfitted';
  return '';
}
function setupCanvas(id,hCss){
  const c=document.getElementById(id),w=c.clientWidth||960,dpr=window.devicePixelRatio||1;
  c.width=w*dpr;c.height=hCss*dpr;const q=c.getContext('2d');q.scale(dpr,dpr);
  q.fillStyle='#1e293b';q.fillRect(0,0,w,hCss);return {q,w,h:hCss};
}
function draw(){
  const r=data[select.value];if(!r)return;
  const tbody=document.querySelector('#tbl tbody');tbody.innerHTML='';
  (r.method_ranking||[]).forEach(name=>{
    const m=r.methods[name];if(!m)return;
    const tr=document.createElement('tr');if(name===r.recommended_method)tr.className='win';
    const badge=m.offline_gate_passed?'<span class="badge pass">PASS</span>':'<span class="badge fail">HOLD</span>';
    tr.innerHTML=`<td>#${m.rank}${name===r.recommended_method?' ★':''}</td><td style="color:${COLORS[name]};font-weight:600">${m.label}</td>`+
      `<td style="text-align:left;font-family:monospace">${paramText(m)}</td>`+
      `<td>${fmt(m.train.rmse_mm)}</td><td>${m.holdout.evaluated_n}/${r.test_placements}</td>`+
      `<td>${fmt(m.holdout.mae_mm)}</td><td>${fmt(m.holdout.rmse_mm)}</td>`+
      `<td>${fmt(m.holdout.p95_abs_mm)}</td><td>${fmt(m.holdout.max_abs_mm)}</td><td>${badge}</td>`;
    tbody.appendChild(tr);
  });
  document.getElementById('summary').textContent=JSON.stringify({
    recommended_method:r.recommended_method,ranking_basis:r.ranking_basis,
    usable_mm_range:r.usable_mm_range,usable_adc_range:r.usable_adc_range,
    no_wall_adc_median:r.no_wall_adc_median,repeats_per_distance:r.repeats_per_distance,
    warnings:r.warnings
  },null,2);

  const {q,w,h}=setupCanvas('chart',400);
  const allPts=[...(r.train_points_plot||[]),...(r.test_points_plot||[])];
  if(!allPts.length)return;
  const xs=allPts.map(p=>p.distance_mm),ys=allPts.map(p=>p.adc);
  const xmin=Math.min(...xs)-3,xmax=Math.max(...xs)+3,ymin=Math.max(0,Math.min(...ys)-30),ymax=Math.max(...ys)+40;
  const L=60,R=w-24,T=24,B=h-42;
  const sx=v=>L+(v-xmin)/(xmax-xmin||1)*(R-L),sy=v=>B-(v-ymin)/(ymax-ymin||1)*(B-T);
  q.strokeStyle='#334155';q.fillStyle='#94a3b8';q.font='12px system-ui';
  for(let i=0;i<=5;i++){const f=i/5,py=B-f*(B-T);q.beginPath();q.moveTo(L,py);q.lineTo(R,py);q.stroke();q.fillText((ymin+f*(ymax-ymin)).toFixed(0),8,py+4);}
  for(let i=0;i<=6;i++){const f=i/6,px=L+f*(R-L);q.beginPath();q.moveTo(px,T);q.lineTo(px,B);q.stroke();q.fillText((xmin+f*(xmax-xmin)).toFixed(0)+'mm',px-14,B+18);}
  ['power_law','rational_harrison','pava_lut'].forEach((name,idx)=>{
    const m=r.methods[name];if(!m||!m.curve||!m.curve.length)return;
    q.save();q.strokeStyle=COLORS[name];q.lineWidth=name===r.recommended_method?2.8:2.0;
    if(idx===0)q.setLineDash([3,4]);else if(idx===1)q.setLineDash([8,5]);
    q.beginPath();
    m.curve.forEach((p,i)=>i?q.lineTo(sx(p.distance_mm),sy(p.adc)):q.moveTo(sx(p.distance_mm),sy(p.adc)));
    q.stroke();q.restore();
  });
  q.fillStyle='#4ade80';
  (r.train_points_plot||[]).forEach(p=>{q.beginPath();q.arc(sx(p.distance_mm),sy(p.adc),3.5,0,2*Math.PI);q.fill();});
  q.fillStyle='#fb923c';
  (r.test_points_plot||[]).forEach(p=>{const px=sx(p.distance_mm),py=sy(p.adc);q.beginPath();q.moveTo(px,py-5.5);q.lineTo(px+5.5,py);q.lineTo(px,py+5.5);q.lineTo(px-5.5,py);q.closePath();q.fill();});
  q.fillStyle='#cbd5e1';q.fillText('ADC (LED_ON - LED_OFF)',L+6,16);q.fillText('Physical Distance (mm)',w/2-60,h-8);

  const rc=setupCanvas('resid',210),rq=rc.q,RB=rc.h-34,RT=24;
  let maxErr=3.0;
  Object.values(r.methods||{}).forEach(m=>(m.holdout_points||[]).forEach(p=>{if(p.error_mm!==null)maxErr=Math.max(maxErr,Math.abs(p.error_mm)+0.5);}));
  const ry=e=>RT+(maxErr-e)/(2*maxErr)*(RB-RT);
  rq.strokeStyle='#334155';rq.beginPath();rq.moveTo(L,ry(0));rq.lineTo(R,ry(0));rq.stroke();
  rq.save();rq.strokeStyle='#065f46';rq.setLineDash([5,5]);
  [2,-2].forEach(g=>{if(Math.abs(g)<=maxErr){rq.beginPath();rq.moveTo(L,ry(g));rq.lineTo(R,ry(g));rq.stroke();}});
  rq.restore();
  rq.fillStyle='#94a3b8';rq.font='12px system-ui';
  rq.fillText('+'+maxErr.toFixed(1)+'mm',4,RT+4);rq.fillText('0mm',18,ry(0)+4);rq.fillText('-'+maxErr.toFixed(1)+'mm',4,RB+4);
  rq.fillStyle='#cbd5e1';rq.fillText('Holdout Residual Error (Estimated - True mm, dashed green = ±2 mm gate)',L+6,15);
  ['pava_lut','rational_harrison','power_law'].forEach((name,mi)=>{
    const m=r.methods[name];if(!m)return;
    rq.fillStyle=COLORS[name];
    (m.holdout_points||[]).forEach(p=>{
      if(p.error_mm===null)return;
      rq.beginPath();rq.arc(sx(p.distance_mm)+(mi-1)*4,ry(p.error_mm),4,0,2*Math.PI);rq.fill();
    });
  });
}
select.onchange=draw;draw();
</script></html>"""


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)

    a = sub.add_parser("manifest", help="Generate measured L0/R0 manifest from legacy UART qualification session")
    a.add_argument("--session", type=Path, required=True)
    a.add_argument("--output", type=Path, required=True)

    s = sub.add_parser("spp-manifest", help="Scan Classic SPP IR CSV logs and create a manifest template")
    s.add_argument("--runs-dir", type=Path, default=Path("logs/spp_runs"))
    s.add_argument("--output", type=Path, default=Path("results/ir_lut_lab/spp_manifest.csv"))
    s.add_argument("--channels", type=str, default=",".join(CHANNELS),
                   help="Comma-separated subset of channels, e.g. L0,R0 or L90,R90")
    s.add_argument("--surface", type=str, default="white_matte")
    s.add_argument("--light", type=str, default="room")

    b = sub.add_parser("fit", help="Fit & compare PAVA LUT, Rational (Harrison) and Power-Law on labelled manifest")
    b.add_argument("--manifest", type=Path, required=True)
    b.add_argument("--output", type=Path, default=Path("results/ir_lut_lab"))

    args = ap.parse_args(argv)
    try:
        if args.cmd == "manifest":
            items = generate_manifest(args.session, args.output)
            print("MANIFEST:", len(items), "rows. Set independent test split before approval.")
        elif args.cmd == "spp-manifest":
            ch_list = tuple(c.strip() for c in args.channels.split(",") if c.strip())
            for c in ch_list:
                if c not in CHANNELS:
                    raise ValueError(f"Invalid channel '{c}'; choose from {','.join(CHANNELS)}")
            items = generate_spp_manifest(args.runs_dir, args.output, ch_list, args.surface, args.light)
            print(f"SPP_MANIFEST: {len(items)} channel-rows written to {args.output}.")
            print("Fill distance_mm (and mark 2+ independent placements as split=test), then run `fit`.")
        else:
            report = analyze(args.manifest, args.output)
            print(
                "CALIBRATION:",
                len(report["channel_groups"]),
                "sensor/surface/light groups evaluated across 3 models;",
                "offline candidate, no production LUT auto-deployed",
            )
            for key, grp in report["channel_groups"].items():
                win = grp["recommended_method"]
                ho = grp["methods"][win]["holdout"] if win else {}
                tr = grp["methods"][win]["train"] if win else {}
                print(
                    f"  [{key}] winner={win} | train_rmse={tr.get('rmse_mm')} mm | "
                    f"holdout_mae={ho.get('mae_mm')} mm | holdout_rmse={ho.get('rmse_mm')} mm | "
                    f"holdout_p95={ho.get('p95_abs_mm')} mm | gate={grp['any_method_gate_passed']}"
                )
        return 0
    except (OSError, ValueError) as exc:
        print("ERROR:", exc, file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
