"""Static mapping CSV ingestion, spatial binning, and parameter extraction."""
from __future__ import annotations

import csv
from dataclasses import dataclass, field
import datetime
import math
from pathlib import Path
from typing import Sequence

# Hardware invariants matching include/pinout.h and include/encoder_onebox_core.h.
WHEEL_DIAMETER_MM = 34.0
ENCODER_PPR = 269
DEFAULT_MM_PER_COUNT = math.pi * WHEEL_DIAMETER_MM / float(ENCODER_PPR)
EMPIRICAL_MM_PER_COUNT = 165.0 / 2414.0  # legacy 1430-PPR logs only
DEFAULT_CELL_LENGTH_MM = 180.0
DEFAULT_BIN_STEP_MM = 1.0
ALL_CHANNELS = ("L0", "L45", "L90", "R0", "R45", "R90")
DEFAULT_CHANNELS = ("L0", "R0", "L45", "R45")
_ADC_MAX = 4095.0


@dataclass(frozen=True)
class _RawCsvPoint:
    x_mm: float
    enc_l_mm: float | None
    enc_r_mm: float | None
    t_s: float | None
    channels: dict[str, float]
    yaw_deg: float | None


@dataclass(frozen=True)
class SampleRow:
    x_mm: float
    channels: dict[str, float]
    yaw_deg: float | None = None
    enc_diff_mm: float = 0.0


@dataclass
class StaticRun:
    source_path: str
    pass_index: int
    rows: list[SampleRow] = field(default_factory=list)


@dataclass
class BinnedCurve:
    x_centers: list[float]
    medians: list[float]
    p10s: list[float]
    p90s: list[float]
    counts: list[int]
    slopes_ds_dx: list[float]


@dataclass
class ChannelCalibration:
    channel: str
    post_curve: BinnedCurve
    wall_curve: BinnedCurve
    peak_post: float
    peak_wall: float
    noise_floor: float
    max_fall_slope_abs: float
    t_wall: int
    t_post: int
    t_fall: int
    x_edge_post_mm: float | None
    x_edge_wall_mm: float | None
    dx_shift_mm: float | None
    w_gate_suggested_mm: float
    quality_ok: bool
    quality_notes: list[str] = field(default_factory=list)


@dataclass
class PairRecommendation:
    pair_name: str
    left_channel: str
    right_channel: str
    separation_ratio: float
    avg_fall_slope_abs: float
    score: float
    both_ok: bool
    notes: list[str] = field(default_factory=list)


@dataclass
class StaticMappingSummary:
    cell_length_mm: float
    bin_step_mm: float
    mm_per_count: float
    post_run_count: int
    wall_run_count: int
    channels: dict[str, ChannelCalibration]
    pair_ranking: list[PairRecommendation]
    recommended_pair: str | None
    warnings: list[str] = field(default_factory=list)


def _quantile(sorted_vals: Sequence[float], q: float) -> float:
    if not sorted_vals:
        return 0.0
    if len(sorted_vals) == 1:
        return float(sorted_vals[0])
    pos = q * (len(sorted_vals) - 1)
    lo = int(math.floor(pos))
    hi = int(math.ceil(pos))
    if lo == hi:
        return float(sorted_vals[lo])
    return float(sorted_vals[lo]) + (pos - lo) * (float(sorted_vals[hi]) - float(sorted_vals[lo]))


def _parse_float(raw: str | None) -> float | None:
    if raw is None:
        return None
    text = raw.strip()
    if not text:
        return None
    val = float(text)
    return val if math.isfinite(val) else None


def _parse_time_seconds(row: dict[str, str], headers: set[str]) -> float | None:
    if "timestamp" in headers:
        raw_ts = str(row.get("timestamp", "")).strip()
        if raw_ts:
            try:
                return datetime.datetime.fromisoformat(raw_ts).timestamp()
            except ValueError:
                pass
    for col, scale in (("t_ms", 0.001), ("ms", 0.001), ("t_s", 1.0)):
        if col in headers:
            v = _parse_float(row.get(col))
            if v is not None:
                return v * scale
    return None


def _extract_channel_value(row: dict[str, str], headers: set[str], ch: str) -> float | None:
    if ch in headers:
        val = _parse_float(row.get(ch))
        if val is None or val < 0.0 or val > _ADC_MAX:
            return None
        return val
    on_key = f"ON_{ch}"
    off_key = f"OFF_{ch}"
    if on_key in headers and off_key in headers:
        s_on = _parse_float(row.get(on_key))
        s_off = _parse_float(row.get(off_key))
        if s_on is None or s_off is None:
            return None
        if not (0.0 <= s_on <= _ADC_MAX and 0.0 <= s_off <= _ADC_MAX):
            return None
        return max(0.0, s_on - s_off)
    return None


def _read_raw_csv_samples(
    path: Path,
    channels: Sequence[str],
    mm_per_count: float,
) -> list[_RawCsvPoint]:
    if not path.is_file():
        raise FileNotFoundError(f"Missing CSV file: {path}")

    with path.open("r", encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        if not reader.fieldnames:
            raise ValueError(f"Empty CSV header in {path}")
        headers = {name.strip() for name in reader.fieldnames if name}

        has_x = "x_mm" in headers or "x" in headers
        has_enc = ("ENC_L" in headers and "ENC_R" in headers) or ("enc_l" in headers and "enc_r" in headers)
        if not has_x and not has_enc:
            raise ValueError(f"{path}: expected (ENC_L, ENC_R) or x_mm position column")

        missing = [
            ch for ch in channels
            if ch not in headers and not (f"ON_{ch}" in headers and f"OFF_{ch}" in headers)
        ]
        if missing:
            raise ValueError(f"{path}: missing IR channels {missing}")

        raw_samples: list[_RawCsvPoint] = []
        for row in reader:
            if "ir_valid" in headers and str(row.get("ir_valid", "")).strip() != "1":
                continue
            if "valid" in headers and str(row.get("valid", "")).strip() != "1":
                continue

            enc_l_mm: float | None = None
            enc_r_mm: float | None = None
            if has_x:
                x_val = _parse_float(row.get("x_mm") if "x_mm" in headers else row.get("x"))
                if x_val is None:
                    continue
            else:
                l_key = "ENC_L" if "ENC_L" in headers else "enc_l"
                r_key = "ENC_R" if "ENC_R" in headers else "enc_r"
                enc_l = _parse_float(row.get(l_key))
                enc_r = _parse_float(row.get(r_key))
                if enc_l is None or enc_r is None:
                    continue
                enc_l_mm = enc_l * mm_per_count
                enc_r_mm = enc_r * mm_per_count
                x_val = 0.5 * (enc_l_mm + enc_r_mm)

            ch_map: dict[str, float] = {}
            valid_channels = True
            for ch in channels:
                ch_val = _extract_channel_value(row, headers, ch)
                if ch_val is None:
                    valid_channels = False
                    break
                ch_map[ch] = ch_val
            if not valid_channels:
                continue

            yaw_deg: float | None = None
            mpu_ok = ("mpu_valid" not in headers) or str(row.get("mpu_valid", "")).strip() == "1"
            if mpu_ok:
                if "yaw_deg" in headers:
                    yaw_deg = _parse_float(row.get("yaw_deg"))
                elif "yaw_cd" in headers:
                    yaw_cd = _parse_float(row.get("yaw_cd"))
                    if yaw_cd is not None:
                        yaw_deg = yaw_cd / 100.0

            raw_samples.append(
                _RawCsvPoint(
                    x_mm=x_val,
                    enc_l_mm=enc_l_mm,
                    enc_r_mm=enc_r_mm,
                    t_s=_parse_time_seconds(row, headers),
                    channels=ch_map,
                    yaw_deg=yaw_deg,
                )
            )

    return raw_samples


def _split_segments(
    samples: list[_RawCsvPoint],
    auto_split: bool,
    jump_back_mm: float = 15.0,
    time_gap_s: float = 0.5,
) -> list[list[_RawCsvPoint]]:
    if not samples:
        return []
    if not auto_split:
        return [samples]

    segments: list[list[_RawCsvPoint]] = [[samples[0]]]
    for item in samples[1:]:
        prev = segments[-1][-1]
        enc_jump = item.x_mm < prev.x_mm - jump_back_mm
        time_gap = (
            time_gap_s > 0.0
            and item.t_s is not None
            and prev.t_s is not None
            and (item.t_s - prev.t_s) > time_gap_s
        )
        if enc_jump or time_gap:
            segments.append([item])
        else:
            segments[-1].append(item)
    return segments


def load_static_runs(
    paths: Sequence[str | Path],
    channels: Sequence[str] = DEFAULT_CHANNELS,
    *,
    mm_per_count: float = DEFAULT_MM_PER_COUNT,
    zero_mode: str = "first",
    max_yaw_deg: float | None = None,
    yaw_mode: str = "relative",
    wheel_source: str = "avg",
    max_lr_skew_mm: float | None = None,
    auto_split: bool = False,
    time_gap_s: float = 0.5,
    segment_indices: Sequence[int] | None = None,
    min_travel_mm: float = 0.0,
    x_min_mm: float = -5.0,
    x_max_mm: float | None = None,
) -> tuple[list[StaticRun], list[str]]:
    """Load CSV files into normalized StaticRun segments (supports Start/Stop gaps)."""
    if zero_mode not in ("first", "min", "raw"):
        raise ValueError(f"Unsupported zero_mode: {zero_mode}")
    if yaw_mode not in ("relative", "absolute"):
        raise ValueError(f"Unsupported yaw_mode: {yaw_mode}")
    if wheel_source not in ("avg", "left", "right"):
        raise ValueError(f"Unsupported wheel_source: {wheel_source}")
    if mm_per_count <= 0.0:
        raise ValueError("mm_per_count must be positive")

    selected_set = set(segment_indices) if segment_indices is not None else None
    runs: list[StaticRun] = []
    warnings: list[str] = []
    global_seg_num = 0

    def _seg_x(pt: _RawCsvPoint) -> float:
        if wheel_source == "left" and pt.enc_l_mm is not None:
            return pt.enc_l_mm
        if wheel_source == "right" and pt.enc_r_mm is not None:
            return pt.enc_r_mm
        return pt.x_mm

    for raw_path in paths:
        path = Path(raw_path)
        raw_samples = _read_raw_csv_samples(path, channels, mm_per_count)
        if not raw_samples:
            warnings.append(f"{path.name}: no valid IR+position samples found")
            continue

        for pass_idx, seg in enumerate(_split_segments(raw_samples, auto_split, time_gap_s=time_gap_s)):
            global_seg_num += 1
            if selected_set is not None and global_seg_num not in selected_set:
                continue

            if zero_mode == "first":
                x0 = _seg_x(seg[0])
            elif zero_mode == "min":
                x0 = min(_seg_x(item) for item in seg)
            else:
                x0 = 0.0

            l0_mm = seg[0].enc_l_mm
            r0_mm = seg[0].enc_r_mm
            yaw0 = next((item.yaw_deg for item in seg if item.yaw_deg is not None), None)

            filtered_rows: list[SampleRow] = []
            dropped_yaw = 0
            dropped_skew = 0
            for pt in seg:
                x_rel = _seg_x(pt) - x0
                if x_rel < x_min_mm:
                    continue
                if x_max_mm is not None and x_rel > x_max_mm:
                    continue

                if max_yaw_deg is not None and pt.yaw_deg is not None:
                    yaw_check = (pt.yaw_deg - yaw0) if (yaw_mode == "relative" and yaw0 is not None) else pt.yaw_deg
                    if abs(yaw_check) > max_yaw_deg:
                        dropped_yaw += 1
                        continue

                rel_skew_mm = 0.0
                if pt.enc_l_mm is not None and pt.enc_r_mm is not None and l0_mm is not None and r0_mm is not None:
                    rel_skew_mm = abs((pt.enc_l_mm - l0_mm) - (pt.enc_r_mm - r0_mm))
                    if max_lr_skew_mm is not None and rel_skew_mm > max_lr_skew_mm:
                        dropped_skew += 1
                        continue

                rel_yaw = (pt.yaw_deg - yaw0) if (yaw_mode == "relative" and yaw0 is not None and pt.yaw_deg is not None) else pt.yaw_deg
                filtered_rows.append(
                    SampleRow(x_mm=x_rel, channels=pt.channels, yaw_deg=rel_yaw, enc_diff_mm=rel_skew_mm)
                )

            if dropped_yaw:
                warnings.append(f"{path.name}#seg{global_seg_num}: dropped {dropped_yaw} high-yaw rows")
            if dropped_skew:
                warnings.append(f"{path.name}#seg{global_seg_num}: dropped {dropped_skew} high-skew rows (wheel slip/lift)")

            if not filtered_rows:
                continue
            travel_mm = max(r.x_mm for r in filtered_rows) - min(r.x_mm for r in filtered_rows)
            if min_travel_mm > 0.0 and travel_mm < min_travel_mm:
                warnings.append(
                    f"{path.name}#seg{global_seg_num}: skipped short/skewed segment ({travel_mm:.1f} mm < {min_travel_mm:.1f} mm)"
                )
                continue

            runs.append(StaticRun(source_path=str(path), pass_index=global_seg_num, rows=filtered_rows))

    return runs, warnings


def _compute_slopes(x_vals: Sequence[float], y_vals: Sequence[float]) -> list[float]:
    n = len(x_vals)
    if n == 0:
        return []
    if n == 1:
        return [0.0]
    slopes: list[float] = []
    for idx in range(n):
        if idx == 0:
            dx = x_vals[1] - x_vals[0]
            dy = y_vals[1] - y_vals[0]
        elif idx == n - 1:
            dx = x_vals[-1] - x_vals[-2]
            dy = y_vals[-1] - y_vals[-2]
        else:
            dx = x_vals[idx + 1] - x_vals[idx - 1]
            dy = y_vals[idx + 1] - y_vals[idx - 1]
        slopes.append(dy / dx if dx > 1e-9 else 0.0)
    return slopes


def bin_static_runs(
    runs: Sequence[StaticRun],
    channel: str,
    *,
    cell_length_mm: float = DEFAULT_CELL_LENGTH_MM,
    bin_step_mm: float = DEFAULT_BIN_STEP_MM,
) -> BinnedCurve:
    """Aggregate repeated runs into uniform spatial bins using robust quantiles."""
    if bin_step_mm <= 0.0 or cell_length_mm <= 0.0:
        raise ValueError("cell_length_mm and bin_step_mm must be positive")

    n_bins = max(2, int(math.ceil(cell_length_mm / bin_step_mm)))
    buckets: list[list[float]] = [[] for _ in range(n_bins)]
    for run in runs:
        for row in run.rows:
            if row.x_mm < 0.0 or row.x_mm >= cell_length_mm:
                continue
            idx = min(n_bins - 1, int(row.x_mm / bin_step_mm))
            buckets[idx].append(row.channels[channel])

    raw_x: list[float] = []
    raw_med: list[float] = []
    raw_p10: list[float] = []
    raw_p90: list[float] = []
    raw_cnt: list[int] = []
    for idx, vals in enumerate(buckets):
        if not vals:
            continue
        sorted_vals = sorted(vals)
        raw_x.append((idx + 0.5) * bin_step_mm)
        raw_med.append(_quantile(sorted_vals, 0.50))
        raw_p10.append(_quantile(sorted_vals, 0.10))
        raw_p90.append(_quantile(sorted_vals, 0.90))
        raw_cnt.append(len(sorted_vals))

    slopes = _compute_slopes(raw_x, raw_med)
    return BinnedCurve(
        x_centers=raw_x,
        medians=raw_med,
        p10s=raw_p10,
        p90s=raw_p90,
        counts=raw_cnt,
        slopes_ds_dx=slopes,
    )


def _peak_and_steepest_fall(curve: BinnedCurve) -> tuple[int, float, int, float]:
    """Return (shoulder_idx, peak_val, fall_idx, fall_abs_slope)."""
    if len(curve.medians) < 3:
        return 0, (max(curve.medians) if curve.medians else 0.0), 0, 0.0

    true_max_idx = max(range(len(curve.medians)), key=lambda i: curve.medians[i])
    max_val = float(curve.medians[true_max_idx])
    peak_band = 0.92 * max_val
    shoulder_idx = true_max_idx
    for idx in range(true_max_idx + 1, len(curve.medians)):
        if curve.medians[idx] >= peak_band:
            shoulder_idx = idx
        elif curve.medians[idx] < 0.85 * max_val:
            break

    fall_idx = min(shoulder_idx + 1, len(curve.medians) - 1)
    best_neg_slope = 0.0
    for idx in range(shoulder_idx, len(curve.slopes_ds_dx)):
        slope = curve.slopes_ds_dx[idx]
        if slope < best_neg_slope:
            best_neg_slope = slope
            fall_idx = idx
        elif best_neg_slope < -1.0 and curve.medians[idx] < 0.15 * max_val and slope >= 0.0:
            break
    return shoulder_idx, max_val, fall_idx, abs(best_neg_slope)


def _post_edge_tail_floor(curve: BinnedCurve, shoulder_idx: int) -> float:
    if not curve.medians:
        return 0.0
    tail = curve.medians[shoulder_idx:] if shoulder_idx < len(curve.medians) else curve.medians
    sorted_tail = sorted(tail)
    return _quantile(sorted_tail, 0.10)


def _slope_at_crossing(curve: BinnedCurve, start_idx: int, threshold: float) -> tuple[float | None, float]:
    """Return (x_crossing, abs_slope_at_crossing) for falling edge crossing threshold."""
    if not curve.x_centers or start_idx >= len(curve.medians) - 1:
        return None, 0.0
    for idx in range(start_idx, len(curve.medians) - 1):
        y0 = curve.medians[idx]
        y1 = curve.medians[idx + 1]
        if y0 >= threshold > y1:
            x0 = curve.x_centers[idx]
            x1 = curve.x_centers[idx + 1]
            dx = x1 - x0
            denom = y0 - y1
            frac = (y0 - threshold) / denom if denom > 1e-9 else 0.0
            frac = max(0.0, min(1.0, frac))
            local_slope = abs(denom / dx) if dx > 1e-9 else 0.0
            return x0 + frac * dx, local_slope
    return None, 0.0


def _cross_falling_threshold(curve: BinnedCurve, start_idx: int, threshold: float) -> float | None:
    x_cross, _ = _slope_at_crossing(curve, start_idx, threshold)
    return x_cross


def _suggest_thresholds(
    post_curve: BinnedCurve,
    wall_curve: BinnedCurve,
) -> tuple[int, int, int, float, float, float, float, list[str]]:
    notes: list[str] = []
    post_pk_idx, peak_post, post_fall_idx, post_slope = _peak_and_steepest_fall(post_curve)
    wall_pk_idx, peak_wall, wall_fall_idx, wall_slope = _peak_and_steepest_fall(wall_curve)

    tail_post = _post_edge_tail_floor(post_curve, post_pk_idx)
    tail_wall = _post_edge_tail_floor(wall_curve, wall_pk_idx)
    noise_floor = min(tail_post, tail_wall)
    elevated_floor = max(tail_post, tail_wall)
    max_fall_slope = min(post_slope, wall_slope) if (post_slope > 0.0 and wall_slope > 0.0) else max(post_slope, wall_slope)

    quality_ok = True
    if len(post_curve.x_centers) < 8 or len(wall_curve.x_centers) < 8:
        quality_ok = False
        notes.append("TOO_FEW_BINS")
    if peak_post <= noise_floor + 40.0:
        quality_ok = False
        notes.append("POST_PEAK_TOO_LOW")
    if peak_wall <= peak_post + 40.0:
        quality_ok = False
        notes.append("WALL_POST_SEPARATION_SMALL")
    if post_slope <= 1.0 or wall_slope <= 1.0:
        quality_ok = False
        notes.append("NO_CLEAR_FALLING_EDGE")

    # Place T_fall strictly above the highest post-edge tail floor of BOTH curves
    # so elevated background reflections on one scenario never trap the crossing.
    span_post = max(0.0, peak_post - noise_floor)
    floor_margin = max(12.0, 0.10 * max(0.0, peak_post - elevated_floor))
    if peak_post - elevated_floor < 35.0:
        notes.append("WALL_TAIL_ELEVATED_MARGIN_NARROW")

    band_lo = max(noise_floor + 0.25 * span_post, elevated_floor + floor_margin)
    band_hi = max(band_lo + 4.0, noise_floor + 0.65 * span_post)
    if band_hi >= peak_post - 6.0:
        band_hi = max(band_lo + 2.0, peak_post - 6.0)
    if band_lo >= band_hi:
        band_lo = max(elevated_floor + 4.0, 0.5 * (elevated_floor + peak_post))
        band_hi = max(band_lo + 2.0, peak_post - 4.0)

    start_post = min(post_pk_idx, post_fall_idx)
    start_wall = min(wall_pk_idx, wall_fall_idx)

    best_t_fall = 0.5 * (band_lo + band_hi)
    best_joint_slope = -1.0
    for step_idx in range(15):
        cand = band_lo + (band_hi - band_lo) * (step_idx / 14.0)
        xp, sp = _slope_at_crossing(post_curve, start_post, cand)
        xw, sw = _slope_at_crossing(wall_curve, start_wall, cand)
        if xp is not None and xw is not None:
            joint = math.sqrt(max(0.0, sp) * max(0.0, sw))
            if joint > best_joint_slope:
                best_joint_slope = joint
                best_t_fall = cand

    t_fall_f = best_t_fall
    if best_joint_slope > 0.0:
        max_fall_slope = best_joint_slope

    t_post_f = t_fall_f + 0.60 * max(2.0, peak_post - t_fall_f)
    if t_post_f >= peak_post - 1.0:
        t_post_f = 0.5 * (t_fall_f + peak_post)

    if peak_wall > peak_post + 4.0:
        t_wall_f = peak_post + 0.45 * (peak_wall - peak_post)
    else:
        t_wall_f = t_post_f + 2.0

    t_fall = max(1, min(4092, int(round(t_fall_f))))
    t_post = max(t_fall + 1, min(4093, int(round(t_post_f))))
    t_wall = max(t_post + 1, min(4094, int(round(t_wall_f))))

    x_post = _cross_falling_threshold(post_curve, start_post, float(t_fall))
    x_wall = _cross_falling_threshold(wall_curve, start_wall, float(t_fall))

    if x_post is None or x_wall is None:
        quality_ok = False
        notes.append("FALLING_CROSSING_NOT_FOUND")
    if not (t_fall < t_post < t_wall):
        quality_ok = False
        notes.append("THRESHOLD_ORDER_INVALID")
    if quality_ok and x_wall is not None and x_post is not None and x_wall < x_post - 1.0:
        notes.append("NEGATIVE_PHASE_SHIFT_CHECK_ALIGN")

    return t_fall, t_post, t_wall, peak_post, peak_wall, elevated_floor, max_fall_slope, notes


def extract_channel_calibration(
    channel: str,
    post_runs: Sequence[StaticRun],
    wall_runs: Sequence[StaticRun],
    *,
    cell_length_mm: float = DEFAULT_CELL_LENGTH_MM,
    bin_step_mm: float = DEFAULT_BIN_STEP_MM,
) -> ChannelCalibration:
    """Extract static edge thresholds and landmarks for one IR channel."""
    post_curve = bin_static_runs(post_runs, channel, cell_length_mm=cell_length_mm, bin_step_mm=bin_step_mm)
    wall_curve = bin_static_runs(wall_runs, channel, cell_length_mm=cell_length_mm, bin_step_mm=bin_step_mm)

    t_fall, t_post, t_wall, peak_post, peak_wall, noise_floor, max_slope, notes = _suggest_thresholds(
        post_curve, wall_curve
    )
    post_pk_idx, _, post_fall_idx, _ = _peak_and_steepest_fall(post_curve)
    wall_pk_idx, _, wall_fall_idx, _ = _peak_and_steepest_fall(wall_curve)

    x_edge_post = _cross_falling_threshold(post_curve, min(post_pk_idx, post_fall_idx), float(t_fall))
    x_edge_wall = _cross_falling_threshold(wall_curve, min(wall_pk_idx, wall_fall_idx), float(t_fall))
    dx_shift = (x_edge_wall - x_edge_post) if (x_edge_post is not None and x_edge_wall is not None) else None

    shift_abs = abs(dx_shift) if dx_shift is not None else 0.0
    w_gate = max(12.0, min(35.0, max(16.0, 2.5 * shift_abs + 8.0), 0.35 * cell_length_mm))

    quality_ok = (
        "TOO_FEW_BINS" not in notes
        and "POST_PEAK_TOO_LOW" not in notes
        and "WALL_POST_SEPARATION_SMALL" not in notes
        and "NO_CLEAR_FALLING_EDGE" not in notes
        and x_edge_post is not None
        and x_edge_wall is not None
    )

    return ChannelCalibration(
        channel=channel,
        post_curve=post_curve,
        wall_curve=wall_curve,
        peak_post=peak_post,
        peak_wall=peak_wall,
        noise_floor=noise_floor,
        max_fall_slope_abs=max_slope,
        t_wall=t_wall,
        t_post=t_post,
        t_fall=t_fall,
        x_edge_post_mm=x_edge_post,
        x_edge_wall_mm=x_edge_wall,
        dx_shift_mm=dx_shift,
        w_gate_suggested_mm=w_gate,
        quality_ok=quality_ok,
        quality_notes=notes,
    )


def _rank_pairs(channels: dict[str, ChannelCalibration]) -> list[PairRecommendation]:
    candidate_pairs = (
        ("L0_R0", "L0", "R0"),
        ("L45_R45", "L45", "R45"),
        ("L90_R90", "L90", "R90"),
    )
    ranked: list[PairRecommendation] = []
    for pair_name, left_ch, right_ch in candidate_pairs:
        if left_ch not in channels or right_ch not in channels:
            continue
        lc = channels[left_ch]
        rc = channels[right_ch]
        sep_l = lc.peak_wall / max(lc.peak_post, 1.0)
        sep_r = rc.peak_wall / max(rc.peak_post, 1.0)
        sep_ratio = min(sep_l, sep_r)
        avg_slope = 0.5 * (lc.max_fall_slope_abs + rc.max_fall_slope_abs)
        both_ok = lc.quality_ok and rc.quality_ok
        notes: list[str] = []
        if pair_name == "L0_R0":
            notes.append("Side 90deg: low lateral projection sensitivity (cot(90)=0)")
        elif pair_name == "L45_R45":
            notes.append("Diag 45deg: lateral offset couples 1:1 (dx_lat = dy)")
        if not both_ok:
            notes.append("One or both channels failed static separation checks")
        score = (1000.0 if both_ok else 0.0) + 100.0 * min(sep_ratio, 3.0) + min(avg_slope, 200.0)
        ranked.append(
            PairRecommendation(
                pair_name=pair_name,
                left_channel=left_ch,
                right_channel=right_ch,
                separation_ratio=sep_ratio,
                avg_fall_slope_abs=avg_slope,
                score=score,
                both_ok=both_ok,
                notes=notes,
            )
        )
    ranked.sort(key=lambda item: item.score, reverse=True)
    return ranked


def analyze_static_mapping(
    post_paths: Sequence[str | Path],
    wall_paths: Sequence[str | Path],
    *,
    channels: Sequence[str] = DEFAULT_CHANNELS,
    cell_length_mm: float = DEFAULT_CELL_LENGTH_MM,
    bin_step_mm: float = DEFAULT_BIN_STEP_MM,
    mm_per_count: float = DEFAULT_MM_PER_COUNT,
    zero_mode: str = "first",
    max_yaw_deg: float | None = 8.0,
    yaw_mode: str = "relative",
    wheel_source: str = "avg",
    max_lr_skew_mm: float | None = 12.0,
    auto_split: bool = False,
    time_gap_s: float = 0.5,
    post_segments: Sequence[int] | None = None,
    wall_segments: Sequence[int] | None = None,
    min_travel_mm: float = 100.0,
) -> StaticMappingSummary:
    """Run full Stage 1 static mapping analysis across post-only and wall+post datasets."""
    if not post_paths or not wall_paths:
        raise ValueError("Both post_paths and wall_paths must be non-empty")

    post_runs, post_warn = load_static_runs(
        post_paths,
        channels,
        mm_per_count=mm_per_count,
        zero_mode=zero_mode,
        max_yaw_deg=max_yaw_deg,
        yaw_mode=yaw_mode,
        wheel_source=wheel_source,
        max_lr_skew_mm=max_lr_skew_mm,
        auto_split=auto_split,
        time_gap_s=time_gap_s,
        segment_indices=post_segments,
        min_travel_mm=min_travel_mm,
        x_max_mm=cell_length_mm,
    )
    wall_runs, wall_warn = load_static_runs(
        wall_paths,
        channels,
        mm_per_count=mm_per_count,
        zero_mode=zero_mode,
        max_yaw_deg=max_yaw_deg,
        yaw_mode=yaw_mode,
        wheel_source=wheel_source,
        max_lr_skew_mm=max_lr_skew_mm,
        auto_split=auto_split,
        time_gap_s=time_gap_s,
        segment_indices=wall_segments,
        min_travel_mm=min_travel_mm,
        x_max_mm=cell_length_mm,
    )

    warnings = list(post_warn) + list(wall_warn)
    if not post_runs:
        raise ValueError("No valid post-only runs remained after filtering")
    if not wall_runs:
        raise ValueError("No valid wall+post runs remained after filtering")

    cal_map: dict[str, ChannelCalibration] = {}
    for ch in channels:
        cal_map[ch] = extract_channel_calibration(
            ch,
            post_runs,
            wall_runs,
            cell_length_mm=cell_length_mm,
            bin_step_mm=bin_step_mm,
        )

    ranking = _rank_pairs(cal_map)
    recommended = ranking[0].pair_name if ranking else None
    return StaticMappingSummary(
        cell_length_mm=cell_length_mm,
        bin_step_mm=bin_step_mm,
        mm_per_count=mm_per_count,
        post_run_count=len(post_runs),
        wall_run_count=len(wall_runs),
        channels=cal_map,
        pair_ranking=ranking,
        recommended_pair=recommended,
        warnings=warnings,
    )
