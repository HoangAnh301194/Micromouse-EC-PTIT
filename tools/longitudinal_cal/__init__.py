"""Standalone Stage 1 Static Mapping & Longitudinal Calibration package.

Designed to ingest Classic SPP `Mode 7 - All Sensors Test` CSV logs (or generic
x_mm + IR CSVs) without modifying any existing firmware or dashboard modules,
extract threshold/edge parameters for `post-only` vs `wall+post`, and emit
candidate configurations matching `include/longitudinal_cal_core.h`.
"""
from __future__ import annotations

from .analyzer import (
    ALL_CHANNELS,
    DEFAULT_BIN_STEP_MM,
    DEFAULT_CELL_LENGTH_MM,
    DEFAULT_CHANNELS,
    DEFAULT_MM_PER_COUNT,
    EMPIRICAL_MM_PER_COUNT,
    ENCODER_PPR,
    WHEEL_DIAMETER_MM,
    BinnedCurve,
    ChannelCalibration,
    PairRecommendation,
    SampleRow,
    StaticMappingSummary,
    StaticRun,
    analyze_static_mapping,
    load_static_runs,
)
from .report import (
    build_c_config_header,
    build_profile_viewer_html,
    export_report_bundle,
    summary_to_dict,
)

__all__ = [
    "ALL_CHANNELS",
    "DEFAULT_BIN_STEP_MM",
    "DEFAULT_CELL_LENGTH_MM",
    "DEFAULT_CHANNELS",
    "DEFAULT_MM_PER_COUNT",
    "EMPIRICAL_MM_PER_COUNT",
    "ENCODER_PPR",
    "WHEEL_DIAMETER_MM",
    "BinnedCurve",
    "ChannelCalibration",
    "PairRecommendation",
    "SampleRow",
    "StaticMappingSummary",
    "StaticRun",
    "analyze_static_mapping",
    "build_c_config_header",
    "build_profile_viewer_html",
    "export_report_bundle",
    "load_static_runs",
    "summary_to_dict",
]
