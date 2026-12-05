"""Build read-only host bindings against the checked-out firmware sources."""

import ctypes as C
import os
import re
import subprocess
import tempfile
from contextlib import contextmanager
from pathlib import Path

from analyze_logs import ROOT


F, U8, I8, U16, U32 = C.c_float, C.c_uint8, C.c_int8, C.c_uint16, C.c_uint32


class ArcConfig(C.Structure):
    _fields_ = [("kind", U8), ("dir", I8)] + [(key, F) for key in (
        "speed_mm_s", "max_w_dps", "alpha_dps2", "entry_mm", "exit_mm",
        "angle_kp", "gyro_rate_kp", "heading_kp"
    )] + [("max_pwm", U16)]


class ArcState(C.Structure):
    _fields_ = [(key, U8) for key in ("phase", "initialized", "done", "timed_out", "exit_reason")] + [
        (key, F) for key in ("target_angle_deg", "prev_yaw_deg", "rel_yaw_deg", "angle_error_deg",
                             "elapsed_s", "timeout_s", "exit_start_mm", "v_ref_mm_s", "w_target_dps",
                             "w_cmd_dps", "left_ref_pps", "right_ref_pps")
    ]


class Grid(C.Structure):
    _fields_ = [(key, U8) for key in ("size", "gx1", "gy1", "gx2", "gy2", "end_mode", "solved_flag")] + [
        ("explore_runs", U16), ("walls", (U8 * 16) * 16), ("known", (U8 * 16) * 16),
        ("visited", (U8 * 16) * 16), ("flood", (U16 * 16) * 16)
    ]


class Leg(C.Structure):
    _fields_ = [(key, F) for key in ("x", "y", "length_mm", "speed_mm_s")] + [
        ("heading", U8), ("kind", U8), ("turn", I8)
    ]


class PathPlan(C.Structure):
    _fields_ = [("legs", Leg * 7)] + [(key, U8) for key in ("count", "cells", "x", "y", "dir")]


class PlannerWorkspace(C.Structure):
    _fields_ = [(key, typ * 1024) for key, typ in (
        ("dist", U32), ("prev", U16), ("used", U8), ("length", U8), ("reverse", U16)
    )]


class MazeTiming(C.Structure):
    _fields_ = [("cruise_mm_s", F), ("acc_mm_s2", F), ("turn_90_ms", U32),
                ("turn_180_ms", U32), ("align_ms", U32)]


class MazeSegment(C.Structure):
    _fields_ = [(key, U8) for key in ("kind", "cells", "dir", "end_front_wall")]


class DiagState(C.Structure):
    _fields_ = [(key, U8 * size) for key, size in (
        ("active", 6), ("on_count", 6), ("off_count", 6), ("post_active", 2), ("post_high", 2), ("post_low", 2)
    )] + [("peak", U16 * 2)] + [(key, F * 2) for key in ("first_low_s", "post_start", "post_peak_s")] + [
        ("steer_pps", F), ("scan", U32)
    ]


class DiagOutput(C.Structure):
    _fields_ = [(key, U8) for key in ("event_mask", "diag_mask", "side_mask", "front_mask",
                "conflict", "priority", "entry_blocked")] + [("hold_dir", I8), ("peak", U16 * 2)] + [
        (key, F * 2) for key in ("edge_s", "peak_s", "width")
    ] + [(key, F) for key in ("steer_pps", "diag_pps", "side_pps", "front_pps", "speed_scale", "cue_pps")]


class RecoveryState(C.Structure):
    _fields_ = [("mode", U8), ("hold_dir", I8), ("clear_ticks", U16), ("settle_ticks", U16),
                ("elapsed_ticks", U16), ("start_mm", F)]


class RecoveryOutput(C.Structure):
    _fields_ = [("correction_deg", F), ("speed_scale", F), ("mode", U8), ("blocked", U8), ("timeout", U8)]


def shim_text():
    """Copy the exact configuration and position limits from the static Maze caller."""
    source = (ROOT / "src/maze_run.c").read_text()
    defines = "\n".join(re.findall(r"^#define (?:MAZE_ARC_|FAST_TURN_PRESET |CENTER_TOL_COUNTS |ARC_EXIT_MAX_MM ).*$",
                                    source, flags=re.M))
    start = source.index("    TurnArc_Config cfg;\n    TurnArc_GetPreset(is_fast_mode()")
    end = source.index("    TAA_Config approach=", start)
    guard_start = source.index("    if(dist_mm<arc_start_mm-2.0f")
    guard_end = source.index('){fail("ARC_POSITION")', guard_start)
    conditions = source[guard_start + len("    if("):guard_end].split("||")
    if len(conditions) != 3:
        raise ValueError("ARC_POSITION predicates changed. Update audit binding.")
    return (
        '#include "turn_arc_core.h"\n#include <math.h>\n' + defines +
        "\n#define is_fast_mode() fast\n"
        "int MazeArcConfig(int fast,float explore_pps,float fast_pps,int diff,"
        "long straight_offset_counts,int seg_cells_done,TurnArc_Config *out){\n"
        + source[start:end] + "\n*out=cfg;return 1;\ndone_arm: (void)reason;return 0;\n}\n"
        "int MazeArcPosition(float dist_mm,float arc_start_mm,float arc_forward_mm,float arc_outgoing_mm){\n"
        "float center_tol=CENTER_TOL_COUNTS*MOTION_MM_PER_COUNT;\nreturn "
        + " | ".join(f"(({p.strip()}) ? {1 << i} : 0)" for i, p in enumerate(conditions)) + ";\n}\n"
        "float AuditConstants(int key){\n"
        "float v[]={TURN_ARC_COUNTS_PER_MM,TURN_ARC_WHEEL_BASE_MM,TURN_ARC_WHEEL_MAX_PPS,"
        "CENTER_TOL_COUNTS*MOTION_MM_PER_COUNT,ARC_EXIT_MAX_MM};\nreturn v[key];\n}\n"
    ).replace("    TurnArc_Config cfg;\n", "    const char *reason = 0;\n    TurnArc_Config cfg;\n", 1)


def configure(lib):
    ptr = C.POINTER
    signatures = {
        "AuditConstants": (F, C.c_int),
        "MazeArcConfig": (C.c_int, C.c_int, F, F, C.c_int, C.c_long, C.c_int, ptr(ArcConfig)),
        "MazeArcPosition": (C.c_int, F, F, F, F),
        "TurnArc_GetPreset": (None, U8, I8, ptr(ArcConfig)),
        "TurnArc_Start": (None, ptr(ArcState), ptr(ArcConfig), F),
        "TurnArc_Step": (U8, ptr(ArcState), ptr(ArcConfig), F, F, F, F),
        "Maze_Init": (U8, ptr(Grid), U8, U8, U8, U8, U8, U8),
        "Maze_SetEdge": (U8, ptr(Grid), U8, U8, U8, U8),
        "Maze_FloodFill": (U8, ptr(Grid), C.c_int, U8),
        "Maze_FloodFillFrontier": (U8, ptr(Grid), C.c_int),
        "Maze_NextExploreDir": (U8, ptr(Grid), U8, U8, U8, U8),
        "Maze_CanMove": (U8, ptr(Grid), U8, U8, U8, C.c_int),
        "Maze_PlanCorridorDijkstra": (U8, ptr(Grid), ptr(MazeTiming), ptr(PlannerWorkspace),
                                    ptr(MazeSegment), C.c_size_t, ptr(C.c_size_t), ptr(U32)),
        "Maze_PlanAStar": (U8, ptr(Grid), U8, U8, U8, U8, ptr(PlannerWorkspace),
                           ptr(U8), C.c_size_t, ptr(C.c_size_t), ptr(U32)),
        "Maze_SerializePersist": (C.c_size_t, ptr(Grid), ptr(U8), C.c_size_t),
        "Maze_DeserializePersist": (U8, ptr(Grid), ptr(U8), C.c_size_t),
        "MazePath_Plan": (U8, ptr(Grid), U8, U8, U8, ptr(U8), U8, F, ptr(PathPlan)),
        "MazePath_ClearPose": (U8, ptr(Grid), F, F, F, F),
        "DB_DiagTestStep": (RecoveryOutput, ptr(DiagState), ptr(RecoveryState), ptr(DiagOutput),
                            C.c_uint, C.c_uint, U32, ptr(U16), F, F, F, F, F),
        "DB_CombineSteer": (F, ptr(DiagOutput), F, F),
        "DB_CorridorSteerScale": (F, F, F, F),
        "DB_DiagRampSpeed": (F, F, F, F, ptr(U8)),
        "DriveHeading_Steer": (F, F, F, F, F, F, F),
        "DriveBase_DesaturateDiff": (None, F, F, F, F, ptr(F), ptr(F)),
    }
    for name, (restype, *argtypes) in signatures.items():
        function = getattr(lib, name)
        function.restype = restype
        function.argtypes = argtypes


@contextmanager
def firmware():
    with tempfile.TemporaryDirectory(prefix="micromouse-audit-", ignore_cleanup_errors=True) as directory:
        folder = Path(directory)
        shim = folder / "audit_bindings.c"
        shim.write_text(shim_text(), encoding="utf-8")
        library = folder / ("audit.dll" if os.name == "nt" else "audit.so")
        sources = [ROOT / "src" / f"{name}.c" for name in (
            "turn_arc_core", "maze_core", "maze_path", "diagonal_bench", "drive_base_core",
            "encoder_onebox_core"
        )]
        subprocess.run([os.environ.get("CC", "gcc"), "-std=c99", "-O2", "-shared",
                        *([] if os.name == "nt" else ["-fPIC"]), "-I", str(ROOT / "include"),
                        str(shim), *map(str, sources), "-lm", "-o", str(library)], check=True)
        lib = C.CDLL(str(library))
        configure(lib)
        try:
            yield lib
        finally:
            if os.name == "nt":
                import _ctypes
                _ctypes.FreeLibrary(lib._handle)
