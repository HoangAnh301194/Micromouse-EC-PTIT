"""Geometry from the real TurnArc C controller, plus log-projected fault evidence."""

import ctypes as C
import math

import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Rectangle
import numpy as np

from analyze_logs import FIRST_PRIORITY, MAZE, OUT, load_events, num, read_csv, write_csv
from native import ArcConfig, ArcState, firmware


NAMES = ("SS90E", "SS90F", "SS180", "SD45", "DS45", "SD135", "DS135", "DD90")
DT = 0.001


def default_arc(lib, kind, direction):
    cfg = ArcConfig()
    lib.TurnArc_GetPreset(kind, direction, C.byref(cfg))
    return cfg


def maze_arc(lib, fast, pps, direction, chained=False):
    cfg = ArcConfig()
    assert lib.MazeArcConfig(fast, pps, pps, 3 if direction > 0 else 1,
                             1150 if chained else 0, 0, C.byref(cfg))
    return cfg


def simulate(lib, cfg, plant, yaw0=0.0, speed0=None):
    """Midpoint integration from desaturated wheel references into an ideal/lag plant."""
    s = ArcState()
    lib.TurnArc_Start(C.byref(s), C.byref(cfg), 0)
    theta, ds, x, y, dist, gyro = yaw0, 0.0, 0.0, 0.0, 0.0, 0.0
    hz = 0.002 if plant == "planner_2ms" else DT
    left_v = right_v = cfg.speed_mm_s if speed0 is None else speed0
    counts, track = lib.AuditConstants(0), lib.AuditConstants(1)
    rows = []
    for tick in range(round(4.0 / hz)):
        assert lib.TurnArc_Step(C.byref(s), C.byref(cfg), dist, theta, gyro, hz)
        rows.append((tick * hz, x, y, theta, dist, s.left_ref_pps, s.right_ref_pps, s.phase, ds, s.rel_yaw_deg))
        if s.done or s.timed_out:
            break
        if plant == "planner_2ms":
            v, gyro = cfg.speed_mm_s, s.w_cmd_dps
        else:
            weight = 1.0 if plant == "wheel_ideal_1ms" else 1.0 - math.exp(-hz / 0.035)
            left_v += weight * (s.left_ref_pps / counts - left_v)
            right_v += weight * (s.right_ref_pps / counts - right_v)
            v, gyro = (left_v + right_v) / 2, math.degrees((right_v - left_v) / track)
        ds = v * hz
        h = math.radians(theta + 0.5 * gyro * hz)
        x += ds * math.cos(h)
        y += ds * math.sin(h)
        theta += gyro * hz
        dist += ds
    return np.asarray(rows), int(s.done)


def elbow(direction):
    """Three verified-open interior cells in a synthetic 5x5 grid."""
    open_cells = {(0, 0), (1, 0), (1, direction)}
    walls, posts = set(), set()
    for i, j in open_cells:
        x, y = i * 180, j * 180
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            if (i + di, j + dj) not in open_cells:
                walls.add((x + di * 90, y + dj * 90, 6 if di else 90, 6 if dj else 90))
        for dx in (-90, 90):
            for dy in (-90, 90):
                posts.add((x + dx, y + dy, 6, 6))
    return sorted(walls), sorted(posts)


def footprints(x, y, yaw):
    a = np.radians(yaw)
    forward = np.stack((np.cos(a), np.sin(a)), axis=1)
    lateral = np.stack((-np.sin(a), np.cos(a)), axis=1)
    axle = np.stack((x, y), axis=1)
    local = np.array([[-42, -42.5], [63, -42.5], [63, 42.5], [-42, 42.5]])
    corners = axle[:, None, :] + forward[:, None, :] * local[:, 0, None] + lateral[:, None, :] * local[:, 1, None]
    return corners, forward, lateral, axle


def box_clearance(corners, f, l, axle, box):
    """Signed distance from a moving rectangular footprint to an axis-aligned box."""
    ox, oy, hx, hy = box
    center, half = np.array([ox, oy]), np.array([hx, hy])
    offset = center - (axle + 10.5 * f)
    extents = np.abs(f) * 52.5 + np.abs(l) * 42.5
    axis_gaps = np.column_stack((np.abs(offset) - extents - half,
        np.abs(np.sum(offset * f, axis=1)) - 52.5 - np.abs(f) @ half,
        np.abs(np.sum(offset * l, axis=1)) - 42.5 - np.abs(l) @ half))
    projection = axis_gaps.max(axis=1)
    d1 = np.linalg.norm(np.maximum(np.abs(corners - center) - half, 0), axis=2).min(axis=1)
    static_corners = center + half * np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
    rel = static_corners[None, :, :] - axle[:, None, :] - 10.5 * f[:, None, :]
    u = np.sum(rel * f[:, None, :], axis=2)
    v = np.sum(rel * l[:, None, :], axis=2)
    d2 = np.hypot(np.maximum(0, np.abs(u) - 52.5), np.maximum(0, np.abs(v) - 42.5)).min(axis=1)
    return np.where(projection < 0, projection, np.minimum(d1, d2))


def spatial_metrics(arc, start, direction, y0):
    walls, posts = elbow(direction)
    frame = footprints(start + arc[:, 1], y0 + arc[:, 2], arc[:, 3])
    wall = np.minimum.reduce([box_clearance(*frame, box) for box in walls])
    post = np.minimum.reduce([box_clearance(*frame, box) for box in posts])
    return wall, post, frame[0]


def geometry_row(lib, name, cfg, plant, start_mm, start_shift=0.0, actual_start_delta=0.0,
                 yaw0=0.0, cross0=0.0, speed0=None):
    arc, done = simulate(lib, cfg, plant, yaw0, speed0)
    final = arc[-1]
    start_eff = start_mm - start_shift
    indexes = [i for i, a in enumerate(arc) if (mask := lib.MazeArcPosition(
        float(start_eff + a[4]), start_eff, float(start_eff + a[1]), float(cfg.dir * a[2])
    )) and mask]
    fault = indexes[0] if indexes else None
    wall, post, corners = spatial_metrics(arc, start_mm + actual_start_delta, cfg.dir, cross0)
    traveled = arc[:, 4]
    flags = np.flatnonzero((wall < 0) | (post < 0))
    end_idx = fault if fault is not None else len(arc) - 1
    yaw_error = final[3] - cfg.dir * 90
    row = {
        "profile": name, "plant": plant, "direction": "left" if cfg.dir > 0 else "right",
        "start_logged_mm": start_mm, "origin_shift_mm": start_shift, "physical_start_delta_mm": actual_start_delta,
        "initial_yaw_deg_ccw": yaw0, "initial_lateral_mm_left": cross0, "initial_speed_mm_s": speed0,
        "core_done": done, "full_duration_ms": round(final[0] * 1000, 2),
        "arc_length_mm": round(final[4], 3), "incoming_delta_mm": round(final[1], 3),
        "outgoing_delta_mm": round(cfg.dir * final[2], 3),
        "start_for_incoming_center_mm": round(180 - final[1], 3),
        "logical_end_forward_error_mm": round(start_eff + final[1] - 180, 3),
        "physical_end_forward_error_mm": round(start_mm + actual_start_delta + final[1] - 180, 3),
        "physical_end_outgoing_mm": round(cfg.dir * (cross0 + final[2]), 3),
        "end_yaw_error_deg_ccw": round(yaw_error, 3),
        "left_ref_min_pps": round(float(arc[:-1, 5].min()), 1), "left_ref_max_pps": round(float(arc[:-1, 5].max()), 1),
        "right_ref_min_pps": round(float(arc[:-1, 6].min()), 1), "right_ref_max_pps": round(float(arc[:-1, 6].max()), 1),
        "left_ref_min_mm_s": round(float(arc[:-1, 5].min()) / lib.AuditConstants(0), 2),
        "left_ref_max_mm_s": round(float(arc[:-1, 5].max()) / lib.AuditConstants(0), 2),
        "right_ref_min_mm_s": round(float(arc[:-1, 6].min()) / lib.AuditConstants(0), 2),
        "right_ref_max_mm_s": round(float(arc[:-1, 6].max()) / lib.AuditConstants(0), 2),
        "position_guard_bitmask": lib.MazeArcPosition(float(start_eff + traveled[fault]), start_eff,
            float(start_eff + arc[fault, 1]), float(cfg.dir * arc[fault, 2])) if fault is not None else 0,
        "position_guard_ms": round(arc[fault, 0] * 1000, 2) if fault is not None else None,
        "position_guard_fwd_mm": round(float(start_eff + arc[fault, 1]), 3) if fault is not None else None,
        "position_guard_out_mm": round(float(cfg.dir * arc[fault, 2]), 3) if fault is not None else None,
        "maze_exit_pose_if_no_fault": int(done == 1 and abs(start_eff + final[1] - 180) <= lib.AuditConstants(3)
                                         and abs(yaw_error) <= 5 and cfg.dir * final[2] > 0),
        "full_min_wall_mm": round(float(wall.min()), 3), "full_min_post_mm": round(float(post.min()), 3),
        "until_guard_min_wall_mm": round(float(wall[:end_idx + 1].min()), 3),
        "until_guard_min_post_mm": round(float(post[:end_idx + 1].min()), 3),
        "first_footprint_overlap_ms": round(arc[flags[0], 0] * 1000, 2) if len(flags) else None,
    }
    return row, corners, arc, fault


def plot_elbows(examples):
    fig, axes = plt.subplots(1, 3, figsize=(14, 5), sharex=True, sharey=True, layout="constrained")
    walls, posts = elbow(-1)
    for ax, (row, corners, arc, fault) in zip(axes, examples):
        for ox, oy, hx, hy in walls + posts:
            ax.add_patch(Rectangle((ox - hx, oy - hy), hx * 2, hy * 2, color="#acb3bd"))
        start = row["start_logged_mm"]
        ax.plot(start + arc[:, 1], arc[:, 2], color="#2764a5", linewidth=2, label="Axle center")
        ax.add_collection(PolyCollection(corners[::22], facecolors="#2764a5", edgecolors="#2764a5", alpha=.075))
        if fault is not None:
            ax.plot(start + arc[fault, 1], arc[fault, 2], "o", color="#c94732", label="ARC_POSITION")
        ax.plot(180, 0, "+", color="#172c43", markersize=9)
        ax.set(title=f"Start {start:.1f} mm", xlabel="Incoming axis (mm)", xlim=(0, 282), ylim=(-155, 109))
        ax.set_aspect("equal")
        ax.grid(alpha=.18)
        ax.legend(loc="lower left")
    axes[0].set_ylabel("Left of approach (mm)")
    fig.suptitle("SS90F | swept footprint in a synthetic enclosed right elbow")
    fig.savefig(OUT / "plots" / "arc_swept_footprint.png", dpi=160)
    plt.close(fig)


def log_projection(lib):
    """Integrate sampled encoder positions with CSV yaw. Final error tick is unsampled."""
    trace, summaries = [], []
    for sidecar in sorted(MAZE.glob("*.events.txt")):
        run = sidecar.name.removesuffix(".events.txt")
        if run < FIRST_PRIORITY:
            continue
        ev = load_events(sidecar)
        fault = next((e for e in ev if e["event"] == "RESULT" and e.get("reason") == "ARC_POSITION"), None)
        start = next((e for e in ev if e["event"] == "ARC_DECISION" and e.get("ok") == "1"), None)
        if not fault or not start or fault.get("steps") != "0" or start.get("edge") != "0":
            continue
        csv = sorted(read_csv(MAZE / (run + ".csv")), key=lambda r: num(r, "ms"))
        base = num(start, "dist10") / 10
        begin, end = num(start, "ms"), num(fault, "ms")
        sub = [r for r in csv if num(r, "ms") <= end]
        t = np.array([num(r, "ms") for r in sub])
        theta = np.degrees(np.unwrap(np.radians([num(r, "yaw_cd") / 100 for r in sub])))
        turn_sign = int(np.sign(theta[-1] - np.interp(begin, t, theta)))
        base_yaw = float(np.interp(begin, t, theta)) + num(start, "yaw_err10") / 10
        fwd, out, previous_dist = base, 0, base
        prev_rel = theta[np.searchsorted(t, begin) - 1] - base_yaw
        path = []
        for sample, (time, absolute_yaw) in enumerate(zip(t, theta)):
            if time <= begin:
                continue
            r = sub[sample]
            dist = math.trunc((num(r, "dl") + num(r, "dr")) / 2) / lib.AuditConstants(0)
            yaw = absolute_yaw - base_yaw
            ds = dist - previous_dist
            fwd += ds * math.cos(math.radians((prev_rel + yaw) / 2))
            out += turn_sign * ds * math.sin(math.radians((prev_rel + yaw) / 2))
            row = {"run": run, "ms": time, "dist_mm": dist, "relative_yaw_deg_ccw": yaw,
                   "projected_fwd_mm": fwd, "projected_out_mm": out,
                   "mask_at_csv_sample": lib.MazeArcPosition(dist, base, fwd, out)}
            trace.append(row)
            path.append(row)
            previous_dist, prev_rel = dist, yaw
        if not path:
            continue
        final = path[-1]
        last = sub[-1]
        remain = end - final["ms"]
        v = (num(last, "sp_l") + num(last, "sp_r")) / 2 / lib.AuditConstants(0)
        gz = num(last, "gz_cd") / 100
        mid = math.radians(final["relative_yaw_deg_ccw"] + gz * remain / 2000)
        df, dout = v * remain / 1000 * math.cos(mid), turn_sign * v * remain / 1000 * math.sin(mid)
        summaries.append({"run": run, "start_ms": begin, "result_ms": end, "start_mm": base,
            "start_turn_sign_inferred": turn_sign, "last_csv_ms": final["ms"], "unobserved_ms": remain,
            "last_dist_mm": final["dist_mm"], "last_relative_yaw_deg_ccw": final["relative_yaw_deg_ccw"],
            "last_projected_fwd_mm": fwd, "last_projected_out_mm": out,
            "last_forward_margin_mm": 180 + lib.AuditConstants(3) - fwd, "last_outgoing_margin_mm": lib.AuditConstants(4) - out,
            "tail_last_v_mm_s": v, "tail_last_gz_deg_s": gz,
            "extrapolated_fwd_mm": fwd + df, "extrapolated_out_mm": out + dout,
            "extrapolated_mask": lib.MazeArcPosition(previous_dist + v * remain / 1000, base, fwd + df, out + dout),
            "evidence": "CSV 20 Hz, midpoint; tail extrapolated at last v/gz; no exact fault tick"})
    write_csv("ARC_POSITION_REPLAY.csv", summaries)
    write_csv("ARC_ENCODER_PROJECTION.csv", trace)


def effective(lib):
    counts, track, wheel = (lib.AuditConstants(i) for i in (0, 1, 2))

    def entry(mode, branch, cfg, approach, profile, evidence, base_pps=None):
        return {"mode": mode, "branch": branch, "motion": NAMES[cfg.kind], "configured_base_pps": base_pps,
                **{k: round(getattr(cfg, k), 4) for k, _ in ArcConfig._fields_ if k not in ("kind", "dir")},
                "wheel_limit_pps": wheel, "wheelbase_mm": track, "counts_per_mm": round(counts, 7),
                "approach": approach, "accel_decel_profile": profile, "source": evidence}

    rows = [entry("7", "TurnArc Test preset", default_arc(lib, k, 1),
            "TAA or direct by command/course; speed guard 250 mm/s", "180 tick approach, core angular profile; brake at done",
            "src/turn_arc.c:181,334,416; src/turn_arc_core.c:38")
            for k in range(8)]
    for mode, pps in ((2, 5000), (3, 7500), (4, 7500), (5, 7500)):
        for chained in (False, True):
            cfg = maze_arc(lib, mode != 2, pps, 1, chained)
            rows.append(entry(str(mode), "cardinal chain" if chained else "cardinal non-chain", cfg,
                "TAA, leg0 waits by raw turn ADC; fast/return encoder fallback",
                "DriveProfile straight + sqrt cap 16000 PPS/s; core angular profile; rolling handoff",
                "src/maze_run.c:676,1244,1370", pps))
    anti = default_arc(lib, 2, 1)
    pathmodel, _ = simulate(lib, anti, "planner_2ms")
    anti.speed_mm_s *= 180 / pathmodel[-1, 2]
    for k in range(2, 8):
        cfg = anti if k == 2 else default_arc(lib, k, 1)
        rows.append(entry("5", "smooth path", cfg, "verified map footprint + runtime entry guards",
            "1800/2000 mm/s^2 straight; next-leg speed target; core angular profile",
            "src/maze_path.c:67,231; src/maze_run.c:884,913,976", 7500))
        if k in (3, 4):
            rows.append(entry("7", "DIAG chain", cfg, "90 mm approach/exit; SD45/DS45",
                "2000 mm/s^2 and recovery ramp 0.5 mm/s per tick; core angular profile",
                "src/diag_straight.c:191,306,370", 7000))
    for chained in (False, True):
        cfg = maze_arc(lib, True, 7500, -1, chained)
        rows.append(entry("3", "arc-debug logged baseline chain" if chained else "arc-debug logged baseline first",
                          cfg, "ARC_TUNE_RUN entry10=35, chain10=25, exit10=70",
                          "baseline; experimental run can override 3 lengths via tune frame",
                          "logs/spp_runs/maze_runs/20261205_042619_134000_COM5.events.txt; arc-debug src/maze_run.c", 7500))
    rows.extend([
        {"mode": "2", "branch": "cardinal", "motion": "STRAIGHT", "configured_base_pps": 5000,
         "max_pwm": 1000, "wheel_limit_pps": 9000, "counts_per_mm": counts,
         "accel_decel_profile": "180 tick ramp; 420/150 count finish profile, 950 PPS floor; rolling/LC", "source": "src/maze_run.c:1244"},
        {"mode": "3/4/5", "branch": "cardinal", "motion": "STRAIGHT", "configured_base_pps": 7500,
         "max_pwm": 1000, "wheel_limit_pps": 9000, "counts_per_mm": counts,
         "accel_decel_profile": "180 tick ramp; sqrt 16000 PPS/s stop/approach; end-front cap 3200 PPS", "source": "src/maze_run.c:1224"},
        {"mode": "5", "branch": "smooth path", "motion": "DIAGONAL STRAIGHT", "configured_base_pps": 7500,
         "speed_mm_s": round(7500 / counts, 4), "max_pwm": 1000, "wheel_limit_pps": 8000, "counts_per_mm": counts,
         "accel_decel_profile": "velocity envelope; 65% avoidance, 100% recovery; 2/0.5 mm/s per tick", "source": "src/maze_run.c:930"},
        {"mode": "2/3/4/5", "branch": "cell center", "motion": "PIVOT90/PIVOT180", "max_pwm": 1000,
         "wheel_limit_pps": 5600, "counts_per_mm": counts, "accel_decel_profile": "±v, yaw PD 75/1.7; ramp 450+35*t",
         "source": "src/maze_run.c:1086"},
    ])
    write_csv("EFFECTIVE_PARAMETERS.csv", rows)


def main():
    (OUT / "plots").mkdir(exist_ok=True)
    with firmware() as lib:
        effective(lib)
        log_projection(lib)
        rows, examples = [], []
        for direction in (-1, 1):
            for profile, cfg in (
                ("Mode 7 SS90E", default_arc(lib, 0, direction)), ("Mode 7 SS90F", default_arc(lib, 1, direction)),
                ("Mode 2 SS90E", maze_arc(lib, False, 5000, direction)),
                ("Mode 3/4/5 SS90F", maze_arc(lib, True, 7500, direction)),
                ("Mode 3/4/5 SS90F chain", maze_arc(lib, True, 7500, direction, chained=True)),
            ):
                for start in (93.1, 121.3, 150.2, 150.3):
                    for plant in ("wheel_ideal_1ms", "wheel_lag_35ms", "planner_2ms"):
                        record = geometry_row(lib, profile, cfg, plant, start)
                        rows.append(record[0])
                        if (direction == -1 and profile == "Mode 3/4/5 SS90F" and
                            plant == "wheel_ideal_1ms" and start != 150.2):
                            examples.append(record)
        for direction in (-1, 1):
            cfg = maze_arc(lib, True, 7500, direction)
            for shift, delta, yaw, cross, speed in (
                (0, 0, 0, 0, 0), (0, 0, 3, 5, 335), (0, 0, -3, -5, 335),
                (28.2, 0, 0, 0, 335), (0, -12, 0, 0, 335), (0, 12, 0, 0, 335)
            ):
                rows.append(geometry_row(lib, "Mode 3/4/5 SS90F sensitivity", cfg, "wheel_lag_35ms",
                                         121.3, shift, delta, yaw, cross, speed)[0])
        for start in (93.1, 121.3, 150.3):
            cfg = maze_arc(lib, True, 7500, -1)
            arc, _ = simulate(lib, cfg, "wheel_ideal_1ms")
            _, _, corners = spatial_metrics(arc, start, -1, 0)
            write_csv(f"arc_trajectory_{start:.1f}mm.csv", [
                {"time_ms": round(float(a[0] * 1000), 3), "axle_x_mm": round(float(start + a[1]), 4),
                 "axle_y_mm": round(float(a[2]), 4), "yaw_ccw_deg": round(float(a[3]), 4),
                 "arc_length_mm": round(float(a[4]), 4), "ref_l_pps": round(float(a[5]), 2),
                 "ref_r_pps": round(float(a[6]), 2), "phase": int(a[7]),
                 **{f"body_{i + 1}_{axis}_mm": round(float(corners[j, i, k]), 4)
                    for i in range(4) for k, axis in enumerate(("x", "y"))}}
                for j, a in enumerate(arc)])
        assert len(examples) == 3
        ideal = [r for r in rows if r["profile"] == "Mode 3/4/5 SS90F" and r["plant"] == "wheel_ideal_1ms"]
        for a, b in zip(ideal[:4], ideal[4:]):
            assert abs(a["incoming_delta_mm"] - b["incoming_delta_mm"]) < .02
            assert abs(a["full_min_wall_mm"] - b["full_min_wall_mm"]) < .02
        write_csv("ARC_GEOMETRY_BENCHMARK.csv", rows)
        plot_elbows(examples)
    print(f"{len(rows)} arc geometry cases. C controller, wheel plant, profile mirror and signed swept footprint.")


if __name__ == "__main__":
    main()
