"""Offline Arc Diagnostic V1 analysis. Never feeds the motion controller."""
from __future__ import annotations
import argparse
import csv
import json
import math
from pathlib import Path

MM_PER_COUNT = 180.0 / 2410.0

def number(row, key, default=None):
    try:
        v = float(row[key])
        return v if math.isfinite(v) else default
    except (KeyError, ValueError, TypeError):
        return default

def wrap(a):
    return (a + 180) % 360 - 180

def read_csv(path):
    if not path.exists():
        return []
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))

def save_csv(path, rows, keys):
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)

def events(base):
    p = base.with_suffix(".events.txt")
    out = {}
    if not p.exists():
        return out
    for line in p.read_text(encoding="utf-8", errors="replace").splitlines():
        at = line.find("MAZE,")
        if at < 0:
            continue
        parts = line[at:].split(",")
        if len(parts) < 2:
            continue
        fields = dict(x.split("=", 1) for x in parts[2:] if "=" in x)
        out.setdefault(parts[1], []).append(fields)
    return out

def odometry(rows, north_cd=None):
    """Local axle-center displacement, x east, y north. Never ground truth."""
    out = []
    x = y = 0.0
    prev = None
    for row in rows:
        sample = tuple(number(row, k) for k in ("ms", "enc_l", "enc_r", "yaw_cd"))
        if any(v is None for v in sample):
            continue
        t, l, r, yaw = sample
        if north_cd is None:
            north_cd = yaw
        gap = 0
        if prev:
            pt, pl, pr, py = prev
            if t <= pt:
                continue
            gap = int(t - pt > 75)
            ds = ((l-pl)+(r-pr))*MM_PER_COUNT/2
            h = math.radians((north_cd-py)/100 - wrap((yaw-py)/100)/2)
            x += ds*math.sin(h)
            y += ds*math.cos(h)
        out.append(dict(ms=t,x_mm=x,y_mm=y,heading_deg=wrap((north_cd-yaw)/100),
                        enc_l=l,enc_r=r,arc_id=row.get("arc_id",""),gap=gap,
                        cell_x=row.get("x",""),cell_y=row.get("y","")))
        prev = sample
    return out

def signed16(v):
    return int(v+32768)%65536-32768

def rms(values):
    return math.sqrt(sum(v*v for v in values)/len(values)) if values else None

def summarize(base):
    base=Path(base)
    ev=events(base)
    rows=read_csv(base)
    debug=read_csv(base.with_suffix(".arc_debug.csv"))
    transition=read_csv(base.with_suffix(".arc_transition.csv"))
    arcs=ev.get("ARC_SUMMARY",[])
    origin=ev.get("ARC_DIAG_RUN",[{}])[-1]
    odo=odometry(rows,number(origin,"north_yaw_cd"))
    if odo:
        save_csv(base.with_suffix(".odometry.csv"),odo,tuple(odo[0]))
    if arcs:
        save_csv(base.with_suffix(".arc_summary.csv"),arcs,list(dict.fromkeys(k for a in arcs for k in a)))
    perf=ev.get("ARC_PERF",[])
    if perf:
        save_csv(base.with_suffix(".performance.csv"),perf,list(dict.fromkeys(k for a in perf for k in a)))
    yaw_errors=[]
    for row in debug:
        if int(number(row,"valid",0)) & 16:
            actual=number(row,"yaw_cd")
            ref=number(row,"reserved")
            if actual is not None and ref is not None:
                yaw_errors.append(wrap((actual-signed16(ref))/100))
    def vals(key,scale=1):
        return [v/scale for a in arcs if (v:=number(a,key)) is not None]
    gz=vals("gz_out_d10",10)
    gap=[v/1000 for v in vals("gap_us") if v<4294967295]
    lat=[v for a in arcs if number(a,"lat_valid")==1 and (v:=number(a,"lat10")) is not None]
    offsets=[a for a in arcs if number(a,"offset_valid")==1]
    clamped=[a for a in offsets if number(a,"raw10")!=number(a,"clamp10")]
    types={}
    for a in arcs:
        k=f"{a.get('kind','?')} / {a.get('turn','?')}"
        types[k]=types.get(k,0)+1
    result=dict(
        arc_summary_count=len(arcs), successful=sum(a.get("result")=="DONE" for a in arcs),
        failed=sum(a.get("result")!="DONE" for a in arcs),kind_direction=types,
        distance_limit_exits=sum(a.get("exit_reason")=="2" for a in arcs),
        exit_gyro_abs_mean_dps=sum(abs(v) for v in gz)/len(gz) if gz else None,
        exit_gyro_abs_max_dps=max(map(abs,gz)) if gz else None,
        profile_yaw_rmse_deg=rms(yaw_errors),
        profile_yaw_max_deg=max(map(abs,yaw_errors)) if yaw_errors else None,
        profile_samples=len(yaw_errors), inter_arc_gap_ms=gap,
        short_gap_candidates=sum(v<=100 for v in gap),
        lateral_valid_count=len(lat), offset_valid_count=len(offsets),
        offset_clamped_count=len(clamped),sat_l_ms=sum(vals("sat_l_ms")),sat_r_ms=sum(vals("sat_r_ms")),
        maze_rows=len(rows),debug_rows=len(debug),transition_rows=len(transition),
        odometry_rows=len(odo),odometry_gap_count=sum(o["gap"] for o in odo),
        result=ev.get("RESULT",[{}])[-1],
        limitations=["Odometry is a local estimate from 20 Hz encoder/MPU samples; initial motion before first row is not reconstructed.",
                     "Short gaps are chain candidates, not verified uninterrupted turns.",
                     "Profile reference is integrated rate target, not independent geometric ground truth.",
                     "IR wall mask alone is not proof of a valid lateral correction; no physical clearance inferred.",
                     "No nominal geometric trajectory is synthesized without exact path reference."])
    base.with_suffix(".arc_analysis.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
    md=["# Arc diagnostic report","",f"Run: {base.name}",""]
    md += [f"- {k}: {v}" for k,v in result.items() if k!="limitations"]
    md += ["","## Limitations"]+["- "+v for v in result["limitations"]]
    base.with_suffix(".arc_analysis.md").write_text("\n".join(md)+"\n",encoding="utf-8")
    return result,rows,debug,transition,arcs,odo

def plot(base, rows, debug, transition, arcs, odo):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    root=base.parent/(base.stem+"_arc_plots")
    root.mkdir(exist_ok=True)
    def series(ax, data, key, scale=1, timekey="timestamp_us", time_scale=1e6, label=None, valid=None):
        points=[(number(r,timekey)/time_scale,number(r,key)/scale) for r in data
                if number(r,timekey) is not None and number(r,key) is not None and (valid is None or valid(r))]
        if points:
            ax.plot([p[0] for p in points],[p[1] for p in points],label=label or key,linewidth=1)
    def finish(fig,name):
        fig.tight_layout()
        fig.savefig(root/(name+".png"),dpi=150)
        plt.close(fig)
    if rows:
        fig,ax=plt.subplots(2,1,figsize=(11,6),sharex=True)
        for k in ("l0","r0","l45","r45","l90","r90"):
            series(ax[0],rows,k,timekey="ms",time_scale=1000)
        for k in ("wall_mask","steer_mode","arc_phase"):
            series(ax[1],rows,k,timekey="ms",time_scale=1000)
        for a in ax:
            if a.lines:a.legend(ncol=3)
            a.grid(alpha=.25)
        ax[0].set_ylabel("ADC");ax[1].set_xlabel("Run time (s)")
        finish(fig,"01_ir_and_motion")
    if debug:
        fig,ax=plt.subplots(5,1,figsize=(12,11),sharex=True)
        for k in ("l0","r0","l45","r45","l90","r90"):
            series(ax[0],debug,k)
        series(ax[1],debug,"yaw_cd",100)
        ref=[dict(r,profile_yaw_cd=signed16(number(r,"reserved",0))) for r in debug]
        series(ax[1],ref,"profile_yaw_cd",100,valid=lambda r:int(number(r,"valid",0))&16)
        for k in ("gz_d10","w_ref_d10","w_cmd_d10"):series(ax[2],debug,k,10)
        for k in ("sp_l","sp_r","ref_l","ref_r"):series(ax[3],debug,k,valid=(lambda r:int(number(r,"valid",0))&8) if k.startswith("ref") else None)
        for k in ("pwm_l","pwm_r","phase"):series(ax[4],debug,k)
        for a in ax:
            if a.lines:a.legend(ncol=3)
            a.grid(alpha=.25)
        ax[-1].set_xlabel("Run time (s)")
        finish(fig,"02_arc_debug")
    if transition:
        for window in sorted({r["window"] for r in transition},key=int):
            d=[r for r in transition if r["window"]==window]
            fig,ax=plt.subplots(4,1,figsize=(10,8),sharex=True)
            for i,keys in enumerate((("yaw_cd",),("gz_d10","w_ref_d10","w_cmd_d10"),("l0","r0"),("pwm_l","pwm_r","phase"))):
                for k in keys:series(ax[i],d,k,100 if k=="yaw_cd" else 10 if k.endswith("_d10") else 1)
                for r in d:
                    if r["index"]==r["trigger_index"]:ax[i].axvline(number(r,"timestamp_us",0)/1e6,color="gray",linestyle="--")
                ax[i].legend();ax[i].grid(alpha=.25)
            ax[-1].set_xlabel("Run time (s)")
            finish(fig,"03_transition_"+window)
    if arcs:
        fig,ax=plt.subplots(3,1,figsize=(10,7),sharex=True)
        for i,keys in enumerate((("yaw_end_err_cd",),("gz_out_d10","gz_peak_d10"),("raw10","clamp10","applied10","lat10"))):
            for k in keys:
                pts=[(number(r,"id"),number(r,k)) for r in arcs if number(r,"id") is not None and number(r,k) is not None and (i!=2 or number(r,"lat_valid" if k=="lat10" else "offset_valid")==1)]
                if pts:ax[i].plot([p[0] for p in pts],[p[1]/(100 if i==0 else 10) for p in pts],".-",label=k)
            if ax[i].lines:ax[i].legend()
            ax[i].grid(alpha=.25)
        ax[-1].set_xlabel("Arc ID")
        finish(fig,"04_arc_summary")
    if odo:
        fig,ax=plt.subplots(figsize=(7,7))
        ax.plot([r["x_mm"] for r in odo],[r["y_mm"] for r in odo],label="Estimated axle path")
        cell=[(number(r,"cell_x"),number(r,"cell_y")) for r in odo]
        cell=[(x*180,y*180) for x,y in cell if x is not None and y is not None]
        if cell:ax.scatter([p[0] for p in cell],[p[1] for p in cell],s=8,label="Reported maze cells (not exact reference)")
        ax.set_aspect("equal");ax.set_xlabel("East (mm)");ax.set_ylabel("North (mm)");ax.legend();ax.grid(alpha=.25)
        finish(fig,"05_odometry")

def generate(base, make_plots=True):
    base=Path(base)
    result,*data=summarize(base)
    if make_plots:
        try:plot(base,*data)
        except ImportError:result["plots"]="matplotlib not installed"
    return result

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("maze_csv",type=Path)
    p.add_argument("--no-plots",action="store_true")
    args=p.parse_args()
    print(json.dumps(generate(args.maze_csv,not args.no_plots),indent=2))
