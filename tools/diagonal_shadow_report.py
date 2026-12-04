#!/usr/bin/env python3
"""Summarize Mode 5 diagonal shadow telemetry from existing maze event files.

Read-only diagnostics; no ground truth is inferred from odometry or the LUT.
"""
import argparse
from pathlib import Path
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
KEYS=("ms","leg","s100","phi100","ir100","ey100","p100","k1000",
      "ready","valid","init","age100","max_us","disabled","drops")
PREFIX="MAZE,DIAG_SHADOW,"

def parse(line):
    if PREFIX not in line:
        return None
    fields=line.split(PREFIX,1)[1].strip().split(",")
    values={}
    for f in fields:
        k,v=f.split("=",1)
        if k in values:
            raise ValueError("Duplicate "+k)
        values[k]=int(v)
    if set(values)!=set(KEYS):
        raise ValueError("Unexpected shadow schema")
    return values

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,default=ROOT/"logs/spp_runs/maze_runs")
    p.add_argument("--out",type=Path,default=ROOT/"results/diagonal_calibration/shadow")
    a=p.parse_args()
    records=[];profiles=[];faults=[];bad=0
    for f in sorted(a.root.rglob("*.events.txt")):
        seg=0;prev=None
        for line in f.read_text(encoding="utf-8",errors="replace").splitlines():
            for prefix,output in [("MAZE,DIAG_PROFILE,",profiles),("MAZE,PATH_FAULT,",faults)]:
                if prefix in line:
                    try:
                        v=dict(f.split("=",1) for f in line.split(prefix,1)[1].strip().split(","))
                        for k in v:
                            if k!="reason":v[k]=int(v[k])
                        output.append(dict(run_id=str(f.relative_to(a.root)),segment=seg,**v))
                    except (ValueError,TypeError):
                        bad+=1
            try:
                r=parse(line)
            except ValueError:
                bad+=1;continue
            if r is None:continue
            if prev is not None and (r["leg"]!=prev["leg"] or r["s100"]<prev["s100"]-200 or r["ms"]<prev["ms"]):
                seg+=1
            records.append(dict(run_id=str(f.relative_to(a.root)),segment=seg,**r))
            prev=r
    print("Shadow records:",len(records),"Malformed:",bad)
    if not records:
        raise SystemExit("No shadow telemetry; check profile and diagonal Mode 5 runs.")
    a.out.mkdir(parents=True,exist_ok=True)
    pd.DataFrame(profiles).to_csv(a.out/"profile.csv",index=False)
    pd.DataFrame(faults).to_csv(a.out/"path_faults.csv",index=False)
    d=pd.DataFrame(records)
    for k in ["s","phi","ir","ey","age"]:
        d[k+"_mm"]=d[k+"100"]/100.
    d["gain"]=d.k1000/1000.
    a.out.mkdir(parents=True,exist_ok=True)
    d.to_csv(a.out/"shadow.csv",index=False)
    rows=[]
    for (rid,seg),g in d.groupby(["run_id","segment"]):
        ready=g[g.ready==1]
        rows.append(dict(run_id=rid,segment=seg,leg=g.leg.iloc[0],records=len(g),
            span_mm=g.s_mm.max()-g.s_mm.min(),first_logged_ready_mm=ready.s_mm.min(),
            ready_fraction=g.ready.mean(),valid_fraction=g.valid.mean(),
            max_us=g.max_us.max(),disabled_code=g.disabled.max(),reported_drops=g.drops.max(),
            max_abs_estimate_mm=g.ey_mm.abs().max(),max_age_mm=g.age_mm.max()))
    s=pd.DataFrame(rows)
    s.to_csv(a.out/"summary.csv",index=False)
    fig,axs=plt.subplots(3,1,figsize=(12,9),sharex=True)
    for _,g in d.groupby(["run_id","segment"]):
        axs[0].plot(g.s_mm,g.ey_mm,lw=1)
        axs[0].scatter(g.loc[g.valid==1,"s_mm"],g.loc[g.valid==1,"ir_mm"],s=6,alpha=.5)
        axs[1].plot(g.s_mm,g.gain,lw=1)
        axs[2].plot(g.s_mm,g.max_us,lw=1)
    axs[0].set_ylabel("Offset estimate (mm)")
    axs[1].set_ylabel("Adaptive gain")
    axs[2].set_ylabel("Peak wall time (us)")
    axs[2].axhline(1000,color="red",ls="--")
    axs[2].set_xlabel("Leg distance (mm)")
    fig.tight_layout()
    fig.savefig(a.out/"shadow_diagnostics.png",dpi=150)
    plt.close(fig)
    print(s.to_string(index=False))
    if profiles:
        pf=pd.DataFrame(profiles)
        cols=[k for k in ["run_id","segment","cpu_us","irq_us","wall_us","job_us","jobs","ready_jobs","valid_jobs","fp","cpacr"] if k in pf]
        print(pf.groupby(["run_id","segment"]).tail(1)[cols].to_string(index=False))
        fig,axs=plt.subplots(2,1,figsize=(12,7))
        for _,g in pf.groupby(["run_id","segment"]):
            axs[0].plot(g.s100/100,g.cpu_us,label="non-TIM11")
            axs[0].plot(g.s100/100,g.wall_us,ls="--",alpha=.6)
        axs[0].axhline(500,ls=":",color="red")
        axs[0].set(ylabel="Peak time (us)",xlabel="Distance (mm)",title="Solid: elapsed excluding TIM11; dashed: wall")
        axs[1].bar(["p1","p2","p3","p4","p5"],[pf[k].max() for k in ["p1","p2","p3","p4","p5"]])
        axs[1].set(ylabel="Peak non-TIM11 time (us)",title="Stage timing across selected logs")
        fig.tight_layout()
        fig.savefig(a.out/"profile_diagnostics.png",dpi=150)
        plt.close(fig)
    if faults:
        print(pd.DataFrame(faults).to_string(index=False))
    print("disabled=1: non-TIM11 >500us or wall >1000us (old firmware: wall >500us); disabled=2: sampling gap; disabled=3: job deadline; disabled=4: MPU headroom")
    print("CPU excludes measured TIM11 body only; other interrupt time remains included.")
    print("Log coverage is 20Hz snapshots, not every estimator update. No position ground truth.")
    print("Outputs:",a.out)

if __name__=="__main__":
    main()
