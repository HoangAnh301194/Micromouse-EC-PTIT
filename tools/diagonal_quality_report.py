#!/usr/bin/env python3
"""Report sparse completed-job diagnostics and exact cumulative rejection counts.
No positional ground truth; odometry cross is opposite sign to F3 left-positive.
The selected job records are 10 Hz, not a dense replay stream.
"""
import argparse
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
PREFIX="MAZE,DIAG_QUALITY,"
KEYS=set("ms leg job s100 l0 r0 l45 r45 phi100 origin100 jump100 pm1000 om1000 res1000 ir100 ey100 innov100 cross100 yawerr100 ready valid rej warm phase offset residual edge sat jumps ok locked_jobs disabled".split())
COUNTS=["job","warm","phase","offset","residual","edge","sat","jumps","ok","locked_jobs"]
def read(root):
    records=[];bad=0
    for f in sorted(root.rglob("*.events.txt")):
        segment=0;prev=None;speed=None;heading=None;returning=False
        for line in f.read_text(encoding="utf-8",errors="replace").splitlines():
            if "MAZE,START," in line:
                fields=dict(x.split("=",1) for x in line.split("MAZE,START,",1)[1].strip().split(",") if "=" in x)
                speed=int(fields.get("fast_pps",0))
            if "MAZE,GOAL_REACHED," in line:returning=True
            if PREFIX not in line:continue
            try:
                pairs=[x.split("=",1) for x in line.split(PREFIX,1)[1].strip().split(",")]
                v={k:int(x) for k,x in pairs}
                if set(v)!=KEYS or len(pairs)!=len(KEYS):raise ValueError("schema")
            except ValueError:
                bad+=1;continue
            if prev is not None and (v["leg"]!=prev["leg"] or v["job"]<prev["job"] or v["s100"]<prev["s100"]-200 or v["ms"]<prev["ms"]):segment+=1
            records.append(dict(run_id=str(f.relative_to(root)),segment=segment,
                                speed_pps=speed,direction="return" if returning else "outbound",**v))
            prev=v
    return pd.DataFrame(records),bad

def report(root,out):
    d,bad=read(root)
    print("Completed-job quality snapshots:",len(d),"Malformed:",bad)
    if d.empty:return False
    out.mkdir(parents=True,exist_ok=True)
    for k in ["s","phi","origin","jump","ir","ey","innov","cross","yawerr"]:
        d[k]=d[k+"100"]/100.
    for k in ["pm","om","res"]:d[k]=d[k+"1000"]/1000.
    d["odom_left_mm"]=-d.cross
    d.to_csv(out/"quality.csv",index=False)
    summaries=[];intervals=[]
    for (rid,seg),g in d.groupby(["run_id","segment"]):
        g=g.sort_values("job").drop_duplicates("job",keep="last")
        v=g.iloc[-1]
        assert all((g[k].diff().dropna()>=0).all() for k in COUNTS),rid
        ready=int(v.locked_jobs)
        summaries.append(dict(run_id=rid,segment=seg,direction=v.direction,speed_pps=v.speed_pps,
            sampled_jobs=len(g),jobs_through_last_snapshot=int(v.job),
            ready_jobs=ready,valid_jobs=int(v.ok),valid_over_ready=v.ok/ready if ready else np.nan,
            phase_rejects=int(v.phase),offset_rejects=int(v.offset),residual_rejects=int(v.residual),
            edge_hits=int(v.edge),saturation_rejects=int(v.sat),phase_jumps_gt12=int(v.jumps),
            last_s_mm=v.s,disabled=int(v.disabled)))
        for i in range(1,len(g)):
            before,after=g.iloc[i-1],g.iloc[i]
            diff={k:int(after[k]-before[k]) for k in COUNTS}
            intervals.append(dict(run_id=rid,segment=seg,direction=v.direction,speed_pps=v.speed_pps,
                s_from=before.s,s_to=after.s,**diff,
                valid_over_ready=diff["ok"]/diff["locked_jobs"] if diff["locked_jobs"] else np.nan))
    summary=pd.DataFrame(summaries);summary.to_csv(out/"quality_summary.csv",index=False)
    pd.DataFrame(intervals).to_csv(out/"quality_intervals.csv",index=False)
    print(summary.to_string(index=False))
    for (rid,seg),g in d.groupby(["run_id","segment"]):
        g=g.sort_values("s");fig,ax=plt.subplots(5,1,figsize=(12,13),sharex=True)
        ax[0].plot(g.s,g.origin,label="phase origin (wrapped)");ax[0].set_ylabel("Origin (mm)")
        ax[1].plot(g.s,g.pm,label="phase");ax[1].axhline(.03,ls=":",color="grey")
        ax[1].plot(g.s,g.om,label="offset");ax[1].axhline(.10,ls="--",color="grey");ax[1].legend();ax[1].set_ylabel("Margins")
        ax[2].plot(g.s,g.res);ax[2].axhline(3,ls="--",color="grey");ax[2].set_ylabel("Residual")
        ax[3].plot(g.s,g.ey,label="F3 (completion)");ax[3].plot(g.s,g.odom_left_mm,label="Odometry left (capture)")
        ax[3].scatter(g.loc[g.valid==1,"s"],g.loc[g.valid==1,"ir"],label="Accepted IR",s=12)
        ax[3].legend();ax[3].set_ylabel("Lateral estimate (mm)")
        for k in ("l0","r0","l45","r45"):ax[4].plot(g.s,g[k],label=k)
        ax[4].legend();ax[4].set_ylabel("Captured EMA ADC");ax[4].set_xlabel("Sample distance (mm)")
        fig.suptitle(f"{rid} / segment {seg} / {g.direction.iloc[0]} / {g.speed_pps.iloc[0]} pps")
        fig.tight_layout();fig.savefig(out/(Path(rid).name.replace(".events.txt","")+f"_seg{seg}_quality.png"),dpi=120);plt.close(fig)
    print("Rejection counters overlap. Edge hits are diagnostic, not a rejection criterion.")
    print("Counters stop at last recorded snapshot; sparse snapshots cannot reproduce the 2 mm estimator input stream.")
    return True

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,default=ROOT/"logs/spp_runs/maze_runs")
    p.add_argument("--out",type=Path,default=ROOT/"results/diagonal_calibration/quality")
    a=p.parse_args()
    if not report(a.root,a.out):print("No new quality logs: use updated shadow firmware.")

if __name__=="__main__":main()
