#!/usr/bin/env python3
"""Compare B0-B3 runs by actual config, direction, outcome and post candidates.
Odometry is NOT independent position truth; a failure is not proof of collision.
"""
import argparse
from pathlib import Path
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]

def fields(line,prefix):
    return dict(p.split("=",1) for p in line.split(prefix,1)[1].strip().split(",") if "=" in p)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,default=ROOT/"logs/spp_runs/maze_runs")
    p.add_argument("--out",type=Path,default=ROOT/"results/diagonal_bench")
    a=p.parse_args()
    runs=[];samples=[];posts=[];bad=0
    for f in sorted(a.root.rglob("*.events.txt")):
        rid=str(f.relative_to(a.root))
        config=None;goal=0;direction="outbound";result=None;segment=-1;prev=None
        for line in f.read_text(encoding="utf-8",errors="replace").splitlines():
            try:
                if "MAZE,DB_CONFIG," in line:
                    config={k:int(v) for k,v in fields(line,"MAZE,DB_CONFIG,").items()}
                    config.setdefault("schema",1)
                elif config is not None and "MAZE,GOAL_REACHED," in line:
                    goal+=1;direction="return"
                elif config is not None and "MAZE,DB_SAMPLE," in line:
                    d={k:int(v) for k,v in fields(line,"MAZE,DB_SAMPLE,").items()}
                    if d["b"]!=config["b"]:raise ValueError("method mismatch")
                    if prev is None or prev["leg"]!=d["leg"] or d["s100"]<prev["s100"]-200 or prev["direction"]!=direction:segment+=1
                    d.update(run_id=rid,segment=segment,direction=direction,schema=config["schema"],speed_pps=config["speed_pps"],post_cal=config["post_cal"])
                    samples.append(d);prev=d
                elif config is not None and "MAZE,DB_POST," in line:
                    d={k:int(v) for k,v in fields(line,"MAZE,DB_POST,").items()}
                    if d["b"]!=config["b"]:raise ValueError("method mismatch")
                    posts.append(dict(run_id=rid,segment=segment,direction=direction,schema=config["schema"],speed_pps=config["speed_pps"],post_cal=config["post_cal"],**d))
                elif config is not None and "MAZE,RESULT," in line:
                    result=fields(line,"MAZE,RESULT,")
            except (ValueError,KeyError):bad+=1
        if config is not None:
            runs.append(dict(run_id=rid,**config,goal_count=goal,goal_reached=int(goal>0),
                result=result["reason"] if result else "INCOMPLETE",done=int(bool(result and result["reason"]=="DONE")),
                duration_ms=int(result["ms"]) if result else None))
    print("Runs:",len(runs),"samples:",len(samples),"post events:",len(posts),"malformed:",bad)
    if not runs:raise SystemExit("No B0-B3 logs. Flash an explicit benchmark environment.")
    a.out.mkdir(parents=True,exist_ok=True)
    r=pd.DataFrame(runs);r.to_csv(a.out/"runs.csv",index=False)
    group=r.groupby(["schema","b","speed_pps","post_cal"],dropna=False)
    summary=group.agg(runs=("run_id","size"),goals=("goal_reached","sum"),done=("done","sum"),mean_duration_ms=("duration_ms","mean")).reset_index()
    summary.to_csv(a.out/"summary.csv",index=False)
    r.groupby(["schema","b","speed_pps","post_cal","result"]).size().rename("count").reset_index().to_csv(a.out/"outcomes.csv",index=False)
    print(summary.to_string(index=False))
    if posts:
        q=pd.DataFrame(posts);q.to_csv(a.out/"post_events.csv",index=False)
        print(q.groupby(["schema","b","speed_pps","post_cal","direction"]).agg(events=("side","size"),isolated=("iso","sum"),applied=("apply100",lambda x:(x!=0).sum())).to_string())
    if samples:
        d=pd.DataFrame(samples);d.to_csv(a.out/"samples.csv",index=False)
        fig,axs=plt.subplots(3,1,figsize=(12,9),sharex=True)
        for (rid,seg),g in d.groupby(["run_id","segment"]):
            label=f"v{g.schema.iloc[0]} B{g.b.iloc[0]} {g.direction.iloc[0]} {Path(rid).name[9:15]}"
            x=g.s100/100
            axs[0].plot(x,-g.cross100/100,label=label)
            axs[1].plot(x,g.yawerr100/100)
            if int(g.schema.iloc[0])>=3:
                axs[2].plot(x,g.irpps,label=label)
            else:
                axs[2].plot(x,g.bias100/100,linestyle=":")
        axs[0].set_ylabel("Odometry left (+), mm")
        axs[1].set_ylabel("Heading error (deg)")
        axs[2].set_ylabel("IR differential PPS (v3) / deg (v1–2)");axs[2].set_xlabel("Leg distance (mm)")
        axs[0].legend(fontsize=6,ncol=2);fig.tight_layout()
        fig.savefig(a.out/"tracking.png",dpi=150);plt.close(fig)
    print("Schema 1/2 use angular bias; schema 3 uses direct differential PPS, with front IR in B2/B3. Never pool their results.")
    print("B3 post_cal=0 is capture only, not a longitudinal correction trial.")
    print("Durations include failed attempts; compare speed and DONE separately. No measured collision count or ground truth inferred.")
if __name__=="__main__":main()
