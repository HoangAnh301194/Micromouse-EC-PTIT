#!/usr/bin/env python3
"""M0-M3 native recovery benchmark: recorded-input replay + closed-loop kinematics.
Neither bench predicts collisions: IR pulses in the simulator are exogenous,
recorded pose is odometry, and wheel lag is swept rather than fitted.
"""
import argparse
import csv
import json
import os
from pathlib import Path
import statistics
import subprocess
import tempfile
from diagonal_transition_replay import fields

ROOT=Path(__file__).resolve().parents[1]
STEMS=["20261205_045630_256000_COM5","20261205_045651_031000_COM5","20261205_045714_216000_COM5"]
DRIVER=r"""
#include "diagonal_bench.h"
#include "drive_base_core.h"
#include <stdio.h>
#include <math.h>
int main(void){
 DB_State db; DB_Recovery rec; DB_Reset(&db); DB_RecoveryReset(&rec);
 unsigned m,reset,ticks,scan=0,ad[6];float s,rem,cross,yaw,gz,base;
 while(scanf("%u %u %u %f %f %f %f %f %f %u %u %u %u %u %u",
 &m,&reset,&ticks,&s,&rem,&cross,&yaw,&gz,&base,&ad[0],&ad[1],&ad[2],&ad[3],&ad[4],&ad[5])==15){
  if(reset){DB_Reset(&db);DB_RecoveryReset(&rec);scan=0;}
  uint16_t adc[6];for(unsigned i=0;i<6;i++)adc[i]=(uint16_t)ad[i];
  DB_Output o={0};DB_RecoveryOutput a={0};
  for(unsigned i=0;i<ticks;i++){
   if(i%5==0)scan++;
   o=DB_Step(&db,2,scan,adc,s,rem,yaw);
   a=DB_RecoveryStep(&rec,&o,2,m,s,rem,cross,yaw,gz);
  }
  float h=DriveHeading_Steer(a.correction_deg,-yaw,gz,45,5,0.4f*base);
  float u=DB_CombineSteer(&o,h,0.4f*base);
  printf("%u,%u,%u,%u,%.5f,%.5f,%.5f,%.5f,%u\n",
    a.mode,a.blocked,a.timeout,o.priority,a.correction_deg,a.speed_scale,o.cue_pps,u,o.conflict);
 }
 return 0;
}
"""
def load(root,stem):
    with (root/(stem+".csv")).open(newline="",encoding="utf-8-sig") as f:
        ir=[{k:int(v) for k,v in r.items()} for r in csv.DictReader(f)]
    result=[];config=None;segment=-1;prev=None
    for line in (root/(stem+".events.txt")).read_text(encoding="utf-8").splitlines():
        if "MAZE,DB_CONFIG," in line:config=fields(line,"MAZE,DB_CONFIG,")
        if "MAZE,DB_SAMPLE," not in line:continue
        s={k:int(v) for k,v in fields(line,"MAZE,DB_SAMPLE,").items()}
        r=min(ir,key=lambda r:abs(r["ms"]-s["ms"]))
        assert abs(r["ms"]-s["ms"])<=5
        if prev is None or s["leg"]!=prev["leg"] or s["s100"]<prev["s100"]-200:segment+=1
        result.append(dict(run=stem,segment=segment,**s,gz_cd=r["gz_cd"],**{k:r[k] for k in ("l45","r45","l0","r0","l90","r90")}))
        prev=s
    assert config and config["schema"]=="4" and config["b"]=="2" and result
    return result
def write(path,rows):
    with path.open("w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,default=ROOT/"logs/spp_runs/maze_runs")
    p.add_argument("--out",type=Path,default=ROOT/"results/diagonal_recovery_bench")
    p.add_argument("--cc",default=os.environ.get("CC","gcc"));args=p.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    rows=[];commands=[]
    for m in range(4):
        for stem in STEMS:
            g=load(args.root,stem)
            for i,r in enumerate(g):
                reset=i==0 or r["segment"]!=g[i-1]["segment"]
                ticks=min(50,max(1,g[i+1]["ms"]-r["ms"])) if i+1<len(g) and g[i+1]["segment"]==r["segment"] else 50
                commands.append(" ".join(map(str,[m,int(reset),ticks,r["s100"]/100,r["rem100"]/100,r["cross100"]/100,
                    r["yawerr100"]/100,r["gz_cd"]/100,(r["ref_l"]+r["ref_r"])/2]+[r[k] for k in ("l45","r45","l0","r0","l90","r90")])))
                rows.append(dict(variant=m,**r))
    with tempfile.TemporaryDirectory() as d:
        d=Path(d);driver=d/"driver.c";driver.write_text(DRIVER,encoding="utf-8")
        def build(source,name):
            exe=d/(name+(".exe" if os.name=="nt" else ""))
            subprocess.run([args.cc,"-std=c11","-Wall","-Wextra","-Werror","-O2","-I",str(ROOT/"include"),
                str(source),str(ROOT/"src/diagonal_bench.c"),str(ROOT/"src/drive_base_core.c"),
                str(ROOT/"src/encoder_onebox_core.c"),"-lm","-o",str(exe)],check=True)
            return exe
        exe=build(driver,"replay")
        out=subprocess.run([str(exe)],input="\n".join(commands)+"\n",text=True,capture_output=True,check=True).stdout.splitlines()
        assert len(out)==len(rows)
        for r,line in zip(rows,out):
            r.update(zip(("new_state","new_blocked","new_timeout","new_priority","new_corr_deg","new_scale","new_cue","new_steer","new_conflict"),map(float,line.split(","))))
            assert not (r["new_priority"] and r["new_cue"]*r["new_steer"]< -0.01),r
        exe=build(ROOT/"tests/regression/diagonal_recovery_sim.c","simulation")
        sim=subprocess.run([str(exe)],text=True,capture_output=True,check=True).stdout
    write(args.out/"replay.csv",rows)
    (args.out/"simulation.csv").write_text(sim,encoding="utf-8")
    sr=list(csv.DictReader(sim.splitlines()))
    assert len(sr)==540
    summary=[]
    for m in range(4):
        for scenario in (0,1,2):
            g=[r for r in sr if int(r["variant"])==m and int(r["cue_case"])==scenario]
            done=[r for r in g if r["fail"]=="0"]
            summary.append(dict(variant=m,cue_case=scenario,runs=len(g),completed=len(done),
                settled=sum(abs(float(r["end_cross_mm"]))<=3 and abs(float(r["end_yaw_deg"]))<=2 and r["blocked"]=="0" for r in done),
                max_cross_mm=round(max(float(r["peak_cross_mm"]) for r in g),3),
                median_end_abs_mm=round(statistics.median(abs(float(r["end_cross_mm"])) for r in done),3) if done else None))
    replay=[]
    for m in range(4):
        g=[r for r in rows if r["variant"]==m]
        replay.append(dict(variant=m,samples=len(g),recovery=sum(r["new_state"]==2 for r in g),
            avoidance=sum(r["new_state"]==1 for r in g),slow=sum(r["new_scale"]<1 for r in g),
            blocked=sum(r["new_blocked"] for r in g),timeout=sum(r["new_timeout"] for r in g)))
    write(args.out/"summary.csv",summary);write(args.out/"replay_summary.csv",replay)
    print(json.dumps({"simulation":summary,"replay":replay},indent=2))
    print("PASS: execution and priority-sign invariants only; hardware acceptance not inferred.")
if __name__=="__main__":main()
