#!/usr/bin/env python3
"""Open-loop replay of the exact native schema-4 controller using four schema-3 logs.
Recorded ADC/yaw/heading commands are held for 50 ms, with synthetic 1 ms ticks
and 5 ms IR scans. This tests arbitration, not collision avoidance or dynamics.
"""
import argparse
import csv
import os
from pathlib import Path
import subprocess
import tempfile
import json

ROOT = Path(__file__).resolve().parents[1]
STEMS = ["20261205_044156_962000_COM5", "20261205_044217_594000_COM5",
         "20261205_044235_294000_COM5", "20261205_044301_791000_COM5"]
DRIVER = r"""
#include "diagonal_bench.h"
#include <stdio.h>
#include <math.h>
int main(void){
    DB_State s; DB_Reset(&s);
    unsigned scan=0, a[6], reset, ticks;
    float d,rem,yaw,h,cap;
    while(scanf("%u %u %f %f %f %f %f %u %u %u %u %u %u",
        &reset,&ticks,&d,&rem,&yaw,&h,&cap,
        &a[0],&a[1],&a[2],&a[3],&a[4],&a[5])==13){
        if(reset){DB_Reset(&s);scan=0;}
        uint16_t adc[6];for(unsigned k=0;k<6;k++)adc[k]=(uint16_t)a[k];
        DB_Output o={0};
        for(unsigned k=0;k<ticks;k++){
            if(k%5==0)scan++;
            o=DB_Step(&s,2,scan,adc,d,rem,yaw);
        }
        float combined=DB_CombineSteer(&o,h,cap);
        printf("%.6f,%.6f,%.6f,%u,%u,%u,%.3f\n",
            o.cue_pps,o.steer_pps,combined,o.priority,o.entry_blocked,o.conflict,o.speed_scale);
    }
    return 0;
}
"""
def fields(line, prefix):
    return dict(x.split("=", 1) for x in line.split(prefix, 1)[1].strip().split(",") if "=" in x)

def load(root, stem):
    event_file=root/(stem+".events.txt")
    with (root/(stem+".csv")).open(newline="",encoding="utf-8-sig") as f:
        ir=[{k:int(v) for k,v in r.items()} for r in csv.DictReader(f)]
    config=None
    rows=[]
    for line in event_file.read_text(encoding="utf-8").splitlines():
        if "MAZE,DB_CONFIG," in line:
            config=fields(line,"MAZE,DB_CONFIG,")
        if "MAZE,DB_SAMPLE," in line:
            s={k:int(v) for k,v in fields(line,"MAZE,DB_SAMPLE,").items()}
            near=min(ir,key=lambda r:abs(r["ms"]-s["ms"]))
            if abs(near["ms"]-s["ms"])>5:
                raise ValueError(f"{stem}: unmatched sample at {s['ms']}")
            rows.append(dict(s, **{k:near[k] for k in ("l45","r45","l0","r0","l90","r90")}))
    assert config and config["schema"]=="3" and config["b"]=="2" and rows
    return rows

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,default=ROOT/"logs/spp_runs/maze_runs")
    p.add_argument("--out",type=Path,default=ROOT/"results/diagonal_transition_replay")
    p.add_argument("--cc",default=os.environ.get("CC","gcc"))
    args=p.parse_args()
    all_rows=[]
    inputs=[]
    for stem in STEMS:
        rows=load(args.root,stem)
        for i,r in enumerate(rows):
            reset=i==0 or r["leg"]!=rows[i-1]["leg"] or r["s100"]<rows[i-1]["s100"]
            # Logged sample is held until the next sample (bounded at 50 ms).
            dt=min(50,max(1,rows[i+1]["ms"]-r["ms"])) if i+1<len(rows) else 50
            cap=0.4*(r["ref_l"]+r["ref_r"])/2
            inputs.append(" ".join(map(str,[int(reset),dt,r["s100"]/100,r["rem100"]/100,
                r["yawerr100"]/100,r["headingpps"],cap]+[r[k] for k in ("l45","r45","l0","r0","l90","r90")])))
            all_rows.append(dict(run=stem,**r))
    with tempfile.TemporaryDirectory() as tmp:
        tmp=Path(tmp)
        (tmp/"driver.c").write_text(DRIVER,encoding="utf-8")
        exe=tmp/("replay.exe" if os.name=="nt" else "replay")
        subprocess.run([args.cc,"-std=c11","-O2","-Wall","-Wextra","-Werror","-I",str(ROOT/"include"),
                        str(tmp/"driver.c"),str(ROOT/"src/diagonal_bench.c"),"-lm","-o",str(exe)],check=True)
        result=subprocess.run([str(exe)],input="\n".join(inputs)+"\n",text=True,capture_output=True,check=True)
    lines=result.stdout.strip().splitlines()
    assert len(lines)==len(all_rows)
    for r,line in zip(all_rows,lines):
        values=list(map(float,line.split(",")))
        r.update(zip(("new_cue","new_ir","new_steer","priority","entry_blocked","new_conflict","new_scale"),values))
    summary=[]
    for stem in STEMS:
        rr=[r for r in all_rows if r["run"]==stem]
        late=[r for r in rr if 0<=r["rem100"]<=9000]
        confirmed=[r for r in rr if r["priority"]]
        late_active=[r for r in late if abs(r["new_ir"])>1]
        reversals=[r for r in confirmed if r["new_steer"]*r["new_cue"]< -1e-5]
        old_reverse=[r for r in rr if abs(r["irpps"])>=100 and r["steerpps"]*r["irpps"]<0]
        record=dict(run=stem,samples=len(rr),late_samples=len(late),
                    old_late_active=sum(r["irpps"]!=0 for r in late),
                    new_late_active=len(late_active),late_slow=sum(r["new_scale"]<1 for r in late),
                    late_blocked=sum(r["entry_blocked"]!=0 for r in late),
                    priority_samples=len(confirmed),new_priority_reversals=len(reversals),
                    old_reversal_abs_ir_ge_100=len(old_reverse),
                    peak_late_ir=round(max(abs(r["new_ir"]) for r in late),2))
        assert not reversals,record
        assert late_active,record
        assert record["old_late_active"]==0,record
        summary.append(record)
    args.out.mkdir(parents=True,exist_ok=True)
    for name,data in (("samples.csv",all_rows),("summary.csv",summary)):
        with (args.out/name).open("w",newline="",encoding="utf-8") as f:
            writer=csv.DictWriter(f,fieldnames=list(data[0]))
            writer.writeheader()
            writer.writerows(data)
    print(json.dumps(summary,indent=2))
    print("PASS: native open-loop arbitration only; not a hardware or collision test.")
if __name__=="__main__":
    main()
