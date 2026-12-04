"""Regression tests for safe trial selection and score evidence."""
import csv
import json
import math
from pathlib import Path
import sys
import tempfile
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tools"))
from arc_diag_tuning import BASE, GRID, REPEATS, frame, score, select_next, shadow, identify

assert frame(BASE)==b"jT352570;"
for p in GRID:assert len(frame(p))==9
for p in ((35,25,100),(35,20,70),(0,0,0)):
    try:frame(p)
    except ValueError:pass
    else:raise AssertionError("unapproved frame")

with tempfile.TemporaryDirectory() as tmp:
    b=Path(tmp)/"run.csv"
    def write(p,reason="DONE",tag=True):
        lines=["MAZE,START,mode=3,size=6,end_mode=1,speed_pps=7500,fast_pps=7500,gx1=5,gy1=5,gx2=5,gy2=5,lr=704,rr=815,pwm_max=1000",
               "MAZE,ARC_DIAG_RUN,level=3,run=123,north_yaw_cd=0"]
        if tag:lines.append("MAZE,ARC_TUNE_RUN,entry10=%d,chain10=%d,exit10=%d,grid=1"%p)
        lines+=["MAZE,ARC_SUMMARY,id=1,x=0,y=0,h_in45=0,h_out45=2,turn=-1,result=DONE,geom_valid=1,offset_valid=1,pose_ok=1,yaw_end_err_cd=150,gz_out_d10=450,fwd10=1800,raw10=860,applied10=860,ir_out=10:20:704:10:20:10,wall_out=1,exit_reason=2,start_us=0,end_us=100000,lat_valid=0",
                "MAZE,RESULT,reason="+reason+",locked=1,drops=0,ev_drops=0,arc_sum_drops=0,x=0,y=0,steps=22"]
        b.with_suffix(".events.txt").write_text("\n".join(lines))
        b.with_suffix(".arc_transfer.json").write_text(json.dumps(dict(transfer_ok=True,capture_complete=True,run=123,expected_debug=1,expected_transition=1)))
        b.with_suffix(".arc_debug.csv").write_text("index\n0\n")
        b.with_suffix(".arc_transition.csv").write_text("window,index\n0,0\n")
    write(BASE);r=score(b)
    assert r["eligible"] and abs(r["cost"]-.5)<1e-9,r
    assert select_next([])["params"]==BASE
    def repeats(r,n=REPEATS,prefix="baseline"):
        return [dict(r,run=f"{prefix}{j}") for j in range(n)]
    assert select_next(repeats(r))["params"]==GRID[1]
    assert select_next([r]*REPEATS)["state"]=="blocked"
    rows=[]
    for p in GRID:
        write(p);rows.extend(repeats(score(b),prefix=str(p)))
    assert select_next(rows)["state"]=="complete"
    write(GRID[1],"ARC_YAW_LIMIT");assert select_next(repeats(r)+[score(b)])["state"]=="blocked"
    write(BASE,tag=False);assert not score(b)["eligible"] and score(b)["cost"] is not None
    write(BASE);b.with_suffix(".arc_transfer.json").write_text("{}");assert not score(b)["eligible"]
    b.write_text("ms,enc_l,enc_r,yaw_cd\n50,0,0,0\n100,100,100,0\n150,200,200,0\n")
    assert shadow(b)[0]["pose_valid"]==1
    # Synthetic independent runs: positive first-order response, 4 ms input delay.
    bases=[]
    for j in range(3):
        q=Path(tmp)/f"fit{j}.csv";bases.append(q)
        q.with_suffix(".arc_transfer.json").write_text('{"transfer_ok":true}')
        with q.with_suffix(".arc_transition.csv").open("w",newline="") as f:
            w=csv.writer(f);w.writerow(["window","timestamp_us","arc_id","phase","flags","w_cmd_d10","gz_d10"])
            u=[0 if k<15 else (200 if k<48 else -100) for k in range(100)]
            y=0
            for k in range(100):
                w.writerow([0,k*1000,1,5,16,u[k]*10,y*10])
                y=.9*y+.1*u[max(0,k-4)]
    fit=identify(bases)
    assert len(fit["folds"])==3,fit
    assert all(x["delay_ms"]==4 and abs(x["gain"]-1)<1e-5 and x["rollout_rmse"]<1e-4 for x in fit["folds"]),fit
print("Arc tuning score, rejection, grid and synthetic identification PASS")
