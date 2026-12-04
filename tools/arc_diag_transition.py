"""V3 supervised fault-aware transition search. No motor commands."""
from __future__ import annotations
import argparse,json,statistics as st
from pathlib import Path
from arc_diag_analysis import events,read_csv,save_csv,number
from arc_diag_tuning import BASE,params,shadow,score as legacy_score
GRID=tuple((35,c,e) for c in (25,35,45) for e in (70,80,90) if c+e<=125)
DIRECT_EXIT10=(35,25,100)
REPEATS=3
MAX_TRIALS=len(GRID)*REPEATS
MOTION_FAULTS={"ARC_EXIT_POSE","ARC_YAW_LIMIT"}
CFG_KEYS=("entry10","exit10","speed10","w10","alpha","kp100","kg100","kh100","pwm","chained")
FIXED_PROFILE=(3350,2800,6000,1350,55,900,1000)

def preflight(p):
    p=tuple(p)
    if p not in GRID and p!=DIRECT_EXIT10:raise ValueError("outside V3 transition envelope")
    added=(p[1]-25+p[2]-70)/10
    return dict(extra_mm=added,nominal_remaining_mm=7.1-added,limitation="Nominal 93.1 - 86 mm budget, NOT physical clearance.")
def frame(p):
    preflight(p)
    return ("jT"+"".join(f"{v:02d}" for v in p)+";").encode("ascii")

def transitions(arcs):
    out=[]
    for prev,a in zip(arcs,arcs[1:]):
        try:
            gap=int(a["gap_us"])/1000
            if not 0<=gap<=100 or int(a["id"])!=int(prev["id"])+1:continue
            if prev["result"]!="DONE" or prev["path"]!="0" or a["path"]!="0" or prev["h_out45"]!=a["h_in45"]:continue
            dx,dy=((0,1),(1,0),(0,-1),(-1,0))[int(prev["h_in45"])//2]
            if (int(a["x"]),int(a["y"]))!=(int(prev["x"])+dx,int(prev["y"])+dy):continue
            ex=float(prev["exit_ms"]);en=float(a["entry_ms"])
            ir=list(map(int,prev["ir_out"].split(":")));ir2=list(map(int,a["ir_in"].split(":")))
            row=dict(from_arc=int(prev["id"]),to_arc=int(a["id"]),exit_ms=ex,gap_ms=gap,entry_ms=en,
                     transition_ms=ex+gap+en,exit_gz_dps=float(prev["gz_out_d10"])/10,entry_gz_dps=float(a["gz_in_d10"])/10,
                     previous_wall=int(prev["wall_out"]),next_wall=int(a["wall_in"]),
                     previous_offset_lost_mm=(float(prev["raw10"])-float(prev["applied10"]))/10 if prev["offset_valid"]=="1" else None)
            for name,k in (("l0",2),("r0",3),("l45",1),("r45",4)):
                row[name+"_exit"]=ir[k];row[name+"_entry"]=ir2[k];row[name+"_delta"]=ir2[k]-ir[k]
            out.append(row)
        except (KeyError,ValueError,TypeError,IndexError):continue
    return out

def trend(arcs,links):
    linked={(r["from_arc"],r["to_arc"]) for r in links};out=[]
    for i,a in enumerate(arcs):
        for b in arcs[i+1:i+4]:
            try:
                ai,bi=int(a["id"]),int(b["id"])
                if not all((k,k+1) in linked for k in range(ai,bi)):break
                if a["turn"]!=b["turn"] or a["wall_out"]!=b["wall_out"] or a["wall_out"]=="0":continue
                x=list(map(int,a["ir_out"].split(":")));y=list(map(int,b["ir_out"].split(":")))
                row=dict(from_arc=ai,to_arc=bi,turn=int(a["turn"]),wall=int(a["wall_out"]))
                for name,k in (("l0",2),("r0",3),("l45",1),("r45",4)):
                    row[name+"_from"]=x[k];row[name+"_to"]=y[k];row[name+"_delta"]=y[k]-x[k]
                out.append(row);break
            except (KeyError,ValueError,IndexError):continue
    return out

def arc_metrics(arcs):
    out=[]
    for a in arcs:
        n=lambda k:number(a,k)
        valid=a.get("offset_valid")=="1"
        raw,capped,applied=(n(k) for k in ("raw10","clamp10","applied10"))
        r=dict(arc_id=a.get("id"),x=a.get("x"),y=a.get("y"),turn=a.get("turn"),
               result=a.get("result"),pose_ok=a.get("pose_ok"),exit_reason=a.get("exit_reason"),
               start_fwd_mm=n("start_fwd10")/10 if n("start_fwd10") is not None else None,
               forward_residual_mm=n("fwd10")/10-180 if a.get("geom_valid")=="1" and n("fwd10") is not None else None,
               yaw_error_deg=n("yaw_end_err_cd")/100 if n("yaw_end_err_cd") is not None else None,
               gyro_exit_dps=n("gz_out_d10")/10 if n("gz_out_d10") is not None else None,
               offset_valid=valid,raw_mm=raw/10 if valid and raw is not None else None,
               capped_mm=capped/10 if valid and capped is not None else None,
               applied_mm=applied/10 if valid and applied is not None else None,
               clamp_loss_mm=(raw-capped)/10 if valid and raw is not None and capped is not None else None,
               quantization_loss_mm=(capped-applied)/10 if valid and capped is not None and applied is not None else None)
        try:
            ir=list(map(int,a["ir_out"].split(":")))
            r.update(l0=ir[2],r0=ir[3],l45=ir[1],r45=ir[4],wall=a["wall_out"])
        except (KeyError,ValueError,IndexError):pass
        out.append(r)
    return out

def score(base):
    base=Path(base);ev=events(base);arcs=ev.get("ARC_SUMMARY",[])
    start=ev.get("START",[{}])[-1];res=ev.get("RESULT",[{}])[-1]
    tune=ev.get("ARC_TUNE_RUN",[{}])[-1];origin=ev.get("ARC_DIAG_RUN",[{}])[-1]
    old=legacy_score(base);report=dict(old,metrics=dict(old["metrics"]))
    links=transitions(arcs);trends=trend(arcs,links)
    report.update(eligible=False,evidence_valid=False,motion_fault=False,
                  plan=[tune.get(k) for k in ("route_crc","route_n","goal_steps")],
                  transitions=links,ir_trends=trends,arc_metrics=arc_metrics(arcs),raw_result=res.get("reason","MISSING_RESULT"),
                  version=tune.get("grid"),cost=None)
    report["metrics"].update(transition_count=len(links),transition_mean_ms=st.mean(r["transition_ms"] for r in links) if links else None)
    if tune.get("grid")!="3" or tune.get("armed")!="1":
        report["reason"]="NOT_V3_TRIAL";return report
    try:
        p=params(tune);preflight(p)
        if tune.get("profile")!="1" or start.get("mode")!="3" or origin.get("level")!="3" or int(start["fast_pps"])<4500 or start["speed_pps"]!=start["fast_pps"]:raise ValueError("wrong speed/profile")
        if any(v is None for v in report["config"]+report["plan"]) or int(tune["route_n"])<=0:raise ValueError("missing config/plan")
        if not arcs or [int(a["id"]) for a in arcs]!=list(range(1,len(arcs)+1)):raise ValueError("missing summaries")
        if res.get("locked")!="1" or any(int(res[k])!=0 for k in ("drops","ev_drops","arc_sum_drops")):raise ValueError("loss or unlocked")
        perf=ev.get("ARC_PERF",[{}])[-1]
        if any(int(perf[k])!=0 for k in ("interval_gt1500","tx_drop","rx_ore","rx_overflow")):raise ValueError("timing or UART loss")
        tr=json.loads(base.with_suffix(".arc_transfer.json").read_text(encoding="utf-8"))
        if tr.get("transfer_ok") is not True or tr.get("capture_complete") is not True or int(tr["run"])!=int(origin["run"]):raise ValueError("incomplete transfer")
        for suffix,key,unique in ((".arc_debug.csv","expected_debug",("index",)),(".arc_transition.csv","expected_transition",("window","index"))):
            rows=read_csv(base.with_suffix(suffix))
            if not rows or len(rows)!=int(tr[key]) or len({tuple(r[k] for k in unique) for r in rows})!=len(rows):raise ValueError("missing or duplicate trace rows")
        cfgs=[]
        for a in arcs:
            cfg=tuple(map(int,a["cfg"].split(":")))
            if len(cfg)!=10 or cfg[-1] not in (0,1) or cfg[:2]!=(p[1] if cfg[-1] else p[0],p[2]) or cfg[2:9]!=FIXED_PROFILE or a["kind"]!="1" or a["path"]!="0":raise ValueError("effective profile mismatch")
            cfgs.append(dict(zip(CFG_KEYS,cfg)))
            ir=list(map(int,a["ir_out"].split(":")))
            if len(ir)!=6 or not all(0<=v<=4095 for v in ir):raise ValueError("invalid IR")
        report["effective"]=cfgs;report["steps"]=int(res["steps"])
        report["evidence_valid"]=True;report["motion_fault"]=res["reason"] in MOTION_FAULTS;report["reason"]=res["reason"]
        if res["reason"]!="DONE":return report
        if start["end_mode"]!="0" and (res.get("x"),res.get("y"),res.get("dir"))!=("0","0","0"):raise ValueError("not returned to start (reported grid)")
        if any(a["result"]!="DONE" or a["pose_ok"]!="1" or a["geom_valid"]!="1" or a["offset_valid"]!="1" for a in arcs):raise ValueError("invalid successful arc")
        if not links or not any(c["chained"] for c in cfgs):raise ValueError("no chained-arc evidence")
        if old["cost"] is None:raise ValueError(old["reason"])
        report["cost"]=old["cost"];report["eligible"]=True
    except (KeyError,ValueError,TypeError,IndexError,ZeroDivisionError,OverflowError,OSError) as exc:
        report.update(eligible=False,evidence_valid=False,motion_fault=False,reason="INVALID_EVIDENCE: "+str(exc),cost=None)
    return report

def direct_next(records):
    """Fixed 10 mm experimental session, no candidate ranking or auto START.
    Compare only descriptive metrics across executed-route variants.
    """
    meta=dict(completed=len(records),total=3,ranks=[],rejected=[],review_required=False,stage=1)
    if records:
        first=records[0]
        if len({r["run"] for r in records})!=len(records):return dict(state="blocked",reason="duplicate evidence",**meta)
        for r in records:
            if tuple(r.get("params") or ())!=DIRECT_EXIT10 or not r.get("eligible") or r["config"]!=first["config"] or r["plan"]!=first["plan"]:
                return dict(state="blocked",reason="direct trial fault, invalid evidence or changed config/plan: "+r["run"]+" "+r["reason"],**meta)
        # Keep route variation visible, do not pretend it is matched evidence.
        meta["executed_route_variants"]=len({json.dumps([r["route"],r["steps"]]) for r in records})
    if len(records)>=3:return dict(state="direct_complete",**meta)
    return dict(state="next",params=DIRECT_EXIT10,**meta)

def select_next(records):
    if not records:return dict(state="next",params=BASE,completed=0,total=MAX_TRIALS,ranks=[],rejected=[],review_required=False)
    cfg=records[0]["config"];plan=records[0]["plan"]
    if tuple(records[0].get("params") or ())!=BASE:return dict(state="blocked",reason="start with baseline")
    if len({r["run"] for r in records})!=len(records):return dict(state="blocked",reason="duplicate evidence")
    groups={p:[] for p in GRID};failed={};route=None;steps=None;ref=None
    for r in records:
        p=tuple(r.get("params") or ())
        if p not in groups or not r.get("evidence_valid") or r["config"]!=cfg or r["plan"]!=plan:
            return dict(state="blocked",reason="invalid evidence or changed plan/config: "+r["run"]+" "+r["reason"])
        if p in failed:return dict(state="blocked",reason="repeated excluded candidate: "+r["run"])
        if r.get("motion_fault"):
            failed[p]=r["reason"];continue
        if not r.get("eligible"):return dict(state="blocked",reason="non-motion fault or invalid trial: "+r["run"]+" "+r["reason"])
        if route is None:route=r["route"];steps=r["steps"];ref=r["metrics"]
        elif r["route"]!=route or r["steps"]!=steps:return dict(state="blocked",reason="changed executed route: "+r["run"])
        if r["metrics"]["ir_wall_samples"]<.8*ref["ir_wall_samples"] or r["metrics"]["ir_near_max"]>ref["ir_near_max"]+.5:
            failed[p]="PROXIMITY_OR_COVERAGE_REGRESSION";continue
        groups[p].append(r["cost"])
    ranks=sorted((dict(params=p,mean=st.mean(v),std=st.stdev(v),robust_cost=st.mean(v)+0.5*st.stdev(v),n=len(v),faults=0) for p,v in groups.items() if p not in failed and len(v)>=REPEATS),key=lambda r:r["robust_cost"])
    meta=dict(completed=len(records),total=MAX_TRIALS,ranks=ranks,rejected=[dict(params=p,reason=v) for p,v in failed.items()],review_required=tuple(records[-1]["params"]) in failed)
    stage1=[p for p in GRID if p[1]==25]
    for p in stage1:
        if p not in failed and len(groups[p])<REPEATS:return dict(state="next",params=p,stage=1,**meta)
    # Anchor stage 2 to the best *stage 1* result, not to changing stage 2 ranks.
    first=[r for r in ranks if r["params"][1]==25]
    best_exit=first[0]["params"][2] if first else None
    stage2=sorted((p for p in GRID if p[1]!=25),key=lambda p:(abs(p[2]-(best_exit or 80)),p[1],p[2]))
    if best_exit is not None:stage2=[p for p in stage2 if abs(p[2]-best_exit)<=10]
    for p in stage2:
        if p not in failed and len(groups[p])<REPEATS:return dict(state="next",params=p,stage=2,**meta)
    if not ranks:return dict(state="no_feasible",reason="No candidate completed three valid repeats",**meta)
    return dict(state="complete",best=ranks[0],**meta)

def write_report(base):
    base=Path(base);r=score(base);shadow(base)
    for key,suffix in (("transitions",".arc_transition_metrics.csv"),("ir_trends",".arc_ir_trends.csv"),("arc_metrics",".arc_transition_arcs.csv")):
        rows=r[key]
        if rows:save_csv(base.with_suffix(suffix),rows,list(dict.fromkeys(k for row in rows for k in row)))
    if r.get("effective"):
        rows=[dict(arc_id=i+1,**v) for i,v in enumerate(r["effective"])]
        save_csv(base.with_suffix(".arc_effective_config.csv"),rows,list(rows[0]))
    base.with_suffix(".arc_tune_v3.json").write_text(json.dumps(r,indent=2),encoding="utf-8")
    if r["transitions"]:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            links=r["transitions"];arcs=r["arc_metrics"]
            labels=[f'{v["from_arc"]}->{v["to_arc"]}' for v in links]
            fig,ax=plt.subplots(4,1,figsize=(10,10))
            ex=[v["exit_ms"] for v in links];gap=[v["gap_ms"] for v in links]
            ax[0].bar(labels,ex,label="Exit");ax[0].bar(labels,gap,bottom=ex,label="Gap")
            ax[0].bar(labels,[v["entry_ms"] for v in links],bottom=[a+b for a,b in zip(ex,gap)],label="Next entry")
            ax[0].set_ylabel("ms")
            for k in ("exit_gz_dps","entry_gz_dps"):ax[1].plot(labels,[abs(v[k]) for v in links],".-",label=k)
            ax[1].set_ylabel("abs gyro (deg/s)")
            for a,keys in zip(ax[2:],(("l0","r0"),("l45","r45"))):
                for k in keys:
                    pts=[(int(v["arc_id"]),v[k]) for v in arcs if v.get(k) is not None]
                    if pts:a.plot(*zip(*pts),".-",label=k)
                a.set_ylabel("ADC")
            for a in ax:
                if a.lines or a.containers:a.legend()
                a.grid(alpha=.25)
            ax[-1].set_xlabel("Arc ID")
            fig.suptitle("Short arc transitions and raw IR proxies")
            fig.tight_layout();fig.savefig(base.with_suffix(".arc_transition_metrics.png"),dpi=130);plt.close(fig)
        except ImportError:pass
    return r

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("paths",nargs="+",type=Path);args=p.parse_args()
    for base in args.paths:print(json.dumps(write_report(base)))
