"""Conservative, host-only Arc Geometry experiment scoring and identification.
No automatic START and no controller or Flash writes in this module.
"""
from __future__ import annotations
import argparse
import json
import math
import statistics as st
from pathlib import Path
from arc_diag_analysis import events, read_csv, number, odometry, wrap, save_csv

# Fixed-point tenths of mm. A small staged grid; no untested extrapolation.
BASE = (35,25,70)
GRID = (BASE,(35,25,80),(35,25,90),(30,25,70),(30,25,80),(30,25,90))
REPEATS = 3
KEYS = ("entry10","chain10","exit10")
CONFIG = ("mode","size","end_mode","speed_pps","fast_pps","gx1","gy1","gx2","gy2","lr","rr","pwm_max")

def frame(p):
    p=tuple(p)
    if p not in GRID: raise ValueError("outside approved geometry grid")
    return ("jT"+"".join(f"{v:02d}" for v in p)+";").encode("ascii")

def params(fields):
    return tuple(int(fields[k]) for k in KEYS)

def rms(a):
    return math.sqrt(st.mean(x*x for x in a)) if a else None

def score(base):
    base=Path(base)
    ev=events(base)
    start=ev.get("START",[{}])[-1]
    result=ev.get("RESULT",[{}])[-1]
    tune=ev.get("ARC_TUNE_RUN",[{}])[-1]
    origin=ev.get("ARC_DIAG_RUN",[{}])[-1]
    arcs=ev.get("ARC_SUMMARY",[])
    p=None
    try:p=params(tune)
    except (ValueError,KeyError):pass
    out=dict(run=base.name,params=p,mode=start.get("mode"),level=origin.get("level"),
             config=[start.get(k) for k in CONFIG],reason=result.get("reason","MISSING_RESULT"),
             route=[[a.get(k) for k in ("x","y","h_in45","h_out45","turn")] for a in arcs],
             arcs=len(arcs),eligible=False,cost=None,metrics={},proxies_only=True,run_id=origin.get("run"))
    if out["reason"]!="DONE":return out
    if out["mode"]!="3" or origin.get("level")!="3" or not arcs:
        out["reason"]="NOT_MODE3_LEVEL3";return out
    tagged=p in GRID and tune.get("grid")=="1"
    try:
        tr=json.loads(base.with_suffix(".arc_transfer.json").read_text(encoding="utf-8"))
        if not tr.get("transfer_ok") or not tr.get("capture_complete") or int(tr["run"])!=int(origin["run"]):
            raise ValueError("trace incomplete")
        if tagged:
            debug=read_csv(base.with_suffix(".arc_debug.csv"))
            transition=read_csv(base.with_suffix(".arc_transition.csv"))
            if len(debug)!=int(tr["expected_debug"]) or len(transition)!=int(tr["expected_transition"]) or not debug or not transition:
                raise ValueError("trace CSV missing or truncated")
            if len({r["index"] for r in debug})!=len(debug) or len({(r["window"],r["index"]) for r in transition})!=len(transition):
                raise ValueError("duplicate trace samples")
        if result.get("locked")!="1" or any(int(result[k])!=0 for k in ("drops","ev_drops","arc_sum_drops")):
            raise ValueError("loss or unlocked")
        if any(a.get("result")!="DONE" or a.get("geom_valid")!="1" or a.get("offset_valid")!="1" or a.get("pose_ok")!="1" for a in arcs):
            raise ValueError("invalid arc geometry")
        if [int(a["id"]) for a in arcs]!=list(range(1,len(arcs)+1)):raise ValueError("missing arcs")
        if any(v is None for v in out["config"]):raise ValueError("missing run config")
        if start.get("end_mode")=="1" and (result.get("x"),result.get("y"))!=("0","0"):raise ValueError("not returned to origin")
        out["steps"]=int(result["steps"])
        yaw=[float(a["yaw_end_err_cd"])/100 for a in arcs]
        gz=[float(a["gz_out_d10"])/10 for a in arcs]
        fwd=[float(a["fwd10"])/10-180 for a in arcs]
        lost=[(float(a["raw10"])-float(a["applied10"]))/10 for a in arcs]
        # L90,L45,L0,R0,R45,R90. Use only wall-present sides; ADC is NOT distance.
        near=[]
        for a in arcs:
            ir=list(map(int,a["ir_out"].split(":"))); mask=int(a["wall_out"])
            if len(ir)!=6 or not all(0<=v<=4095 for v in ir):raise ValueError("IR range")
            if max(ir[2],ir[3])>=3900:raise ValueError("side IR near saturation; review clearance")
            if mask&1:near.append(max(0,ir[2]/float(start["lr"])-1))
            if mask&2:near.append(max(0,ir[3]/float(start["rr"])-1))
        if not near:raise ValueError("no wall-observed endpoints")
        metrics=dict(yaw_rms_deg=rms(yaw),gyro_rms_dps=rms(gz),forward_rms_mm=rms(fwd),
                     offset_lost_rms_mm=rms(lost),ir_near_mean=st.mean(near),ir_near_max=max(near),
                     ir_wall_samples=len(near),distance_limit_fraction=st.mean(int(a["exit_reason"])==2 for a in arcs),
                     mean_arc_ms=st.mean((int(a["end_us"])-int(a["start_us"]))%2**32/1000 for a in arcs))
        if not all(math.isfinite(v) for v in metrics.values()):raise ValueError("nonfinite")
        # Fixed dimensionless scales; do not reward going faster at the expense of pose.
        cost=(.25*metrics["yaw_rms_deg"]/1.5+.25*metrics["gyro_rms_dps"]/45+
              .20*metrics["forward_rms_mm"]/5+.15*metrics["offset_lost_rms_mm"]/3+
              .15*metrics["ir_near_mean"]/2)
        out.update(eligible=tagged,cost=cost,metrics=metrics)
        if not tagged:out["reason"]="LEGACY_DESCRIPTIVE_ONLY"
    except (KeyError,ValueError,TypeError,ZeroDivisionError,OverflowError,OSError) as exc:
        out["reason"]="INVALID_EVIDENCE: "+str(exc)
    return out

def shadow(base):
    """Endpoint estimates in the local odometry frame; no claimed map ground truth."""
    base=Path(base); ev=events(base)
    rows=odometry(read_csv(base),number(ev.get("ARC_DIAG_RUN",[{}])[-1],"north_yaw_cd"))
    out=[]
    for a in ev.get("ARC_SUMMARY",[]):
        t=number(a,"end_us")
        if t is None:continue
        t/=1000
        pair=next(((x,y) for x,y in zip(rows,rows[1:]) if x["ms"]<=t<=y["ms"] and not y["gap"]),None)
        pose={}
        if pair:
            x,y=pair; q=(t-x["ms"])/(y["ms"]-x["ms"])
            pose={k:x[k]+q*(y[k]-x[k]) for k in ("x_mm","y_mm")}
            pose["heading_deg"]=wrap(x["heading_deg"]+q*wrap(y["heading_deg"]-x["heading_deg"]))
        # Approximate corridor coordinates, assuming first odometry sample at
        # (0,0) center. This is not a measured maze-frame pose.
        cx,cy,hin,hout=(number(a,k) for k in ("x","y","h_in45","h_out45"))
        if pose and all(v is not None for v in (cx,cy,hin,hout)) and hin in (0,2,4,6) and hout in (0,2,4,6) and a.get("path")=="0":
            hi=math.radians(hin*45);ho=math.radians(hout*45)
            dx=pose["x_mm"]-180*(cx+math.sin(hi));dy=pose["y_mm"]-180*(cy+math.cos(hi))
            pose["estimated_progress_mm"]=dx*math.sin(ho)+dy*math.cos(ho)
            pose["estimated_cross_track_mm"]=dx*math.cos(ho)-dy*math.sin(ho)
        f=number(a,"fwd10"); raw=number(a,"raw10"); applied=number(a,"applied10"); capped=number(a,"clamp10")
        out.append(dict(arc_id=a.get("id"),ms=t,**pose,forward_residual_mm=f/10-180 if f is not None and a.get("geom_valid")=="1" else None,
                        unretained_offset_mm=(raw-applied)/10 if raw is not None and applied is not None and a.get("offset_valid")=="1" else None,
                        raw_offset_mm=raw/10 if raw is not None and a.get("offset_valid")=="1" else None,
                        clamped_offset_mm=capped/10 if capped is not None and a.get("offset_valid")=="1" else None,
                        applied_offset_mm=applied/10 if applied is not None and a.get("offset_valid")=="1" else None,
                        clamp_loss_mm=(raw-capped)/10 if raw is not None and capped is not None and a.get("offset_valid")=="1" else None,
                        quantization_loss_mm=(capped-applied)/10 if capped is not None and applied is not None and a.get("offset_valid")=="1" else None,
                        lateral_input_mm=number(a,"lat10")/10 if a.get("lat_valid")=="1" and number(a,"lat10") is not None else None,
                        heading_error_deg=number(a,"yaw_end_err_cd",0)/100,
                        pose_valid=int(bool(pair))))
    if out:save_csv(base.with_suffix(".arc_pose_shadow.csv"),out,list(dict.fromkeys(k for r in out for k in r)))
    return out

def select_next(records):
    """One session, three repeats per candidate. Never mix routes or ignore failed trials."""
    if not records:return dict(state="next",params=BASE,completed=0,total=len(GRID)*REPEATS)
    first=records[0]; cfg=first["config"]; route=first["route"]; steps=first.get("steps")
    if tuple(first.get("params") or ())!=BASE:
        return dict(state="blocked",reason="session must start at baseline")
    if len({r["run"] for r in records})!=len(records):
        return dict(state="blocked",reason="duplicate run evidence")
    groups={p:[] for p in GRID}
    for r in records:
        p=tuple(r.get("params") or ())
        if not r.get("eligible") or r["config"]!=cfg or r["route"]!=route or r.get("steps")!=steps or p not in groups:
            return dict(state="blocked",reason="failed/invalid or changed route: "+r["run"]+" "+r["reason"])
        if p!=BASE and len(groups[BASE])<REPEATS:
            return dict(state="blocked",reason="baseline not complete")
        if p!=BASE:
            baseline=[q["metrics"] for q in records if tuple(q.get("params") or ())==BASE and q.get("eligible")]
            nmin=min(q["ir_wall_samples"] for q in baseline)
            if r["metrics"]["ir_wall_samples"]<0.8*nmin:
                return dict(state="blocked",reason="wall observation coverage decreased: "+r["run"])
            if r["metrics"]["ir_near_max"]>max(q["ir_near_max"] for q in baseline)+0.5:
                return dict(state="blocked",reason="worsened IR proximity proxy: "+r["run"])
        groups[p].append(r["cost"])
    ranks=sorted((dict(params=p,mean=st.mean(v),std=st.stdev(v) if len(v)>1 else None,n=len(v)) for p,v in groups.items() if len(v)>=REPEATS),key=lambda x:x["mean"])
    for p in GRID:
        if len(groups[p])<REPEATS:
            return dict(state="next",params=p,completed=len(records),total=len(GRID)*REPEATS,ranks=ranks)
    return dict(state="complete",best=ranks[0],ranks=ranks,completed=len(records),total=len(GRID)*REPEATS)

def identify(bases):
    """Fit discrete first-order rate response with delay on contiguous 1kHz arc-only windows.
    Uses measured command, not an independent plant excitation; held-out whole runs.
    """
    runs=[]
    for base in bases:
        base=Path(base)
        try:
            tr=json.loads(base.with_suffix(".arc_transfer.json").read_text(encoding="utf-8"))
            if not tr.get("transfer_ok"):continue
        except (OSError,ValueError):continue
        windows={}
        for r in read_csv(base.with_suffix(".arc_transition.csv")):
            windows.setdefault(r["window"],[]).append(r)
        seg=[]
        for rr in windows.values():
            cur=[]; prev=None
            for r in rr:
                t=number(r,"timestamp_us"); u=number(r,"w_cmd_d10"); y=number(r,"gz_d10")
                aid=number(r,"arc_id",0); flags=int(number(r,"flags",0))
                valid=t is not None and u is not None and y is not None and aid>0 and flags&16 and 1<=number(r,"phase",0)<=5
                if not valid or (prev and (aid!=prev[1] or not 800<=t-prev[0]<=1200)):
                    if len(cur)>=35:seg.append(cur)
                    cur=[]
                if valid:cur.append((u/10,y/10));prev=(t,aid)
                else:prev=None
            if len(cur)>=35:seg.append(cur)
        if seg:runs.append((base.name,seg))
    if len(runs)<2:return dict(status="insufficient independent runs",runs=len(runs))
    # y[k+1]=a*y[k]+b*u[k-d]; no intercept (zero rate equilibrium).
    def samples(rr,d):
        return [(s[k][1],s[k-d][0],s[k+1][1]) for _,ss in rr for s in ss for k in range(d,len(s)-1)]
    def fit(rr):
        best=None
        for d in range(0,21):
            v=samples(rr,d)
            if len(v)<100:continue
            xx=sum(x*x for x,u,y in v);uu=sum(u*u for x,u,y in v);xu=sum(x*u for x,u,y in v)
            xy=sum(x*y for x,u,y in v);uy=sum(u*y for x,u,y in v)
            det=xx*uu-xu*xu
            if det<=1e-8:continue
            a=(xy*uu-uy*xu)/det;b=(uy*xx-xy*xu)/det
            if not 0<a<.9999 or b<=0:continue
            err=rms([y-a*x-b*u for x,u,y in v])
            if best is None or err<best[0]:best=(err,d,a,b)
        return best
    folds=[]
    for i,(name,_) in enumerate(runs):
        f=fit(runs[:i]+runs[i+1:])
        if not f:continue
        err,d,a,b=f;v=samples([runs[i]],d)
        if not v:continue
        rollout=[];persistence=[]
        for seg in runs[i][1]:
            # Initialize measured rate once after input-delay history.
            yp=seg[d][1]
            for k in range(d,len(seg)-1):
                yp=a*yp+b*seg[k-d][0]
                rollout.append(seg[k+1][1]-yp)
                persistence.append(seg[k+1][1]-seg[k][1])
        folds.append(dict(held_out=name,delay_ms=d,T_ms=-1/math.log(a),gain=b/(1-a),
                          train_rmse=err,test_rmse=rms([y-a*x-b*u for x,u,y in v]),
                          persistence_rmse=rms(persistence),rollout_rmse=rms(rollout),n=len(v)))
    return dict(status="exploratory_only" if folds else "no stable positive fit",runs=len(runs),folds=folds,
                limitations="Closed-loop selected transition windows, approximately 1 ms grid. Rollout is on recorded inputs only, not a new closed-loop trajectory or clearance prediction. No automatic controller synthesis.")

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("paths",nargs="+",type=Path)
    p.add_argument("--identify",action="store_true")
    args=p.parse_args()
    bases=[q for path in args.paths for q in (sorted(path.glob("*.csv")) if path.is_dir() else [path]) if q.with_suffix(".events.txt").exists()]
    if args.identify:print(json.dumps(identify(bases),indent=2));return
    for base in bases:
        s=score(base);points=shadow(base)
        if points:
            try:
                import matplotlib
                matplotlib.use("Agg")
                import matplotlib.pyplot as plt
                fig,axes=plt.subplots(3,1,figsize=(9,8),sharex=True)
                for ax,keys in zip(axes,(("forward_residual_mm","unretained_offset_mm"),
                                         ("estimated_cross_track_mm","lateral_input_mm"),("heading_error_deg",))):
                    for key in keys:
                        xy=[(int(r["arc_id"]),r[key]) for r in points if r.get(key) is not None and r.get("arc_id") is not None]
                        if xy:ax.plot(*zip(*xy),".-",label=key)
                    if ax.lines:ax.legend()
                    ax.grid(alpha=.25)
                axes[-1].set_xlabel("Arc ID")
                fig.suptitle("Shadow pose proxies (not ground truth)")
                fig.tight_layout()
                fig.savefig(base.with_suffix(".arc_tune_pose.png"),dpi=130)
                plt.close(fig)
            except ImportError:pass
        base.with_suffix(".arc_tune_score.json").write_text(json.dumps(s,indent=2),encoding="utf-8")
        print(json.dumps(s))
if __name__=="__main__":main()
