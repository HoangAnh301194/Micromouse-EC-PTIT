#!/usr/bin/env python3
"""Compare global phase bank against a conservative encoder-constrained phase lock.
Only manual held-out sweeps have nominal lateral labels. No motor changes.
Parameters are provisional, not tuned on the held-out folds.
"""
import argparse
from collections import deque
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pandas as pd
from diagonal_phase_alignment import align, grid_run
from diagonal_lut_builder import build, PERIOD, CHANNELS
from diagonal_lut_benchmark import Model, test_rows, choose_offset, proxy_phase
from diagonal_native_replay import quantized
from diagonal_fusion_replay import variance

ROOT=Path(__file__).resolve().parents[1]
BASE=ROOT/"results/diagonal_calibration"
P64=np.arange(64)*PERIOD/64
PARAMS=dict(window_mm=80,window_count=48,warmup_mm=40,phase_margin=.03,
            offset_margin=.10,residual=3.,max_disagreement_mm=12.,
            step_mm=12.,relock_mm=40.,relock_consistency_mm=8.)

def circ(x):
    return (x+PERIOD/2)%PERIOD-PERIOD/2

def measurement(m,y,s,j):
    phase=float((s+P64[j])%PERIOD)
    _,_,cost,std=m.costs(y,phase)
    z,om,res=choose_offset(cost[0],std[0])
    return phase,z,om,res

class Tracker:
    def __init__(self,m,guard):
        self.m=m;self.guard=guard;self.hist=deque();self.total=np.zeros(64)
        self.start=None;self.lock=None;self.adjust_s=-np.inf
        self.relock_start=None;self.relock_j=None
        self.ey=0.;self.P=36.;self.last_valid=None;self.last_origin=None
    def predict(self,dy,ds,dt):
        self.ey+=dy;self.P+=.04*abs(ds)+.02*dt
    def step(self,s,y):
        if self.start is None:self.start=s
        h,_=self.m.lookup(s+P64)
        c=np.mean(((np.log1p(y)-np.log1p(h[:,::10,:]))/.15)**2,axis=-1).min(axis=1)
        while self.hist and (len(self.hist)>=48 or s-self.hist[0][0]>80):
            self.total-=self.hist.popleft()[1]
        self.hist.append((s,c));self.total+=c
        avg=self.total/len(self.hist)
        j=int(np.argmin(avg))
        far=abs(circ(P64-P64[j]))>=10.
        pm=float(avg[far].min()-avg[j])
        gp,gz,gom,gres=measurement(self.m,y,s,j)
        global_ok=s-self.start>=40 and pm>=.03 and gom>=.10 and gres<=3.
        rejected=False;relocked=False
        if not self.guard:
            selected=j
        elif self.lock is None:
            if global_ok:self.lock=j;self.adjust_s=s
            selected=j
        else:
            d=float(circ(P64[j]-P64[self.lock]))
            if abs(d)<=PARAMS["max_disagreement_mm"]:
                self.relock_start=None;self.relock_j=None
                if global_ok and abs(d)>1 and s-self.adjust_s>=PARAMS["step_mm"]:
                    self.lock=(self.lock+(1 if d>0 else -1))%64
                    self.adjust_s=s
            else:
                rejected=True
                if not global_ok:
                    self.relock_start=None;self.relock_j=None
                elif self.relock_j is None or abs(circ(P64[j]-P64[self.relock_j]))>PARAMS["relock_consistency_mm"]:
                    self.relock_j=j;self.relock_start=s
                elif s-self.relock_start>=PARAMS["relock_mm"]:
                    self.lock=j;self.adjust_s=s;self.relock_start=None;self.relock_j=None
                    relocked=True
                    # Relock sample is diagnostic only; next coherent sample may update.
            selected=self.lock
        phi,z,om,res=measurement(self.m,y,s,selected)
        far=abs(circ(P64-P64[selected]))>=10.
        margin=float(avg[far].min()-avg[selected])
        valid=s-self.start>=40 and margin>=.03 and om>=.10 and res<=3. and not rejected
        if self.guard:valid=valid and self.lock is not None
        if valid:
            R=variance(SimpleNamespace(phase_margin=margin,offset_margin=om,std_residual=res))
            K=float(np.clip(self.P/(self.P+R),.03,.65))
            self.ey+=K*np.clip(z-self.ey,-3*np.sqrt(self.P+R),3*np.sqrt(self.P+R))
            self.P=(1-K)**2*self.P+K*K*R
            self.last_valid=s
        origin=float(P64[selected])
        jump=float(circ(origin-self.last_origin)) if self.last_origin is not None else 0.
        self.last_origin=origin
        return dict(phase_mm=phi,origin_mm=origin,jump_mm=jump,estimate_mm=self.ey,
                    ir_mm=z,valid=bool(valid),phase_margin=margin,offset_margin=om,residual=res,
                    guard_reject=rejected,relocked=relocked,
                    age_mm=s-self.last_valid if self.last_valid is not None else np.nan)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,default=BASE/"phase_guard")
    a=p.parse_args()
    d=pd.read_csv(BASE/"preprocessing/resampled.csv")
    raw=pd.read_csv(BASE/"preprocessing/raw_all.csv")
    raw=raw[raw.valid_row.astype(str).str.lower().isin(["true","1"])]
    raw=raw[np.isfinite(raw[["ms","s_mm","yaw_deg"]]).all(axis=1)]
    full={rid:g for rid,g in d.groupby("run_id") if grid_run(g) is not None and g.dir_physical.iloc[0]==0}
    records=[]
    for rid,g in full.items():
        train=pd.concat([v for k,v in full.items() if k!=rid],ignore_index=True)
        assert rid not in set(train.run_id)
        _,al,_,refid=align(train)
        lut,_=build(pd.concat(al,ignore_index=True))
        lut,_=quantized(lut);m=Model(lut,CHANNELS)
        shift,_=proxy_phase(g,train,refid)
        r=raw[raw.run_id==rid].sort_values("ms",kind="stable")
        samples={float(row.ms):y for row,s,y in test_rows(r,CHANNELS)}
        for scenario in ("nominal","geometry_stress"):
            trackers={k:Tracker(m,k=="guarded") for k in ("global","guarded")}
            prev=r.iloc[0]
            for row in r.itertuples():
                s=float(row.s_mm);ds=s-float(prev.s_mm);dt=(row.ms-prev.ms)/1000
                mid=prev.yaw_deg+.5*((row.yaw_deg-prev.yaw_deg+180)%360-180)
                dy=ds*np.sin(np.deg2rad(mid))
                for t in trackers.values():t.predict(dy,ds,dt)
                prev=row
                if row.ms not in samples:continue
                y=np.asarray(samples[row.ms],float).copy()
                # Deliberate out-of-distribution channel/gain corruption;
                # not a physical model of PLA or a measured high-speed shift.
                if scenario=="geometry_stress" and 180<=s<260:
                    y=np.clip(y*np.array([1.8,.55,1.8,.55]),0,4094)
                for method,t in trackers.items():
                    o=t.step(s,y)
                    records.append(dict(run_id=rid,scenario=scenario,method=method,s_mm=s,
                        nominal_mm=float(g.offset_mm.iloc[0]),ms=row.ms,
                        proxy_err_mm=float(circ(o["phase_mm"]-(s-shift))) if shift is not None else np.nan,**o))
        print(rid,flush=True)
    d=pd.DataFrame(records)
    assert len(full)==20 and len(d)>0
    a.out.mkdir(parents=True,exist_ok=True)
    d.to_csv(a.out/"replay.csv.gz",index=False,compression="gzip")
    rows=[]
    for (scenario,method,rid),g in d[d.s_mm>=40].groupby(["scenario","method","run_id"]):
        e=g.estimate_mm-g.nominal_mm
        rows.append(dict(scenario=scenario,method=method,run_id=rid,
            nominal_mm=g.nominal_mm.iloc[0],mae_mm=e.abs().mean(),rmse_mm=np.sqrt(np.mean(e**2)),
            valid_fraction=g.valid.mean(),proxy_mae_mm=g.proxy_err_mm.abs().mean(),
            jumps_gt12=int((g.jump_mm.abs()>12).sum()),relocks=int(g.relocked.sum()),
            max_age_mm=g.age_mm.max(),never_valid=not bool(g.valid.any()),
            sign_accuracy=float((np.sign(g.estimate_mm)==np.sign(g.nominal_mm)).mean()) if abs(g.nominal_mm.iloc[0])>=5 else np.nan))
    per=pd.DataFrame(rows);per.to_csv(a.out/"per_run.csv",index=False)
    summary=[]
    for (scenario,method),g in per.groupby(["scenario","method"]):
        summary.append(dict(scenario=scenario,method=method,runs=len(g),
            mae_mm=float(g.mae_mm.mean()),rmse_mm=float(np.sqrt(np.mean(g.rmse_mm**2))),
            center_mae_mm=float(g.loc[g.nominal_mm==0,"mae_mm"].mean()),
            sign_accuracy=float(g.sign_accuracy.mean()),valid_fraction=float(g.valid_fraction.mean()),
            proxy_mae_mm=float(g.proxy_mae_mm.mean()),jumps_gt12=int(g.jumps_gt12.sum()),
            relocks=int(g.relocks.sum()),worst_age_mm=float(g.max_age_mm.max()),
            never_valid_runs=int(g.never_valid.sum())))
    t=pd.DataFrame(summary);t.to_csv(a.out/"summary.csv",index=False)
    base=t[(t.scenario=="nominal")&(t.method=="global")].iloc[0]
    cand=t[(t.scenario=="nominal")&(t.method=="guarded")].iloc[0]
    checks=dict(mae=bool(cand.mae_mm<=2 and cand.mae_mm<=base.mae_mm+.2),
        rmse=bool(cand.rmse_mm<=3),center=bool(cand.center_mae_mm<=2),
        sign=bool(cand.sign_accuracy>=.95),
        coverage=bool(cand.valid_fraction>=base.valid_fraction-.05),
        no_empty_runs=bool(cand.never_valid_runs==0),
        fewer_jumps=bool(cand.jumps_gt12<=base.jumps_gt12))
    decision=dict(parameters=PARAMS,nominal_checks=checks,nominal_pass=all(checks.values()),
        deploy=False,reason="Candidate only. Stress is synthetic, manual ground truth nominal, high-speed validation still required.")
    (a.out/"decision.json").write_text(json.dumps(decision,indent=2)+"\n")
    print(t.to_string(index=False));print(json.dumps(decision,indent=2))

if __name__=="__main__":
    main()
