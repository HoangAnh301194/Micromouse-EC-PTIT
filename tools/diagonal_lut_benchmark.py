#!/usr/bin/env python3
"""Leakage-controlled diagonal IR benchmark, offline only.

Train alignment and LUT from scratch for each held-out sweep. Test samples
are original chronological CSV rows (first observed sample per 2 mm of
forward progress), not interpolated future measurements. Full-sweep phase
alignment of a held-out run is ONLY an offline diagnostic, not a causal input.
"""
from __future__ import annotations
import argparse
from collections import deque
import json
from pathlib import Path
import numpy as np
import pandas as pd
from diagonal_phase_alignment import align, grid_run, search
from diagonal_lut_builder import build, PERIOD, NPHASE, LEVELS, CHANNELS

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT/"results/diagonal_calibration"
E = np.linspace(-10,10,41)
PH = np.arange(NPHASE)*PERIOD/NPHASE
METHODS = ["M1_diff","M2_normalized","M3_LR","M4_four","M5_weighted"]
PARAMS = dict(eval_step_mm=2, phase_window_mm=80, phase_window_max_samples=48,
              phase_warmup_mm=40, phase_margin_min=.03, phase_alternative_mm=10,
              spread_floor_log=.08, spread_cap_log=.60,
              offset_alternative_mm=2, offset_margin_min=.10,
              standardized_residual_max=3, candidate_offset_step_mm=.5)


def features(y, method):
    l,r,a,b = np.moveaxis(np.asarray(y,float),-1,0)
    if method=="M1_diff":
        return np.stack([np.ones_like(l), (l+a-r-b)/1000],axis=-1)
    return np.stack([np.ones_like(l),(l-r)/(l+r+32),(a-b)/(a+b+32)],axis=-1)


def baselines(train, channels):
    x={m:[] for m in METHODS[:2]}
    target=[]
    for _,g in train.groupby("run_id"):
        v=grid_run(g)
        if v is None:
            continue
        y=v[channels].to_numpy(float)
        ok=np.isfinite(y).all(axis=1)
        if not ok.any():
            continue
        target.extend([float(g.offset_mm.iloc[0])]*int(ok.sum()))
        for m in x:
            x[m].append(features(y[ok],m))
    return {m:np.linalg.lstsq(np.concatenate(xs),target,rcond=None)[0] for m,xs in x.items()}


def table_array(lut, field, channels):
    return (lut.set_index(["offset_mm","phase_index","channel"])[field]
            .reindex(pd.MultiIndex.from_product([LEVELS,range(NPHASE),channels]))
            .to_numpy(float).reshape(len(LEVELS),NPHASE,len(channels)))


class Model:
    def __init__(self,lut,channels):
        # Interpolate the offset axis once, then periodically interpolate phase.
        h=table_array(lut,"median_adc",channels)
        s=table_array(lut,"spread_adc",channels)
        j=np.clip(np.searchsorted(LEVELS,E,side="right")-1,0,len(LEVELS)-2)
        t=((E-np.array(LEVELS)[j])/5)[:,None,None]
        self.h=(1-t)*h[j]+t*h[j+1]
        self.s=(1-t)*s[j]+t*s[j+1]
        if not np.isfinite(self.h).all() or not np.isfinite(self.s).all():
            raise ValueError("LUT has unsupported cells")
    def lookup(self,phase):
        p=np.asarray(phase,float)%PERIOD/(PERIOD/NPHASE)
        j=np.floor(p).astype(int)%NPHASE
        t=(p-np.floor(p))[...,None,None]
        # output: phase candidates x offset candidates x sensors
        h=(1-t)*np.moveaxis(self.h[:,j,:],0,-2)+t*np.moveaxis(self.h[:,(j+1)%NPHASE,:],0,-2)
        s=(1-t)*np.moveaxis(self.s[:,j,:],0,-2)+t*np.moveaxis(self.s[:,(j+1)%NPHASE,:],0,-2)
        return h,s
    def costs(self,y,phase):
        h,s=self.lookup(np.atleast_1d(phase))
        z=np.log1p(y)-np.log1p(h)
        sig=np.clip(s/(h+1),PARAMS["spread_floor_log"],PARAMS["spread_cap_log"])
        c3=np.mean((z[...,:2]/.15)**2,axis=-1)
        c4=np.mean((z/.15)**2,axis=-1)
        c5=np.mean((z/sig)**2+2*np.log(sig/PARAMS["spread_floor_log"]),axis=-1)
        std=np.sqrt(np.mean((z/sig)**2,axis=-1))
        return c3,c4,c5,std


def choose_offset(cost,std=None):
    j=int(np.argmin(cost))
    far=np.abs(E-E[j])>=PARAMS["offset_alternative_mm"]-1e-9
    margin=float(np.min(cost[far])-cost[j])
    return float(E[j]),margin,float(std[j]) if std is not None else np.nan


class PhaseTracker:
    """Causal fixed-origin hypothesis bank: no test labels or future rows.

    Assumes encoder distance is informative and phase origin nearly constant
    over the rolling distance window. Each origin hypothesis minimizes over
    unknown lateral offset; accumulated shape costs disambiguate phase.
    """
    def __init__(self,model):
        self.model=model
        self.history=deque()
        self.total=np.zeros(NPHASE)
        self.start=None
    def step(self,s,y):
        if self.start is None:
            self.start=s
        c=self.model.costs(y,s+PH)[1].min(axis=1)
        self.history.append((s,c))
        self.total+=c
        while len(self.history)>1 and (s-self.history[0][0]>PARAMS["phase_window_mm"]
                                       or len(self.history)>PARAMS["phase_window_max_samples"]):
            self.total-=self.history.popleft()[1]
        avg=self.total/len(self.history)
        j=int(np.argmin(avg))
        circular=np.abs((PH-PH[j]+PERIOD/2)%PERIOD-PERIOD/2)
        margin=float(np.min(avg[circular>=PARAMS["phase_alternative_mm"]])-avg[j])
        ready=(s-self.start>=PARAMS["phase_warmup_mm"] and margin>=PARAMS["phase_margin_min"])
        return float((s+PH[j])%PERIOD),margin,ready


def test_rows(raw,channels):
    # Preserve acquisition order. Use actual first observed positions; do not
    # interpolate between rows or peek at a later sample for the current estimate.
    g=raw.copy()
    if "valid_row" in g:
        g=g[g.valid_row.astype(str).str.lower().isin(["true","1"])]
    g=g.sort_values("ms",kind="stable")
    last=-np.inf
    for _,r in g.iterrows():
        s=float(r.s_mm)
        y=r[channels].to_numpy(float)
        if not np.isfinite(s) or not np.isfinite(y).all() or (y<0).any() or (y>=4095).any():
            continue
        if s<0 or s>500 or s<last+PARAMS["eval_step_mm"]-1e-9:
            continue
        last=s
        yield r,s,y


def proxy_phase(test,train,refid):
    g=grid_run(test)
    ref=grid_run(train[train.run_id==refid])
    if g is None or ref is None:
        return None,None
    lag,c,margin=search(ref,g)
    if not np.isfinite(c) or c<.90 or abs(lag)>=25 or margin<.005:
        return None,c
    return lag*2.,c


def evaluate_fold(test,raw,train,variant,kind):
    # Never use the all-data aligned.csv or lut.csv for CV.
    summary,aligned,_,refid=align(train)
    training=pd.concat(aligned,ignore_index=True)
    channels=CHANNELS if variant=="ema" else [c.upper() for c in CHANNELS]
    lut,_=build(training,channels=channels)
    if lut.n_runs.min()<2:
        raise ValueError("Too few training sweeps at a LUT cell")
    model=Model(lut,channels)
    base=baselines(training,channels)
    shift,proxy_corr=proxy_phase(test,train,refid)
    tracker=PhaseTracker(model)
    # Label used ONLY after predictions for metric bookkeeping.
    rid=str(test.run_id.iloc[0])
    offset=float(test.offset_mm.iloc[0])
    rows=[]
    for r,s,y in test_rows(raw,channels):
        phase,pm,ready=tracker.step(s,y)
        offline=(s-shift)%PERIOD if shift is not None else np.nan
        err_phase=float((phase-offline+PERIOD/2)%PERIOD-PERIOD/2) if np.isfinite(offline) else np.nan
        common=dict(run_id=rid,variant=variant,kind=kind,s_mm=s,ms=float(r.ms),
                    nominal_mm=offset,yaw_deg=float(r.yaw_deg),
                    phase_causal_mm=phase,phase_proxy_mm=offline,
                    phase_proxy_error_mm=err_phase,phase_margin=pm,phase_ready=ready)
        for m in METHODS[:2]:
            pred=float(np.clip(features(y,m)@base[m],-10,10))
            rows.append(dict(**common,method=m,mode="phase_free",estimate_mm=pred,
                             accepted=True,offset_margin=np.nan,std_residual=np.nan))
        for mode,p,phase_ok in [("causal",phase,ready),("offline_proxy",offline,True)]:
            if not np.isfinite(p):
                continue
            c3,c4,c5,std=model.costs(y,p)
            for m,c in zip(METHODS[2:],[c3[0],c4[0],c5[0]]):
                pred,margin,res=choose_offset(c,std[0])
                # All methods have ungated predictions. Only M5 has offset
                # confidence rejection; others use the same phase warmup gate.
                ok=phase_ok and (m!="M5_weighted" or
                                 (margin>=PARAMS["offset_margin_min"] and
                                  res<=PARAMS["standardized_residual_max"]))
                rows.append(dict(**common,method=m,mode=mode,estimate_mm=pred,
                                 accepted=bool(ok),offset_margin=margin,std_residual=res))
    info=dict(run_id=rid,variant=variant,kind=kind,nominal_mm=offset,
              reference=refid,training_runs=int(training.run_id.nunique()),
              training_ids="|".join(sorted(training.run_id.unique())),
              proxy_shift_mm=shift,proxy_corr=proxy_corr,rows=len(rows))
    return rows,info


def self_test():
    # A synthetic periodic LUT, offset has a known monotone effect.
    rec=[]
    for o in LEVELS:
        for j,p in enumerate(PH):
            for k,c in enumerate(CHANNELS):
                h=500+10*o+100*np.sin(2*np.pi*p/PERIOD+k)
                rec.append(dict(offset_mm=o,phase_index=j,channel=c,median_adc=h,spread_adc=10))
    m=Model(pd.DataFrame(rec),CHANNELS)
    a,_=m.lookup(np.array([0.,PERIOD]))
    assert a.shape==(2,len(E),4) and np.allclose(a[0],a[1])
    a,_=m.lookup(np.array([PH[12]]))
    y=a[0,30]
    c=m.costs(y,PH[12])[1][0]
    assert choose_offset(c)[0]==5
    tr=PhaseTracker(m)
    for s in np.arange(0,82,2):
        h,_=m.lookup(np.array([s+PH[12]]))
        ph,_,_=tr.step(s,h[0,30])
    assert abs((ph-(80+PH[12])+PERIOD/2)%PERIOD-PERIOD/2)<2.1
    print("PASS: periodic lookup, offset interpolation, causal synthetic phase tracking")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--input",type=Path,default=BASE/"preprocessing/resampled.csv")
    p.add_argument("--raw-input",type=Path,default=BASE/"preprocessing/raw_all.csv")
    p.add_argument("--out",type=Path,default=BASE/"benchmark")
    p.add_argument("--variant",choices=["ema","raw","both"],default="both")
    p.add_argument("--self-test",action="store_true")
    p.add_argument("--no-report",action="store_true")
    a=p.parse_args()
    if a.self_test:
        self_test()
        return
    d=pd.read_csv(a.input)
    raw=pd.read_csv(a.raw_input)
    allruns={str(i):g for i,g in d.groupby("run_id",sort=True)}
    # Eligibility depends on measured coverage and valid data, never DONE.
    full={i:g for i,g in allruns.items() if grid_run(g) is not None and g.dir_physical.iloc[0]==0}
    if set(full)-set(raw.run_id):
        raise ValueError("Raw input missing some full sweep IDs")
    for o in LEVELS:
        if sum(float(g.offset_mm.iloc[0])==o for g in full.values())<3:
            raise ValueError("Need at least 3 full sweeps per offset")
    a.out.mkdir(parents=True,exist_ok=True)
    rows,folds=[],[]
    for variant in (["ema","raw"] if a.variant=="both" else [a.variant]):
        for rid,test in allruns.items():
            kind="full_loro" if rid in full else "partial_exploratory"
            train=pd.concat([g for i,g in full.items() if i!=rid],ignore_index=True)
            assert rid not in set(train.run_id)
            r,info=evaluate_fold(test,raw[raw.run_id==rid],train,variant,kind)
            rows.extend(r); folds.append(info)
            print(variant,kind,rid,"training",info["training_runs"],"predictions",len(r),flush=True)
    pred=pd.DataFrame(rows)
    pred["error_mm"]=pred.estimate_mm-pred.nominal_mm
    pred.to_csv(a.out/"predictions.csv",index=False)
    pd.DataFrame(folds).to_csv(a.out/"folds.csv",index=False)
    (a.out/"config.json").write_text(json.dumps(dict(PARAMS,variants=a.variant,
        phase_period_mm=float(PERIOD),full_runs=len(full),all_runs=len(allruns),
        ground_truth="nominal manual offsets, not independently measured",
        phase_proxy="full-sweep noncausal alignment; not true phase",
        validation="each full run held out before alignment and LUT fitting; short runs exploratory",
        gate_thresholds="provisional, not tuned on held-out runs"),indent=2)+"\n",encoding="utf-8")
    if not a.no_report:
        from diagonal_benchmark_report import report
        report(a.out)
    print("Outputs:",a.out)


if __name__=="__main__":
    main()
