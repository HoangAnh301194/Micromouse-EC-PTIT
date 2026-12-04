#!/usr/bin/env python3
"""Native C LORO replay: actual embedded approximation vs Python reference.

Build each fold from 19 training sweeps, quantize that fold's LUT, replay
chronological raw samples. Never evaluate the deployed all-data LUT as a
held-out model. Host timings are not STM32 timings.
"""
import argparse
import ctypes as ct
from collections import deque
import json
from pathlib import Path
import subprocess
import tempfile
import time
import numpy as np
import pandas as pd
from diagonal_phase_alignment import align,grid_run
from diagonal_lut_builder import build,PERIOD,CHANNELS,NPHASE
from diagonal_lut_benchmark import Model,test_rows,choose_offset
from diagonal_fusion_replay import motion,variance
from types import SimpleNamespace

ROOT=Path(__file__).resolve().parents[1]
BASE=ROOT/"results/diagonal_calibration"
P64=np.arange(64)*PERIOD/64

class Out(ct.Structure):
    _fields_=[(n,ct.c_float) for n in ("phase_mm","ir_mm","estimate_mm","variance_mm2","gain",
             "phase_margin","offset_margin","residual","age_mm")]+[
             (n,ct.c_uint8) for n in ("phase_ready","ir_valid","initialized")]

def load(tmp):
    wrapper=Path(tmp)/"wrapper.c"
    wrapper.write_text('#include "diagonal_fusion_core.h"\n#include <stddef.h>\n'
                       'size_t state_size(void){return sizeof(DiagFusion);}\n'
                       'void get_out(DiagFusion *s, DiagFusionOutput *o){*o=s->out;}\n')
    lib=Path(tmp)/"diag.so"
    subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror","-shared","-fPIC",
                    "-I"+str(ROOT/"include"),str(ROOT/"src/diagonal_fusion_core.c"),
                    str(ROOT/"src/diagonal_lut_data.c"),str(wrapper),"-lm","-o",str(lib)],check=True)
    c=ct.CDLL(str(lib))
    c.state_size.restype=ct.c_size_t
    c.DiagFusion_Reset.argtypes=[ct.c_void_p,ct.c_float]
    c.DiagFusion_Predict.argtypes=[ct.c_void_p,ct.c_float,ct.c_float,ct.c_float]
    c.DiagFusion_Measure.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_float,ct.c_void_p]
    c.DiagFusion_Begin.argtypes=[ct.c_void_p,ct.c_float,ct.c_void_p]
    c.DiagFusion_Begin.restype=ct.c_uint8
    c.DiagFusion_Work.argtypes=[ct.c_void_p,ct.c_void_p]
    c.DiagFusion_Work.restype=ct.c_uint8
    c.get_out.argtypes=[ct.c_void_p,ct.POINTER(Out)]
    return c

def state(c):
    x=(ct.c_float*((c.state_size()+3)//4))()
    c.DiagFusion_Reset(x,0)
    return x

def quantized(lut):
    lut=lut.copy()
    for k in ["median_adc","spread_adc"]:
        lut[k]=np.floor(lut[k]+.5)
    idx=pd.MultiIndex.from_product([[-10,-5,0,5,10],range(128),CHANNELS])
    d=lut.set_index(["offset_mm","phase_index","channel"])
    arr=np.ascontiguousarray(np.stack([d[k].reindex(idx).to_numpy(np.uint16).reshape(5,128,4)
                                      for k in ["median_adc","spread_adc"]]))
    return lut,arr

class Reference:
    """Same reduced hypothesis bank, exact floating log for comparison."""
    def __init__(self,lut):
        self.m=Model(lut,CHANNELS)
        self.history=deque()
        self.total=np.zeros(64)
        self.s0=None
        self.ey=0.
        self.P=36.
    def predict(self,dy,travel,dt):
        self.ey+=dy
        self.P+=.04*travel+.02*dt
    def update(self,s,y):
        if self.s0 is None:self.s0=s
        h,_=self.m.lookup(s+P64)
        c=np.mean(((np.log1p(y)-np.log1p(h[:,::10,:]))/.15)**2,axis=-1).min(axis=1)
        while self.history and (len(self.history)>=48 or s-self.history[0][0]>80):
            self.total-=self.history.popleft()[1]
        self.history.append((s,c));self.total+=c
        j=int(np.argmin(self.total))
        alt=np.abs((P64-P64[j]+PERIOD/2)%PERIOD-PERIOD/2)>=10
        pm=float((self.total[alt].min()-self.total[j])/len(self.history))
        phase=(s+P64[j])%PERIOD
        _,_,cost,std=self.m.costs(y,phase)
        z,om,res=choose_offset(cost[0],std[0])
        valid=s-self.s0>=40 and pm>=.03 and om>=.1 and res<=3
        if valid:
            R=variance(SimpleNamespace(phase_margin=pm,offset_margin=om,std_residual=res))
            K=float(np.clip(self.P/(self.P+R),.03,.65))
            lim=3*np.sqrt(self.P+R)
            self.ey+=K*np.clip(z-self.ey,-lim,lim)
            self.P=(1-K)**2*self.P+K*K*R
        return phase,z,valid,self.ey

def synthetic(c):
    x=state(c);o=Out()
    c.DiagFusion_Predict(x,0,30,0)
    c.DiagFusion_Predict(x,10,30,.1)
    c.get_out(x,ct.byref(o))
    assert abs(o.estimate_mm-5)<1e-4
    assert o.variance_mm2>36 and o.initialized==0
    print("PASS: native left-positive prediction, state initialization")
    # Compare synchronous wrapper against explicitly scheduled work units,
    # including history expiry. Verify a job never blocks or accepts a second start.
    table=(ct.c_uint16*5120).in_dll(c,"DiagLut_Fomex")
    lut=ct.addressof(table)
    a,b=state(c),state(c)
    oa,ob=Out(),Out()
    accepted=0
    for i in range(160):
        s=i*PERIOD/128
        adc=(ct.c_uint16*4)(*[table[(2*128+i%128)*4+k] for k in range(4)])
        for x in (a,b):c.DiagFusion_Predict(x,s,0,.004)
        c.DiagFusion_Measure(a,lut,s,adc)
        assert c.DiagFusion_Begin(b,s,adc)==1
        assert c.DiagFusion_Begin(b,s,adc)==0
        for step in range(100):
            if c.DiagFusion_Work(b,lut):break
        else:raise AssertionError("Unbounded cooperative job")
        c.get_out(a,ct.byref(oa));c.get_out(b,ct.byref(ob))
        for key,_ in Out._fields_:assert getattr(oa,key)==getattr(ob,key),key
        accepted+=ob.ir_valid
    assert accepted>0
    # Saturated ADC must reject, and no incomplete job remains.
    bad=(ct.c_uint16*4)(4095,100,100,100)
    assert c.DiagFusion_Begin(b,s,bad)==0
    assert c.DiagFusion_Work(b,lut)==1
    print("PASS: sliced work equivalent to synchronous work, bounded calls, saturation rejection")

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,default=BASE/"native_fusion")
    a=p.parse_args()
    d=pd.read_csv(BASE/"preprocessing/resampled.csv")
    raw=pd.read_csv(BASE/"preprocessing/raw_all.csv")
    raw=raw[raw.valid_row.astype(str).str.lower().isin(["true","1"])]
    raw=raw[np.isfinite(raw[["ms","s_mm","yaw_deg","gz_dps"]]).all(axis=1)]
    full={rid:g for rid,g in d.groupby("run_id") if grid_run(g) is not None and g.dir_physical.iloc[0]==0}
    results=[]
    with tempfile.TemporaryDirectory() as tmp:
        c=load(tmp);synthetic(c)
        for rid,g in full.items():
            train=pd.concat([v for k,v in full.items() if k!=rid],ignore_index=True)
            assert rid not in set(train.run_id)
            _,al,_,_=align(train)
            lut,_=build(pd.concat(al,ignore_index=True))
            lut,arr=quantized(lut)
            x=state(c);o=Out();ref=Reference(lut)
            r=raw[raw.run_id==rid].sort_values("ms",kind="stable")
            samples={float(row.ms):(s,y) for row,s,y in test_rows(r,CHANNELS)}
            old_ms=float(r.ms.iloc[0]);old_s=float(r.s_mm.iloc[0]);old_yaw=float(r.yaw_deg.iloc[0])
            for row in r.itertuples():
                ms=float(row.ms);s=float(row.s_mm);yaw=float(row.yaw_deg)
                dt=(ms-old_ms)/1000;ds=s-old_s
                mid=old_yaw+.5*((yaw-old_yaw+180)%360-180)
                ref.predict(ds*np.sin(np.deg2rad(mid)),abs(ds),dt)
                c.DiagFusion_Predict(x,s,yaw,dt)
                old_ms,old_s,old_yaw=ms,s,yaw
                if ms not in samples:continue
                _,y=samples[ms];adc=np.ascontiguousarray(y,dtype=np.uint16)
                t=time.perf_counter_ns()
                c.DiagFusion_Measure(x,arr.ctypes.data,s,adc.ctypes.data)
                elapsed=(time.perf_counter_ns()-t)/1000
                c.get_out(x,ct.byref(o))
                ph,z,valid,ey=ref.update(s,adc)
                target=float(g.offset_mm.iloc[0])
                results.append(dict(run_id=rid,nominal_mm=target,s_mm=s,ms=ms,
                    native_mm=o.estimate_mm,reference_mm=ey,ir_mm=o.ir_mm,reference_ir_mm=z,
                    phase_mm=o.phase_mm,reference_phase_mm=ph,valid=bool(o.ir_valid),
                    reference_valid=bool(valid),host_us=elapsed))
            print(rid,"samples",len(samples),flush=True)
    r=pd.DataFrame(results)
    assert len(r)>0 and np.isfinite(r[["native_mm","reference_mm","phase_mm"]]).all().all()
    a.out.mkdir(parents=True,exist_ok=True)
    r.to_csv(a.out/"native_replay.csv.gz",index=False,compression="gzip")
    p=r[r.s_mm>=40].copy()
    p["error"]=p.native_mm-p.nominal_mm
    p["ref_error"]=p.reference_mm-p.nominal_mm
    p["parity"]=abs(p.native_mm-p.reference_mm)
    p["phase_diff"]=abs((p.phase_mm-p.reference_phase_mm+PERIOD/2)%PERIOD-PERIOD/2)
    per=[]
    for rid,g in p.groupby("run_id"):
        t=float(g.nominal_mm.iloc[0])
        per.append(dict(run_id=rid,nominal_mm=t,mae_mm=float(g.error.abs().mean()),
           rmse_mm=float(np.sqrt(np.mean(g.error**2))),
           reference_mae_mm=float(g.ref_error.abs().mean()),
           sign_accuracy=float((np.sign(g.native_mm)==np.sign(t)).mean()) if abs(t)>=5 else np.nan,
           parity_mae_mm=float(g.parity.mean()),valid_fraction=float(g.valid.mean())))
    per=pd.DataFrame(per);per.to_csv(a.out/"per_run.csv",index=False)
    summary=dict(runs=len(per),samples=len(r),post40_samples=len(p),
        native_mae_mm=float(per.mae_mm.mean()),
        native_rmse_mm=float(np.sqrt(np.mean(per.rmse_mm**2))),
        reference_mae_mm=float(per.reference_mae_mm.mean()),
        center_mae_mm=float(per.loc[per.nominal_mm==0,"mae_mm"].mean()),
        sign_accuracy=float(per.sign_accuracy.mean()),
        parity_mae_mm=float(per.parity_mae_mm.mean()),
        parity_p95_mm=float(p.parity.quantile(.95)),
        phase_agreement_within_4mm=float((p.phase_diff<=4.01).mean()),
        gate_agreement=float((p.valid==p.reference_valid).mean()),
        host_p95_us=float(p.host_us.quantile(.95)),
        warning="Host time not MCU time; nominal offsets not independent ground truth; reduced phase bank differs from original Python.")
    summary["offline_gate_pass"]=bool(summary["native_mae_mm"]<=2 and summary["native_rmse_mm"]<=3
        and summary["center_mae_mm"]<=2 and summary["sign_accuracy"]>=.95
        and summary["parity_p95_mm"]<=.5 and summary["gate_agreement"]>=.95)
    (a.out/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    print(json.dumps(summary,indent=2))
    if not summary["offline_gate_pass"]:
        raise SystemExit("Native replay gate failed; do not promote to motor control")

if __name__=="__main__":
    main()
