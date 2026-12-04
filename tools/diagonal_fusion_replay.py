#!/usr/bin/env python3
"""Step 5: causal lateral observer replay from held-out M5 predictions.

Uses only chronological raw encoder distance and relative MPU yaw for motion
prediction. IR updates are exactly the held-out causal M5 estimates; no LUT
refitting or nominal offset initialization. Not closed-loop robot simulation.
"""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import numpy as np
import pandas as pd

ROOT=Path(__file__).resolve().parents[1]
BASE=ROOT/"results/diagonal_calibration"
PARAMS=dict(initial_offset_mm=0.,initial_variance_mm2=36.,fixed_gain=.35,
            q_per_mm=.04,q_per_s=.02,measurement_sigma_floor_mm=1.5,
            measurement_sigma_cap_mm=6.,adaptive_gain_min=.03,
            adaptive_gain_max=.65,innovation_clip_sigma=3.,
            phase_margin_reference=.15,offset_margin_reference=.5,
            residual_reference=1.5)
SCENARIOS={"nominal":(0.,False),"update_dropout":(0.,True),
           "yaw_bias_pos":(.5,False),"yaw_bias_neg":(-.5,False)}
METHODS=["F0_odometry","F1_M5_ungated","F1_M5_hold","F2_fixed","F3_adaptive"]


def truthy(s):
    return s.astype(str).str.lower().isin(["true","1"])


def wrap(x):
    return (x+180)%360-180


def motion(g,bias):
    """Positive MPU yaw is left/CCW in maze_run.c:
    clockwise maze direction d has target yaw north_yaw-90*d.
    Calibration yaw is a-yaw0, NOT absolute heading relative to the corridor.
    """
    g=g.sort_values("ms",kind="stable")
    if g.ms.duplicated().any():
        raise ValueError("Duplicate raw timestamps")
    s=g.s_mm.to_numpy(float)
    yaw=g.yaw_deg.to_numpy(float)
    ds=np.diff(s,prepend=s[0])
    prior=np.r_[yaw[0],yaw[:-1]]
    mid=prior+.5*wrap(yaw-prior)+bias
    dy=ds*np.sin(np.deg2rad(mid))
    return pd.DataFrame(dict(ms=g.ms.to_numpy(float),s_mm=s,yaw_deg=yaw,
                 motion_y_mm=np.cumsum(dy),travel_mm=np.cumsum(np.abs(ds)),
                 gz_dps=g.gz_dps.to_numpy(float)))


def variance(p):
    """Heuristic measurement uncertainty, not a statistically calibrated R."""
    pm=max(0.,float(p.phase_margin))
    om=max(0.,float(p.offset_margin))
    res=max(0.,float(p.std_residual))
    scale=np.sqrt((1+PARAMS["phase_margin_reference"]/(pm+.03))*
                  (1+PARAMS["offset_margin_reference"]/(om+.10))*
                  (1+(res/PARAMS["residual_reference"])**2))
    sigma=np.clip(PARAMS["measurement_sigma_floor_mm"]*scale,
                  PARAMS["measurement_sigma_floor_mm"],PARAMS["measurement_sigma_cap_mm"])
    return float(sigma*sigma)


def replay(pred,raw,scenario):
    bias,drop=SCENARIOS[scenario]
    m=motion(raw,bias)
    # Exact match only: no nearest/future join.
    p=pred.sort_values("ms",kind="stable").merge(m,on="ms",how="left",validate="one_to_one",
                  suffixes=("","_raw"))
    if p.motion_y_mm.isna().any() or not np.allclose(p.s_mm,p.s_mm_raw) or not np.allclose(p.yaw_deg,p.yaw_deg_raw):
        raise ValueError("Predictions do not match original raw samples")
    if not np.isfinite(p[["estimate_mm","phase_margin","offset_margin","std_residual"]]).all().all():
        raise ValueError("Nonfinite M5 inputs")
    odom=held=fixed=adaptive=PARAMS["initial_offset_mm"]
    cov=PARAMS["initial_variance_mm2"]
    old_motion=old_travel=0.
    old_ms=float(raw.ms.min())
    last_update=None
    rows=[]
    for r in p.itertuples(index=False):
        dy=float(r.motion_y_mm-old_motion)
        travel=max(0.,float(r.travel_mm-old_travel))
        dt=max(0.,float(r.ms-old_ms)/1000)
        odom+=dy
        fixed+=dy
        adaptive+=dy
        cov+=PARAMS["q_per_mm"]*travel+PARAMS["q_per_s"]*dt
        prior=adaptive
        cov_prior=cov
        injected=bool(drop and (120<=r.s_mm<180 or 300<=r.s_mm<360))
        use=bool(r.accepted and not injected)
        z=float(r.estimate_mm)
        innovation=z-prior
        R=variance(r)
        gain=0.
        used_innovation=0.
        if use:
            held=z
            fixed+=PARAMS["fixed_gain"]*(z-fixed)
            gain=float(np.clip(cov/(cov+R),PARAMS["adaptive_gain_min"],PARAMS["adaptive_gain_max"]))
            # Soft limit, never use the nominal label or future measurements.
            lim=PARAMS["innovation_clip_sigma"]*np.sqrt(cov+R)
            used_innovation=float(np.clip(innovation,-lim,lim))
            adaptive+=gain*used_innovation
            cov=(1-gain)**2*cov+gain*gain*R
            last_update=float(r.s_mm)
        age=float(r.s_mm-last_update) if last_update is not None else np.nan
        values={"F0_odometry":odom,"F1_M5_hold":held,"F2_fixed":fixed,"F3_adaptive":adaptive}
        # Ungated benchmark is available only in the no-dropout scenario;
        # it is an intentionally optimistic baseline ignoring confidence.
        if not drop:
            values["F1_M5_ungated"]=z
        for name,value in values.items():
            rows.append(dict(run_id=r.run_id,variant=r.variant,kind=r.kind,scenario=scenario,
                method=name,ms=r.ms,s_mm=r.s_mm,nominal_mm=r.nominal_mm,
                estimate_mm=value,error_mm=value-r.nominal_mm,yaw_deg=r.yaw_deg,
                motion_dy_mm=dy,ir_mm=z,ir_valid=bool(r.accepted),ir_update=use,
                injected_update_dropout=injected,initialized=last_update is not None,
                distance_since_update_mm=age,phase_mm=r.phase_causal_mm,
                phase_margin=r.phase_margin,offset_margin=r.offset_margin,std_residual=r.std_residual,
                adaptive_prior_mm=prior,adaptive_innovation_mm=innovation,
                adaptive_used_innovation_mm=used_innovation,adaptive_gain=gain,
                adaptive_prior_variance_mm2=cov_prior,adaptive_variance_mm2=cov,
                measurement_variance_mm2=R))
        old_motion,old_travel,old_ms=r.motion_y_mm,r.travel_mm,r.ms
    return rows


def self_test():
    raw=pd.DataFrame(dict(ms=[0.,100.,200.],s_mm=[0.,10.,20.],
                          yaw_deg=[30.,30.,30.],gz_dps=[0.,0.,0.]))
    assert np.allclose(motion(raw,0).motion_y_mm,[0,5,10])
    p=raw.copy()
    for k,v in dict(run_id="synthetic",variant="ema",kind="full_loro",
                    nominal_mm=10.,estimate_mm=8.,accepted=[False,True,False],
                    phase_margin=.5,offset_margin=1.,std_residual=1.,
                    phase_causal_mm=0.).items():
        p[k]=v
    r=pd.DataFrame(replay(p,raw,"nominal"))
    f=r[r.method=="F3_adaptive"]
    assert f.adaptive_gain.iloc[0]==0 and f.adaptive_gain.iloc[1]>0 and f.adaptive_gain.iloc[2]==0
    assert np.isclose(f.estimate_mm.iloc[2]-f.estimate_mm.iloc[1],5)
    assert f.adaptive_variance_mm2.iloc[2]>f.adaptive_variance_mm2.iloc[1]
    # Ground truth must affect only metric columns, never predictions.
    p.nominal_mm=-10.
    r2=pd.DataFrame(replay(p,raw,"nominal"))
    assert np.allclose(r.estimate_mm,r2.estimate_mm)
    print("PASS: left-positive sign, rejected measurement fallback, covariance growth, label independence")


def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument("--benchmark",type=Path,default=BASE/"benchmark")
    a.add_argument("--raw-input",type=Path,default=BASE/"preprocessing/raw_all.csv")
    a.add_argument("--out",type=Path,default=BASE/"fusion")
    a.add_argument("--self-test",action="store_true")
    a.add_argument("--no-report",action="store_true")
    args=a.parse_args()
    if args.self_test:
        self_test()
        return
    p=pd.read_csv(args.benchmark/"predictions.csv")
    folds=pd.read_csv(args.benchmark/"folds.csv")
    for r in folds.itertuples():
        if r.run_id in r.training_ids.split("|"):
            raise ValueError("Held-out run appears in training")
    p=p[(p.method=="M5_weighted")&(p["mode"]=="causal")].copy()
    p["accepted"]=truthy(p.accepted)
    if p.duplicated(["variant","run_id","ms"]).any():
        raise ValueError("Duplicate benchmark predictions")
    raw=pd.read_csv(args.raw_input)
    raw=raw[truthy(raw.valid_row)]
    raw=raw[np.isfinite(raw[["ms","s_mm","yaw_deg","gz_dps"]]).all(axis=1)]
    rows=[]
    for (variant,rid),g in p.groupby(["variant","run_id"],sort=True):
        r=raw[raw.run_id==rid]
        if r.empty or r.dir_physical.nunique()!=1 or r.dir_physical.iloc[0]!=0:
            raise ValueError("Missing raw forward run "+rid)
        for scenario in SCENARIOS:
            rows.extend(replay(g,r,scenario))
        print(variant,rid,len(g),"M5 samples replayed",flush=True)
    d=pd.DataFrame(rows)
    args.out.mkdir(parents=True,exist_ok=True)
    d.to_csv(args.out/"replay.csv",index=False)
    (args.out/"config.json").write_text(json.dumps(dict(PARAMS,scenarios=SCENARIOS,
        methods=METHODS,source="held-out causal M5, not all-data LUT",
        initial_pose="unknown offset initialized at 0, relative yaw assumes aligned start",
        sign="positive MPU relative yaw and offset are left; verified firmware grid convention",
        dropout="synthetic suppression of IR measurement updates only; phase tracker still has original IR",
        yaw_bias="synthetic constant relative heading error in motion prediction only",
        warning="open-loop replay; parameters heuristic; nominal manual labels not ground truth",
        no_covariance_claim="R/P are heuristic confidence values, not calibrated probabilistic uncertainty"),
        indent=2)+"\n",encoding="utf-8")
    if not args.no_report:
        from diagonal_fusion_report import report
        report(args.out)
    print("Outputs:",args.out)


if __name__=="__main__":
    main()
