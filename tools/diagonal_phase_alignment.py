#!/usr/bin/env python3
"""Step 2: global phase alignment of diagonal IR sweeps (offline only).

Input: Step 1 resampled.csv on a 2 mm grid.
Use L0/R0 log-signal correlation to align to a single center reference.
Keep amplitude, yaw, gyro and original distance; do not wrap or extrapolate.
Short or ambiguous runs remain in unaligned.csv, not silently dropped.
"""
from __future__ import annotations
import argparse
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
GRID = np.arange(2., 502., 2.)
KEYS = ["l0", "r0", "l45", "r45"]
ANCHORS = KEYS[:2]
LEVELS = [-10, -5, 0, 5, 10]
MARGIN = 25  # 50 mm, identical comparison window for every lag
LAGS = range(-MARGIN, MARGIN+1)


def corr(x, y):
    if not (np.isfinite(x).all() and np.isfinite(y).all()):
        return float("nan")
    x = x - x.mean()
    y = y - y.mean()
    d = np.linalg.norm(x) * np.linalg.norm(y)
    return float(np.dot(x, y)/d) if d > 1e-10 else float("nan")


def score(ref, run, lag, keys=ANCHORS):
    a = ref.iloc[MARGIN:-MARGIN]
    b = run.iloc[MARGIN+lag:len(run)-MARGIN+lag]
    cs = [corr(np.log1p(a[k].to_numpy(float)), np.log1p(b[k].to_numpy(float))) for k in keys]
    return float(np.mean(cs))


def search(ref, run):
    scores = np.array([score(ref, run, lag) for lag in LAGS])
    if not np.isfinite(scores).any():
        return 0, float("nan"), float("nan")
    j = int(np.nanargmax(scores))
    lag = list(LAGS)[j]
    # Compare to alternatives at least 10 mm away, not adjacent grid points.
    alternative = [v for l,v in zip(LAGS,scores) if abs(l-lag)>=5 and np.isfinite(v)]
    margin = float(scores[j]-max(alternative)) if alternative else float("nan")
    return lag, float(scores[j]), margin


def grid_run(frame):
    if frame.s_mm.duplicated().any():
        return None
    g = frame.set_index("s_mm").reindex(GRID)
    if len(g) != len(GRID) or not np.isfinite(g[KEYS].to_numpy(float)).all():
        return None
    if (g[KEYS] < 0).any().any():
        return None
    return g.reset_index(names="s_mm")


def choose_reference(eligible, frames):
    center = sorted(i for i in eligible if float(frames[i].offset_mm.iloc[0]) == 0)
    if not center:
        raise ValueError("No complete center sweep")
    def quality(i):
        others = [search(eligible[i],eligible[j])[1] for j in center if i!=j]
        return float(np.nanmean(others)) if others else 1.
    return max(center, key=quality)


def align(data):
    frames = {str(i):g.copy() for i,g in data.groupby("run_id",sort=True)}
    eligible = {}
    for i,frame in frames.items():
        if frame.offset_mm.nunique()!=1 or frame.dir_physical.nunique()!=1 or frame.dir_physical.iloc[0]!=0:
            continue
        g = grid_run(frame)
        if g is not None:
            eligible[i] = g
    refid = choose_reference(eligible,frames)
    ref = eligible[refid]
    summary, aligned, rejected = [], [], []
    for i,frame in frames.items():
        info = dict(run_id=i, offset_mm=frame.offset_mm.iloc[0],
                    reason=frame.reason.iloc[0], reference=refid,
                    rows=len(frame), status="INSUFFICIENT_OR_DIRECTION",
                    shift_mm=np.nan, corr_before=np.nan, corr_after=np.nan,
                    diagonal_corr=np.nan, peak_margin=np.nan)
        if i in eligible:
            g=eligible[i]
            lag,c,margin=search(ref,g)
            info.update(shift_mm=lag*2.,corr_before=score(ref,g,0),corr_after=c,
                        diagonal_corr=score(ref,g,lag,KEYS[2:]),peak_margin=margin)
            if np.isfinite(c) and c>=.90 and abs(lag)<MARGIN and np.isfinite(margin) and margin>=.005:
                info["status"]="ALIGNED"
                a=frame.copy()
                a["s_original_mm"]=a["s_mm"]
                a["phase_mm"]=a["s_mm"]-lag*2.
                a["shift_mm"]=lag*2.
                # No modulo or interpolation here: the observed points alone are shifted.
                aligned.append(a)
            else:
                info["status"]="LOW_CONFIDENCE_OR_BOUNDARY"
        if info["status"]!="ALIGNED":
            a=frame.copy()
            a["alignment_status"]=info["status"]
            rejected.append(a)
        summary.append(info)
    return pd.DataFrame(summary), aligned, rejected, refid


def plot_profiles(data, aligned, out):
    for k in KEYS:
        fig,axes=plt.subplots(len(LEVELS),2,figsize=(13,12),sharex=True)
        for row,off in enumerate(LEVELS):
            for _,g in data[data.offset_mm==off].groupby("run_id"):
                axes[row,0].plot(g.s_mm,g[k],lw=1,alpha=.8,
                                 marker="." if len(g)<5 else None)
            for g in aligned:
                if g.offset_mm.iloc[0]==off:
                    axes[row,1].plot(g.phase_mm,g[k],lw=1,alpha=.8)
            for ax in axes[row]:
                ax.set_ylabel(f"{off:+d} mm / ADC")
                ax.grid(alpha=.2)
                ax.set_xlim(-50,550)
        axes[0,0].set_title("Before: all runs")
        axes[0,1].set_title("After: accepted runs, common center reference")
        axes[-1,0].set_xlabel("Original distance (mm)")
        axes[-1,1].set_xlabel("Relative phase distance (mm)")
        fig.suptitle(k.upper()+" — phase alignment; amplitude unchanged")
        fig.tight_layout()
        fig.savefig(out/(k.upper()+"_alignment.png"),dpi=160)
        plt.close(fig)


def self_test():
    x=GRID
    def make(shift):
        a=np.sin(2*np.pi*(x-shift)/254.56)
        b=np.cos(2*np.pi*(x-shift)/254.56)
        return pd.DataFrame({"s_mm":x,"l0":100+50*a,"r0":100+50*b,
                             "l45":100+50*a,"r45":100+50*b})
    lag,c,_=search(make(0),make(24))
    assert lag==12 and c>.999
    lag,c,_=search(make(0),make(-16))
    assert lag==-8 and c>.999
    assert grid_run(make(0).iloc[:5]) is None
    assert grid_run(make(0)) is not None
    assert not np.isfinite(corr(np.ones(10),np.ones(10)))
    print("PASS: shift signs, missing coverage, flat-signal rejection")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--input",type=Path,default=ROOT/"results/diagonal_calibration/preprocessing/resampled.csv")
    p.add_argument("--out",type=Path,default=ROOT/"results/diagonal_calibration/phase_alignment")
    p.add_argument("--self-test",action="store_true")
    args=p.parse_args()
    if args.self_test:
        self_test()
        return
    data=pd.read_csv(args.input)
    required={"run_id","offset_mm","dir_physical","s_mm","reason",*KEYS}
    if not required.issubset(data.columns):
        p.error("Missing columns: "+str(sorted(required-set(data.columns))))
    args.out.mkdir(parents=True,exist_ok=True)
    summary,aligned,rejected,refid=align(data)
    summary.to_csv(args.out/"alignment_summary.csv",index=False)
    if not aligned:
        raise SystemExit("No accepted runs; see alignment_summary.csv")
    a=pd.concat(aligned,ignore_index=True)
    u=pd.concat(rejected,ignore_index=True) if rejected else data.iloc[:0].assign(alignment_status="")
    a.to_csv(args.out/"aligned.csv",index=False)
    u.to_csv(args.out/"unaligned.csv",index=False)
    assert len(a)+len(u)==len(data)
    assert set(summary.run_id)==set(data.run_id)
    assert (a.s_original_mm-a.phase_mm-a.shift_mm).abs().max()<1e-8
    print("Reference:",refid)
    print(summary[["run_id","offset_mm","status","shift_mm","corr_before","corr_after","diagonal_corr","peak_margin"]].to_string(index=False))
    good=summary[summary.status=="ALIGNED"]
    print("Accepted:",len(good),"of",len(summary))
    print("Correlation before/after:",good.corr_before.mean(),good.corr_after.mean())
    print("Rows preserved:",len(a)+len(u),"of",len(data))
    plot_profiles(data,aligned,args.out)
    print("Outputs:",args.out)


if __name__=="__main__":
    main()
