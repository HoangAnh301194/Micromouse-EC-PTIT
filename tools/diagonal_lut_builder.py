#!/usr/bin/env python3
"""Step 3: periodic IR LUT characterization. Offline only.

All accepted aligned runs contribute equally at each phase. Cycles within a
run are combined first. Unaligned/partial runs remain in Step 2 outputs.
No phase fitting, controller tuning or firmware export here.
"""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
PERIOD = 180*np.sqrt(2)
NPHASE = 128
LEVELS = [-10, -5, 0, 5, 10]
CHANNELS = ["l0", "r0", "l45", "r45"]
MAX_GAP = 5.0


def sample(x, y, q):
    """Linear interpolation only inside measured support and short gaps."""
    x,y,q = map(lambda a: np.asarray(a,dtype=float), (x,y,q))
    out = np.full(q.shape,np.nan)
    if len(x)<2:
        return out
    j = np.searchsorted(x,q)
    right = np.clip(j,0,len(x)-1)
    exact = np.isclose(x[right],q,rtol=0,atol=1e-8)
    out[exact] = y[right[exact]]
    good = (j>0)&(j<len(x))&~exact
    k = np.flatnonzero(good)
    l,r = j[k]-1,j[k]
    good2 = (x[r]-x[l]<=MAX_GAP)&np.isfinite(y[l])&np.isfinite(y[r])
    k,l,r = k[good2],l[good2],r[good2]
    out[k] = y[l]+(y[r]-y[l])*(q[k]-x[l])/(x[r]-x[l])
    return out


def run_cycles(g,phase,period,channels):
    g=g.sort_values("phase_mm")
    if g.phase_mm.duplicated().any():
        raise ValueError("Duplicate phase positions: "+str(g.run_id.iloc[0]))
    x=g.phase_mm.to_numpy(float)
    if not np.isfinite(x).all():
        raise ValueError("Non-finite phase")
    cycles=range(int(np.floor(x[0]/period)),int(np.floor(x[-1]/period))+1)
    return np.stack([np.stack([sample(x,g[c],phase+k*period) for c in channels],axis=-1)
                     for k in cycles])


def build(data,period=PERIOD,nphase=NPHASE,channels=CHANNELS):
    phase=np.arange(nphase)*period/nphase
    runs={}
    for rid,g in data.groupby("run_id"):
        if g.offset_mm.nunique()!=1 or g.dir_physical.nunique()!=1 or g.dir_physical.iloc[0]!=0:
            raise ValueError("Mixed labels or non-forward: "+str(rid))
        o=float(g.offset_mm.iloc[0])
        if o not in LEVELS:
            raise ValueError("Unexpected offset: "+str(o))
        cy=run_cycles(g,phase,period,channels)
        # A sweep with two visible cycles must not get twice the weight.
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore",RuntimeWarning)
            center=np.nanmedian(cy,axis=0)
            within=np.nanmedian(np.abs(cy-center),axis=0)
        runs[rid]=(o,center,within,cy)
    records=[]
    for o in LEVELS:
        group=[r for r in runs.values() if r[0]==o]
        if not group:
            raise ValueError("Missing offset "+str(o))
        v=np.stack([r[1] for r in group])
        within=np.stack([r[2] for r in group])
        median=np.nanmedian(v,axis=0)
        # Robust between-run spread; include intra-run cycle disagreement.
        between=1.4826*np.nanmedian(np.abs(v-median),axis=0)
        cycle=1.4826*np.nanmedian(within,axis=0)
        spread=np.sqrt(between**2+cycle**2)
        n=np.isfinite(v).sum(axis=0)
        nc=np.sum([np.isfinite(r[3]).sum(axis=0) for r in group],axis=0)
        for j,p in enumerate(phase):
            for c,k in enumerate(channels):
                records.append(dict(offset_mm=o,phase_index=j,phase_mm=p,channel=k,
                                    median_adc=median[j,c],between_mad_adc=between[j,c],
                                    cycle_mad_adc=cycle[j,c],spread_adc=spread[j,c],
                                    n_runs=int(n[j,c]),n_cycles=int(nc[j,c])))
    return pd.DataFrame(records),runs


def cycle_report(data,period,channels):
    rows=[]
    # Fixed common overlap for this dataset, with actual support checked.
    phase=np.arange(12.,228.,2.)
    for rid,g in data.groupby("run_id"):
        g=g.sort_values("phase_mm")
        x=g.phase_mm.to_numpy(float)
        for c in channels:
            a=sample(x,g[c],phase)
            b=sample(x,g[c],phase+period)
            ok=np.isfinite(a)&np.isfinite(b)
            if ok.sum()<10:
                continue
            a,b=a[ok],b[ok]
            pa,pb=float(a.max()),float(b.max())
            scale=max(pa,pb)
            rows.append(dict(run_id=rid,offset_mm=g.offset_mm.iloc[0],channel=c,
                             n_pairs=int(ok.sum()),peak_cycle1=pa,peak_cycle2=pb,
                             peak_ratio=pb/pa if pa>0 else np.nan,
                             nrmse=float(np.sqrt(np.mean((a-b)**2))/scale) if scale>0 else np.nan))
    return pd.DataFrame(rows)


def plots(lut,runs,out,period,nphase,channels):
    for c in channels:
        g=lut[lut.channel==c]
        fig,ax=plt.subplots(2,1,figsize=(11,6),sharex=True)
        for a,key,title in zip(ax,["median_adc","spread_adc"],["Median ADC","Robust spread ADC"]):
            matrix=g.pivot(index="offset_mm",columns="phase_index",values=key).reindex(LEVELS).to_numpy()
            im=a.imshow(matrix,origin="lower",aspect="auto",extent=[0,period,-12.5,12.5],
                        interpolation="nearest",cmap="viridis")
            a.set_yticks(LEVELS)
            a.set_ylabel("Offset (mm)")
            a.set_title(c.upper()+" — "+title)
            fig.colorbar(im,ax=a,label="ADC")
        ax[-1].set_xlabel("Phase (mm), relative center reference")
        fig.tight_layout()
        fig.savefig(out/(c.upper()+"_lut.png"),dpi=160)
        plt.close(fig)
        fig,ax=plt.subplots(figsize=(11,5))
        for o in LEVELS:
            a=g[g.offset_mm==o].sort_values("phase_index")
            p=a.phase_mm.to_numpy()
            m=a.median_adc.to_numpy()
            s=a.spread_adc.to_numpy()
            line,=ax.plot(p,m,label=f"{o:+d} mm")
            ax.fill_between(p,m-s,m+s,color=line.get_color(),alpha=.13)
        ax.set(xlabel="Phase (mm)",ylabel="ADC",title=c.upper()+" — periodic profile and robust spread")
        ax.grid(alpha=.2)
        ax.legend()
        fig.tight_layout()
        fig.savefig(out/(c.upper()+"_profile.png"),dpi=160)
        plt.close(fig)


def self_test():
    x=np.arange(0.,511.,2.)
    frames=[]
    for o in LEVELS:
        for r in range(2):
            y=500+10*o+100*np.sin(2*np.pi*x/PERIOD)
            frames.append(pd.DataFrame(dict(run_id=f"{o}_{r}",offset_mm=o,dir_physical=0,
                         phase_mm=x,**{c:y for c in CHANNELS})))
    lut,_=build(pd.concat(frames))
    assert len(lut)==5*128*4 and lut.n_runs.min()==2
    assert np.max(np.abs(lut.spread_adc))<1
    z=sample([0,2,10],[0,2,10],[-1,0,1,5,10,11])
    assert np.isnan(z[[0,3,5]]).all() and np.allclose(z[[1,2,4]],[0,1,10])
    print("PASS: periodic LUT, run weighting, no extrapolation or interpolation over long gaps")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--input",type=Path,default=ROOT/"results/diagonal_calibration/phase_alignment/aligned.csv")
    p.add_argument("--out",type=Path,default=ROOT/"results/diagonal_calibration/lut")
    p.add_argument("--raw",action="store_true",help="Build separate LUT using unfiltered IR")
    p.add_argument("--self-test",action="store_true")
    a=p.parse_args()
    if a.self_test:
        self_test()
        return
    if a.raw and a.out==ROOT/"results/diagonal_calibration/lut":
        a.out=ROOT/"results/diagonal_calibration/lut_raw"
    channels=[c.upper() for c in CHANNELS] if a.raw else CHANNELS
    d=pd.read_csv(a.input)
    required={"phase_mm","run_id","offset_mm","dir_physical",*channels}
    if not required.issubset(d.columns):
        p.error("Missing columns: "+str(sorted(required-set(d.columns))))
    a.out.mkdir(parents=True,exist_ok=True)
    lut,runs=build(d,channels=channels)
    lut.to_csv(a.out/"lut.csv",index=False)
    report=cycle_report(d,PERIOD,channels)
    report.to_csv(a.out/"cycle_comparison.csv",index=False)
    # Store float characterization only. Quantization is a separate firmware task.
    stats=dict(period_mm=float(PERIOD),phase_points=NPHASE,phase_step_mm=float(PERIOD/NPHASE),
               offsets=LEVELS,channels=channels,runs=len(runs),input_rows=len(d),
               lut_entries=len(lut),min_runs_per_entry=int(lut.n_runs.min()),
               missing_entries=int(lut.median_adc.isna().sum()),raw=a.raw,
               phase_reference="relative center sweep; not map-anchored",
               use="offline characterization; not an independently validated estimator")
    (a.out/"metadata.json").write_text(json.dumps(stats,indent=2)+"\n",encoding="utf-8")
    if lut.median_adc.isna().any() or lut.n_runs.min()<2:
        raise SystemExit("Insufficient support: inspect lut.csv before proceeding")
    plots(lut,runs,a.out,PERIOD,NPHASE,channels)
    print(json.dumps(stats,indent=2))
    print(report.groupby("channel")[["peak_ratio","nrmse"]].median().to_string())
    print("Outputs:",a.out)


if __name__=="__main__":
    main()
