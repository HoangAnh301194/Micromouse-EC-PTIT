#!/usr/bin/env python3
"""Run-balanced reporting for diagonal observer replay."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
DEFAULT=ROOT/"results/diagonal_calibration/fusion"
KEYS=["variant","kind","scenario","method"]
TARGETS={"mae_mm":2.,"rmse_mm":3.,"sign_accuracy":.95,"center_mae_mm":2.}
SCOPES=["all","after_40mm","after_first_update","update_dropout"]


def run_metrics(d):
    result=[]
    for labels,g in d.groupby(KEYS+["run_id","nominal_mm"]):
        g=g.sort_values("ms")
        for scope in SCOPES:
            if scope=="all":
                a=g
            elif scope=="after_40mm":
                a=g[g.s_mm>=40]
            elif scope=="after_first_update":
                a=g[g.initialized]
            else:
                a=g[g.injected_update_dropout]
            if a.empty:
                continue
            e=a.error_mm.to_numpy(float)
            nonzero=abs(float(g.nominal_mm.iloc[0]))>=5
            # Smoothness is an estimator diagnostic, not a motor-command metric.
            # Use adjacent original output samples, not jumps across removed rows.
            delta=g.estimate_mm.diff().abs().loc[a.index].dropna()
            result.append(dict(zip(KEYS+["run_id","nominal_mm"],labels),scope=scope,
                n=len(a),mae_mm=float(np.mean(np.abs(e))),
                rmse_mm=float(np.sqrt(np.mean(e**2))),bias_mm=float(e.mean()),
                p95_abs_mm=float(np.percentile(np.abs(e),95)),
                max_abs_mm=float(np.max(np.abs(e))),
                mean_step_mm=float(delta.mean()),p95_step_mm=float(delta.quantile(.95)),
                sign_accuracy=float((np.sign(a.estimate_mm)==np.sign(a.nominal_mm)).mean()) if nonzero else np.nan,
                ir_update_fraction=float(a.ir_update.mean()),
                initialized_fraction=float(a.initialized.mean()),
                outside_lut_fraction=float((a.estimate_mm.abs()>10).mean())))
    return pd.DataFrame(result)


def aggregate(per,extra=()):
    keys=KEYS+list(extra)+["scope"]
    rows=[]
    for labels,g in per.groupby(keys):
        center=g[g.nominal_mm==0]
        rows.append(dict(zip(keys,labels),runs=len(g),samples=int(g.n.sum()),
            mae_mm=float(g.mae_mm.mean()),rmse_mm=float(np.sqrt(np.mean(g.rmse_mm**2))),
            bias_mm=float(g.bias_mm.mean()),mean_run_p95_mm=float(g.p95_abs_mm.mean()),
            worst_run_mae_mm=float(g.mae_mm.max()),worst_sample_abs_mm=float(g.max_abs_mm.max()),
            mean_step_mm=float(g.mean_step_mm.mean()),mean_run_p95_step_mm=float(g.p95_step_mm.mean()),
            sign_accuracy=float(g.sign_accuracy.mean()),sign_runs=int(g.sign_accuracy.notna().sum()),
            center_mae_mm=float(center.mae_mm.mean()),ir_update_fraction=float(g.ir_update_fraction.mean()),
            initialized_fraction=float(g.initialized_fraction.mean()),
            outside_lut_fraction=float(g.outside_lut_fraction.mean())))
    return pd.DataFrame(rows)


def figures(d,s,out):
    for variant in sorted(d.variant.unique()):
        base=s[(s.variant==variant)&(s.kind=="full_loro")&(s.scenario=="nominal")]
        fig,ax=plt.subplots(figsize=(11,5))
        methods=list(base.method.unique())
        x=np.arange(len(methods))
        for j,scope in enumerate(["all","after_40mm"]):
            a=base[base.scope==scope].set_index("method").reindex(methods)
            ax.bar(x+(j-.5)*.35,a.mae_mm,width=.35,label=scope)
        ax.axhline(2,color="red",ls="--",label="MAE target")
        ax.set_xticks(x,methods,rotation=15,ha="right")
        ax.set(ylabel="Run-balanced MAE (mm)",title=variant.upper()+" — open-loop observer replay")
        ax.legend()
        fig.tight_layout()
        fig.savefig(out/(variant+"_comparison.png"),dpi=160)
        plt.close(fig)
        p=d[(d.variant==variant)&(d.kind=="full_loro")&(d.scenario=="nominal")]
        fig,axs=plt.subplots(5,1,figsize=(12,12),sharex=True)
        for o,ax in zip([-10,-5,0,5,10],axs):
            for method,color in [("F1_M5_ungated","#999999"),("F2_fixed","#2166ac"),("F3_adaptive","#b2182b")]:
                for i,(_,g) in enumerate(p[(p.nominal_mm==o)&(p.method==method)].groupby("run_id")):
                    ax.plot(g.s_mm,g.estimate_mm,color=color,alpha=.65,lw=.9,label=method if i==0 else None)
            ax.axhline(o,ls="--",color="black")
            ax.set_ylabel(f"{o:+d} mm")
            ax.grid(alpha=.2)
        axs[0].legend(ncol=3,fontsize=8)
        axs[-1].set_xlabel("Encoder distance (mm)")
        fig.tight_layout()
        fig.savefig(out/(variant+"_offset_traces.png"),dpi=160)
        plt.close(fig)
        q=s[(s.variant==variant)&(s.kind=="full_loro")&(s.scope=="after_40mm")]
        fig,ax=plt.subplots(figsize=(10,5))
        for method in ["F0_odometry","F1_M5_hold","F2_fixed","F3_adaptive"]:
            a=q[q.method==method].set_index("scenario").reindex(["nominal","update_dropout","yaw_bias_pos","yaw_bias_neg"])
            ax.plot(a.index,a.mae_mm,marker="o",label=method)
        ax.set(ylabel="MAE (mm)",title=variant.upper()+" — synthetic stress replay")
        ax.legend(fontsize=8)
        ax.grid(alpha=.2)
        fig.tight_layout()
        fig.savefig(out/(variant+"_stress.png"),dpi=160)
        plt.close(fig)
        q=p[p.method=="F3_adaptive"]
        fig,axs=plt.subplots(2,1,figsize=(11,7),sharex=True)
        for _,g in q.groupby("run_id"):
            axs[0].plot(g.s_mm,g.adaptive_gain,alpha=.5,lw=.9)
            axs[1].plot(g.s_mm,g.adaptive_innovation_mm,alpha=.5,lw=.9)
        axs[0].set_ylabel("Adaptive gain (0 = no update)")
        axs[1].set_ylabel("IR innovation (mm)")
        axs[1].set_xlabel("Encoder distance (mm)")
        fig.tight_layout()
        fig.savefig(out/(variant+"_adaptive_diagnostics.png"),dpi=160)
        plt.close(fig)


def report(out):
    out=Path(out)
    d=pd.read_csv(out/"replay.csv")
    for c in ["ir_update","ir_valid","initialized","injected_update_dropout"]:
        d[c]=d[c].astype(str).str.lower().isin(["true","1"])
    assert np.isfinite(d.estimate_mm).all()
    assert np.allclose(d.error_mm,d.estimate_mm-d.nominal_mm)
    assert not d.loc[~d.ir_valid,"ir_update"].any()
    assert not d.loc[d.injected_update_dropout,"ir_update"].any()
    f=d[d.method=="F3_adaptive"]
    assert (f.loc[~f.ir_update,"adaptive_gain"]==0).all()
    assert np.allclose(f.estimate_mm,f.adaptive_prior_mm+f.adaptive_gain*f.adaptive_used_innovation_mm)
    per=run_metrics(d)
    s=aggregate(per)
    per.to_csv(out/"per_run_metrics.csv",index=False)
    s.to_csv(out/"summary.csv",index=False)
    aggregate(per,["nominal_mm"]).to_csv(out/"by_offset.csv",index=False)
    decision=[]
    for variant in sorted(d.variant.unique()):
        q=s[(s.variant==variant)&(s.kind=="full_loro")&(s.scenario=="nominal")]
        b=q[(q.method=="F1_M5_ungated")&(q.scope=="after_40mm")].iloc[0]
        all_b=q[(q.method=="F1_M5_ungated")&(q.scope=="all")].iloc[0]
        for method in ["F2_fixed","F3_adaptive"]:
            r=q[(q.method==method)&(q.scope=="after_40mm")].iloc[0]
            a=q[(q.method==method)&(q.scope=="all")].iloc[0]
            checks=dict(mae_after_warmup=bool(r.mae_mm<=2),rmse_after_warmup=bool(r.rmse_mm<=3),
                sign_after_warmup=bool(r.sign_accuracy>=.95),center_after_warmup=bool(r.center_mae_mm<=2),
                improves_m5_after_warmup=bool(r.mae_mm<b.mae_mm),
                improves_m5_rmse_after_warmup=bool(r.rmse_mm<b.rmse_mm),
                smoother_than_m5=bool(r.mean_step_mm<b.mean_step_mm),
                all_runs=bool(r.runs==b.runs),
                startup_reported=bool(a.runs==all_b.runs))
            decision.append(dict(variant=variant,method=method,offline_gate_pass=all(checks.values()),
                checks=checks,mae_all_mm=float(a.mae_mm),rmse_all_mm=float(a.rmse_mm),
                mae_after_40mm=float(r.mae_mm),center_mae_after_40mm=float(r.center_mae_mm),
                baseline_mae_all_mm=float(all_b.mae_mm),baseline_mae_after_40mm=float(b.mae_mm)))
    result=dict(targets=TARGETS,decisions=decision,
                scope="Gate evaluates post-40mm performance; startup errors separately reported.",
                limitations="Nominal manual offsets; same exploratory dataset as M5 selection; no independent ground truth or closed-loop validation.",
                stress="Injected IR update dropout does not remove IR from the phase tracker. Yaw biases are synthetic.",
                recommendation="Review per-offset, startup, and stress performance before firmware integration; no automatic promotion.")
    (out/"decision.json").write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
    figures(d,s,out)
    print(s[(s.kind=="full_loro")&(s.scenario=="nominal")&
            s.scope.isin(["all","after_40mm"])][KEYS+["scope","mae_mm","rmse_mm","sign_accuracy","center_mae_mm","mean_step_mm"]].to_string(index=False))
    print(json.dumps(result,indent=2))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,default=DEFAULT)
    a=p.parse_args()
    report(a.out)


if __name__=="__main__":
    main()
