#!/usr/bin/env python3
"""Summarize held-out diagonal IR benchmark outputs; no model fitting."""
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
DEFAULT=ROOT/"results/diagonal_calibration/benchmark"
KEYS=["variant","kind","method","mode"]
TARGETS=dict(mae_mm=2.,rmse_mm=3.,sign_accuracy=.95,coverage=.80)


def metrics(g):
    e=g.error_mm.to_numpy(float)
    nz=g.nominal_mm.abs()>=5
    sign=(np.sign(g.loc[nz,"estimate_mm"])==np.sign(g.loc[nz,"nominal_mm"]))
    return dict(n=len(g),mae_mm=float(np.mean(np.abs(e))) if len(e) else np.nan,
                rmse_mm=float(np.sqrt(np.mean(e**2))) if len(e) else np.nan,
                p95_abs_mm=float(np.percentile(np.abs(e),95)) if len(e) else np.nan,
                bias_mm=float(np.mean(e)) if len(e) else np.nan,
                sign_n=int(nz.sum()),sign_accuracy=float(sign.mean()) if len(sign) else np.nan)


def run_metrics(d):
    rows=[]
    for labels,g in d.groupby(KEYS+["run_id","nominal_mm"],sort=True):
        base=dict(zip(KEYS+["run_id","nominal_mm"],labels))
        for scope in ["all","accepted"]:
            a=g if scope=="all" else g[g.accepted]
            rows.append(dict(**base,scope=scope,coverage=len(a)/len(g),total=len(g),**metrics(a)))
    return pd.DataFrame(rows)


def aggregate(per):
    rows=[]
    for labels,g in per.groupby(KEYS+["scope"],sort=True):
        base=dict(zip(KEYS+["scope"],labels))
        # Each test run gets equal weight, irrespective of push speed or sample count.
        good=g[g.n>0]
        rows.append(dict(**base,runs=len(g),runs_with_predictions=len(good),
            samples=int(g.n.sum()),coverage=float(g.coverage.mean()),
            mae_mm=float(good.mae_mm.mean()),
            rmse_mm=float(np.sqrt(np.mean(good.rmse_mm**2))),
            mean_run_p95_mm=float(good.p95_abs_mm.mean()),
            worst_run_mae_mm=float(good.mae_mm.max()),
            bias_mm=float(good.bias_mm.mean()),
            sign_accuracy=float(good.sign_accuracy.mean()),
            sign_runs=int(good.sign_accuracy.notna().sum())))
    return pd.DataFrame(rows)


def plots(d,summary,out):
    full=summary[(summary.kind=="full_loro") & (summary.scope=="all")]
    for variant in sorted(full.variant.unique()):
        g=full[full.variant==variant].copy()
        g["label"]=g.method+"\n"+g["mode"]
        fig,ax=plt.subplots(figsize=(13,5))
        ax.bar(g.label,g.mae_mm)
        ax.axhline(2,color="red",ls="--",label="Provisional MAE goal")
        ax.set(ylabel="Run-balanced MAE (mm)",title=variant.upper()+" — ungated, held-out runs")
        ax.tick_params(axis="x",labelsize=8)
        ax.legend()
        fig.tight_layout()
        fig.savefig(out/(variant+"_method_comparison.png"),dpi=160)
        plt.close(fig)
        a=summary[(summary.variant==variant)&(summary.kind=="full_loro")&
                  (summary.scope=="accepted")&(summary["mode"]=="causal")]
        fig,ax=plt.subplots(figsize=(7,5))
        ax.scatter(a.coverage*100,a.mae_mm)
        for _,r in a.iterrows():
            ax.annotate(r.method,(r.coverage*100,r.mae_mm),xytext=(4,5),textcoords="offset points")
        ax.axvline(80,ls="--",color="gray")
        ax.axhline(2,ls="--",color="gray")
        ax.set(xlabel="Accepted coverage (%)",ylabel="Accepted run-balanced MAE (mm)",
               title=variant.upper()+" — accuracy versus rejection")
        ax.grid(alpha=.2)
        fig.tight_layout()
        fig.savefig(out/(variant+"_coverage.png"),dpi=160)
        plt.close(fig)
        g=d[(d.variant==variant)&(d.kind=="full_loro")&
            (d.method=="M5_weighted")&(d["mode"]=="causal")]
        fig,axs=plt.subplots(5,1,figsize=(12,12),sharex=True)
        for o,ax in zip([-10,-5,0,5,10],axs):
            for _,r in g[g.nominal_mm==o].groupby("run_id"):
                line,=ax.plot(r.s_mm,r.estimate_mm,alpha=.65,lw=1)
                r=r[r.accepted]
                ax.scatter(r.s_mm,r.estimate_mm,s=5,color=line.get_color())
            ax.axhline(o,color="black",ls="--")
            ax.set_ylabel(f"{o:+d} mm")
            ax.set_ylim(-11,11)
            ax.grid(alpha=.15)
        axs[-1].set_xlabel("Encoder distance (mm)")
        fig.suptitle(variant.upper()+" — M5 causal offset traces (dots accepted)")
        fig.tight_layout()
        fig.savefig(out/(variant+"_offset_traces.png"),dpi=160)
        plt.close(fig)
        fig,ax=plt.subplots(figsize=(11,5))
        for _,r in g.groupby("run_id"):
            ax.plot(r.s_mm,r.phase_proxy_error_mm,lw=.9,alpha=.65)
        ax.axhline(0,color="black",ls="--")
        ax.set(xlabel="Encoder distance (mm)",ylabel="Circular phase disagreement (mm)",
               title=variant.upper()+" — causal phase vs full-sweep proxy (not ground truth)")
        ax.grid(alpha=.2)
        fig.tight_layout()
        fig.savefig(out/(variant+"_phase_disagreement.png"),dpi=160)
        plt.close(fig)


def report(out):
    out=Path(out)
    d=pd.read_csv(out/"predictions.csv")
    folds=pd.read_csv(out/"folds.csv")
    d["accepted"]=d.accepted.astype(str).str.lower().isin(["true","1"])
    d["phase_ready"]=d.phase_ready.astype(str).str.lower().isin(["true","1"])
    assert np.isfinite(d.estimate_mm).all()
    assert d.estimate_mm.between(-10,10).all()
    assert np.allclose(d.error_mm,d.estimate_mm-d.nominal_mm)
    for r in folds.itertuples():
        assert r.run_id not in r.training_ids.split("|")
    per=run_metrics(d)
    summary=aggregate(per)
    per.to_csv(out/"per_run_metrics.csv",index=False)
    summary.to_csv(out/"summary.csv",index=False)
    # By-offset macro aggregation: same metrics, only the chosen label subset.
    by=[]
    for o,g in per.groupby("nominal_mm"):
        a=aggregate(g)
        a["nominal_mm"]=o
        by.append(a)
    pd.concat(by,ignore_index=True).to_csv(out/"by_offset.csv",index=False)
    # Relative phase disagreement with an offline alignment proxy, never true
    # phase error. Deduplicate repeated method rows before computing.
    ph=d.drop_duplicates(["variant","run_id","ms","s_mm"])
    phases=[]
    for labels,g in ph.groupby(["variant","kind","run_id"]):
        q=g[g.phase_proxy_error_mm.notna()]
        a=q[q.phase_ready]
        phases.append(dict(zip(["variant","kind","run_id"],labels),
            samples=len(g),ready_coverage=float(g.phase_ready.mean()),
            proxy_mae_all=float(q.phase_proxy_error_mm.abs().mean()),
            proxy_mae_ready=float(a.phase_proxy_error_mm.abs().mean()),
            first_ready_mm=float(g.loc[g.phase_ready,"s_mm"].min())))
    pd.DataFrame(phases).to_csv(out/"phase_diagnostics.csv",index=False)
    # Candidate promotion requires both unconditional and accepted error
    # targets, adequate coverage, and predictions from every full run.
    gate=summary[(summary.kind=="full_loro")&(summary["mode"]=="causal")]
    decisions=[]
    for (variant,method),g in gate.groupby(["variant","method"]):
        a=g[g.scope=="all"].iloc[0]
        b=g[g.scope=="accepted"].iloc[0]
        checks=dict(all_mae=bool(a.mae_mm<=2),all_rmse=bool(a.rmse_mm<=3),
                    all_sign=bool(a.sign_accuracy>=.95),accepted_mae=bool(b.mae_mm<=2),
                    accepted_rmse=bool(b.rmse_mm<=3),accepted_sign=bool(b.sign_accuracy>=.95),
                    coverage=bool(b.coverage>=.8),all_runs=bool(b.runs_with_predictions==a.runs),
                    all_sign_runs=bool(b.sign_runs==a.sign_runs))
        decisions.append(dict(variant=variant,method=method,offline_gate_pass=all(checks.values()),checks=checks))
    result=dict(targets=TARGETS,decisions=decisions,
        warning="Nominal offsets only. Passing is not hardware validation; thresholds provisional.",
        next_step="Observer design/replay only after reviewing errors and coverage. No automatic firmware changes.",
        no_predictions=folds.loc[folds.rows==0,["variant","run_id","kind"]].to_dict("records"))
    (out/"decision.json").write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
    plots(d,summary,out)
    print(summary[summary.kind=="full_loro"][KEYS+["scope","runs","coverage","mae_mm","rmse_mm","sign_accuracy"]].to_string(index=False))
    print(json.dumps(result,indent=2))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,default=DEFAULT)
    a=p.parse_args()
    report(a.out)


if __name__=="__main__":
    main()
