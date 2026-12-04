#!/usr/bin/env python3
"""Reproduce checked-in EMA C LUT (round to nearest, no extrapolation)."""
import argparse
from pathlib import Path
import numpy as np
import pandas as pd
from diagonal_lut_builder import LEVELS, NPHASE, CHANNELS
ROOT=Path(__file__).resolve().parents[1]

def render(path):
    d=pd.read_csv(path).set_index(["offset_mm","phase_index","channel"])
    idx=pd.MultiIndex.from_product([LEVELS,range(NPHASE),CHANNELS])
    if len(d)!=len(idx) or not d.index.is_unique or set(d.index)!=set(idx):
        raise ValueError("Incomplete or duplicate LUT")
    lines=['#include "diagonal_fusion_core.h"',
           '/* Generated from EMA lut.csv, commit 9c7ac59. Relative phase, Fomex. */',
           'const DiagLut DiagLut_Fomex = {']
    for field in ["median_adc","spread_adc"]:
        a=d[field].reindex(idx).to_numpy(float)
        if not np.isfinite(a).all() or (a<0).any() or (a>4095).any():
            raise ValueError("Invalid ADC or spread")
        a=np.floor(a+.5).astype(int).reshape(5,128,4)
        lines.append("  {")
        for o in a:
            lines.append("    {")
            lines.extend("      {"+",".join(map(str,row))+"}," for row in o)
            lines.append("    },")
        lines.append("  },")
    return "\n".join(lines+["};",""])

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--input",type=Path,default=ROOT/"results/diagonal_calibration/lut/lut.csv")
    p.add_argument("--out",type=Path,default=ROOT/"src/diagonal_lut_data.c")
    p.add_argument("--check",action="store_true")
    a=p.parse_args()
    s=render(a.input)
    if a.check:
        if a.out.read_text()!=s:
            raise SystemExit("C LUT differs from source")
        print("PASS: C LUT matches CSV")
    else:
        a.out.write_text(s,encoding="utf-8")
if __name__=="__main__":
    main()
