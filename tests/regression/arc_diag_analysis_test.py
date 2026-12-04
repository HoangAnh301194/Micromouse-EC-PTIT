from pathlib import Path
import csv
import math
import sys
import tempfile
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tools"))
from arc_diag_analysis import odometry,generate,signed16

assert signed16(65535)==-1
assert signed16(32768)==-32768
rows=[dict(ms=0,enc_l=0,enc_r=0,yaw_cd=0,x=0,y=0),
      dict(ms=50,enc_l=2410,enc_r=2410,yaw_cd=0,x=0,y=1),
      dict(ms=100,enc_l=2410,enc_r=2410,yaw_cd=-9000,x=0,y=1),
      dict(ms=200,enc_l=4820,enc_r=4820,yaw_cd=-9000,x=1,y=1)]
o=odometry(rows,0)
assert math.isclose(o[-1]["x_mm"],180)
assert math.isclose(o[-1]["y_mm"],180)
assert o[-1]["gap"]==1
assert odometry([dict(ms=0,dl=1,dr=1,yaw_cd=0)])==[]
with tempfile.TemporaryDirectory() as tmp:
    base=Path(tmp)/"run.csv"
    with base.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    base.with_suffix(".events.txt").write_text(
        "MAZE,ARC_DIAG_RUN,run=1,north_yaw_cd=0\n"
        "MAZE,ARC_SUMMARY,id=1,kind=1,turn=-1,result=DONE,exit_reason=2,gz_out_d10=500,lat_valid=0,offset_valid=1,raw10=900,clamp10=860\n"
        "MAZE,ARC_PERF,level=3,ticks=100\n"
        "MAZE,RESULT,reason=DONE\n",encoding="utf-8")
    r=generate(base,False)
    assert r["arc_summary_count"]==1 and r["distance_limit_exits"]==1
    assert r["exit_gyro_abs_max_dps"]==50
    assert r["offset_clamped_count"]==1
    assert r["profile_yaw_rmse_deg"] is None
    assert base.with_suffix(".odometry.csv").exists()
    assert base.with_suffix(".performance.csv").exists()
    assert base.with_suffix(".arc_analysis.md").exists()
print("arc analysis synthetic test passed")
