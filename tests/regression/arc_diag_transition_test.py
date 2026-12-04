"""V3 regression: strict evidence, fault exclusion, route/profile locks, staged grid."""
import json,sys,tempfile
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tools"))
from arc_diag_transition import BASE,GRID,frame,preflight,score,select_next,write_report,DIRECT_EXIT10,direct_next
assert len(GRID)==8 and frame(BASE)==b"jT352570;"
assert all(preflight(p)["nominal_remaining_mm"]>=4.0 for p in GRID)
assert frame(DIRECT_EXIT10)==b"jT3525100;"
assert abs(preflight(DIRECT_EXIT10)["nominal_remaining_mm"]-4.1)<1e-9
for p in ((35,45,90),(35,35,100),(35,25,110),(30,25,70)):
    try:frame(p)
    except ValueError:pass
    else:raise AssertionError("unsafe envelope")
with tempfile.TemporaryDirectory() as tmp:
    root=Path(tmp);i=0
    def run(p=BASE,reason="DONE",speed=7500,route_crc=1234,bad_profile=False,tag=3):
        global i
        i+=1;b=root/f"run{i}.csv"
        lines=[f"MAZE,START,mode=3,size=6,end_mode=1,speed_pps={speed},fast_pps={speed},gx1=5,gy1=5,gx2=5,gy2=5,lr=704,rr=815,pwm_max=1000",
               f"MAZE,ARC_DIAG_RUN,level=3,run={i},north_yaw_cd=0",
               f"MAZE,ARC_TUNE_RUN,entry10={p[0]},chain10={p[1]},exit10={p[2]},grid={tag},armed=1,profile=1,route_crc={route_crc},route_n=22,goal_steps=12",
               "MAZE,ARC_PERF,interval_gt1500=0,tx_drop=0,rx_ore=0,rx_overflow=0"]
        for j in (1,2,3):
            chain=int(j>1);entry=p[1] if chain else p[0]
            if bad_profile:entry+=1
            xx,yy,hi,ho,turn=((0,0,0,2,-1),(0,1,2,0,1),(1,1,0,2,-1))[j-1]
            result=reason if j==3 else "DONE";ok=int(result=="DONE")
            ir="10:20:704:10:20:10" if j<3 else "10:30:804:10:20:10"
            lines.append(f"MAZE,ARC_SUMMARY,id={j},kind=1,path=0,x={xx},y={yy},h_in45={hi},h_out45={ho},turn={turn},result={result},geom_valid=1,offset_valid={ok},pose_ok={ok},yaw_end_err_cd=150,gz_out_d10=450,gz_in_d10=100,fwd10=1800,raw10=860,clamp10=860,applied10=860,ir_in={ir},ir_out={ir},wall_in=1,wall_out=1,exit_reason=2,start_us={j*120000},end_us={j*120000+100000},gap_us={4294967295 if j==1 else 20000},entry_ms=8,exit_ms=60,lat_valid=0,cfg={entry}:{p[2]}:3350:2800:6000:1350:55:900:1000:{chain},start_fwd10=931")
        lines.append(f"MAZE,RESULT,reason={reason},locked=1,drops=0,ev_drops=0,arc_sum_drops=0,x=0,y=0,dir=0,steps=22")
        b.with_suffix(".events.txt").write_text("\n".join(lines))
        b.with_suffix(".arc_transfer.json").write_text(json.dumps(dict(transfer_ok=True,capture_complete=True,run=i,expected_debug=1,expected_transition=1)))
        b.with_suffix(".arc_debug.csv").write_text("index\n0\n")
        b.with_suffix(".arc_transition.csv").write_text("window,index\n0,0\n")
        b.write_text("ms,enc_l,enc_r,yaw_cd\n100,0,0,0\n150,100,100,0\n200,200,200,0\n250,300,300,0\n300,400,400,0\n350,500,500,0\n400,600,600,0\n450,700,700,0\n500,800,800,0\n")
        return b
    assert direct_next([])["params"]==DIRECT_EXIT10
    d=[score(run(DIRECT_EXIT10)) for _ in range(3)]
    assert all(q["eligible"] for q in d),d
    assert direct_next(d)["state"]=="direct_complete"
    assert direct_next([score(run(DIRECT_EXIT10,reason="ARC_EXIT_POSE"))])["state"]=="blocked"
    assert direct_next([d[0],score(run(DIRECT_EXIT10,route_crc=999))])["state"]=="blocked"
    assert select_next([])["params"]==BASE
    fail=score(run(reason="ARC_EXIT_POSE"))
    assert fail["motion_fault"] and fail["evidence_valid"] and not fail["eligible"],fail
    proposal=select_next([fail]);assert proposal["params"]==(35,25,80) and proposal["review_required"],proposal
    p=(35,25,80);r=write_report(run(p))
    assert r["eligible"] and r["metrics"]["transition_count"]==2,r
    assert r["transitions"][0]["transition_ms"]==88
    assert r["ir_trends"][0]["l0_delta"]==100
    assert select_next([fail,r])["params"]==p
    assert select_next([fail,r,r])["state"]=="blocked"
    assert not score(run(p,bad_profile=True))["evidence_valid"]
    assert not score(run(p,speed=4000))["evidence_valid"]
    assert not score(run(p,tag=1))["evidence_valid"]
    assert select_next([fail,score(run(p,route_crc=99))])["state"]=="blocked"
    assert select_next([score(run(reason="STOP"))])["state"]=="blocked"
    assert select_next([fail,score(run(p,reason="ARC_YAW_LIMIT"))])["params"]==(35,25,90)
    # Exhaust remaining staged choices with distinct evidence.
    records=[fail,r]
    for _ in range(24):
        q=select_next(records)
        if q["state"]=="complete":break
        assert q["state"]=="next",q
        records.append(score(run(tuple(q["params"]))))
    assert q["state"]=="complete" and q["best"]["n"]==3 and q["best"]["params"]!=BASE,q
    # All candidates failing is a defined terminal state, never an unsafe extrapolation.
    records=[]
    for _ in range(9):
        q=select_next(records)
        if q["state"]=="no_feasible":break
        records.append(score(run(tuple(q["params"]),reason="ARC_EXIT_POSE")))
    assert q["state"]=="no_feasible",q
print("V3 fault-aware search, route/profile and transition evidence PASS")
