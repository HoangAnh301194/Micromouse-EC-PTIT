"""Maze SPP regression: configuration/map decoding and isolated CSV+event session."""
from pathlib import Path
import sys
import tempfile
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from classic_spp_protocol import MazeState
from spp_dual_log import MAZE_KEYS, DualSessionLog, classify_spp_line, sensor_test_csv

def main():
    m = MazeState()
    cfg = "MAZE,VALUES,size=5,gx1=4,gy1=4,gx2=4,gy2=4,end_mode=0,exp_pps=5000,fast_pps=7000,busy=0"
    assert m.apply(cfg) and m.config["exp_pps"] == 5000
    assert m.apply(cfg.replace("end_mode=0", "end_mode=2")) and m.config["end_mode"] == 2
    assert "ignored" in m.apply(cfg.replace("end_mode=0", "end_mode=3"))
    assert m.apply(cfg) and m.config["end_mode"] == 0
    assert m.n == 16
    rows = m._boundary(5)
    raw = b"MAP1"+bytes((5,5,0,0))+bytes(v for row in rows for v in row)
    crc = zlib.crc32(raw)&0xFFFFFFFF
    m.apply(f"MAPCFG,w=5,h=5,fmt=1,len={len(raw)},crc={crc:08X},src=CONFIG")
    for y,row in enumerate(rows):
        m.apply(f"MAPROW,y={y},hex="+''.join(f"{v:X}" for v in row))
    assert "MAP PASS" in m.apply(f"MAPEND,crc={crc:08X},rows=5")
    assert m.n == 5 and m.goal_rect == (4,4,4,4)
    m.apply("CELL:0,0,C,0")
    assert (0,0) in m.visited
    assert m.apply("MAZE,POSE,x=4,y=4,dir=3") and (m.x,m.y,m.direction)==(4,4,3)
    assert "ignored" in m.apply(cfg.replace("exp_pps=5000","exp_pps=9999"))
    data = dict.fromkeys(MAZE_KEYS, 0)
    data.update(ms=50, mode=2, st=3, sp_l=4900, sp_r=5000, target=2410)
    line = "MAZE_CSV,"+",".join(f"{k}={data[k]}" for k in MAZE_KEYS)
    assert classify_spp_line(line)=="data"
    assert classify_spp_line("MAZE,RESULT,reason=DONE")=="status"
    assert sensor_test_csv(line)[0]=="MAZE"
    assert sensor_test_csv(line+",ms=60") is None
    assert sensor_test_csv(line.replace("mode=2","mode=7")) is None
    arc_line = line.replace("mode=2","mode=3").replace("st=3","st=13")
    assert sensor_test_csv(arc_line)[0]=="MAZE"
    assert sensor_test_csv(arc_line.replace("st=13","st=14"))[0]=="MAZE"
    assert sensor_test_csv(arc_line.replace("st=13","st=15"))[0]=="MAZE"
    with tempfile.TemporaryDirectory() as temp:
        log = DualSessionLog(temp)
        log.open_session("COM9")
        assert log.write(line) is None
        log.write("MAZE,START,mode=2,size=5,speed_pps=5000")
        p=log.write(line)
        assert p is not None and p.parent.name=="maze_runs"
        log.write("CELL:0,0,C,0")
        log.write("MAZE,LC,step=0,edge=3,side=1,cell=0,dx100=100,cum100=100")
        log.write("MAZE,RESULT,reason=DONE,locked=1")
        assert log.write(line) is None
        assert len(p.read_text().splitlines())==2
        events=p.with_suffix(".events.txt").read_text()
        assert "MAZE,START" in events and "CELL:" in events and "edge=3" in events and "reason=DONE" in events
        log.close()
    print("PASS Maze SPP configuration, MAP1, pose, strict CSV, run lifecycle and event sidecar")

if __name__ == "__main__":
    main()
