"""Maze SPP regression: configuration/map decoding and isolated CSV+event session."""
from pathlib import Path
import sys
import tempfile
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from classic_spp_protocol import (MazeState, encode_wall_edits, export_ascii_maze,
                                  parse_ascii_maze, wall_edits_from_walls)
from spp_dual_log import DGC_KEYS, MAZE_KEYS, DualSessionLog, classify_spp_line, sensor_test_csv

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
    data.update(ms=50, mode=2, st=3, sp_l=4900, sp_r=5000, target=2410, l45=321, r45=987)
    line = "MAZE_CSV,"+",".join(f"{k}={data[k]}" for k in MAZE_KEYS)
    assert classify_spp_line(line)=="data"
    assert classify_spp_line("MAZE,RESULT,reason=DONE")=="status"
    assert sensor_test_csv(line) == ("MAZE", MAZE_KEYS, tuple(str(data[k]) for k in MAZE_KEYS))
    assert MAZE_KEYS[-2:] == ("l45", "r45")
    legacy_line = line.rsplit(",l45=", 1)[0]
    assert sensor_test_csv(legacy_line)[2][-2:] == ("", "")
    assert sensor_test_csv(legacy_line + ",l45=321") is None
    assert sensor_test_csv(legacy_line + ",r45=987") is None
    assert sensor_test_csv(line.replace("l45=321", "l45=4096")) is None
    assert sensor_test_csv(line.replace("r45=987", "r45=-1")) is None
    assert sensor_test_csv(line.replace("l45=321", "l45=bad")) is None
    assert sensor_test_csv(line.replace("l45=321", "l45=0").replace("r45=987", "r45=4095")) is not None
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
        assert log.write(legacy_line) == p
        log.write("CELL:0,0,C,0")
        log.write("MAZE,LC,step=0,edge=3,side=1,cell=0,dx100=100,cum100=100")
        log.write("MAZE,RESULT,reason=DONE,locked=1")
        assert log.write(line) is None
        rows = [row.split(",") for row in p.read_text().splitlines()]
        assert len(rows) == 3 and all(len(row) == len(MAZE_KEYS) for row in rows)
        assert rows[0] == list(MAZE_KEYS)
        assert rows[1][-2:] == ["321", "987"]
        assert rows[2][-2:] == ["", ""]
        events=p.with_suffix(".events.txt").read_text()
        assert "MAZE,START" in events and "CELL:" in events and "edge=3" in events and "reason=DONE" in events
        log.close()
    dgc = dict.fromkeys(DGC_KEYS, 100)
    dgc.update(ms=40, offset_mm=-5, dir=1, repeat=1, s100=120, scan=2)
    frame = "DGC_CSV," + ",".join(f"{k}={dgc[k]}" for k in DGC_KEYS)
    assert classify_spp_line(frame) == "data"
    assert sensor_test_csv(frame) == ("DGC", DGC_KEYS, tuple(str(dgc[k]) for k in DGC_KEYS))
    assert sensor_test_csv(frame.replace("offset_mm=-5","offset_mm=-3")) is None
    assert sensor_test_csv(frame.replace("L45=100","L45=4096")) is None
    assert sensor_test_csv(frame.replace("dir=1","dir=2")) is None
    assert sensor_test_csv(frame + ",ms=40") is None
    with tempfile.TemporaryDirectory() as temp:
        log = DualSessionLog(temp)
        log.open_session("COM9")
        assert log.write(frame) is None
        log.write("DGC,START,offset_mm=-5,dir=1,repeat=1,target_mm=764")
        p=log.write(frame)
        assert p is not None and p.parent.name=="offset_-5_mm" and p.parent.parent.name=="reverse"
        assert log.write(frame.replace("repeat=1","repeat=2")) is None
        log.write("DGC,PROGRESS,s100=120")
        log.write("DGC,END,reason=DONE,samples=1,drops=0,max_gap100=120")
        assert log.write(frame) is None
        assert p.read_text().splitlines()==[",".join(DGC_KEYS),",".join(str(dgc[k]) for k in DGC_KEYS)]
        assert "reason=DONE" in p.with_suffix(".events.txt").read_text()
        log.close()
    print("PASS Maze and diagonal calibration SPP CSV validation, labels, lifecycle and event sidecar")

    # ASCII map export/import round-trip, manual edits, and error handling
    ascii_text = export_ascii_maze(m, draft={(0, 0, 1): True, (1, 1, 0): True})
    parsed = parse_ascii_maze(ascii_text)
    assert parsed["n"] == 5 and parsed["goal_rect"] == (4, 4, 4, 4) and parsed["end_mode"] == 0
    assert (parsed["walls"][0][0] & 2) and (parsed["walls"][0][1] & 8)
    assert (parsed["walls"][1][1] & 1) and (parsed["walls"][2][1] & 4)
    edits = wall_edits_from_walls(parsed["n"], parsed["walls"])
    assert len(edits) == 2 * 5 * 4
    frame_w = encode_wall_edits(parsed["n"], crc, edits)
    assert frame_w.startswith(b"w") and frame_w.endswith(b";")

    # Parse without header, inferring size=4 and goal_rect from 'G' cells, with trimmed trailing spaces
    no_header = "\n".join(
        line.rstrip()
        for line in [
            "+---+---+---+---+",
            "|               |",
            "+   +---+   +   +",
            "|   | G   G |   |",
            "+   +   +   +   +",
            "|   | G   G     |",
            "+   +---+   +   +",
            "| S |           |",
            "+---+---+---+---+",
        ]
    )
    p4 = parse_ascii_maze(no_header)
    assert p4["n"] == 4 and p4["goal_rect"] == (1, 1, 2, 2)
    assert (p4["walls"][0][0] & 2) and not (p4["walls"][0][0] & 1)
    assert (p4["walls"][1][1] & 4) and not (p4["walls"][1][1] & 2)

    for bad in ("+---+\n|   |\n+---+", "# size=6\n" + no_header, no_header.replace("---", "===", 1)):
        try:
            parse_ascii_maze(bad)
        except ValueError:
            pass
        else:
            raise AssertionError(f"Expected ValueError for invalid ASCII maze: {bad!r}")
    print("PASS ASCII map export/import round-trip, headerless inference and validation")

if __name__ == "__main__":
    main()
