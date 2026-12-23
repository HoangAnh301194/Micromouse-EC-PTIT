"""Maze debug sidecar: schema, malformed frames, isolation, flush."""
from pathlib import Path
import sys
import tempfile
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tools"))
from spp_dual_log import DualSessionLog, MAZE_DEBUG_KEYS, classify_spp_line, sensor_test_csv

def main():
    vals=["1","0"]+["0"]*(len(MAZE_DEBUG_KEYS)-2)
    line="MAZE_DBG,"+",".join(vals)
    assert classify_spp_line(line)=="data"
    assert sensor_test_csv(line)==("MAZE_DEBUG",MAZE_DEBUG_KEYS,tuple(vals))
    assert sensor_test_csv(line+",0") is None
    assert sensor_test_csv(line.replace("MAZE_DBG,1,","MAZE_DBG,2,")) is None
    with tempfile.TemporaryDirectory() as temp:
        log=DualSessionLog(temp)
        log.open_session("COM4")
        assert log.write(line) is None
        log.write("MAZE,START,mode=2,size=6,speed_pps=1130")
        path=log.write(line)
        assert path and path.name.endswith(".csv")
        burst=line.replace("MAZE_DBG,1,0,","MAZE_DBG,1,1,",1)
        assert log.write(burst)==path
        log.write("MAZE,RESULT,reason=ARC_EXIT_POSE")
        assert log.write(line) is None
        data=path.with_suffix(".debug.csv").read_text().splitlines()
        assert data==[",".join(MAZE_DEBUG_KEYS),line[9:],burst[9:]]
        log.close()
    print("maze debug sidecar PASS")
if __name__=="__main__":main()
