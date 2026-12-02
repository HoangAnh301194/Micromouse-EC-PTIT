"""LC manual sweep host logging lifecycle."""
from pathlib import Path
from tempfile import TemporaryDirectory
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tools"))
from spp_dual_log import DualSessionLog, sensor_test_csv, classify_spp_line, LC_CAL_KEYS
def main():
    sample="LC_CAL_CSV,ms=20,kind=3,repeat=1,x100=12000,enc_l=1605,enc_r=1608,L0=430,R0=500,L45=80,R45=90,L90=60,R90=65,yaw_cd=0"
    assert classify_spp_line(sample)=="data"
    assert sensor_test_csv(sample)[0]=="LC_CAL"
    assert sensor_test_csv(sample.replace("kind=3","kind=4")) is None
    assert sensor_test_csv(sample+",ms=5") is None
    with TemporaryDirectory() as d:
        l=DualSessionLog(Path(d))
        assert l.write(sample) is None
        l.write("LC_CAL,START,kind=3,repeat=1,cell_mm=180,locked=1")
        p=l.write(sample)
        assert p and p.parent.name=="wall_enter"
        assert p.read_text().splitlines()[0]==",".join(LC_CAL_KEYS)
        l.write("LC_CAL,RESULT,reason=DONE,kind=3,count=1")
        l.write("LC_CAL,END,reason=DONE")
        assert l.write(sample) is None
        assert "reason=DONE" in p.with_suffix(".events.txt").read_text()
        l.close()
    print("PASS manual calibration CSV schema, separate folders and lifecycle")
if __name__=="__main__":main()
