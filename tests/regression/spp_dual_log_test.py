"""Regression for explicit Encoder Log Receive Start/Stop and DATA-only CSV."""
from pathlib import Path
from tempfile import TemporaryDirectory
import sys
import csv

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from spp_dual_log import (
    DualSessionLog, classify_spp_line, sensor_test_csv, TEST_CSV_COLUMNS,
    is_menu_navigation_line,
)


def read_csv(path):
    with path.open(newline="", encoding="utf-8") as file:
        return list(csv.reader(file))


def main():
    t0 = "2026-11-23T15:33:40.852"
    t1 = "2026-11-23T15:33:56.848"
    t2 = "2026-11-23T15:34:05.123"
    t3 = "2026-11-23T15:34:20.123"
    old_frame = (
        "ENC,ms=128650,dt_ms=50,left=2620,right=4230,delta_l=0,"
        "delta_r=0,pps_l=0,pps_r=0,window_l=0,window_r=0"
    )
    assert classify_spp_line("Selected encoder option 1: Log Receive") == "status"
    assert classify_spp_line("TEST STREAM STARTED: Encoder Test") == "status"
    assert classify_spp_line("ENC,0,-5") == "data"
    assert sensor_test_csv(old_frame, host_time=t0) == (
        "ENC", ("timestamp", "ENC_L", "ENC_R"), (t0, "2620", "4230"))
    assert sensor_test_csv("ENC,0,-5", host_time=t0)[2] == (t0, "0", "-5")
    assert TEST_CSV_COLUMNS["ENC"] == ("timestamp", "ENC_L", "ENC_R")
    assert sensor_test_csv("ENC,bad,1") is None
    onebox_frame = "ONEBOX_CSV,ms=500,left=2400,right=2390,pwm_l=175,pwm_r=160"
    assert classify_spp_line(onebox_frame) == "data"
    assert classify_spp_line("ONEBOX,START,target_l=2400") == "status"
    assert sensor_test_csv(onebox_frame, host_time=t0) == (
        "ONEBOX", ("timestamp", "t_ms", "ENC_L", "ENC_R", "PWM_L", "PWM_R", "REF_L_PPS", "REF_R_PPS", "SPEED_L_PPS", "SPEED_R_PPS", "DELTA_L", "DELTA_R", "SYNC_ERROR", "REMAIN_COUNTS", "PHASE"),
        (t0, "500", "2400", "2390", "175", "160", "", "", "", "", "", "", "", "", ""))
    assert sensor_test_csv(onebox_frame + ",ref_l=1100,ref_r=1100,speed_l=1050,speed_r=1090", host_time=t0)[2][6:10] == ("1100", "1100", "1050", "1090")
    assert sensor_test_csv("ONEBOX_CSV,ms=bad,left=1,right=2,pwm_l=3,pwm_r=4") is None

    with TemporaryDirectory() as temp:
        root = Path(temp) / "logs" / "spp_runs"
        log = DualSessionLog(root)
        log.open_session("COM16")
        for msg in (
            "SPP CONNECTED",
            "BOOT,READY,MPU=OK",
            "Selected mode 7: System Test",
            "System Test: choose IR / Encoder / MPU / Back",
            "System Test 2: Encoder Test",
            "Encoder Test: choose Log Receive / motion tests / Back",
            "Selected test 2: Encoder Test",
            "Encoder Test option 2: 1 Box Forward",
            "Selected encoder option 2: 1 Box Forward (NOT IMPLEMENTED; MOTOR LOCKED)",
        ):
            log.write(msg, host_time=t0)
        assert log.write("ENC,9,9", host_time=t0) is None
        assert not root.exists()  # No status files, no accidental CSV.

        log.write("Encoder Test option 1: Log Receive")
        log.write("Selected encoder option 1: Log Receive")
        assert log.write("ENC,10,11", host_time=t0) is None
        assert not root.exists()  # Select = ARMED, not RECORDING.

        # Start #1 immediately creates a fresh timestamp-named CSV.
        log.write("TEST STREAM STARTED: Encoder Test", host_time=t0)
        folder = root / "mode 7 - encoder test - log receiver"
        e1 = folder / "20261123_153340_852000_COM16.csv"
        assert e1.is_file()
        assert read_csv(e1) == [["timestamp", "ENC_L", "ENC_R"]]
        assert log.write("ENC,0,-5", host_time=t0) == e1
        assert log.write("ENC,12,13", host_time=t1) == e1
        assert log.write("IR,ms=1,valid=1,L0=1,L45=2,L90=3,R0=4,R45=5,R90=6") is None
        assert log.write("MPU,valid=1,yaw_cd=10,gz_cd=20") is None
        assert log.write("ENC,bad,10") is None

        # Stop closes and saves the first take. Repeating Stop is inert.
        log.write("TEST STREAM STOPPED: Encoder Test", host_time=t1)
        assert log.last_saved_path == e1
        assert log._active_file is None
        assert log.write("ENC,777,888", host_time=t1) is None
        log.write("TEST STREAM STOPPED: Encoder Test", host_time=t1)
        assert list(folder.glob("*.csv")) == [e1]
        assert read_csv(e1) == [
            ["timestamp", "ENC_L", "ENC_R"],
            [t0, "0", "-5"],
            [t1, "12", "13"],
        ]

        # Start #2 produces another FILE inside the SAME static folder.
        log.write("TEST STREAM STARTED: Encoder Test", host_time=t2)
        e2 = folder / "20261123_153405_123000_COM16.csv"
        assert e2.is_file() and e2 != e1
        assert log.write(old_frame, host_time=t2) == e2
        log.write("TEST STREAM STOPPED: Encoder Test", host_time=t3)
        assert log.last_saved_path == e2
        assert read_csv(e2) == [
            ["timestamp", "ENC_L", "ENC_R"],
            [t2, "2620", "4230"],
        ]
        assert len(list(folder.glob("*.csv"))) == 2
        assert read_csv(e1)[-1] == [t1, "12", "13"]  # Must not append.

        # Quick Start->Stop with zero samples still saves a header-only CSV.
        log.write("TEST STREAM STARTED: Encoder Test", host_time=t2)
        e3 = folder / "20261123_153405_123000_COM16_01.csv"
        assert e3.is_file()
        log.write("TEST STREAM STOPPED: Encoder Test", host_time=t2)
        assert read_csv(e3) == [["timestamp", "ENC_L", "ENC_R"]]
        assert len(list(folder.glob("*.csv"))) == 3

        # Leaving Log Receive closes the current take and blocks stray ENC.
        log.write("Encoder Test option 3: 5 Box Forward")
        log.write("Selected encoder option 3: 5 Box Forward (NOT IMPLEMENTED; MOTOR LOCKED)")
        assert log.write("ENC,100,100", host_time=t2) is None
        assert len(list(folder.glob("*.csv"))) == 3
        # A one-box selection is idle; no file until an MCU START ACK.
        log.write("Encoder Test option 2: 1 Box Forward")
        log.write("Selected encoder option 2: 1 Box Forward (ARMED; press Start)")
        assert log.write(onebox_frame, host_time=t0) is None
        assert log.write("ONEBOX,REJECT,reason=MOTOR_NOT_READY", host_time=t0) is None
        motion_dir = root / "mode 7 - encoder test - 1 box forward"
        assert not motion_dir.exists()
        log.write("ONEBOX,START,target_l=2400,target_r=2390,pwm_max=200",
                  host_time=t0)
        motion1 = motion_dir / "20261123_153340_852000_COM16.csv"
        assert motion1.exists()
        assert read_csv(motion1) == [
            ["timestamp", "t_ms", "ENC_L", "ENC_R", "PWM_L", "PWM_R", "REF_L_PPS", "REF_R_PPS", "SPEED_L_PPS", "SPEED_R_PPS", "DELTA_L", "DELTA_R", "SYNC_ERROR", "REMAIN_COUNTS", "PHASE"]]
        assert log.write("ONEBOX_CSV,ms=0,left=100,right=150,pwm_l=0,pwm_r=0",
                         host_time=t0) == motion1
        assert log.write(onebox_frame, host_time=t1) == motion1
        assert log.write("ENC,999,999", host_time=t1) is None
        assert log.write("MPU,valid=0", host_time=t1) is None
        assert log.write("ONEBOX_CSV,ms=601,left=2501,right=2491,pwm_l=0,pwm_r=0",
                         host_time=t2) == motion1
        log.write("ONEBOX,RESULT,reason=DONE,L=2401,R=2391,ms=501,locked=1",
                  host_time=t2)
        assert log.last_saved_path == motion1 and log._active_file is None
        assert log.write(onebox_frame, host_time=t2) is None
        assert read_csv(motion1) == [
            ["timestamp", "t_ms", "ENC_L", "ENC_R", "PWM_L", "PWM_R", "REF_L_PPS", "REF_R_PPS", "SPEED_L_PPS", "SPEED_R_PPS", "DELTA_L", "DELTA_R", "SYNC_ERROR", "REMAIN_COUNTS", "PHASE"],
            [t0, "0", "100", "150", "0", "0", "", "", "", "", "", "", "", "", ""],
            [t1, "500", "2400", "2390", "175", "160", "", "", "", "", "", "", "", "", ""],
            [t2, "601", "2501", "2491", "0", "0", "", "", "", "", "", "", "", "", ""]]

        # Second motor Start must produce ANOTHER file in the same folder,
        # even when the previous take ended due to emergency Stop.
        log.write("ONEBOX,START,target_l=2400,target_r=2390,pwm_max=200",
                  host_time=t3)
        motion2 = motion_dir / "20261123_153420_123000_COM16.csv"
        assert motion2.is_file() and motion2 != motion1
        log.write("ONEBOX_CSV,ms=15,left=-5,right=-9,pwm_l=120,pwm_r=125",
                  host_time=t3)
        log.write("ONEBOX,RESULT,reason=STOP,L=-5,R=-9,ms=15,locked=1",
                  host_time=t3)
        assert log.last_saved_path == motion2
        assert read_csv(motion2) == [
            ["timestamp", "t_ms", "ENC_L", "ENC_R", "PWM_L", "PWM_R", "REF_L_PPS", "REF_R_PPS", "SPEED_L_PPS", "SPEED_R_PPS", "DELTA_L", "DELTA_R", "SYNC_ERROR", "REMAIN_COUNTS", "PHASE"],
            [t3, "15", "-5", "-9", "120", "125", "", "", "", "", "", "", "", "", ""]]
        assert read_csv(motion1)[-1][4:6] == ["0", "0"]
        assert len(list(motion_dir.glob("*.csv"))) == 2
        log.write("Encoder Test: back to System Test")

        # IR/MPU retained their original, isolated per-test folder behavior.
        log.write("System Test 3: MPU Test")
        log.write("Selected test 3: MPU Test")
        assert log.write("MPU,valid=1,yaw_cd=9000,gz_cd=0", host_time=t2) is None
        log.write("TEST STREAM STARTED: MPU Test", host_time=t2)
        m1 = log.write("MPU,ms=50,valid=1,age_us=25,yaw_cd=12,gz_cd=-2", host_time=t2)
        assert m1.parent.name.startswith("Mode 7 - MPU Test - ")
        assert read_csv(m1) == [["timestamp", "mcu_ms", "valid", "yaw_deg", "age_us", "gz_dps"], [t2, "50", "1", "0.12", "25", "-0.02"]]
        log.write("MPU,ms=100,valid=0,age_us=10000")
        assert read_csv(m1)[-1][1:] == ["100", "0", "", "10000", ""]
        log.write("TEST STREAM STOPPED: MPU Test", host_time=t2)
        assert log.last_saved_path == m1
        log.write("TEST STREAM STARTED: MPU Test", host_time=t3)
        m2 = log.write("MPU,ms=200,valid=1,age_us=30,yaw_cd=-9000,gz_cd=0", host_time=t3)
        assert m2 != m1 and read_csv(m2)[-1][3] == "-90.00"
        log.write("TEST STREAM STOPPED: MPU Test", host_time=t3)
        log.write("System Test 1: IR Test")
        log.write("Selected test 1: IR Test")
        i1 = log.write(
            "IR,ms=150,valid=1,age_us=25,scan=11,"
            "L0=10,L45=11,L90=12,R0=13,R45=14,R90=15", host_time=t2)
        assert i1.parent.name.startswith("Mode 7 - IR Test - ")
        assert read_csv(i1) == [
            ["valid", "L0", "L45", "L90", "R0", "R45", "R90"],
            ["1", "10", "11", "12", "13", "14", "15"],
        ]
        # Unified menu IR Log Start/Stop must split each distance take into a separate CSV.
        log.write("DW,MENU,page=5,focus=0,active=0,stream=0", host_time=t2)
        assert log.write("IR,ms=160,valid=1,age_us=20,scan=12,L0=99,L45=1,L90=1,R0=1,R45=1,R90=1", host_time=t2) is None
        log.write("TEST STREAM STARTED: IR Test", host_time=t2)
        i2 = log.write(
            "IR,ms=200,valid=1,age_us=25,scan=13,"
            "L0=800,L45=200,L90=15,R0=20,R45=30,R90=14", host_time=t2)
        log.write("TEST STREAM STOPPED: IR Test", host_time=t2)
        assert i2 != i1 and log.last_saved_path == i2 and log._active_file is None
        assert log.write("IR,ms=250,valid=1,age_us=25,scan=14,L0=500,L45=1,L90=1,R0=1,R45=1,R90=1", host_time=t2) is None
        log.write("TEST STREAM STARTED: IR Test", host_time=t3)
        i3 = log.write(
            "IR,ms=300,valid=1,age_us=25,scan=15,"
            "L0=450,L45=120,L90=15,R0=20,R45=30,R90=14", host_time=t3)
        log.write("TEST STREAM STOPPED: IR Test", host_time=t3)
        assert i3 != i2 and read_csv(i2)[-1][1] == "800" and read_csv(i3)[-1][1] == "450"

        log.write("MPU Test: choose MPU Log / Pivot / Back")
        log.write("Selected mpu option 2: Pivot 90 Left")
        pivot="PIVOT_CSV,ms=100,valid=1,age_us=850,yaw_cd=9500,angle_cd=9000,gz_cd=100,target=90,left=-900,right=920,pwm_l=-188,pwm_r=188,ref_l=-1100,ref_r=1100,speed_l=-1050,speed_r=1090"
        assert log.write(pivot,host_time=t0) is None
        log.write("PIVOT,START,target=90",host_time=t0)
        p1=log.write(pivot,host_time=t0)
        assert p1 and read_csv(p1)[-1][3:10]==["95.00","850","90.00","1.00","90","-900","920"]
        log.write("PIVOT,RESULT,reason=DONE",host_time=t1)
        assert log.last_saved_path==p1 and log.write(pivot,host_time=t1) is None

        # Combined sensor stream is allowed only in the All Sensors mode
        # and is stored as one CSV, never mixed into Encoder/IR/MPU files.
        log.write("System Test 4: All Sensors Test")
        log.write("Selected test 4: All Sensors Test")
        all_line = ("ALL,ms=200,enc_l=2400,enc_r=2390,ir_valid=1,"
                    "L0=10,L45=11,L90=12,R0=13,R45=14,R90=15,"
                    "mpu_valid=0,yaw_cd=0,gz_cd=0")
        combined = log.write(all_line, host_time=t3)
        assert combined and combined.parent.name.startswith(
            "Mode 7 - All Sensors Test - ")
        assert read_csv(combined) == [
            ["timestamp","ENC_L","ENC_R","ir_valid","L0","L45","L90",
             "R0","R45","R90","mpu_valid","yaw_cd","gz_cd"],
            [t3,"2400","2390","1","10","11","12","13","14","15","0","0","0"]]
        log.write("System Test: back to main menu")
        assert log.write(all_line, host_time=t3) is None

        # Front Align calibration -> Flash save -> align CSV split into dedicated folders.
        assert is_menu_navigation_line("Front Align: choose Calibrate + Run / Run Saved / Back")
        assert is_menu_navigation_line("FA,CAL_SAVED,flash=OK,l90=1800,r90=1750")
        assert is_menu_navigation_line("DW,FA_BEGIN,round=1,leg=1,l90=1200,r90=1210,ref_l90=1800,ref_r90=1750")
        assert is_menu_navigation_line("DW,FA_END,reason=SETTLED,round=1,leg=1,aligned=1,l90=1800,r90=1750,ed=0,ey=0")
        assert is_menu_navigation_line("DW,LC,round=1,leg=1,cell=0,edge=POST,side=L,dx100=320,cum100=320")
        assert is_menu_navigation_line("DW,LC,round=1,leg=1,cell=0,edge=WALL_ENTER,side=L,dx100=-800,cum100=-800")
        assert classify_spp_line("FA_IR,valid=1,L0=0,L45=0,L90=1800,R0=0,R45=0,R90=1750") == "status"
        fa_cal = "FA,CAL_SAMPLE,ms=20,scan=5,n=1,l90_raw=1810,r90_raw=1760,l90=1805,r90=1755,age=400"
        fa_run = "FA_CSV,ms=50,l90_ref=1805,r90_ref=1755,lraw=1600,rraw=1580,l90=1605,r90=1585,ed=580,ey=12,v=920,w=17,ref_l=903,ref_r=937,sp_l=890,sp_r=910,pwm_l=210,pwm_r=218,aligned=0,settle=0,age=420,imu=1,yaw=120,gz=45"
        assert log.write(fa_cal, host_time=t0) is None
        assert log.write(fa_run, host_time=t0) is None
        log.write("DW,MENU,page=8,focus=0,active=0,stream=0", host_time=t0)
        log.write("FA,VALUES,kp_d100=160000,ki_d100=25000,kd_d100=2000,kp_y100=140000,kd_y100=1500,kg100=250,max_pps=1200,max_pwm=500,hold=1,saved=1,l90_ref=1805,r90_ref=1755,on_l=1100,on_r=1050,busy=0", host_time=t0)
        log.write("FA,CAL_START,samples=150,channels=L90_R90", host_time=t0)
        fc1 = log.write(fa_cal, host_time=t0)
        assert fc1 and fc1.parent == (root / "mode 7 - ir test - front align" / "center_calibration")
        assert read_csv(fc1)[-1] == ["20", "5", "1", "1810", "1760", "1805", "1755", "400"]
        log.write("FA,CAL_RESULT,valid=1,l90=1805,r90=1755", host_time=t0)
        assert log.write(fa_cal, host_time=t0) is None
        log.write("FA,START,hold=1,l90_ref=1805,r90_ref=1755", host_time=t1)
        fa1 = log.write(fa_run, host_time=t1)
        assert fa1 and fa1.parent == (root / "mode 7 - ir test - front align" / "align")
        assert read_csv(fa1)[-1][:9] == ["50", "1805", "1755", "1600", "1580", "1605", "1585", "580", "12"]
        assert read_csv(fa1)[-1][-9:] == ["160000", "25000", "2000", "140000", "1500", "250", "1200", "500", "1"]
        log.write("FA,RESULT,reason=DONE,ms=1200", host_time=t2)
        assert log.write(fa_run, host_time=t2) is None

        # Double Wall phase-8 Front Align logs companion FA_CSV without mixing into DW_CSV.
        log.write("DW,MENU,page=6,focus=0,active=0,stream=0", host_time=t0)
        log.write("DW,VALUES,kp100=250000,ki100=0,kd100=2000,kg100=450,cap=2500,speed_pps=8000,cells=2,rounds=3,valid=1,lr=460,rr=620,busy=0,front_align=1,fa_saved=1", host_time=t0)
        log.write("DW,START,cells=2,rounds=3,speed_pps=8000", host_time=t1)
        log.write("DW,STRAIGHT_CFG,law=SHARED_MPROF_V1,profile=0,cap=300", host_time=t1)
        log.write("DW,STEER_SWITCH,ms=100,round=1,leg=1,mask=1,prev=3",host_time=t1)
        log.write("DW,LC_REJECT,round=1,leg=1,cell=1,reason=6",host_time=t1)
        dw_row = "DW_CSV,ms=50,round=1,leg=1,lr=460,rr=620,lraw=458,rraw=622,l=459,r=621,e=10,p=250,i=0,d=0,u=250,ref_l=8025,ref_r=7975,sp_l=1400,sp_r=1410,pwm_l=400,pwm_r=402,dl=40,dr=41,wl=1,wr=1,age=278,imu=1,yaw=0,gz=0"
        dw1 = log.write(dw_row, host_time=t1)
        log.write("DW,FA_BEGIN,round=1,leg=1,l90=900,r90=880,ref_l90=1805,ref_r90=1755", host_time=t1)
        dw_fa1 = log.write(fa_run, host_time=t1)
        log.write("DW,FA_END,reason=SETTLED,round=1,leg=1,aligned=1,l90=1805,r90=1755,ed=0,ey=0", host_time=t1)
        dw2 = log.write(dw_row, host_time=t1)
        assert dw1 == dw2 and dw1 and dw1.parent == (root / "mode 7 - ir test - double wall" / "multi_box_forward" / "2_cells_3x")
        assert dw_fa1 and dw_fa1 != dw1 and dw_fa1.parent == (root / "mode 7 - ir test - double wall" / "front_align")
        dw_fa_rows = read_csv(dw_fa1)
        assert dw_fa_rows[0][:25] == ["ms","l90_ref","r90_ref","lraw","rraw","l90","r90","ed","ey","v","w","ref_l","ref_r","sp_l","sp_r","pwm_l","pwm_r","aligned","settle","age","imu","yaw","gz","round","leg"]
        assert dw_fa_rows[-1][23:25] == ["1", "1"]
        assert dw_fa_rows[-1][-9:] == ["160000", "25000", "2000", "140000", "1500", "250", "1200", "500", "1"]
        log.write("DW,RESULT,reason=DONE,ms=9500,rounds=3,dl=4800,dr=4800,locked=1", host_time=t2)
        assert log.last_saved_path == dw1 and log.write(fa_run, host_time=t2) is None
        dw_events=dw1.with_suffix(".events.txt").read_text()
        assert "DW,STRAIGHT_CFG," in dw_events and "DW,STEER_SWITCH," in dw_events
        assert "DW,LC_REJECT," in dw_events and "DW,RESULT," in dw_events

        # Motion Turn Arc session creates per-preset CSV under mode 7 - motion turn.
        assert is_menu_navigation_line("TURN,MENU,page=9,focus=0,active=0")
        assert classify_spp_line("TURN_CSV,ms=20,kind=0,dir=1,phase=2,target_cd=9000,yaw_cd=1200,err_cd=7800,gz_cd=15000,dist10=210,v10=1800,w10=1500,ref_l=1000,ref_r=4200,sp_l=980,sp_r=4150,pwm_l=200,pwm_r=520,dl=120,dr=510,imu=1") == "data"
        log.write("TURN,MENU,page=9,focus=0,active=0", host_time=t0)
        log.write("TURN,VALUES,kind=0,name=SS90E,dir=1,speed10=1800,max_w10=2400,alpha=1200,entry10=200,exit10=200,akp100=400,gkp100=35,hkp100=600,max_pwm=1000,busy=0", host_time=t0)
        log.write("TURN,START,kind=0,name=SS90E,dir=1,measured_brake=1,direct_arc=0,lc_flash=1", host_time=t1)
        ta1 = log.write("TURN_CSV,ms=20,kind=0,dir=1,phase=2,target_cd=9000,yaw_cd=1200,err_cd=7800,gz_cd=15000,dist10=210,v10=1800,w10=1500,ref_l=1000,ref_r=4200,sp_l=980,sp_r=4150,pwm_l=200,pwm_r=520,dl=120,dr=510,imu=1,settle=1,exit=0", host_time=t1)
        assert ta1 and ta1.parent == (root / "mode 7 - motion turn" / "SS90E_L")
        assert read_csv(ta1)[-1][:4] == ["20", "0", "1", "2"]
        with ta1.open(newline="",encoding="utf-8") as stream:
            row=list(csv.DictReader(stream))[-1]
        assert row["settle"]=="1" and row["exit"]=="0" and row["lc_flash"]=="1"
        log.write("TURN,RESULT,reason=DONE,kind=0,name=SS90E,dir=1,ms=650", host_time=t2)
        assert log.last_saved_path == ta1
        assert log.write("TURN_CSV,ms=40,kind=0,dir=1,phase=2,target_cd=9000,yaw_cd=1200,err_cd=7800,gz_cd=15000,dist10=210,v10=1800,w10=1500,ref_l=1000,ref_r=4200,sp_l=980,sp_r=4150,pwm_l=200,pwm_r=520,dl=120,dr=510,imu=1", host_time=t2) is None

        # Sensor-trigger test writes phase/IR/MPU observations and lifecycle events
        # next to the motion data, synchronized by the firmware timestamp.
        turn_start = "TURN,START,kind=0,name=SS90E,dir=1,feature=1,side=0,landmark10=0,lead10=0,fl_ref=1458,fr_ref=1372"
        obs = ("TURN_OBS,ms=400,stage=1,run_dist10=720,l0=61,r0=690,l45=100,r45=120,l90=110,"
               "r90=101,scan=523,ir=1,gyro_enc_cd=-35,peak_resid_cd=165,peak_dgz_cd=76,"
               "front_pk_l=190,front_pk_r=200,event=1,side=1,mark10=435,trig10=933")
        assert classify_spp_line(obs) == "data"
        log.write(turn_start, host_time=t2)
        ta2 = log.write("TURN_CSV,ms=400,kind=0,dir=1,phase=0,target_cd=9000,yaw_cd=10,err_cd=8990,gz_cd=26,dist10=0,v10=1800,w10=0,ref_l=2410,ref_r=2410,sp_l=2411,sp_r=2405,pwm_l=400,pwm_r=400,dl=963,dr=965,imu=1", host_time=t2)
        assert ta2
        obs_path = ta2.with_suffix(".observations.csv")
        log.write("TURN,EDGE,ms=260,feature=1,side=1,event10=435,trig10=933", host_time=t2)
        log.write(obs, host_time=t2)
        log.write("TURN,TRIGGER,ms=520,feature=1,side=1,event10=435,trig10=933,run_dist10=934", host_time=t2)
        log.write("TURN,RESULT,reason=FRONT_NEAR,kind=0,name=SS90E,dir=1,ms=670,locked=1,run_dist10=1110,triggered=1", host_time=t2)
        assert ta2 != ta1 and log.last_saved_path == ta2
        with obs_path.open(newline="", encoding="utf-8") as stream:
            observations = list(csv.DictReader(stream))
        assert len(observations) == 1 and observations[0]["ms"] == "400"
        assert observations[0]["run_dist10"] == "720"
        assert observations[0]["peak_resid_cd"] == "165"
        assert observations[0]["trig10"] == "933"
        events = ta2.with_suffix(".events.txt").read_text(encoding="utf-8").splitlines()
        assert len(events) == 4
        for event, text in zip(("START", "EDGE", "TRIGGER", "RESULT"), events):
            assert f"TURN,{event}," in text
        assert "reason=FRONT_NEAR" in events[-1]
        log.write(obs, host_time=t3)
        assert len(read_csv(obs_path)) == 2

        # Diagonal Straight session creates CSV under mode 7 - motion turn/DIAG_<N>hc.
        assert classify_spp_line("DIAG_CSV,ms=20,hcells=2,yaw_cd=15,err_cd=15,gz_cd=100,l45=120,r45=110,steer_h=12,steer_p=0,u=12,ref_l=5512,ref_r=5488,sp_l=5400,sp_r=5390,pwm_l=560,pwm_r=555,dl=110,dr=109,rem=3299,imu=1") == "data"
        log.write("TURN,MENU,page=9,focus=8,active=8", host_time=t0)
        log.write("DIAG,VALUES,hcells=2,speed_pps=5500,hkp100=4500,gkd100=500,cap=2500,post_en=1,post_th=350,pkp100=150,busy=0", host_time=t0)
        log.write("DIAG,START,hcells=2,speed_pps=5500,target_counts=3408,target_mm=255,post_en=1,post_th=350,pwm_max=1000", host_time=t1)
        dg1 = log.write("DIAG_CSV,ms=20,hcells=2,yaw_cd=15,err_cd=15,gz_cd=100,l45=120,r45=110,steer_h=12,steer_p=0,u=12,ref_l=5512,ref_r=5488,sp_l=5400,sp_r=5390,pwm_l=560,pwm_r=555,dl=110,dr=109,rem=3299,imu=1", host_time=t1)
        assert dg1 and dg1.parent == (root / "mode 7 - motion turn" / "DIAG_2hc")
        assert read_csv(dg1)[-1][:3] == ["20", "2", "15"]
        assert classify_spp_line("DIAG_REC,ms=50,stage=2,recovery=1") == "status"
        log.write("DIAG,REC_START,schema=5,variant=2,chain=0,offset100=0,ir=1", host_time=t1)
        log.write("DIAG_REC,ms=50,stage=2,recovery=1", host_time=t1)
        log.write("DIAG,REC_RESULT,stage=2,s100=50900,cross100=20,rem100=0,drops=0", host_time=t2)
        log.write("DIAG,RESULT,reason=DONE,ms=620,hcells=2,err_cd=8,dl=3410,dr=3409,target=3408,locked=1", host_time=t2)
        assert log.last_saved_path == dg1
        dg_events=dg1.with_suffix(".events.txt").read_text(encoding="utf-8").splitlines()
        assert len(dg_events)==5
        assert "DIAG_REC,ms=50,stage=2,recovery=1" in dg_events[2]
        assert "DIAG,REC_RESULT," in dg_events[3] and "DIAG,RESULT," in dg_events[4]

        assert not list(root.rglob("*_status.log"))
        assert not list(root.rglob("connections"))
        log.close()

        # New COM session cannot resume an encoder log until Log Receive
        # and a brand-new Start have been acknowledged.
        log.open_session("COM16")
        assert log.write("ENC,100,-100", host_time=t0) is None
        log.write("Selected encoder option 1: Log Receive")
        assert log.write("ENC,100,-100", host_time=t0) is None
        log.write("TEST STREAM STARTED: Encoder Test", host_time=t3)
        e4 = log.write("ENC,100,-100", host_time=t3)
        assert e4.parent == folder and e4 != e1 and e4 != e2 and e4 != e3
        log.write("TEST STREAM STOPPED: Encoder Test")
        log.close()
        assert len(list(folder.glob("*.csv"))) == 4

    print("spp_dual_log: PASS — Encoder Start/Stop creates independent timestamped CSV files")


if __name__ == "__main__":
    main()
