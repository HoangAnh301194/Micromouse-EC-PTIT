"""Time-aligned wheel telemetry; absent signals remain absent."""
from collections import deque
from datetime import datetime
import math
from spp_dual_log import (
    sensor_test_csv, decode_fa, FA_KEYS, decode_turn, TURN_KEYS,
    decode_diag, DIAG_KEYS, decode_turn_observations,
    ONEBOX_CELL_MM, ONEBOX_MM_PER_COUNT,
)
from double_wall_analysis import decode, plot_row, META

class WheelPlotData:
    def __init__(self):
        self.rows = deque(maxlen=2400)
        self.clear()

    def clear(self):
        self.rows.clear()
        self.origin = None
        self.kind = None
        self.count_origin = None
        self.pose = (0.0,0.0)
        self.odom_previous = None
        self.odom_gap = False

    def add(self, line, host_time):
        if line.startswith("DW_CSV,"):
            d=decode(line)
            if d is None:return False
            if self.kind!="DW":self.clear();self.kind="DW"
            if self.rows and d["ms"]/1000<self.rows[-1]["t"]:self.clear();self.kind="DW"
            self.rows.append(plot_row(d))
            return True
        if line.startswith("DIAG_CSV,"):
            d = decode_diag(line, DIAG_KEYS)
            if d is None:
                return False
            if self.kind != "DIAG" or (self.rows and d["ms"] / 1000.0 < self.rows[-1]["t"]):
                self.clear()
                self.kind = "DIAG"
            actual_mm = (d["dl"] + d["dr"]) * 0.5 * ONEBOX_MM_PER_COUNT
            target_mm = d["hcells"] * ONEBOX_CELL_MM * 0.70710678
            row = {
                "t": d["ms"] / 1000.0,
                "ref_L": d["ref_l"], "ref_R": d["ref_r"],
                "speed_L": d["sp_l"], "speed_R": d["sp_r"],
                "error_L": d["ref_l"] - d["sp_l"], "error_R": d["ref_r"] - d["sp_r"],
                "pwm_L": d["pwm_l"], "pwm_R": d["pwm_r"],
                "count_L": d["dl"], "count_R": d["dr"],
                "angle": d["yaw_cd"] / 100.0,
                "target": 0.0,
                "angle_error": d["err_cd"] / 100.0,
                "gyro": d["gz_cd"] / 100.0,
                "remaining": d["rem"],
                "distance_actual": actual_mm,
                "distance_target": target_mm,
                "distance_error": target_mm - actual_mm,
                "pd_p": float(d["steer_h"]),
                "pd_d": float(d["steer_p"]),
                "pd_out": float(d["u"]),
                "l45": d["l45"], "r45": d["r45"],
            }
            if d["imu"] == 1:
                angle = math.radians(row["angle"])
                counts = (d["dl"], d["dr"])
                if self.odom_previous is not None:
                    pl, pr, pa, pt = self.odom_previous
                    ds = ((counts[0] - pl) + (counts[1] - pr)) * 0.5 * ONEBOX_MM_PER_COUNT
                    mid = (angle + pa) * 0.5
                    if row["t"] - pt > 0.15:
                        self.odom_gap = True
                    self.pose = (self.pose[0] + ds * math.cos(mid), self.pose[1] + ds * math.sin(mid))
                self.odom_previous = (*counts, angle, row["t"])
                row["x_mm"], row["y_mm"] = self.pose
                row["odom_gap"] = self.odom_gap
            self.rows.append(row)
            return True
        if line.startswith("TURN_CSV,"):
            d = decode_turn(line, TURN_KEYS)
            if d is None:
                return False
            if self.kind != "TURN" or (self.rows and d["ms"] / 1000.0 < self.rows[-1]["t"]):
                self.clear()
                self.kind = "TURN"
            row = {
                "t": d["ms"] / 1000.0,
                "ref_L": d["ref_l"], "ref_R": d["ref_r"],
                "speed_L": d["sp_l"], "speed_R": d["sp_r"],
                "error_L": d["ref_l"] - d["sp_l"], "error_R": d["ref_r"] - d["sp_r"],
                "pwm_L": d["pwm_l"], "pwm_R": d["pwm_r"],
                "count_L": d["dl"], "count_R": d["dr"],
                "angle": d["yaw_cd"] / 100.0,
                "target": d["target_cd"] / 100.0,
                "angle_error": d["err_cd"] / 100.0,
                "gyro": d["gz_cd"] / 100.0,
                "phase": d["phase"],
                "distance_actual": d["dist10"] / 10.0,
                "wheel_diff_ref": (d["ref_r"] - d["ref_l"]) / 2.0,
            }
            if d["imu"] == 1:
                angle = math.radians(row["angle"])
                counts = (d["dl"], d["dr"])
                if self.odom_previous is not None:
                    pl, pr, pa, pt = self.odom_previous
                    ds = ((counts[0] - pl) + (counts[1] - pr)) * 0.5 * ONEBOX_MM_PER_COUNT
                    mid = (angle + pa) * 0.5
                    if row["t"] - pt > 0.15:
                        self.odom_gap = True
                    self.pose = (self.pose[0] + ds * math.cos(mid), self.pose[1] + ds * math.sin(mid))
                self.odom_previous = (*counts, angle, row["t"])
                row["x_mm"], row["y_mm"] = self.pose
                row["odom_gap"] = self.odom_gap
            self.rows.append(row)
            return True
        if line.startswith("TURN_OBS,"):
            obs = decode_turn_observations(line)
            if obs is None or self.kind != "TURN" or not self.rows:
                return False
            row = self.rows[-1]
            if round(row["t"] * 1000) != obs["ms"]:
                return False
            row.update(distance_actual=obs["run_dist10"] / 10.0, turn_stage=obs["stage"],
                       gyro_enc=obs["gyro_enc_cd"] / 100.0,
                       gyro_resid_peak=obs["peak_resid_cd"] / 100.0,
                       gyro_step_peak=obs["peak_dgz_cd"] / 100.0)
            if obs["ir"]:
                row.update(front_peak_l=obs["front_pk_l"], front_peak_r=obs["front_pk_r"])
            return True
        if line.startswith("FA_CSV,"):
            d = decode_fa(line, FA_KEYS)
            if d is None:
                return False
            if self.kind != "FA":
                self.clear()
                self.kind = "FA"
            t = d["ms"] / 1000.0
            if self.rows and t < self.rows[-1]["t"]:
                self.clear()
                self.kind = "FA"
            row = {
                "t": t,
                "ref_L": d["ref_l"], "ref_R": d["ref_r"],
                "speed_L": d["sp_l"], "speed_R": d["sp_r"],
                "error_L": d["ref_l"] - d["sp_l"], "error_R": d["ref_r"] - d["sp_r"],
                "pwm_L": d["pwm_l"], "pwm_R": d["pwm_r"],
                "ed": d["ed"] / 10000.0, "ey": d["ey"] / 10000.0,
                "l90": d["l90"], "r90": d["r90"],
                "l90_ref": d["l90_ref"], "r90_ref": d["r90_ref"],
            }
            if d["imu"]:
                row["yaw_deg"] = d["yaw"] / 100.0
                row["gyro"] = d["gz"] / 100.0
            self.rows.append(row)
            return True
        record = sensor_test_csv(line, host_time=host_time)
        if record and record[0]=="MPU":
            d=dict(zip(record[1],record[2]))
            if self.kind!="MPU": self.clear(); self.kind="MPU"
            raw=float(d["mcu_ms"] or 0)/1000
            if self.origin is None: self.origin=raw
            row={"t":raw-self.origin}
            if d.get("age_us"): row["age"]=float(d["age_us"]); row["age_limit"]=3000
            if d.get("valid")=="1" and d.get("yaw_deg"):
                row["angle"]=float(d["yaw_deg"])
                if self.rows and "angle" in self.rows[0]: row["drift"]=row["angle"]-self.rows[0]["angle"]
                else: row["drift"]=0
                if d.get("gz_dps"): row["gyro"]=float(d["gz_dps"])
            self.rows.append(row)
            return True
        if not record or record[0] not in ("ENC", "ONEBOX", "PIVOT","HEADING","MULTI","MULTI_ENC"):
            return False
        kind, cols, values = record
        d = dict(zip(cols, values))
        if kind=="MULTI": kind="HEADING"
        if kind=="MULTI_ENC": kind="ONEBOX"
        try:
            raw_t = (int(d["t_ms"])/1000 if kind in ("ONEBOX","HEADING") else
                     int(d["mcu_ms"])/1000 if kind=="PIVOT" else datetime.fromisoformat(d["timestamp"]).timestamp())
            counts = [int(d["ENC_"+s]) for s in ("L","R")]
        except (ValueError, TypeError, KeyError):
            return False
        if self.kind != kind or (self.rows and raw_t < self.origin+self.rows[-1]["t"]-0.000001):
            self.clear()
        if self.origin is None:
            self.origin = 0 if kind in ("ONEBOX","HEADING") else raw_t
            self.count_origin = counts
            self.kind = kind
        row = {"t": raw_t-self.origin}
        for i,s in enumerate(("L","R")):
            row["count_"+s] = counts[i]-self.count_origin[i]
            for key,col in (("pwm","PWM_"+s),("ref","REF_"+s+"_PPS"),("speed","SPEED_"+s+"_PPS")):
                if d.get(col) not in (None,""):
                    row[key+"_"+s] = int(d[col])
            if "ref_"+s in row and "speed_"+s in row:
                row["error_"+s] = row["ref_"+s]-row["speed_"+s]
        for key,col in (("sync","SYNC_ERROR"),("phase","PHASE"),("remaining","REMAIN_COUNTS"),("angle_error_cd","ANGLE_ERROR_CD"),("angle","angle_deg"),("target","target_deg"),("gyro","gz_dps")):
            if d.get(col) not in (None,""):
                row[key]=float(d[col])
        if kind=="HEADING": row["target"]=0.0
        if d.get("TARGET_CELLS"):
            row["cells"]=int(d["TARGET_CELLS"]);row["cell_progress"]=float(d["CELL_PROGRESS"])
            row["distance_target"]=row["cells"]*ONEBOX_CELL_MM;row["distance_error"]=float(d["DISTANCE_ERROR_MM"]);row["distance_actual"]=row["distance_target"]-row["distance_error"]
        if d.get("hold_only")=="1": row["hold_only"]=1
        for k,col in (("pd_p","PD_P"),("pd_d","PD_D"),("pd_out","PD_OUT")):
            if d.get(col) not in (None,""): row[k]=float(d[col])
        if "pd_p" in row and "pd_d" in row: row["pd_raw"]=row["pd_p"]+row["pd_d"]
        if kind=="HEADING" and not row.get("hold_only") and row.get("phase") not in (6,7): row.pop("pd_out",None)
        if "error_L" in row and "error_R" in row: row["error_diff"]=row["error_L"]-row["error_R"]
        if kind=="ONEBOX" and not d.get("TARGET_CELLS"):
            row["distance_target"]=ONEBOX_CELL_MM
            row["distance_actual"]=(row["count_L"]+row["count_R"])*0.5*ONEBOX_MM_PER_COUNT
            if d.get("DELTA_L") not in (None,"") and d.get("DELTA_R") not in (None,""):
                row["distance_actual"]=(int(d["DELTA_L"])+int(d["DELTA_R"]))*0.5*ONEBOX_MM_PER_COUNT
            row["distance_error"]=ONEBOX_CELL_MM-row["distance_actual"]
        if kind=="PIVOT":
            sign=1 if row.get("target",0)>0 else -1
            row["norm_L"]=-sign*row["count_L"]; row["norm_R"]=sign*row["count_R"]
        if "age" in row: row["age_limit"]=3000
        if "angle" in row and "target" in row: row["angle_error"]=row["target"]-row["angle"]
        if d.get("age_us") not in (None,""): row["age"]=float(d["age_us"]); row["age_limit"]=3000
        if kind in ("HEADING","PIVOT") and "ref_L" in row and "ref_R" in row: row["wheel_diff_ref"]=(row["ref_R"]-row["ref_L"])/2
        if kind in ("PIVOT","HEADING"):
            if d.get("valid")=="1" and "angle" in row and int(d.get("age_us") or 999999)<=3000:
                angle=math.radians(row["angle"])
                # Origin is first received valid sample, not absolute ground truth.
                if self.odom_previous is not None:
                    pl,pr,pa,pt=self.odom_previous
                    ds=(counts[0]-pl+counts[1]-pr)*0.5*ONEBOX_MM_PER_COUNT
                    mid=(angle+pa)*0.5
                    if row["t"]-pt>0.15: self.odom_gap=True
                    self.pose=(self.pose[0]+ds*math.cos(mid),self.pose[1]+ds*math.sin(mid))
                self.odom_previous=(*counts,angle,row["t"])
                row["x_mm"],row["y_mm"]=self.pose
                row["drift_mm"]=math.hypot(*self.pose)
                row["odom_gap"]=self.odom_gap
            else:
                self.odom_gap=True
        self.rows.append(row)
        return True

    def add_live(self, fields, now):
        try:
            counts=[int(fields[k]) for k in ("left","right")]
            values={k: int(fields[k]) for k in ("speed_l","speed_r","pwm_l","pwm_r")}
        except (KeyError, TypeError, ValueError):
            return False
        if self.kind!="LIVE":
            self.clear()
            self.kind="LIVE"
            self.origin=now
            self.count_origin=counts
        row={"t":now-self.origin}
        for i,side in enumerate(("L","R")):
            row["count_"+side]=counts[i]-self.count_origin[i]
            row["speed_"+side]=values["speed_"+side.lower()]
            row["pwm_"+side]=values["pwm_"+side.lower()]
        self.rows.append(row)
        return True
