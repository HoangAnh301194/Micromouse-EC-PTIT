"""SPP line classification and auto-saved, per-test continuous CSV only."""
from datetime import datetime
from pathlib import Path
import re
from double_wall_analysis import decode, KEYS, CAL_KEYS, META

FA_KEYS = ("ms", "l90_ref", "r90_ref", "lraw", "rraw", "l90", "r90", "ed", "ey", "v", "w", "ref_l", "ref_r", "sp_l", "sp_r", "pwm_l", "pwm_r", "aligned", "settle", "age", "imu", "yaw", "gz")
FA_CAL_KEYS = ("ms", "scan", "n", "l90_raw", "r90_raw", "l90", "r90", "age")
FA_META = ("kp_d100", "ki_d100", "kd_d100", "kp_y100", "kd_y100", "kg100", "max_pps", "max_pwm", "hold")
TURN_KEYS = ("ms", "kind", "dir", "phase", "target_cd", "yaw_cd", "err_cd", "gz_cd", "dist10", "v10", "w10", "ref_l", "ref_r", "sp_l", "sp_r", "pwm_l", "pwm_r", "dl", "dr", "imu")
TURN_EXT = ("settle", "exit")
TURN_META = ("name", "dir", "speed10", "max_w10", "alpha", "entry10", "exit10", "akp100", "gkp100", "hkp100", "max_pwm", "measured_brake", "direct_arc", "lc_flash")
TURN_TRIGGER_KEYS = ("feature", "side", "landmark10", "lead10")
TURN_OBS_KEYS = ("ms", "stage", "run_dist10", "l0", "r0", "l45", "r45", "l90", "r90", "scan", "ir",
                 "gyro_enc_cd", "peak_resid_cd", "peak_dgz_cd", "front_pk_l", "front_pk_r", "event", "side", "mark10", "trig10")
TURN_NAMES = ("SS90E", "SS90F", "SS180", "SD45", "DS45", "SD135", "DS135", "DD90")
DIAG_KEYS = ("ms", "hcells", "yaw_cd", "err_cd", "gz_cd", "l45", "r45", "steer_h", "steer_p", "u", "ref_l", "ref_r", "sp_l", "sp_r", "pwm_l", "pwm_r", "dl", "dr", "rem", "imu")
DIAG_META = ("speed_pps", "hkp100", "gkd100", "cap", "post_en", "post_th", "pkp100")
ONEBOX_CELL_MM = 180.0
ONEBOX_CELL_COUNTS = 453
ONEBOX_MM_PER_COUNT = ONEBOX_CELL_MM / ONEBOX_CELL_COUNTS

DGC_KEYS = ('ms','offset_mm','dir','repeat','s100','enc_l','enc_r','yaw_cd','gz_cd','scan','L0','R0','L45','R45','L90','R90','l0','r0','l45','r45','l90','r90')
FD_KEYS = ("ms","pass","d100","enc_l","enc_r","yaw_cd","gz_cd","v10","scan","L90","R90","l90","r90")
FD_SPEED_KEYS = ("vref10","pwm_l","pwm_r")
LC_CAL_KEYS = ('ms','kind','repeat','x100','enc_l','enc_r','L0','R0','L45','R45','L90','R90','yaw_cd')
MAZE_LEGACY_KEYS = ('ms','mode','st','x','y','dir','l0','r0','l90','r90','wl','wr','wf','dl','dr','sp_l','sp_r','pwm_l','pwm_r','yaw_cd','gz_cd','target')
MAZE_DIAG_IR_KEYS = ('l45','r45')
MAZE_KEYS = MAZE_LEGACY_KEYS + MAZE_DIAG_IR_KEYS
MAZE_DEBUG_KEYS = ("schema","source",'seq','ms','st','next_st','x','y','dir','step','ticks','dl','dr','sp_l','sp_r','yaw_cd','gz_cd','yaw_err_cd','target','ref_l_pps','ref_r_pps','v_ref_mm_s','w_target_cd','w_cmd_cd','w_ref_cd','a_ref_mm_s2','alpha_ref_cd_s2','ff_long_mv','ff_yaw_mv','fb_long_mv','fb_yaw_mv','int_v_mv','int_w_mv','u_l_mv','u_r_mv','vm_raw_mv','vm_eff_mv','vm_age_ms','headroom_mv','pwm_req_l','pwm_req_r','pwm_app_l','pwm_app_r','reverse_l_ms','reverse_r_ms','flags','fa_dist_e4','fa_yaw_e4','fa_settle','arc_phase','arc_exit_reason','arc_fwd10','arc_out10','arc_lat10','arc_exit_travel10','steer10','steer_state','brake_state','ir_l90','ir_r90','fa_ref_l90','fa_ref_r90')
MTEST_LEGACY_KEYS = ("t_ms", "pwm_l", "pwm_r", "pps_l", "pps_r", "cnt_l", "cnt_r", "ref_l", "ref_r")
MTEST_KEYS = MTEST_LEGACY_KEYS + ("yaw_cd", "vbat_mv")
DATA_PREFIXES = ("MAZE_DBG,", "DGC_CSV,", "FD_CSV,", "LC_CAL_CSV,", "MAZE_CSV,", "MTEST,DATA,", "DW_CSV,", "DW,CAL_SAMPLE,", "FA_CSV,", "FA,CAL_SAMPLE,", "TURN_CSV,", "TURN_OBS,", "DIAG_CSV,", "CAL_IR,", "PIVOT_CSV,", "MPU,", "IR,", "ENC,", "ALL,", "ONEBOX_CSV,", "ENC_CSV,", "CSV,", "DATA,", "MW,", "WI,", "WS,")
MENU_NAVIGATION_PREFIXES = (
    "Mode ", "Selected mode ", "System Test ", "System Test:",
    "Selected test ", "Encoder Test:", "Encoder Test option ",
    "MPU Test:", "MPU Test option ", "Selected encoder option ", "Selected mpu option ",
    "Menu snapshot: ", "CAL,START,", "CAL,STAGE,", "CAL,STAGE_DONE,", "CAL,WAIT,", "CAL,REVIEW,",
    "CAL,WAIT_SAVE,", "CAL,COUNTDOWN,", "CAL,RESTART_ACCEPTED", "CAL,RESTART_REJECTED",
    "CAL,SAVED,", "CAL,SAVE_REJECT,", "CAL,END,", "CAL,EXIT", "CAL,FAULT,",
    "MULTI,", "PIVOT,START,", "PIVOT,RESULT,", "PIVOT,REJECT,", "ONEBOX,START,", "ONEBOX,RESULT,", "ONEBOX,REJECT,", "TEST STREAM ",
)

def is_menu_navigation_line(line):
    """Menu navigation and discrete calibration events; never sensor samples."""
    return line.strip().startswith(MENU_NAVIGATION_PREFIXES + (
        "MASS,", "CALH,", "DGC,", "LC_CAL,", "MAZE,", "CELL:", "DW,MENU,", "DW,VALUES,", "DW,START,", "DW,RESULT,", "DW,REJECT,",
        "DW,CAL_START,", "DW,CAL_RESULT,", "DW,CAL_STAGE,", "DW,COUNTDOWN,", "DW,GUARD,", "DW,GUARD_WAIT,",
        "DW,FA_BEGIN,", "DW,FA_END,", "DW,LC,", "DW,LC_CONFIG,", "DW,LC_REJECT,", "DW,STRAIGHT_CFG,", "DW,STEER_SWITCH,",
        "FA,VALUES,", "FA,START,", "FA,RESULT,", "FA,REJECT,", "FA,CAL_START,", "FA,CAL_RESULT,",
        "FA,CAL_SAVED,", "FA,CAL_SAVE_FAIL,", "FA,CAL_STAGE,", "FA,COUNTDOWN,", "FA,LOAD_FLASH,",
        "FA,GUARD,", "FA,GUARD_WAIT,",
        "IR Test:", "IR Test option ", "Selected IR Test option ",
        "Double Wall:", "Double Wall option ", "Selected Double Wall option ",
        "Front Align:", "Front Align option ", "Selected Front Align option ",
        "TURN,",
        "DIAG,VALUES,", "DIAG,START,", "DIAG,RESULT,", "DIAG,REJECT,",
        "MTEST,START,", "MTEST,END,", "MTEST,REJECT,",
        "Motion Turn:", "Motion Turn option ", "Selected Motion Turn option ",
    ))


def provisional_wall_threshold(samples, min_samples=20, min_span=40):
    """UI-only p10/p90 hysteresis threshold; never used by firmware control."""
    values = sorted(int(value) for value in samples)
    if len(values) < min_samples or any(value < 0 or value > 4095 for value in values):
        return None
    p10 = values[((len(values) - 1) * 10) // 100]
    p90 = values[((len(values) - 1) * 90) // 100]
    span = p90 - p10
    if span < min_span:
        return None
    return (p10 + span * 30 // 100, p10 + span * 70 // 100)


STATUS_PREFIXES = ("VM,", "DIAG_REC,", "DIAG,", "MAZE,", "MTEST,START,", "MTEST,END,", "MTEST,REJECT,", "CELL:", "CAL,", "STATUS,", "Mode ", "Selected mode ", "SPP CONNECTED", "W,HELLO",
                   "W,MENU", "W,WAIT", "W,FATAL", "W,START", "W,END",
                   "W,REJECT", "CALIB ", "CALIB...", "READY CAL", "TEST ",
                   "TEST,", "STOP ", "START ", "MAPCFG", "MAPROW", "MAPEND")

def classify_spp_line(line):
    line = line.strip()
    if line.startswith(("DW_CSV,", "DW,CAL_SAMPLE,", "FA_CSV,", "FA,CAL_SAMPLE,", "TURN_CSV,", "DIAG_CSV,")):
        return "data"
    if line.startswith(STATUS_PREFIXES):
        return "status"
    if line.startswith(DATA_PREFIXES):
        return "data"
    if line.startswith("W,"):
        fields = line.split(",")
        if len(fields) == 10:
            try:
                [int(v) for v in fields[1:]]
                return "data"
            except ValueError:
                pass
    return "status"


# Each System Test has its own CSV schema. ENC is exactly two counts;
# sensor metadata (valid) is retained only for IR/MPU diagnostics.
TEST_CSV_COLUMNS = {
    "MAZE": MAZE_KEYS,
    "LC_CAL": LC_CAL_KEYS,
    "DGC": DGC_KEYS,
    "FD": FD_KEYS,
    "CAL": ("t_ms","stage","L0","L45","L90","R0","R45","R90"),
    "ENC": ("timestamp", "ENC_L", "ENC_R"),
    "ONEBOX": ("timestamp", "t_ms", "ENC_L", "ENC_R", "PWM_L", "PWM_R",
               "REF_L_PPS", "REF_R_PPS", "SPEED_L_PPS", "SPEED_R_PPS", "DELTA_L","DELTA_R","SYNC_ERROR","REMAIN_COUNTS","PHASE"),
    "HEADING": ("timestamp","t_ms","ENC_L","ENC_R","PWM_L","PWM_R","REF_L_PPS","REF_R_PPS","SPEED_L_PPS","SPEED_R_PPS","DELTA_L","DELTA_R","SYNC_ERROR","REMAIN_COUNTS","PHASE","valid","age_us","angle_deg","gz_dps","hold_only","PD_P","PD_D","PD_OUT"),
    "IR": ("valid", "L0", "L45", "L90", "R0", "R45", "R90"),
    "PIVOT": ("timestamp","mcu_ms","valid","yaw_deg","age_us","angle_deg","gz_dps","target_deg","ENC_L","ENC_R","PWM_L","PWM_R","REF_L_PPS","REF_R_PPS","SPEED_L_PPS","SPEED_R_PPS","DELTA_L","DELTA_R","SYNC_ERROR","ANGLE_ERROR_CD","PHASE","PD_P","PD_D","PD_OUT"),
    "MPU": ("timestamp", "mcu_ms", "valid", "yaw_deg", "age_us","gz_dps"),
    "ALL": ("timestamp", "ENC_L", "ENC_R", "ir_valid",
            "L0", "L45", "L90", "R0", "R45", "R90",
            "mpu_valid", "yaw_cd", "gz_cd"),
}
TEST_CSV_COLUMNS["MULTI"]=TEST_CSV_COLUMNS["HEADING"]+("TARGET_CELLS","TARGET_COUNTS","CELL_PROGRESS","DISTANCE_ERROR_MM","BASE_REF_PPS","YAW_REF","YAW_ACTUAL","YAW_ERROR")
TEST_CSV_COLUMNS["MULTI_ENC"]=TEST_CSV_COLUMNS["ONEBOX"]+("TARGET_CELLS","TARGET_COUNTS","CELL_PROGRESS","DISTANCE_ERROR_MM","BASE_REF_PPS")
TEST_CSV_COLUMNS["TURN"] = TURN_KEYS+TURN_EXT
TEST_FILE_SUFFIX = {"ENC": "encoder", "IR": "ir", "MPU": "mpu", "ALL": "all", "ONEBOX": "onebox"}
_DECIMAL = re.compile(r"[+-]?\d+\Z")


def decode_fa(line, keys=FA_KEYS):
    try:
        fields = dict(x.split("=", 1) for x in line.strip().split(",")[1:])
        d = {k: int(fields[k]) for k in keys}
        if not 0 <= d["ms"] < 2147483648:
            return None
        adc_keys = ("l90_raw", "r90_raw", "l90", "r90") if keys == FA_CAL_KEYS else ("lraw", "rraw", "l90", "r90")
        if any(not 0 <= d[k] <= 4095 for k in adc_keys):
            return None
        if keys == FA_KEYS and (not 0 < d["l90_ref"] <= 4095 or not 0 < d["r90_ref"] <= 4095 or
                                any(d[k] not in (0, 1) for k in ("aligned", "imu"))):
            return None
        return d
    except (ValueError, KeyError):
        return None


def decode_turn(line, keys=TURN_KEYS):
    try:
        fields = dict(x.split("=", 1) for x in line.strip().split(",")[1:])
        d = {k: int(fields[k]) for k in keys}
        if not 0 <= d["ms"] < 2147483648 or not 0 <= d["kind"] < len(TURN_NAMES) or d["dir"] not in (-1, 1):
            return None
        return d
    except (ValueError, KeyError):
        return None


def decode_turn_observations(line):
    try:
        fields = dict(x.split("=", 1) for x in line.strip().split(",")[1:])
        d = {k: int(fields[k]) for k in TURN_OBS_KEYS}
        adc_keys = ("l0", "r0", "l45", "r45", "l90", "r90", "front_pk_l", "front_pk_r")
        if (not 0 <= d["ms"] < 2147483648 or d["stage"] not in (1, 2, 3) or d["ir"] not in (0, 1)
                or any(not 0 <= d[k] <= 4095 for k in adc_keys)):
            return None
        return d
    except (ValueError, KeyError):
        return None


def decode_diag(line, keys=DIAG_KEYS):
    try:
        fields = dict(x.split("=", 1) for x in line.strip().split(",")[1:])
        d = {k: int(fields[k]) for k in keys}
        if (not 0 <= d["ms"] < 2147483648 or not 1 <= d["hcells"] <= 20 or
                not 0 <= d["l45"] <= 4095 or not 0 <= d["r45"] <= 4095 or
                d["imu"] not in (0, 1)):
            return None
        return d
    except (ValueError, KeyError):
        return None


def sensor_test_csv(line, host_time=None):
    """Return (sensor, header, row) for one complete sensor-only CSV record.

    Encoder frames are either 'ENC,<left>,<right>' or legacy
    'ENC,ms=...,left=...,right=...,delta_l=...'. Both produce the same
    minimal timestamp,ENC_L,ENC_R table. The timestamp is host receive
    time in ISO 8601 local time; it is not MCU millis or a synchronization
    guarantee. No speed/IR/MPU fields leak into an encoder CSV row.
    """
    if line.startswith("FD_CSV,"):
        fields = dict(x.split("=",1) for x in line.strip().split(",")[1:] if "=" in x)
        if not all(_DECIMAL.fullmatch(fields.get(k,"")) for k in FD_KEYS): return None
        d = {k:int(fields[k]) for k in FD_KEYS}
        if not (0<=d["pass"]<6 and 4100<=d["d100"]<=16600 and d["ms"]>=0 and all(0<=d[k]<=4095 for k in FD_KEYS[-4:])): return None
        keys = FD_KEYS + FD_SPEED_KEYS if all(_DECIMAL.fullmatch(fields.get(k,"")) for k in FD_SPEED_KEYS) else FD_KEYS
        return ("FD", keys, tuple(fields[k] for k in keys))
    if line.startswith("DGC_CSV,"):
        fields = {}
        for item in line.strip().split(",")[1:]:
            k, sep, v = item.partition("=")
            if not sep or k in fields:
                return None
            fields[k] = v
        if not all(_DECIMAL.fullmatch(fields.get(k, "")) for k in DGC_KEYS):
            return None
        d = {k:int(fields[k]) for k in DGC_KEYS}
        if (d["offset_mm"] not in (-10,-5,0,5,10) or d["dir"] not in (0,1)
                or d["repeat"] < 1 or d["ms"] < 0 or d["scan"] < 0
                or not -200 <= d["s100"] <= 77400
                or any(not 0 <= d[k] <= 4095 for k in DGC_KEYS[10:])):
            return None
        return ("DGC", DGC_KEYS, tuple(fields[k] for k in DGC_KEYS))
    if line.startswith("LC_CAL_CSV,"):
        fields = {}
        for item in line.strip().split(",")[1:]:
            k, sep, v = item.partition("=")
            if not sep or k in fields:
                return None
            fields[k] = v
        if not all(_DECIMAL.fullmatch(fields.get(k, "")) for k in LC_CAL_KEYS):
            return None
        d = {k:int(fields[k]) for k in LC_CAL_KEYS}
        if (d["kind"] not in (1,2,3) or d["repeat"] not in (1,2,3)
                or d["ms"]<0 or not -200<=d["x100"]<=18500
                or any(not 0<=d[k]<=4095 for k in ("L0","R0","L45","R45","L90","R90"))):
            return None
        return ("LC_CAL", LC_CAL_KEYS, tuple(fields[k] for k in LC_CAL_KEYS))
    if line.startswith("MAZE_DBG,"):
        values = tuple(line.strip().split(",")[1:])
        if len(values) != len(MAZE_DEBUG_KEYS) or values[0] != "1" or values[1] not in ("0","1"):
            return None
        if not all(_DECIMAL.fullmatch(v) for v in values):
            return None
        return ("MAZE_DEBUG", MAZE_DEBUG_KEYS, values)
    if line.startswith("MAZE_CSV,"):
        fields = {}
        for item in line.strip().split(",")[1:]:
            k, sep, v = item.partition("=")
            if not sep or k in fields:
                return None
            fields[k] = v
        # Old firmware omitted both diagonal channels. Preserve missing values
        # as empty CSV cells; reject incomplete or malformed new frames.
        diag_present = tuple(k in fields for k in MAZE_DIAG_IR_KEYS)
        if any(diag_present) and not all(diag_present):
            return None
        keys = MAZE_KEYS if all(diag_present) else MAZE_LEGACY_KEYS
        if not all(_DECIMAL.fullmatch(fields.get(k, "")) for k in keys):
            return None
        d = {k: int(fields[k]) for k in keys}
        if (d["mode"] not in (2, 3, 4, 5) or not 0 <= d["st"] <= 15
                or not 0 <= d["x"] < 16 or not 0 <= d["y"] < 16 or not 0 <= d["dir"] < 4
                or any(not 0 <= d[k] <= 4095 for k in ("l0","r0","l90","r90") + (MAZE_DIAG_IR_KEYS if all(diag_present) else ()))
                or any(d[k] not in (0,1) for k in ("wl","wr","wf"))
                or any(abs(d[k]) > 1000 for k in ("pwm_l","pwm_r"))
                or d["ms"] < 0):
            return None
        return ("MAZE", MAZE_KEYS, tuple(fields.get(k, "") for k in MAZE_KEYS))
    if line.startswith(("DW_CSV,", "DW,CAL_SAMPLE,")):
        cal = line.startswith("DW,CAL_SAMPLE,")
        keys = CAL_KEYS if cal else KEYS
        d = decode(line.replace("DW,CAL_SAMPLE,", "DW_CAL,", 1), keys)
        if d is None:
            return None
        if cal:
            return ("DW_CAL", keys, tuple(str(d[k]) for k in keys))
        fields = dict(x.split("=", 1) for x in line.strip().split(",")[1:] if "=" in x)
        return ("DW", keys + ("round", "leg"), tuple(str(d[k]) for k in keys) + (fields.get("round", "1"), fields.get("leg", "1")))
    if line.startswith("TURN_CSV,"):
        d = decode_turn(line, TURN_KEYS)
        if d is None:
            return None
        fields=dict(x.split("=",1) for x in line.strip().split(",")[1:] if "=" in x)
        try:
            if "settle" in fields and int(fields["settle"]) not in (0,1):return None
            if "exit" in fields and not 0<=int(fields["exit"])<=4:return None
        except ValueError:return None
        return ("TURN", TURN_KEYS+TURN_EXT, tuple(str(d[k]) for k in TURN_KEYS)+tuple(fields.get(k,"") for k in TURN_EXT))
    if line.startswith("TURN_OBS,"):
        d = decode_turn_observations(line)
        if d is None:
            return None
        return ("TURN_OBS", TURN_OBS_KEYS, tuple(str(d[k]) for k in TURN_OBS_KEYS))
    if line.startswith("DIAG_CSV,"):
        d = decode_diag(line, DIAG_KEYS)
        if d is None:
            return None
        return ("DIAG", DIAG_KEYS, tuple(str(d[k]) for k in DIAG_KEYS))
    if line.startswith("MTEST,DATA,"):
        fields = {}
        for item in line.strip().split(",")[2:]:
            k, sep, v = item.partition("=")
            if not sep or k in fields:
                return None
            fields[k] = v
        if not all(_DECIMAL.fullmatch(fields.get(k, "")) for k in MTEST_LEGACY_KEYS):
            return None
        if "yaw_cd" in fields and not _DECIMAL.fullmatch(fields["yaw_cd"]):
            return None
        if "vbat_mv" in fields and not _DECIMAL.fullmatch(fields["vbat_mv"]):
            return None
        return ("MTEST", MTEST_KEYS, tuple(fields.get(k, "0") for k in MTEST_KEYS))
    if line.startswith(("FA_CSV,", "FA,CAL_SAMPLE,")):
        cal = line.startswith("FA,CAL_SAMPLE,")
        keys = FA_CAL_KEYS if cal else FA_KEYS
        d = decode_fa(line.replace("FA,CAL_SAMPLE,", "FA_CAL,", 1), keys)
        if d is None:
            return None
        return ("FA_CAL" if cal else "FA", keys, tuple(str(d[k]) for k in keys))
    parts = line.strip().split(",")
    if not parts:
        return None
    sensor = {"ONEBOX_CSV":"ONEBOX","PIVOT_CSV":"PIVOT","CAL_IR":"CAL"}.get(parts[0],parts[0])
    if sensor not in TEST_CSV_COLUMNS:
        return None
    fields = {}
    for item in parts[1:]:
        key, sep, value = item.partition("=")
        if sep and key:
            fields[key] = value

    if sensor == "CAL":
        keys=("ms","stage","L0","L45","L90","R0","R45","R90")
        if not all(_DECIMAL.fullmatch(fields.get(k,"")) for k in keys): return None
        if int(fields["ms"])<0 or int(fields["ms"])>240000 or int(fields["stage"]) not in (0,1): return None
        if any(int(fields[k])>4095 or int(fields[k])<0 for k in keys[2:]): return None
        values=tuple(fields[k] for k in keys)
    elif sensor == "ENC":
        if (len(parts) == 3 and
                all(_DECIMAL.fullmatch(value) for value in parts[1:])):
            values = tuple(parts[1:])
        elif all(_DECIMAL.fullmatch(fields.get(key, "")) for key in ("left", "right")):
            values = (fields["left"], fields["right"])
        else:
            return None
    elif sensor == "PIVOT":
        keys=("ms","valid","age_us","yaw_cd","angle_cd","gz_cd","target","left","right","pwm_l","pwm_r","ref_l","ref_r","speed_l","speed_r")
        if not all(_DECIMAL.fullmatch(fields.get(k,"")) for k in keys) or fields["valid"] not in ("0","1"): return None
        deg=lambda k: f"{int(fields[k])/100:.2f}" if fields["valid"]=="1" else ""
        values=(fields["ms"],fields["valid"],deg("yaw_cd"),fields["age_us"],deg("angle_cd"),deg("gz_cd"))+tuple(fields[k] for k in keys[6:])
    elif sensor == "ONEBOX":
        # Absolute encoder totals from the same hardware reader as
        # Log Receive, plus motor driver APPLIED permille PWM, not targets.
        keys = ("ms", "left", "right", "pwm_l", "pwm_r")
        if not all(_DECIMAL.fullmatch(fields.get(key, "")) for key in keys):
            return None
        speed_keys = ("ref_l", "ref_r", "speed_l", "speed_r")
        if any(key in fields for key in speed_keys) and not all(_DECIMAL.fullmatch(fields.get(key, "")) for key in speed_keys):
            return None
        values = tuple(fields[key] for key in keys) + tuple(fields.get(key, "") for key in speed_keys)
        if fields.get("heading")=="1":
            sensor="HEADING"
            if fields.get("valid") not in ("0","1") or not all(_DECIMAL.fullmatch(fields.get(k,"")) for k in ("age_us","angle_cd","gz_cd")):
                return None
    elif sensor == "ALL":
        keys = ("enc_l", "enc_r", "ir_valid", "L0", "L45", "L90",
                "R0", "R45", "R90", "mpu_valid", "yaw_cd", "gz_cd")
        if not all(_DECIMAL.fullmatch(fields.get(key, "")) for key in keys):
            return None
        values = tuple(fields[key] for key in keys)
    elif sensor == "IR":
        keys = ("valid", "L0", "L45", "L90", "R0", "R45", "R90")
        if not all(_DECIMAL.fullmatch(fields.get(key, "")) for key in keys):
            return None
        values = tuple(fields[key] for key in keys)
    else:
        valid = fields.get("valid")
        if valid not in ("0", "1"):
            return None
        ms, age = fields.get("ms", ""), fields.get("age_us", "")
        if any(v and not _DECIMAL.fullmatch(v) for v in (ms, age)):
            return None
        if valid == "0":
            values = (ms, "0", "", age)
        else:
            if not _DECIMAL.fullmatch(fields.get("yaw_cd", "")):
                return None
            values = (ms, "1", f"{int(fields['yaw_cd'])/100:.2f}", age)
    if sensor in ("ONEBOX","PIVOT","HEADING"):
        extra=("dl","dr","sync","remain","phase")
        if any(k in fields for k in extra) and not all(_DECIMAL.fullmatch(fields.get(k,"")) for k in extra):
            return None
        values+=tuple(fields.get(k,"") for k in extra)
    if sensor=="HEADING":
        values+=(fields["valid"],fields["age_us"])+tuple(f"{int(fields[k])/100:.2f}" if fields["valid"]=="1" else "" for k in ("angle_cd","gz_cd"))
    if sensor in ("PIVOT","HEADING"):
        if sensor=="HEADING": values+=(fields.get("hold",""),)
        pd_keys=("p","d","u")
        if any(k in fields for k in pd_keys) and not all(_DECIMAL.fullmatch(fields.get(k,"")) for k in pd_keys):
            return None
        values+=tuple(fields.get(k,"") for k in pd_keys)
    if sensor=="HEADING" and "cells" in fields:
        keys=("cells","base","yaw_ref_cd","yaw_cd")
        if not all(_DECIMAL.fullmatch(fields.get(k,"")) for k in keys) or not 1<=int(fields["cells"])<=15: return None
        if not all(_DECIMAL.fullmatch(fields.get(k,"")) for k in ("dl","dr","remain")): return None
        n=int(fields["cells"]);avg=(int(fields["dl"])+int(fields["dr"]))/2
        values+=(str(n),str(n*ONEBOX_CELL_COUNTS),f"{avg/ONEBOX_CELL_COUNTS:.5f}",f"{(n*ONEBOX_CELL_COUNTS-avg)*ONEBOX_MM_PER_COUNT:.3f}",fields["base"],f"{int(fields['yaw_ref_cd'])/100:.2f}",f"{int(fields['yaw_cd'])/100:.2f}" if fields["valid"]=="1" else "",f"{-int(fields['angle_cd'])/100:.2f}" if fields["valid"]=="1" else "")
        sensor="MULTI"
    if sensor=="ONEBOX" and "cells" in fields:
        if not all(_DECIMAL.fullmatch(fields.get(k,"")) for k in ("cells","base","dl","dr","remain")) or not 1<=int(fields["cells"])<=15:return None
        n=int(fields["cells"]);avg=(int(fields["dl"])+int(fields["dr"]))/2
        values+=(str(n),str(n*ONEBOX_CELL_COUNTS),f"{avg/ONEBOX_CELL_COUNTS:.5f}",f"{(n*ONEBOX_CELL_COUNTS-avg)*ONEBOX_MM_PER_COUNT:.3f}",fields["base"])
        sensor="MULTI_ENC"
    if sensor=="MPU":
        gz=fields.get("gz_cd","")
        values+=(f"{int(gz)/100:.2f}" if fields.get("valid")=="1" and _DECIMAL.fullmatch(gz) else "",)
    if sensor in ("ENC", "ALL", "ONEBOX", "MPU", "PIVOT","HEADING","MULTI","MULTI_ENC"):
        values = (host_time or datetime.now().isoformat(timespec="milliseconds"),) + values
    return sensor, TEST_CSV_COLUMNS[sensor], values


CSV_COLUMNS = (
    "host_time", "type", "ms", "valid", "age_us", "yaw_cd", "gz_cd",
    "L0", "L45", "L90", "R0", "R45", "R90",
    "left", "right", "pps_l", "pps_r",
    "dt_ms", "delta_l", "delta_r", "window_l", "window_r", "scan", "raw",
)

def data_to_csv_row(line, host_time=None):
    """Normalize telemetry to fixed columns; preserve unrecognized data in raw."""
    row = {col: "" for col in CSV_COLUMNS}
    row["host_time"] = host_time or datetime.now().isoformat(timespec="milliseconds")
    parts = line.strip().split(",")
    row["type"] = parts[0] if parts else ""
    row["raw"] = line.strip()
    for part in parts[1:]:
        key, sep, value = part.partition("=")
        if sep and key in row and key not in ("type", "raw", "host_time"):
            row[key] = value
    if (row["type"] == "ENC" and len(parts) == 3 and
            all(_DECIMAL.fullmatch(value) for value in parts[1:])):
        row["left"], row["right"] = parts[1:]
    if row["type"] == "ENC_CSV" and len(parts) >= 6:
        for key, value in zip(("ms", "left", "right", "pps_l", "pps_r"), parts[1:6]):
            if "=" not in value:
                row[key] = value
    return row

def csv_row_text(row):
    import csv
    import io
    output = io.StringIO(newline="")
    writer = csv.writer(output, lineterminator="")
    writer.writerow([row.get(key, "") for key in CSV_COLUMNS])
    return output.getvalue()

class DualSessionLog:
    """Automatic DATA-ONLY logger with explicit Encoder Start/Stop sessions.

    Encoder -> Log Receive is armed but idle until STM32 acknowledges Start.
    Each Start creates a new timestamp-named CSV in the SAME stable folder:

        logs/spp_runs/mode 7 - encoder test - log receiver/
            YYYYMMDD_HHMMSS_ffffff_COM16.csv

    Every acknowledged Stop flushes/closes that file. The next Start always
    opens another; files are never appended across separate runs. IR/MPU keep
    their existing per-test folder behavior. Maze and Turn Arc runs also record
    their discrete events alongside the CSV.
    """

    SENSOR_TEST_NAMES = {"IR": "IR Test", "ENC": "Encoder Test",
                         "MPU": "MPU Test", "ALL": "All Sensors Test",
                         "ONEBOX": "1 Box Forward", "PIVOT": "MPU Pivot", "CAL": "Calibration"}
    TEST_NAME_TO_SENSOR = {name: key for key, name in SENSOR_TEST_NAMES.items()}
    _SELECT_RE = re.compile(r"^Selected test (?:1|3|4): (IR Test|MPU Test|All Sensors Test)$")
    _ENC_LOG_SELECT = "Selected encoder option 1: Log Receive"
    _ONEBOX_SELECT = "Selected encoder option 2: 1 Box Forward"
    _MODE_RE = re.compile(r"^Selected mode ([1-7]):")

    def __init__(self, root):
        self.root = Path(root)
        self.files = {}
        self.paths = {}
        self.runs = []
        self.port = ""
        self.active_sensor = None
        self.active_folder = None
        self._active_file = None
        self._dw_fa_file = None
        self._dw_fa_path = None
        self._dw_fa_ctx = ("", "")
        self._maze_event_file = None
        self._maze_debug_file = None
        self._turn_event_file = None
        self._turn_event_path = None
        self._turn_obs_file = None
        self.last_saved_path = None
        self._has_menu_context = False
        self._streaming = True

    def open_session(self, port):
        """Reset on connect WITHOUT creating any empty file/folder."""
        self.close()
        self.port = re.sub(r"[^A-Za-z0-9_-]", "_", port)[:40] or "COM"
        self.paths = {}
        self.runs = []
        self.last_saved_path = None

    def _close_active(self):
        if self._maze_debug_file:
            self._maze_debug_file.close()
            self._maze_debug_file = None
        if self._maze_event_file:
            self._maze_event_file.close()
            self._maze_event_file = None
        if self._turn_event_file:
            self._turn_event_file.close()
            self._turn_event_file = None
        if self._turn_obs_file:
            self._turn_obs_file.close()
            self._turn_obs_file = None
        if self._dw_fa_file:
            self._dw_fa_file.flush()
            self._dw_fa_file.close()
        self._dw_fa_file = None
        self._dw_fa_path = None
        self._dw_fa_ctx = ("", "")
        if self._active_file:
            # Line-buffered CSV, explicit flush and close on Stop/Back/COM end.
            self._active_file.flush()
            self._active_file.close()
            if self.active_sensor in self.paths:
                self.last_saved_path = self.paths[self.active_sensor]
        self._active_file = None
        self.files = {}
        self.active_folder = None

    def _deactivate(self):
        self._close_active()
        self.active_sensor = None
        self._streaming = False

    def _observe_status(self, line, host_time=None):
        """Route status and record discrete events for active LC_CAL, Maze and Turn Arc runs."""
        if line.startswith("MTEST,START,"):
            self._has_menu_context = True
            self._close_active()
            self.active_sensor = "MTEST"
            self._streaming = True
            self._open_run("MTEST", MTEST_KEYS, host_time)
            return
        if line.startswith("MTEST,END,") and self.active_sensor == "MTEST":
            self._streaming = False
            self._close_active()
            return
        if line.startswith("FD,START,"):
            self._has_menu_context=True
            self._close_active()
            self.active_sensor="FD"
            self._streaming=True
            self._open_run("FD", FD_KEYS, host_time)
            self._maze_event_file=self.paths["FD"].with_suffix(".events.txt").open("x",encoding="utf-8",buffering=1)
            self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
            return
        if line.startswith("FD,"):
            if self.active_sensor=="FD" and self._maze_event_file:
                self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
                if line.startswith("FD,END,"):
                    self._streaming=False
                    self._close_active()
            return
        if line.startswith("DGC,START,"):
            f = dict(x.split("=",1) for x in line.split(",")[2:] if "=" in x)
            if f.get("offset_mm") not in ("-10","-5","0","5","10") or f.get("dir") not in ("0","1") or not re.fullmatch(r"[1-9][0-9]*", f.get("repeat","")):
                return
            self._has_menu_context=True
            self._close_active()
            self.active_sensor="DGC"
            self._streaming=True
            self._dgc_label=(f["offset_mm"], f["dir"], f["repeat"])
            self._open_run("DGC", DGC_KEYS, host_time)
            self._maze_event_file=self.paths["DGC"].with_suffix(".events.txt").open("x",encoding="utf-8",buffering=1)
            self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
            return
        if line.startswith("DGC,"):
            if self.active_sensor=="DGC" and self._maze_event_file:
                self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
                if line.startswith("DGC,END,"):
                    self._streaming=False
                    self._close_active()
            return
        if line.startswith("LC_CAL,START,"):
            f = dict(x.split("=",1) for x in line.split(",")[2:] if "=" in x)
            if f.get("kind") not in ("1","2","3") or f.get("repeat") not in ("1","2","3"):
                return
            self._has_menu_context=True
            self._close_active()
            self.active_sensor="LC_CAL"
            self._streaming=True
            self.lc_kind=int(f["kind"])
            self._open_run("LC_CAL", LC_CAL_KEYS, host_time)
            self._maze_event_file=self.paths["LC_CAL"].with_suffix(".events.txt").open("x",encoding="utf-8",buffering=1)
            self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
            return
        if line.startswith("LC_CAL,"):
            if self.active_sensor=="LC_CAL" and self._maze_event_file:
                self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
                if line.startswith("LC_CAL,END,"):
                    self._streaming=False
                    self._close_active()
            return
        if line.startswith("MAZE,START,"):
            self._has_menu_context=True
            self._close_active()
            self.active_sensor="MAZE"
            self._streaming=True
            self._open_run("MAZE", MAZE_KEYS, host_time)
            self._maze_event_file=self.paths["MAZE"].with_suffix(".events.txt").open("x", encoding="utf-8", buffering=1)
            self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
            return
        if line.startswith(("MAZE,", "CELL:")):
            if self._maze_event_file:
                self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
            if line.startswith("MAZE,RESULT,") and self.active_sensor=="MAZE":
                self._streaming=False
                self._close_active()
            return
        if line.startswith("DW,MENU,"):
            self._has_menu_context=True;self._deactivate()
            try:
                d=dict(x.split("=",1) for x in line.split(",")[2:])
                if d["page"]=="6" and d["active"]=="0":self.active_sensor="DW"
                elif d["page"]=="8" and d["active"] in ("0","1"):self.active_sensor="FA"
                elif d["page"]=="5" and d["active"]=="0":self.active_sensor="IR";self._streaming=d.get("stream")=="1"
            except (ValueError,KeyError):pass
            return
        if line.startswith("DW,VALUES,"):
            try:self.dw_meta={k:int(v) for k,v in (x.split("=",1) for x in line.split(",")[2:]) if k in META or k=="rounds"}
            except ValueError:self.dw_meta={}
            return
        if line.startswith(("DW,START,","DW,CAL_START,")):
            sensor="DW_CAL" if line.startswith("DW,CAL_START,") else "DW"
            if self.active_sensor in ("DW","DW_CAL"):
                self._close_active();self.active_sensor=sensor;self._streaming=True
                self.dw_run_meta=dict(getattr(self,"dw_meta",{}))
                self._open_run(sensor,CAL_KEYS if sensor=="DW_CAL" else KEYS+("round","leg")+META,host_time)
                if sensor=="DW":
                    self._maze_event_file=self.paths["DW"].with_suffix(".events.txt").open("x",encoding="utf-8",buffering=1)
                    self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
            return
        if line.startswith("DW,") and self.active_sensor=="DW" and self._maze_event_file:
            self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
        if line.startswith(("DW,RESULT,","DW,CAL_RESULT,","DW,REJECT,")):
            if self.active_sensor in ("DW","DW_CAL"):self._streaming=False;self._close_active()
            return
        if line.startswith("DW,FA_BEGIN,"):
            if self.active_sensor == "DW" and self._streaming:
                fields = dict(x.split("=", 1) for x in line.split(",")[2:] if "=" in x)
                self._dw_fa_ctx = (fields.get("round", ""), fields.get("leg", ""))
            return
        if line.startswith("DW,FA_END,"):
            self._dw_fa_ctx = ("", "")
            return
        if line.startswith("FA,VALUES,"):
            try:self.fa_meta={k:int(v) for k,v in (x.split("=",1) for x in line.split(",")[2:]) if k in FA_META}
            except ValueError:self.fa_meta={}
            return
        if line.startswith(("FA,START,","FA,CAL_START,")):
            sensor="FA_CAL" if line.startswith("FA,CAL_START,") else "FA"
            if self.active_sensor in ("FA","FA_CAL"):
                self._close_active();self.active_sensor=sensor;self._streaming=True
                self.fa_run_meta=dict(getattr(self,"fa_meta",{}))
                self._open_run(sensor,FA_CAL_KEYS if sensor=="FA_CAL" else FA_KEYS+FA_META,host_time)
                self._maze_event_file=self.paths[sensor].with_suffix(".events.txt").open("x",encoding="utf-8",buffering=1)
                self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
            return
        if line.startswith("FA,") and self.active_sensor in ("FA","FA_CAL") and self._maze_event_file:
            self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
        if line.startswith(("FA,RESULT,","FA,CAL_RESULT,","FA,CAL_SAVE_FAIL,","FA,REJECT,")):
            if self.active_sensor in ("FA","FA_CAL"):self._streaming=False;self._close_active()
            return
        if line.startswith("TURN,MENU,"):
            self._has_menu_context=True;self._deactivate()
            try:
                d=dict(x.split("=",1) for x in line.split(",")[2:])
                act=int(d.get("active","255"))
                if d.get("page")=="9" and 0<=act<len(TURN_NAMES):
                    self.active_sensor="TURN";self.turn_name=TURN_NAMES[act]
                elif d.get("page")=="9" and act==len(TURN_NAMES):
                    self.active_sensor="DIAG"
            except (ValueError,KeyError):pass
            return
        if line.startswith("DIAG,VALUES,"):
            try:
                vals=dict(x.split("=",1) for x in line.split(",")[2:] if "=" in x)
                self.diag_meta={k:vals[k] for k in DIAG_META if k in vals}
                self.diag_hcells=vals.get("hcells","2")
            except ValueError:self.diag_meta={}
            return
        if line.startswith("DIAG,START,"):
            if self.active_sensor=="DIAG":
                self._close_active();self._streaming=True
                self.diag_run_meta=dict(getattr(self,"diag_meta",{}))
                vals=dict(x.split("=",1) for x in line.split(",")[2:] if "=" in x)
                if "hcells" in vals: self.diag_hcells=vals["hcells"]
                self._open_run("DIAG",DIAG_KEYS+DIAG_META,host_time)
                self._maze_event_file=self.paths["DIAG"].with_suffix(".events.txt").open("x",encoding="utf-8",buffering=1)
                self._maze_event_file.write(f"{host_time or datetime.now().isoformat()} {line}\n")
            return
        if line.startswith(("DIAG_REC,","DIAG,REC_START,","DIAG,CHAIN_PLAN,","DIAG,PATH_CFG,","DIAG,PATH_ARC_RESULT,","DIAG,PATH_ARC_EXIT,","DIAG,REC_RESULT,")):
            if self.active_sensor=="DIAG" and self._streaming and self._maze_event_file:
                self._maze_event_file.write(f"{host_time or datetime.now().isoformat()} {line}\n")
            return
        if line.startswith(("DIAG,RESULT,","DIAG,REJECT,")):
            if self.active_sensor=="DIAG" and self._maze_event_file:
                self._maze_event_file.write(f"{host_time or datetime.now().isoformat()} {line}\n")
            if self.active_sensor=="DIAG":self._streaming=False;self._close_active()
            return
        if line.startswith("TURN,VALUES,"):
            try:
                vals=dict(x.split("=",1) for x in line.split(",")[2:] if "=" in x)
                self.turn_meta={k:vals[k] for k in TURN_META if k in vals}
            except ValueError:self.turn_meta={}
            return
        if line.startswith("TURN,START,"):
            if self.active_sensor=="TURN":
                self._close_active();self._streaming=True
                self.turn_run_meta=dict(getattr(self,"turn_meta",{}))
                vals = dict(x.split("=", 1) for x in line.split(",")[2:] if "=" in x)
                self.turn_run_meta.update((k, vals[k]) for k in TURN_META if k in vals)
                self._open_run("TURN",TURN_KEYS+TURN_EXT+TURN_META,host_time)
                self._turn_event_path = self.paths["TURN"].with_suffix(".events.txt")
                self._turn_event_file = self._turn_event_path.open("x", encoding="utf-8", buffering=1)
                self._turn_event_file.write(f"{host_time or datetime.now().isoformat()} {line}\n")
            return
        if line.startswith("TURN,"):
            result = line.startswith("TURN,RESULT,")
            if self._turn_event_file:
                self._turn_event_file.write(f"{host_time or datetime.now().isoformat()} {line}\n")
            elif result and self._turn_event_path:
                # Menu changes close continuous data before the firmware emits its abort result.
                with self._turn_event_path.open("a", encoding="utf-8") as events:
                    events.write(f"{host_time or datetime.now().isoformat()} {line}\n")
            if result:
                self._turn_event_path = None
            if result and self.active_sensor == "TURN":
                self._streaming = False
                self._close_active()
            return
        if line == "Selected mode 1: Calibration":
            self._has_menu_context=True
            self._deactivate()
            self.active_sensor="CAL"
            self._streaming=False
            return
        if line.startswith("CAL,START,mode=1,stages=2"):
            if self.active_sensor=="CAL":
                self._close_active()
                self._streaming=True
                self._open_run("CAL",TEST_CSV_COLUMNS["CAL"],host_time)
            return
        if line == "CAL,EXIT":
            self._deactivate()
            return
        if line.startswith(("CAL,REVIEW,","CAL,FAULT,","CAL,END,")):
            if self.active_sensor=="CAL":
                self._streaming=False
                self._close_active()
            return

        if line.startswith("Selected mpu option "):
            self._has_menu_context=True
            self._deactivate()
            name=line.partition(": ")[2]
            if name=="MPU Heading Hold":
                self.active_sensor="HEADING"
            elif name.startswith("Pivot "):
                self.active_sensor="PIVOT"
                self.pivot_name=name
            return
        if line.startswith("MPU Test:") or line.startswith("MPU Test option "):
            self._has_menu_context=True
            self._deactivate()
            return
        if line.startswith("PIVOT,START,"):
            if self.active_sensor=="PIVOT" and not self._streaming:
                self._close_active()
                self._streaming=True
                self._open_run("PIVOT",TEST_CSV_COLUMNS["PIVOT"],host_time)
                self._maze_event_file=self.paths["PIVOT"].with_suffix(".events.txt").open("x",encoding="utf-8",buffering=1)
                self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
            return
        if line.startswith("PIVOT,") and self.active_sensor=="PIVOT" and self._maze_event_file:
            self._maze_event_file.write((host_time or datetime.now().isoformat())+" "+line+"\n")
        if line.startswith(("PIVOT,RESULT,","PIVOT,REJECT,")):
            if self.active_sensor=="PIVOT":
                self._streaming=False
                self._close_active()
            return
        if line == self._ENC_LOG_SELECT:
            # Selecting Log Receive only ARMS the mode. Neither the firmware
            # nor the host should create an encoder CSV before Start.
            self._has_menu_context = True
            self._close_active()
            self.active_sensor = "ENC"
            self._streaming = False
            return

        if line.startswith("Selected encoder option 3: Multi Box Forward"):
            self._has_menu_context=True;self._deactivate();self.active_sensor="MULTI_ENC" if "Encoder Only" in line else "MULTI";return
        if line.startswith((self._ONEBOX_SELECT,"Selected encoder option 9: 1 Box Forward + MPU")):
            # Selection only ARMS 1-box. Never open a motion CSV until the
            # firmware acknowledges a successful ONEBOX,START.
            self._has_menu_context = True
            self._close_active()
            self.active_sensor = "HEADING" if line.startswith("Selected encoder option 9:") else "ONEBOX"
            self._streaming = False
            return

        if line.startswith("ONEBOX,START,"):
            if self.active_sensor in ("ONEBOX","HEADING","MULTI","MULTI_ENC"):
                if self.active_sensor in ("MULTI","MULTI_ENC"):
                    m=re.search(r",cells=(\d+)",line)
                    if not m or not 1<=int(m.group(1))<=15: return
                    self.multi_cells=int(m.group(1))
                self._close_active()
                self._streaming = True
                self._open_run(self.active_sensor, TEST_CSV_COLUMNS[self.active_sensor], host_time)
            return

        if line.startswith(("ONEBOX,RESULT,", "ONEBOX,REJECT,")):
            if self.active_sensor in ("ONEBOX","HEADING","MULTI","MULTI_ENC"):
                self._streaming = False
                self._close_active()  # Includes DONE, Stop and faults.
            return

        if (line.startswith("Encoder Test") or
                line.startswith("Selected encoder option ") or
                line == "Selected test 2: Encoder Test"):
            self._has_menu_context = True
            self._deactivate()
            return

        selected = self._SELECT_RE.fullmatch(line)
        if selected:
            self._has_menu_context = True
            self._close_active()
            self.active_sensor = self.TEST_NAME_TO_SENSOR[selected.group(1)]
            self._streaming = self.active_sensor != "MPU"
            return

        if line.startswith("System Test ") or line.startswith("System Test:"):
            # Browsing to another submenu item or Back invalidates the stream.
            self._has_menu_context = True
            self._deactivate()
            return

        mode = self._MODE_RE.match(line)
        if mode:
            self._has_menu_context = True
            self._deactivate()
            return

        if line.startswith("TEST STREAM STOPPED: "):
            if line.partition(": ")[2] == self.SENSOR_TEST_NAMES.get(self.active_sensor):
                self._streaming = False
                if self.active_sensor in ("ENC", "MPU", "IR"):
                    # Each encoder, manual angle or IR calibration take is independent.
                    self._close_active()
        elif line.startswith("TEST STREAM STARTED: "):
            if line.partition(": ")[2] == self.SENSOR_TEST_NAMES.get(self.active_sensor):
                # Encoder, MPU and IR create a fresh file on each acknowledged START.
                if self.active_sensor in ("ENC", "MPU", "IR"):
                    self._close_active()
                    self._open_run(self.active_sensor, TEST_CSV_COLUMNS[self.active_sensor], host_time)
                self._streaming = True

    def _open_csv_file(self, folder, headers, host_time):
        """Create a unique timestamped CSV file inside folder and write header."""
        try:
            sample = datetime.fromisoformat(host_time) if host_time else datetime.now()
        except ValueError:
            sample = datetime.now()
        stamp = sample.strftime("%Y%m%d_%H%M%S_%f")
        folder.mkdir(parents=True, exist_ok=True)
        basename = f"{stamp}_{self.port or 'COM'}"
        for attempt in range(100):
            filename = basename if attempt == 0 else f"{basename}_{attempt:02d}"
            path = folder / (filename + ".csv")
            try:
                handle = path.open("x", encoding="utf-8", newline="", buffering=1)
                break
            except FileExistsError:
                continue
        else:
            raise FileExistsError("Cannot allocate unique CSV filename")
        try:
            handle.write(",".join(headers) + "\n")
        except OSError:
            handle.close()
            path.unlink(missing_ok=True)
            raise
        return handle, path

    def _open_run(self, sensor, headers, host_time):
        """Open a fresh file; Encoder uses a stable folder and timestamp file."""
        try:
            sample = datetime.fromisoformat(host_time) if host_time else datetime.now()
        except ValueError:
            sample = datetime.now()
        stamp = sample.strftime("%Y%m%d_%H%M%S_%f")

        if sensor in ("FD","DGC","LC_CAL","MAZE","MTEST","DW","DW_CAL","FA","FA_CAL","TURN","DIAG","ENC", "ONEBOX", "HEADING", "CAL","MULTI","MULTI_ENC"):
            if sensor=="MTEST":
                folder=self.root/"mode 7 - encoder test - motor load"
            elif sensor=="FD":
                folder=self.root/"calibration"/"front_distance"
            elif sensor=="DGC":
                offset,direction,_=self._dgc_label
                folder=self.root/"calibration"/"diagonal"/("forward" if direction=="0" else "reverse")/("offset_"+offset+"_mm")
            elif sensor=="LC_CAL":
                folder=self.root/"calibration"/"longitudinal"/("post","wall_lost","wall_enter")[self.lc_kind-1]
            elif sensor=="MAZE":
                folder=self.root/"maze_runs"
            elif sensor in ("DW","DW_CAL"):
                folder=self.root/"mode 7 - ir test - double wall"/("center_calibration" if sensor=="DW_CAL" else "multi_box_forward")
                if sensor=="DW":
                    meta=getattr(self,"dw_run_meta",{})
                    suffix=f"_{meta['rounds']}x" if meta.get("rounds",1)>1 else ""
                    folder=folder/(str(meta.get("cells","unknown"))+"_cells"+suffix)
            elif sensor in ("FA","FA_CAL"):
                folder = self.root / "mode 7 - ir test - front align" / ("center_calibration" if sensor == "FA_CAL" else "align")
            elif sensor == "TURN":
                meta = getattr(self, "turn_run_meta", {})
                tname = meta.get("name")
                if tname not in TURN_NAMES:
                    tname = getattr(self, "turn_name", "arc")
                tdir = "L" if str(meta.get("dir", "1")) == "1" else "R"
                folder = self.root / "mode 7 - motion turn" / f"{tname}_{tdir}"
            elif sensor == "DIAG":
                hc = str(getattr(self, "diag_hcells", "2"))
                folder = self.root / "mode 7 - motion turn" / f"DIAG_{hc}hc"
            elif sensor in ("MULTI","MULTI_ENC"):
                folder=self.root/("mode 7 - encoder test - multi box forward - "+("heading" if sensor=="MULTI" else "encoder only"))/f"{self.multi_cells}_cells"
            elif sensor == "CAL":
                folder = self.root / "mode 1 - ir calibration wall-open"
            else:
                name = ("log receiver" if sensor == "ENC" else "1 box forward - heading" if sensor=="HEADING" else "1 box forward")
                folder = self.root / ("mode 7 - encoder test - " + name)
            handle, path = self._open_csv_file(folder, headers, host_time)
        else:
            test = ("MPU Test - "+self.pivot_name) if sensor=="PIVOT" else self.SENSOR_TEST_NAMES[sensor]
            label = f"Mode 7 - {test} - {stamp}_{self.port or 'COM'}"
            for attempt in range(100):
                name = label if attempt == 0 else f"{label}_{attempt:02d}"
                folder = self.root / name
                try:
                    folder.mkdir(parents=True, exist_ok=False)
                    break
                except FileExistsError:
                    continue
            else:
                raise FileExistsError("Cannot allocate unique test log directory")
            path = folder / "continuous_data.csv"
            handle = path.open("x", encoding="utf-8", newline="", buffering=1)
            try:
                handle.write(",".join(headers) + "\n")
            except OSError:
                handle.close()
                path.unlink(missing_ok=True)
                folder.rmdir()
                raise

        self._active_file = handle
        self.active_folder = folder
        self.files = {sensor: handle}
        self.paths[sensor] = path
        self.runs.append(path)

    def write(self, line, category=None, host_time=None):
        """Persist valid test measurements and supported run events."""
        stream = category or classify_spp_line(line)
        if stream == "status":
            self._observe_status(line.strip(), host_time=host_time)
            return None
        if stream != "data":
            return None

        record = sensor_test_csv(line, host_time=host_time)
        if record is None:
            # Reject non-System-Test telemetry instead of producing mixed CSV.
            return None
        sensor, headers, values = record
        if sensor == "MAZE_DEBUG":
            if self.active_sensor != "MAZE" or not self._streaming or self._active_file is None:
                return None
            path = self.paths["MAZE"]
            if self._maze_debug_file is None:
                self._maze_debug_file = path.with_suffix(".debug.csv").open("x",encoding="utf-8",buffering=1)
                self._maze_debug_file.write(",".join(headers)+"\n")
            self._maze_debug_file.write(",".join(values)+"\n")
            return path
        if sensor == "TURN_OBS":
            if self.active_sensor != "TURN" or not self._streaming or self._active_file is None:
                return None
            path = self.paths["TURN"]
            if self._turn_obs_file is None:
                self._turn_obs_file = path.with_suffix(".observations.csv").open("x", encoding="utf-8", buffering=1)
                self._turn_obs_file.write(",".join(headers) + "\n")
            self._turn_obs_file.write(",".join(values) + "\n")
            return path
        if self.active_sensor is None:
            if self._has_menu_context or sensor in ("ENC", "ONEBOX", "HEADING", "MPU", "PIVOT", "CAL","MULTI","MULTI_ENC","DW","DW_CAL","FA","FA_CAL","TURN","DIAG","MAZE","LC_CAL","DGC","FD"):
                # Encoder and MPU angle log is STRICTLY opt-in via Log Receive even after
                # reconnect; never infer it from an unsolicited ENC frame.
                return None
            # Preserve historical IR/MPU reconnect recovery if no menu
            # events have been received on this COM session.
            self.active_sensor = sensor
            self._streaming = True
        if sensor == "FA" and self.active_sensor == "DW" and self._streaming:
            if self._dw_fa_file is None:
                fa_folder = self.root / "mode 7 - ir test - double wall" / "front_align"
                fa_headers = FA_KEYS + ("round", "leg") + FA_META
                self._dw_fa_file, self._dw_fa_path = self._open_csv_file(fa_folder, fa_headers, host_time)
                self.paths["DW_FA"] = self._dw_fa_path
                self.runs.append(self._dw_fa_path)
            meta_src = getattr(self, "fa_meta", {})
            row = tuple(values) + self._dw_fa_ctx + tuple(str(meta_src.get(k, "")) for k in FA_META)
            self._dw_fa_file.write(",".join(row) + "\n")
            return self._dw_fa_path
        if sensor != self.active_sensor or not self._streaming:
            return None
        if sensor=="DGC" and tuple(values[1:4]) != self._dgc_label:
            return None

        if self._active_file is None:
            self._open_run(sensor, headers, host_time)
        if sensor=="DW":values=tuple(values)+tuple(str(getattr(self,"dw_run_meta",{}).get(k,"")) for k in META)
        elif sensor=="FA":values=tuple(values)+tuple(str(getattr(self,"fa_run_meta",{}).get(k,"")) for k in FA_META)
        elif sensor=="TURN":values=tuple(values)+tuple(str(getattr(self,"turn_run_meta",{}).get(k,"")) for k in TURN_META)
        elif sensor=="DIAG":values=tuple(values)+tuple(str(getattr(self,"diag_run_meta",{}).get(k,"")) for k in DIAG_META)
        self._active_file.write(",".join(values) + "\n")
        return self.paths[sensor]

    def close(self):
        self._close_active()
        self._turn_event_path = None
        self.active_sensor = None
        self._has_menu_context = False
        self._streaming = True
        self.port = ""
