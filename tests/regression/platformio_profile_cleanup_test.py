#!/usr/bin/env python3
"""Regression: retired PIO test modes are opt-in and live environments unchanged.
Software-only; never identifies old hardware test firmware as qualified for motion.
"""
import configparser
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
ACTIVE = (
    "genericSTM32F411CE",
    "mode_menu_96m",
    "mode_menu_96m_diag_shadow",
    "mode_menu_96m_diag_b0",
    "mode_menu_96m_diag_b1",
    "mode_menu_96m_diag_b2",
    "mode_menu_96m_diag_b3",
)
ARCHIVED_ACTIVE = (
    "genericSTM32F411CE",
    "production_oled_status_96m",
    "integration_diag_motor_off_96m",
    "integration_diag_motor_on_96m",
    "flash_map_diag_96m",
    "classic_spp_rate_diag_96m",
    "ir_filter_diag_96m",
    "ir_burst_diag_96m",
    "wall_pid_4cell_96m",
    "maze_sensor_capture_96m",
)
RETIRED = (
    "integration_diag_uart_96m",
    "integration_diag_encoder_motor_off_96m",
    "integration_diag_encoder_motor_on_96m",
    "integration_diag_encoder_motor_on_limited_30_96m",
    "speed_pid_alpha_008_96m",
    "speed_pid_alpha_010_96m",
    "speed_pid_alpha_030_96m",
    "ir_oled_test_96m",
    "oled_mpu_diag_96m",
    "system_test_96m",
    "turn_pid_diag_96m",
)

def read(path):
    config = configparser.ConfigParser(interpolation=None)
    config.read(ROOT/path, encoding="utf-8")
    return config

def effective_flags(cfg, name, stack=()):
    assert name not in stack, ("Cycle in PIO environment inheritance", stack, name)
    section = "env:" + name
    assert cfg.has_section(section), "Missing section: " + section
    raw = cfg.get(section, "build_flags", fallback="")
    # PIO uses dollar references to expand build_flags from parent sections.
    def expand(match):
        parent = match.group(1)
        return " ".join(effective_flags(cfg, parent, stack+(name,)))
    raw = re.sub(r"\$\{env:([^}.]+)\.build_flags\}", expand, raw)
    assert "${" not in raw, "Unresolved PIO reference in " + name
    return tuple(raw.split())

def test_cleanup():
    active = read("platformio.ini")
    legacy = read("platformio_legacy.ini")
    active_set = {s[4:] for s in active.sections() if s.startswith("env:")}
    legacy_set = {s[4:] for s in legacy.sections() if s.startswith("env:")}
    assert active.get("platformio", "default_envs", fallback="") == "mode_menu_96m"
    assert active_set == set(ACTIVE), (sorted(active_set-set(ACTIVE)), sorted(set(ACTIVE)-active_set))
    assert set(RETIRED).isdisjoint(active_set)
    assert set(ARCHIVED_ACTIVE+RETIRED) == legacy_set, "Unexpected legacy environments"
    # Guard the actual expanded firmware flags, not merely parent names.
    for name in ACTIVE:
        parent = active.get("env:"+name,"extends",fallback="")
        if parent:
            assert parent.startswith("env:") and parent[4:] in active_set, (
                name, "dangling active extends", parent
            )
    main = effective_flags(active, "genericSTM32F411CE")
    assert "-DIR_FILTER_DIAG=1" not in main
    assert "-DCLASSIC_SPP_RATE_DIAG=1" not in main
    assert "-DINTEGRATION_DIAG_MOTOR_ON=1" not in main
    assert "-DENCODER_SPEED_PID_DIAG=1" not in main
    assert "-DCLOCK_VALIDATE_96M=1" in main
    unified = effective_flags(active, "mode_menu_96m")
    assert "-DMODE_MENU_ONLY=1" in unified
    assert "-DOLED_SHARED_I2C=1" in unified
    assert "-DDIAG_FUSION_SHADOW=1" not in unified
    assert "-DDIAG_TEST_RECOVERY=1" in unified
    assert "-mfpu=fpv4-sp-d16" in unified
    assert "-mfloat-abi=softfp" in unified
    assert "-DDIAG_TEST_RECOVERY=1" not in main
    assert effective_flags(active, "mode_menu_96m_diag_shadow") == unified + ("-DDIAG_FUSION_SHADOW=1",)
    for i in range(4):
        assert effective_flags(active, f"mode_menu_96m_diag_b{i}") == unified + (f"-DDIAG_BENCH_METHOD={i}",)
    assert not any(f.startswith("-DDIAG_BENCH_METHOD") for f in unified)
    maze = (ROOT/"src/maze_run.c").read_text(encoding="utf-8")
    assert "MAZE_DIAG_SHARED" in maze and "DB_DiagTestStep(" in maze
    assert "DB_DiagRampSpeed(" in maze and "DB_CorridorSteerScale(" in maze
    assert "#ifdef DIAG_BENCH_METHOD\n    if(sm==5U && fast_pps>DB_MAX_PPS)" in maze
    diag = (ROOT/"src/diag_straight.c").read_text(encoding="utf-8")
    assert "#ifdef DIAG_TEST_RECOVERY" in diag and "DB_DiagTestStep(" in diag
    assert "-DIR_FILTER_DIAG=1" in effective_flags(legacy, "ir_burst_diag_96m")
    assert "-DIR_BURST_DIAG=1" in effective_flags(legacy, "ir_burst_diag_96m")
    spp_rate = effective_flags(legacy, "classic_spp_rate_diag_96m")
    assert "-DCLASSIC_SPP_RATE_DIAG=1" in spp_rate
    assert "-DINTEGRATION_DIAG=1" in spp_rate
    assert "-DINTEGRATION_DIAG_MOTOR_OFF=1" in spp_rate
    assert "-DINTEGRATION_DIAG_MOTOR_ON=1" not in spp_rate
    print("PLATFORMIO_MODES_CLEANUP_PASS: %d active, %d legacy, unified default=mode_menu_96m" %
          (len(ACTIVE), len(legacy_set)))

if __name__ == "__main__":
    test_cleanup()
