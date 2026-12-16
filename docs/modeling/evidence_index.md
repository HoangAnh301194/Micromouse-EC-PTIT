# Evidence Index — Motor Physics Model v1.0

Truy vết đầy đủ từng tham số trong [motor_parameters.json](../../results/motor_system_identification_phase1_1/motor_parameters.json) tới dữ liệu thực nghiệm gốc và mã nguồn tạo/kiểm chứng.

| Tham số | Trạng thái | Nguồn dữ liệu / Đo đạc trực tiếp | Script nhận dạng / xác minh |
|---|---|---|---|
| `R_ohm` (`12.2 Ω`) | `MEASURED` | Đo đầu cực động cơ bằng đồng hồ vạn năng | Tham số CLI `--resistance-left/right 12.2` |
| `cpr` (`269`), `wheel_diameter_mm` (`34.0`) | `MEASURED` | [include/pinout.h](../../include/pinout.h) | [tools/motor_system_identification.py](../../tools/motor_system_identification.py) |
| `L_H` | `NOT_IDENTIFIED` | Không đo được ở `1 kHz` không cảm biến dòng ($\tau_e \ll 1\text{ ms}$) | [results/motor_system_identification_20261217/report.md](../../results/motor_system_identification_20261217/report.md) |
| `gearbox_nominal_ratio` (`9.6`), `rotor_counts_per_rev` (`28`) | `ASSUMED` | [include/encoder_onebox_core.h](../../include/encoder_onebox_core.h#L8) (`GA12-N20 1500RPM ~9.6:1`) | — |
| `gear_ratio_encoder` (`269/28 = 9.607`) | `DERIVED` | Suy từ `cpr / rotor_counts_per_rev` | [tools/motor_physics_model_v1.py](../../tools/motor_physics_model_v1.py) |
| `p_1_s`, `q_rad_s2` | `IDENTIFIED` | `T1`, `T2` (`results/vm_1khz_debug_20261216/`) + `8` file `COAST_L/R_250..850.csv` (`results/vm_friction_1khz_20261217/coast_multi/`) | [tools/motor_system_id_phase1_1.py](../../tools/motor_system_id_phase1_1.py) |
| `a_rad_s2_V`, `b_1_s`, `c_rad_s2` | `IDENTIFIED` | `T1` (`1000‰`), `COAST_*` (`250..850‰` pha Powered), `STAIR_L/R_POS_MID_ASC` (`100..400‰`) | [tools/motor_system_id_phase1_1.py](../../tools/motor_system_id_phase1_1.py) |
| `v_breakaway_*`, `v_breakaway_onset_V` | `MEASURED` | `60` file `BRK_*` (`50..150‰`, 3 lần lặp/chiều, `results/vm_friction_1khz_20261217/breakaway/`) | [breakaway_repeatability.csv](../../results/motor_system_identification_phase1_1/breakaway_repeatability.csv) |
| `v_min_running_*` | `MEASURED` | `16` file `STAIR_*` (`10..400‰`, `results/vm_friction_1khz_20261217/staircase/`) | [staircase_steady_state.csv](../../results/motor_system_identification_phase1_1/staircase_steady_state.csv) |
| `Ke_V_s_rad`, `Kt_Nm_A`, `J0_kg_m2`, `B_Nm_s_rad` | `DERIVED` | Suy từ `(a, b, p, R)` dưới giả thiết `Kt = Ke`, hộp số lý tưởng | [motor_parameters.json](../../results/motor_system_identification_phase1_1/motor_parameters.json) |
| `tau_c_powered_Nm`, `tau_c_coast_Nm`, `tau_static_*` | `DERIVED` | `c*J0`, `q*J0`, `(Kt/R)*v_breakaway` | [motor_parameters.json](../../results/motor_system_identification_phase1_1/motor_parameters.json) |
| `kS_V`, `kV_V_s_rad`, `kA_V_s2_rad` | `DERIVED` | `c/a`, `b/a`, `1/a` | [motor_physics_model_v1.py](../../tools/motor_physics_model_v1.py) |
| `TB6612FNG` slew/Hi-Z/dead-time/1ms guard | `MEASURED`/`AUDITED` | [src/motor.c](../../src/motor.c) + `T1` (`t_ms=2..4`), `T3` (`t_ms=501..530`) | [motor_physics_model_v1_test.py](../../tests/regression/motor_physics_model_v1_test.py) |
| Validation `94` file thực nghiệm (`104` lượt) | `VERIFIED` | Dataset A, Slew Sweep, Staircase, Breakaway, Coast Multi | [validation_all_94_files.csv](../../results/motor_system_identification_phase1_1/validation_all_94_files.csv) |
