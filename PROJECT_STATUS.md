# PROJECT_STATUS — Micromouse STM32F411CEU6

**Ngày cập nhật:** 23/12/2026 (UTC+7). **Nhánh làm việc:** `phys-modeling` (tách từ `enc-269`: mô hình hóa vật lý hệ thống GA12-N20 `1500 RPM` + encoder `269 PPR` + đo `VM`). Đây là hồ sơ ngữ cảnh dự án để agent/chat mới tiếp tục mà không cần đọc toàn bộ lịch sử.

**Nguyên tắc:** trạng thái *đã bàn giao* chỉ áp dụng trong phạm vi đã kiểm tra; CI PASS không thay thế phép đo trên MCU và encoder có xung không chứng minh đã đo được điện áp/dòng điện. Khi có kết quả mới, cập nhật hồ sơ này và giữ nguyên các log gốc.

## Tích hợp toàn diện `InvDyn + VMComp + MPROF_GYRO_Z_SCALE` & Nghiệm thu `SEARCH` trên Map thật (`130 g`, 23/12/2026)

- **Phạm vi tích hợp (`#if defined(USE_MPROF_CONTROLLER)` — `[env:mode_menu_mprof]`):** nối bộ điều khiển động lực học dùng chung (`MProfDrive_StepPPS` với sync khối lượng `120 g / 130 g`, EMA `a_ref`/`alpha_ref` FF, và `MPROF_GYRO_Z_SCALE = 1.0145f` một điểm tại ranh giới đọc IMU) vào toàn bộ `MazeRun` (`STRAIGHT`, `ARC`, `SMOOTH_PATH`, `PIVOT`, `ALIGN`) và `Mode 7` (`Double Wall`, `Front Align`, `TurnArc`, `DiagStraight`, `EncoderOneBox` + `FastPivot 180°` vòng kín, `MotorLoadTest v16/v17/v18`). Bản `mode_menu_96m` giữ nguyên tương thích cũ.
- **Kết quả thực nghiệm `Double Wall` 5 ô trên map thật (`130 g`, `Front Align` + `FastPivot 180°`):**
  - **✅ NGHIỆM THU `SEARCH` (`0.45 m/s`, `1130 PPS`, 6 rounds = 12 legs, [20261223_141505](logs/spp_runs/mode%207%20-%20ir%20test%20-%20double%20wall/multi_box_forward/5_cells_6x/20261223_141505_902000_COM4.csv)):** `Kp=1100, Ki=0, Kd=15, Kg=4.5, Cap=300` → **`e_rms = 0.058`** (giảm gần `2×` so với `0.096` trước tích hợp), `e_max = 0.201`, chỉ `10%` mẫu `|e| > 0.10`, `pwm_pk = 487`, `sat = 0`, `gz_pk = 67.1°/s`, hoàn thành **12/12 legs**.
  - **`FAST` (`1.00 m/s`, `2517 PPS`, 6 rounds = 12 legs, [20261223_141716](logs/spp_runs/mode%207%20-%20ir%20test%20-%20double%20wall/multi_box_forward/5_cells_6x/20261223_141716_099000_COM4.csv)):** hoàn thành **12/12 legs** (`e_rms = 0.093, e_max = 0.327, pwm_pk = 792, sat = 0`), nhưng `Kg=6.5` / `Kp=1500` hơi gắt (`gz_pk = 164.4°/s`, `u_pk = 560`). **Đã tinh chỉnh:** `Kp=950, Ki=0, Kd=18, Kg=3.8, Cap=420` (chờ chạy xác nhận).
  - **`SPEED` (`1.50–1.59 m/s`, `3775–4000 PPS`, 4 lượt × 3 rounds = 24 legs, [142300](logs/spp_runs/mode%207%20-%20ir%20test%20-%20double%20wall/multi_box_forward/5_cells_3x/20261223_142300_794000_COM4.csv)..[142452](logs/spp_runs/mode%207%20-%20ir%20test%20-%20double%20wall/multi_box_forward/5_cells_3x/20261223_142452_133000_COM4.csv)):** hoàn thành **4/4 lượt** (`sp_pk = 3794..4022 PPS`, hết hẳn `PIVOT_ENCODER`), `Front Align` giảm từ `40–57 s` xuống `11.5–12.6 s`. Tuy nhiên `Kg=7.0` / `Kp=1600` gây limit-cycle `u: -750 ↔ +750` và chạm `pwm_pk = 1000` (`1–2` mẫu/lượt). **Đã tinh chỉnh:** `Kp=850, Ki=0, Kd=16, Kg=3.2, Cap=520` (chờ chạy xác nhận).

## Khối lượng robot qua Classic SPP (`feature/spp-robot-mass`)

- [Cách chọn 120 g hoặc 130 g](docs/classic_spp/README.md) trong Terminal. Mặc định 120 g khi reset. InvDyn điều chỉnh phần quán tính của tải trong `kA_long` cho MTEST v16–v18. Chưa hiệu chỉnh yaw hoặc thay đổi MazeRun.
- Build PlatformIO `mode_menu_96m` và `mode_menu_mprof` đạt. [Kiểm thử dashboard](tests/regression/spp_mass_test.py) và [kiểm thử InvDyn trên máy tính](tests/regression/inverse_dynamics_native_test.py) đạt. Ở 2 m/s², mức 130 g tăng bù khoảng 0,103 V mỗi bánh. Chưa kiểm tra SPP trên MCU hay đo chuyển động với hai pin. Cần đối chiếu log tăng tốc và giảm tốc trên cùng mặt sàn.

## Tầng 5+ — Chained Motion (`v18`), Compact SPP Dump (`2.57×`), `SS90` Square & Xác thực 3 Profile (23/12/2026 — `phys-modeling`)

- **Tối ưu xả log (`src/motor_load_test.c`, `tools/vm_1khz_debug.py`):** thêm định dạng compact CSV `D,<t>,<pl>,<pr>,...` (`~50 B/dòng` vs `~125 B/dòng`), tốc độ tăng từ `~89 dòng/s` lên **`~226–229 dòng/s` (`2.57×`)**; giữ tương thích ngược `MTEST,DATA,...`.
- **Chống lắc & lưu hệ số vào profile (`src/inverse_dynamics_ctrl.c`, `src/motion_profile_ctrl.c`, `include/motion_profiles.h`):**
  - Hạ mượt gain quay sau phân tích dao động `±1.5°` ở `CH_SQ_SEARCH`: `kp_yaw_straight = 5.50`, `kp_lat = 14.0`, `kp_yaw_pivot = 7.50`, `kp_pos_pivot = 5.00`, `kp_w = 0.25`, `ki_w = 1.40`; giữ `kp_pos = 9.00`, `settle_entry_dist_m = 0.010 m`, `kp_v = 2.80`, `ki_v = 14.0`.
  - Lưu trực tiếp toàn bộ 9 hệ số điều khiển đã xác thực vào từng preset `SEARCH`, `FAST`, `SPEED` trong [motion_profiles.h](include/motion_profiles.h).
- **Trạng thái xác minh thực nghiệm (`VM = 7.35–7.42 V`, `results/chain_v18_20261223/`, `results/ss90_square_20261223/`, `results/profile_verify_20261223/`):**
  - **`2-Box` trim:** `TR_2BOX_FWD` **`362.73 mm`** (`+2.73 mm`, giảm từ `+5.11 mm`, `yaw = +0.33°`); `TR_2BOX_REV` `-366.31 mm` (`yaw = +0.05°`).
  - **U-Turn 4 đoạn (3/3 `DONE`):** `SEARCH` **`3113 ms`** (`+9.3 mm`, `peakPWM = 456`); `FAST` **`2584 ms`** (`+4.9 mm`, `peakPWM = 541`); `SPEED` **`2505 ms`** (`+3.1 mm`, `peakPWM = 616`).
  - **Hình vuông cua mượt `SS90` cạnh `0.30 m` (`3/3 DONE`, [summary.json](results/ss90_30cm_20261223/summary.json), `cell_mm=60, r_min=65, entry=15, exit=20`):**
    - `SEARCH` (`v=0.45, v_turn=0.35`): **`DONE` `3557 ms`** (`8/8`, chu vi `1181.71 mm` = **`295 mm`/cạnh**, `peakPWM = 521`).
    - `FAST` (`v=0.70, v_turn=0.39`): **`DONE` `3180 ms`** (`8/8`, chu vi `1179.52 mm` = **`295 mm`/cạnh**, `peakPWM = 602`).
    - `SPEED` (`v=0.90, v_turn=0.42`): **`DONE` `2973 ms`** (`8/8`, chu vi `1178.93 mm` = **`295 mm`/cạnh**, `peakPWM = 671`). *(Độ lặp lại **`0.24%`** dù `VM` tụt `7.30 → 7.18 V`.)*
  - **Đánh giá lặp lại `SS90_30CM` `v1` (`15/15 DONE`, [summary.json](results/ss90_repeat5_20261223/summary.json)) → sau sửa `v2` (`MProf_ChainStraight`/`MProf_ChainArc`, 9 đoạn đóng cạnh, giữ PI integrator + góc `k×90°`, log `0.1°/LSB`, `14` lượt tại `results/ss90_repeat5_v2_20261223/`):**
    - Đã triệt tiêu khựng `PWM=(0,0)` giữa cạnh (`20–40` → `0–2` mẫu) và dừng chết trước góc cua thứ 4.
    - `gyro @ 270°` err giảm mạnh: `SEARCH -6.87° → -1.6°`, `FAST -15.60° → -1.7°`, `SPEED -15.77° → -2.3°`; `gyro @ 360°` ổn định **`358.3° ± 0.4°`**, `|xy_gyro|` (odometry theo góc gyro): `SEARCH 3.0 mm` (3/4 sạch, `R4` trượt `51.7 mm`), `FAST 3.0 mm` (5/5), `SPEED 11.4 mm` (4/4).
    - **Còn tồn đọng (để bước tiếp theo xác thực):** sai lệch `encoder` vs `gyro` **`-10°..-14°` trên 1 vòng `360°`**, trượt bánh phải khi đề-pa `SPEED st0` (`d_enc = +8.7°` vs `d_gyro = -3.5°`), và chưa đo đất ngoài/căn tường IR.
  - **Hiệu chuẩn tay `1440°` không trượt (23/12/2026, [continuous_data.csv](logs/spp_runs/Mode%207%20-%20All%20Sensors%20Test%20-%2020261223_044136_438000_COM4/continuous_data.csv), `8 × 180°`: `4 CW + 4 CCW`, dừng giữ `≥ 2.2 s` mỗi mốc):**
    - **MPU6050 Z-gyro đọc thiếu đều `−1.42%`:** `|Δyaw_gyro| = 177.44° ± 0.79°` mỗi `180.0°` thật (CW: `-177.28°, -178.18°, -177.46°, -178.74°`; CCW: `+177.50°, +177.09°, +176.06°, +177.17°`; khép kín `0°→-720°→0°` dư `-4.45°`).
    - **Hệ số bù áp dụng (`include/motion_profiles.h`):** `MPROF_GYRO_Z_SCALE = 180.0 / 177.44 = 1.0145f` (`+1.45%`), gắn cho `v17` (`yaw0_rad = 0.0f`), `v18`, và `mode_menu_mprof` (`mprof_maze_adapter.c`). Không sửa `mpu6050.c` hay `MazeRun` mặc định (`enc-269`).
    - **Quan sát encoder (chờ đo thước xác nhận):** `Δcnt = 611 ± 4.7 counts / 180°` (`3.394 counts/độ`). Nếu giữ `MM_PER_COUNT = 0.397079` (`D = 34 mm`), tương đương `B_eff = 77.29 ± 0.59 mm` (lệch `-8.0%` so với `84.0 mm`); cần đo thước `B_meas` và `D_meas` trước khi cập nhật firmware.
  - **Hình vuông cua mượt `SS90` rộng `~40 cm`/cạnh (trước đó, [summary.json](results/ss90_square_20261223/summary.json)):** `CH_SS90_SQ_SEARCH` `DONE` `4495 ms`; `CH_SS90_SQ_FAST` `DONE` `3631 ms`.
  - **Native C (`PASS`) & Build (`SUCCESS`):** `vm_comp_native_test`, `inverse_dynamics_native_test`, `motion_profile_native_test`, `mode_menu_96m`, `genericSTM32F411CE`.

## Tầng 5 — Outer Closed-Loop Motion Profiler & Kanayama Controller (`v17`, 23/12/2026 — `phys-modeling`)

- **Phạm vi & mã nguồn (pure-C, SI, opt-in):**
  - [motion_profile_ctrl.h](include/motion_profile_ctrl.h) / [motion_profile_ctrl.c](src/motion_profile_ctrl.c): chuyển thể kiến trúc Type6 (`SetIdeal_*`, `path_follow_class`, `motion_post_control`) kèm 4 nâng cấp: đường bao giảm tốc liên tục + khóa `SETTLE` vị trí/góc (thay bậc thềm `0.15 m/s`), khóa chống trôi dọc khi Pivot, cua mềm Slalom raised-cosine `C¹` tự giới hạn vòng tròn ma sát (`a_long ≤ 3.2`, `a_lat ≤ 2.7 m/s²`), bám 2D Kanayama, và cổng `MProf_SetWallCorrection()` cho Tầng 6 IR.
  - [inverse_dynamics_ctrl.h](include/inverse_dynamics_ctrl.h) / [inverse_dynamics_ctrl.c](src/inverse_dynamics_ctrl.c): thêm `kS_yaw_rolling_v = 0.220 V` trộn mượt theo `tanh²(|v_ref|/0.12)` để khử độ gắt bán kính `~5%` khi vừa tiến vừa cua.
  - [motor_load_test.c](src/motor_load_test.c): thêm `MTEST_MODE_HR_MPROF = 17U` (`v17`) hỗ trợ Straight (`wheel=0`), Pivot (`wheel=1`), Slalom Arc (`wheel=2`).
- **Trạng thái xác minh tách bạch (23/12/2026):**
  - *Native C Unit & 2-DOF Simulation (`-std=c11 -Wall -Wextra -Werror`, `PASS`):* [motion_profile_native_test.py](tests/regression/motion_profile_native_test.py), [inverse_dynamics_native_test.py](tests/regression/inverse_dynamics_native_test.py), [vm_comp_native_test.py](tests/regression/vm_comp_native_test.py).
  - *PlatformIO Build & Flash (`PASS`):* `mode_menu_96m` (`96,776 B` RAM `73.8%` / `189,488 B` Flash `72.3%`) và `genericSTM32F411CE` (`7,436 B` RAM / `51,264 B` Flash) đều **SUCCESS**; đã nạp `mode_menu_96m` qua ST-Link (`** Verified OK **`).
  - *Thực nghiệm sàn thật `1 kHz` (`10/10 DONE`, [summary.json](results/mprof_closedloop_1khz_20261223/summary.json), `VM = 7.48 → 7.36 V`):*
    - **`1-Box ±180 mm`:** FWD `643 ms` (`+180.67 mm`, err **`+0.67 mm`**, `yaw = +0.26°`); REV `721 ms` (`-182.85 mm`, `yaw = +0.77°`).
    - **`2-Box ±360 mm` (`0.75 m/s`):** FWD `922 ms` (`+365.11 mm`, `yaw = +0.19°`); REV `928 ms` (`-364.92 mm`, `yaw = -0.92°`).
    - **`Pivot ±90°`:** CCW `621 ms` (`+89.07°`, `-0.93°`, trôi `-0.20 mm`); CW **`456 ms`** (`-89.83°`, **`+0.17°`**, trôi `-0.79 mm`).
    - **`Pivot ±180°`:** CCW **`622 ms`** (`+180.20°`, **`+0.20°`**, trôi `-0.20 mm`); CW **`584 ms`** (`-179.77°`, **`+0.23°`**, trôi `-0.60 mm`) — nhanh hơn `enc-269` (`795–838 ms`) ~`27%` (`~215 ms`).
    - **`Slalom ±90°` (`R_min = 90 mm`, `0.45 m/s`):** CCW `1096 ms` (`+88.84°`, err `-1.16°`, `s_err = +1.44 mm`); CW `1096 ms` (`-89.24°`, err `+0.76°`, `s_err = -4.91 mm`).
  - *Còn tồn đọng:* `2-Box` hơi lố `~5 mm` (`1.4%`), chưa gắn vào `Mode 2..5` / `IR Wall Centering` (Tầng 6).

## Inverse Dynamics Feedforward + PI + `vm_comp` (opt-in, 23/12/2026 — `phys-modeling`)

- **Mã nguồn pure-C độc lập (opt-in, chưa gắn vào `Mode 2..5`):**
  - [vm_comp.h](include/vm_comp.h) / [vm_comp.c](src/vm_comp.c): EMA `α = 0.05` kiểu Type6, kiểm tra dải `5.0..9.5 V` + tuổi mẫu `50 ms`, fallback `nominal_v = 7.40 V`, `VMComp_VoltageToPwm()`, `VMComp_ScalePermille()`, `VMComp_AvailableFeedbackV()`.
  - [inverse_dynamics_ctrl.h](include/inverse_dynamics_ctrl.h) / [inverse_dynamics_ctrl.c](src/inverse_dynamics_ctrl.c): hệ SI (`m, s, rad, V`), quy ước dấu đã xác thực (`+v` tiến, `+ω` CCW → `u_r = u_long + u_yaw, u_l = u_long - u_yaw`), làm mượt `tanh`, tham số khởi tạo từ Phase 1.1 (`kV = 0.03509`), Phase 2 ràng buộc (`kS_long = 0.24 V`, `kA_long = 0.01204` đã gộp `η_app`), Phase 2.2 IMU yaw (`kS_yaw = 0.459 V`, `kA_yaw = 0.01857`); PI dọc & quay có anti-windup headroom, mixer **ưu tiên quyền quay yaw**, xuất PWM duy nhất qua `VMComp_VoltageToPwm()`.
- **Trạng thái xác minh tách bạch (23/12/2026):**
  - *Native C Unit Test (`-std=c11 -Wall -Wextra -Werror`, `PASS`):* [vm_comp_native_test.py](tests/regression/vm_comp_native_test.py) và [inverse_dynamics_native_test.py](tests/regression/inverse_dynamics_native_test.py) (zero/chatter, forward, bù sụt áp `VM 7.4→6.72 V`, dấu CCW/CW, bão hòa ưu tiên yaw + anti-windup, guard `NaN`).
  - *PlatformIO Build (`PASS`):* `mode_menu_96m` và `genericSTM32F411CE` (`7,436 B` RAM / `51,264 B` Flash) đều **SUCCESS** (compile sạch `src/vm_comp.o` và `src/inverse_dynamics_ctrl.o`).
  - *Chốt mốc thực nghiệm sàn thật (`26/26 DONE`, 23/12/2026 — [INVDYN_MILESTONE_20261223.md](docs/modeling/INVDYN_MILESTONE_20261223.md)):*
    - *Đợt 1 A/B (`v16`, [summary.json](results/invdyn_test_1khz_20261223/summary.json)):* `FF-only` đạt `85–86%` quãng đường (`233/270 mm`) & `95–97%` góc (`+227°/-208°` vs `±216°`); thêm `PI+VM` giảm `yaw` thẳng `-9.24° → -1.23°` (`FWD`), `+0.26°` (`REV`), `v_RMSE` giảm `43–46%`.
    - *Đợt 2 tinh chỉnh & tốc độ cao (`kS_long=0.30, kp_v=3.0, ki_v=16.0, kp_w=0.35, ki_w=2.00`, [summary.json](results/invdyn_test_hs_20261223/summary.json)):* `0.45 m/s` đạt **`(258.9, 258.9) mm`** (`yaw = -1.05° / -0.20°`, `v_RMSE = 25.9 / 29.1 mm/s`); `0.90 m/s` (`5.0 m/s²`, `peakPWM = 826`) giữ `yaw = -2.63°`; xoay **`540 / 720 °/s`** lệch cuối chỉ `+0.26°..+3.19°`.
    - *Đợt 3 cung tròn Phase 2.3 (`R = 100..140 mm`, [summary.json](results/invdyn_curved_1khz_20261223/summary.json)):* đối xứng CCW/CW `0.3–0.7 mm`, bán kính sát `~95%` (hơi gắt do `kS_yaw` đo từ xoay tại chỗ); xác định giới hạn an toàn **`a_long ≤ 3.0–3.5 m/s²`**, **`a_lat ≤ 2.5–2.8 m/s²`**.
    - *Còn tồn đọng:* chưa gắn vào `Mode 2..5` / vòng ngoài Position–Heading, chưa giảm `kS_yaw` theo `|v|`, `yaw_cd` kẹp `±320°`.

## Phase 2.2 — Nhận dạng động lực học quay (`I_z`, `τ_res`, `SHORT_BRAKE`) (23/12/2026 — `phys-modeling`)

- **Công cụ:** [yaw_sysid_1khz.py](tools/yaw_sysid_1khz.py) (12 bài xoay tại chỗ CCW/CW `300..600‰`, `Coast` & `SHORT_BRAKE`, không cần nạp lại firmware) và [fit_yaw_sysid_phase2_2.py](tools/fit_yaw_sysid_phase2_2.py).
- **Kết quả thực nghiệm (`12/12 DONE`, `99.9%` `1 ms`, `VM = 7.38 → 7.05 V`, [report.md](results/yaw_sysid_1khz_20261223/report.md), [yaw_fit_report.json](results/yaw_sysid_1khz_20261223/yaw_fit_report.json)):**
  - **Đối chiếu IMU vs Encoder (`|yaw| < 310°`):** tỷ số trung bình **`0.999`** (`400‰: 1.001–1.009`, `500‰: ~0.985`, `600‰: ~0.972` — trượt tăng nhẹ `~2.8%`).
  - **`I_z,eff`:** `2.104e-4 kg·m²` (encoder) / `2.493e-4 kg·m²` (IMU unclipped, RMSE **`2.00°`**); `τ_res = 4.346` (powered) / `5.326 mN·m` (coast). *(Lưu ý: suy từ `Kt/R` không tải nên còn gộp `η_app`.)*
  - **`SHORT_BRAKE` khi quay:** `b_brk = 5.913` vs lý thuyết `b_z = 6.412` (**khớp `92.2%`**, RMSE `7.08°`), dừng ở `400‰` trong **`262–285 ms`** (so với `Coast` chưa dừng sau `700 ms`).
  - **Bất đối xứng tiến/lùi đối xứng:** bánh chạy **tiến** luôn nhanh hơn bánh **lùi** `~12–15%` ở cả CCW lẫn CW (do phân bố tải/điểm tỳ, không phải lệch motor).

## Phase 2 — Thu dữ liệu `1 kHz` có tải trên sàn & xác thực `SHORT_BRAKE` (23/12/2026 — `phys-modeling`)

- **Firmware (`src/motor_load_test.c`):** bổ sung `MTEST_MODE_HR_SHORT_BRAKE = 15U` (`v15`) lưu đệm RAM `1 kHz` và gọi `Motor_KeepAlive()` trong pha phanh để giữ `SHORT_BRAKE` không bị timeout `300 ms`.
- **Công cụ:** [floor_sysid_1khz.py](tools/floor_sysid_1khz.py) (chạy tiến–lùi xen kẽ trong `0.5 m × 0.5 m` kèm khóa tự ngắt quãng đường) và [fit_floor_sysid_phase2.py](tools/fit_floor_sysid_phase2.py) (Output-Error LM thuần NumPy trên góc encoder thô).
- **Trạng thái xác minh tách bạch (23/12/2026):**
  - *Biên dịch & Nạp STM32 (`PASS`):* `mode_menu_96m` (`96,352 B` RAM `73.5%` / `179,248 B` Flash `68.4%`) và `genericSTM32F411CE` (`7,436 B` RAM `5.7%` / `51,264 B` Flash `19.6%`) **SUCCESS**; đã nạp `mode_menu_96m` qua ST-Link (`** Verified OK **`).
  - *Thực nghiệm sàn thật (`13/13 DONE`, [report.md](results/floor_sysid_1khz_20261223/report.md), [summary.json](results/floor_sysid_1khz_20261223/summary.json), [floor_fit_report.json](results/floor_sysid_1khz_20261223/floor_fit_report.json)):*
    - **`J_eq` có tải (ĐÍNH CHÍNH vs cân thực `119 g`):** `L = 3.261e-5 kg·m²` (`8.14×`, suy ngược `198.0 g`), `R = 3.404e-5 kg·m²` (`8.38×`, suy ngược `207.5 g`). So với `J_eff` lý thuyết ở `m = 120 g` (`2.134e-5 / 2.140e-5`), lệch **`+65% / +73%`** khối lượng (`η_app = 65.4% / 62.9%` — tổn hao truyền động tổng hợp chưa tách riêng).
    - **`kS / kA` có tải:** chưa chốt Feedforward cuối do cộng tuyến xung ngắn; fit ràng buộc `kV = 0.03509` cho `kA = 0.01182 / 0.01226`, `kS = 0.2598 / 0.2236 V` (khối lượng suy ngược vẫn `194.4 / 202.5 g`).
    - **`SHORT_BRAKE` vs `Hi-Z Coast` (`350‰`, *sau cắt điện*):** FWD `560 ms` / `160.2 mm` → `265 ms` / `61.3 mm`; REV `593 ms` / `162.6 mm` → `279 ms` / `53.2 mm` (`-53%` thời gian, `-67%` quãng đường phanh).
    - **Sụt áp `VM` thực đo:** `-73 mV` (`250‰`) → `-123 mV` (`350‰`) → `-308..327 mV` (`600‰`) → `-511..517 mV` (`800‰`) → **`-748 mV` (`1000‰`, `7.47 → 6.72 V`)**.
    - **Trượt bánh hở vòng:** ở `800‰ / 1000‰` chiều **tiến**, bánh phải mất bám mạnh (`peak 3383 / 4964 PPS`, `yaw = -49.16° / -68.21°`), còn chiều **lùi** bám tốt hơn (`+3.57° / +12.88°`).
  - *Bước tiếp theo:* tích hợp bù điện áp pin `VM` thời gian thực (`d = (V_ff + V_PID)/V_M` hoặc `pwm * V_nom/V_M`) vào vòng điều khiển firmware.

## Đo điện áp `VM` qua cầu phân áp `PA7` (`10 kΩ / 4.7 kΩ`) & Hiển thị SPP Dashboard (16/12/2026 — `phys-modeling`)

- **Cấu hình phần cứng & `include/pinout.h`:**
  - Đường điều khiển LED phát `IR_LED_L90` đã cắt khỏi `PA7` và nối chung sang `PA11` (`IR_LED_R45`, giữ nguyên nhóm quét `IR_PAIR1`).
  - Cầu phân áp trên `PA7` (`ADC1_IN7`): `VBAT_DIV_R_TOP_OHM = 10000` (`10 kΩ` từ `VM` → `PA7`), `VBAT_DIV_R_BOT_OHM = 4700` (`4.7 kΩ` từ `PA7` → `GND`, giữ nguyên tụ lọc `PA7–GND`), `VBAT_ADC_VREF_MV = 3300` (dải đo tối đa `~10.32 V`).
- **Firmware (`src/ir_sensor.c`, `include/ir_sensor.h`, `src/main_runtime.c`, `src/motor_load_test.c`):**
  - `IR_Init()` đặt `PA7` ở `GPIO_Analog` và cấu hình `ADC1` Injected Channel 1 (`JSQR` = kênh `7`, `84` chu kỳ lấy mẫu trong `SMPR2`).
  - Khi IR đang quét 1 kHz, `IR_CompleteDma()` (`IR_PAIR3_DMA`) đọc `JDR1` và kích `JSWSTART` không chặn cho chu kỳ kế tiếp; khi IR tắt (`IR_IDLE`), `IR_SampleVbat()` đọc từ `main` (`50 Hz` nền và trong `MTEST_Service()`) mà không làm xung đột `DMA2_Stream0`.
  - Lọc EMA nhẹ (`alpha = 0.25`) cho `vbat_raw` và tính `vbat_mv = IR_VbatRawToMv(raw)`.
  - Phát `VM,mv=<mV>,raw=<adc>` ngay lúc bắt tay `?` và định kỳ `2 Hz` (`500 ms`) khi không bận `MTEST`; bổ sung `vbat_mv` vào `MTEST,DATA` và `vbat_mv,vbat_min_mv` vào `MTEST,END`.
- **Host Python & Dashboard (`tools/classic_spp_dashboard.py`, `tools/spp_dual_log.py`):**
  - Thêm nhãn hiển thị `VM` trực tiếp trên thanh trạng thái đầu cửa sổ (luôn hiện ở mọi mode/tab: xanh `>= 7.40 V`, cam `6.80–7.39 V`, đỏ `< 6.80 V` hoặc `OFF`, reset về `VM: -- V` khi ngắt kết nối), không làm rác Terminal log.
  - Bổ sung `vbat_mv` vào `MTEST_KEYS` của `spp_dual_log.py` (tương thích ngược log cũ) và hiển thị `VM / min VM` trong tóm tắt kết quả Motor Test.
- **Trạng thái xác minh tách bạch (16/12/2026):**
  - *Biên dịch PlatformIO (`PASS`):* `genericSTM32F411CE` (`5.7%` RAM `7,436 B` / `19.5%` Flash `51,248 B`) và `mode_menu_96m` (`47.9%` RAM `62,744 B` / `67.8%` Flash `177,744 B`) đều **SUCCESS**.
  - *Regression Native C & Python (`PASS`):* `ir_sensor_native_test.py` (kiểm tra `PA7` Analog, `JSQR`, `IR_VbatRawToMv(3333) ≈ 8400 mV`, `IR_SampleVbat()` lúc idle và `IR_CompleteDma()` lúc quét IR), `ir_filter_native_test.py`, `ir_wall_signal_native_test.py`, `mode_menu_native_test.py`, `spp_dual_log_test.py`, `classic_spp_protocol_test.py` (`10/10`), `py_compile` và Tkinter smoke test `Dashboard` (`VM` badge + `MTEST` summary) đều **PASS**.
  - *Nghiệm thu trên STM32 thật (`ĐẠT phần VM & IR L90/R45`, 16/12/2026):* đã nạp `mode_menu_96m` (`** Verified OK **`), đối chiếu `VM` trên Classic SPP Dashboard với đồng hồ vạn năng khớp (`8.00 V` đồng hồ vs `8.007 V` app, lệch `7 mV` / `< 0.09%`), xác nhận các nút điều khiển hoạt động bình thường và đã nghiệm thu `L90 + R45` phát/thu qua chân chung `PA11` ([log Mode 7 All Sensors](logs/spp_runs/Mode%207%20-%20All%20Sensors%20Test%20-%2020261216_221447_935000_COM5/continuous_data.csv)). *Còn chờ:* hiệu chuẩn lại IR Mode 1 nếu dòng phát `L90/R45` thay đổi sau khi nối chung `PA11`.

- **Motor Physics Model v1.0 — Nghiệm thu & Đóng gói Release (`17/12/2026` — `phys-modeling`):**
  - *Sửa lỗi ma sát tĩnh (`STICK/SLIP`):* Thay điều kiện `and` cũ trong `tools/motor_physics_model_v1.py` bằng máy trạng thái `STICK/SLIP` theo tổng mô-men (`tau_em - tau_ext` vs `tau_static`); dải `30–100‰` ở `7.72 V` từ đứng yên giữ đúng `0 PPS`, `125‰` (`0.965 V`) khởi động khớp `BRK_125`.
  - *Interface tải ngoài (`external_load_torque_Nm`) & Inverse Model:* Bổ sung vào `MotorPhysicsModelV1.step()` và `MotorParams.feedforward_voltage()` (kiểm chứng synthetic PASS cho tải cản/trợ lực/biến thiên/tách stick đứng yên; đánh dấu **chưa xác thực thực nghiệm trên sàn**).
  - *Chuẩn hóa nguồn tham số & Driver Audit:* Mọi tham số đọc từ nguồn duy nhất [motor_parameters.json](results/motor_system_identification_phase1_1/motor_parameters.json) (tách riêng `tau_c_powered_Nm`, `tau_c_coast_Nm`, `tau_static_equivalent_Nm`, `MEASURED/IDENTIFIED/DERIVED/ASSUMED/NOT_IDENTIFIED`); `TB6612DriverModel` đối khớp `src/motor.c` (slew `20/30`, guard khởi động `1 ms`, `30 ms` đảo chiều kể cả qua `0` hoặc `stop_hiz`, `short_brake` lý tưởng chưa validation + guard `2 ms`).
  - *Tài liệu & Validation 94 file (`104` lượt):* Xuất [MODEL_SPEC.md](docs/modeling/MODEL_SPEC.md), [evidence_index.md](docs/modeling/evidence_index.md), [validation_all_94_files.csv](results/motor_system_identification_phase1_1/validation_all_94_files.csv) (`Dataset_A` `0.647%`, `Slew_Sweep` `0.729%`, `Coast_Multi` `1.030%`, `Breakaway` `88.3%`), cập nhật [README.md](README.md) và đóng gói [Motor_Physics_Model_v1.0.zip](results/Motor_Physics_Model_v1.0.zip).

## Nhận dạng mô hình vật lý động cơ Phase 1 & Phase 1.1 (`17/12/2026` — `phys-modeling`)

- **Phase 1.1 — Giải quyết mâu thuẫn `c` vs `q` & Ma sát tốc độ thấp (`results/motor_system_identification_phase1_1/report.md`):**
  - *TASK 1:* Chứng minh `c = 0` ở Phase 1 là do cộng tuyến trên step đơn biên độ (`corr(a, c) = 0.902`), còn khi dùng `c = q` trên cùng Hi-Z Coast, sai số encoder trên `SR_5`, `T3`, `T4` giảm **3.5× – 19×**.
  - *TASK 2 (`results/vm_friction_1khz_20261217/`):* Thu mới ở `1 kHz` qua `COM4` gồm 16 bài cầu thang `10..400‰` (L/R, `+/-`, tăng/giảm), 60 lượt step-từ-đứng-yên (`50..150‰`, 3 lần lặp), và 8 bài Coast-down đa tốc độ (`250..850‰` về `0`).
  - *Đặc tính ma sát (không tải):* Breakaway tin cậy `125‰` (`0.965 V`), ngưỡng chuyển tiếp `75–100‰` (`0.58–0.77 V`), min running `~0.58–0.77 V`, mô hình phù hợp nhất là **Static–Coulomb–Viscous**.
  - *Tái nhận dạng đa biên độ (`c` tự do):* `L: a=678.45, b=23.808, c=158.67, p=1.320, q=151.50` (`kS=0.2339 V, kV=0.03509, kA=0.001474`); `R: a=668.96, b=23.473, c=137.16, p=1.301, q=156.75` (`kS=0.2050 V, kV=0.03509, kA=0.001495`). Kiểm chứng độc lập đạt `NRMSE = 0.53% – 1.04%` trên `T2`, `SR_*`, `STAIR_MID_DESC`, `T3` và `T4` (`8.9–16.9 cnt` trên `T4`).
  - *Công cụ mới:* `MTEST_MODE_HR_STAIR = 14` trong `src/motor_load_test.c` và `tools/motor_system_id_phase1_1.py`.

- **Audit firmware & dữ liệu (`results/motor_system_identification_20261217/data_audit.md`):**
  - Toàn bộ `10` file CSV (`8400` mẫu `1 kHz` từ `vm_1khz_debug_20261216/` và `vm_slew_sweep_20261216/`) không mất/trùng mẫu, `dt = 1 ms` chuẩn xác.
  - Phát hiện quan trọng: `pps_l/r` có bộ lọc EMA `alpha = 0.10` (`tau ≈ 9.5 ms`), còn `cnt_l/r` là xung thô không lọc; `Motor_Stop()` là Hi-Z thực sự (`IN1=IN2=LOW, CCR=ARR+1`); khi đang chạy PWM ở chế độ Drive/Short-Brake; `T3` có `30 ms` Hi-Z dead-time khi đảo chiều.
- **Công cụ nhận dạng & Unit Test (`tools/motor_system_identification.py`, `tests/regression/motor_system_id_test.py`):**
  - Nhận dạng Coast (`p, q`) và Powered (`a, b, c`) bằng Output-Error trên vị trí góc tích lũy $\theta(t)$ (Integral LS + Levenberg-Marquardt).
  - **Mô hình `M3` (Hybrid Powered/Coast Coulomb–Viscous, quy đổi trục bánh `269 PPR`, bánh nhấc khỏi sàn):**
    - Motor Trái (`L`): `a = 660.74`, `b = 23.829`, `p = 1.300`, `q = 156.02`, `Ke = 0.03410 V·s/rad`, `J_w = 4.230e-6 kg·m²`, `τ_m = 42.0 ms`.
    - Motor Phải (`R`): `a = 659.51`, `b = 23.782`, `p = 1.296`, `q = 156.40`, `Ke = 0.03410 V·s/rad`, `J_w = 4.237e-6 kg·m²`, `τ_m = 42.0 ms` (sai khác Trái/Phải `< 0.3%`).
    - Điện cảm $L$ không thể nhận dạng ở `1 kHz` không cảm biến dòng; hằng số Feedforward không tải: `kV = 0.03606 V·s/rad`, `kA = 0.001513 V·s²/rad`, `kS ≈ 0..0.224 V`.
- **Trạng thái xác minh tách bạch (17/12/2026):**
  - *Unit Test tổng hợp (`PASS`):* `motor_system_id_test.py` khôi phục tham số từ dữ liệu lượng tử hóa `269 PPR` với sai số `< 0.05%`.
  - *Validation trên dữ liệu thực nghiệm (`PASS`):* `NRMSE = 0.518% (L) / 0.497% (R)` trên `T2`, **`0.51% – 0.94%`** trên toàn bộ 6 mức `Slew Sweep` độc lập (`SR_1000..SR_5`), `1.12%` trên đảo chiều `T3`, `1.51% – 1.96%` trên 4Q PID `T4`. Báo cáo đầy đủ và 15 biểu đồ tại [results/motor_system_identification_20261217/report.md](results/motor_system_identification_20261217/report.md).

## Debug biến thiên `VM` ở tần số `1 kHz` (`1 ms/mẫu`) khi chạy động cơ (17/12/2026 — `phys-modeling`)

- **Firmware (`include/ir_sensor.h`, `src/ir_sensor.c`, `src/motor_load_test.c`):**
  - Bổ sung `IR_GetVbatInstantMv()` (giá trị `VM` tức thời chưa qua EMA) và 4 mode `MTEST` tốc độ cao `1 kHz` lưu đệm RAM (`hr_buf[1200]`, xả qua `BT_TrySendData()` sau khi dừng motor, đảm bảo `MTEST,END` chỉ xóa `done_pending` khi được queue TX chấp nhận).
  - Tự động khôi phục `Motor_SetSlewRates(20U, 30U)` trong `MTEST_Init()` và `FinishISR()`.
- **Tool Python & Biểu đồ (`tools/vm_1khz_debug.py`):** thu thập `1200/1200` mẫu (`1199` bước `1 ms` chuẩn xác) qua SPP `COM4` (bánh nhấc khỏi sàn) và xuất 2 biểu đồ tại [results/vm_1khz_debug_20261216/](results/vm_1khz_debug_20261216/):
  - `T1_INSTANT_STEP_COAST` (`0 → 1000‰` tức thì): `VM` `7.881 V → min 7.473 V` (`Δ = -408 mV` tại `t = 11 ms`), hồi `7.831 V` lúc steady, bật về `7.877 V` khi nhả Hi-Z (`600 ms`).
  - `T2_SLEW20_STEP_COAST` (`0 → 1000‰`, `slew = 20‰/ms`): `VM` `7.887 V → min 7.576 V` (`Δ = -311 mV` tại `t = 53 ms`, giảm `97 mV` sụt áp đỉnh so với `T1`).
  - `T3_INSTANT_REVERSAL` (`+700‰ → -700‰`): ghi nhận rõ khoảng chết Hi-Z `30 ms` (`500..530 ms`) và cú sụt áp cộng pha Back-EMF xuống `7.526 V` (`Δ = -353 mV` tại `t = 542 ms`).
  - `T4_PID_TRANSITION` (`2500 → 6500 → 2500 → -2500 PPS`): `VM` sụt `7.622 V` khi tăng tốc và vọt nhẹ lên `7.907 V` (`+28 mV` so với tĩnh) lúc phanh 4Q `6500 → 2500 PPS`.

## Đồng bộ 269 PPR & Tune Pivot / TurnArc trên 1500 RPM (14/12/2026 — `enc-269`)

- **Đồng bộ encoder & động cơ (`include/pinout.h`, `include/encoder_onebox_core.h`, `tools/spp_dual_log.py`):**
  - Cập nhật `ENCODER_PPR = 269` (`ONEBOX_TARGET_L = 453` xung/180 mm, `0.397079 mm/xung`).
  - Nhận dạng thực tế có tải trên sàn: `ks = 86.0‰`, `kv = 0.1640 ‰/PPS`, `Kp = 4600`, `Ki = 35000`, `Kd = 35`.
- **Điều khiển 2 tầng & Chống trôi cuối motion (`src/encoder_onebox.c`, `src/encoder_onebox_core.c`, `src/turn_arc.c`, `src/turn_arc_core.c`):**
  - Bật **phanh chủ động 4 góc phần tư** trong `OneBoxSpeedPid_StepFFCap` (cho phép mô-men phanh ngược tới `-75% max_pwm` khi vượt `reference + 50 PPS`).
  - Thêm **`Motion_SyncSymmetric`** (đẩy–kéo đối xứng 2 bánh khi Pivot), đường bao phanh `145 * sqrt(remaining) - 0.65 * Kd * gz`, và **giữ Position + Heading đóng vòng** ở cuối cả Pivot (`pivot_settling`) và TurnArc (`TA_BRAKE`) thay vì thả trôi Hi-Z.
  - Mở rộng frame `p...;` (40 chữ số) trong `src/main_runtime.c` để RAM-tune được `ks, kv` qua SPP.
  - Mặc định chốt trên nhánh: **Pivot `5500 PPS`** (`accel = 48000`, `angle_kp = 28.0`, `angle_kd = 2.45`, `sync_kp = 9.5`), **TurnArc `SS90F = 550 mm/s`** (`max_w = 476.7`, `alpha = 6200`, `entry = 8`, `exit = 8`, `akp = 10.5`, `gkp = 0.95`, `hkp = 14.0`).
- **Trạng thái xác minh tách bạch (14/12/2026):**
  - *Biên dịch PlatformIO (`PASS`):* `mode_menu_96m` (`47.9%` RAM `62,720 B` / `67.5%` Flash `176,872 B`) **SUCCESS**.
  - *Regression Native C (`PASS`):* `encoder_onebox_native_test.py`, `drive_base_native_test.py`, `turn_arc_native_test.py`, `mode_menu_native_test.py` đều **PASS**.
  - *Nghiệm thu trên STM32 + sàn thật (`results/motion_pivot_turnarc_20261214/`):*
    - Leo thang đạt trần ổn định **TurnArc `SS90F` tới `650 mm/s`** (`6/6 DONE`, `723 ms`, `dist <= 221.5 mm`; `750 mm/s` chạm ngưỡng trượt lốp); chọn **`550 mm/s`** làm mặc định.
    - Tối ưu thời gian/sai số xác lập ([mintime_report.json](results/motion_pivot_turnarc_20261214/mintime_v6/mintime_report.json), [tuned_speed_profiles.md](results/motion_pivot_turnarc_20261214/tuned_speed_profiles.md)): **Pivot 90° (`5500 PPS`)** `5/6 DONE` (`611–658 ms`, `|err| <= 0.43°`); **Pivot 180° (`5500 PPS`)** `4/6 DONE` (`795–838 ms`, `+0.06°..+0.27°`, 1 `TOLERANCE`, 1 `ENCODER`); **TurnArc `SS90F @ 550 mm/s`** `5/5` lượt nhận được đều `DONE` (`610–809 ms`, `-0.03°..+1.14°`, `194–225 mm`).
    - *Chưa test:* chạy mê cung khép kín với tường thật (`Mode 2..5` + IR).

## Tối giản Export/Import ASCII Map — Phương án C (`MAP1` + `w...;`, 10/12/2026 — `giomuadongbac`)

- **Phạm vi & quyết định kiến trúc:** Chuyển sang Phương án C (tối giản về `MAP1` + `w...;`), khôi phục `src/` và `include/` về đúng hành vi `6f74f97` (`git diff 6f74f97 -- src/ include/` rỗng), bỏ hoàn toàn `MAPK*`, `x...;`, `???`/`?`, `Restore State...` và luồng tự động `z+w`.
  - **Firmware (`src/maze_run.c`):** Khôi phục hoàn toàn về `6f74f97`; thu hồi `1,612 B` RAM tĩnh (`61,816 B` → `60,204 B`) và `1,112 B` Flash (`169,036 B` → `167,924 B`) trên `mode_menu_96m`. Không bổ sung giao thức firmware mới.
  - **Host Protocol (`tools/classic_spp_protocol.py`):** Rút gọn từ `1,361` xuống `984` dòng (`-377` dòng ròng). `MazeWriteSession` chỉ còn 1 luồng ghi thống nhất (`IDLE -> WAIT_ACK -> WAIT_READBACK -> VERIFIED/FAILED`) dùng chung cho sửa tường thủ công và `Import & Flash...`; giữ kiểm tra Base CRC, Frame CRC, `MAZE,FLASH=OK`, `MAZE,EDIT=OK`, `MAZE,VALUES` (`flash=1`, `known_cells=N*N` với import hoàn chỉnh), `MAP1` CRC + từng ô tường, timeout, disconnect và `STALE_MAP`. `parse_ascii_maze()` từ chối rõ `???`/`?` (ASCII V3).
  - **UI & An toàn (`tools/classic_spp_dashboard.py`):** Chỉ giữ `Export Map...` và `Import & Flash...`. Nếu `Size`, `Goal` hoặc `End Mode` trong file khác cấu hình STM32, yêu cầu người dùng bấm **Apply** thủ công (cảnh báo rõ nếu đổi `Size` sẽ xóa map). Cho phép **Mode 6 (`Reset Map`)** gửi `b"G"` để phục hồi khỏi `verify_failed=True` không deadlock, trong khi Mode `2..5` vẫn bị khóa Start và **Emergency Stop `b"P"`** luôn hoạt động.
  - **Giới hạn đã xác nhận:** Phương án C không bảo toàn cạnh `unknown` khi export/import (`MAP1` chỉ mang `walls & 15`) và không ghép cấu hình `z...;` + tường `w...;` thành giao dịch nguyên tử.
- **Trạng thái xác minh tách bạch (10/12/2026):**
  - *Biên dịch PlatformIO (`PASS`):* `genericSTM32F411CE` (`5.7%` RAM `7,428 B` / `19.2%` Flash `50,280 B`) và `mode_menu_96m` (`45.9%` RAM `60,204 B` / `64.1%` Flash `167,924 B`) đều **SUCCESS**.
  - *Regression Python & Native C (`PASS`):* `py_compile` (6 file), `maze_spp_test.py`, `classic_spp_protocol_test.py` (`10/10`), `classic_spp_rate_pipeline_test.py` (`13/13`), `spp_dual_log_test.py`, `spp_handshake_test.py`, `calibration_hub_spp_test.py`, `flash_map_protocol_test.py`, `flash_record_native_test.py`, `maze_path_native_test.py`, `mode_menu_native_test.py` đều **PASS (`EXIT=0`)**.
  - *Nghiệm thu trên STM32 thật (`CHƯA THỰC HIỆN`):* chưa nạp firmware lên STM32F411CE và chưa test Export/Import trên sa bàn thật.

## Backup/Restore đầy đủ MazeGrid (V2/V3) & Acceptance Review V3 (10/12/2026 — `giomuadongbac`)

- **Firmware STM32 (`src/maze_run.c`, giữ nguyên `src/maze_core.c` và các module PID/Motion/TurnArc/Diagonal/Planner):**
  - **MAP V2 Export (`MAPKCFG/MAPKROW/MAPKEND`):** `queue_map()` / `map_service()` vẫn phát `MAP1` (`MAPCFG/MAPROW/MAPEND`, `fmt=1`) tương thích ngược hoàn toàn, sau đó phát tiếp `MAPKCFG,w=...,fmt=2,gx1=...,gy1=...,gx2=...,gy2=...,end_mode=...,solved=...,runs=...,len=...,crc=...,map1=...,src=...` + `MAPKROW` + `MAPKEND` chứa `known[y][x]` và CRC32 toàn bộ `MZP1`.
  - **Atomic Restore (`x<HEX_MZP1><CRC10>;`):** Dùng ký tự lệnh `'x'` chưa có xung đột (`BT_RX=256B`, `restore_frame[1066B]`, timeout khung 3000 ms). `apply_map_restore()` kiểm tra mode Maze + motor khóa + `Control_IsRunning()`, giải mã hex & kiểm tra CRC32, xác thực biên ngoài + đối xứng `walls/known` qua `Maze_DeserializePersist(&candidate, ...)`, **luôn tính lại `solved_flag`** qua `Maze_IsOptimalConverged(&candidate)`, gọi `save_map(&candidate, resources)` **đúng 1 lần** (append-only 1 KiB slot, ghi `REC_COMMIT` cuối cùng), và chỉ gán `grid = candidate; px = py = dir = 0;` sau khi `FLASH_OK`.
- **Host Python & UI (`tools/classic_spp_protocol.py`, `tools/classic_spp_dashboard.py`):**
  - **TASK 01/03 (Strict Read-back & Failure Handling):** `MazeWriteSession` bắt buộc nhận gói `MAZE,VALUES` mới sau ACK với `flash=1` và `known_cells` khớp kỳ vọng; `cfg_already_flashed` bật ngay khi nhận `MAZE,FLASH=OK` ở bước `z...;`; chạy BFS trên `target_goal` thực tế; `begin_restore` chờ `MAPK PASS` để xác minh cả `walls`, `known`, `Goal`, `end_mode`, `known_cells`, `flash=1`.
  - **TASK 02 (Global Transaction Guard):** Chặn lệnh Start/đổi mode/test qua `Dashboard.send_menu`, `quick_select_mode`, `send_test_control` và `SPPReader.tx_guard` khi đang ghi/xác minh hoặc sau `verify_failed`, luôn cho phép **Emergency Stop `b"P"`**, và `reset_map()` không xóa `verify_failed`.
  - **TASK 06 (ASCII V3):** Hỗ trợ `???` (ngang) và `?` (dọc) cho `unknown`, tương thích ngược file cũ, tách **Import Complete...** (cấm `???`/`?`) và **Restore State...** (gửi `x...;` nguyên tử bảo toàn `unknown`), vẽ cạnh `unknown` bằng nét đứt trên canvas.
- **Trạng thái xác minh tách bạch (10/12/2026):**
  - *Biên dịch PlatformIO (`PASS`):* `genericSTM32F411CE` (`5.7%` RAM `7,428 B` / `19.2%` Flash `50,280 B`) và `mode_menu_96m` (`47.2%` RAM `61,816 B` / `64.5%` Flash `169,036 B`) đều **SUCCESS**.
  - *Regression Python & Native C (`PASS`):* `py_compile` (5 tool), `maze_spp_test.py`, `maze_restore_native_test.py` (Python ↔ C `MZP1` round-trip `2..16`, `solved_flag` recompute, mô phỏng mất nguồn Flash slot), `classic_spp_protocol_test.py` (`10/10`), `classic_spp_rate_pipeline_test.py` (`13/13`), `spp_dual_log_test.py`, `spp_handshake_test.py`, `calibration_hub_spp_test.py`, `flash_map_protocol_test.py`, `flash_record_native_test.py`, `maze_path_native_test.py` đều **PASS (`EXIT=0`)**.
  - *Lỗi legacy có sẵn từ baseline `6f74f97` (không phải regression mới):* `maze_solver_native_test.py` (`visited && known==15`), `maze_arc_native_test.py` (`try_smooth_path()`), `maze_local_native_test.py` (thiếu stub linker MinGW).
  - *Nghiệm thu trên STM32 thật (`CHƯA THỰC HIỆN`):* chưa nạp firmware mới lên STM32F411CE và chưa test Export/Import/Restore trên phần cứng thật.

## Export Map & Import hoàn chỉnh ASCII qua Classic SPP — Acceptance Review V2 (09/12/2026 — `giomuadongbac`)

- **Phạm vi triển khai host Python (`tools/classic_spp_protocol.py`, `tools/classic_spp_dashboard.py`, `tests/regression/maze_spp_test.py`, `docs/mode_menu/README.md`) — chưa sửa firmware C (`src/maze_run.c`, `src/maze_core.c`):**
  - **TASK 01 (Tính toàn vẹn bản đồ — ranh giới `MAP1` vs `known`):** Xác nhận `MAPCFG/MAPROW/MAPEND` (`fmt=1`) chỉ truyền nibble tường `walls & 15`, không chứa bit `known`. `export_ascii_maze` gắn cờ `complete=0` + `WARNING=MAP1_OMITS_UNKNOWN` khi `known_cells < N*N` hoặc `WARNING=UNSYNCED_MAP` khi chưa đồng bộ; UI cảnh báo rõ trước khi export map đang dò dở. `_maze_import_map` quy ước rõ là **Import bản đồ hoàn chỉnh** (đánh dấu toàn bộ `2N(N-1)` cạnh nội bộ là `known`). Backup/Restore giữ nguyên `unknown` còn chờ duyệt phương án mở rộng firmware (`MAP2`/`MZP1` hoặc lệnh 4 trạng thái).
  - **TASK 02 (Cấu hình Goal & End Mode):** `MazeWriteSession` đồng bộ `size`, `goal_rect` và `end_mode` qua lệnh `z...;` (nếu khác cấu hình STM32 hiện tại) trước khi gửi `w...;`, không bỏ qua metadata âm thầm và cảnh báo rõ giao dịch 2 bước Flash không nguyên tử.
  - **TASK 03 & TASK 05 (Xác minh đọc lại & An toàn UI):** Tính trước `compute_map1_crc()`, phân biệt ACK (`MAZE,EDIT,status=OK` → `WAIT_READBACK`) với **Read-back Verified** (`MAP PASS` + `MAZE,VALUES`: khớp `CRC`, từng ô tường, `size`, `goal`, `end_mode`, `flash=1`, `known_cells`). Chặn `Start / Confirm`, đổi mode và sửa nháp khi đang ghi/xác minh hoặc sau lỗi (`timeout`, `STALE_MAP`, `FLASH_SAVE`, ngắt kết nối); kiểm tra `maze_armed in (2..6)` trước khi cho sửa/lưu/import.
  - **TASK 04 (Kiểm tra ASCII):** Hỗ trợ UTF-8 BOM (`utf-8-sig`) và CRLF; kiểm tra tường biên N/S/E/W, ký tự ô hợp lệ (`' '`, `S` chỉ ở `(0,0)`, `G` tạo hình chữ nhật không chỉ tại `(0,0)`, `.`), `end_mode in (0,1,2)`, nhất quán `# goal=` vs lưới `G`, và BFS từ `(0,0)` tới Goal (cảnh báo trước Flash nếu không có đường).
- **Trạng thái xác minh tách bạch (09/12/2026):**
  - *Host Python & Mock SPP Regression (`PASS`):* `py_compile` (`classic_spp_protocol.py`, `classic_spp_dashboard.py`, `spp_dual_log.py`, `classic_spp_rate_pipeline.py`, `classic_spp_rate_protocol.py`) + 9 test `maze_spp_test.py` (gồm randomized round-trip `2×2..16×16`, giải mã/CRC ternary `decode_wall_edits`, BFS, mock SPP ACK/NACK/timeout/disconnect/CRC mismatch/non-atomic fail, guard UI), `classic_spp_protocol_test.py` (`10/10`), `classic_spp_rate_pipeline_test.py` (`13/13`), `spp_dual_log_test.py`, `spp_handshake_test.py`, `calibration_hub_spp_test.py`, `flash_map_protocol_test.py`, `flash_record_native_test.py`, `maze_path_native_test.py` đều **PASS (`EXIT=0`)**.
  - *Native C ngoài phạm vi (`FAIL có sẵn`, không sửa file C):* `maze_solver_native_test.py` (`visited` assert cũ), `maze_arc_native_test.py` (`try_smooth_path()`), `maze_local_native_test.py` (thiếu stub linker MinGW).
  - *Nghiệm thu trên STM32 thật (`CHƯA THỰC HIỆN`):* chưa test Export/Import & Flash, kiểm tra `known_cells`, Goal/End Mode và reset đọc lại trên phần cứng STM32F411CE.

## Run Slow — tùy chọn đo lại tường từng ô (05/12/2026)

- Nhánh `codex/spp-maze-wall-editor` bật nối ô và cua mềm theo điều kiện hiện có trong Run Slow mặc định, kể cả khi map đã có cạnh xác minh. Chọn **Run Slow: Đo lại tường từng ô** trong Maze viewer để bật `RECHECK` cho lượt Start qua app. PA0 và cử chỉ dùng chế độ mặc định. Log `MAZE,START` lưu cờ `recheck`.
- Build `mode_menu_96m` thành công. ST-Link báo `Verified OK` và reset STM32 sau khi nạp. Chưa nghiệm thu Run Slow trên sa bàn.

## Sửa tường qua Classic SPP (05/12/2026)

- Nhánh `codex/spp-maze-wall-editor` thêm bản nháp tường trong Maze viewer và hộp xác nhận ghi Flash. STM32 kiểm tra CRC và trạng thái dừng, cập nhật cả hai phía của cạnh, ghi bản đồ rồi gửi lại snapshot. [Cách dùng](docs/mode_menu/README.md#sửa-tường-trong-maze-viewer).
- Build `mode_menu_96m` thành công. ST-Link báo `Verified OK` và reset STM32. Bỏ qua kiểm thử theo yêu cầu.

## Run Maze — giới hạn 3 cung và 3 ô chéo (05/12/2026)

- Run Maze đếm mọi cung cua 90° đã hoàn thành, kể cả cung có mốc IR. Sau ba cung, luồng cardinal hãm về tâm ô trước khi rẽ tiếp và dùng Align/Pivot nếu phù hợp. Đoạn thẳng chạy liền qua nhiều ô vẫn giữ bộ đếm.
- Ngưỡng nhận lại vách bên giảm 20% phần chênh giữa ngưỡng ON và OFF. Quan sát vách trước khi cập nhật map dùng sàn `OPEN + 100 ADC` thay cho `OPEN + 120 ADC`. Trường hợp hai mắt trước bất đồng vẫn chờ quan sát lại.
- Speedrun giới hạn tổng quãng thẳng chéo còn 3 ô (~764 mm). Hồi quy tuyến bậc thang 16 cạnh ra ở cạnh thứ 8, sau đó đoạn còn lại tới đích. Mỗi đoạn chéo trong phép thử dài 749 mm. [Bài test planner](tests/regression/maze_path_native_test.py) · [Bài test giới hạn cung](tests/regression/maze_arc_native_test.py)

## Speedrun — giới hạn 4 ô chéo (05/12/2026)

- Mode 5 giới hạn tổng quãng thẳng chéo trong một quỹ đạo nối cung ở `4 × 180 × √2 ≈ 1.018 mm`, kể cả hai đoạn nối qua `DD90`. Planner chọn điểm thoát hợp lệ về tâm ô theo hướng lưới. Các đoạn và cung vẫn qua kiểm tra khoảng hở.
- Hồi quy kiểm tra hai hướng đối xứng. Tuyến bậc thang 16 cạnh tách tại tâm ô sau 10 cạnh và đoạn còn lại vẫn tới đích. Tuyến mẫu 6×6 có đoạn chéo 1.013 mm nên giữ được một quỹ đạo. Build `mode_menu_96m`, shadow và B0–B3 PASS. Nghiệm thu trên sa bàn còn chờ. [Hồi quy planner](tests/regression/maze_path_native_test.py) · [Luồng DIAG](docs/mode_menu/DIAGONAL_RECOVERY.md#production-run-maze-integration)

## Run Maze — dùng chung DIAG Schema 5 (05/12/2026)

- Firmware `mode_menu_96m`: dùng chung controller M2 cho mọi diagonal straight trong `step_smooth_path` (planner hiện chỉ kích hoạt ở Mode 5), ngưỡng 60/48 ADC, Recovery 100%, Avoidance 65%, ramp và corridor guard như Mode 7. B0–B3/shadow giữ logic Maze riêng. Không ép giới hạn benchmark 4000 PPS lên production.
- Không đổi TurnArc, planner, map clearance, Flash hoặc guard dừng. Bổ sung log resume/corridor. Chưa nghiệm thu hardware; 2/9 DONE ở 7000 PPS trong Mode 7.

## Mode 7 DIAG — tích hợp Schema 5 vào firmware mặc định (05/12/2026)

- `mode_menu_96m` bật `DIAG_TEST_RECOVERY=1` riêng cho Mode 7 DIAG; không bật `DIAG_BENCH_METHOD` hoặc sửa `src/maze_run.c`. Các profile benchmark vẫn giữ nguyên chức năng.
- Dùng Cortex-M4F softfp và khởi tạo FPU như benchmark; đây là thay đổi cấp build toàn firmware, cần kiểm tra timing thực tế.
- Giữ nguyên controller 60/48 ADC, Recovery scale 100%, Avoidance 65%, ramp 0.5 mm/s/tick, SD45/DS45 chain, safety/Flash và log Schema 5. Khôi phục module DIAG, test và workflow benchmark bị thiếu tại head fdc82ac; không khôi phục log hoặc file ngoài phạm vi.
- 09:16–09:18: 2/9 DONE, 5/9 tới đích; chưa nghiệm thu chạy maze tốc độ cao. Không áp dụng đề xuất tuning tiếp theo.

## Standalone Run Maze bằng PA0 / encoder / L90 (05/12/2026)

- Boot vẫn nạp map MZP1 và calibration từ Flash, motor khóa. Khi main menu chưa có lựa chọn, nhấn/thả PA0 (debounce 30 ms) vào Run Slow. Xoay một bánh bất kỳ: mỗi ±300 xung chọn mode vòng tròn Run Slow → Run Faster → A* Run → Speedrun; giữ số xung dư, lấy bánh có độ dịch chuyển tuyệt đối lớn hơn. LED báo cụm tương ứng 1/2/3/4 nháy mỗi 1000 ms, mỗi nháy sáng 50 ms, hai lần bắt đầu cách 100 ms.
- PA0 lần hai chốt mode ngay trên cạnh nhấn đã debounce 30 ms; nhả nút chỉ tái arm nút, không hủy mode. LED sáng liên tục khi chờ L90, OLED `CONFIRMED: L90`; nếu calibration/start guard từ chối, LED nháy 5 Hz và OLED hiện lý do (ví dụ `NEED_IR_CALIB`, `NEED_FA_CALIB`, `MPU_OR_NOT_STILL`). Mode đã xác nhận vẫn được giữ nếu start guard từ chối, phải thực hiện lại gesture L90; nhấn PA0 lần nữa để hủy chốt. Hotfix `f4a271c`, regression `e90982a` [CI](https://github.com/HoangAnh301194/Micromouse-EC-PTIT/actions/runs/47467396703) native PASS, chưa thử trên xe thật. L90 phải có mẫu clear trước, sau đó vượt `open_l90 + 200` trên ít nhất 3 scan mới trong tối thiểu 30 ms. Countdown 2 s; LED tăng nhịp mỗi 500 ms (half-period 250/125/83/50 ms). Rút tay trước khi hết countdown. Các guard MPU/IR, motor lock, tốc độ bánh và PA0 Stop giữ nguyên. Nhấn PA0 khi chờ tay để quay lại chọn mode. Sau DONE/STOP trở về chọn mode, không tự chạy lại.
- App SPP vẫn dùng N/K để tiếp quản menu, G chạy với countdown cũ 3 s. Không dựa vào suy đoán trạng thái kết nối Bluetooth; PA0 ở menu boot trống ưu tiên luồng local, N/K chuyển lại menu SPP. G/z bị từ chối trong lúc local đang chọn/chờ; P hủy chờ hoặc dừng lượt chạy.
- Run Slow giữ map cũ, reset visited của lượt chạy. Nếu map đã có cạnh nội bộ được quan sát, bật `slow_recheck`: dừng tại tâm từng ô đi qua, tắt cua nối / lookahead nối ô trong lần tái khám phá. Chỉ 5 scan ổn định ở tâm ô cho phép ghi đè cạnh đã biết (cả Wall→Open và Open→Wall), `Maze_SetEdge` đồng bộ hai cell và xóa solved flag, Flood-Fill tính lại đường. Biên ngoài luôn là tường. Map cập nhật lưu Flash khi COMPLETE; không tự xóa sector, giữ bản đã lưu nếu chưa hoàn thành. Chế độ nhanh vẫn yêu cầu đường đi đã xác minh. Phạm vi tái quan sát theo tuyến và end_mode hiện tại, không phải quét cưỡng bức mọi ô đã biết.
- Log: `MAZE,LOCAL_SELECT`, `MAZE,LOCAL_WAIT_HAND`, `MAZE,LOCAL_HAND`, `MAZE,COUNTDOWN,trigger=PA0_L90`, `MAZE,RECHECK`, `MAZE,WALL_UPDATE`, `MAZE,FLASH`, `MAZE,RESULT`.
- Code bắt đầu từ `eca648d`, hoàn thiện `d311de3` / `41faf8e`; native regression `tests/regression/maze_local_native_test.py` và workflow `.github/workflows/maze-local.yml`. [CI 47466510199](https://github.com/HoangAnh301194/Micromouse-EC-PTIT/actions/runs/47466510199): native và build `mode_menu_96m` PASS. [CI 47466625800](https://github.com/HoangAnh301194/Micromouse-EC-PTIT/actions/runs/47466625800): native mở rộng PASS (PA0, wrap/remainder, LED, L90, countdown 2 s, stationarity, cập nhật map hai chiều, serialize, solver). Các bài hồi quy legacy TurnArcApproach, FrontAlign và FPU instruction check có lỗi riêng; không xác nhận toàn bộ CI xanh.
- Chưa nạp firmware mới lên xe, chưa nghiệm thu phần cứng: kê bánh kiểm tra menu/LED và PA0 Stop; sau đó đặt đúng ô xuất phát, hướng bắc, mặt trước không có tường, dùng map/calibration đã lưu, thử Run Slow tốc độ thấp trước khi chạy nhanh. Kiểm tra thay đổi một cạnh trên sa bàn và reset để xác nhận map Flash mới.

## Solve Maze — Chẩn đoán quyết định tại tick, ổn định vào cua & làm mượt chuyển chế độ lái (03/12/2026 — `giomuadongbac`)

- **Phạm vi & chuỗi commit tách bạch trên `giomuadongbac` (từ nền `5241d3a`):**
  1. `49dc0c5` (*Ưu tiên 1 — Chẩn đoán tại tick, không đổi điều khiển*):
     - Thêm hàng đợi SPSC lock-free `evq` (`MAZE_EVQ_CAP=32`) từ `TIM11` ISR sang main loop (`drain_events()`), phát `MAZE,ARC_ARM`, `MAZE,ARC_DECISION`, `MAZE,ARC_EXIT`, `MAZE,STEER_SWITCH`, `MAZE,BRAKE_DECISION`, `MAZE,ALIGN_DONE`.
     - Bổ sung metadata `fast_pps`, `arc_safe_pps`, `arc_speed10` trong `MAZE,START`; tách riêng `ev_drops` khỏi `drops` (CSV) trong `MAZE,RESULT`.
     - Thêm ring buffer RAM `trace_buf` (`24` mẫu, chu kỳ `5 ms`) tự dump `MAZE,TRACE` khi `ARC` bị từ chối/hủy; giữ nguyên header 20 Hz `MAZE_CSV` và tương thích sidecar `.events.txt` của `tools/spp_dual_log.py`.
  2. `e7bf5b2` (*Ưu tiên 2 — Ổn định vào cung & handoff*):
     - Trong `try_start_arc()` (`mode==3 || returning`): khi `TAA_START_ARC` kích hoạt sớm trước `93.1 mm` nhưng chỉ vướng `speed > 1.30 * arc_cfg.speed_mm_s` (các guard `gz`, `heading_error`, `fl/fr` đều đạt), ghi `DEFER_SPEED_HIGH` và giữ `arc_armed=1` để chờ xe giảm tốc tới `93.1 mm` thay vì hủy cua ngay.
     - Đồng bộ cập nhật `fast_arc_checked=1` ngay trong vùng `irq_lock()` của `arm_arc()` khi `seg_cells_done == seg_reported_cells`.
     - Bổ sung 4 test native trong `tests/regression/maze_arc_native_test.py` (`84 mm @ 380 mm/s -> 93.1 mm @ 320 mm/s` vs `380 mm/s`, offset `67/88 mm`, và độ trễ main loop `2/5/10 ms`).
  3. `7dcf6af` (*Ưu tiên 3a — Làm mượt chuyển chế độ lái*):
     - Trong `MazeRun_Tick()`, giới hạn slew `±120 PPS / 2 ms` (`steer_slew_ticks=8`) cho `steer_smoothed` mỗi khi chuyển giữa `DW_StepFusion` / `DW_StepHeading` hoặc đổi `wall_mask` giữa chặng thẳng.
  4. `dba8082` (*Ưu tiên 3b — Hãm tiếp cận tường trước ô cuối*):
     - Trong `MazeRun_Tick()`, khi `!expect_arc && fast_end_front && !seg_continue && rem <= ONEBOX_TARGET_L/2`, giới hạn `limit <= 1800.0f PPS` để tránh phanh gấp từ tốc độ cao nếu `l90/r90` chạm `fa_ref` sớm.
- **Trạng thái xác minh tách bạch (03/12/2026):**
  - *Build PlatformIO (`PASS`):* `mode_menu_96m` **SUCCESS** (`57,552 B` RAM `43.9%` / `145,404 B` Flash `55.5%`).
  - *Native C & Python (`PASS` theo phạm vi):*
    - **PASS hoàn toàn (`EXIT=0`):** `turn_arc_native_test.py`, `drive_base_native_test.py`, `maze_spp_test.py`, `spp_dual_log_test.py`.
    - **PASS phần MazeRun (`EXIT=1` ở lỗi có sẵn):** `maze_arc_native_test.py` in `PASS MazeRun 6500-PPS TurnArc sync, smooth decel, fallback and fault guards` (bao gồm các test `DEFER_SPEED_HIGH`, offset `67/88 mm`, lag `2/5/10 ms`), chỉ fail ở `advanced_turns()` (`try_smooth_path()`, có sẵn từ `b315aeb`).
    - **Fail có sẵn ngoài phạm vi sửa (`EXIT=1`):** `turn_arc_approach_native_test.py` (line 126 `TAA_LATE`), `front_align_native_test.py` (line 110 `< 1.8f` do `FA_TOL_DIST=0.035f`), `longitudinal_cal_native_test.py` (`SyntaxError: source code cannot contain null bytes` trong file test).
  - *Chưa nghiệm thu phần cứng / sa bàn:* chưa nạp firmware mới xuống STM32F411CE và chưa chạy so sánh A/B thực tế trên sa bàn qua Classic SPP.

## Solve Maze — Đồng bộ TurnArc trần bánh 6500 PPS, phanh mượt & nối cua (03/12/2026 — `giomuadongbac`)

- **Firmware (`src/maze_run.c`, `include/front_align_core.h`):**
  - Đồng bộ `TurnArc` cho cả **Run Slow (`mode=2`)** và **Run Faster (`mode=3`)** theo cùng trần an toàn bánh ngoài **`MAZE_ARC_WHEEL_SAFE_PPS = 6500.0f`** (cách ngưỡng bão hòa `7500 PPS` `1000 PPS`, giữ nguyên base chạy thẳng `5000 / 7000 PPS`):
    - Khi `mode_mm_s >= 285.0f` (`~3816 PPS`), cả hai mode dùng chung cấu hình cua: `speed = 285.0 mm/s`, `max_w = 265.0 dps`, `alpha = 4000.0 dps²`, `entry = 10.0 mm`, `exit = 4.0 mm`, `angle_kp = 15.0f`; `step_arc()` kẹp đối xứng tham chiếu hai bánh ở `±6500 PPS`.
    - Khi `mode_mm_s < 285.0f`, `arm_arc()` đồng bộ `1:1` theo `mode_mm_s` và tự kẹp `max_w` để bánh ngoài không vượt `6500 PPS`.
  - Bỏ kẹp tốc độ sớm từ đầu ô của `Mode 2` (`arc_armed`) và đoạn thoát cua (`straight_offset_counts && !arc_armed`), dùng phanh `sqrtf` ngay trước mốc `93.1 mm` giống `Mode 3`.
  - Sửa giật ga `entry_rem` trên đoạn nhiều ô `Mode 3` bằng `fast_end_turn` + `fast_arc_checked` và cho phép `try_start_arc` fallback tại `93.1 mm` ngay cả khi `TAA_Step` đang `TAA_RUNNING` do thiếu tường bên.
  - `include/front_align_core.h`: giữ cấu hình nới điều kiện thoát (`FA_SETTLE_TICKS = 15U`, `FA_TOL_DIST = 0.035f`, rút `ALIGN` xuống `~221–224 ms` trong log `163010`/`163104`).
- **Trạng thái xác minh tách bạch (03/12/2026):**
  - *Biên dịch & Nạp STM32 (`PASS`):* `genericSTM32F411CE` (`7,428 B` RAM / `50,280 B` Flash) và `mode_menu_96m` (`55,864 B` RAM / `141,684 B` Flash) **SUCCESS**; đã nạp `mode_menu_96m` xuống STM32F411CE qua ST-Link (`Verified OK`, `8.68 s`).
  - *Native C (`PASS` theo phạm vi):* `turn_arc_native_test.py`, `drive_base_native_test.py`, `maze_solver_native_test.py` **PASS**; `maze_arc_native_test.py` đã bổ sung stub & test `6500 PPS` và in `PASS MazeRun 6500-PPS TurnArc sync, smooth decel, fallback and fault guards`, nhưng hàm `advanced_turns()` có sẵn vẫn fail tại `route 0` (`MazePath_Plan` trên `samples=6` từ commit `b315aeb`); `front_align_native_test.py` vẫn fail assert `< 1.8f` do nới `FA_TOL_DIST`.
  - *Chưa nghiệm thu trên sa bàn cho bản nạp mới:* cần chạy lại `Run Slow` và `Run Faster` qua Classic SPP để kiểm chứng `out10`, độ mượt tốc độ, `sp_l/sp_r <= 6500 PPS` và nối cua liên tục trên sàn thật.

## Calibration Hub & Solve Maze — Tinh chỉnh thực nghiệm trên sa bàn 5×5 & 6×6 (03/12/2026 — `giomuadongbac`)

- **Calibration Hub & LC (`src/calibration_hub.c`, `src/lc_manual_fit.c`, `src/longitudinal_cal_core.c`):**
  - Bổ sung dump chi tiết từ Flash trong `CalHub_Report()` (`CALH,IR_FLASH`, `CALH,DW_FLASH`, `CALH,FA_FLASH`, `CALH,MPU_FLASH`, `CALH,LC_VALUES`) và log đẩy tay (`LC_CAL,PROGRESS`, `LC_CAL,HOLD_START`, `LC_CAL,HOLD_RESET`, `LC_CAL,BAD_PUSH`), đồng thời bỏ giới hạn lố `185 mm` khi đẩy tay (`trace` chỉ ghi `0..181 mm`).
  - Hỗ trợ **wall-only LC** (`post=0, lost=3, enter=3`, đặt `x_edge_post_mm=0.0f` để tắt nhận diện cột khi tín hiệu `L0` của cột trụ yếu) và chỉ bật `LC` trong `MazeRun`/`DoubleWall` khi đã có bản ghi `FLASH_OK`. Đã lưu đủ 5 calib vào Flash trên MCU (`ir=1, mpu=1, dw=1, fa=1, lc=1`).
- **Solve Maze `Run Slow` & `Run Faster` (`src/maze_run.c`, `src/maze_path.c`):**
  - Tinh chỉnh `lookahead` (khởi đầu `1600` xung, voting `5` mẫu; khi `L90>=70 || R90>=70` chờ tới `lookahead_rem = seg_cell_end_counts - cur_pos <= 100L`), thêm `imu_stale_ticks < 10`, sửa lỗi cộng đúp `seg_cells_done` bằng cách cập nhật ngay `seg_cell_end_counts`, và giữ `decel` không tụt dưới tốc độ cua khi `arc_armed=1`.
  - Tối ưu `Run Faster` (`mode=3`): bỏ quét IR thừa trong `PREMOVE`, giới hạn tìm `MazePath_Plan` (`changes <= 4`, lưới `10`/`6`) để hết treo 1–1.8s mỗi góc, mở ngưỡng nối cua `ONEBOX_TARGET_L/2`, thêm mốc `93.1 mm` cho `SS90F` (`310 mm/s` đa ô / `250 mm/s` 1 ô đứng yên), rút `BRAKE` (`35 ms`), `PIVOT` (`settle 6 ticks`, min `380 PPS`) và nới `WHEEL_DIVERGENCE` (`800` xung).
- **Trạng thái xác minh tách bạch (03/12/2026):**
  - *Build PlatformIO (`PASS`):* `genericSTM32F411CE` (`5.7%` RAM `7.428 B` / `19.2%` Flash `50.280 B`) và `mode_menu_96m` (`42.6%` RAM `55.856 B` / `53.8%` Flash `140.924 B`) đều **SUCCESS**; đã nạp `mode_menu_96m` xuống STM32F411CE qua ST-Link (`Verified OK`).
  - *Native / Python (`PASS` một phần):* `tests/regression/calibration_hub_native_test.py` và `py_compile tools/classic_spp_dashboard.py` **PASS**; `tests/regression/maze_arc_native_test.py` fail ở bước link trên `mingw64` (thiếu stub `Control_SetTestResources`, `IR_Stop`, `Flash_SaveMapData` trong harness).
  - *Thực nghiệm trên sa bàn (`logs/spp_runs/maze_runs/`):* `Run Slow` đã hoàn thành đủ lượt đi/về (`solved=1`) trên cả sa bàn 5×5 ([20261203_153931_135000_COM5.events.txt](logs/spp_runs/maze_runs/20261203_153931_135000_COM5.events.txt)) và 6×6 ([20261203_155523_461000_COM5.events.txt](logs/spp_runs/maze_runs/20261203_155523_461000_COM5.events.txt)); `Run Faster` đã đạt đích 5×5 ở bản trước ([20261203_153901_941000_COM5.events.txt](logs/spp_runs/maze_runs/20261203_153901_941000_COM5.events.txt)) và bản mới nhất đã nạp nhưng chưa chạy thử lại trên sàn 6×6.

## Solve Maze — Tích hợp đủ tám preset vào tuyến tự động (03/12/2026)

- Run Slow và Run Faster dùng quỹ đạo tám hướng cho các đoạn liên tiếp đủ khoảng hở trên map. Cua 90° đơn dùng `SS90E` ở Mode 2 và `SS90F` ở Mode 3. Bộ lập quỹ đạo có thể ghép `SD45`, `SD135`, `DD90`, `DS45` và `DS135`. `SS180` chuyển sang làn liền kề với tốc độ tham chiếu tính theo mô hình để khớp khoảng cách tim làn 180 mm. Cạnh chưa đo được coi là tường.
- Native mô phỏng đủ tám preset và hai chiều, có map thực thi qua cả Flood-Fill và Dijkstra, kiểm tra tường/trụ, dừng PA0 và cập nhật pose ở ô cuối. 13 script hồi quy, ASan/UBSan và hai profile PlatformIO PASS. Chưa nạp STM32, đo quỹ đạo trên sa bàn hoặc đo thời gian thực thi TIM11. [Log xác minh](results/maze_all_presets_20261203/verification.txt) · [Hướng dẫn](docs/mode_menu/README.md#quỹ-đạo-nhiều-cung-trong-mode-2-và-mode-3).

## Solve Maze — SS90F cho Run Faster (03/12/2026)

- Mode 3 dùng preset `SS90F` (230 mm/s) cho rẽ 90° có mốc L0/R0. Firmware giảm tốc theo tốc độ vào cung mới và ghi tên preset ở đầu và cuối cung. Mode 2 dùng `SS90E` (180 mm/s). Native kiểm tra cả hai chiều và pivot dự phòng dưới ngưỡng Fast PPS. Hai profile firmware build PASS. Chưa chạy bản tích hợp trên STM32. [Log xác minh](results/maze_ss90f_20261203/verification.txt).
- Trước khi bổ sung quỹ đạo tám hướng, sáu preset còn lại chạy trong Mode 7 với mốc vào cung đo riêng. Mô phỏng preset `SS180` ở tốc độ gốc cho độ dịch ngang khoảng 146 mm so với khoảng cách hai tim làn 180 mm. [Thiết lập đường thử Mode 7](docs/mode_menu/README.md#mode-7--motion-turn-theo-cạnh-tường-hoặc-trụ).

## Solve Maze — Run Faster trên map đã xác minh (03/12/2026)

- Mode 3 chạy từ (0,0) hướng Bắc đến đích bằng Dijkstra qua cạnh đã xác minh. Đi liền các ô của hành lang, giảm tốc trước ô cuối và dùng cua mềm `SS90E` khi đủ điều kiện vào cung. Nếu thiếu mốc, xe dùng pivot ở tâm ô. Firmware từ chối Start nếu chưa có đường đã xác minh và giữ nguyên map khi chạy.
- Dashboard Classic SPP có nút Run Faster, dùng cấu hình Fast PPS và lưu các mẫu CSV trong cung. 13 script hồi quy và hai profile PlatformIO PASS. Chưa nạp STM32, đo khoảng phanh hoặc kiểm chứng quỹ đạo trên sa bàn. [Log xác minh](results/maze_run_faster_20261203/verification.txt) · [Hướng dẫn](docs/mode_menu/README.md#mode-3--run-faster-với-cua-mềm).

## Solve Maze — Tích hợp cua mềm SS90E vào Run Slow (03/12/2026)

- Mode 2 gọi `TurnArc` và bộ nhận mốc L0/R0 của Mode 7 cho ô rẽ 90° đã đủ thông tin map. Firmware kiểm tra yaw và chiếu quãng đường encoder lên hai trục mê cung khi ra cung, sau đó nối đoạn thẳng với quãng đường còn lại. Luồng quan sát, Front Align và pivot xử lý các ô chưa đủ dữ liệu, giao điểm thiếu mốc và các lượt quay đầu.
- Commit tích hợp `cc92a1c`. 13 script hồi quy và kiểm tra cú pháp ba công cụ Python đều PASS. PlatformIO build `mode_menu_96m` và `genericSTM32F411CE` đều PASS. Chưa nạp bản tích hợp lên STM32 hoặc đo đường chạy và thời gian thực thi TIM11 trên sa bàn. [Log hồi quy](results/maze_smooth_turn_20261203/native.txt) · [Log build](results/maze_smooth_turn_20261203/build.txt) · [Hướng dẫn và trường log](docs/mode_menu/README.md#solve-maze--mode-2-run-slow-và-mode-6-reset-map-02122026-giomuadongbac).

## Unified Calibration Hub — Mode 1 (02/12/2026)

- Mode 1 is now a submenu: IR WALL/OPEN, MPU Bias, Side Center, Front Center, Post Sweep, Wall Lost Sweep, Wall Enter Sweep, Save LC, Cal Status, Back. All hub options keep motor locked; Mode 7 legacy motion tests remain available.
- Manual LC captures three 180 mm passes per geometry with raw L0/R0; validates coverage, heading, encoder disagreement, signal separation, event class and repeatability; fits separate left/right ADC thresholds and landmark positions; explicit Save LC writes a versioned CRC record bound to IR sequence. Baseline 120 mm wall-enter retained only as fallback, saved fit uses measured crossings. Run Slow and DW consume saved LC, disable stale/invalid LC.
- SPP terminal Calibration panel and per-sweep CSV/events files under calibration/longitudinal. Encoder scale remains 2410 counts/180 mm, boot gyro still recalibrates; front reference should be redone after IR because existing FA record lacks IR sequence.
- [Procedure and limitations](docs/mode_menu/calibration_hub.md). [CI](https://github.com/HoangAnh301194/Micromouse-EC-PTIT/actions/runs/46828254382) at 4dbf05a: native regression and both firmware builds PASS, including synthetic fit and logging tests. No physical capture or MCU Flash write verified.

## Mode 7 Motion Turn — Tiếp cận theo landmark tối đa hai ô

- Test Turn Arc giữ hướng khi tiếp cận và tiếp tục vào cung khi dấu mất tường/trụ L0/R0 hợp lệ. Dùng mốc chuẩn cho `SS90E/F` nguyên bản và mốc đã đo cho các preset khác hoặc thông số đã chỉnh. Có kiểm tra MPU, IR trước, tốc độ ở mốc, thất lạc cửa mở và giới hạn quãng tìm.
- Dashboard Classic SPP lưu dữ liệu motion và quan sát theo timestamp, kèm sự kiện và lý do dừng. So sánh gyro Z với tốc độ quay từ encoder, tốc độ bánh và IR trước để phân tích dấu hiệu chạm. [Hướng dẫn Motion Turn](docs/mode_menu/README.md#mode-7--motion-turn-theo-cạnh-tường-hoặc-trụ)
- Native Turn Arc, Approach, Mode Menu và SPP logging PASS. PlatformIO hai môi trường chính PASS. Chưa nạp hoặc kiểm chứng trên sa bàn. Cần đo điểm nối, khoảng phanh, độ hở và kiểm tra dấu hiệu tiếp xúc theo hai chiều trên đường thử.

## Solve Maze Stage 2 — Run Slow + Reset Map, 5000 PPS (02/12/2026)

- Đã tích hợp `maze_run.c/.h` vào TIM11 / main runtime / menu resources, chạy từng ô 180 mm, default 5000 PPS, cap PWM danh định 900‰ + reserve lái 100‰ cho bánh có PPS tham chiếu cao hơn (pivot giữ 500‰, Front Align giữ 350‰), DW/heading fallback, LC raw L0/R0 (gồm WALL_ENTER từ baseline), Front Align, pivot góc lưới, Flood-Fill ngoài ISR. Countdown 3 s, PA0 / G / hand, guard stale/timeout/stall/yaw/pose, Stop khóa motor. Mode 6 reset map, Flash MZP1 v2 lưu config và PPS; Mode 3–5 chưa triển khai runtime, từ chối G.
- SPP Maze viewer: size/goal động, click chọn goal, End mode, PPS, Apply, Start/Stop, Map CRC, pose; logger `logs/spp_runs/maze_runs/` CSV 20 Hz + events sidecar. Hướng dẫn [Mode Menu](docs/mode_menu/README.md).
- **Native/host:** [CI Solve Maze regression](https://github.com/HoangAnh301194/Micromouse-EC-PTIT/actions/runs/46825417384) tại `761e7e1`: 8 script regression và py_compile PASS. **Build** genericSTM32F411CE SUCCESS, RAM 7,428 B / Flash 50,280 B; mode_menu_96m SUCCESS, RAM 15,876 B / Flash 109,096 B. Không sửa pinout, motor, MPU, I2C.
- **Chưa nghiệm thu vật lý:** chưa nạp MCU, chưa đo TIM11 timing, chưa đo tốc độ/phanh/yaw/center/IR thực tế. Kiểm tra kê bánh, ngắt nguồn VM độc lập, calib IR+FA+MPU; bắt đầu 1 ô ở tốc độ giảm, sau đó 5×5 và tăng lên 5000. Không dùng CI PASS để xác nhận an toàn vận hành. Tiếp theo thu log thật và kiểm chứng Run Slow trước Mode 3–5.

## Solve Maze Stage 1 — Lõi C99 độc lập (02/12/2026)

- Đã bổ sung `include/maze_core.h`, `src/maze_core.c`, `tests/regression/maze_solver_native_test.py`. Flood-Fill optimistic/verified, hội tụ theo khoảng cách ô, Corridor Dijkstra có chi phí pivot/front align, xuất MAP1 và serialize MZP1.
- Native C99 host PASS: mê cung 5×5 (18 bước) và 16×16 (30 bước) đi/về có U-turn; đối xứng tường, từ chối cạnh chưa xác minh, lựa chọn hành lang theo thời gian, persistence và corruption rejection. MazeGrid 1.290 B; workspace Dijkstra 10.240 B riêng.
- Chưa tích hợp MazeRun, TIM11, Mode 2–6, Flash runtime, Dashboard/SPP; chưa chạy PlatformIO hai môi trường hoặc nghiệm thu vật lý. Không thay đổi pinout, motor, MPU, I2C. Không nạp để chạy Solve Maze từ Stage 1.
- Hướng dẫn và kết quả: [Solve Maze Stage 1](docs/mode_menu/solve_maze_stage1.md). Tiếp theo: coordinator với motion primitives và interlock, xác định deadline phanh Mode 3, lưu tham số PPS và xử lý frontier khi chưa hội tụ.

## Tối ưu bộ Preset `Turn Arc` cho Sa bàn `180 mm` (`wall=12 mm`, `width=85 mm`, `63/42 mm`) — 02/12/2026 (`giomuadongbac`)

- **Firmware & UI (`src/turn_arc_core.c`, `tools/classic_spp_dashboard.py`):**
  - Cập nhật `TurnArc_GetPreset` (`angle_kp = 6.5f` thay cho `4.0f` để dứt khoát đuôi giảm tốc `DECEL`) và toàn bộ 8 preset (`SS90E: 180/300/2000/32/5`, `SS90F: 230/380/2400/22/4`, `SS180: 215/175/1100/1/5`, `SD45/DS45: 220/260/1600/20/15`, `SD135/DS135: 210/230/1400/5/10`, `DD90: 200/320/2000/24/5`) theo kích thước ô `180 mm`, tường `12 mm`, thân xe `85 mm` (`axle -> mũi 63 mm`, `axle -> đuôi 42 mm`).
  - Đồng bộ mặc định `ta_vars` trên Dashboard khớp `SS90E` (`180.0 / 300.0 / 2000 / 32.0 / 5.0 / 6.50`).
- **Trạng thái xác minh tách bạch (02/12/2026):**
  - *Native C & Python (`PASS`):* `tests/regression/turn_arc_native_test.py` (8 preset × 2 chiều ±180 wrap) và `py_compile tools/classic_spp_dashboard.py` đều **PASS**.
  - *Biên dịch & Nạp ST-Link (`PASS`):* `genericSTM32F411CE` (`SUCCESS`) và `mode_menu_96m` (`RAM 10.3%` / `13.496 B`, `Flash 36.4%` / `95.508 B`, `Verified OK`). Chưa chạy kiểm chứng lại `SS90E` mới trên sàn.

## Tích hợp Giai đoạn 3 Hiệu chuẩn dọc `L0/R0` vào `Double Wall` — 02/12/2026 (`giomuadongbac`)

- **Firmware (`src/double_wall.c`):**
  - Tích hợp `longitudinal_cal_core` (`LC_GetDefaultConfig`, `LC_Reset`, `LC_Step`) chạy ở 500 Hz trong `DW_Tick()` (`phase == 2U`) trên tín hiệu `ir.raw_adc[IR_WALL_L0]` và `ir.raw_adc[IR_WALL_R0]` (đã trừ nền, không qua EMA để giữ đúng pha cạnh trụ/tường), với `x_enc_mm = avg_d * MOTION_MM_PER_COUNT + 0.5f * lc_cfg.cell_length_mm` (bù offset `+90 mm` do `Double Wall` xuất phát từ tâm ô).
  - Mỗi chặng `arm_leg_run()` đặt lại `LC_Reset(&lc_state)` và mốc `lc_yaw_origin` theo góc mục tiêu chặng (hoạt động đồng nhất cả lượt đi và lượt về `180°`).
  - Khi `LC_Step` xác nhận cạnh hợp lệ (`correction_valid == 1`), `target_counts = (ONEBOX_TARGET_L * cfg.cells) - lroundf(cumulative_corr_mm / MOTION_MM_PER_COUNT)` (giới hạn phần bù tối đa theo số ô) để bù trực tiếp vào quãng đường còn lại trước khi giảm tốc/vào `Front Align` cuối hành lang.
  - Bổ sung cờ `lc_en` (mặc định `1`) trong `DW,VALUES` và sự kiện `DW,LC,round=...,leg=...,cell=...,edge=...,side=...,dx100=...,cum100=...` phát từ `DW_Service()` (ngữ cảnh main loop). Giữ nguyên `src/encoder_onebox.c` thuần encoder và tiếp tục hoãn kết hợp `L45/R45` tới pha giải mê cung.
- **Host & Test (`tools/spp_dual_log.py`, `tests/regression/spp_dual_log_test.py`):**
  - Bổ sung tiền tố `"DW,LC,"` vào `is_menu_navigation_line()` để không trộn vào file `DW_CSV`.
- **Trạng thái xác minh tách bạch (02/12/2026):**
  - *Regression & `py_compile` (PASS trong phạm vi):* `longitudinal_cal_native_test.py` (`1/1`), `longitudinal_cal_lab_test.py` (`3/3`), `spp_dual_log_test.py`, `front_align_native_test.py`, `encoder_onebox_native_test.py` và `py_compile tools/spp_dual_log.py` đều **PASS** (`mode_menu_native_test.py` fail ở `ModeTest_Resources` dòng 270 do thay đổi khác không thuộc phạm vi `double_wall.c`/`longitudinal_cal_core`).
  - *Biên dịch PlatformIO (PASS):* `genericSTM32F411CE` (`7.73 s`, RAM `5.7%` / `7.428 B`, Flash `19.2%` / `50.280 B`) và `mode_menu_96m` (`7.72 s`, RAM `10.3%` / `13.496 B`, Flash `36.4%` / `95.420 B`) đều **SUCCESS**.
  - *Nạp ST-Link (PASS — 04:03 UTC+7):* Đã nạp `mode_menu_96m` (`95.436 B`, `RAM 10.3%`, `Flash 36.4%`) xuống STM32F411CE qua ST-Link (`7.01 s`, `Verified OK`, `Resetting Target`).
  - *Chưa nghiệm thu phần cứng:* Chưa chạy lại `Double Wall` trên sa bàn `180 mm` sau bản nạp bù offset tâm ô `+90 mm`.

## Thống nhất chuẩn 1 cell = `180.0 mm` / `2410 counts` (Phương án A) — 02/12/2026 (`giomuadongbac`)

- **Phạm vi & quyết định:** Theo xác nhận của user (Phương án A, sửa cả firmware và host, giữ nguyên hoãn tích hợp `L45/R45` tới bước giải mê cung):
  - Quy chuẩn `ONEBOX_CELL_MM = 180.0f` và `ONEBOX_TARGET_L = ONEBOX_TARGET_R = 2410L` ($\text{round}(180 / (\pi \times 34 / 1430)) = 2409.79$) trong [`include/encoder_onebox_core.h`](include/encoder_onebox_core.h), khớp `< 0.01%` với động học [`src/motion.c`](src/motion.c) (`MM_PER_PULSE`) và [`include/wall_pid_test_core.h`](include/wall_pid_test_core.h) (`WP_CELL_MM = 180.0f`), đồng thời nằm giữa dữ liệu đẩy tay `25/11` (`2413.9`) và `02/12` (`2404.8`).
  - Cập nhật `MOTION_MM_PER_COUNT = (ONEBOX_CELL_MM / (float)ONEBOX_TARGET_L)` trong [`include/encoder_onebox_core.h`](include/encoder_onebox_core.h), `TURN_ARC_COUNTS_PER_MM = ((float)ONEBOX_TARGET_L / ONEBOX_CELL_MM)` trong [`include/turn_arc_core.h`](include/turn_arc_core.h) (sửa lỗi scale `/ 165.0f` cũ), comment `180 mm` trong [`include/motion.h`](include/motion.h) / [`src/motion.c`](src/motion.c) (giữ nguyên `entry_mm`/`exit_mm` để tune thực nghiệm riêng), và lệnh `'f'`/`'F'` nhánh legacy trong [`src/main_runtime.c`](src/main_runtime.c) lên `180.0f`. Các module dùng `ONEBOX_TARGET_L` (`src/double_wall.c`, `src/encoder_onebox.c`, `src/turn_arc.c`, `src/main_runtime.c`) tự đồng bộ.
  - Đồng bộ host Python (`tools/spp_dual_log.py` với `ONEBOX_CELL_MM = 180.0`, `ONEBOX_CELL_COUNTS = 2410`; `tools/wheel_plot_data.py`; `tools/classic_spp_dashboard.py`; `tools/motion_experiment.py` `CELL_SIZE_MM = 180.0`; `tools/motion_dashboard_tab.py` preset `180/360/540/900 mm`; `tools/motion_test_runner.py` Stage D `180/360 mm`), regression tests (`encoder_onebox_native_test.py`, `front_align_native_test.py`, `motion_analysis_test.py`, `spp_motion_protocol_test.py`) và tài liệu hiện hành (`docs/classic_spp/MOTION_PROTOCOL.md`, `docs/mode_menu/README.md`). Giữ nguyên log lịch sử trong `results/`/`logs/`.
- **Trạng thái xác minh tách bạch (02/12/2026):**
  - *Native C & Python Regression + `py_compile` (14/15 PASS):* `encoder_onebox_native_test.py`, `front_align_native_test.py`, `turn_arc_native_test.py`, `drive_base_native_test.py`, `mode_menu_native_test.py`, `wheel_speed_pid_native_test.py` (2/2), `longitudinal_cal_native_test.py` (1/1), `longitudinal_cal_lab_test.py` (3/3), `wall_pid_4cell_native_test.py`, `motion_analysis_test.py`, `spp_dual_log_test.py`, `spp_motion_protocol_test.py` (3/3), `wheel_plot_data_test.py`, `classic_spp_protocol_test.py` (10/10) và `py_compile` 6 tool đều **PASS**. `tests/regression/double_wall_native_test.py` fail tại assert cũ `s.left==600` do `DW_Default.speed_pps` trong [`src/double_wall_core.c`](src/double_wall_core.c) đã được nâng lên `7000U` từ trước (không liên quan đợt sửa `180 mm`).
  - *Biên dịch PlatformIO (PASS):* `genericSTM32F411CE` (`3.17 s`, RAM `5.7%` / `7.428 B`, Flash `19.2%` / `50.280 B`) và `mode_menu_96m` (`3.76 s`, RAM `10.0%` / `13.152 B`, Flash `33.0%` / `86.604 B`) đều **SUCCESS**.
  - *Nạp ST-Link (PASS — 03:03 UTC+7):* Đã nạp `mode_menu_96m` (`86.604 B`, `RAM 10.0%`, `Flash 33.0%`) xuống STM32F411CE qua ST-Link (`5.97 s`, `Verified OK`, `Resetting Target`).
  - *Chưa nghiệm thu phần cứng:* Chưa chạy kiểm chứng vận hành trên sa bàn `180 mm` với target `2410 counts` và cấu hình sau nạp.

## Dọn Web BLE và chuẩn hóa Classic SPP — 02/12/2026

- Gỡ giao diện trình duyệt, test web, công cụ Python GATT, firmware BLE RX/benchmark riêng và bốn profile BLE khỏi nhánh hiện tại. Các tài liệu BLE cũ bên dưới ghi lại những đợt thử trước đây.
- Dashboard và Mode Menu tiếp tục dùng JDY-33 qua USART2 PA2/PA3. Benchmark SPP giữ 64 ca đo qua PA0 với motor khóa. Firmware benchmark nằm ở `src/classic_spp_rate_diag.c` và trình giải mã CRC16 nằm ở `tools/classic_spp_rate_protocol.py`. [Quy trình benchmark SPP](docs/system_debug/CLASSIC_SPP_REALTIME_RATE_20261028.md).
- Flash Map vẫn dùng UART1 cho lệnh và xác minh. Có thể đọc lại các bản ghi map văn bản bằng `--map-log`. Logger Wall PID và Maze tiếp tục phát qua USART2. [Thu log qua COM SPP](docs/classic_spp/README.md#thu-log-văn-bản-nguyên-gốc) · [Chẩn đoán Flash Map](docs/system_debug/FLASH_MAP_WEB_PIPELINE.md).
- Build local PASS cho hai profile chính và mười profile legacy có trong CI. File `firmware.bin` của hai profile chính giống từng byte với bản trước khi dọn. Các test Python và C native cho SPP, Flash Map, Wall PID, Mode Menu và Turn Arc PASS. Bộ test Turn PID cũ chỉ bỏ qua bốn kiểm tra cần file firmware chẩn đoán đã nghỉ. Lần dọn này chưa nạp hoặc chạy trên robot.

## Package Độc lập Hiệu chuẩn Dọc (Giai đoạn 1 & 2, chưa tích hợp) — 02/12/2026 (`giomuadongbac`)

- **Giai đoạn 1 — Package Python (`tools/longitudinal_cal/`):**
  - Tạo package độc lập gồm `__init__.py`, `__main__.py`, `analyzer.py`, `png_plot.py`, `report.py`, `cli.py` và [tools/longitudinal_cal/README.md](tools/longitudinal_cal/README.md), không chỉnh sửa bất kỳ module firmware hoặc tool SPP nào khác.
  - Mặc định theo sa bàn **`180.0 mm`** (`D = 34 mm`, `PPR = 1430`), hỗ trợ đọc file CSV đơn của `Mode 7 - All Sensors Test` (`--auto-split` tách theo khoảng nghỉ `dt > 0.5 s` hoặc encoder nhảy lùi, `--post-segs` / `--wall-segs`, `--wheel-source avg|left|right`), lọc `yaw` & trượt bánh tương đối từ đầu mỗi đoạn, đặt sàn `T_fall` cao hơn đuôi hai đường cong, xuất `summary.json`, `longitudinal_cal_params.h`, `profile_viewer.html` và `profile_overlay.png`.
- **Giai đoạn 2 — Module thuần C99 (`include/longitudinal_cal_core.h`, `src/longitudinal_cal_core.c`):**
  - Cài đặt độc lập phần cứng 3 tầng: Tầng 1 khử nhiễu nền (`LC_SubtractAmbient`) + `median3` tùy chọn (không EMA); Tầng 2 máy trạng thái trễ L/R độc lập (`LC_STATE_IDLE` / `SEEN_POST` / `SEEN_WALL`); Tầng 3 `Yaw Gating`, `Spatial Window Gating`, bù trễ vận tốc $v \cdot t_{\text{delay}}$, xử lý xung đột 2 bên và chống áp dụng lặp trong cùng ô (`one_correction_per_cell`, `cumulative_corr_mm`), xuất `dx_err_mm` (chưa tích hợp vào `double_wall.c` hay `motion.c`).
  - Đã cập nhật hằng hình học xe thực tế (`LC_CELL_LENGTH_DEFAULT_MM = 180.0f`, `LC_AXLE_TO_TAIL_MM = 42.0f`, `LC_AXLE_TO_FRONT_MM = 63.0f`, `LC_SENSOR_SIDE_AHEAD_MM = 57.0f`, `LC_SENSOR_FRONT_AHEAD_MM = 41.0f`) và giá trị mặc định `LC_GetDefaultConfig` theo lần đo tĩnh `180 mm`.
- **Đo đạc thực tế Giai đoạn 1 trên sa bàn `180 mm` (02/12/2026, motor khóa, `COM5`, [log 023842](logs/spp_runs/Mode%207%20-%20All%20Sensors%20Test%20-%2020261202_023842_660000_COM5/continuous_data.csv)):**
  - Trên 12 lượt đẩy 1 ô chuẩn của `ENC_L`: trung bình **`2404.8 xung` × `π×34/1430` = `179.62 mm` ≈ `180.0 mm`** (~`2410` xung/ô); đồng thời ghi nhận bánh phải (`ENC_R`) bị trượt/hụt nhẹ trong một số lượt đẩy tay (`Seg 2,3,7..12`).
  - Kết quả phân tích cặp sạch `Seg 14,15,16` (`Post Only`) vs `Seg 7,8,9` (`Wall → Open`) tại [results/longitudinal_static_180mm_20261202/](results/longitudinal_static_180mm_20261202/longitudinal_cal_params.h): chốt **`L0/R0`** (`L0`: `T=(72,100,282)`, `X_post=134.67`, `X_wall=133.33`; `R0`: `T=(85,154,395)`, `X_post=133.89`, `X_wall=134.95`; khi đối chiếu `--wheel-source left` để loại trượt bánh phải ở `Seg 7..9`, `R0` đạt `T=(114,167,399)`, `X_post=132.76`, `X_wall=136.07`, `shift=+3.32 mm`); **`L45/R45`** loại (`29.0 / 52.5 ADC` ở trụ đơn). Cộng bù `57 mm` khớp đúng đỉnh trụ `180.5 mm` và mép trước tường `174.9–176.4 mm`.
- **Trạng thái xác minh tách bạch (02/12/2026):**
  - *Python & C99 Native Regression (PASS — mô phỏng + log thật):* `tests/regression/longitudinal_cal_lab_test.py` (3/3 **OK**), `tests/regression/longitudinal_cal_native_test.py` (**1/1 OK**, đã biên dịch `-std=c99 -O2 -Wall -Wextra -Werror` và thực thi thành công `LONGITUDINAL_CAL_NATIVE_PASS` bằng `gcc.exe`) và `py_compile` đều **PASS**.
  - *Biên dịch PlatformIO (PASS):* `mode_menu_96m` (`14.40 s`, RAM `10.0%` / `13.152 B`, Flash `33.0%` / `86.596 B`) và `genericSTM32F411CE` (`14.01 s`, RAM `5.7%` / `7.428 B`, Flash `19.2%` / `50.280 B`) đều **SUCCESS** sau lần sửa cuối.
  - *Chưa nghiệm thu:* chưa nạp lại sau khi cập nhật mặc định `180 mm` trong `longitudinal_cal_core.c` (do module chưa tích hợp runtime), chưa kiểm tra cơ khí bánh phải `ENC_R`, chưa tích hợp Giai đoạn 3 và chưa chạy kiểm chứng động có motor.

## PID Căn Tường Phía Trước (`L90/R90` -> Flash + Tích hợp Cuối Hành Lang Double Wall) — 02/12/2026 (`giomuadongbac`)

- **Quy ước phần cứng xác nhận trên bo:**
  - `IR_WALL_L0 / R0`: cặp cảm biến nhìn hai tường bên hông; `IR_WALL_L90 / R90`: cặp cảm biến hướng phía trước.
  - `gz_dps > 0` (CCW / xoay trái), vi sai tốc độ đặt bánh `left_ref = v - w`, `right_ref = v + w`.
- **Bộ điều khiển lõi & Tốc độ hai chiều (`include/front_align_core.h`, `src/front_align_core.c`, `include/encoder_onebox_core.h`, `src/encoder_onebox_core.c`):**
  - Tính sai số chuẩn hóa độc lập từng kênh `(ADC - ref) / (ADC + ref + 32)` để bù lệch độ nhạy quang học giữa `L90` và `R90`: sai số khoảng cách `err_dist = -0.5 * (err_l + err_r)` và sai số góc lệch tường trước `err_yaw = err_l - err_r`.
  - Vòng ngoài 500 Hz gồm PID khoảng cách (`ki_dist` có anti-windup theo dấu bão hòa) + PD góc kết hợp giảm chấn gyro `-kg * gz_dps`, ưu tiên đánh lái khi bão hòa (`±max_pps`). Sau phân tích log `01:13:10` (`COM5`, thấy dao động limit-cycle `~5–10 Hz` quanh tâm), cập nhật: `FA_Default = {4800, 700, 55, 4500, 50, 4.5, 3200, 700, 1}`, nới + thêm hysteresis vùng xác lập (`FA_TOL_DIST = 0.020f -> EXIT 0.030f`, `FA_TOL_YAW = 0.018f -> EXIT 0.028f`, `FA_TOL_GYRO_DPS = 9.0 -> EXIT 16.0 dps`, `FA_SETTLE_TICKS = 35` = `70 ms`), `FA_ConfigValid` (`kp<=9500, ki<=4000, kd<=500, kg<=30, max_pps<=6000, max_pwm<=850`), `FA_LOSS_TICKS = 150` (300 ms).
  - Bổ sung `OneBoxSpeedPid_StepSignedFFCap` trong `encoder_onebox_core.c` (xả tích phân âm còn dư khi bánh gần đứng yên `measured <= 30 && error > 0` để tránh kẹt ma sát tĩnh), và hàm dùng chung `FA_StepWheelPid` trong `src/front_align_core.c` giảm mượt feedforward vùng tốc độ thấp (`FA_FF_KS = 115.0f` tuyến tính theo `|ref| / FA_FF_KNEE_PPS` dưới `140 PPS`, `FA_FF_KV = 0.095f`, `gains = {1500, 5000, 25}`) để triệt cú hích đổi chiều qua neutral gap `30 ms` của `src/motor.c`.
- **Lưu trữ Flash (`include/flash_storage.h`, `src/flash_storage.c`):**
  - Bổ sung bản ghi `REC_FA = 5U` (`Flash_FACenter`: `l90, r90, wall_on_l90, wall_off_l90, wall_on_r90, wall_off_r90`), API `Flash_SaveFrontCenter` / `Flash_LoadFrontCenter`. Ghi Flash thực hiện trong main context khi đã `IR_Stop(); Control_Stop(); Motor_LockOutputs();`. Ngưỡng phát hiện tường trong `src/front_align.c` dùng `fa_wall_on` (`110..220`, chặn `<= p10*2/3`) và `fa_wall_off` (`max(45, on/2)`) thay cho `1/3 * ref` trước đây (do log nền trống đo được `L90=9..40`, `R90=3..11`).
- **Phần (a) — Mode test & calib độc lập `Front Align` (`include/front_align.h`, `src/front_align.c`, `include/mode_menu.h`, `src/mode_menu.c`, `src/mode_test_resources.c`, `src/control.c`, `src/main_runtime.c`):**
  - Mở rộng menu `System Test -> IR Test` thêm mục `Front Align` (`MODE_MENU_PAGE_FA`) gồm 3 lựa chọn: `Calibrate + Run` (đo 150 mẫu `L90/R90` tại tâm ô, lưu Flash `REC_FA`, đếm ngược 3 s rồi chạy PID), `Run Saved` (nạp `REC_FA` từ Flash và căn lại về tâm ô), và `Back`. `Run Saved` cho phép xuất phát chỉ cần ít nhất 1 cảm biến thấy tường (`mask != 0`), dùng `FA_StepWheelPid`.
  - Thêm lệnh cấu hình `'f'` + 9 trường 6 chữ số + `';'` (`kp_d, ki_d, kd_d, kp_y, kd_y, kg, max_pps, max_pwm, hold`), telemetry `FA_IR`, `FA_CSV`, `FA,CAL_SAMPLE`, `FA,VALUES`, `FA,RESULT`, chống stall sai khi xe đang giữ yên ở vùng chết (`fabsf(ref) >= 120.0f`), và chỉ kích `WALL_LOST` khi **cả hai** kênh `!wall_l90 && !wall_r90` kéo dài 300 ms (reset PID sau 25 tick = 50 ms mất cả hai kênh). Khóa chéo không cho chạy đồng thời với `DW` / `EncoderOneBox`.
- **Phần (b) — Tích hợp cuối mỗi chặng `Double Wall` (`src/double_wall.c`):**
  - `DW_Start` nạp sẵn `Flash_FACenter` (`REC_FA`); `DW_Consume` giữ tương thích ngược 36/42/48 ký tự và thêm trường thứ 9 tùy chọn `dw_front_align` (`0/1`, mặc định bật `1`).
  - Trong `phase == 2U`, khi kết thúc chặng `(dl + dr)/2 >= target_counts` có tường trước (`L90 >= wall_on_l90 && R90 >= wall_on_r90`) hoặc trong nửa ô cuối mà tường trước đã tới ngưỡng gần (`L90 >= l90/2 && R90 >= r90/2`), `Double Wall` chuyển mượt sang `phase = 8U` để `FA_Step` + `FA_StepWheelPid` căn thẳng góc & khoảng cách chuẩn trước khi `DONE` hoặc xoay `Pivot 180°` (`Round-Trip`). Nếu chưa calib Flash hoặc không có tường trước, kết thúc bằng phanh encoder như cũ. Phát thêm `DW,FA_BEGIN`, `DW,FA_END` và `FA_CSV` khi ở `phase == 8U`.
- **Host Tools & Tests (`tools/spp_dual_log.py`, `tools/wheel_plot_data.py`, `tools/classic_spp_dashboard.py`, `tests/regression/`):**
  - Dashboard bổ sung nút chọn nhanh `Front Align (IR)`, panel nhập PID & checkbox `Hold` cho `Front Align`, checkbox `Front Align cuối hành lang` cho `Double Wall`, vạch ngưỡng vàng `on_L90/on_R90` trên biểu đồ bar IR và vẽ đồ thị bánh xe `FA_CSV`; cập nhật default `fa_vars` (`4800, 700, 55, 4500, 50, 4.5, 3200, 700`) và giới hạn nhập khớp firmware. Web BLE (`web/`, `tests/web/`), `include/pinout.h` và `results/` giữ nguyên không thay đổi.
  - `tools/spp_dual_log.py` tách log CSV `Front Align` vào `mode 7 - ir test - front align/{center_calibration,align}/` và bổ sung ghi riêng `FA_CSV` phát ra trong `Double Wall phase 8` vào `mode 7 - ir test - double wall/front_align/` (giữ nguyên file `DW_CSV` sạch).
- **Trạng thái xác minh tách bạch (02/12/2026, sau đợt mượt hóa vùng tâm + hysteresis + soft-knee FF):**
  - *Log thực tế vòng 2 (`01:13–01:16`, `COM5`, trước đợt mượt hóa vùng tâm):* Log `011310` xác nhận pha kéo thô đã nhanh (`250–450 ms`, đỉnh `2481 PPS`) và không còn `WALL_LOST` giả, nhưng quanh setpoint (`<= 0.025`) bị dao động `~5–10 Hz` do `FA_FF_KS = 115` bật cứng từ `1 PPS` kết hợp deadtime đảo chiều `30 ms` và `|gz| <= 5 dps` trong `150 ms`; log `011623` (`Double Wall 2x3`) xác nhận `phase 8` đã tự kích hoạt ở cuối 3 lượt đi (`~385–870 ms/lượt`).
  - *Biên dịch PlatformIO (PASS):* `genericSTM32F411CE` (`2.45 s`, RAM `5.7%` / `7.428 B`, Flash `19.2%` / `50.280 B`) và `mode_menu_96m` (`3.95 s`, RAM `9.9%` / `12.912 B`, Flash `30.2%` / `79.124 B`) đều **SUCCESS**.
  - *Kiểm tra cú pháp & cảnh báo nghiêm ngặt ARM GCC (`-std=c99 -Wall -Wextra -Werror -fsyntax-only`, PASS):* Đạt 0 cảnh báo trên các file C đã sửa (`front_align_core.c`, `front_align.c`, `double_wall.c`, `encoder_onebox_core.c`) cùng hai harness trích xuất `fa.c` và `mm.c`.
  - *Python Regression & `py_compile` (PASS):* `spp_dual_log_test.py` (đã test `DW,FA_BEGIN` + `FA_CSV` -> `double wall/front_align/`), `ir_calibration_spp_test.py`, `platformio_profile_cleanup_test.py`, `motion_analysis_test.py`, `mpu_angle_view_test.py`, `wheel_plot_data_test.py`, `wheel_speed_metrics_test.py`, `classic_spp_protocol_test.py` (`10/10`), `spp_handshake_test.py`, `ir_calibration_live_test.py`, `ir_calibration_report_test.py`, `classic_spp_rate_pipeline_test.py` (`13/13`) đều **PASS** (`git diff --stat -- web/ tests/web/ include/pinout.h results/` rỗng).
  - *Mô phỏng Python có trễ & ma sát tĩnh (PASS, trước khi sửa file):* Kiểm tra 5 tư thế lệch `(25–65 mm, -15°..+18°)` với hysteresis + soft-knee `140 PPS` + `kd=55/50/4.5` đều xác lập mượt trong `340–534 ms` (`0` dao động), trong khi giữ `hard FF` vẫn không xác lập ở các góc lệch.
  - *Nạp ST-Link (PASS):* `pio run -t upload` đã nạp `mode_menu_96m` (`79.124 B`) xuống STM32 (`6.11 s`, `Programming Finished`, `Verified OK`, `Resetting Target`).
  - *Chưa xác minh sau lần nạp mới:* (1) Chưa biên dịch/chạy trực tiếp file nhị phân native của `front_align_native_test.py` và `mode_menu_native_test.py` trên host Windows do thiếu `gcc` trong `PATH`; (2) Chưa đo lại log thực tế trên sa bàn sau bản nạp `79.124 B` (dữ liệu calib `REC_FA` lúc `01:15:37` ở sector Flash riêng vẫn dùng được ngay cho `Run Saved` và `Double Wall`).

## Nút `Calib MPU` qua Classic SPP & Kiểm toán Nghiệm thu Calib — 01/12/2026 (`giomuadongbac`)

- **Firmware (`src/main_runtime.c`):**
  - Bổ sung lệnh SPP `C` (an toàn, chỉ chạy khi `mpu_status == MPU6050_OK`, `Motor_OutputsLocked()`, và không có `EncoderOneBox`, `DW` hoặc `IRC` đang chạy; nếu bận/lỗi trả về `TEST,MPU,CALIB_REJECTED,reason=...`).
  - Gọi `MPU6050_Calibrate(&mpu)` (5 s warm-up + 4.000 mẫu ~4 s ở 1 kHz, tối đa 3 retry) mà không chạm driver đã bàn giao `src/mpu6050.c` hay `src/i2c.c`.
  - Mở rộng `TEST,MPU,READY,START_ON_PC,...` phát kèm chỉ số nghiệm thu: `cal_ms`, `bias_mdps`, `prev_mdps`, `retries`, `blocks`, `max_std_mdps`, `span_mdps`, `mean_span_mdps`.
- **Dashboard & Tool kiểm toán (`tools/classic_spp_dashboard.py`, `tools/mpu_calib_audit.py`):**
  - Thêm nút `Calib MPU` (gửi `C`, chỉ bật khi `SPP CONNECTED`, MPU boot OK và không có bài test/stream đang chạy).
  - Hiển thị tiến trình `TEST,MPU,CAL` / kết quả `TEST,MPU,READY` trên status bar & radar MPU; tự lưu lịch sử calib vào `logs/spp_runs/mpu_calibration_history.csv`.
  - Bổ sung `tools/mpu_calib_audit.py` phân tích lịch sử calib và độ trôi tĩnh từ CSV `Mode 7 - MPU Test` (`continuous_data.csv`).
- **Trạng thái xác minh tách bạch (01/12/2026):**
  - *Biên dịch PlatformIO (PASS):* `genericSTM32F411CE` (RAM 5.7% / 7.428 B, Flash 19.2% / 50.280 B) và `mode_menu_96m` (RAM 9.1% / 11.880 B, Flash 25.8% / 67.756 B) đều **SUCCESS**.
  - *Python Regression (PASS):* `mpu_calib_audit_test.py`, `mpu_angle_view_test.py`, `spp_dual_log_test.py`, `spp_handshake_test.py`, `platformio_profile_cleanup_test.py`, `wheel_plot_data_test.py`, `wheel_speed_metrics_test.py`, `motion_analysis_test.py`, `ir_calibration_live_test.py`, `ir_calibration_report_test.py`, `ir_calibration_spp_test.py`, `classic_spp_protocol_test.py` và `py_compile` đều **PASS** (`calibration_log_test.py` thuộc mẫu `CAL_SAMPLE` V2 cũ vẫn FAIL như trước khi chỉnh).
  - *Nghiệm thu trên bo qua `COM5` (01/12/2026 — telemetry MCU & log CSV thực tế):*
    - **3 lượt calib (`logs/spp_runs/mpu_calibration_history.csv`):** boot lần 1 (`23:44:09`: `8999 ms`, `bias=-1.541 °/s`, `std=0.048`, `span=0.244`, `mean_span=0.021`, `retries=0`), boot lần 2 (`23:53:12`: `9003 ms`, `bias=-1.551 °/s`, `std=0.042`, `span=0.183`, `mean_span=0.017`, `retries=0`) và recalib bằng nút `Calib MPU` (`23:54:03`: `9004 ms`, `bias=-1.553 °/s`, `delta=-0.002 °/s`, `std=0.042`, `span=0.244`, `mean_span=0.009`, `retries=0`).
    - **3 lượt đo tĩnh `MPU Log` (~31–38 s mỗi lượt):** đều **PASS** (`23:44:19`, `23:53:21`, `23:54:11`: `100.00%` mẫu hợp lệ, `20.00 Hz`, drift deadzone `+0.000°`, `max_age <= 1320 µs`).
    - **3 lượt Pivot sau nút `Calib MPU` (`23:55`):** `Pivot 90 Left` `+90.25°` (lệch `+0.25°`, `1.55 s`), `Pivot 90 Right` `-90.10°` (lệch `-0.10°`, `1.59 s`), `Pivot 180 Left` `+180.17°` (lệch `+0.17°`, `2.54 s`), `max_age <= 777 µs`. Lưu ý: đây là telemetry từ MPU trên xe, chưa đối chiếu thước đo góc độc lập bên ngoài.

## Hợp nhất Firmware V3 (`mode_menu_96m` + Double Wall + Heading Hold) về `giomuadongbac` — 01/12/2026

- **Gom cấu hình PlatformIO về 1 firmware mặc định (`platformio.ini`):**
  - Đặt `default_envs = mode_menu_96m` (`-DOLED_SHARED_I2C=1 -DMODE_MENU_ONLY=1` kèm `-Wl,-u,_printf_float`), chỉ giữ `genericSTM32F411CE` làm cấu hình nền và `mode_menu_96m` làm cấu hình nạp mặc định (`pio run -t upload`). Các cấu hình test module riêng lẻ được lưu trữ trong `platformio_legacy.ini`.
- **Hợp nhất tính năng từ `origin/giomuadongbacv3` (`2599f77`) + `yaw_wrap.h` (`v2`):**
  - Đưa vào module `double_wall` (`include/double_wall.h`, `include/double_wall_core.h`, `src/double_wall.c`, `src/double_wall_core.c`: hiệu chuẩn tâm `L0/R0`, đếm ngược 3 s, fallback 1 tường, điều khiển PPS + feedforward trần **50% PWM = 500‰**, hỗ trợ **Round-Trip `rounds=1..10`** chạy lặp *N* lần `cells` đi → xoay Pivot 180° MPU → `cells` về và ghi cột `round,leg,yaw,gz` vào `DW_CSV`), `ir_calibration_360` (`include/ir_calibration_360.h`, `src/ir_calibration_360.c`), `encoder_onebox` nâng cấp (`Multi-box Encoder Only` vs `Multi-box + MPU Heading Hold ±180°`, `MPU Hold`, `Pivot PD`), `mode_menu` và mở rộng `REC_DW` (`Flash_SaveDWCenter` / `Flash_LoadDWCenter` / `Flash_IRSequence`) trong `include/flash_storage.h` & `src/flash_storage.c`.
  - Giữ nguyên 100% các bản vá hạ tầng của `giomuadongbac`: `millis()` 64-bit (`src/system_timer.c`), I2C recovery nguyên tử `GPIOB->BSRR` (`src/i2c.c`), xóa D-Cache khi ghi Flash (`src/flash_storage.c` giữ `Flash_FlushDataCache()` + `__DSB()` + `FLASH_SR_OPERR`), lọc encoder `IC1F/IC2F` (`src/encoder.c`), `WHEEL_DIAMETER_MM = 34.0f` (`include/pinout.h`), cùng `WheelSpeedPid` và `MOTION_SMOOTH_TURN` (nhánh `!MODE_MENU_ONLY`) và `include/yaw_wrap.h` (`Yaw_Wrap360`).
  - Cập nhật bộ công cụ Python `v3`: `tools/classic_spp_dashboard.py` (thêm ô `Rounds` 1..10), `tools/spp_dual_log.py` (lưu thêm `round,leg` vào CSV trong thư mục `<cells>_cells_<rounds>x`), `tools/motion_analysis_view.py` (Odometry), `tools/double_wall_analysis.py`, `tools/ir_calibration_report.py`, `tools/mpu_angle_view.py`, `tools/wheel_plot_data.py`.
- **Trạng thái xác minh tách bạch (01/12/2026):**
  - *Biên dịch PlatformIO (PASS):* `mode_menu_96m` (default env: RAM 9.0% / 11.840 B, Flash 25.2% / 66.180 B) và `genericSTM32F411CE` (RAM 5.7% / 7.428 B, Flash 19.2% / 50.280 B) đều **SUCCESS**.
  - *Python & Config Regression (PASS):* `platformio_profile_cleanup_test.py` (2 active, 25 archived-only, `default=mode_menu_96m`), `spp_dual_log_test.py`, `ir_calibration_report_test.py`, `ir_calibration_spp_test.py`, `motion_analysis_test.py`, `mpu_angle_view_test.py` và `py_compile` đều **PASS**.
  - *Nạp ST-Link (PASS):* `pio run -t upload` nạp `mode_menu_96m` (có `DW_MAX_PWM=500` và `Round-Trip`) xuống STM32F411CEU6 thành công (`7.41 s`, `Programming Finished`, `Verified OK`, `Resetting Target`). Chưa chạy các bài test C-native trên host (thiếu `gcc` trong `PATH`) và chưa đo kiểm chạy thực tế qua SPP/sa bàn.

## Cập nhật Hệ thống Thực nghiệm Motion Control & Classic SPP Dashboard v2 — 25/11/2026 (`giomuadongbac`)

- **Sửa lỗi & Nâng cấp Firmware (`include/motion.h`, `src/motion.c`, `src/main_runtime.c`):**
  - **Khôi phục Quick Step Test:** Sửa lỗi `Motion_CommandQuickStepTest()` đặt nhầm `motion.state = MOTION_IDLE` (khiến `Q` và nút `PA0` không chạy và khóa các lệnh sau). Bổ sung 3 mức `MOTION_QSTEP_LOW`, `MEDIUM`, `HIGH` chạy ở trạng thái `MOTION_QUICK_STEP`.
  - **Sửa ô mê cung 165 mm:** Đổi lệnh `F` trong `main_runtime.c` từ `180.0f` sang `165.0f` mm.
  - **Phân biệt kết quả kết thúc (`Motion_Result_t`):** Tách rõ `SUCCESS`, `TIMEOUT`, `ABORTED`, `SENSOR_FAULT` và phát sự kiện `EVENT,DONE,RES=...` qua SPP.
  - **Test bánh độc lập (`Motion_CommandWheelSpeed`) & Host Watchdog:** Hỗ trợ step/ramp 2 bánh với trần PWM riêng và tự dừng an toàn (`ABORTED`) nếu mất heartbeat từ host sau `2.0 s`.
  - **Chống nhiễu EMI trên `USART2 RX (PA3)`:** Phát hiện thực nghiệm nhiễu xung âm khi motor đóng ngắt tạo byte `'?'` (`0x3F`) hoặc byte điều khiển đơn lẻ giả; đã lọc ký tự điều khiển đơn lẻ khi đang chạy (yêu cầu `!\n` / `S\n` / `$0,STOP\n` để dừng khẩn cấp, bỏ `'?'` khi đang chạy).
  - **Telemetry 50 Hz + `EXT` 10 Hz:** Bổ sung `ph`, PWM thực tế sau ramp `aL/aR`, `sat`, `v_ref/w_ref/v_meas/w_meas` và `integral_l/r`.
- **Giao thức SPP & Công cụ Host (`docs/classic_spp/MOTION_PROTOCOL.md`, `tools/`):**
  - `tools/classic_spp_protocol.py` + `tools/motion_experiment.py`: Dùng chung lớp giao tiếp SPP, CSV logger (`results/motion_test/YYYYMMDD_HHMMSS_test_name/`), bộ tính metrics và vẽ đồ thị (`left_motor.png`, `right_motor.png`, `chassis.png`).
  - `tools/classic_spp_dashboard.py` + `tools/motion_dashboard_tab.py`: Thêm tab `Motion Control Test` (2 cột Wheel Speed L/R, 5 chế độ test, đồ thị 12.5 FPS không block RX 50 Hz, giữ nguyên tab cũ và Web BLE đóng băng).
  - `tools/motion_test_runner.py`: Headless automated test runner hỗ trợ `--suite B|C|D|E|all`.
- **Trạng thái xác minh tách bạch (25/11/2026):**
  - *Native C & Protocol Regression (PASS):* 10/10 bộ test PASS (`verify_20261125_001528`, `classic_spp_protocol_test.py`, `spp_motion_protocol_test.py`, `wheel_speed_pid_native_test.py`).
  - *Biên dịch PlatformIO (PASS):* `genericSTM32F411CE` (RAM 5.6%, Flash 18.3%) và `production_oled_status_96m` (RAM 8.1%, Flash 20.4%) SUCCESS.
  - *Hardware No-Load Stage B (PASS):* `results/motion_test/suite_B_20261125_002756.json` — Flash ST-Link OK (`integral_limit=3000.0`), `COM16` đạt `50.0 Hz`, `READY=1`, `idle_pwm=0`.
  - *Hardware No-Load Stage C/D/E & Tuning thực nghiệm (25/11/2026):*
    - Phát hiện hai nguyên nhân vật lý khiến sai số xác lập lớn ở gain mặc định cũ: (1) ở điện áp pin hiện tại, ngưỡng dead-zone ma sát tĩnh ~`295–300‰` và tốc độ tối đa không tải tại `1000‰` (100% PWM) là ~`1770 PPS` (~`132 mm/s`), và (2) `integral_limit = 1250.0` (`0.25 * 1250 = 312.5‰`) bóp nghẹt tích phân khiến PWM dừng ở `~561‰` dù `saturation = 0%`.
    - Đã nâng `integral_limit = 3000.0f` trong `src/wheel_speed_pid.c` (và host defaults).
    - Khi thử nghiệm runtime `SET_GAINS` với `kp=0.090, ki=0.65, ks=120.0, kv=0.36, integral_limit=3000.0`:
      - `C2 (Right 500 PPS @ 45% PWM)`: **PASS** (sai số `1.49%`, overshoot `7.4%`).
      - `C1 (Left 500 PPS @ 45% PWM)`: sai số xác lập `0.71%`, overshoot `14.0%` (vượt nhẹ ngưỡng 10%).
      - `D1 (165 mm @ 100 mm/s, hold=0)`: **PASS** (`165.0 mm`, sai số `4.79%` L / `4.64%` R, overshoot `0.07%` / `0.30%`).
      - `D2 (330 mm @ 100 mm/s, hold=0)`: **PASS** (`330.0 mm`, sai số `1.18%` L / `1.24%` R, overshoot `2.32%`).
      - `E1 (VEL arc)` & `E2 (QSTEP LOW 2409 PPS)`: hoàn tất `RES=SUCCESS`, không fault; phần `2222–2409 PPS` chạm trần vật lý pin hiện tại (`~1770 PPS` @ `1000‰` PWM).
  - **Bổ sung `MOTION_SMOOTH_TURN` (5 tiểu pha + Gyro slip compensation):**
    - Hỗ trợ 8 preset (`SS90E`, `SS90F`, `SS180`, `SD45`, `DS45`, `SD135`, `DS135`, `DD90`) chuẩn hóa theo ô `165 × 165 mm` trong `include/motion.h` & `src/motion.c`.
    - Tích hợp vào SPP v2 (`$id,SMOOTH,...`), `tools/motion_dashboard_tab.py` (tab con `Smooth Turn`) và test C-native 5 tiểu pha trong `tests/regression/wheel_speed_pid_native_test.py` (PASS).
  - *Hardware On-Table (trên mặt bàn, pin 2S đầy):*
    - `table_def_straight_165mm_hold1` (150 mm/s, Heading Hold ON): `SUCCESS`, đạt `165,0 mm`, yaw `-3,78°`, sai số `5,66%` L / `3,86%` R.
    - `table_def_turn_left_90deg` (`+90°`, `max_w=300 dps`, `tol=3,0°`): `SUCCESS`, góc cuối `87,24°` (`~0,96 s`).
    - `table_vel_arc_left_90` & `table_vel_arc_right_90` (`v=120, ω=±90°/s, 1.0s`): `SUCCESS`, bánh ngoài bám `0,28%–2,10%`; nhưng do `VEL` vòng hở góc nên yaw cuối lệch (`+49,37°` / `-101,59°`).
    - `table_arc_160_L` & `table_arc_160_R` (`v=160, ω=±90°/s, 1.0s`): `SUCCESS`, quãng đường `161,9 / 157,6 mm`, yaw `+57,18° / -106,82°`.
  - *Chưa thực hiện:* Chưa nạp bản có `MOTION_SMOOTH_TURN` xuống mạch do ST-Link đã rút khi đặt xe lên bàn (`OpenOCD init failed`), chưa test `Smooth Turn`, `-90°`, `±180°` và bám tường IR trên bàn/sa bàn.

## Cập nhật Dọn dẹp Kiến trúc Motion & Pipeline Kiểm chứng (Mức 2) — 24/11/2026 (`giomuadongbac`)

- **Xử lý toàn diện Audit Firmware (CRIT-04 -> CRIT-09):**
  - `src/i2c.c`: Chuyển bus recovery sang `GPIOB->BSRR` nguyên tử, đồng bộ cờ OLED DMA/I2C.
  - `src/flash_storage.c`: Xóa D-Cache (`DCEN`/`DCRST`) và đồng bộ `__DSB()` trước/sau ghi Flash sector 6/7.
  - `include/pinout.h`: Đồng bộ thống nhất hình học bánh xe `WHEEL_DIAMETER_MM = 34.0f` trên toàn bộ firmware và script test.
  - `src/maze_sensor_capture.c`: Sửa lỗi format string 15 tham số snprintf.
  - `src/system_timer.c`: Viết lại `millis()` bằng bộ tích lũy delta 64-bit tránh lỗi tràn sau 71.58 phút.
  - `platformio.ini`: Bổ sung `-Wl,-u,_printf_float` định dạng chuẩn số thực telemetry qua USART2/JDY-33 BLE.
  - `tools/classic_spp_dashboard.py`: Sửa write timeout RFCOMM tránh văng kết nối SPP trên Windows.
- **Dọn dẹp Kiến trúc Motion (Mức 2 đã hoàn tất):**
  - Đã loại bỏ hoàn toàn các module/test độc lập rải rác cũ không còn dùng: `motion_primitives.c/h`, `speed_pid_diag.c/h`, `turn_pid_diag.c/h`, `system_test.c/h`.
  - Thu gọn trạng thái `motion.c` về đúng 4 state chuẩn: `MOTION_IDLE`, `MOTION_STRAIGHT`, `MOTION_VELOCITY`, `MOTION_TURN_PROFILE`.
  - Quy chuẩn mọi chuyển động xoay (`Motion_CommandTurn`) chạy qua `Motion_CommandTurnProfile` kết hợp Gyro yaw/rate + `WheelSpeedPid` 1 kHz.
  - Dọn dẹp các macro và hàm unlock dư thừa trong `control.c`, `motor.c`, `main_runtime.c`.
  - Lưu trữ (retire) các môi trường PIO cũ vào `platformio_legacy.ini`, giữ 14 môi trường active đồng bộ trong `platformio.ini`.
- **Pipeline kiểm chứng tự động (`tools/micromouse_verify_pipeline.py`):**
  - Tích hợp tự động 8 bộ test hồi quy C-native & protocol (`ir_sensor`, `flash_map`, `ssd1306`, `spp_handshake`, `wheel_speed_pid`, `motor_driver`, `encoder`, `platformio_profile_cleanup`).
  - Hỗ trợ cờ `--skip-capture` cho kiểm tra offline và build PlatformIO.
  - Kết quả kiểm chứng offline tại `results/verify_20261124_234608`: **PASS_OFFLINE** (8/8 test suites PASS, build `genericSTM32F411CE` 100% SUCCESS).

- **Module lõi (`include/wheel_speed_pid.h`, `src/wheel_speed_pid.c`):** Đã tách độc lập thuần C (không phụ thuộc phần cứng ngoài hằng số hình học `include/pinout.h` với `WHEEL_DIAMETER_MM = 34.0f`). Cài đặt Feedforward ($k_s, k_v, k_a$) + PI, *conditional anti-windup*, *steering-priority desaturation*, cấu hình độc lập trái/phải (`WheelSpeedPid_InitConfig`, `WheelSpeedPid_SetGains`/`GetGains` giữ nguyên tích phân khi đổi nóng), động học thuận/nghịch (`CmdVelToWheelPps` / `WheelPpsToCmdVel`) và feedforward gia tốc (`UpdateCmdVelWithAccel`).
- **Bộ hệ số tầng trong đã chốt (1 kHz):** `kp = 0.090`, `ki = 0.250`, `ks = 80.0‰`, `kv = 0.098‰/PPS`, `ka = 0.0`, trần `1000‰` (100% PWM).
- **Motion API mở rộng (`include/motion.h`, `src/motion.c`):** Giữ tương thích ngược 100% với `Motion_CommandStraight`, `Motion_CommandTurn`, `Motion_RequestPrimitive`; bổ sung `Motion_CommandStraightProfile` (cho phép cấu hình tốc độ/gia tốc và `end_speed_mm_s` để nối ô), `Motion_CommandTurnProfile` (cua khép kín kết hợp Gyro `gz` + `wheel_speed_pid`), `Motion_CommandVelocity` (stream `(v, ω)` liên tục cho bám tường/cua mượt), `Motion_SetSteeringBiasDps`, `Motion_SetWheelSpeedGains`/`GetWheelSpeedGains`, `Motion_SetHeadingPidGains`, `Motion_GetRemainingDistanceMm`, `Motion_GetChassisVelocity`.
- **Battery Compensation — tạm vô hiệu hóa theo yêu cầu 24/11/2026:** Không có phép đo điện áp pin; PWM tính trực tiếp từ PI + feedforward, không nhân tỷ lệ điện áp. API và test bù áp được giữ trong mã không biên dịch. Feedforward gia tốc, anti-windup và các Motion API khác giữ nguyên. Các kết quả PASS bên dưới thuộc baseline trước thay đổi này; cần chạy lại regression/build.
- **Trạng thái xác minh tách bạch:**
  - *Host C-native test:* `tests/regression/wheel_speed_pid_native_test.py` (`test_wheel_speed_pid_c`, `test_motion_extended_apis_c`) PASS dưới `gcc -std=c99 -Wall -Wextra -Werror`.
  - *Biên dịch PlatformIO:* `genericSTM32F411CE`, `production_oled_status_96m`, `integration_diag_motor_off_96m`, `system_test_96m`, `turn_pid_diag_96m`, `wall_pid_4cell_96m` PASS.
  - *Telemetry MCU (SPP COM16 @ 50 Hz):* đã nạp `genericSTM32F411CE` và đo thực tế bài test `Q` 6s (`500/420 mm/s`, cua gắt `±420°/s`, cua rộng `±300°/s`, xoay `±720°/s`) — không tải bám sai số `0.2–3.3%`, trên sa bàn có vật cản tự bù tải lên `880–1000‰`.
  - *Chưa nghiệm thu:* chưa chạy thử thực tế `Motion_CommandTurnProfile`, `Motion_CommandVelocity` nối IR bám tường, chuỗi nối ô tốc độ cao không vật cản trên sa bàn thật.
- **Quy tắc phối hợp đa agent:** bổ sung `.agents/rules/multi-agent-sync.md` và ignore bảng tin cục bộ `.agents/AGENT_SYNC.md` trong `.gitignore`.

## Quyết định phát triển — 29/10/2026: Đóng băng Web BLE UI, ưu tiên Python Classic SPP

- **Web BLE UI FROZEN (development only):** Giữ nguyên `web/ble_debug_console.html`, `web/README.md` và `tests/web/`; không mở rộng/tái cấu trúc/xóa Web BLE khi chưa có yêu cầu mở lại. **Không** vô hiệu hóa JDY-33, USART2 PA2/PA3 hay driver `src/bt_debug.c` dùng chung.
- **Host debug ưu tiên:** `tools/classic_spp_dashboard.py` qua COM Bluetooth **Outgoing** trên Windows, 115200 baud; `tools/classic_spp_link_diag.py` để xác định COM, đo tính khả dụng; `tools/classic_spp_protocol.py` phân tích dòng telemetry và map. Firmware đang gửi văn bản có thể dùng ngay mà không cần flash lại.
- **Giới hạn đã biết:** Dashboard hiện **RX-only**, không gửi lệnh điều khiển/PID/Flash; thành công chiều STM32 → Python qua SPP không xác minh chiều Python → STM32. Binary benchmark `classic_spp_rate_diag_96m` cần `tools/classic_spp_rate_pipeline.py`, không đọc bằng dashboard text. Không đưa Bluetooth vào vòng PID 1 kHz.
- **Bằng chứng hiện có:** Test SPP Outgoing COM16 ngày 28/10 nhận 1.955 byte/40 s, không SerialException (xem `docs/classic_spp/README.md`); **chưa có kiểm thử mới** cho quyết định đổi workflow ngày 29/10.
- **Blocker mã nguồn:** Tại thời điểm kiểm tra, `src/main.c` trên nhánh `giomuadongbac` chứa marker Git merge conflict chưa xử lý. Chưa được phép kết luận build/flash mới PASS; xử lý xung đột và kiểm thử build trước bất kỳ nạp firmware nào. Không thay đổi firmware trong đợt đóng băng Web BLE này.

## Cập nhật OLED — 27/10/2026

- Thêm profile opt-in `production_oled_status_96m`: ứng dụng BLE/motion production có màn hình trạng thái chỉ đọc, khởi tạo và gửi splash trước khi MPU bắt đầu lấy mẫu; các lần cập nhật sau dùng `OLED_SharedService()` ngoài TIM11. Profile `genericSTM32F411CE` mặc định vẫn giữ OLED tắt.
- Chưa có menu 7 mục hay thao tác nhấn ngắn/nhấn giữ cho OLED; không thêm hành vi bắt đầu chuyển động từ nút.
- Sửa formatter SSD1306 cho `INT32_MIN`, precision/giá trị float không hợp lệ; bỏ cảnh báo callback DMA không dùng trong build shared-I2C.
- Xác minh local: build `genericSTM32F411CE`, `production_oled_status_96m`, `oled_mpu_diag_96m`, `ir_oled_test_96m`, `system_test_96m` PASS; `tools/oled_mpu_pipeline.py --self-test` và `tests/regression/ssd1306_native_test.py` PASS.
- **Chưa nghiệm thu phần cứng profile production mới:** chưa nạp ST-Link, chưa xác nhận pixel/menu, bus voltage/rise-time, motor-on coexistence hoặc soak dài hạn. Giữ motor VM ngắt hoặc bánh xe được kê khi lần đầu kiểm tra.

## 1. Nền tảng và quyền sở hữu ngoại vi

| Thành phần | Trạng thái cấu hình |
|---|---|
| MCU/Build | STM32F411CEU6, bare-metal CMSIS/PlatformIO, flash qua ST-Link, máy host Windows PowerShell |
| Clock | 96 MHz **danh định** (PLL từ HSI trim25), chưa đo độ chính xác bằng thiết bị ngoài |
| TIM11 | Ngắt điều khiển 1 kHz, ưu tiên 0; `src/control.c` sở hữu |
| TIM2 | PWM motor trái/phải 30 kHz; `src/motor.c` sở hữu |
| TIM3 / TIM4 | Encoder hai bánh; dấu tiến đã được chỉnh về dương |
| TIM10 + ADC1 + DMA2 Stream0 | Đọc 6 mắt IR; `src/ir_sensor.c` sở hữu |
| I2C1 | PB8 SCL / PB9 SDA; MPU6050 địa chỉ 0x68; OLED dự kiến 0x3C |
| USART1 | PA9 TX DMA2 Stream7 Ch4 / PA10 RX IRQ, 115200 8N1, production TX queue 1024 byte (2 KiB in `INTEGRATION_DIAG`) |
| USART2/JDY-33 BLE | PA2 TX / PA3 RX, 115200 baud, TXE IRQ, TX buffer 4096 byte |
| Nguồn | Bo thử đã dùng pin 2S cấp VM ở các bài LIVE; chưa có phép đo định lượng dòng/VM sụt áp |
| Sơ đồ chân | `include/pinout.h` là cấu hình PCB hiện hành; không tự ý thay đổi |

`src/main.c` là vòng lặp điều phối. I2C MPU được tiến hành bất đồng bộ trong main/IRQ I2C; TIM11 thông báo nhịp và dùng snapshot, không chờ I2C trong ngắt. Môi trường firmware còn dùng được phải lấy trực tiếp từ `platformio.ini`.

## 2. Ma trận tiến độ nghiệm thu

| Module | Trạng thái đã xác minh | Phạm vi còn mở |
|---|---|---|
| **Clock 96 MHz** | Tích hợp và CI thành công | Tần số thực tế của HSI/PLL chưa đo bên ngoài |
| **USART1 PA9/PA10** | **Bàn giao debug**: 60 Hz khuyến nghị, 80 Hz là tần số tối đa được benchmark PASS đối với khung ~75 byte; thử 140 Hz bắt đầu mất bản tin | Giới hạn thay đổi theo độ dài log và tải ứng dụng; cần kiểm soát đỉnh queue |
| **I2C1 + MPU6050** | **Đã chốt bàn giao chức năng/tích hợp RC2**: 180 giây STILL, SHADOW, LIVE; gần 1 kHz, I2C errors/timeouts 0, TIM11 late/gap 0; có nhiệt độ chip qua I2C | Độ chính xác góc quay thật, drift nhiệt nhiều thử nghiệm, P95/P99 khoảng cách lấy mẫu |
| **Motor Driver Rev3** | Tích hợp, hồi quy phần mềm; LIVE PWM 80–100% có phản hồi encoder khi bánh được cô lập | Dạng sóng, dòng motor, điện áp VM, nhiệt driver, phanh, chạy có tải; không đánh đồng với chứng nhận an toàn điện |
| **Encoder hai bánh** | Có xung thực và dấu tiến dương | PPR/quãng đường theo mốc ngoài, tốc độ RPM/mm/s, miss pulse, sai lệch L/R chưa nghiệm thu đầy đủ |
| **TIM11 và PID** | 1 kHz ổn định trong bài thử; PID giả lập chạy đủ tải không mất chu kỳ | Chưa nghiệm thu bộ PID tốc độ bánh, điều khiển bám tường, thời gian đáp ứng/quá độ khi di chuyển tốc độ cao |
| **IR 6 kênh** | **ACQUISITION_ACCEPTED** cho diagnostic motor-locked: G0/G1 PASS; capture no-wall và tĩnh có HELLO, sáu kênh, coverage ≥95%, không lỗi/drop/clipping; scan đo được 1209.69–1210.50 Hz; ba reseat độc lập ở 50 mm | Chưa đạt nghiệm thu static filter/dynamic/LUT. P0 vách trắng 20 mm chưa chạy; 40 mm chưa đủ trials độc lập; P1 các cự ly/hình học còn lại, góc, vật liệu/ánh sáng và timestamp động chưa đo. Không tích hợp filter vào production/Wall PID |
| **BLE USART2 PA2/PA3** | Đã có TXE IRQ + 4096B buffer, RX polling; web console hiển thị đồng thời ma trận 16×16 (Flood/Path/Explored, Stats) và terminal log, hai panel kéo chỉnh kích thước được, có Connect/Reconnect/Disconnect | Chưa đo thông lượng, RX overflow, mất bản tin, khi TX queue đầy hàm có thể bỏ phần đuôi mà không có thống kê; web UI mới chỉ kiểm tra trong trình duyệt, chưa nghiệm thu BLE với JDY-33 thật |
| **OLED/MPU I2C1 shared debug** | **Nghiệm thu A/B trên bo, motor khóa: PASS (24/10/2026)** theo `results/oled_mpu_20261024_082616/report.json`: 17/17 checks, TIM11 1000 Hz cả hai pha; MPU 1000 → 992.73 Hz (-0.73%); OLED DMA 1056/1056 thành công, 528 chunks, 73 frames / 15s, max transaction 161 us; không có lỗi I2C/DMA, recovery, mẫu gyro trễ hay gián đoạn TIM11. Phiên trước `081626` FAIL vẫn được lưu nguyên làm đối chứng. | **Đạt nghiệm thu dùng chung I2C trong firmware diag motor-OFF 15s**. Chưa xác minh bằng máy hiện sóng, chưa có bằng chứng hiển thị ký tự đúng bằng quan sát độc lập, chưa nghiệm thu khi motor ON / production / soak dài hạn / menu thao tác. |
| **OLED SSD1306 + renderer** | Driver SSD1306, font, incremental dirty framebuffer và DMA scheduling đã PASS kiểm thử A/B 15 s motor-OFF; log gốc `results/oled_mpu_20261024_082616/`. Profile ứng dụng status-only `production_oled_status_96m` hiện build PASS; mặc định `genericSTM32F411CE` vẫn tắt OLED. | Chưa quan sát độc lập pixel/chữ trên panel với profile mới; chưa có API menu/điều hướng nút, không chứng nhận chạy motor ON hoặc soak dài hạn. |
| **Flash storage, Sectors 6/7** | Firmware linker giới hạn 256 KiB (sector 0–5); lưu Flash dùng bản ghi append-only 1 KiB/slot, CRC32, commit marker, xác minh sau ghi, timeout TIM5, PG cleanup, kiểm tra điều kiện Control stopped + Motor locked; dữ liệu legacy đọc tương thích | Chưa nghiệm thu read/write/reset/mất nguồn trên board; mỗi sector 127 lần ghi trước khi cần maintenance; chưa nối save-map khi đến đích; xem [Flash storage](docs/flash_storage.md) |
| **Wall-follow, flood-fill, fast-run** | Core tối giản có trạng thái IDLE/STRAIGHT/TURN và lệnh F/L/R/S/Z | Chưa có nghiệm thu điều khiển mê cung và chạy tốc độ cao; UI BLE cũ không chứng minh tính năng firmware đang hoạt động |

**Tài liệu bàn giao MPU/I2C có giá trị chi tiết nhất:** [docs/mpu_i2c_rc2/README.md](docs/mpu_i2c_rc2/README.md). API tích hợp tại `include/mpu6050_i2c_module.h`; giữ `src/i2c.c` và `src/mpu6050.c` ở vị trí gốc, tránh tạo thêm bộ chủ I2C.

## 3. Kết quả thực địa được lưu nguyên trạng

- **STILL/SHADOW 180 giây:** [summary JSON](results/imu_soak_20261019_115313/summary.json) · [CSV](results/imu_soak_20261019_115313/measurements.csv). 10.799 bản tin IMU 60 Hz mỗi chế độ; yaw thô sau trừ bias trôi **+0,458° STILL / +0,801° SHADOW** trong 180 giây. Yaw áp dụng vùng chết chỉ **+0,003° / −0,011°**, **không** được coi là drift thực bằng không. Đỉnh UART 965 / 979 byte trên 1024 byte, dù không có dropped messages.
- **LIVE PWM 80–100%, 180 giây:** [summary JSON](results/imu_soak_20261019_123733/summary.json) · [CSV](results/imu_soak_20261019_123733/measurements.csv). Real PWM và encoder có hoạt động; gần 1 kHz MPU không có lỗi I2C/timeout hay mất chu kỳ TIM11 trong phép thử; nhiệt độ bên trong MPU khoảng 32,345–32,460 °C. Không đo được trực tiếp từ trường EMI, điện áp/dòng motor hay góc tham chiếu độc lập.
- **Benchmark USART1:** [104312](results/system_uart_20261019_104312/uart/uart_rate_summary.json), [104529](results/system_uart_20261019_104529/uart/uart_rate_summary.json), [105726](results/system_uart_20261019_105726/uart/uart_rate_summary.json). 60 Hz có dự phòng, 80 Hz đạt, các tần số cao hơn làm queue đầy trước khi CPU thành nút thắt.
- **Motor OFF/ON trước đó:** [summary](results/system_uart_20261019_104529/summary.json). Một phiên OFF từng fallback I2C xuống gần 300 kHz; nguyên nhân cụ thể chưa khẳng định, các phiên MPU mới đạt nominal 400 kHz.
- **IR 6 kênh, motor-off, 30 giây (firmware commit `9c7862ab9cc092295c14cab707bb366582db9433`):** [summary JSON](results/ir_timing_20261019_173447/summary.json) · [UART log gốc](results/ir_timing_20261019_173447/uart.log). 29.000 scan/29 s (1 kHz), 116.000/116.000 DMA completions; scan trung bình 723,71 µs, max 724 µs; age mẫu max 293 µs, TIM11 fresh 29.000/29.000 ticks; đo cycle-counter IR ISR tương ứng khoảng 1,5965% nominal 96 MHz. DMA/ADC/timeout, TIM11 late/gap, MPU I2C errors/timeouts và UART drops đều 0; UART queue peak 1049/2047 byte. Có 30 bản tin raw đủ 6 kênh; **không** đánh giá accuracy/nhiễu. Các capture thử trước được giữ lại nhưng đánh dấu invalid trong `summary.json` do telemetry bị truncate hoặc UART queue drop.
- **IR qualification 27/10/2026, motor VM ngắt:** [báo cáo](docs/ir/reports/IR_VALIDATION_20261027.md), [acceptance.json](results/ir_qualification_20261027/acceptance.json), [manifest](results/ir_qualification_20261027/manifest.csv), [metrics](results/ir_qualification_20261027/metrics_by_channel.csv). G0/G1 PASS, mức cao nhất `ACQUISITION_ACCEPTED`; no-wall hợp lệ 30 s, hai vách bên 40 mm thăm dò và ba trial reseat độc lập tại 50 mm; scan đo khoảng 1.210 Hz, counter lỗi/drop bằng 0. Trial 50 mm có dịch chuyển được giữ nguyên nhưng loại khỏi thống kê tĩnh. P0 20 mm và P1 coverage ngoài 50 mm chưa đạt; G3–G6 còn INCONCLUSIVE; không chọn filter production.
- **CI mã nguồn tại commit rà soát `2fca0d9`:** workflow Motor Driver, Clock, System Integration và UART+MPU RC2 đều **success**. Chỉ chứng minh mã build/hồi quy, không tự chạy lại phần cứng.

**Đã dọn sau bàn giao MPU:** `tools/imu_soak_pipeline.py` và `tools/test_imu_soak_pipeline.py` cùng firmware thí nghiệm chuyên biệt không còn nằm trong working tree của nhánh hiện tại. Dữ liệu lịch sử trong `results/` **được giữ nguyên**. Tool UART/clock/motor/system khác còn tồn tại và không được xóa tùy tiện.

## 4. Thứ tự phát triển tiếp

### P0 — IR sáu kênh: acquisition/timing phase

1. **Đã làm:** thay busy-wait ADC/DMA trong TIM10 bằng state machine async, DMA IRQ, timeout/error recovery; chỉ publish đủ scan.
2. **Đã đo:** scan rate, scan/DMA durations, ISR cycles, tuổi/freshness tại TIM11, DMA/ADC lỗi, UART queue/drop, MPU/I2C và raw ADC sáu kênh; xem biên bản và log phía trên.
3. **Qualification mới:** G0/G1 đã PASS trên diagnostic motor-locked; capture no-wall và các lượt tĩnh 40/50 mm có evidence trong báo cáo IR. Đây chưa phải đánh giá đầy đủ độ chính xác/khoảng cách hoặc filter.
4. **Ưu tiên tiếp:** P0 vách trắng 20 mm; hoàn tất 3 lượt độc lập mỗi cự ly/hình học cần dùng; đo góc/uncertainty và cross-talk; sau đó mới làm P3 timestamp động/P4 robustness/P5 LUT. Không suy ra độ trễ mili-giây từ log IRF 40 Hz.

### P1 — Encoder + PID điều khiển thực

Kiểm tra encoder/quãng đường bằng mốc ngoài, mm/pulse, RPM, độ lệch hai bánh, motor speed loop, yaw hold, rẽ 90/180 độ, dừng/coast; so sánh kết quả chuyển động thực với mục tiêu, không suy từ PID SHADOW.

### P1 — Liên kết Classic SPP qua USART2

Đo hàng đợi, gói rơi, mất byte và độ trễ lệnh STOP dưới tải. Dùng benchmark motor khóa để đo thông lượng và quy trình Mode Menu để kiểm tra bắt tay hai chiều. [Hướng dẫn Classic SPP](docs/classic_spp/README.md).

### P2 — MPU nâng cao và OLED

MPU: kiểm tra góc quay thật ±90/180/360 độ, drift theo nhiệt độ có thử lặp, so sánh DLPF 42/98 Hz cả ở tĩnh và động. OLED: chia lịch I2C1 và refresh DMA thấp đã PASS bài A/B motor-OFF 15 s ngày 24/10/2026; giai đoạn sau mới đóng gói OLED UI API, bật trong production và nghiệm thu ảnh thật/motor ON/soak. Nguồn 2S, watchdog, an toàn motor và EMI có kế hoạch thử riêng.

## 5. Hướng dẫn cho agent / chat mới

1. Đọc **file này trước**, rồi `README.md` và tài liệu của **module đang thực hiện**; không cần đọc mọi commit cũ. Khi làm IR, đọc `src/ir_sensor.c`, `include/ir_sensor.h`, `src/control.c`, `include/pinout.h`.
2. Luôn xác minh branch/head/working tree và `platformio.ini` trên GitHub/trên máy trước khi chỉnh. Mặc định làm trên **`giomuadongbac`**. Không giả định rằng lệnh của chiến dịch đã dọn còn tồn tại.
3. Không sửa trái phép pinout, cấu hình MCU đã nghiệm thu hoặc xóa/sửa log cũ. Mọi cập nhật đo mới phải lưu thời gian, tham số, commit, các phép kiểm đạt/chưa đạt và cách tái tạo.
4. Nếu thử motor, chỉ dùng firmware cố ý cho motor chạy, khóa mặc định trong thí nghiệm sensor, bánh nâng lên và có khả năng cắt nguồn VM độc lập. Phân biệt **lệnh PWM**, **encoder phản hồi**, **đo điện**, **chuyển động thật trên sàn**.
5. Không tuyên bố nghiệm thu điều khiển tốc độ cao từ build PASS, từ 180 giây quét cảm biến tĩnh, hoặc từ bài PID giả lập.
6. Sau mỗi mốc bàn giao, cập nhật `PROJECT_STATUS.md`, README module, danh sách giới hạn còn mở. Không force-push làm mất thay đổi đồng thời.

**Câu mở đầu khuyến nghị cho chat/agent kế tiếp:** “Tiếp tục module IR trên nhánh giomuadongbac. Đọc PROJECT_STATUS.md và docs/system_debug/IR_SENSOR_TIMING_20261019.md; acquisition/timing đã đạt smoke-test board, phase sau mới kiểm tra tường/accuracy/noise. Giữ nguyên dữ liệu nghiệm thu I2C–MPU6050.”

## 6. Encoder software pipeline — khởi tạo 20/10/2026

- Pipeline mới tại `tools/encoder_qualification_pipeline.py` thực hiện audit nguồn, kiểm thử C-native bằng mã thực `src/encoder.c`, build firmware, nghiên cứu PPS mô phỏng, thu UART và phân tích sweep PWM lịch sử. Xem `docs/encoder/QUALIFICATION_PIPELINE_20261020.md`.
- Profile riêng `integration_diag_encoder_motor_off_96m` kế thừa khóa motor đầu ra, bổ sung `SYS_EN` khoảng 50 Hz trong main. Production, Motor Driver, I2C/MPU và IR không thay thuật toán.
- Có workflow CI host/build nhưng **chưa nghiệm thu profile mới trên board**. Phân tích 50 Hz không chứng minh không mất cạnh xung hoặc độ chính xác PPS ở 1 kHz.
- Giữ nguyên `ENCODER_PPR=1430` và dấu encoder. Chưa thay EMA 1 ms, IC1F/IC2F hoặc PID khi chưa có phép đo so sánh thực.
- Motor-on phải cấp quyền riêng: bánh nâng/cố định, cắt VM độc lập, người giám sát và chấp nhận sweep thực tới 100% PWM.

**Cập nhật Encoder motor-on pipeline:** Profile mới `integration_diag_encoder_motor_on_96m` cho phép ghi `SYS_EN` khoảng 50 Hz trong sweep motor thật có `MODE ON` + `START` qua UART. Lệnh tổng hợp dùng `--motor-on-sweep --fixture-ready`, không cần quay tay và không yêu cầu xác nhận riêng cho 100% PWM. Các điều kiện bánh nâng/cố định, cắt nguồn VM độc lập và có người trực vẫn bắt buộc. Chưa chạy nghiệm thu trên board bằng profile mới; kết quả CI/build chưa được xác minh tại thời điểm cập nhật.

- **Bổ sung chẩn đoán I2C cho lượt Encoder OFF/ON kế tiếp:** riêng các profile `ENCODER_PROFILE_DIAG` xuất `SYS_IPB` mỗi giây, gồm tốc độ MPU chọn và trạng thái ACK/WHO_AM_I của các mức 400/300/200/100 kHz. Lý do: log `encoder_qual_20261020_014805` ghi ON `iclk=296296` thay vì 400000, trong khi `i2cerr=to=0`; không kết luận do motor EMI khi chưa có probe và bằng chứng độc lập. Wrapper giữ nghiêm điều kiện I2C 400 kHz, tách cảnh báo tốc độ khỏi kết luận dữ liệu Encoder khi toàn bộ 33 bước và telemetry 50 Hz đầy đủ. Chưa chạy firmware mới trên phần cứng.

### Encoder EMA alpha + I2C multi-diagnostic A/B — source ready 20/10/2026

- Added **diagnostic-only** `ENCODER_ALPHA_AB_DIAG=1` to OFF/ON Encoder PlatformIO profiles; production motor/PID and `SPEED_LPF_ALPHA=0.30` remain unchanged.
- Every TIM11 1-ms tick: run shadow EMA `0.05/0.10/0.20/0.30/0.40/0.60/0.80` plus 5/10/20-ms rolling encoder count windows on both wheels. Cumulative per-interval error-versus-boxcar and 1-ms variation are emitted gradually via `SYS_AM`; snapshot comparisons via `SYS_AB` at 10 Hz.
- I2C startup probe `SYS_IPB` supplemented with diagnostic-only `SYS_IB` (SR1/SR2, BUSY timeout/recovery counters, PB8/PB9 levels). No production I2C timing or recovery policy changed. Baseline `022526` ON saw initial 400-kHz I2C_BUSY and successful 296-kHz fallback.
- New `tools/encoder_shadow_ab.py` + synthetic regression generate per-wheel/per-PWM alpha comparisons and **provisional** top two. Scores use a dependent trailing 20-ms Encoder count reference, not externally measured RPM; never auto-apply recommended alpha.
- Retain 13 prior gates plus shadow regression and both diagnostic builds, 33×OFF +33×ON stages, all UART safety checks, and locked-OFF firmware restoration. Raw and CSV logs remain available even on a flagged I2C fallback.
- GitHub Actions run **39315053774** on commit `5906d0f3` completed successfully for host/native checks, diagnostic builds and production build (software CI only). **Hardware A/B and I2C 400-kHz acceptance have not yet been run/verified for the new implementation.**
- Detailed protocol: `docs/encoder/ALPHA_AB_I2C_MULTIDIAG_20261020.md`.

### Lượt chẩn đoán Encoder A/B 030513 — thực nghiệm 20/10/2026

- Lượt đầu tiên với `ENCODER_ALPHA_AB_DIAG` (commit đo `697d9dd`):
  phần mềm/build PASS, OFF 33 giai đoạn PASS, ON 33 giai đoạn hoàn tất;
  trả `ABORTED_OR_INCOMPLETE` ở host do health UART ON:
  `rx_err=24`, `tx_drop=1`. Không phải lỗi đếm xung Encoder hay mất
  chu kỳ TIM11 (`late=gap=0`); không được tuyên bố nghiệm thu hệ thống.
- I2C 400 kHz **đã được chọn** ở cả OFF/ON, lỗi đọc/timeout bằng 0.
  Công đo A/B tăng chi phí Encoder IRQ: ON `encmaxcy=8235` vs
  baseline `971`; toàn TIM11 max `8965` vs `1905`.
- Không thể chốt `alpha`: pipeline cũ abort trước bước phân tích shadow,
  và CSV đo tổng quát bỏ các cột `SYS_AB/SYS_AM`. Các log UART gốc
  chưa được push trong bộ `030513`.
- Cập nhật host tiếp theo: lưu `encoder_shadow_off.csv/on.csv` đầy đủ,
  bảo toàn phân tích alpha khi health UART thất bại, vẫn báo chưa nghiệm thu.
  Có thể chạy lại riêng `tools/encoder_shadow_ab.py` trên log địa phương,
  **không cần chạy lại motor**. Chưa thay `SPEED_LPF_ALPHA=0.30`.

### 2026-10-20 continuation: refined alpha bank and RX isolation

- Ten EMA candidates in diagnostic-only build: `0.05,0.08,0.10,0.12,0.15,0.20,0.30,0.40,0.60,0.80`; source remains `SPEED_LPF_ALPHA=0.30` in production and PID.
- Emission of optional `SYS_AB` snapshots reduced from 10 to 5 Hz and gated by UART queued-byte watermark; repeated `SYS_IPB/SYS_IB` interval extended to 10 seconds. Required 1kHz bank statistics and safety counters retained, no UART baud/IRQ priority changes.
- Added `SYS_UR` ORE/FE/NE/RX-ring overflow evidence to distinguish USART hardware error classes; strict RX/TX health acceptance unchanged.
- Decoder supports historical 7-alpha and refined 10-alpha records, includes invalid frame checks; reports actual alpha ranking separately per wheel and PWM. No alpha is deployed to production.
- Verified host/native simulation, Encoder OFF/ON build and production build by GitHub Actions run `39354165109` at commit `23694ef5`: PASS. **Physical ten-alpha/UART optimized run not yet performed**; do not claim a hardware pass.
- Protocol: `docs/encoder/ALPHA_AB_I2C_MULTIDIAG_20261020.md`.

### 2026-10-20 — TIM11 Encoder shadow A/B IRQ offload (software ready)

- Last captured full 10-alpha implementation: `083902` (and partial `085212`);
  `083902` Motor-ON stopped after stage 14 with
  `SWEEP_UART_LINK_LOST=9`, and 18 hardware UART RX ORE flags.
  Measured ON `TIM11 maxcy=11741`, Encoder `encmaxcy=10999`
  at nominal 96 MHz (~122.3/114.6 us), both longer than one
  115200-8N1 byte (~86.8 us). TIM11 NVIC priority 0 can delay
  RXNE IRQ at priority 8. This remains a causal **hypothesis**, not
  a measured proof of when RXNE was delayed.
- Moved ten diagnostic-only EMA and boxcar calculations out of TIM11:
  1-ms ISR now enqueues signed left/right count deltas in a static
  256-slot SPSC ring (255 effective slots); main processes maximum
  12 ticks each iteration and up to 32 at stage telemetry boundaries.
  Production Encoder raw counts and `SPEED_LPF_ALPHA=0.30f`
  are unchanged.
- UART PING parser executes before unchanged 750-ms sweep lease
  enforcement. No watchdog timeout inflation, UART baud/NVIC rewrite,
  Motor Driver changes or MPU speed policy changes.
- Per-second `SYS_AQ` records accepted/consumed/overflow/backlog/
  stage edge alignment; hardware PASS requires zero `lost` and
  zero `edge`. Host retains these in raw/CSV and reports.
- Native regression extended to compile **both** regular Encoder and
  diagnostic Encoder source and exercise FIFO overflow, delayed
  consumer, bounded service and 10k quadrature updates.
  Host audit/diagnostic builds/production build are validated by
  CI; **real TIM11 runtime reduction and UART zero-ORE are NOT
  yet hardware-qualified.**
- Motor-OFF-only next test (physically disconnect VM):
  `python tools/system_uart_pipeline.py --port COM7 --flash --encoder-telemetry`.
  Inspect `SYS_T.encmaxcy`, `SYS_UR.ore`, `SYS_AQ`,
  and firmware heartbeat before considering any live motor sweep.
- Full protocol: `docs/encoder/ALPHA_AB_I2C_MULTIDIAG_20261020.md`.

### 2026-10-20 — P0→P3 sequential Encoder qualification (source/CI qualified; physical pending)

- Added `tools/encoder_p0_p3_pipeline.py` as **one gated command**: offline/native
  tests + capped profile build, **P0 Motor-OFF** real TIM11/Encoder/FIFO/UART
  acceptance, **P1 12-stage LEFT/RIGHT/BOTH 0–30%** motor response,
  **P2 original 33+33-stage 0–100%** OFF/ON benchmark, **P3 ten-alpha** A/B
  shortlist (no PID/production alpha modifications).
- New `integration_diag_encoder_motor_on_limited_30_96m` uses a compile-time
  `SWEEP_STEPS_PER_GROUP=4` vs default 11, is motor-ON/Encoder-diagnostic
  only, and never emits duty above 30%. `CMD_STATUS.max_pwm/total` is
  checked before START; host halts on wrong profile.
- Before flashing ANY motor-ON firmware, the OFF phase must PASS its 33
  normal health gates *and* measured Encoder TIM11 max under 2,000 cycles.
  P1 must then PASS all 12 stages, zero UART RX/TX faults, no heartbeat
  degradation, zero FIFO loss/edge and sensor/clock/watchdog faults.
- P2 full-range is enabled **only after P0/P1**, and requires the operator's
  explicit `--fixture-ready --independent-vm-cutoff --allow-100-percent`
  acknowledgement. This is a real 100%-PWM test after limited gate, not
  automatically physically safe.
- P3 is an **open-loop 20-ms count-proxy** recommendation from the P2
  `792/792` ten-alpha shadow metrics and per-wheel rank consensus. It
  intentionally **does not** alter `SPEED_LPF_ALPHA=0.30` or PID
  coefficients without a separate closed-loop validation.
- Per-step logs, raw UART, shadow CSV, summary, shortlist and attempted
  motor-OFF firmware restoration are saved under a new
  `results/encoder_p0_p3_YYYYMMDD_HHMMSS` directory.
- CI run `39360810947` verified host/orchestrator tests, limited-profile
  build and production build; motor integration workflow `39360810939`
  verified native state-machine tests. **No physical P1/P2 rerun is
  claimed by these checks.**
- Operational protocol: `docs/encoder/ENCODER_P0_P3_SEQUENTIAL_20261020.md`.

### 2026-10-23 — Final Encoder EMA test uses a TRUE diagnostic closed-loop speed PID

- Audited `src/motion.c`: existing Motion PID controls heading and turn,
  not wheel speed; prior PWM/alpha P0–P3 comparison was open-loop.
  Treating the old A/B score as final PID speed proof would be incorrect.
- Added three strictly isolated opt-in builds `speed_pid_alpha_008_96m`,
  `speed_pid_alpha_010_96m`, `speed_pid_alpha_030_96m` with the same
  `PID_Compute`, fixed exploratory gains Kp 0.050 / Ki 0.080 / Kd 0,
  10ms main-context speed control and 800/1600/2400 PPS targets.
  Firmware limits commanded PWM to 30%, retains 750ms PING/STOP/FAULT
  sticky lock, Motor Driver 300ms lease and MPU/TIM11/I2C safety.
- Diagnostic-only compile-time Encoder `SPEED_LPF_ALPHA` is 0.08, 0.10
  or 0.30; **production remains 0.30** and its heading/turn PID code
  and gains are untouched.
- `tools/speed_pid_final_pipeline.py`: 3 counterbalanced repeats each,
  9 total supervised real closed-loop runs. Per-run exact STM32
  `CMD_PIDCFG` firmware alpha/gains/PWM ceiling validation before
  `START`, 20Hz `SYS_PID` target/EMA/50ms count-delta/commanded+applied
  PWM, strict UART/TIM11/heartbeat/Encoder stage gating, independent
  motor power cutoff prompts before/after each firmware flash.
- Decision based on fixed normalized tracking MAE, overshoot, settling
  and ripple metrics. Requires >=5% score advantage and winning >=2/3
  repeats, otherwise `INCONCLUSIVE`. No automatic production update.
  This test cannot establish external shaft RPM or traction under load.
- Offline CI tests and builds pass in Encoder Actions run `39989165294`;
  **new 9-run physical trial NOT yet performed**. Source audit,
  protocol and commands: `docs/encoder/CLOSED_LOOP_SPEED_PID_FINAL_20261023.md`.


### Flash map 5×5/16×16 USART1 / WebBLE diagnostic

Source added: dedicated motor-locked `flash_map_diag_96m` profile, deterministic fake maps, UART `FM_*` read/write/read-back telemetry, BLE `MAPCFG/MAPROW/MAPEND` auto-size and CRC32 gate, serial operator pipeline. Write requires `SAVE N CONFIRM`, no sector erase or boot-time writes. On-board Flash/JDY-33 tests remain pending; see `docs/system_debug/FLASH_MAP_WEB_PIPELINE.md`.

### 2026-10-24 — Encoder acceptance on lifted-wheel fixture; production EMA selected

- **Accepted on fixture:** Encoder 1kHz sampling/counts/PPS estimate and
  bounded TIM11 integration, based on `results/speed_pid_final_20261024_003343`.
  9/9 live closed-loop speed-PID diagnostic runs PASS; 12/12 stages each;
  zero hardware UART, TIM11-gap and loss-of-link faults; P0 Motor-OFF PASS.
- **Engineering selection:** default `src/encoder.c` production
  `SPEED_LPF_ALPHA=0.10f` (previously 0.30f). Retain the three isolated
  A/B diagnostic overrides 0.08, 0.10, 0.30; no production wheel-speed
  PID has been implemented or tuned here.
- Original score: 0.10=0.03224, 0.08=0.03270, 0.30=0.03383.
  The best-vs-runner-up margin is **1.41%, below the predefined 5%**:
  machine decision correctly remains `INCONCLUSIVE`.
  Thus acceptance covers Encoder operation, **not proof of a
  unique EMA optimum**; alpha 0.10 is an explicit engineering choice.
- Bench raised-wheel scope only: ground-distance metrology, slip,
  production motion control and loaded validation still pending.
  Follow full acceptance record
  `docs/encoder/ENCODER_ACCEPTANCE_20261024.md`.

## 2026-10-24 — BLE USART2 one-shot profiler (software handoff; hardware PENDING)

- Created isolated `BLE_PROFILE_DIAG` builds and a one-command `tools/ble_full_pipeline.py` harness on feature branch. The host connects JDY-33 directly by Bleak FFE1, runs 18 packet/rate tests at 115200, six at 38400, and optionally six during a guarded 30%-PWM real 10ms speed-PID integration sweep. It restores the motor-locked image after automated bench phases.
- USART2 PA2/PA3 now accepts/rejects complete TX frames atomically, receives PA3 using RXNE interrupt ring and counts TX queue, hardware errors and ISR cycles. Historical production BLE debug remains text, 10 Hz. TIM11 runtime histogram is diagnostic-only.
- **No real BLE hardware log or CPU/latency qualification yet.** GitHub CI/Python synthetic tests do not establish real over-air performance; DMA1 Stream6 conflicts with I2C1_TX and is deliberately not changed. The browser text Web Console does not parse this binary protocol. See [BLE one-shot procedure](docs/system_debug/BLE_ONE_SHOT_PIPELINE_20261024.md).
- Motor-ON phase remains optional and requires explicit `--motor-on --fixture-ready --independent-vm-cutoff --allow-30-percent`, supervised lifted wheels, separate VM cutoff, and real BLE heartbeat. Do not run free-moving tests using the attached ST-Link multi-flash procedure.


### 2026-10-24 — Cleanup of completed host debug tooling

By user request, all 33 files in `tools/` were retired from the
active `giomuadongbac` branch. The full pre-cleanup state is preserved at
`archive/debug-tools-precleanup-20261024`. The `results/` logs and data are **unchanged**.
The functioning JDY-33 5x5/16x16 WebBLE map viewer is retained
unchanged at `web/ble_debug_console.html`, the independent native C
regression runners are moved to `tests/regression/` and the Web map
contract check to `tests/web/`. The 6 legacy debug CI workflows were
replaced by a single regression and firmware-build workflow. The
production `alpha=0.10` Encoder estimator, hardware drivers, Flash
storage map APIs and optional diagnostic firmware profiles were not
modified. Historical commands under `tools/` no longer execute in
the active branch; retrieve them from the archive as needed.


### Phục hồi pipeline map Flash theo yêu cầu người dùng (2026-10-24)

`tools/flash_map_pipeline.py` đã được lấy lại từ `archive/debug-tools-precleanup-20261024` về `giomuadongbac`, còn giao diện BLE vẫn ở `web/ble_debug_console.html`, test chạy ở `tests/regression/flash_map_protocol_test.py`. Pipeline mặc định chỉ preview RAM/đọc Flash; ghi thử yêu cầu `--write-size`, `--allow-flash-write` và `--backup-confirmed`. Việc kiểm thử UART/BLE/Flash trên MCU thực tế vẫn chưa nghiệm thu. Các tool debug khác vẫn ở archive.

### 2026-10-24 — Full debug tool suite restored at user request

- 33/33 host files under `tools/` are present again on `giomuadongbac`, from immutable `archive/debug-tools-precleanup-20261024`. The initial two Flash-map-related files were preserved, and the remaining 31 were restored by PR #8. The previous cleanup entries above are historical; the statement that only Flash-map is restored is superseded.
- Available pipelines include `tools/ble_full_pipeline.py`, `tools/system_uart_pipeline.py`, `tools/speed_pid_final_pipeline.py`, `tools/flash_map_pipeline.py`, encoder/IR benchmarks and host tests. Production firmware, IR OLED changes, current WebBLE viewer, newer regression tests, CI and historical results have not been reverted.
- This is a source restoration; **no real BLE/STM32 qualification** has been performed by the restoration itself. Follow each benchmark's hardware safety preconditions.

## Bàn giao OLED / dọn tool trùng lặp — 24/10/2026

- **Chốt nghiệm thu phạm vi đã đo:** OLED ↔ MPU6050 trên một I2C1, motor **LOCKED**, OFF 15 s + ON 15 s, `results/oled_mpu_20261024_082616/`: pipeline verdict PASS 17/17 checks; TIM11 đúng 1000 Hz, gyro -0,73% (1000 → 992,73 Hz), OLED 1056/1056 DMA TX thành công, 73 frames, max TX 161 µs; không có lỗi bus, DMA, MPU, mất chu kỳ hay stale gyro. Giữ nguyên cả log FAIL các lần trước để truy vết.
- **Chưa nghiệm thu ngoài phạm vi:** độ đúng trực quan ký tự/pixel SSD1306, nhiễu motor đang chạy, chạy bền nhiều giờ, dạng sóng điện, UI API/menu và OLED production (vẫn disabled); không gộp các hạng mục này vào PASS.
- **Dọn thừa theo yêu cầu:** xóa tám bản sao trùng/đã thay thế (`tools/ble_debug_console.html`, `tools/test_ble_map_web.js`, và sáu native test có sẵn bản chuẩn ở `tests/regression/`). Chuyển đường dẫn gọi ở hai pipeline cũ sang `tests/regression/`; cập nhật docs/workflow. Còn **26 file** trong `tools/` tính cả `README.md`. Các pipeline riêng cho OLED, Flash, BLE, motor, encoder, PID, IR, UART và toàn bộ `results/` giữ nguyên; bản đầy đủ có ở nhánh `archive/debug-tools-precleanup-20261024`.

## 2026-10-26 — OLED System Test (source + CI ready; hardware PENDING)

- Opt-in profile `system_test_96m`: `src/system_test.c` and `include/system_test.h`,
  reused shared-I2C OLED, MPU6050, 1kHz TIM11, RC3 Motor, encoder.
- Three PA0 menu modes: turn +90°, +180° (IMU yaw PID, encoder not used as angle feedback)
  and straight 200 mm (IMU heading PID plus encoder distance P feedback).
- **Test-only geometry** radius=34mm and 1430 decoded counts/rev; expected
  encoder mean 1338.79 counts for 200mm. Production `WHEEL_DIAMETER_MM=35`
  remains unchanged. Physically confirm wheel radius and decoded CPR before tests.
- Two separate long-press-release actions required: MENU -> READY -> RUN;
  any PA0 press while running stops from TIM11; UART 'S' stops only, cannot start.
  Motor outputs locked between tests; 26% maximum commanded PWM; gyro
  freshness check <=3ms, test timeout and fault locking.
- Uses `OLED_SharedService` outside TIM11; no blocking OLED rendering during
  sensor acquisition. If OLED unavailable / bus below 300kHz, arming denied.
- Software build **PASS** in GitHub Actions run 40347581084 (commit `0efdf92c`);
  a subsequent safety check guards IMU NaN and one-wheel encoder stall.
  Physical motor-on, OLED coexistence, yaw sign, position accuracy, stop latency,
  loaded VM/duty and repeatability **not yet measured**.
- Documentation: [System Test OLED](docs/system_debug/SYSTEM_TEST_OLED_20261026.md).

## 2026-10-26 — Headless PA0 System Test (replaces OLED mode for `system_test_96m`)

- User hardware reported repeated `SSD1306_NOT_FOUND` / `IR_OLED oled=0`.
  The opt-in system test no longer initializes OLED or requires a display.
- Single >=40ms PA0 press-release triggers one run after MPU calibration and
  fresh gyro snapshot. Success advances 90° -> 180° -> 200mm; fault/STOP retries
  the same mode. Any PA0 press during RUN locks motor in 1kHz TIM11; UART1 `S`
  stops but never starts motors. Boot-held / pre-calibration buttons cannot arm.
- UART1 PA9/PA10 115200 sends `ST,CAL`, `ST,READY`, `ST,START`,
  ~20Hz `ST_DATA`, `ST,RESULT`, and `ST,READY_NEXT`.
- IMU sample freshness <=3ms and successful nonblocking calibration are required.
  Earlier user logs displayed `cal=0` even after 40 seconds: this needs separate
  hardware inspection before attempting any live motor test.
- Wheel radius=34mm, 1430 decoded counts/rev only in test module.
  PID gains, real motion, stop behavior and geometric accuracy **UNVERIFIED**.
- See [headless PA0 protocol](docs/system_debug/SYSTEM_TEST_OLED_20261026.md).

## 2026-10-26 — Isolated Turn PID pipeline (bench/floor acceptance PENDING)

- New `turn_pid_diag_96m` firmware: gyro-only 90°/180° turn, without OLED,
  selectable BASE/FAST initial profiles via UART (selection never starts motor),
  physical PA0-only start and 1kHz PA0 stop; requires fresh calibrated MPU.
- Rate trajectory (outer angle P, bounded angular velocity + braking envelope,
  gyro rate PI Kp with Ki=0 initial, feedforward), hard 260/300 permille caps.
  During stop, motors lock; 800ms inertial coast trace is logged.
- `tools/turn_pid_pipeline.py` captures 50Hz production-timestamped
  `TP,D` records, raw UART, per-run CSV/plots, summaries for overshoot,
  10-90 rise, settlement, peak rate, coast drift and telemetry drops.
  Synthetic host tests `tools/test_turn_pid_pipeline.py`.
- No physical motor-on acceptance yet. Hardware caution: prior logs showed
  MPU `cal=0` persisting; `TP,CAL_OK` is required or PA0 cannot start.

- Turn logger follow-up: hardware-stop fallback allows result emission
  if MPU loses samples during 800ms post-stop coast. Session ZIP contains
  all raw CSV, plots, per-run summary and group mean/SD. Isolated firmware
  remains physically UNTESTED.

## 2026-10-27 — MPU gyro actual fresh-publish timing in turn qualification

Added MCU-windowed 1Hz reporting of distinct published gyro snapshots and
completion-time gaps during PA0 90/180-turn tests. This measures observed
post-I2C publication frequency, **not the MPU internal nominal 1kHz rate**.
Tracks gyro sequence gaps, DATA_RDY not-ready, I2C errors, last-sample age,
>1.5/>2ms timing gaps; no controller gain or motor cap changes.
Host serial parser appends `imu_windows.csv` to each run folder and
frequency, timing jitter and age statistics to summary/ZIP, backwards
compatible with old turn traces.

## 2026-10-27 — Phase 1+2 turn-tuning implementation (hardware validation pending)

Latest prior BASE run in `results/turn_pid_20261027_005104`: three DONE
90deg trials, mean stop 1.660s, mean final error 1.793deg; actual published
MPU gyro ~999.728 Hz, no I2C errors, commanded PWM well below cap.
Implemented opt-in `--mode motor` physical PA0 open-loop PWM pulse sweep
(7..26% in 6 short stages) with applied motor PWM and encoder speed logs.
Added opt-in `--profile tuned` (initial 35% cap), angular velocity
feedforward/stiction blending, predictive angular-rate braking, bounded
near-target stall corrective pulses, tighter safety guard; BASE and FAST
held fixed for comparison. Host keeps rev1/rev2 raw trace compatibility,
adds phase-1 stage metrics and excludes PA0_STOP from turn means.
CI compiles/tests only; no hardware-on validation of the new modes yet.

## 2026-10-27 — Real motor + TUNED log diagnosis and SMOOTH v4 pilot

New pushed results: `011355` motor sweeps all ANGLE_LIMIT near 75deg
under 6 PWM stages; `011451` single TUNED 90deg DONE; `011550`
three TUNED DONE trials mean 1.382s, final heading within +/-2deg.
Observed late jerk traced to stage=6 150permille kick after gyro stalls
around 86.5..87.3deg, followed by reverse PWM -130..-142 despite angle
being near 90deg. v4 SMOOTH opt-in profile removes that kick/reverse,
uses bounded forward terminal approach then motor neutral/coast inside
+/-2deg, logs terminal dwell and reversals and fails on excess overshoot
or >420ms near-target stall. Expanded speed ref 230deg/s under 35% cap;
not physically qualified. Motor sweep shortened to 100ms on/150ms neutral
to reduce prior +65deg cumulative-angle aborts. Existing BASE/FAST/TUNED
benchmarks remain unchanged.
