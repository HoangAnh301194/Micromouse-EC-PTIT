# Tổng hợp mốc Inverse Dynamics Feedforward + PI + `vm_comp` (23/12/2026)

**Nhánh:** `phys-modeling`  
**Phần cứng:** STM32F411CEU6 (`96 MHz`), 2 × GA12-N20 `1500 RPM` (~9.6:1), TB6612FNG (`30 kHz`), encoder từ Hall `269 PPR` (`D = 34 mm`, `B = 84 mm`, `0.397079 mm/count`), MPU6050 (`yaw_cd` / `gz_dps`), đo `VM` qua cầu phân áp `PA7` (`10 kΩ / 4.7 kΩ`).  
**Mục tiêu mốc:** Xây dựng và xác thực trên sàn thật tầng điều khiển ngược **opt-in** theo kiến trúc Type6 (pure-C, đơn vị SI) trước khi ghép lên tầng điều khiển trên (Position / Heading / TurnArc / IR Wall PID).

---

## 1. Kiến trúc & Mã nguồn
- [include/vm_comp.h](../../include/vm_comp.h) / [src/vm_comp.c](../../src/vm_comp.c):
  - Bộ lọc EMA `α = 0.05` kiểu Type6 (`τ ≈ 19.5 ms`), kiểm tra dải `5.0..9.5 V` + tuổi mẫu `50 ms`, fallback `nominal_v = 7.40 V`.
  - `VMComp_VoltageToPwm(u, VM)` = $1000 \cdot \operatorname{sat}(u / V_M, -1, 1)$ kèm guard `NaN`/`Inf`/`<= 0`.
  - `VMComp_AvailableFeedbackV(VM, u_ff_l, u_ff_r)` tính headroom anti-windup.
- [include/inverse_dynamics_ctrl.h](../../include/inverse_dynamics_ctrl.h) / [src/inverse_dynamics_ctrl.c](../../src/inverse_dynamics_ctrl.c):
  - Hệ SI xuyên suốt (`m, s, rad, V`); quy ước dấu đã xác thực: `+v` tiến, `+ω` CCW (`u_r = u_long + u_yaw`, `u_l = u_long - u_yaw`).
  - Tham số khởi tạo & tinh chỉnh thực nghiệm:
    - Dọc: `kS_long = 0.30 V` *(tăng từ `0.24 V` sau đợt A/B)*, `kV_wheel = 0.03509 V·s/rad`, `kA_long = 0.01204 V·s²/rad` *(đã gộp `η_app ≈ 63–65%`)*, làm mượt `tanh(v / 0.04)`.
    - Quay: `kS_yaw = 0.459 V`, `kA_yaw = 0.01857 V·s²/rad`, làm mượt `tanh(ω / 0.50)`.
    - PI dọc & quay: `kp_v = 3.0, ki_v = 16.0`, `kp_w = 0.35, ki_w = 2.00` *(có anti-windup headroom & mixer ưu tiên quyền quay yaw)*.
- [src/motor_load_test.c](../../src/motor_load_test.c): bổ sung `MTEST_MODE_HR_INVDYN = 16U` (`v16`) lưu đệm RAM `1 kHz` (`hr_buf[1200]`), hỗ trợ `wheel=1` (`FF-only`) và `wheel=0` (`FF+PI+VM`).
- Công cụ test & regression: [inverse_dynamics_native_test.py](../../tests/regression/inverse_dynamics_native_test.py), [vm_comp_native_test.py](../../tests/regression/vm_comp_native_test.py), [test_invdyn_1khz.py](../../tools/test_invdyn_1khz.py), [test_invdyn_curved.py](../../tools/test_invdyn_curved.py).

---

## 2. Kết quả thực nghiệm trên sàn thật (`26` file CSV `1 kHz`, toàn bộ `DONE`)

### 2.1. Đợt 1 — So sánh A/B `FF-only` vs `FF + PI + VM` (`kS_long=0.24, kp_v=2.0, kp_w=0.25`)
Nguồn: [results/invdyn_test_1khz_20261223/summary.json](../../results/invdyn_test_1khz_20261223/summary.json) *(lý thuyết: `270.0 mm` / `±216.0°`)*.

| Bài thử | Quãng đường / Góc thực | `yaw` cuối | `v_RMSE` | `w_RMSE` | `peakPWM` | `VM` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `ID_FWD_FF_ONLY` | `(237.9, 227.1) mm` (`86%`) | `-9.24°` | `52.8 mm/s` | `21.8 °/s` | `368` | `7.58 → 7.48 V` |
| `ID_FWD_FF_PI` | `(253.3, 253.7) mm` (`94%`) | **`-1.23°`** | **`30.0 mm/s`** | **`5.6 °/s`** | `389` | `7.57 → 7.49 V` |
| `ID_REV_FF_ONLY` | `(-230.3, -230.7) mm` (`85%`) | `-1.04°` | `61.2 mm/s` | `6.0 °/s` | `368` | `7.57 → 7.50 V` |
| `ID_REV_FF_PI` | `(-251.0, -249.8) mm` (`93%`) | **`+0.26°`** | **`32.8 mm/s`** | `7.3 °/s` | `378` | `7.57 → 7.49 V` |
| `ID_PIV_CCW_FF_ONLY` | `+227.19°` | — | `16.8 mm/s` | `37.4 °/s` | `211` | `7.57 → 7.53 V` |
| `ID_PIV_CCW_FF_PI` | **`+214.16°`** (`-1.84°`) | — | **`11.4 mm/s`** | **`20.3 °/s`** | `208` | `7.56 → 7.53 V` |
| `ID_PIV_CW_FF_ONLY` | `-208.48°` | — | `12.2 mm/s` | `22.6 °/s` | `211` | `7.56 → 7.53 V` |
| `ID_PIV_CW_FF_PI` | **`-212.70°`** (`+3.30°`) | — | **`10.1 mm/s`** | **`14.7 °/s`** | `215` | `7.56 → 7.53 V` |

### 2.2. Đợt 2 — Sau tinh chỉnh & tốc độ cao (`kS_long=0.30, kp_v=3.0, ki_v=16.0, kp_w=0.35, ki_w=2.00`)
Nguồn: [results/invdyn_test_hs_20261223/summary.json](../../results/invdyn_test_hs_20261223/summary.json).

| Bài chạy | Lý thuyết | Thực tế `(L, R)` / Góc | `yaw` cuối | `v_RMSE` | `w_RMSE` | `peakPWM` | `VM` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `HS_FWD_450_PI` | `270.0 mm` | **`(258.9, 258.9) mm`** | `-1.05°` | **`25.9 mm/s`** | `6.4 °/s` | `409` | `7.54 → 7.45 V` |
| `HS_REV_450_PI` | `-270.0 mm` | **`(-256.5, -256.5) mm`** | **`-0.20°`** | **`29.1 mm/s`** | `6.2 °/s` | `398` | `7.54 → 7.45 V` |
| `HS_FWD_700_PI` | `315.0 mm` | `(302.6, 301.0) mm` | `-7.13°` | `41.9 mm/s` | `19.3 °/s` | `635` | `7.53 → 7.36 V` |
| `HS_REV_700_PI` | `-315.0 mm` | `(-303.4, -295.8) mm` | `-0.47°` | `51.1 mm/s` | `9.9 °/s` | `574` | `7.53 → 7.38 V` |
| `HS_FWD_900_PI` (`5.0 m/s²`) | `342.0 mm` | `(305.8, 343.1) mm` | **`-2.63°`** | `69.7 mm/s` | `37.1 °/s` | `826` | `7.53 → 7.27 V` |
| `HS_REV_900_PI` (`5.0 m/s²`) | `-342.0 mm` | `(-330.8, -311.3) mm` | `-3.34°` | `95.7 mm/s` | `40.5 °/s` | `778` | `7.53 → 7.28 V` |
| `HS_PIV_CCW_540_PI` | `+280.8°` | **`+281.41°`** (`+0.61°`) | — | `14.3 mm/s` | `28.1 °/s` | `292` | `7.53 → 7.47 V` |
| `HS_PIV_CW_540_PI` | `-280.8°` | `-277.61°` (`+3.19°`) | — | `10.2 mm/s` | `16.4 °/s` | `296` | `7.53 → 7.48 V` |
| `HS_PIV_CCW_720_PI` | `+302.4°` | **`+302.66°`** (`+0.26°`) | — | `14.3 mm/s` | `36.2 °/s` | `371` | `7.53 → 7.46 V` |
| `HS_PIV_CW_720_PI` | `-302.4°` | `-300.06°` (`+2.34°`) | — | `11.3 mm/s` | `29.9 °/s` | `374` | `7.53 → 7.46 V` |

### 2.3. Đợt 3 — Cung tròn ghép đồng thời `v ≠ 0` và `ω ≠ 0` (Phase 2.3)
Nguồn: [results/invdyn_curved_1khz_20261223/summary.json](../../results/invdyn_curved_1khz_20261223/summary.json).

| Bài chạy | `R_thực / R_đặt` (mm) | `a_lat` (`v·ω`) | `yaw` IMU *(enc, tỉ số)* | `v_RMSE` | `w_RMSE` | `peakPWM` | `VM` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `CV_CIR_R12_CCW_SLOW` | `112.9 / 120.0` | `0.78 m/s²` | `+157.3°` *(150.1°, `1.048`)* | `17.3 mm/s` | `108.7 °/s`* | `400` | `7.52 → 7.46 V` |
| `CV_CIR_R12_CW_SLOW` | `113.2 / 120.0` | `0.80 m/s²` | `-156.6°` *(-147.9°, `1.059`)* | `23.1 mm/s` | `24.5 °/s` | `383` | `7.52 → 7.46 V` |
| `CV_CIR_R12_CCW_MED` | `113.3 / 120.0` | `1.78 m/s²` | `+229.9°` *(223.7°, `1.027`)* | `27.4 mm/s` | `23.3 °/s` | `567` | `7.52 → 7.41 V` |
| `CV_CIR_R12_CW_MED` | `114.0 / 120.0` | `1.77 m/s²` | `-232.4°` *(-221.3°, `1.050`)* | `26.2 mm/s` | `27.8 °/s` | `526` | `7.52 → 7.41 V` |
| `CV_CIR_R10_CCW_FAST` | `95.1 / 100.0` | `3.10 m/s²` | `+301.1°` *(304.4°, `0.989`)* | `32.7 mm/s` | `39.8 °/s` | `704` | `7.52 → 7.37 V` |
| `CV_CIR_R10_CW_FAST` | `94.8 / 100.0` | `3.08 m/s²` | `-303.3°` *(-285.7°, `1.062`)* | `30.2 mm/s` | `35.3 °/s` | `644` | `7.52 → 7.37 V` |
| `CV_CIR_R14_CCW_FAST` | `124.9 / 140.0` | `3.15 m/s²` | `+257.2°` *(276.0°, **`0.932`**)* | `42.9 mm/s` | `63.5 °/s` | `793` | `7.52 → 7.32 V` |
| `CV_CIR_R14_CW_FAST` | `133.0 / 140.0` | `3.08 m/s²` | `-258.5°` *(-238.3°, **`1.085`**)* | `35.0 mm/s` | `35.6 °/s` | `685` | `7.51 → 7.34 V` |

*\* `CV_CIR_R12_CCW_SLOW` có 1 mẫu `yaw_cd = 0` bị lỗi truyền ở `t = 274 ms` làm đạo hàm vọt; các tick còn lại tương đương `CW_SLOW`.*

---

## 3. Ưu điểm đã xác thực
1. **Kiến trúc chuẩn, gọn và an toàn:** tách bạch rõ tầng mô hình điện cơ (SI, `Volt`) và tầng bù pin `vm_comp` (EMA + guard dải/tuổi mẫu + fallback + anti-windup headroom + yaw-priority mixer), không làm xáo trộn `Mode 2..5` hay `src/motor.c`.
2. **Độ chính xác Feedforward cao ngay từ lần chạy đầu:** chỉ riêng `FF-only` đã đạt `85–86%` quãng đường thẳng và `95–97%` góc xoay; không sai dấu ở bất kỳ trục nào.
3. **Bám tốc độ & giữ hướng rất tốt ở cả tốc độ cao:**
   - Ở `0.45 m/s`: 2 bánh bằng nhau tuyệt đối (`258.9 == 258.9 mm`, `yaw = -1.05° / -0.20°`).
   - Ở `0.90 m/s` (`5.0 m/s²`, `peakPWM = 826`): vẫn giữ `yaw = -2.63°` (cải thiện **`18.7×`** so với hở vòng `-49.16°` ở Phase 2).
   - Ở xoay tại chỗ `540°/s` và `720°/s` *(chưa có vòng ngoài giữ góc)*: lệch góc cuối chỉ **`+0.26° .. +3.19°`**.
4. **Cua tròn đối xứng tốt:** ở `a_lat ≤ 1.8 m/s²`, bán kính CCW và CW lệch nhau chỉ `0.3–0.7 mm`.
5. **Xác minh đa lớp rõ ràng:**
   - *Native C Unit Test (`-std=c11 -Wall -Wextra -Werror`):* `PASS` (`vm_comp_native_test.py`, `inverse_dynamics_native_test.py`).
   - *PlatformIO Build & Flash:* `mode_menu_96m` (`96,456 B` RAM / `182,976 B` Flash) & `genericSTM32F411CE` **SUCCESS**, đã nạp **`Verified OK`**.
   - *Thực nghiệm sàn thật `1 kHz`:* `26/26 DONE`.

---

## 4. Hạn chế còn tồn đọng & Lưu ý khi ghép lên tầng trên
1. **`kS_yaw` hơi dư lực khi xe vừa tiến vừa cua:** bán kính thực ở các bài cung tròn luôn gắt hơn tham chiếu `~5%` (`113/120`, `95/100`) do `kS_yaw = 0.459 V` đo từ bài xoay tại chỗ. Nên giảm nhẹ `kS_yaw` khi `|v| > 0.1 m/s` hoặc để Heading/TurnArc PID tầng trên bù nốt.
2. **Ngưỡng trượt bánh trên sàn hiện tại:**
   - Gia tốc dọc nên giới hạn **`a_long ≤ 3.0–3.5 m/s²`** *(tại `5.0 m/s²` hai bánh lệch `305.8 vs 343.1 mm`)*.
   - Gia tốc hướng tâm nên giới hạn **`a_lat = v·ω ≤ 2.5–2.8 m/s²`** *(tại `3.1 m/s²` tỉ số `IMU/Enc` giãn ra `0.932 / 1.085`)*.
3. **Bất đối xứng Tiến/Lùi (`~12–15%`):** vẫn tồn tại ở cơ khí/trọng tâm; vòng kín Gyro PI đang kiểm soát tốt nhưng cần lưu ý khi tune `TurnArc` / `Speedrun`.
4. **Tham số vật lý còn gộp tổn hao tổng hợp `η_app`:** `kA_long` và `kA_yaw` là hệ số **hữu hiệu**, chưa tách riêng hiệu suất hộp số (`η_app ≈ 63–65%` so với cân thực `119 g`), sụt áp cầu H hay chổi than; không có cảm biến dòng điện hay đo vị trí ngoài độc lập.
5. **Chưa tích hợp vào `Mode 2..5` & chưa có vòng ngoài Position/Heading cho `v16`:** module mới chạy ở chế độ opt-in test (`v16`); quãng đường thẳng `0.45 m/s` còn hụt `~11 mm` (`259 vs 270 mm`) và chưa test đường cong biến thiên liên tục (Elip / S-curve / `SS90E/F` tích hợp).
6. **Giới hạn telemetry `v16`:** `yaw_cd` trong `motor_load_test.c` bị kẹp `±320.0°` và có thể dính 1 mẫu lỗi truyền Bluetooth SPP (đã thấy 1 lần trong `CV_CIR_R12_CCW_SLOW` tại `t = 274 ms`).

---

## 5. Kết luận mốc
Tầng **Inverse Dynamics Feedforward + PI + `vm_comp`** đã đạt độ chính xác và độ ổn định đủ tốt để **chốt mốc** và chuyển sang **tầng điều khiển trên** (Distance/Position PID, Heading/Angle PID, TurnArc, IR Wall Centering & Front Align).
