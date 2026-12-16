# Báo cáo Nghiên cứu Phase 1: Physics-Based Motor System Identification

**Repository:** `HoangAnh301194/Micromouse-EC-PTIT` · **Branch:** `phys-modeling` · **Ngày:** 2026-12-17  
**Điều kiện thử nghiệm:** Bánh xe nhấc khỏi sàn, nguồn Pin 2S (`VM` đo `1 kHz` tại `PA7`), `T_s = 1 ms` (`1 kHz`).

---

## 1. Executive Summary
Mô hình lai **Hybrid Powered/Coast Coulomb–Viscous (`M3`)** đã được nhận dạng thành công bằng Output-Error Optimization trên dữ liệu tích lũy encoder thô (`269 PPR`) ở `1 kHz`, không dùng giá trị `pps` đã lọc EMA để tránh lệch hằng số thời gian `9.5 ms`.
- **Độ chính xác kiểm chứng độc lập:** trên `T2` (không dùng trong tập `T1`), `NRMSE = 0.554%` (Trái) / `0.528%` (Phải); sau khi tinh chỉnh trên `T1+T2`, `NRMSE` đạt **`0.518%` (L)** và **`0.497%` (R)**, đồng thời đạt **`0.51% – 0.94%`** trên toàn bộ 6 bài **External Validation Slew Sweep (`SR_1000..SR_5`)** và **`1.12%` / `1.96%`** trên stress-test đảo chiều `T3` và PID 4Q `T4`.
- **Tính đối xứng hai động cơ:** sai khác giữa motor trái và motor phải dưới **`0.3%`** trên mọi tham số động học (`a = 660.7` vs `659.5`, `b = 23.83` vs `23.78`, `Ke = 0.03410 V·s/rad`).

## 2. Hardware Configuration
- **MCU:** STM32F411CEU6 (`96 MHz`), **Driver:** TB6612FNG, **PWM:** `30 kHz` (`TIM2`, active-HIGH, Drive/Short-Brake khi `applied != 0`, Hi-Z khi `Motor_Stop()`).
- **Đo nguồn `VM`:** `PA7` (`ADC1_IN7`), cầu phân áp `10 kΩ / 4.7 kΩ` + tụ `104` (`100 nF`, $R_{th} \approx 3.20\,\text{k}\Omega$, $f_c \approx 498\text{ Hz}$).
- **Encoder & Bánh xe:** `N_enc = 269` count/vòng bánh, $D = 34\text{ mm}$ ($0.3971\text{ mm/count}$, lượng tử vận tốc ở `1 kHz` $\Delta\omega = 23.36\text{ rad/s}$).
- **Điện trở đầu cực đo:** $R_L \approx R_R \approx 12.2\,\Omega$ (bao gồm tiếp xúc chổi than).

## 3. Dataset Description
- **Dataset A (`results/vm_1khz_debug_20261216/`):** `T1_INSTANT_STEP_COAST`, `T2_SLEW20_STEP_COAST`, `T3_INSTANT_REVERSAL`, `T4_PID_TRANSITION` (mỗi file `1200` mẫu, `1.2 s`, `dt = 1 ms` chuẩn xác).
- **Dataset B (`results/vm_slew_sweep_20261216/`):** `SR_1000`, `SR_100`, `SR_50`, `SR_20`, `SR_10`, `SR_5` (`600` mẫu/file).

## 4. Firmware and Measurement Audit
Chi tiết tại [data_audit.md](data_audit.md) và [data_audit.csv](data_audit.csv):
- `pps_l/r` trong CSV là đầu ra bộ lọc EMA `alpha = 0.10` (`tau ≈ 9.5 ms`), còn `cnt_l/r` là **xung thô không lọc**.
- `Motor_Stop()` đưa TB6612FNG về **Hi-Z** ($i \approx 0$); đảo chiều `T3` có **dead-time Hi-Z `30 ms`** (`t = 501..530 ms`).
- Trong `TIM11`, `MTEST_Tick()` cập nhật `target` cho chu kỳ sau nên `pwm_l/r` bắt đầu khác `0` từ `t_ms = 2`.

## 5. Physical Assumptions
1. Động học điện $L\dot{i} \approx 0$ ở thang `1 ms` ($\tau_e = L/R \ll 1\text{ ms}$).
2. Điện áp trung bình đầu cực $u(t) \approx \frac{PWM_{applied}}{1000} V_M(t)$ trong chế độ Drive/Short-Brake.
3. Hộp số lý tưởng khi quy đổi về trục bánh ($K_{t,w} = K_{e,w}$ trong hệ SI).
4. Toàn bộ tham số quán tính/ma sát phản ánh **trạng thái bánh nhấc khỏi sàn**, chưa có quán tính tịnh tiến thân robot.

## 6. Mathematical Model Derivation
- **Powered:** $\dot\omega = a u - b\omega - c\operatorname{sgn}(\omega)$, với $a = \frac{K_t}{RJ},\; b = \frac{B}{J} + \frac{K_t K_e}{RJ},\; c = \frac{\tau_c}{J}$.
- **Hi-Z Coast ($i \approx 0$):** $\dot\omega = -p\omega - q\operatorname{sgn}(\omega)$, với $p = \frac{B}{J},\; q = \frac{\tau_c}{J}$, có khóa stiction khi $\omega \to 0$.
- **Hybrid `M3`:** chuyển mạch theo `state = (|PWM_applied| > 0)`.

## 7. Data Preprocessing
- Quy đổi SI: $\theta_w = \frac{2\pi}{269} n$, $\omega_w = \frac{2\pi}{269} PPS$, $u = \frac{PWM_{applied}}{1000} V_M$.
- Fit nhận dạng trực tiếp trên góc tích lũy $\theta(t)$ để loại bỏ nhiễu lượng tử hóa $\Delta\omega = 23.36\text{ rad/s}$ và độ trễ EMA `0.10`.
- Dữ liệu SI đã xử lý được lưu trong `processed_data/`.

## 8. Coast Identification (`TASK 4`)
Fit trên đoạn Hi-Z (`t = 602..1200 ms`) bằng nghiệm giải tích và tối ưu Output-Error cùng `w0` từng đoạn:

| Motor | Test / Cấu trúc | `p` (`1/s`) | `q` (`rad/s²`) | `RMSE` (`rad/s`) | `MAE` (`rad/s`) | `R²` | `corr(p,q)` |
|---|---|---:|---:|---:|---:|---:|---:|
| L | `T1` (CV) | `1.3168` | `150.60` | `1.141` | `0.920` | `0.99951` | `-0.993` |
| L | `T2` (CV) | `1.2681` | `163.29` | `0.941` | `0.704` | `0.99968` | `-0.993` |
| **L** | **`T1+T2` (CV)** | **`1.3000 ± 0.0144`** | **`156.02 ± 1.73`** | **`1.161`** | **`0.949`** | **`0.99951`** | **`-0.993`** |
| L | `T1+T2` (Viscous only) | `2.5923` | `0.00` | `5.572` | `4.501` | `0.98866` | — |
| L | `T1+T2` (Coulomb only) | `0.0000` | `312.86` | `5.932` | `4.659` | `0.98714` | — |
| **R** | **`T1+T2` (CV)** | **`1.2962 ± 0.0149`** | **`156.40 ± 1.80`** | **`1.119`** | **`0.896`** | **`0.99954`** | **`-0.993`** |

Mô hình Coulomb–Viscous giảm `RMSE` gần **5 lần** so với chỉ Viscous hoặc chỉ Coulomb → **cả $B$ và $\tau_c$ đều cần thiết**.

## 9. Powered Identification (`TASK 5`)
- **Unconstrained (`T1+T2`):** `L: a = 660.74 ± 3.02, b = 23.829 ± 0.057, c = 0.00 ± 15.38`; `R: a = 659.51 ± 3.08, b = 23.782 ± 0.058, c = 0.00 ± 15.71`.
- **Physics-constrained ($c = q_{coast} \approx 156\text{ rad/s}^2$):** cho `NRMSE = 0.549% (L) / 0.526% (R)` trên `T2` (gần như tương đương `0.554% / 0.528%` của Unconstrained), chứng tỏ dữ liệu `1000‰` bậc thang không phân biệt được $c$ độc lập với $a\cdot u$ nếu không có các mức PWM thấp.

## 10. Parameter Reconstruction (`TASK 6`, quy về trục bánh xe)
Xem bảng đầy đủ tại [identified_parameters.csv](identified_parameters.csv):

| Tham số | Đơn vị | Motor Trái | Motor Phải | Sai khác | Phân loại | Tin cậy |
|---|---|---:|---:|---:|---|---|
| $R$ | $\Omega$ | `12.2` | `12.2` | `0.00%` | Measured | High |
| $L$ | H | `Not identifiable` | `Not identifiable` | — | Not identifiable | Low |
| $a$ | $\text{rad}/(\text{s}^2\cdot\text{V})$ | `660.74` | `659.51` | `+0.19%` | Identified | High |
| $b$ | $1/\text{s}$ | `23.829` | `23.782` | `+0.20%` | Identified | High |
| $c$ | $\text{rad}/\text{s}^2$ | `0` (unc) / `156.0` (con) | `0` (unc) / `156.4` (con) | `0.00%` | Identified | Medium |
| $p$ | $1/\text{s}$ | `1.3000` | `1.2962` | `+0.29%` | Identified | High |
| $q$ | $\text{rad}/\text{s}^2$ | `156.02` | `156.40` | `-0.24%` | Identified | High |
| $K_{e,w}$ | $\text{V}\cdot\text{s}/\text{rad}$ | `0.03410` | `0.03410` | `0.00%` | Derived under assumptions | High |
| $K_{t,w}$ | $\text{N}\cdot\text{m}/\text{A}$ | `0.03410` | `0.03410` | `0.00%` | Derived ($K_t=K_e$) | Medium |
| $J_w$ | $\text{kg}\cdot\text{m}^2$ | `4.230e-6` | `4.237e-6` | `-0.18%` | Derived ($R, K_t=K_e$) | Medium |
| $B_w$ | $\text{N}\cdot\text{m}\cdot\text{s}/\text{rad}$ | `5.499e-6` | `5.493e-6` | `+0.11%` | Derived | Medium |
| $\tau_{c,w}$ | $\text{N}\cdot\text{m}$ | `0.660 mN·m` | `0.663 mN·m` | `-0.42%` | Derived | Medium |

## 11. Identifiability Analysis (`TASK 6`)
- `a, b, p, q, Ke` nhận dạng chặt (`CI95 < 1.2%`).
- `κ(J) ≈ 10,546` ở bài toán 3 tham số `(a, b, c)` vì `T1/T2` chỉ kích thích ở một biên độ `u ≈ 7.85 V`, làm `c` cộng tuyến với `a·u` (`CI95(c) = ±15.4 rad/s²`).
- Độ nhạy với $R$: $J_w \propto 1/R$ (`±5%` sai số ở $R = 12.2\,\Omega$ kéo $J_w$ dịch `4.03e-6 .. 4.45e-6 kg·m²`).
- Điện cảm $L$ **không thể nhận dạng** ở `1 kHz` do $\tau_e \ll T_s$ và không có cảm biến dòng.

## 12. Model Validation (`TASK 8`)
Chi tiết tại [model_comparison.csv](model_comparison.csv) và [validation_metrics.csv](validation_metrics.csv):
- **So sánh cấu trúc trên `T2_VAL`:** `M0_Linear` đạt `NRMSE = 37.17%` (fail vì bỏ Hi-Z Coast); `M3` đạt **`0.497% – 0.554%`**.
- **External Validation `SR_1000..SR_5`:** `NRMSE = 0.51% – 0.94%` (mục tiêu `<= 5%`), sai số xác lập `0.32% – 0.72%` (`<= 3%`), sai số thời gian đạt `8000 PPS` trong `-2..+3 ms` (`<= 10 ms`).
- **Stress test `T3` (đảo chiều) & `T4` (4Q PID):** `NRMSE = 1.12%` (`T3`) và `1.51% – 1.96%` (`T4`), trong đó sai lệch nhỏ ở vùng tốc độ trung bình/thấp phản ánh độ sụt áp chổi than/deadband chưa xét khi tải thấp.

## 13. Motor Left–Right Comparison
Hai động cơ Trái/Phải gần như đồng nhất về đặc tính không tải (`Δa = +0.19%`, `Δb = +0.20%`, `ΔKe = 0.00%`, `ΔJw = -0.18%`, `Δτc = -0.42%`).

## 14. Current and Torque Estimation (`TASK 7`)
Dựa trên $\hat{i} = (u - K_e\omega)/R$ khi Powered và $\hat{i} = 0$ khi Hi-Z Coast:
- `T1` (`slew=1000`): dòng khởi động ước lượng đạt đỉnh **`~0.646 A`**, mô-men **`~22.0 mN·m`**.
- `T2` (`slew=20‰/ms`): dòng đỉnh giảm còn **`~0.378 A`** (`-41%` so với `T1`), khớp với mức giảm sụt áp nguồn `VM` đo thực tế.

## 15. Limitations
1. Dữ liệu thu khi **bánh nhấc khỏi sàn** ($J_w$ chưa gồm khối lượng robot).
2. Chưa có test ở các mức PWM thấp (`50–400‰`) để tách hoàn toàn $c_{powered}$ và deadzone.
3. Chưa mô hình hóa điện trở nội pin $R_{bat}$ và tụ bus $C_{bus}$ để dự đoán ngược $\Delta V_M$ từ $\hat{i}$.

## 16. Additional Experiments
Xem đánh giá chi tiết tại [additional_experiments.md](additional_experiments.md): dữ liệu hiện tại **đã đủ** cho mục tiêu Phase 1 (`NRMSE < 1%` trên toàn bộ validation); chỉ cần bổ sung **Test A (PWM 50–1000‰)** nếu muốn tách $k_S$ chính xác ở tốc độ thấp, và **test có tải trên sàn** ở Phase 2.

## 17. Recommended Motor Model
Khuyến nghị dùng **Model `M3` (Hybrid Powered/Coast Coulomb–Viscous)** với bộ tham số đối xứng hoặc riêng Trái/Phải trong [identified_parameters.csv](identified_parameters.csv) và các biểu đồ kiểm chứng tại `figures/`.

## 18. Next Phase & Model-Based Feedforward (`TASK 13`)
Bộ tham số Feedforward quy đổi sẵn (cần nhân thêm tải thực tế $J_{eff}/J_w$ hoặc hiệu chuẩn lại ở Phase 2 trên sàn):

| Hệ số | Công thức | Motor Trái (`unc` / `con`) | Motor Phải (`unc` / `con`) | Đơn vị SI | Quy đổi PPS (`269 PPR`) |
|---|---|---:|---:|---|---|
| **$k_S$** | $c/a$ | `0.000` / `0.224` | `0.000` / `0.224` | `V` | `0.000` / `0.224 V` |
| **$k_V$** | $b/a$ | `0.03606` / `0.03506` | `0.03606` / `0.03506` | `V·s/rad` | `0.000842` / `0.000819 V/PPS` |
| **$k_A$** | $1/a$ | `0.001513` / `0.001438` | `0.001516` / `0.001435` | `V·s²/rad` | `0.0000354` / `0.0000336 V/(PPS/s)` |
