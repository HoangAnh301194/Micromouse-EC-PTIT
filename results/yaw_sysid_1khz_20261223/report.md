# Phase 2.2 — Yaw Dynamics Identification (`I_z`, `τ_res`, `SHORT_BRAKE`) (23/12/2026)

**Nhánh:** `phys-modeling`  
**Phần cứng:** STM32F411CEU6 (`96 MHz`), 2 × GA12-N20 `1500 RPM`, TB6612FNG (`30 kHz`), encoder `269 PPR` (`D = 34 mm`, `B = 84 mm`), MPU6050 (`yaw_cd`), đo `VM` qua `PA7`.  
**Điều kiện:** Xoay tại chỗ CCW/CW trên sàn thật (`12/12 DONE`, không cần nạp lại firmware), đồng bộ `1 kHz` (`99.9%` bước `dt = 1 ms`) qua Classic SPP `COM4`, **`VM = 7.38 V → 7.05 V`**.

---

## 1. Dữ liệu thu được (`12` file CSV `1 kHz`)

| Mã bài | Chế độ | Cắt (`ms`) | `n` | `yaw` IMU cuối *(clip `±320°`)* | Đỉnh `(L, R)` PPS | `VM` đầu → đáy (sag) | Dừng sau cắt |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `YW_COAST_300_CCW` | `COAST` `slew=20` | `450` | `1074` | `+320.0°` | `(1889, 2151)` | `7382 → 7219 mV` (`163`) | `> 650 ms` |
| `YW_COAST_300_CW` | `COAST` `slew=20` | `450` | `1100` | `-320.0°` | `(1999, 1787)` | `7377 → 7282 mV` (`95`) | `587 ms` |
| `YW_COAST_400_CCW` | `COAST` `slew=20` | `400` | `1100` | `+320.0°` | `(2490, 2882)` | `7367 → 7224 mV` (`143`) | `> 700 ms` |
| `YW_COAST_400_CW` | `COAST` `slew=20` | `400` | `1100` | `-320.0°` | `(2826, 2427)` | `7365 → 7219 mV` (`146`) | `> 700 ms` |
| `YW_COAST_500_CCW` | `COAST` `slew=20` | `350` | `1100` | `+320.0°` | `(2996, 3465)` | `7360 → 7143 mV` (`217`) | `> 750 ms` |
| `YW_COAST_500_CW` | `COAST` `slew=20` | `350` | `1100` | `-320.0°` | `(3309, 2925)` | `7355 → 7138 mV` (`217`) | `> 750 ms` |
| `YW_COAST_400_STEP_CCW` | `COAST` `STEP` | `350` | `1100` | `+320.0°` | `(2415, 2745)` | `7357 → 7209 mV` (`148`) | `> 750 ms` |
| `YW_COAST_400_STEP_CW` | `COAST` `STEP` | `350` | `1100` | `-320.0°` | `(2707, 2386)` | `7352 → 7145 mV` (`207`) | `> 750 ms` |
| `YW_BRAKE_400_CCW` | `BRAKE` `slew=20` | `400` | `1000` | `+320.0°` | `(2498, 2917)` | `7347 → 7206 mV` (`141`) | **`285 ms`** |
| `YW_BRAKE_400_CW` | `BRAKE` `slew=20` | `400` | `1000` | `-320.0°` | `(2749, 2401)` | `7350 → 7161 mV` (`189`) | **`262 ms`** |
| `YW_BRAKE_600_CCW` | `BRAKE` `slew=20` | `320` | `1000` | `+320.0°` | `(3423, 3774)` | `7342 → 7050 mV` (`292`) | **`338 ms`** |
| `YW_BRAKE_600_CW` | `BRAKE` `slew=20` | `320` | `991` | `-320.0°` | `(3728, 3381)` | `7340 → 7047 mV` (`293`) | **`322 ms`** |

*(Nguồn raw: `results/yaw_sysid_1khz_20261223/YW_*.csv`, `summary.json`, `yaw_fit_report.json`.)*

---

## 2. Kết quả nhận dạng (`fit_yaw_sysid_phase2_2.py`)

| Tham số | Encoder Yaw (`yaw_enc`) | IMU Yaw (`|yaw| < 310°`) | Ghi chú |
| :--- | :---: | :---: | :--- |
| `a_z` (`rad/(s²·V)`) | `31.904` | `26.919` | Sử dụng $u_{\text{diff}} = u_R - u_L$ |
| `b_z` (`1/s`) | `6.412` | `3.724` | IMU fit chỉ dùng đoạn `t <= cut` & `< 310°` |
| `c_z` (`rad/s²`) | `20.660` | `24.735` | — |
| `p_z` / `q_z` (`Coast`) | `0.368` / `25.314` | — | RMSE `12.46°` |
| **`I_z,eff`** (`kg·m²`) | **`2.104e-4`** | **`2.493e-4`** | Quy đổi với $K_t/R$ không tải (chưa tách `η_app`) |
| `I_z,body` ước tính (`- I_z,wheels`) | `1.612e-4` | `2.001e-4` | `I_z,wheels = 4.923e-5 kg·m²` |
| `τ_res` powered / coast (`mN·m`) | `4.346 / 5.326` | — | `B_z = 7.740e-5 N·m·s/rad` |
| **`SHORT_BRAKE` yaw** | `b_brk = 5.913` *(ideal `6.412`)* | — | Khớp **`92.2%`**, RMSE giảm `10.92° → 7.08°` |
| Powered RMSE | `16.49°` | **`2.00°`** | Rất sát trên 12 bài CCW/CW |

*(Giá trị tham khảo lý thuyết tấm đồng chất `119 g`, `8 × 10 cm`: `I_z,plate ≈ 1.626e-4 kg·m²`, cộng `I_z,wheels = 4.923e-5` → `2.119e-4 kg·m²`.)*

---

## 3. Kiểm chứng chéo IMU vs Encoder & Độ trượt khi quay
- Tỷ số **`IMU / Encoder` trung bình = `0.999`** (xác nhận `B = 84 mm`, `D = 34 mm`, `269 PPR` và hệ số tỉ lệ yaw của MPU6050 rất chính xác).
- Độ trượt tăng đều theo PWM:
  - `300‰`: `ratio = 1.021`
  - `400‰`: `ratio = 1.001 – 1.009` *(bám gần như lý tưởng)*
  - `500‰`: `ratio = 0.984 – 0.985` *(trượt `~1.5%`)*
  - `600‰`: `ratio = 0.971 – 0.972` *(trượt `~2.8%`)*
- **Hiện tượng bất đối xứng tiến/lùi đối xứng cả 2 chiều:**
  - `CCW` (`L` lùi, `R` tiến): bánh phải **luôn nhanh hơn** bánh trái `~12–15%`.
  - `CW` (`L` tiến, `R` lùi): bánh trái **luôn nhanh hơn** bánh phải `~12–15%`.
  - Khẳng định đây là **đặc tính tải trọng/ma sát tiến–lùi** của khung xe (không phải lệch 2 động cơ).

---

## 4. Giới hạn cần lưu ý
1. `yaw_cd` trong firmware bị kẹp tại **`±320.0°`**, nên đoạn giảm tốc `Coast`/`Brake` sau `320°` phải fit bằng `yaw_enc`.
2. Giống Phase 2 dọc, $I_{z,\text{eff}}$ suy từ $K_t/R$ không tải vẫn có thể **hấp thụ một phần tổn hao truyền động tổng hợp** `η_app` — chưa đủ bằng chứng để tách riêng $I_{z,\text{body}}$ tuyệt đối từ số liệu này.
3. Chưa thực hiện **Phase 2.3** (cua tròn bán kính cố định & trượt ngang khi 2 bánh chạy cùng chiều khác tốc độ).
