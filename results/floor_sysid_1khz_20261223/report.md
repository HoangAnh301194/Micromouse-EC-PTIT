# Phase 2 Floor System Identification & SHORT_BRAKE Validation (23/12/2026)

**Nhánh:** `phys-modeling`  
**Phần cứng:** STM32F411CEU6 (`96 MHz`), 2 × GA12-N20 `1500 RPM` (~9.6:1), TB6612FNG (`30 kHz`), encoder từ Hall `269 PPR` (`D = 34 mm`, `0.397 mm/count`), đo `VM` qua cầu phân áp `PA7` (`10 kΩ / 4.7 kΩ`).  
**Điều kiện thử nghiệm:** Robot đặt trên sàn thật trong vùng `0.5 m × 0.5 m`, chạy hở vòng `1 kHz` lưu đệm RAM (`hr_buf[1200]`) qua Classic SPP `COM4`, không dùng OLED.

---

## 1. Phạm vi & Thay đổi firmware / công cụ
- **Firmware (`src/motor_load_test.c`):** bổ sung `MTEST_MODE_HR_SHORT_BRAKE = 15U` (`v15`), gọi `Motor_Brake()` sau `ramp_ms` và gọi `Motor_KeepAlive()` trong pha phanh để giữ `SHORT_BRAKE` đủ thời gian không bị `MOTOR_COMMAND_TIMEOUT_MS` (`300 ms`) nhả về Hi-Z.
- **Build kiểm chứng:** `mode_menu_96m` **SUCCESS** (`96,352 B` RAM `73.5%` / `179,248 B` Flash `68.4%`) và `genericSTM32F411CE` **SUCCESS** (`7,436 B` RAM `5.7%` / `51,264 B` Flash `19.6%`); đã nạp `mode_menu_96m` qua ST-Link (`** Verified OK **`).
- **Công cụ:**
  - `tools/floor_sysid_1khz.py`: chạy tự động các cặp tiến–lùi xen kẽ ở `1 kHz` kèm khóa tự ngắt an toàn theo quãng đường đơn lượt và cộng dồn.
  - `tools/fit_floor_sysid_phase2.py`: nhận dạng Output-Error Levenberg–Marquardt (NumPy thuần) trực tiếp trên góc encoder thô $\theta(t)$ (loại bỏ trễ pha của `pps_l/r` lọc EMA).

---

## 2. Dữ liệu thu được (`13` file CSV `1 kHz`, toàn bộ `DONE`)

| Mã bài | Chế độ | Cắt (`ms`) | `n` mẫu | Quãng đường `(L, R)` mm | `yaw` cuối | Đỉnh `(L, R)` PPS | `VM` đầu → đáy (sag) | Dừng sau cắt |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `FL_COAST_250_FWD` | `COAST` `slew=20` | `350` | `792` | `(241.0, 241.0)` | `-0.71°` | `(1352, 1344)` | `7503 → 7430 mV` (`73`) | `> 450 ms` |
| `FL_COAST_250_REV` | `COAST` `slew=20` | `350` | `800` | `(-219.2, -219.2)` | `+0.40°` | `(1246, 1233)` | `7503 → 7430 mV` (`73`) | `> 450 ms` |
| `FL_COAST_350_FWD` | `COAST` `slew=20` | `320` | `791` | `(357.4, 358.6)` | `-3.15°` | `(1833, 1862)` | `7501 → 7380 mV` (`121`) | `> 480 ms` |
| `FL_COAST_350_SHORT_FWD` | `COAST` `STEP` | `220` | `1112` | `(235.1, 228.7)` | `-6.70°` | `(1511, 1409)` | `7488 → 7365 mV` (`123`) | `560 ms` *(sau cắt: `160.2 mm`)* |
| `FL_COAST_350_SHORT_REV` | `COAST` `STEP` | `220` | `1131` | `(-231.1, -231.9)` | `-0.29°` | `(1389, 1394)` | `7483 → 7360 mV` (`123`) | `593 ms` *(sau cắt: `162.6 mm`)* |
| `FL_BRAKE_350_STEP_FWD` | `BRAKE` `STEP` | `250` | `982` | `(152.1, 152.5)` | `-1.76°` | `(1577, 1605)` | `7481 → 7360 mV` (`121`) | `265 ms` *(sau cắt: `61.3 mm`)* |
| `FL_BRAKE_350_STEP_REV` | `BRAKE` `STEP` | `250` | `1000` | `(-120.7, -119.1)` | `+0.92°` | `(1349, 1380)` | `7483 → 7357 mV` (`126`) | `279 ms` *(sau cắt: `53.2 mm`)* |
| `FL_BRAKE_600_STEP_FWD` | `BRAKE` `STEP` | `200` | `1081` | `(177.1, 188.6)` | `-10.43°` | `(2142, 2124)` | `7476 → 7168 mV` (`308`) | `310 ms` |
| `FL_BRAKE_600_STEP_REV` | `BRAKE` `STEP` | `200` | `1080` | `(-172.3, -166.0)` | `-1.06°` | `(2028, 2061)` | `7478 → 7151 mV` (`327`) | `323 ms` |
| `FL_BRAKE_800_STEP_FWD` | `BRAKE` `STEP` | `170` | `1082` | `(195.8, 219.6)` | **`-49.16°`** | `(2654, 3383)` | `7473 → 6956 mV` (`517`) | `294 ms` |
| `FL_BRAKE_800_STEP_REV` | `BRAKE` `STEP` | `170` | `1100` | `(-195.8, -192.6)` | `+3.57°` | `(2461, 2420)` | `7473 → 6962 mV` (`511`) | `339 ms` |
| `FL_BRAKE_1000_STEP_FWD` | `BRAKE` `STEP` | `150` | `1123` | `(206.9, 256.1)` | **`-68.21°`** | `(2949, 4964)` | **`7468 → 6720 mV` (`748`)** | `306 ms` |
| `FL_BRAKE_1000_STEP_REV` | `BRAKE` `STEP` | `150` | `1111` | `(-221.6, -220.0)` | `+12.88°` | `(3132, 3411)` | `7463 → 6735 mV` (`728`) | `339 ms` |

*(Nguồn raw: `results/floor_sysid_1khz_20261223/FL_*.csv`, `summary.json`, `floor_fit_report.json`.)*

---

## 3. So sánh tham số nhận dạng có tải vs không tải (`Motor Physics Model v1.0`)

| Tham số | Trái (`L`) có tải | (`L` không tải) | Phải (`R`) có tải | (`R` không tải) |
| :--- | :---: | :---: | :---: | :---: |
| `a` (`rad/(s²·V)`) | `83.31` | `678.45` | `79.80` | `668.96` |
| `b` (`1/s`) | `2.375` | `23.808` | `2.038` | `23.473` |
| `c` (`rad/s²`) | `29.36` | `158.67` | `28.37` | `137.16` |
| `p` (`1/s`) | `0.234` | `1.320` | `0.144` | `1.301` |
| `q` (`rad/s²`) | `43.11` | `151.50` | `44.40` | `156.75` |
| `kS` (`V`) | **`0.3525`** | `0.2339` | **`0.3555`** | `0.2050` |
| `kV` (`V·s/rad`) | `0.02850` | `0.03509` | `0.02554` | `0.03509` |
| `kA` (`V·s²/rad`) | **`0.01200`** | `0.00147` | **`0.01253`** | `0.00149` |
| `J_eq` (`kg·m²`) | **`3.261e-5`** (`8.14×`) | `4.005e-6` | **`3.404e-5`** (`8.38×`) | `4.061e-6` |
| Khối lượng suy ra (`M = 2(J_eq-J_0)/r²`) | **`198.0 g`** *(cân thực: `119 g`)* | — | **`207.5 g`** *(cân thực: `119 g`)* | — |
| `J_eff` lý thuyết (`m = 120 g`) / `η_app` | `2.134e-5` / **`65.4%`** | — | `2.140e-5` / **`62.9%`** | — |
| `τ_c` powered / coast (`mN·m`) | `0.958 / 1.406` | `0.635 / 0.607` | `0.966 / 1.512` | `0.557 / 0.637` |
| `SHORT_BRAKE` ideal → fitted RMSE | `125.89 → 10.07 cnt` (`α=2.40`) | — | `157.51 → 20.48 cnt` (`α=2.50`) | — |

---

## 4. Phân tích, Đính chính & Kết luận
1. **Đính chính sai lệch khối lượng suy ngược (`198–208 g` vs xe cân thực tế `119 g`):**
   - Bản báo cáo đầu đã viết nhầm là "khớp sát thực tế" do chưa có số cân thật. Với **`m_actual = 119 g` (`m_model = 120 g`)**, $J_{\text{eff}}$ lý thuyết là `2.134e-5 kg·m²` (`L`) và `2.140e-5 kg·m²` (`R`).
   - Kết quả fit hiện lớn hơn **`+53% / +59%`** (khối lượng suy ngược lệch **`+65% / +73%`**). Tỷ lệ $\eta_{\text{app}} = J_{\text{eff,th}} / J_{\text{eff,fit}} = \mathbf{65.4\%\;(L)\;/\;62.9\%\;(R)}$ cho thấy mô hình đang gom **tổn hao truyền động tổng hợp chưa tách riêng** (hiệu suất hộp số dưới tải, sụt áp cầu H/chổi than, ma sát điểm tỳ, trượt bánh khi tăng tốc, hoặc sai số của giả thiết $K_{t,w}=K_{e,w}$) vào $J_{\text{eq}}$.
   - Khi thử fit lại với **ràng buộc `kV = 0.03509`** (không tải), `kA` gần như không đổi (`0.01182 / 0.01226`), `kS` dịch mạnh (`0.2598 / 0.2236 V`), và khối lượng suy ngược vẫn là `194.4 / 202.5 g` — chứng minh sai lệch không chỉ do `kV` thấp.
2. **Sụt áp `VM` thực tế rất lớn dưới tải:** tỷ lệ thuận với biên độ xung, từ `-73 mV` (`250‰`) → `-123 mV` (`350‰`) → `-318 mV` (`600‰`) → `-514 mV` (`800‰`) → **`-748 mV` (`1000‰`, tụt > 10% từ `7.47 V` xuống `6.72 V`)**. Điều này xác nhận cần triển khai **bù điện áp `VM` thời gian thực** (`d = (V_ff + V_PID)/V_M` hoặc `pwm * V_nom/V_M`) trong tầng điều khiển firmware.
3. **Ngưỡng trượt bánh & bất đối xứng tiến/lùi:** xung hở vòng `800‰ / 1000‰` chiều **tiến** gây trượt bánh phải nghiêm trọng (`peak 3383 / 4964 PPS`, `yaw = -49.16° / -68.21°`). Ngược lại chiều **lùi** bám tốt hơn nhiều (`+3.57° / +12.88°`), cho thấy có chuyển dịch trọng tâm khi tăng tốc / thiên lệch điểm tỳ trước–sau. Khi điều khiển thật phải giữ giới hạn gia tốc (`accel`/`slew`) và vòng kín Gyro Heading.
4. **Đính chính số liệu `SHORT_BRAKE` vs `Hi-Z Coast` (quãng đường *sau cắt điện*):**
   - `FL_COAST_350_SHORT_FWD` (`v_cut = 566.2 mm/s`): dừng sau `560 ms`, trôi thêm **`160.2 mm`** *(tổng bài `231.9 mm`)*.
   - `FL_BRAKE_350_STEP_FWD` (`v_cut = 615.3 mm/s`): dừng sau `265 ms`, trôi thêm **`61.3 mm`** *(tổng bài `152.3 mm`)*.
   - `FL_COAST_350_SHORT_REV` (`v_cut = -539.0 mm/s`): dừng sau `593 ms`, trôi thêm **`162.6 mm`** *(tổng bài `231.3 mm`)*.
   - `FL_BRAKE_350_STEP_REV` (`v_cut = -533.7 mm/s`): dừng sau `279 ms`, trôi thêm **`53.2 mm`** *(tổng bài `119.9 mm`)*.
   - Ở chiều lùi (vận tốc cắt gần như bằng nhau), `SHORT_BRAKE` giảm **`~53%` thời gian dừng** và **`~67%` quãng đường phanh** sau cắt điện.
5. **Giới hạn của dữ liệu đợt này & việc cần làm tiếp:**
   - Do không gian `0.5 m × 0.5 m`, xung cấp điện ngắn (`150–350 ms`) chưa chạm vận tốc xác lập, nên `kS` và `kV` còn cộng tuyến; **chưa chốt bộ Feedforward cuối cùng ngay lúc này**.
   - Chưa nhận dạng động lực học quay (`I_z`, `τ_res`) cho phương trình $I_z\dot{\omega} = \frac{B}{2}(F_R - F_L) - \tau_{\text{res}}$ (cần Phase 2.2: Pivot/Yaw) và chưa kiểm chứng cua tròn/slip (Phase 2.3).
   - Chưa có cảm biến dòng điện hay đo quãng đường ngoài độc lập (thước/video).
   - Bước độc lập nên làm trước: bật **bù điện áp pin `VM` thời gian thực** (EMA + `VoltageToPWM` có guard + headroom anti-windup theo mẫu Type6) ở dạng **opt-in an toàn**.
