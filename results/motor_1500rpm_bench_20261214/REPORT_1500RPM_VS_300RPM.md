# Báo cáo Đo đạc & Đối chiếu Động cơ 1500 RPM (`269 PPR`) vs 300 RPM Cũ (`1430 PPR`)

**Ngày đo:** 14/12/2026 · **Nhánh:** `enc-269` · **Điều kiện:** Pin 2S cấp VM, bánh xe kê không tải (`ENC=1, MOTOR=1`), lấy mẫu `MTEST` **100 Hz (`10 ms`)** qua Classic SPP `COM5` (`0` mẫu rớt trên toàn bộ 19 bài đo).
- **Hồ sơ lưu trữ động cơ 300 RPM cũ (trước 14/12):** `archive/motor_300rpm_pre20261214/` (`1,479` file log, `32.05 MB` + `motor_300rpm_reference.json`).
- **Dữ liệu thô 19 bài đo 1500 RPM mới:** `results/motor_1500rpm_bench_20261214/` (19 file CSV + `raw_runs_1500rpm.json` + `comparison_summary.json`).

---

## 1. Đặc tuyến Mở vòng PWM Tăng / Giảm & Đối chiếu 300 RPM Cũ

- **Ngưỡng khởi động tĩnh (Ramp `0 → 800‰`):** `L = 105‰ (10.5%)`, `R = 115‰ (11.5%)`.
- **Phương trình hồi quy tuyến tính (10%..80% PWM, không tải):**
  $$\text{PWM (‰)} = 29.43 + 0.10627 \times \text{PPS}$$
  *(Ngoại suy `100% PWM` không tải trên pin 2S: **`9,133 PPS` $\approx$ `2,037 RPM` $\approx$ `3,627 mm/s`**).*
- **Độ trễ / Hysteresis tăng vs giảm PWM:** chênh lệch chỉ **`3..7 PPS` (`< 0.2%`)**, hai bánh cân nhau **`99.98%` (`0–1 PPS`)**.

| PWM | 1500 RPM Mới (`PPS` L/R) | 1500 RPM Mới (`RPM` / `mm/s`) | Rise 90% / Settle ±5% (Mở vòng) | 300 RPM Cũ (`PPS` L/R) | 300 RPM Cũ (`RPM` / `mm/s`) | Tỉ lệ vận tốc dài Mới / Cũ |
|---:|---:|---:|---:|---:|---:|---:|
| **10%** | `658 / 658` | `146.8 RPM` / `261.3 mm/s` | `100 ms` / `890 ms`* | `717.6 / 728.6` | `30.3 RPM` / `54.0 mm/s` | **4.84×** |
| **20%** | `1611 / 1610` | `359.2 RPM` / `639.5 mm/s` | `120 ms` / `150 ms` | `1714.8 / 1720.8` | `72.1 RPM` / `128.3 mm/s` | **4.98×** |
| **30%** | `2549 / 2550` | `568.7 RPM` / `1012.4 mm/s` | `120 ms` / `160 ms` | `2661.1 / 2666.6` | `111.8 RPM` / `199.0 mm/s` | **5.09×** |
| **40%** | `3490 / 3490` | `778.4 RPM` / `1385.8 mm/s` | `130 ms` / `160 ms` | `3649.6 / 3656.6` | `153.3 RPM` / `272.9 mm/s` | **5.08×** |
| **50%** | `4432 / 4433` | `988.7 RPM` / `1760.1 mm/s` | `130 ms` / `170 ms` | `4618.0 / 4625.0` | `193.9 RPM` / `345.2 mm/s` | **5.10×** |
| **60%** | `5356 / 5355` | `1194.5 RPM` / `2126.6 mm/s` | `140 ms` / `160 ms` | `5590.7 / 5591.3` | `234.6 RPM` / `417.6 mm/s` | **5.09×** |
| **70%** | `6307 / 6308` | `1406.9 RPM` / `2504.6 mm/s` | `140 ms` / `180 ms` | `6510.6 / 6500.6` | `273.0 RPM` / `485.9 mm/s` | **5.15×** |
| **80%** | `7258 / 7258` | `1618.9 RPM` / `2882.0 mm/s` | `140 ms` / `170 ms` | `7442.0 / 7438.4` | `312.2 RPM` / `555.7 mm/s` | **5.19×** |

*\*Ở `10% PWM (658 PPS = 0.66 xung/ms)`, gợn lượng tử hóa 1 ms (`±40 PPS ≈ ±6%`) vượt dải `±5%`.*

---

## 2. Đáp ứng Vòng kín PID Tốc độ bánh (`Kp=0.09, Ki=0.25, Ks=70/65‰, Kv=0.093/0.088`)

### 2.1. Đáp ứng bậc thang đơn (`0 → Target PPS`)

| Target (`PPS`) | Vận tốc tương đương (`269 PPR`) | `Rise 90%` (L/R) | `Peak PPS` (`Overshoot`) | `Steady PPS` (Sai số tĩnh) | `Settle ±5% Target` | Đối chiếu 300 RPM cũ (`Settle` / `OV`) |
|---:|---:|---:|---:|---:|---:|---|
| **800** | `317.7 mm/s` | `45 / 46 ms` | `997` (`24.6%`) | `845 / 845` (`+5.62%`) | Không vào `±5%` (gợn lượng tử + dư FF) | Cũ: `150 ms` / `OV 0.8%` |
| **1600** | `635.3 mm/s` | `55 / 55 ms` | `1791` (`11.9%`) | `1641 / 1640` (`+2.56%`) | `1090 ms` (`Settle steady: 260 ms`) | Cũ: `150 ms` / `OV 6.2%` |
| **2400** | `953.0 mm/s` | `61 / 64 ms` | `2580` (`7.50%`) | `2437 / 2437` (`+1.54%`) | `500 ms` (`Settle steady: 80 ms`) | Cũ: `150 ms` / `OV 9.0%` |
| **4000** | `1588.3 mm/s` | `74 / 76 ms` | `4177` (`4.42%`) | `4035 / 4035` (`+0.88%`) | **`90 ms`** | *(Vượt trần test 30% cũ)* |
| **6000** | `2382.5 mm/s` | `97 / 97 ms` | `5992` (`0.00%`) | `5946 / 5945` (`-0.90%`) | **`130 ms`** | *(Vượt trần test 30% cũ)* |

### 2.2. Đáp ứng chuyển trạng thái động liên tục 4 pha (`700 ms / pha`, không dừng nghỉ)
- **`D1` (`0 → +1600 → +3600 → +1600 → -1600 PPS`):**
  - `0 → +1600`: đạt 90% sau **`60 ms`**.
  - `+1600 → +3600` (tăng tốc giữa chừng): đạt 90% và **ổn định `±5%` ngay tại `70 ms`** (`3616.6 PPS`, sai số `+0.46%`).
  - `+3600 → +1600` (giảm tốc chủ động): giảm 90% biên độ chỉ sau **`70 ms`**, nhưng đuôi tích phân kéo về `1635 PPS` mất `680 ms`.
  - `+1600 → -1600` (đảo chiều quay trực tiếp): đảo chiều qua `0` và đạt 90% (`-1440 PPS`) chỉ sau **`90 ms`**, vọt lên `-1931 PPS` rồi hồi chậm về `-1776 PPS`.
- **`D2` (`0 → +2500 → +5500 → +2500 → -2500 PPS`):**
  - `+2500 → +5500`: đạt 90% và **ổn định `±5%` ngay tại `80 ms`** (`5515.2 PPS`).
  - `+5500 → +2500`: giảm 90% sau **`80 ms`**, ổn định `±5%` sau `460 ms`.
  - `+2500 → -2500`: đảo chiều đạt 90% sau **`100 ms`**.

---

## 3. Chẩn đoán kỹ thuật từ dữ liệu thực nghiệm

1. **Tốc độ đáp ứng ban đầu (Transient / Rise Time) RẤT NHANH (`45–97 ms`):** Động cơ 1500 RPM mới phản ứng tức thời khi đổi trạng thái lệnh (tăng tốc, giảm tốc, đảo chiều đều đạt 90% biến thiên trong `60–100 ms`).
2. **Nguyên nhân gây vọt lố (`24.6%` ở `800 PPS`) và đuôi xác lập chậm (`500–1090 ms` ở tốc độ thấp / sau giảm tốc):**
   - **Lệch Feedforward (`motion_ff_l/r` trong `src/encoder_onebox_core.c`):** Code cũ đặt `Ks = 70 / 65‰, Kv = 0.093 / 0.088`, trong khi đặc tuyến thực không tải là `Ks_dyn = 29.4‰, Kv = 0.1063`. Ở `800 PPS`, riêng FF đã bơm thừa `+30‰` (`144.4‰` so với `114.4‰` cần thiết).
   - **Tích phân `Ki = 0.25` quá nhỏ so với hằng số thời gian cơ học `~45 ms`:** Hằng số thời gian khử sai số tĩnh vòng kín hiện tại là $\tau_{cl} \approx \frac{1 + K_p/K_v}{K_i/K_v} \approx \mathbf{780\text{ ms}}$ — giải thích chính xác vì sao vọt tốc ban đầu phải mất `0.5–1.1 giây` mới xả hết tích phân về `±5%`! (Tăng `Ki` lên vùng `0.8–1.2` kèm cập nhật `Ks, Kv` sau khi đo **có tải trên sàn** sẽ kéo thời gian xác lập xuống `< 90–120 ms` ở mọi dải tốc độ).
   - **Gợn lượng tử hóa ở tốc độ thấp (`< 1000 PPS` với `269 PPR`):** Ở `800 PPS` (`0.8 xung/ms`), bộ tính vận tốc theo cửa sổ `1 ms` + EMA `alpha=0.10` tạo gợn `±40 PPS` (`±5%`, tương đương `±16 mm/s` trên bánh `269 PPR`).
