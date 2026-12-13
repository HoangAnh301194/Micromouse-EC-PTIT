# Hồ sơ lưu trữ & dữ liệu chuẩn Động cơ 300 RPM cũ (trước 14/12/2026)

Thư mục này lưu giữ toàn bộ bản sao dữ liệu thực nghiệm, thông số cấu hình và đường đặc tính của **động cơ GA12-N20 300 RPM (`1430 PPR`, bánh `34.0 mm`)** trước khi nâng cấp lên động cơ **1500 RPM (`269 PPR`)** ngày `14/12/2026`.

## 1. Cấu trúc lưu trữ
- `logs_spp_runs/` — **1,479 file log thực nghiệm** trước ngày `14/12/2026` (`32.05 MB`).
- `results_encoder_p0_p3_20261023_231105/` — Bộ đo mở vòng PWM `10%..100%` (`P0..P3`) trên giá kê bánh.
- `results_speed_pid_final_20261024_003343/` — Bộ đo vòng kín PID tốc độ bánh (`800 / 1600 / 2400 PPS`, `alpha = 0.08 / 0.10 / 0.30`).
- `results_motion_test/` — Bộ đo `WheelSpeedPid` (`Kp=0.09, Ki=0.25, Ks=80‰, Kv=0.098 ‰/PPS`) ngày `25/11/2026`.
- `docs_encoder/`, `docs_motion/` — Hồ sơ nghiệm thu module Encoder & Motion cũ.
- `motor_300rpm_reference.json` — Bảng thông số động học, đường đặc tính PWM → PPS/RPM/mm/s và chỉ số đáp ứng PID trích xuất sẵn để đối chiếu tự động.

## 2. Đường đặc tính Mở vòng PWM (300 RPM, `1430 PPR`, Không tải)

| PWM (%) | PWM (‰) | Steady Left (PPS) | Steady Right (PPS) | Tốc độ quay (RPM) | Vận tốc dài bánh (mm/s) |
|---:|---:|---:|---:|---:|---:|
| 10% | 100 | 717.6 | 728.6 | 30.1 / 30.6 | 53.6 / 54.4 |
| 20% | 200 | 1714.8 | 1720.8 | 71.9 / 72.2 | 128.1 / 128.5 |
| 30% | 300 | 2661.1 | 2666.6 | 111.7 / 111.9 | 198.8 / 199.2 |
| 40% | 400 | 3649.6 | 3656.6 | 153.1 / 153.4 | 272.6 / 273.1 |
| 50% | 500 | 4618.0 | 4625.0 | 193.8 / 194.1 | 344.9 / 345.5 |
| 60% | 600 | 5590.7 | 5591.3 | 234.6 / 234.6 | 417.6 / 417.6 |
| 70% | 700 | 6510.6 | 6500.6 | 273.2 / 272.8 | 486.3 / 485.6 |
| 80% | 800 | 7442.0 | 7438.4 | 312.3 / 312.1 | 555.9 / 555.6 |
| 90% | 900 | 8402.3 | 8405.7 | 352.5 / 352.7 | 627.6 / 627.9 |
| 100% | 1000 | 9299.5 | 9323.5 | 390.2 / 391.2 | 694.6 / 696.4 |

## 3. Đáp ứng Vòng kín PID (`alpha = 0.10`, Không tải — `speed_pid_final_20261024_003343`)
- `800 PPS`: Mean `788.5 / 773.5 PPS`, Overshoot `0.83% / 0.00%`, Settling `150 ms`, MAE `1.77% / 3.32%`.
- `1600 PPS`: Mean `1652.4 / 1643.1 PPS`, Overshoot `6.25% / 5.21%`, Settling `150 ms`, MAE `3.27% / 2.69%`.
- `2400 PPS`: Mean `2495.5 / 2490.7 PPS`, Overshoot `9.03% / 8.33%`, Settling `150 ms`, MAE `3.98% / 3.78%`.
