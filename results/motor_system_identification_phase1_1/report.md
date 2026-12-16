# Báo cáo Nghiên cứu Phase 1.1: Giải quyết Mâu thuẫn Ma sát & Nhận dạng Tốc độ Thấp

**Nhánh:** `phys-modeling` (cùng gốc `2537ca3` với `enc-269`, không tự ý merge/sửa điều khiển chính) · **Ngày:** 2026-12-17

## 1. Giải thích mâu thuẫn `c = 0` (Phase 1) vs `q ≈ 156 rad/s²` (`TASK 1`)
Khi so sánh công bằng ba phương án Powered trên **cùng trạng thái Hi-Z Coast (`M3`)**:
1. **Nguyên nhân thuật toán cũ ra `c = 0`:** Dữ liệu Phase 1 (`T1, T2`) chỉ kích thích ở một mức điện áp (`u ≈ 7.85 V`, `1000‰`), tạo cộng tuyến mạnh **`corr(a, c) = +0.902`** (`condition_number ≈ 10,546`). Mọi sai số nhỏ ở đầu/cuối xung đẩy `c` chạm biên `0`.
2. **Bằng chứng trên tập kiểm chứng đa tốc độ (`T1/T2` train):** trên `T1/T2`, `c=0` và `c=q` có `NRMSE` tương đương (`0.50–0.67%`), nhưng khi kiểm chứng độc lập trên **`SR_5`**, **`T3`** và **`T4`**, phương án `c=0` bị trôi tích lũy encoder tới **`105.9 cnt` (`-60.0 mm`)** trên `T4`, trong khi `c=q` giảm sai số xuống **`21.8 cnt` (`L`) / `4.3 cnt` (`R`)** — tốt hơn **3.5× đến 19×**.

## 2. Kết quả thực nghiệm Low-Speed, Breakaway & Multi-Speed Coast (`TASK 2–3`)
Dữ liệu `1 kHz` thu mới qua `COM4` (bánh nhấc khỏi sàn) tại `results/vm_friction_1khz_20261217/`:
- **Staircase (`10..400‰`, 200–240 ms/bậc, L/R, `+`/`-`, tăng & giảm dần):** `16` file × `1200` mẫu.
- **Breakaway từ đứng yên (`50..150‰`, 3 lần lặp, L/R, `+`/`-`):** `60` file × `250` mẫu.
- **Multi-speed Coast-down (`250, 450, 650, 850‰` + `800 ms` Hi-Z về `0`):** `8` file × `1200` mẫu.

| Đặc tính ma sát (bánh nhấc khỏi sàn) | Motor Trái (`+` / `-`) | Motor Phải (`+` / `-`) |
|---|---|---|
| **Dead zone (không chạy từ nghỉ)** | `<= 75‰` (`<= 0.58 V`) | `<= 50‰` (`<= 0.39 V`) |
| **Breakaway bắt đầu có xác suất (3 lần)** | `100‰` (`0.772 V`: `1/3` `+`, `2/3` `-`) | `75–100‰` (`0.579–0.772 V`: `1/3` `-` @ `75‰`) |
| **Breakaway tin cậy `100%` (`3/3`)** | **`125‰` (`0.965 V`)** | **`125‰` (`0.965 V`)** |
| **Min running voltage (bậc thang giảm)** | `100‰` (`0.773 V`) | `75‰` (`0.580 V` `+`) / `100‰` (`0.773 V` `-`) |
| **Dynamic Coulomb `kS = c/a`** | `0.2339 V` (~`30‰`) | `0.2050 V` (~`26‰`) |
| **Bất đối xứng chiều quay** | Tốc độ xác lập `400‰` lệch `< 0.4%`; lúc khởi động `150‰` chiều `+` đi xa hơn `~15%` (`231` vs `201 cnt`) | Tương tự (`233` vs `200 cnt`) |

- **Lựa chọn cấu trúc mô hình (`TASK 3`):** Đường `|ω| vs |u|` từ `100‰` trở lên rất tuyến tính; **Static–Coulomb–Viscous** giải thích đầy đủ dữ liệu (ngưỡng tĩnh stiction `0.77–0.97 V` khi bắt đầu quay từ `0`, và Coulomb động `kS ≈ 0.21–0.23 V` khi đang quay), không cần Stribeck.

## 3. So sánh Tham số Phase 1 vs Phase 1.1 & Kiểm chứng Độc lập (`TASK 4`)
Nhận dạng lại `c` **tự do** trên tập đa biên độ (`T1 + COAST_250..850 + STAIR_MID_ASC`) cho kết quả hội tụ chặt (`condition_number` giảm từ `10,546` xuống `918–936`):

| Tham số | Đơn vị | Phase 1 (`L` / `R`) | **Phase 1.1 (`L` / `R`)** | Trạng thái |
|---|---|---|---|---|
| `a` | `rad/(s²·V)` | `660.74` / `659.51` | **`678.45 ± 1.25`** / **`668.96 ± 1.55`** | Identified |
| `b` | `1/s` | `23.829` / `23.782` | **`23.808 ± 0.046`** / **`23.473 ± 0.058`** | Identified |
| **`c` (Powered)** | `rad/s²` | `0.00` / `0.00` | **`158.67 ± 0.48`** / **`137.16 ± 0.58`** | Identified |
| `p` (Coast) | `1/s` | `1.300` / `1.296` | **`1.320 ± 0.003`** / **`1.301 ± 0.003`** | Identified |
| **`q` (Coast)** | `rad/s²` | `156.02` / `156.40` | **`151.50 ± 0.26`** / **`156.75 ± 0.24`** | Identified |
| `corr(p, q)` | — | `-0.993` | **`-0.943`** / **`-0.944`** | Improved |
| `Ke_w (=Kt_w)` | `V·s/rad` | `0.03410` / `0.03410` | **`0.03315`** / **`0.03314`** | Derived ($K_t=K_e$) |
| `J_w` | `kg·m²` | `4.23e-6` / `4.24e-6` | **`4.004e-6`** / **`4.061e-6`** | Derived ($R,K_t=K_e$) |
| **`kS`** | `V` | `0.000` / `0.000` | **`0.2339`** / **`0.2050`** | Derived (`c/a`) |
| **`kV`** | `V·s/rad` | `0.03606` / `0.03606` | **`0.03509`** / **`0.03509`** (`0.000820 V/PPS`) | Derived (`b/a`) |
| **`kA`** | `V·s²/rad` | `0.001513` / `0.001516` | **`0.001474`** / **`0.001495`** (`3.44e-5 / 3.49e-5 V/(PPS/s)`) | Derived (`1/a`) |

- **Kiểm chứng độc lập (`validation_phase1_1.csv`):**
  - `T2`: `NRMSE = 0.688% (L) / 0.552% (R)`
  - `Slew Sweep (SR_1000, SR_20, SR_5)`: `0.56% – 1.04%` (`cnt_rmse = 2.4 – 15.3 cnt`)
  - `STAIR_MID_DESC` (`400→100‰`): `0.769% (L) / 0.908% (R)`
  - `T3` (đảo chiều): **`0.576% (L) / 0.738% (R)`** (`5.6 / 15.1 cnt`)
  - `T4` (PID 4Q): **`0.812% (L) / 0.528% (R)`** (`16.9 / 8.9 cnt` — giảm mạnh từ `107 / 85 cnt` ở Phase 1!).

## 4. Tệp & Biểu đồ
- [task1_c_comparison.csv](task1_c_comparison.csv), [staircase_steady_state.csv](staircase_steady_state.csv), [breakaway_repeatability.csv](breakaway_repeatability.csv), [validation_phase1_1.csv](validation_phase1_1.csv), [phase1_vs_phase1_1.csv](phase1_vs_phase1_1.csv), [phase1_1_summary.json](phase1_1_summary.json)
- Biểu đồ trong `figures/`: `fig01_task1_c0_vs_cq.png`, `fig02_steady_u_vs_omega_low_mid.png`, `fig03_hysteresis_and_breakaway.png`, `fig04_coast_multi_speed.png`, `fig05_phase1_1_validation.png`.
