# Package Hiệu chuẩn Tọa độ Dọc (Longitudinal Calibration — Giai đoạn 1 & 2)

Package độc lập phục vụ khảo sát đặc tuyến tĩnh và phát hiện sườn xuống cạnh trụ/tường cho Micromouse STM32F411CEU6 (`giomuadongbac`), **không chỉnh sửa hay tích hợp vào các module runtime hiện hữu** (`double_wall.c`, `motion.c`, `control.c`, `classic_spp_dashboard.py`, `spp_dual_log.py`).

---

## 1. Cấu trúc package & module

| Thành phần | Vị trí | Vai trò |
|---|---|---|
| **Giai đoạn 1 — Python Package** | `tools/longitudinal_cal/` (`__init__.py`, `analyzer.py`, `report.py`, `cli.py`, `__main__.py`) | Nạp CSV `Mode 7 - All Sensors Test` (motor khóa) hoặc CSV có `x_mm`, ghép bin theo bước $\Delta x$, vẽ chồng đường cong `post-only` vs `wall+post`, trích xuất $T_{\text{fall}}, T_{\text{post}}, T_{\text{wall}}, X_{\text{edge\_post}}, X_{\text{edge\_wall}}, \Delta x_{\text{shift}}$ cho `L0/R0` và `L45/R45`. |
| **Giai đoạn 2 — Core C99 độc lập** | `include/longitudinal_cal_core.h`, `src/longitudinal_cal_core.c` | Thuật toán 3 tầng độc lập phần cứng: lọc nhiễu nền/trung vị 3 mẫu, máy trạng thái trễ (`IDLE` / `SEEN_POST` / `SEEN_WALL`), `Spatial Window Gating`, `Yaw Gating`, `Velocity Lag Compensation` và xử lý xung đột trái/phải. |
| **Kiểm thử hồi quy** | `tests/regression/longitudinal_cal_lab_test.py`, `tests/regression/longitudinal_cal_native_test.py` | Kiểm thử trích xuất thông số từ dữ liệu mô phỏng và toàn bộ 3 tầng của module C. |

---

## 2. Quy trình thu dữ liệu Giai đoạn 1 (Motor-OFF, không cần nạp lại firmware)

1. Mở `tools/classic_spp_dashboard.py` và kết nối cổng Windows **Outgoing COM** (ví dụ `COM16`).
2. Vào **Mode 7 — System Test → All Sensors Test** (motor luôn khóa; firmware phát `ALL,ms=...,enc_l=...,enc_r=...,ir_valid=...,L0=...,L45=...,L90=...,R0=...,R45=...,R90=...,mpu_valid=...,yaw_cd=...` lấy từ snapshot IR raw đã trừ nhiễu nền).
3. **Kịch bản `post-only`:** đặt trục 2 bánh xe tại gốc $x = 0$ ở tâm làn ($\Delta y = 0, \theta = 0$), bấm **Start** rồi đẩy tay đều và thẳng hết 1 ô (**`180 mm`**, ~`453` xung với bánh `34 mm`, `PPR = 269`), bấm **Stop**. Lặp lại 3 lượt.
4. **Kịch bản `wall+post`:** thực hiện tương tự với hành lang có tường nối liền trụ (trống hoàn toàn hai bên sau trụ/tường).
5. Lưu các đường dẫn CSV sinh ra trong `logs/spp_runs/Mode 7 - All Sensors Test - .../continuous_data.csv`.

---

## 3. Lệnh chạy phân tích Giai đoạn 1

### Thông số hình học & ngưỡng `180 mm` đã chốt từ thực nghiệm (`02/12/2026`, `L0/R0`)
- Kích thước ô thực tế: **`180.0 mm`** (~`453` xung/ô ở $\frac{\pi \times 34}{269} \approx 0.397079\text{ mm/xung}$).
- Khoảng cách dọc tính từ trục bánh xe ($x=0$): đuôi `-42 mm`, mũi `+63 mm`, `L90/R90` `+41 mm`, **`L0/R0` `+57 mm`**.
- Ngưỡng khởi tạo trong `LC_GetDefaultConfig` (`longitudinal_cal_core.c`):
  - `L0`: `t_fall = 72`, `t_post = 100`, `t_wall = 282`, `x_edge_post = 134.67 mm`, `x_edge_wall = 133.33 mm`
  - `R0`: `t_fall = 85`, `t_post = 154`, `t_wall = 395`, `x_edge_post = 133.89 mm`, `x_edge_wall = 134.95 mm`

### Tóm tắt sử dụng khi thu nhiều lượt trong 1 file CSV `Mode 7 - All Sensors Test`

Nếu bạn bấm **Start/Stop** nhiều lần trong cùng 1 file `continuous_data.csv`, chỉ cần dùng `--auto-split` (tách tự động theo khoảng nghỉ `dt > 0.5 s` hoặc encoder nhảy lùi) kết hợp `--post-segs` và `--wall-segs`:

```powershell
# 1. Xem danh sách các đoạn tách được (1-based index)
python -m tools.longitudinal_cal inspect logs/spp_runs/.../continuous_data.csv --auto-split

# 2. Phân tích trực tiếp các đoạn Post-only vs Wall+Post và xuất biểu đồ PNG/HTML + header C
python -m tools.longitudinal_cal analyze `
  --post logs/spp_runs/.../continuous_data.csv --post-segs 14,15,16 `
  --wall logs/spp_runs/.../continuous_data.csv --wall-segs 7,8,9 `
  --out results/longitudinal_static_180mm `
  --auto-split --cell-mm 180.0 --bin-mm 2.0
```

> Lưu ý: Tool dùng mặc định `pi * 34.0 / 269` mm/xung và `--cell-mm 180.0`. Với log 1430 PPR cũ, truyền `--mm-per-count 0.074696` (không tự đổi log lịch sử). Nếu 1 bánh có trượt nhẹ khi đẩy tay, có thể đối chiếu thêm bằng `--wheel-source left` (hoặc `right`). Tool tự lọc `yaw` & trượt bánh **tương đối từ đầu mỗi đoạn**, đặt sàn `T_fall` cao hơn đuôi nền của hai đường, và xuất sẵn ảnh **`profile_overlay.png`**.

---

## 4. Hợp đồng sử dụng module C Giai đoạn 2 (`longitudinal_cal_core.h`)

- Tầng 1 nhận tín hiệu đã khử nhiễu nền `s_left`, `s_right` (`0..4095`, **không** dùng EMA; có thể bật `use_median3 = 1` hoặc gọi `LC_SubtractAmbient(s_on, s_off)`).
- Tầng 2 chạy độc lập L/R: `IDLE` → `SEEN_POST` (`> t_post`) / `SEEN_WALL` (`> t_wall`) → `EDGE_DETECTED` (`< t_fall`).
- Tầng 3 kiểm tra `|yaw_deg| <= yaw_max_deg`, kiểm tra cửa sổ không gian `|x_est_mod - X_target| < w_gate_mm`, tính $x_{\text{corrected}} = X_{\text{target}} + v \cdot t_{\text{delay}}$ và trả về `dx_err_mm` trong `LC_StepResult` (sẵn sàng cho Giai đoạn 3 tiêm `d_rem -= dx_err_mm` khi tích hợp).
