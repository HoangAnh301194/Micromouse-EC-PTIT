# AGENT_SYNC — Phân tích phản biện (CHỈ ĐỌC / CHƯA FIX, CHƯA BUILD, CHƯA NẠP)

- **Timestamp (UTC+7):** `2026-12-26 15:23`
- **Workspace:** `D:\Micromouse-EC-PTIT-dec25` (`restore/phys-modeling-20261225` @ `dbf4624` + dirty tree Dot/M4/LC)
- **Tuân thủ ràng buộc:** CHỈ đọc log/code và phân tích số liệu; **KHÔNG** sửa source, **KHÔNG** build, **KHÔNG** upload. Chờ Hoàng Anh duyệt trước khi chạm code.

---

## 1. Phản biện `151827` (`SS180`, `295 mm/s`) — Xác nhận phân tích của Dot đúng

**Dữ liệu trích từ `20261226_151827_657000_COM4.debug.csv` (`st=14, |gz|>150°/s, n=111`):**
- `v_meas`: `254.7 .. 325.6 mm/s` (**mean `275.4 mm/s`**, hụt `6.6%` so với `v_ref = 295 mm/s`)
- `|gz|`: `158.0 .. 225.2 °/s` (**mean `192.6 °/s`** vs `|w_ref| = 190..194 °/s` — đạt ~100%)
- `|pwm_app|`: L `0..201‰`, R `41..234‰` (**không bão hòa**)
- **Bán kính hiệu dụng:** `R_meas = 81.95 mm` vs `R_ref = 91.20 mm` (**tỷ lệ `0.899`**, hẹp `10.1%` → chênh đường kính `2 × 9.25 = 18.5 mm`, khớp trực tiếp mức hụt `dx = -15.10 mm` khi `s = 300.19` vs `321.95 mm`).

**Đính chính nhận xét trước:**
- Gợi ý trước "giảm `v` của `SS180` từ `295` xuống `270–275 mm/s`" là **SAI về hình học** nếu giữ nguyên `ω`: giảm `v` riêng sẽ làm `R = v/ω` **càng hẹp hơn**.
- Scale đồng thời `v/ω/α` cũng **không tự đổi hình học** cung.
- **Lưu ý odometry vs vị trí thật:** Trước khi vào `PATH`, `LC` ở `step=1` đã áp dụng `dx = -12.00 mm` (chạm trần); cần tách rõ `entry / curve / exit` và đo vị trí vật lý thật trên sàn thay vì chỉ tin `odom`.

**Phương án tối thiểu đề xuất (chờ duyệt):**
- **Không nới `clearance`.**
- Ưu tiên **đồng bộ `ω` theo tiến độ encoder `ds`** (spatial rate — tham khảo `5b03557`, **không** bê toàn bộ nhánh timed), hoặc bù sai số bám `v_meas` / fit lại `(ω, α)` ở `295 mm/s` sau khi có replay tách `entry/curve/exit`.

---

## 2. `Mode 5` `151625` & `151611` (`M4 DiagT6`) — Xác nhận bước nhảy `cross` từ cập nhật pose

**Kiểm tra toán học trực tiếp:**
- **`151625` (`1152 → 1252 ms`):** `ds = 53.34 mm`, `yawerr = -1.52° → -2.31°` (avg `-1.915°`)
  - `Δcross_odom = 53.34 × sin(-1.915°) = -1.78 mm`
  - `Δcross_meas = +12.12 - (+3.07) = +9.05 mm`
  - **Chênh lệch không do odometry: `+10.83 mm`** → bắt nguồn từ cập nhật pose (`delta_cross_mm`) của `M4 DiagT6`.
- **`151611` (`1150 → 1250 ms`):** `ds = 56.08 mm`, `Δcross_odom = +0.28 mm`, `Δcross_meas = +2.83 mm` → phần chênh **`+2.55 mm`**.
- **`PATH_CLEARANCE` chỉ kiểm tra pose ước lượng** → **không đủ bằng chứng va tường thật**.

**Phương án tối thiểu đề xuất (chờ duyệt):**
- Thực hiện **A/B riêng chế độ shadow cho `M4`** (cả `delta_cross`, `delta_along`, và `delta_yaw` / `north_yaw`): ghi đầy đủ `raw/applied`, `sensor/event`, `correction_deg`, và `pose` trước/sau; giữ nguyên mọi guard an toàn, **không thay nhiều yếu tố cùng lúc**.

---

## 3. `151640` (`leg=0` trước `SD45`, chưa có `DiagT6`) — Bài toán độc lập

**Bằng chứng `20261226_151640_402000_COM4.debug.csv` (`ms=230..283`):**
- `v_meas`: `201.1 .. 240.8 mm/s` (ổn quanh `246.4 mm/s`, không vọt tốc).
- `ref_l/ref_r`: đánh võng mạnh `810/447 → 377/880 → 880/377 PPS` (`pwm_app`: `309/0 → 0/348 → 335/0`).
- `gz`: dao động **`+24.82 → -30.97 → +35.21 → +33.11 °/s`** (vượt ngưỡng `30 °/s` đúng `3.11 °/s`).
- **Kết luận:** Không liên quan `M4 DiagT6`; là bài toán **heading damping / giới hạn phanh lái** khi chạy đoạn `leg=0` ngắn `38.3 mm` lúc đề-pa.

---

## 4. `151717` (`SS90`, `450 mm/s`, turn #16 `ARC_YAW_LIMIT`)

**Bằng chứng `20261226_151717_148000_COM4.debug.csv` (`ms=10346..10401`, `arc_phase=5, ex=2`):**
- `gz`: **`-183.37 → -4.42 → +109.66 → +94.18 °/s`** (đảo chiều vọt dương mạnh trong khi `ref` quay ngược `-52 → +167/-167 PPS`).
- `yaw`: `81.64° → 83.85°`, `fwd = 188.6 mm`, `out = 85.2 mm` (ngắt `pwm = 0/0`).
- **Đính chính:** Không thể kết luận "không tích lũy sai số" chỉ từ `yaw_err` cuối — cần tách rõ `|gz| > 90 °/s`, `yaw_err = +2.3°`, và `pose` (`fwd/out`).

---

## 5. `LC ±12 mm` & `PATH_RUN_ADAPT`

- Trong `37` sự kiện `MAZE,LC` sau `15:00`, có **`12/37` (`32.4%`) chạm/sát trần `±12.0 mm` (`|dx| >= 11.90 mm`)** — **chưa chứng minh** đó là hiệu chỉnh đúng (có thể lệch ngưỡng hoặc `t_delay_s`).
- **`PATH_RUN_ADAPT`:** `0` lần accepted.
- **`PATH_LC`:** cả 3 sự kiện (`151013`, `151028`, `151611`) đều bị **`reason=6` (`LC_REJECT_WINDOW_GATE`)**.

---

## Tiêu chí nghiệm thu đề xuất (chưa thực thi)

1. **Native test:**
   - Replay `151827` tách `entry / curve / exit`, so sánh `R_meas` theo `s` trước/sau spatial rate `ω(ds)`.
   - Shadow replay `M4` xác nhận ghi đủ `raw/applied/pose_before/pose_after` cho cả `delta_cross`, `delta_along`, `delta_yaw`.
   - Unit test `leg=0` đề-pa `38.3 mm` giữ `|gz| < 30 °/s`.
2. **Field test (sau khi Hoàng Anh duyệt từng bước riêng lẻ):**
   - `SS180`: `|dx| <= 5 mm`, `|dy| <= 5 mm`, `|yaw_err| <= 2°`, không chạm `PATH_STRAIGHT_TRACKING` (`15 mm`) và có đối chiếu vị trí vật lý trên sàn.
   - `M4 shadow` A/B: không có bước nhảy `cross` phi vật lý (`|Δcross - Δcross_odom| <= 2 mm` trên `100 ms`), tách riêng hiệu ứng của `M4` với `leg=0`.
   - `LC`: tỷ lệ chạm trần `±12 mm` giảm về gần `0%` sau khi đối chiếu `x_edge` thật trên sa bàn.
