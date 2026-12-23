# Motor Physics Model v1.0 (Blocks 02 & 03)

**Trạng thái:** Đóng gói hoàn chỉnh (không tải, bánh nhấc khỏi sàn) · **Nhánh:** `phys-modeling` · **Ngày:** 2026-12-17

## 1. Thành phần đóng gói
- Module mô phỏng: [tools/motor_physics_model_v1.py](../../tools/motor_physics_model_v1.py)
  - `TB6612DriverModel`: mô phỏng slew-rate limiter (`20/30‰/ms`), `Motor_Stop()` Hi-Z, và khoảng chết đảo chiều `30 ms`.
  - `MotorParams` dùng tham số quy đổi trục bánh (269 count/vòng, đường kính 34 mm, tỷ số truyền 9.6:1). Giá trị 269/28 ≈ 9.607 chỉ dùng đối chiếu encoder. Xem [cấu hình vật lý và giả thiết tải](MODEL_SPEC.md#cấu-hình-robot-sau-khi-thay-động-cơ).
  - `MotorPhysicsModelV1`: bộ tích phân RK4 `1 kHz` kết hợp `POWERED` / `HIZ_COAST` / `SHORT_BRAKE` + static breakaway, xuất $\theta, \omega, \text{PPS}, \hat{i}, \hat{\tau}_m, \hat{P}_{Cu}$.
- Test hồi quy: [tests/regression/motor_physics_model_v1_test.py](../../tests/regression/motor_physics_model_v1_test.py)
- Báo cáo nhận dạng gốc: [results/motor_system_identification_phase1_1/report.md](../../results/motor_system_identification_phase1_1/report.md)

## 2. Cách sử dụng nhanh (Python)

```python
from motor_physics_model_v1 import DEFAULT_LEFT_PARAMS, MotorPhysicsModelV1, TB6612DriverModel

driver = TB6612DriverModel(rise_rate=20, fall_rate=30, reverse_gap_ms=30)
motor = MotorPhysicsModelV1(DEFAULT_LEFT_PARAMS)

for ms in range(600):
    pwm, state = driver.step_1ms(1000)
    out = motor.step(dt_s=0.001, pwm_applied_permille=pwm, vbat_V=7.85, driver_state=state)
```

## 3. Phạm vi hợp lệ của v1.0
- Áp dụng cho chế độ **không tải** (bánh nhấc khỏi sàn, $J_w \approx 4.00\text{–}4.06 \times 10^{-6}\text{ kg}\cdot\text{m}^2$).
- Chưa bao gồm **01. Battery Physics Model** (cần nối thêm $V_{bat}(i)$ nếu không cấp `vbat_V` đo thực) và **04–05. Body & Wheel–Ground Dynamics** (quán tính tịnh tiến $M r^2/2$ và ma sát lăn khi đặt robot xuống sàn).
