# MODEL_SPEC — Micromouse Motor Physics Model v1.0

**Phạm vi:** Cụm **02. Motor Driver Model (`TB6612FNG`)** + **03. Motor Physics Model v1.0** (`GA12-N20 1500 RPM`, encoder bánh xe `269 PPR`, bánh $D = 34\text{ mm}$).  
**Trạng thái xác thực:** Đã nghiệm thu **không tải** (bánh xe nhấc khỏi sàn, `1 kHz` qua `COM4`, `94` file CSV thực nghiệm). Tải ngoài (`external_load_torque_Nm != 0`) và `SHORT_BRAKE` là mô hình mở rộng **chưa xác thực thực nghiệm trên sa bàn**.

---

## 1. Giả thiết vật lý

### Cấu hình robot sau khi thay động cơ

[robot_physics.h](../../include/robot_physics.h) chứa các hằng số cơ khí dùng chung cho firmware. Bảng ở mục 9 ghi hệ số riêng của hai motor theo kết quả Phase 1.1.

| Đại lượng | Giá trị sử dụng | Cơ sở |
|---|---:|---|
| Khối lượng cân được | 119 g | Cấu hình pin hiện tại. Cân lại khi đổi pin |
| Khối lượng tính toán | 0.120 kg | Tạm lấy 120 g cho mô hình thân xe |
| Động cơ và hộp số | GA12-N20 1500 RPM, 9.6:1 | 9.6 vòng rotor cho mỗi vòng bánh |
| Đường kính / bán kính bánh | 34 / 17 mm | Kích thước danh định |
| Khoảng cách tâm hai bánh | 84 mm | Tay đòn mỗi bên 42 mm theo cấu hình firmware |
| Encoder sau giải mã | 269 count/vòng bánh | 0.397079 mm/count khi lăn thuần túy |
| Driver và lấy mẫu | TB6612FNG, PWM 30 kHz, VM 1 kHz | Dùng PWM thực cấp cho mỗi bánh |
| Điện cảm L | Bỏ qua thành phần L·di/dt | L chưa đo, giữ giá trị null trong dữ liệu nhận dạng |

Khi chạy thẳng, lăn thuần túy và chia đều tải, quán tính tịnh tiến quy về mỗi bánh là $J_{load}=mr^2/2=1.734\times10^{-5}\,\mathrm{kg\,m^2}$. Cộng với $J_0$ ở mục 9 cho dự báo $J_{eff,L}=2.13445\times10^{-5}$ và $J_{eff,R}=2.14010\times10^{-5}\,\mathrm{kg\,m^2}$. Đây là dự báo cần kiểm chứng trên sàn. Khi dùng mô hình ngược mục 8 với mômen tải $mar/2$, giữ $k_A$ không tải để tránh tính hai lần quán tính tịnh tiến. Quán tính quay thân xe quanh trục Z vẫn cần xác định riêng.

Hai bài thử cũ `wall_pid_4cell_96m` và `maze_sensor_capture_96m` trong [platformio_legacy.ini](../../platformio_legacy.ini) còn dùng 1430 count/vòng trong phép quy đổi hoặc thông tin log. Chỉ dùng dữ liệu đúng cấu hình 269 count/vòng cho mô hình này.

### Giả thiết mô hình động cơ

1. **Động học điện nhanh hơn thang `1 ms`:** $L \dot{i} \approx 0$ ở bước thời gian $T_s = 1\text{ ms}$ ($\tau_e = L/R$ chưa nhận dạng được do không có cảm biến dòng; đây là giả thiết rút gọn bậc nhất).
2. **Điện áp trung bình PWM lý tưởng:** Trong chế độ Drive/Short-Brake `30 kHz`, điện áp tương đương đầu cực là $u(t) = \frac{PWM_{\text{applied}}(t)}{1000} V_M(t)$ (chưa tách riêng sụt áp bão hòa MOSFET $V_{DS(on)}$ hoặc tiếp xúc chổi than thành hàm phi tuyến riêng).
3. **Chuyển đổi điện–cơ lý tưởng hệ SI:** $K_{t,w} = K_{e,w}$ (hiệu suất hộp số $\eta$ được hấp thụ vào khối tương đương quy về trục bánh xe).
4. **Cụm truyền động cứng (rigid gearbox):** Bỏ qua độ rơ (backlash) và độ đàn hồi trục.
5. **Điều kiện không tải:** Quán tính $J_0$ là quán tính tương đương trục bánh xe cộng quán tính rotor quy đổi ($N^2 J_m + J_{\text{wheel}}$), **chưa gồm** quán tính tịnh tiến thân robot $M r^2/2$.

## 2. Dẫn xuất phương trình từ Kirchhoff
Với điện áp đầu cực tương đương $u(t)$, điện trở đầu cực đo được $R$ và sức phản điện động $E_{\text{bemf}}(t) = K_{e,w}\omega(t)$:
$$u(t) = R i(t) + L\frac{di}{dt} + K_{e,w}\omega(t)$$
Dưới giả thiết $L\frac{di}{dt} \approx 0$ khi đang **POWERED**:
$$i(t) \approx \frac{u(t) - K_{e,w}\omega(t)}{R}$$
Khi ở trạng thái **HIZ_COAST** (`Motor_Stop()`: `IN1=IN2=LOW, CCR=ARR+1`), cầu H ngắt trở kháng cao sau quá độ ngắn nên:
$$i_{\text{coast}}(t) \approx 0$$

## 3. Chuyển đổi điện–cơ
Mô-men điện từ quy đổi về trục bánh xe:
$$\tau_{\text{em}}(t) = K_{t,w} i(t) = \frac{K_{t,w}}{R}\bigl(u(t) - K_{e,w}\omega(t)\bigr)$$
Trong hệ SI với tổn hao hộp số lý tưởng: $K_{t,w}\;[\text{N}\cdot\text{m/A}] = K_{e,w}\;[\text{V}\cdot\text{s/rad}]$.

## 4. Quy đổi qua hộp số
Đặt tỷ số truyền $N = \omega_m / \omega_w$ ($\omega_m$: tốc độ rotor, $\omega_w$: tốc độ bánh):
- **Tỷ số truyền dùng cho mô hình:** $N = 9.6$ theo [cấu hình robot](../../include/robot_physics.h). Khi dùng hệ số đã quy đổi về trục bánh ở mục 9, chỉ áp dụng trực tiếp các hệ số này.
- **Tỷ số suy ra từ encoder:** $N_{\text{enc}} = \frac{269}{28} \approx 9.607$ dưới giả thiết encoder Hall phía sau rotor là loại `7 PPR × 4 = 28 counts/vòng rotor`.
- **Quan hệ quy đổi:** $K_{e,w} = N K_{e,m}$, $K_{t,w} = N K_{t,m}$, $J_0 = N^2 J_m + J_{\text{wheel}}$. Vì không đo trực tiếp trục rotor trước hộp số, toàn bộ bảng tham số vật lý được báo cáo nhất quán ở **hệ quy chiếu trục bánh xe**.

## 5. Phương trình Newton–Euler
Áp dụng định luật II Newton quay quanh trục bánh xe (có xét mô-men tải ngoài $\tau_{\text{ext}}$):
$$J_0 \dot{\omega} = \tau_{\text{em}} - B_w \omega - \tau_f(\omega, \tau_{\text{net}}) - \tau_{\text{ext}}$$
$$\dot{\theta} = \omega, \qquad n_{\text{counts}} = \frac{269}{2\pi}\theta$$

## 6. Mô hình Driver TB6612FNG: Powered / Coast / Short Brake
Đối chiếu trực tiếp từ [src/motor.c](../../src/motor.c) (`TB6612DriverModel`):
1. **POWERED (`applied != 0`):** `IN1 != IN2`, PWM `30 kHz` (Drive / Short-Brake):
   $$\dot{\omega} = a u - b\omega - c\operatorname{sgn}(\omega) - \frac{\tau_{\text{ext}}}{J_0}, \quad a = \frac{K_t}{R J_0},\; b = \frac{B}{J_0} + \frac{K_t K_e}{R J_0},\; c = \frac{\tau_{c,\text{powered}}}{J_0}$$
2. **HIZ_COAST (`Motor_Stop()`):** `IN1=IN2=LOW, CCR=ARR+1`, dòng $i \approx 0$:
   $$\dot{\omega} = -p\omega - q\operatorname{sgn}(\omega) - \frac{\tau_{\text{ext}}}{J_0}, \quad p = \frac{B}{J_0},\; q = \frac{\tau_{c,\text{coast}}}{J_0}$$
3. **SHORT_BRAKE (`Motor_Brake()` — *mô hình lý tưởng chưa validation*):** `IN1=IN2=HIGH, CCR=ARR+1`, hai đầu cuộn dây nối tắt ($u = 0$ nhưng $i = -K_e\omega/R \neq 0$):
   $$\dot{\omega} = -b\omega - c\operatorname{sgn}(\omega) - \frac{\tau_{\text{ext}}}{J_0}$$
4. **Logic phần cứng bổ sung trong `motor.c`:**
   - Slew-rate limiter mặc định: tăng `20‰/ms`, giảm `30‰/ms`.
   - Guard khởi động `1 ms` ([motor.c:385-393](../../src/motor.c#L385-L393)): khi thoát từ `applied == 0`, giữ `IN1=IN2=LOW` (`HIZ_COAST`) đúng 1 tick `TIM11` trong khi `TIM2->CCR` nạp duty đầu tiên (khớp với sụt áp trễ `1 ms` thấy ở `T1` từ `t_ms=2 -> 4`).
   - Dead-time đảo chiều: `MOTOR_REVERSE_GAP_MS = 30 ms` Hi-Z khi đổi dấu (kể cả chuỗi `forward -> 0 -> reverse` hoặc sau `stop_hiz()`).
   - Brake release guard: `2 ms` trung tính khi thoát `Motor_Brake()`.

## 7. Mô hình Ma sát Static–Coulomb–Viscous & Hysteresis
Thực nghiệm Low-Speed `Phase 1.1` (`16` bài Staircase + `60` lượt Breakaway) chứng minh:
- Vùng chết từ trạng thái nghỉ: `<= 50–75‰` (`<= 0.39–0.58 V`) không chuyển động (`0/3`).
- Vùng chuyển tiếp ngẫu nhiên: `75–100‰` (`0.58–0.77 V`, xác suất khởi động `1/3` đến `2/3`).
- Ngưỡng **Breakaway tin cậy `3/3`:** `125‰` (**`0.965 V`**).
- Ngưỡng **Min Running (bậc thang giảm):** `0.773 V` (`L`), `0.580 V` (`R+`) / `0.773 V` (`R-`).

Do đó, `MotorPhysicsModelV1` triển khai máy trạng thái **STICK / SLIP** thực sự:
- Khi đang **STICK** ($\omega = 0$): tính tổng mô-men $\tau_{\text{net}} = \frac{K_t}{R}u - \tau_{\text{ext}}$ (khi `POWERED`) hoặc $-\tau_{\text{ext}}$ (khi `HIZ_COAST`/`SHORT_BRAKE`). Chỉ chuyển sang **SLIP** nếu $|\tau_{\text{net}}| > \tau_{\text{static,eq}} = \frac{K_t}{R} V_{\text{breakaway,model}}$ ($V_{\text{breakaway,model}} = 0.90\text{ V}$ nằm trong dải $[0.772, 0.965]\text{ V}$).
- Khi đang **SLIP**: tích phân RK4 phương trình Coulomb–Viscous động ($c \approx 158.7 / 137.2\text{ rad/s}^2$, $k_S \approx 0.234 / 0.205\text{ V}$). Khi $\omega$ cắt qua `0`, chỉ khóa lại **STICK** nếu $|\tau_{\text{net}}| \le \tau_{\text{static,eq}}$.

## 8. Forward và Inverse Motor Model
- **Forward Model:** `(pwm_applied, vbat_V, driver_state, external_load_torque_Nm) -> (theta, counts, omega, pps, pps_ema, bemf, i_hat, tau_hat, p_cu, is_sticking)`
- **Inverse Model (`feedforward_voltage`):**
  $$V_{\text{ff}} = k_S \operatorname{sgn}(\omega_d) + k_V \omega_d + k_A \dot{\omega}_d + \frac{R}{K_t}\tau_{\text{ext}}, \qquad k_S=\frac{c}{a},\; k_V=\frac{b}{a},\; k_A=\frac{1}{a}$$

## 9. Bảng tham số chuẩn hóa (`motor_parameters.json`)
Nguồn duy nhất: [results/motor_system_identification_phase1_1/motor_parameters.json](../../results/motor_system_identification_phase1_1/motor_parameters.json).

| Tham số | Đơn vị | Motor Trái (`L`) | Motor Phải (`R`) | Phân loại |
|---|---|---:|---:|---|
| $R$ | $\Omega$ | `12.2` | `12.2` | `MEASURED` |
| $L$ | H | `None` | `None` | `NOT IDENTIFIED` |
| $N_{\text{nom}}$ / $N_{\text{enc}}$ | — | `9.6` / `9.607` | `9.6` / `9.607` | `ASSUMED` / `DERIVED` |
| $a$ | $\text{rad}/(\text{s}^2\cdot\text{V})$ | `678.45 ± 1.25` | `668.96 ± 1.55` | `IDENTIFIED` |
| $b$ | $1/\text{s}$ | `23.808 ± 0.046` | `23.473 ± 0.058` | `IDENTIFIED` |
| $c$ (Powered) | $\text{rad}/\text{s}^2$ | `158.67 ± 0.48` | `137.16 ± 0.58` | `IDENTIFIED` |
| $p$ (Coast) | $1/\text{s}$ | `1.3203 ± 0.0031` | `1.3011 ± 0.0028` | `IDENTIFIED` |
| $q$ (Coast) | $\text{rad}/\text{s}^2$ | `151.50 ± 0.26` | `156.75 ± 0.24` | `IDENTIFIED` |
| $V_{\text{breakaway}}$ (3/3) | V | `0.9651` | `0.9650` | `MEASURED` |
| $V_{\text{min,running}}$ (`+`/`-`) | V | `0.7735` / `0.7732` | `0.5798` / `0.7728` | `MEASURED` |
| $K_{e,w} = K_{t,w}$ | $\text{V}\cdot\text{s/rad}$ | `0.033145` | `0.033144` | `DERIVED` ($K_t=K_e$) |
| $J_0$ (không tải) | $\text{kg}\cdot\text{m}^2$ | `4.0045e-6` | `4.0610e-6` | `DERIVED` |
| $B_w$ | $\text{N}\cdot\text{m}\cdot\text{s/rad}$ | `5.2870e-6` | `5.2838e-6` | `DERIVED` |
| $\tau_{c,\text{powered}}$ | $\text{mN}\cdot\text{m}$ | `0.6354` | `0.5570` | `DERIVED` ($c J_0$) |
| $\tau_{c,\text{coast}}$ | $\text{mN}\cdot\text{m}$ | `0.6067` | `0.6366` | `DERIVED` ($q J_0$) |
| $\tau_{\text{static,eq}}$ (`0.90 V` / `0.965 V`) | $\text{mN}\cdot\text{m}$ | `2.445` / `2.622` | `2.445` / `2.622` | `DERIVED` |
| $k_S$ | V | `0.2339` | `0.2050` | `DERIVED` ($c/a$) |
| $k_V$ | $\text{V}\cdot\text{s/rad}$ | `0.035091` | `0.035088` | `DERIVED` ($b/a$) |
| $k_A$ | $\text{V}\cdot\text{s}^2/\text{rad}$ | `0.001474` | `0.001495` | `DERIVED` ($1/a$) |

## 10. Quy trình nhận dạng Phase 1 và Phase 1.1
- **Phase 1 ([tools/motor_system_identification.py](../../tools/motor_system_identification.py)):** dùng `T1, T2` (`1000‰` đơn biên độ). Phát hiện `pps_l/r` bị lọc EMA `0.10` (`tau ≈ 9.5 ms`), chuyển sang fit trực tiếp góc tích lũy thô $\theta(t)$ bằng Output-Error Levenberg–Marquardt. Do `corr(a, c) = +0.902` trên step đơn biên độ, `c` hội tụ về `0`.
- **Phase 1.1 ([tools/motor_system_id_phase1_1.py](../../tools/motor_system_id_phase1_1.py)):** bổ sung `84` file mới ở `1 kHz` (`16` Staircase `10..400‰`, `60` Breakaway `50..150‰`, `8` Coast-down đa tốc độ `250..850‰` về `0`). Kích thích đa biên độ phá vỡ cộng tuyến `(a, c)` ($\kappa(J)$ giảm từ `10,546` xuống `~920`) và `c` hội tụ tự nhiên về `158.7 / 137.2 rad/s²` (tương thích `q = 151.5 / 156.7`).

## 11. Phân tích Identifiability và Uncertainty
- Độ bất định tham số động học chính rất nhỏ (`CI95`: `a < 0.25%`, `b < 0.25%`, `c < 0.45%`, `p < 0.25%`, `q < 0.20%`).
- `corr(p, q)` cải thiện từ `-0.993` (Phase 1, Coast chưa chạm `0`) xuống **`-0.943`** (Phase 1.1, Coast về `0`).
- Tham số suy ra $J_0 \propto 1/R$ nhạy tuyến tính với sai số đo $R$ (`±5%` trên $R$ dịch $J_0$ khoảng `±5%`).

## 12. So sánh riêng module động cơ với Type6
Đối chiếu [mã điều khiển Type6 tại 6e151e0](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Src/ctrl_task.cpp#L115-L205) cho thấy Type6 **có bù trước điện áp dựa trên mô hình vật lý**. Mã dùng khối lượng, quán tính thân, gia tốc dọc và góc để dự báo dòng từng bánh, tính sụt áp điện trở và sức phản điện động, rồi ghép phản hồi vận tốc và tốc độ góc. Phép tính này bỏ qua động học điện cảm. Xem [phân tích điều khiển, perception và kế hoạch thử tốc độ cao trên PTIT](TYPE6_HIGH_SPEED.md).

Theo tài liệu tham chiếu [deep-research-report.md](file:///C:/Users/HoangAnh/.gemini/antigravity/brain/7035320c-314b-44d4-8357-de6420c74917/.user_uploaded/media_1797397424685_634302c6.md#L1035-L1039):
- **Type6 (`satoshihamasuna/micromouse_type6`):** dùng `STM32F411CEU6`, 2 brushed DC `Holyton HT02`, 2 driver `DRV8835` và encoder `MA702`; trong mã công khai được khảo sát không có mô hình first-principles $(R, L, K_e, K_t, J)$ tích hợp đầy đủ trong bộ điều khiển.
- **Hệ hiện tại (`Micromouse-EC-PTIT`):** dùng `STM32F411CEU6`, 2 motor hộp số `GA12-N20 1500 RPM (~9.6:1)`, 1 driver kép `TB6612FNG` (`30 kHz`), encoder từ Hall `269 PPR`, cộng thêm phép đo `VM 1 kHz` tại `PA7` và đã nhận dạng định lượng tách bạch `Powered / Hi-Z Coast / Static Breakaway` cho cả 2 bánh. Không suy diễn/so sánh số liệu chưa được công bố của Type6.

## 13. Validation trên toàn bộ `94` file thực nghiệm (`104` lượt đánh giá)
Nguồn tổng hợp: [validation_all_94_files.csv](../../results/motor_system_identification_phase1_1/validation_all_94_files.csv) (tạo bởi [validate_motor_physics_model_v1.py](../../tools/validate_motor_physics_model_v1.py)).

| Nhóm thực nghiệm | Số lượt | Mean NRMSE | Max NRMSE | Mean Count RMSE | Breakaway Acc | Ghi chú |
|---|---:|---:|---:|---:|---:|---|
| **Dataset A (`T1..T4`)** | `8` | `0.647%` | `0.756%` | `11.79 cnt` | `100.0%` | `T1..T4` (bao gồm đảo chiều & 4Q PID) |
| **Slew Sweep (`SR_5..1000`)** | `12` | `0.729%` | `0.956%` | `9.78 cnt` | `100.0%` | Validation ngoại suy dải slew `5..1000‰/ms` |
| **Coast Multi (`250..850‰`)** | `8` | `1.030%` | `1.538%` | `8.73 cnt` | `100.0%` | Sai số `coast_stop_time`: `-1..-23 ms` (`< 4%`) |
| **Staircase (`10..400‰`)** | `16` | `7.979%` | `27.834%` | `26.95 cnt` | `81.2%` | `STAIR_*_MID_DESC`: `0.99% – 1.44%`; lệch ở bước `100‰` ngẫu nhiên |
| **Breakaway (`50..150‰`)** | `60` | — | — | `7.88 cnt` | `88.3%` | `7/60` ca lệch rơi đúng vào vùng ngẫu nhiên `75–100‰` |

### Đồ thị minh chứng thực nghiệm

![Giải thích mâu thuẫn c=0 vs c=q trên sai số encoder tích lũy](../../results/motor_system_identification_phase1_1/figures/fig01_task1_c0_vs_cq.png)
*Hình 1 (`fig01_task1_c0_vs_cq.png`, nguồn CSV: `SR_5.csv`, `T4_PID_TRANSITION.csv`, script: `tools/motor_system_id_phase1_1.py`): Bỏ `c` (`c=0`) gây trôi tới `-180 counts` trên `T4`, trong khi giữ `c=q` giảm sai số 4.8–19×.*

![Đặc tính điện áp - vận tốc dải thấp và trung bình](../../results/motor_system_identification_phase1_1/figures/fig02_steady_u_vs_omega_low_mid.png)
*Hình 2 (`fig02_steady_u_vs_omega_low_mid.png`, nguồn CSV: `STAIR_*.csv`, script: `tools/motor_system_id_phase1_1.py`): Đường đặc tính xác lập `10..400‰` cho thấy deadzone `<= 0.58 V` và tính tuyến tính cao từ `0.77 V` trở lên.*

![Vùng chết, hysteresis và xác suất breakaway](../../results/motor_system_identification_phase1_1/figures/fig03_hysteresis_and_breakaway.png)
*Hình 3 (`fig03_hysteresis_and_breakaway.png`, nguồn CSV: `STAIR_*.csv`, `BRK_*.csv`, script: `tools/motor_system_id_phase1_1.py`): Xác suất khởi động từ 0% (`50‰`) qua vùng ngẫu nhiên (`75–100‰`) lên 100% (`125‰ = 0.965 V`).*

![Coast-down đa tốc độ về 0 PPS](../../results/motor_system_identification_phase1_1/figures/fig04_coast_multi_speed.png)
*Hình 4 (`fig04_coast_multi_speed.png`, nguồn CSV: `COAST_L/R_250..850.csv`, script: `tools/motor_system_id_phase1_1.py`): Giảm tốc Hi-Z từ `250..850‰` về đúng `0` khớp sát (`R² = 0.9998`, `corr_pq = -0.943`).*

![Kiểm chứng Phase 1.1 trên T2, SR_5, Staircase giảm và T4](../../results/motor_system_identification_phase1_1/figures/fig05_phase1_1_validation.png)
*Hình 5 (`fig05_phase1_1_validation.png`, nguồn CSV: `T2`, `SR_5`, `STAIR_L_POS_MID_DESC`, `T4`, script: `tools/motor_system_id_phase1_1.py`): NRMSE đều dưới `0.85%` trên cả tăng tốc, giảm bậc thang và PID 4Q.*

## 14. Giới hạn và phạm vi hợp lệ
1. Chưa kiểm chứng thực nghiệm trên sa bàn (`external_load_torque_Nm = 0` khi nhận dạng); cần Phase 2 trên mặt sàn để xác định $J_{\text{eff}}$ có tải và hiệu suất truyền lực bánh–sàn.
2. Chưa có thực nghiệm tách riêng chế độ `SHORT_BRAKE`.
3. Vùng khởi động `75–100‰` (`0.58–0.77 V`) mang bản chất ngẫu nhiên (`1/3–2/3`) tùy vị trí chổi than/răng hộp số; mô hình dùng ngưỡng xác định `0.90 V`.
4. Điện cảm $L$ và sụt áp nguồn pin ($R_{\text{bat}}$) chưa thuộc phạm vi đóng gói `v1.0`.
