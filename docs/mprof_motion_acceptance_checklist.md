# MProf — checklist đồng bộ và nghiệm thu motion trên robot enc-269

**Phạm vi bản đồng bộ:** Straight, Pivot 90/180, Front Align hữu hạn và SS90E/F MProf dùng chung lõi tham chiếu/điều kiện kết thúc. Mode 7 và MazeRun vẫn có shell điều phối, điểm vào/ra và bảo vệ nhiệm vụ khác nhau. Diagonal/Mode 5 path executor chưa đồng bộ.

**Mục tiêu:** kiểm chứng từng primitive trên Dashboard (Mode 7 System Test), sau đó kiểm chứng chính primitive đó trong MazeRun. Không gọi kết quả mô phỏng/native là nghiệm thu robot thật. Các ngưỡng dưới đây là **mục tiêu nghiệm thu thực nghiệm đề xuất**, không phải các ngưỡng fault hiện có trong firmware.

## 0. Chuẩn bị và ghi điều kiện thử

- [ ] Update branch `phys-modeling`, ghi SHA hiện tại. Build và nạp đúng `pio run -e mode_menu_mprof` / `pio run -e mode_menu_mprof -t upload`; không mass erase vì mất Flash hiệu chuẩn/map/profile.
- [ ] Mở lại đúng `tools/classic_spp_dashboard.py` từ checkout mới, kết nối SPP COM của robot. Chỉ nhấn Start sau khi profile/config báo ACK/verified. Kiểm tra nút Stop hoạt động; không để tay hoặc vật cứng trong đường chạy.
- [ ] Ghi ngày, SHA, firmware, điện áp pin, kích thước bánh, tải, bề mặt, tốc độ PPS thực, profile, thông số PID, phiên bản IR/LC, thiết lập FA, số lượt và chiều. Không so sánh khi khác pin/sàn/profile mà không ghi rõ.
- [ ] Dùng thước đánh dấu tâm trục bánh và tâm từng ô 180 mm; quay video vuông góc từ trên xuống nếu có thể. Encoder mới: 269 counts/vòng bánh, khoảng 0,39735 mm/count, 453 counts/ô; 1130 PPS ≈ 449 mm/s. Đánh giá sai lệch vị trí bằng thước/video độc lập, không chỉ encoder nội bộ.
- [ ] Chụp hoặc export map chuẩn trước khi thử. Giữ đủ khoảng cách dừng, người có thể ngắt nguồn/Stop. Nếu cọ tường, mất kiểm soát, sai map, fault hoặc dừng bất thường thì dừng bài, giảm tốc, giữ log. Không nới guard để lấy PASS.

## 1. Calibration bắt buộc trước chạy

Dashboard: `Calib Mode 1` → Calibration Hub, chọn mục → `Start / Save`, theo dõi Status; hoặc menu Main → Calibration.

- [ ] `IR WALL/OPEN`: đo đúng thế có tường/không tường theo hướng dẫn, lưu Flash. `MPU Bias`: robot đứng yên, không chạm.
- [ ] `Center (DW+FA)`: đặt tâm trục bánh đúng tâm ô chuẩn có tường hai bên và tường trước; lưu cả hai bộ reference. `Cal Status`: IR/MPU/DW/FA OK.
- [ ] **LC** phải lấy lại sau lần ghi IR mới. Tham chiếu [calibration_hub.md](mode_menu/calibration_hub.md). Dùng khoảng 180 mm đã đo ngoài sàn, bánh thẳng, motor không chạy.
  - `Post Sweep`: chỉ có cột hai bên, không có toàn tường.
  - `Wall Lost Sweep`: tường hai bên lúc đầu → mất tường.
  - `Wall Enter Sweep`: vùng trống lúc đầu → xuất hiện tường.
  - Với **mỗi loại 3 sweep hợp lệ**, chờ `LC_CAL,START`, đẩy đều 30–80 mm/s (không vượt 120 mm/s, không lùi), dừng tại 180 mm, giữ yên ≥300 ms. Yaw ≤5°, chênh hai encoder ≤6 mm theo guard firmware. Đưa robot về mốc bắt đầu giữa các lượt; làm đủ 9 sweep trước khi reboot.
- [ ] `Save LC`: phải có `CALH,LC_SAVE,status=0`, `Cal Status` báo LC OK; nếu GAPS/BAD_PUSH/NEEDS_3_VALID_SWEEPS… thì thu lại đúng sweep, không nhập ngưỡng tùy ý. Reset MCU rồi đọc lại Cal Status.
- [ ] Khi test, `DW,LC_CONFIG` và `MAZE,LC_CONFIG` phải báo nguồn Flash, status=0, enabled=1. Kiểm tra sự kiện correction thật trên đường có landmark: LC edge=1 POST, 2 WALL_LOST, 3 WALL_ENTER; `dx100` và `cum100` là 0,01 mm. Ghi rejected gate nếu không nhận sự kiện. Không đòi event trên đoạn không có landmark.

## 2. Cách ghép profile để so sánh đúng

Dashboard `Double Wall (IR)` (Main → System Test → IR Test → Double Wall → Calibrate + Run) có khung **Wall PID + Gyro Fusion (Flash)**. Chọn SEARCH/FAST/SPEED, đợi đọc Flash; thay đổi rồi `Save to Flash`, đợi ACK và đọc lại. Cài tường/gyro giống điều kiện MazeRun; không dùng gyro-off khi nghiệm thu tương đương.

| Profile | Kp / Ki / Kd | Cap PPS | Speed PPS mặc định | Kg | MazeRun chọn profile |
|---|---:|---:|---:|---:|---|
| SEARCH | 1100 / 0 / 15 | 300 | 1130 | 4,5 | Mode 2 Run Slow |
| FAST | 950 / 0 / 18 | 420 | 2517 | 3,8 | Mode 3/4/5, Fast PPS < 3200 |
| SPEED | 850 / 0 / 16 | 520 | 3775 | 3,2 | Mode 3/4/5, Fast PPS ≥ 3200 |

- [ ] Các con số trên là mặc định trong firmware; **giá trị đọc từ Flash mới có thẩm quyền**. Không chạy SPEED nếu chưa đạt SEARCH/FAST.
- [ ] Maze tab có Base PPS (Mode 2) / Fast PPS (Mode 3/4/5) độc lập với speed lưu trong profile. Đặt **cùng actual PPS** ở hai bài, nhấn Apply config trong Maze tab. Ví dụ nếu Fast PPS Maze là 1760 thì test Flash FAST cũng phải 1760, không phải 2517.
- [ ] So khớp `DW,STRAIGHT_CFG` với `MAZE,STRAIGHT_CFG`: cùng law=SHARED_MPROF_V1, profile, speed_pps, cap. Khác điểm vào/ra hoặc có arc approach thì envelope có thể khác hợp lệ; chỉ so đoạn corridor tương đương.
- [ ] Double Wall profile nằm trong Flash. FA finite dùng chung RAM config trong phiên bật máy (sửa bằng Apply FA Config, Maze và DW snapshot lúc bắt đầu run, hold=0); reset MCU trở về mặc định. Pivot MProf có profile cố định chung, Apply motion không thay luật pivot này. SS90E/F standalone chọn mặc định profile Maze, nhưng custom Turn Arc RAM không thay Maze preset; đọc ACK và khớp các trường trước khi thử tương đương.

## 3. P0 — Straight / Double Wall

Menu chính xác: `Double Wall (IR)` → chọn profile → `Save to Flash` khi cập nhật → Start. Baseline encoder nếu cần: `Mode khác ▾` → `Multi-Box (+MPU)` / `Multi-Box (Enc)`; 1 ô dùng `1 Box (+MPU)` / `1 Box (Enc)`. MultiBox là baseline encoder/heading, **không** chứng minh cùng law wall PID với MazeRun.

- [ ] Đặt xe centered giữa hành lang. Test SEARCH 1 ô, 3 ô, 5 ô; mỗi layout ≥3 lượt hợp lệ; giữ nguyên hướng ban đầu. Nếu `Rounds=3` bao gồm quay đầu và FA, tách đoạn STRAIGHT khỏi pivot/align theo log; với baseline ban đầu chọn Rounds=1.
- [ ] Kiểm tra 4 tình huống tường: cả hai bên (mask 3), chỉ trái (1), chỉ phải (2), không bên (0/gyro hold). Bố trí chỗ mất/xuất hiện tường ở ô giữa để thử LC; đo qua mốc vật lý từng tâm ô.
- [ ] Giữ FA cuối đoạn OFF nếu muốn đo dừng straight thuần; ON để nghiệm thu Straight→FA ở bước 7.
- [ ] So với Mode 2 có đoạn chạy thẳng liên tục cùng SEARCH profile, cùng 1130 PPS; Mode 3/4 cùng Fast PPS khi lên FAST. Không dùng mẫu đầu/cuối, turn/FA cho metric cruise.
- [ ] Mục tiêu: ≥3/3 không lỗi/va/tắc; tốc độ trung bình đo ở cruise lệch ≤10% ref, RMS tracking normalized ≤10%, không có chênh duty kéo dài do saturation. Tâm trục xuất/nhập mỗi ô lệch dọc ≤10 mm, lệch ngang ≤10 mm, heading cuối ≤3°, sai số đích đường thẳng ≤15 mm/5 ô. Không tự giảm về gần 0 giữa các ô liên tục (trừ khi dừng thật theo map).
- [ ] LC: nhận đúng post/lost/enter trên layout; ghi dx/cum trước và sau, target có hiệu chỉnh khi event hợp lệ; không nhảy cell, không bù khi đã sai hướng, không ghi tường sang ô khác. Mục tiêu ≥90% landmark dự kiến nhận đúng trên các lượt, không false accept rõ ràng. Mỗi correction không vượt giới hạn cấu hình; so sai lệch vật lý với và không có LC trong baseline an toàn, không tắt bảo vệ.

## 4. P1 — Front Align

Menu: Main → System Test → IR Test → Front Align → `Run Saved` (ưu tiên) hoặc `Calibrate + Run` khi cố ý làm mới. Quick `Front Align (IR)` vào submenu. Sau hiệu chuẩn, kiểm tra cặp L90/R90 reference đọc từ Flash; `Apply FA Config` chờ ACK.

- [ ] Mặc định FA MProf khi chưa tune RAM: Kp Dist 2200, Ki Dist 110, Kd Dist 15, Kp Yaw 1100, Kd Yaw 11, Kg Gyro 0,90, Max PPS 1600, Max PWM 650; **bỏ Hold liên tục** để tự kết thúc giống MazeRun. Nếu đã Apply FA Config, MazeRun và DW đọc cùng RAM config này lúc bắt đầu, đối chiếu `MAZE,FA_CFG` với `FA,VALUES`/ `FA,START`.
- [ ] Thử ba tư thế bắt đầu: đúng tâm/hướng, lệch gần/xa khoảng ±10–20 mm, lệch yaw ±5°; mỗi bên/điều kiện 3 lượt từ pose đánh dấu. MazeRun: kết thúc hành lang có tường thật, và dead-end có pivot tiếp.
- [ ] Mục tiêu ≥3/3 mỗi kịch bản đạt `FA,RESULT` aligned=1, locked=1, sai số vị trí sau align ≤5 mm, heading vật lý ≤2°, ổn định trong ≤1,5 s từ lúc điều khiển align bắt đầu, không dao động hoặc mất tường. Log `FA_CSV` l90/r90 refs, ed/ey, ref/measured PPS, pwm, aligned/settle, yaw/gyro, ms.
- [ ] Maze `MAP_PREALIGN` → `MAP_REOBSERVE` đúng nếu front quá gần. Sau pivot chỉ align nếu `SIDE_ALIGN_VERIFY` xác nhận tường; không ghi wall giả do ADC phản xạ tường trước.

## 5. P2 — Pivot

Menu: `Mode khác ▾` → `Pivot 90° L`, `Pivot 90° R`, `Pivot 180° L`. Hoặc Main → System Test → MPU Test → `Pivot 90 Left/Right`, `Pivot 180 Left/Right`. Chọn MPU (không encoder-only) để đo góc. MProf pivot dùng profile cố định chung (1150 PPS tối đa, 1000‰ cap, sai số 1,6°, gyro <20°/s trong 6 tick); không đổi panel Motion để tune luật này. Đọc `PIVOT,START,law=SHARED_MPROF_V1` và `MAZE,PIVOT_CFG`.

- [ ] Đánh dấu tâm trục bánh, chọn không gian thoáng; chạy 90° trái/phải, 180° trái/phải ≥5 lượt mỗi loại, rồi bốn pivot 90° liên tiếp trở lại hướng cũ.
- [ ] Mục tiêu sai số cuối ≤2° (90°), ≤3° (180°); tâm trục dịch ≤5 mm; sau khi dừng không trôi thêm >1°, gyro gần 0; không reverse/saturation kéo dài, không fault. Bốn pivot 90° trở về sai số góc ≤4° và tâm ≤10 mm.
- [ ] So `PIVOT_CSV` angle/yaw/gyro, target và phase, ref_l/ref_r, speed_l/r, pwm, dl/dr, thời gian ổn định. Đối chiếu Maze pivot theo `MAZE,SEG,kind=PIVOT` và `SEG_DONE` + debug. Cùng luật reference nhưng riêng guard nhiệm vụ, điểm gốc yaw và kiểm tra dừng bánh; ghi rõ khác biệt.

## 6. P3 — SS90E/F độc lập (chưa chạy speedrun)

Menu: `Motion Turn ▾` → chọn `Chiều: Trái (+1)` (bỏ tích = phải −1), chọn `SS90E 90°` hoặc `SS90F Fast`; tương đương Main → System Test → Motion Turn → SS90E/F. Panel Motion Turn Arc (RAM): kiểm tra `Speed mm/s`, `Max W dps`, `Alpha dps²`, `Entry mm`, `Exit mm`, `Angle Kp`, `Gyro Kg`, `Heading Kp`, `Max PWM`. Chọn đúng Sự kiện, Bên cảm biến nếu dùng course, nhập mốc/lead theo layout thực để có approach đang chạy; **0/0 là direct arc từ đứng yên**, chỉ để sàng lọc, không tương đương arc vào liên tục trong Maze. `Apply Turn Arc` → ACK → Start.

- [ ] Test mức thấp/đúng preset trước; test parity với cùng config/executor: Maze MProf hiện ghi nominal 335 mm/s, max W 255 dps, alpha 6000 dps², entry 3,5 mm (2,5 khi handoff arc), exit 7 mm, Angle Kp 10,5, Gyro Kg 0,90, Heading Kp 9. Preset mặc định SS90E/F MProf standalone dùng chung hiệu chuẩn Maze; nếu đã chỉnh custom thì đọc ACK và khớp `MAZE,ARC_CFG`. Handoff chain có entry 2,5 mm khác test độc lập (3,5 mm). Không tăng tốc nếu đường course không đủ rộng.
- [ ] Đánh dấu tâm xuất phát, điểm bắt đầu cua, tâm ô đổi hướng và đoạn đi tiếp. 90° trái/phải, SS90E trước SS90F; 5 lượt mỗi chiều/mức speed. Thử cả có cạnh tường/post và không cạnh nếu chế độ fallback được phép. Ghi sự kiện trigger và vị trí thật.
- [ ] Mục tiêu ≥5/5 mỗi chiều; hoàn tất với góc 90° ±3°, không có plateau kéo dài gần 87,5° khi robot vẫn tiến, gyro ở handoff ≤20 dps, projection forward ở tâm ô 180 ±10 mm (MazeRun). Standalone `TURN,ARC_POSE` tính từ điểm vào arc, cộng entry10 nếu test bắt đầu đúng tâm ô; không trộn đoạn post-arc braking trong TURN,RESULT. Ghi outgoing thô và hiệu dụng, sai lệch thực ≤10 mm; không cắt cố định về 86 mm làm mất odometry, không vượt guard 135 mm. Không có ARC_POSITION/ARC_YAW/ARC_EXIT_POSE/FRONT fault hoặc cọ tường. Ưu tiên pose hơn thời gian nhanh.
- [ ] Đọc `TURN,RESULT` (reason, yaw_cd, target_cd, err_cd, dist10, run_dist10, triggered, locked, exit_reason, terminal_settle), `TURN_CSV` (settle, exit), `TURN,ARC_POSE`; Maze: ARC_DECISION/ARC_EXIT/SEG_DONE và debug CSV arc_fwd/out/exit_travel, gyro, v_ref/w_ref. So khớp tốc độ vào, chiều, pose ban đầu, nguyên nhân exit, thời gian và vị trí, không so tổng thời gian từ Start với riêng arc.

## 7. Tổ hợp bắt buộc trước chạy maze hoàn chỉnh

| Bài | Bố trí | Số lượt tối thiểu, mục tiêu |
|---|---|---|
| A | Straight 3–5 ô liên tục | 3, không sai tâm hoặc dừng giữa ô |
| B | Straight → FA → Pivot 90°/180° → Straight | 5 mỗi hướng, đúng tâm sau align/pivot, không tường giả |
| C | Straight → SS90E trái/phải → Straight thêm 1–3 ô | 5 mỗi hướng, tracking offset arc đúng, pose đích ≤15 mm |
| D | Hai arc nối nhau hoặc arc → một ô → arc (LL/RR/LR/RL) | 3 mỗi tổ hợp, không dồn lỗi encoder/yaw; kiểm chứng cả fallback pivot an toàn |
| E | Maze Mode 2 Run Slow: 6×6 chuẩn, end=1 (đích và về) | 3 lượt liên tiếp, SOLVED/DONE hợp lệ theo log, không cập nhật tường sai, đúng vị trí về |
| F | Mode 3 Run Faster rồi Mode 4 A* trên map đã xác minh | 3 lượt/mode ở FAST an toàn, rồi tăng dần nếu đạt; không FRONT_TOO_CLOSE, ARC lỗi hoặc sai pose |

- [ ] Với map cũ đã bị ghi sai: export bản sao; nếu cần thì người vận hành Reset Map, dò lại theo thực tế. Không coi tường do robot tự ghi là ground truth.
- [ ] So lần chạy cùng layout với / không tick `Run Slow: Đo lại tường từng ô`, chú ý option này chủ động thay đổi lookahead; ghi rõ recheck=0/1.
- [ ] Không tăng speed quá 1 mức hoặc thay nhiều PID cùng lúc. Nếu một primitive fail, quay lại bài riêng biệt, lưu log, chỉnh và lặp toàn bộ bài bị ảnh hưởng.
- [ ] Mode 5 Speedrun / diagonal để sau: `Motion Turn ▾` → `Diag Straight`, SD45 In/DS45 Out, SD135 In/DS135 Out, DD90 theo các hướng. Hiệu chuẩn diagonal riêng (Diag F/R ±10, ±5, 0), kiểm nghiệm từng motion rồi nối path. Chỉ chạy Mode 5 khi kiểm chứng parity path-controller riêng, clearance, heading/pose; lỗi PATH_ARC_EXIT trước đây không được xem là đã chữa chỉ nhờ sửa SS90E/F.

## 8. Thu log và kết luận

Dashboard tự lưu dưới `logs/spp_runs/` trong repo. Double Wall, Front Align, Pivot và Arc có .events.txt bên cạnh CSV; Arc còn có .observations.csv. Không ghi đè: mỗi lượt một timestamp; chờ RESULT và log debug xong mới chạy lượt tiếp.
- LC: `calibration/longitudinal/{post,wall_lost,wall_enter}/`.
- Straight: `mode 7 - ir test - double wall/{center_calibration,multi_box_forward}/` (thư mục con số cells/rounds).
- FA: `mode 7 - ir test - front align/{center_calibration,align}/`.
- Pivot: `Mode 7 - MPU Test - Pivot ... - <timestamp>_<COM>/continuous_data.csv`.
- Arc: `mode 7 - motion turn/{SS90E_L,SS90E_R,SS90F_L,SS90F_R,...}/`.
- Maze: `maze_runs/<timestamp>_<COM>.csv`, `.events.txt`, `.debug.csv` (đầy đủ 3 file). Đối chiếu `DEBUG_END,unsent/live_drops`, RESULT drops/ev_drops; 200 Hz chỉ lưu burst gần lỗi, không được coi là cả lượt. Nếu thiếu dữ liệu ghi rõ.
- [ ] Lưu ảnh map thật, video/thước endpoint và log nguyên bản, kèm bảng kết quả:

| SHA / profile / actual PPS | Motion / hướng / layout | Lượt | Pose đầu/cuối thật (mm, °) | Thời gian | Yaw cuối / peak gyro | Speed ref/RMS | LC edge/cum hoặc reject | RESULT / guard | PASS/FAIL |
|---|---|---:|---|---|---|---|---|---|---|
| | | | | | | | | | |

- [ ] Chốt nghiệm thu chỉ khi toàn bộ bài bắt buộc đạt số lượt quy định, thông số Flash đọc lại sau reboot chính xác, robot chạy liên tục và map khớp thực tế. Native/build PASS chỉ chứng minh phần code/test tương ứng. Nếu chưa đủ, đánh dấu **CHƯA NGHIỆM THU THỰC TẾ**, nêu bài fail và log cụ thể.


### Kiểm tra phần mềm trước nạp

`straight_motion_shared_native_test.py`, `pivot_motion_native_test.py`, `front_align_motion_native_test.py`, `front_align_mprof_assist_native_test.py`, `turn_arc_native_test.py`, `maze_arc_native_test.py --mapping-only`, `spp_dual_log_test.py`, `wheel_plot_data_test.py`. Firmware `mode_menu_mprof` và `mode_menu_96m` phải build PASS. Đây chỉ là nghiệm thu code native/build. Bài TAA approach và FA legacy simulation có fixture/tolerance cũ đang fail, không tính là PASS; xử lý riêng khi nghiệm thu những phần đó.

### Trạng thái bản này (cloud)

Build cả hai firmware PASS (MProf RAM 88,2%, Flash ứng dụng 79,0%). Native đồng bộ Straight, Pivot, FA + assist, SS90E/F và projection, map/LC replay, logger + wheel plot PASS. Chưa nạp và chưa nghiệm thu phần cứng. Fa/Turn custom config có phạm vi RAM như mô tả; diagonal và Mode 5 smooth trajectory chưa đồng bộ. Kiểm tra ngay theo thứ tự LC → Straight SEARCH → Pivot → FA hữu hạn → SS90E/F → ghép motion → Maze Mode2/3/4 khi có robot, không thay toàn bộ PID cùng lúc.
