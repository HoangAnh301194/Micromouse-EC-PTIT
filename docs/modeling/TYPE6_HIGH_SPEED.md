# Tối ưu Micromouse tốc độ cao từ mã nguồn Type6

Đối chiếu [Type6 master, 6e151e0](https://github.com/satoshihamasuna/micromouse_type6/tree/6e151e0c063c094d1d902b9bf53f1cc86416421b) với PTIT `phys-modeling` tại `3f0453a`. Đây là phân tích mã tĩnh và kế hoạch thử. Chưa có kết quả so tốc độ hai robot trên cùng sa bàn.

**Mục tiêu đề xuất là giảm thời gian hoàn thành đường chạy với tỷ lệ hoàn thành ổn định.** Bắt đầu bằng một đoạn thẳng nối hai cua. Cua thứ hai cho thấy hậu quả của sai vị trí sau cua đầu, kể cả khi gyro báo đủ 90°. Ghi riêng thời gian lượt thành công, số lượt lỗi và nguyên nhân dừng.

| Ưu tiên | Câu hỏi cần trả lời trên PTIT | Dấu hiệu quyết định |
|---|---|---|
| P0 | Khi nào robot thiếu điện áp để vừa tăng tốc vừa quay? | PWM chạm giới hạn, tốc độ bánh ngoài hụt, sai số yaw tăng cùng lúc |
| P0 | Robot nhận ra mép tường muộn bao nhiêu mm? | Vị trí kích hoạt thay đổi theo tốc độ hoặc bên tường |
| P0 | Robot cần bao nhiêu đường để dừng khi mất dữ liệu? | Quãng dừng lớn nhất theo tốc độ, VM và chế độ phanh |
| P1 | Sai số sau cua do trễ, trượt hay hình dạng quỹ đạo? | So góc, vị trí thực, sai số gyro–encoder và lệnh hai bánh theo từng pha |
| P2 | Đường nào nhanh hơn khi tính cả phanh và nối cua? | Thứ tự thời gian dự báo khớp với thứ tự chạy thật |

## 1. Theo dõi trọn một chu kỳ điều khiển

Type6 gọi `preprocess → main → postprocess` khi ADC hoàn tất. Bước đầu đọc IR, encoder và IMU, cập nhật trạng thái thực `ego` và điện áp pin. Bước giữa tạo trạng thái đặt `ideal`, tính lệnh động cơ và kiểm tra lỗi. Bước cuối ghi log và khởi động DMA đọc IMU cho lần sau. Bộ điều khiển dùng bước danh định 1 ms. Các lời gọi trong callback TIM5 đã bị chú thích. Tên lớp có hậu tố `_type7` ngay trong repo Type6. [Ngắt](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Module/Src/interrupt.cpp#L25-L45) · [Xử lý](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Module/Src/interrupt.cpp#L96-L195) · [Chu kỳ](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Inc/ctrl_task.h#L346-L349)

PTIT dùng TIM11 và đã có bộ đếm thời gian ngắt. Cần ghi thêm thời điểm lấy mẫu, thời điểm dùng mẫu, lúc phát PWM và số thứ tự khung. Hai giá trị được đọc trong cùng ngắt vẫn có thể thuộc hai thời điểm khác nhau. Ở 2 m/s, mỗi 1 ms trễ tương ứng 2 mm di chuyển. Ví dụ này chỉ minh họa quy đổi. Đo cả khi bật truyền log SPP để phát hiện tác động của chính việc đo. [Vòng điều khiển PTIT](../../src/control.c#L188)

## 2. Từ quỹ đạo đến điện áp hai bánh

Type6 dùng vận tốc tiến v và tốc độ góc ω đặt để tính tốc độ hai bánh theo v ± bω/2, với b là khoảng cách hai bánh. Bán kính bánh và tỷ số truyền đổi tốc độ này sang rpm động cơ. Thành phần dòng điện do khối lượng và gia tốc dọc có cùng dấu trên hai bánh. Thành phần do mômen quán tính thân xe và gia tốc góc α có dấu ngược nhau. Mỗi bánh có điện áp bù trước `U = R·I + Ke·rpm/1000` theo đơn vị trong mã. Dòng ở đây là giá trị tính từ mô hình. [Phép tính](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Src/ctrl_task.cpp#L115-L147) · [Hằng số](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Pheripheral/Include/macro.h#L20-L37)

**Lợi ích khi vào cua** là lệnh chênh lệch mômen xuất hiện ngay khi quỹ đạo yêu cầu α. Hai vòng phản hồi sửa sai số v và ω. Type6 ghép lại điện áp từng động cơ theo cực tính phần cứng, chia cho điện áp pin đã lọc rồi giới hạn duty. Khi bánh ngoài sát trần điện áp, tăng vận tốc tiến có thể làm mất khả năng bám ω. Đo phần điện áp còn lại trên từng bánh trước khi tăng gain. [Ghép lệnh](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Src/ctrl_task.cpp#L148-L205)

Ba chi tiết cần kiểm tra khi học theo Type6

- Hạng ma sát nhớt nhân 0. Điều kiện loại trừ hai chế độ dùng `!= A || != B` luôn đúng với hai giá trị khác nhau. Cần nhận dạng ma sát trên chính hệ truyền động PTIT.
- `Anti_windup_2` thay đổi tích phân, nhưng hai dòng ghi lại đầu ra đã giới hạn bị chú thích. Lệnh chu kỳ hiện tại vẫn dùng phản hồi ban đầu. Hãy ghi cả lệnh trước giới hạn và PWM thực để đo thời gian thoát bão hòa. [Bộ điều khiển](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Component/Src/controller.cpp#L20-L70)
- Hạng D dùng sai số kỳ trước chia dt, tích phân cộng theo mẫu. Không chuyển trực tiếp gain sang bộ PID dùng giây và đạo hàm sai số.

**Điểm tích hợp PTIT.** [WheelSpeedPid](../../src/wheel_speed_pid.c#L74) có kS, kV, kA, tích phân có điều kiện và ưu tiên lái, phép nhân bù pin đang tắt trong hàm này. Bài [TurnArc](../../src/turn_arc.c#L491) lại gọi [OneBoxSpeedPid_StepSignedFFCap](../../src/encoder_onebox_core.c#L108). Thử nghiệm cần ghi rõ hàm chạy thực tế. Trước hết tính song song điện áp dự báo từ mô hình PTIT, so với VM và lệnh hiện hành. Sau khi xác minh dấu, đơn vị, độ mới của VM và giới hạn đầu ra, thử lần lượt bù VM, bù gia tốc dọc, rồi bù α. Giữ nguyên PID trong mỗi so sánh.

[Mô hình PTIT v1.0](MODEL_SPEC.md#L136) còn thiếu nhận dạng tải sàn và phanh ngắn mạch. Đo riêng tăng tốc thẳng, thả trôi và phanh trên sàn. Ước lượng quán tính quay thân từ bài quay và cua có đo góc độc lập, tránh dùng quán tính rotor thay cho quán tính cả xe.

## 3. Ước lượng vận tốc, hướng và trượt

Type6 lấy trung bình encoder trên 30 mẫu, cộng gia tốc dọc trung bình nhân nửa cửa sổ, tương đương khoảng 15 ms ở chu kỳ danh định. Đây là cách dự báo tốc độ hiện tại khi xe tăng tốc gần đều. Quãng đường dùng xung từng chu kỳ, hướng dùng tích phân gyro Z. Hàm đang chạy tính trực tiếp các đại lượng này dù repo có mã Kalman. [Encoder](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Pheripheral/Src/encoder.c#L65-L103) · [Ước lượng](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Module/Src/interrupt.cpp#L108-L170)

So ba tín hiệu trên cùng log PTIT gồm tốc độ hiện tại, tốc độ lọc và tốc độ lọc cộng bù trễ. Đo độ trễ khi tăng và giảm tốc, nhiễu ở tốc độ đều và sai số lúc đổi dấu gia tốc. Cần hiệu chỉnh bias, chiều trục và ảnh hưởng nghiêng thân trước khi dùng gia tốc. Chọn cửa sổ theo độ trễ đo được của encoder PTIT.

Type6 cập nhật góc trượt ngang β theo dạng `β[k] = (1000β[k−1] − ω)/(1000 + K/v)`. K quyết định tốc độ suy giảm trượt. Trong phần tính vị trí thực, các số hạng vận tốc ngang bị chú thích. Trong cua vào, mã tính gia tốc bù nhưng dòng áp dụng cũng bị chú thích. Vì vậy cần đánh giá mô hình này riêng trước khi dùng để sửa quỹ đạo. [Trạng thái](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Module/Src/interrupt.cpp#L140-L169) · [Cua vào](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Src/motion.cpp#L806-L827)

Trên PTIT, so `ω_encoder = (vR − vL)/b` với gyro đã đồng bộ, cùng quy ước dấu và rad/s. Sai khác còn có thể do b hiệu dụng, đường kính bánh, bias hoặc trễ. Trượt ngang có thể xảy ra ngay cả khi hai tốc độ góc khớp. Dùng video từ trên cao với mốc kích thước để đo vị trí tâm xe và hướng thân độc lập. Chỉ khớp K sau khi loại sai số hình học ở tốc độ thấp. Tách dữ liệu chạy chậm, dừng và lùi vì công thức chứa 1/v.

## 4. Perception và hiệu chỉnh theo tường

1. **Thu tín hiệu.** TIM1 và DMA điều khiển LED và ADC. Mỗi kênh lấy hiệu bật trừ tắt để giảm nền sáng. Lớp dẫn xuất đọc bốn kênh thật, dù hàm lớp cơ sở gán hằng 100. [Thu IR](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Pheripheral/Src/ir_sensor.c#L46-L112) · [Hàm ghi đè](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Inc/sensing_task.h#L124-L137)
2. **Đổi sang khoảng cách.** Bảng riêng từng kênh nội suy giữa hai mức ADC và chặn ở hai đầu. Giá trị chạm đầu bảng có thể đại diện nhiều khoảng cách. PTIT nên đánh dấu ngoài miền hiệu chuẩn, đo lại từng kênh theo góc tới, chất liệu tường và điều kiện chiếu sáng. [Nội suy](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Src/ir_sens_task.cpp#L80-L199)
3. **Quyết định khi nào được lái theo tường.** Type6 tách `is_wall` khỏi `is_control`. Số mẫu ổn định làm thay đổi ngưỡng điều khiển. Khi tường trước cùng phía quá gần, robot bỏ tín hiệu bên đó trong chế độ thẳng và chéo. PTIT đã có tuổi mẫu, trạng thái khởi động và số khung bị bỏ. Thêm lý do loại từng bên để phân biệt cửa mở với khung lỗi. [Điều kiện](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Src/ir_sens_task.cpp#L232-L315) · [Khung PTIT](../../src/ir_wall_signal.c#L64)
4. **Sửa hướng.** Khi thấy hai tường, Type6 dùng nửa hiệu sai số hai bên. Với một tường, mã trộn ước lượng lệch ngang và tín hiệu tường. Khi mất cả hai, mã dùng vị trí ngang và góc ước lượng. Luật điều khiển tạo gia tốc góc rồi tích phân thành ω đặt. Đo bước nhảy ω ở chuyển tiếp hai tường → một tường → khoảng trống. [Luật lái](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Src/ir_sens_task.cpp#L400-L469)
5. **Dùng mép tường làm mốc.** Khi hai cạnh kết thúc gần đồng thời trên đoạn thẳng đủ dài, Type6 đổi chênh lệch thời gian thành `Δs = v_đặt·Δt`, rồi gán lại góc và độ lệch ngang theo hình học riêng. Với PTIT, thử tích phân tốc độ đo giữa hai mốc, kiểm tra bản đồ có cặp mép tương ứng và giới hạn biên độ sửa. Một cửa lệch bên có thể gây sửa sai hướng. [Hiệu chỉnh](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Src/motion.cpp#L80-L105)

**Thử nghiệm quyết định.** Dùng cùng một mép đã đánh dấu, chạy hai chiều ở nhiều tốc độ. So vị trí phát hiện từ raw và EMA với video đồng bộ. Khớp gần đúng `sai số vị trí = offset hình học + v·độ trễ` ở tốc độ đều. Sai số gần cố định gợi ý cần sửa offset. Sai số tăng theo tốc độ gợi ý cần sửa trễ. Đo cả số mép giả và mép bỏ sót. Dùng kênh nhanh cho sự kiện và kênh lọc để giữ tâm nếu phép thử xác nhận lợi ích.

## 5. Quỹ đạo cua và giới hạn bám

Type6 nội suy bảng chuẩn hóa theo thời gian, nhân với ω đỉnh rồi lấy sai phân hai mẫu liên tiếp để có α. Có các đoạn vào và ra chéo, cua dài và V90. PTIT đã có [TurnArc_Step](../../src/turn_arc_core.c#L167) với giới hạn gia tốc góc và tính góc còn lại để giảm tốc. So hai cách ở cùng vận tốc vào, góc đích và giới hạn bánh. [Bảng](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Src/motion.cpp#L16-L52) · [Cua](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Src/motion.cpp#L749-L828)

- Kiểm tra tổng `Σω·Δt` bằng góc cần quay, rồi tích phân vận tốc theo hướng để dự báo điểm ra. Hai đường cong cùng góc vẫn có thể kết thúc ở hai vị trí khác nhau.
- Theo dõi gia tốc ngang xấp xỉ `|vω| = v²/R` khi trượt nhỏ. Tăng 20% tốc độ ở cùng bán kính làm yêu cầu gia tốc ngang tăng 44%. Thử riêng giới hạn bám khi giữ tốc độ và khi vừa phanh vừa cua.
- Đo sai số tại đầu cua, đỉnh ω, cuối cua và sau một đoạn thẳng. Nếu góc đúng nhưng tâm xe lệch, kiểm tra vị trí trigger, quãng vào/ra và trượt trước khi chỉnh gain gyro.
- Type6 có lệnh tăng dần điện áp quạt hút và quy đổi sang duty theo pin. Đây là biến phần cứng ảnh hưởng tải nguồn và độ bám. Chỉ so số liệu khi biết điều kiện quạt, lốp và sàn. [Quạt](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Src/motion.cpp#L2003-L2015) · [Duty](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Src/ctrl_task.cpp#L225-L236)

## 6. Từ bản đồ đến đường chạy nhanh

Khi khám phá, Type6 đổi quan sát theo hướng thân sang các cạnh ô và có tìm kiếm Adachi. Khi lập đường nhanh, Dijkstra cộng chi phí thời gian cho đoạn thẳng, chéo và từng kiểu cua. Đoạn dài hơn có thể nhanh hơn nếu duy trì vận tốc và ít phanh. [Tường](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Subsys/Src/wall_class.cpp#L49-L85) · [Khám phá](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Subsys/Src/search.cpp#L247-L275) · [Chi phí](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Subsys/Src/make_path_expand.cpp#L566-L640) · [Thời gian](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Subsys/Src/calcRunTime.cpp#L124-L176)

PTIT đã kiểm tra hình bao thân xe và so tổng chiều dài trong [maze_path.c](../../src/maze_path.c#L170). Giữ kiểm tra va chạm, bổ sung chấm điểm thời gian ngoại tuyến trên các đường hợp lệ. Lập bảng theo kiểu cua, chiều, vận tốc vào/ra và chiều dài tăng tốc khả dụng. Nếu hai đường tới cùng vị trí và hướng với vận tốc khác nhau, cần giữ thông tin tốc độ khi so chi phí nối tiếp. Kiểm chứng bằng hai đường cùng đích, một ngắn nhiều cua và một dài ít cua. Ghi cả sai số dự báo thời gian và tỷ lệ hoàn thành.

## 7. Bảo vệ và kế hoạch thử PTIT

Type6 cộng điểm lỗi khi sai tốc độ lớn, gia tốc Z lớn hoặc điện áp yêu cầu quá mức, trừ dần khi ổn định và gọi xử lý lỗi ở 1000 điểm. Nhánh cộng lỗi gyro bị chú thích, nhiều kiểm tra phụ thuộc v đặt khác 0. Cần kiểm tra riêng pivot và mất cảm biến. PTIT có cơ chế hết hạn lệnh 300 tick và giới hạn yaw trong TurnArc. Ở 2 m/s, 300 ms tương ứng 600 mm nếu giữ tốc độ. Đây là minh họa cho trường hợp chỉ trông vào hết hạn lệnh. [Giám sát](https://github.com/satoshihamasuna/micromouse_type6/blob/6e151e0c063c094d1d902b9bf53f1cc86416421b/mouse_type6/Core/CPP/Task/Src/ctrl_task.cpp#L240-L313) · [TIM11](../../src/control.c#L226) · [Giới hạn cua](../../src/turn_arc.c#L477)

| Thứ tự | Thử nghiệm | Chỉ số để quyết định |
|---|---|---|
| 1 | Phát lại log, chèn khung cũ, mất gyro và VM bất hợp lệ. Đo phanh ở tốc độ thấp trên đoạn trống | Thời gian phát hiện, thời gian cắt lệnh, quãng dừng thực |
| 2 | Chạy thẳng tăng tốc, giữ tốc độ, giảm tốc ở hai vùng VM. So bản gốc với từng thay đổi bù trước | Sai số tốc độ RMS, thời gian bão hòa mỗi bánh, độ lệch hướng, quãng phanh |
| 3 | Hành lang hai tường, một tường, cửa mở và cặp mép so le | Phân vị 95% sai số mép tuyệt đối, số lần sửa nhầm, lệch tâm lớn nhất |
| 4 | Cua 90° trái/phải đơn, nối S và hai cua cùng chiều. Tăng từng mức tốc độ | Sai số x, y, yaw ở lối ra, khoảng hở nhỏ nhất, tỷ lệ hoàn thành |
| 5 | So hai đường cùng đích và chạy lại trên bố cục chưa dùng để chỉnh | Thời gian trung vị, lượt thành công/tổng lượt, nguyên nhân từng lần dừng |

Đề xuất chạy xen kẽ A/B, bắt đầu 10 lượt mỗi cấu hình và mỗi chiều để sàng lọc. Báo cả giá trị xấu nhất khi mẫu ít. Giữ cùng lốp, sàn, tải và dải VM. Chỉ tăng tốc khi quãng trống vượt quãng dừng đã đo cộng phần dự phòng cho trễ và sai số vị trí, đồng thời hình bao xe còn đủ khoảng hở qua cua. Nếu quãng dừng đo từ lúc phát sinh lỗi đã gồm trễ thì chỉ cộng phần bất định còn lại.

Tận dụng [TURN_CSV và TURN_OBS](../../src/turn_arc.c#L545) cho yaw, gyro, tham chiếu bánh, PWM, IR và sự kiện. Ghép theo thời gian với VM, tuổi mẫu, điện áp yêu cầu trước giới hạn và vị trí từ video. Nếu chưa có vị trí độc lập, chỉ kết luận được mức bám tín hiệu nội bộ.
