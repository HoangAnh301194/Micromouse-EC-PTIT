# Nezumi Chan — Bluetooth Classic SPP (Windows) — README

**Nhánh:** giomuadongbac | **Ngày cập nhật:** 28/10/2026 | **Nền tảng đã thử:** Windows 11 + Python 3.12 + JDY-33.

## Chọn khối lượng robot sau khi thay pin

1. Nạp firmware từ nhánh có hỗ trợ cấu hình khối lượng và mở `tools/classic_spp_dashboard.py` cùng phiên bản.
2. Kết nối SPP, dừng chuyển động và luồng đo. Trong **Terminal**, mở **Robot** cạnh nút **Clear** và chọn **120 g** hoặc **130 g** theo tổng khối lượng đã cân, gồm cả pin.
3. Chờ nút hiển thị mức STM32 xác nhận trước khi chạy. Nút mở ngay khi nhận `SPP CONNECTED`. Nếu hiện `— g`, bạn vẫn có thể chọn mức cân. Kiểm tra dòng `MASS,APPLIED` trong Terminal. Nếu sau 2,5 giây xuất hiện `MASS,TIMEOUT`, chưa thể xác nhận robot đã đổi khối lượng. Kiểm tra kết nối và phiên bản firmware trên STM32. Dashboard không tự gửi cấu hình khi kết nối.

STM32 giữ lựa chọn trong RAM khi ngắt Bluetooth. Sau khi cấp nguồn lại hoặc reset, mặc định là **120 g**. Khi dùng pin đưa tổng khối lượng lên 130 g, chọn lại sau mỗi lần khởi động.

| Lệnh SPP (một byte) | Phản hồi |
| --- | --- |
| `?` | Trong thông tin kết nối có `MASS,VALUES,g=120` hoặc `MASS,VALUES,g=130` |
| `[` | `MASS,APPLIED,g=120` |
| `]` | `MASS,APPLIED,g=130` |

Nếu đang chạy, firmware từ chối đổi mức bằng `MASS,REJECT,BUSY`. Dòng `MTEST,START` ghi thêm `mass_g` để đối chiếu các lần thử.

### Phần mô hình chịu ảnh hưởng

InvDyn lấy hệ số mới khi khởi tạo lần chạy tiếp theo (MTEST v16, v17, v18). Mức danh định 120 g giữ nguyên hệ số đo trên sàn với robot 119 g. Mô hình giữ phần không tải trung bình hai động cơ và giả định tổn hao truyền động không đổi khi tăng tải.

`kA_long = 0.01204 + (0.01204 − 0.0014845) × (m_g − 120) / 120` (V·s²/rad).

Ở 130 g, `kA_long ≈ 0.01292` là ước tính cần đo lại trên sàn. Chỉ thành phần bù gia tốc dọc thay đổi. Hệ số quay cần thêm dữ liệu về phân bố khối lượng. PID, hình học và các giới hạn tốc độ giữ nguyên. MazeRun chuẩn dùng bộ điều khiển khác, còn adapter `mode_menu_mprof` hiện truyền gia tốc tham chiếu bằng 0 nên lựa chọn này chưa làm đổi đầu ra khi chạy mê cung.

## 1. Kết nối hoạt động như thế nào?

Micromouse chỉ sử dụng **một module JDY-33**:

- **Classic SPP:** tên Nezumi_Chan_SPP. Ứng dụng desktop Python kết nối bằng **cổng COM Bluetooth ảo của Windows**.
- JDY-33 nối với USART2 của STM32 qua **PA2 TX → JDY-33 RXD; PA3 RX ← JDY-33 TXD**, UART **115200 baud, 8N1**.
- Dashboard nhận telemetry và gửi các lệnh điều khiển Mode Menu sau khi firmware xác nhận `SPP CONNECTED`. [Lệnh và điều kiện sử dụng](../mode_menu/README.md).

Để chạy SPP **không cần cắm dây ST-Link hoặc USB–TTL vào PC**. Cấp nguồn cho Micromouse, bật Bluetooth laptop và mở đúng COM Outgoing. ST-Link chỉ để nạp/debug firmware qua SWD; USB–TTL chỉ để cấu hình AT hoặc debug UART qua dây.

~~~text
STM32 (src/bt_debug.c)
  USART2 PA2 (TX) -> JDY-33 RXD
                           |
                     Bluetooth SPP
                           |
                     Windows Outgoing COM
                           |
           +---------------+---------------+
           |                               |
 tools/classic_spp_link_diag.py  tools/classic_spp_dashboard.py
  (đo kết nối và lỗi)                (giao diện)
~~~

## 2. Danh sách module và file

| Thành phần | Đường dẫn trong repo | Công dụng |
|---|---|---|
| Driver UART Bluetooth trên STM32 | src/bt_debug.c, include/bt_debug.h | Truyền/nhận dữ liệu USART2 và bộ đệm TX/RX |
| Entrypoint firmware | src/main.c | Chọn chế độ runtime/diagnostic theo build flag |
| Chẩn đoán bản đồ (tùy chọn) | src/flash_map_diag.c, include/flash_map_diag.h | Gửi MAPCFG/MAPROW/MAPEND qua USART2, motor locked |
| Sinh/kiểm tra map | src/flash_map_protocol.c, include/flash_map_protocol.h | Định dạng map và xác thực payload |
| Cấu hình build | platformio.ini, platformio_legacy.ini | Firmware mặc định và các profile chẩn đoán |
| **Giao diện desktop chính** | **tools/classic_spp_dashboard.py** | Tkinter: Terminal, Maze, telemetry/PID plot, ghi/replay log |
| **Test kết nối SPP** | **tools/classic_spp_link_diag.py** | COM scan, thời gian mở COM, số byte nhận và lỗi hệ thống |
| Phân loại COM Windows | tools/classic_spp_ports.py | Heuristic phân loại Incoming/Outgoing từ BTHENUM |
| Bộ giải mã giao thức | tools/classic_spp_protocol.py | Line framing, MAP CRC32, parse telemetry |
| Debug Windows | tools/windows_bluetooth_link_debug.ps1 | Event Viewer + PnP khi điều tra pairing/disconnect |
| Unit tests | tests/regression/classic_spp_protocol_test.py | Kiểm thử parser và nhận diện COM offline |
| Tài liệu mở rộng | docs/system_debug/JDY33_CLASSIC_SPP_DESKTOP_20261028.md | Mô tả tính năng và giới hạn |
| Debug kết nối nâng cao | docs/system_debug/WINDOWS_CLASSIC_SPP_CONNECTION_DEBUG_20261028.md | Windows Events, PnP và ETW |

**Không có module Bluetooth thứ hai; không cần sửa PCB/USART2.** Tính năng Classic SPP desktop được bổ sung phía PC, dùng lại driver STM32 có sẵn.

## 3. Pull code và cài Python trên Windows

Mở PowerShell ở máy đang làm việc:

~~~powershell
cd D:\MICROMOUSE_26\code_mau
git switch giomuadongbac
git pull --ff-only origin giomuadongbac
python --version
python -m pip install pyserial
~~~

Python 3.12 đã thử thành công. Dashboard dùng Tkinter có trong bộ cài Python thông thường trên Windows.

**Chưa cần nạp firmware hoặc cài PlatformIO** nếu STM32 đang phát telemetry qua JDY-33. Nạp lại sẽ thay thế firmware đang chạy.

## 4. Pair với JDY-33 và xác định COM

1. Bật nguồn Micromouse để cấp nguồn cho JDY-33.
2. Windows > **Settings > Bluetooth & devices > Add device > Bluetooth** > chọn **Nezumi_Chan_SPP** để ghép đôi.
3. Nhấn **Win+R**, nhập **bthprops.cpl** > tab **COM Ports**.
4. Chọn dòng **Direction = Outgoing**, **Name = Nezumi_Chan_SPP** (hoặc tên trước đây JDY-33-SPP); ghi số COM.
5. Nếu chưa có cổng Outgoing, chọn **Add... > Outgoing**, thiết bị Nezumi_Chan_SPP, dịch vụ Port.
6. Windows có thể hiển thị **Paired / Not connected** khi chương trình chưa mở COM; không cần kết nối thủ công trước.

Xem các COM có trên máy:

~~~powershell
python tools/classic_spp_link_diag.py --list
~~~

Lưu ý: phân loại Incoming/Outgoing từ Hardware ID là **heuristic**; thông tin Direction + Name trên Windows Bluetooth COM Ports là bước xác minh cuối cùng.

### Kết quả nghiệm thu kết nối thực tế 28/10/2026

- JDY-33 Classic SPP đã được ánh xạ vào **COM16 Outgoing** trên máy Windows được thử.
- Remote Bluetooth address tại thời điểm thử: **78:97:0D:11:D4:B4**.
- Baudrate: **115200**; Python **3.12.10**; pyserial **3.5**.
- Python mở COM sau khoảng **5,8 giây**, sau đó nhận bản tin định kỳ khoảng **1,5 giây/lần**.
- **40 giây, 1.955 byte nhận được, không có SerialException**.
- Bản tin điển hình:

~~~text
PID,READY,state=IDLE,locked=1,calibrated=1,rxbytes=12,ore=0,fe=126,ne=3,rxoverflow=0
~~~

Phép thử ngày 28/10/2026 xác nhận dữ liệu theo chiều **STM32 → JDY-33 → Bluetooth SPP → Windows → Python**. Mode Menu có quy trình bắt tay hai chiều riêng. [Mode Menu](../mode_menu/README.md).

**COM16 không cố định**: trên cùng máy, COM16 từng là Incoming và chỉ sau khi tạo lại đã trở thành Outgoing. Mỗi lần Windows ghép đôi/tạo cổng lại, hãy kiểm tra.

## 5. Kiểm tra đường truyền SPP không cần GUI

Đảm bảo **không có chương trình nào khác đang mở cùng COM** (miniterm, dashboard, script khác).

~~~powershell
cd D:\MICROMOUSE_26\code_mau
python tools/classic_spp_link_diag.py --port COM16 --seconds 40
~~~

Thay COM16 nếu Windows cấp số khác. Các sự kiện quan trọng:

- **opening**: chuẩn bị mở cổng.
- **com_open**: Windows mở COM thành công; chưa đảm bảo có byte trên đường radio.
- **rx**: **đã nhận byte thực từ JDY-33**.
- **alive**: COM còn mở và thống kê lưu lượng.
- **serial_error**: lỗi đọc hoặc mất kết nối.
- **completed**: kết thúc phép thử bình thường.

Log JSONL: **results/classic_spp/spp_link_YYYYMMDD_HHMMSS.jsonl**.

## 6. Khởi chạy Python Dashboard

Chỉ sau khi công cụ test ở bước 5 kết thúc để giải phóng COM:

~~~powershell
python tools/classic_spp_dashboard.py --port COM16
~~~

Trong ứng dụng:

1. Chọn **COM16** và baud **115200**; bấm **Connect**.
2. Tab **Terminal**: xem các dòng PID,READY,... theo thời gian thực.
3. Tab **Telemetry & PID**: xem các trường số/đồ thị khi có bản tin tương ứng.
4. Tab **Maze**: chỉ xuất hiện bản đồ khi firmware phát MAPCFG/MAPROW/MAPEND hoặc định dạng được parser hỗ trợ.
5. Có thể ghi file log hoặc replay file đã lưu.

Firmware hiện đã ghi nhận bản tin **PID,READY**, chưa thấy MAPCFG/MAPROW trong phép thử vừa rồi. **Maze trống không phải lỗi kết nối SPP**.

## 7. Test bản đồ 16x16 (tùy chọn, không bắt buộc cho kết nối)

Firmware diagnostic **flash_map_diag_96m** có thể broadcast map giả lập qua USART2, sử dụng UART1 PA9/PA10 cho lệnh điều khiển map và **khóa motor**.

**Chỉ nạp khi thật sự muốn chuyển sang chế độ test map** và đã kết nối ST-Link:

~~~powershell
python -m platformio run -c platformio_legacy.ini -e flash_map_diag_96m -t upload
~~~

Nếu Windows Python báo No module named platformio, dùng CLI trong môi trường PlatformIO hoặc cài riêng PlatformIO Core; **không cần sửa hoặc nạp firmware để test SPP đang hoạt động**.

## 8. Xử lý sự cố

| Hiện tượng | Kiểm tra |
|---|---|
| Windows Paired nhưng Not connected | Bình thường khi chưa mở COM Outgoing |
| Mở COM thành công nhưng rx_bytes=0 | Đúng COM Outgoing chưa? JDY-33 có nguồn không? Firmware có phát USART2? |
| Access is denied | Đóng miniterm, Dashboard và script khác đang giữ COM |
| COM Incoming | Đừng dùng; tìm hoặc tạo đúng Outgoing cho Nezumi_Chan_SPP |
| GUI không có Maze nhưng có PID,READY | Cần firmware phát bản tin map, không phải vấn đề Bluetooth |
| serial_error hoặc mất kết nối | Thu log Python và Windows đồng thời để đối chiếu thời điểm |
| fe / ne khác 0 trong PID,READY | Counter lỗi UART RX của STM32; kiểm tra **chênh lệch/tốc độ tăng** qua thời gian, không kết luận do Bluetooth từ một giá trị đơn lẻ |

Theo dõi sự kiện Windows (PowerShell Administrator), chạy **đồng thời** với script COM ở cửa sổ PowerShell khác:

~~~powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\windows_bluetooth_link_debug.ps1 -DurationSeconds 90
~~~

Log có thể chứa tên thiết bị và Bluetooth address; tránh đăng nguyên bản công khai.

## 9A. Kiểm thử giới hạn SPP với TIM11/IR/IMU 1 kHz

Có bộ **`classic_spp_rate_diag_96m`** và **`tools/classic_spp_rate_pipeline.py`** để đo tốc độ telemetry 64 mức tải 20–128 B (bao gồm quá tải 100–156% UART), tự chọn mức khuyến nghị từ điểm suy giảm đầu tiên cùng 20% dự phòng, so sánh dữ liệu PC với bộ đếm thời gian thực trên MCU, sinh `cases.csv`/`summary.json`. Chế độ benchmark khóa motor và khởi động bằng PA0; **không tự đánh giá được tải motor/điều hướng thực tế**.

[Chi tiết cách nạp, chạy và ngưỡng nghiệm thu](../system_debug/CLASSIC_SPP_REALTIME_RATE_20261028.md).

## Thu log văn bản nguyên gốc

Với các profile chẩn đoán phát `W`, `MW`, `MC` hoặc `MAP`, đóng dashboard rồi mở terminal nối tiếp có lưu raw ở 115200 8N1 trên COM **Outgoing**. Ví dụ từ PowerShell, thay COM5 bằng cổng thực tế:

```powershell
cmd /d /c "python -m serial.tools.miniterm COM5 115200 --raw --quiet > capture.txt"
```

Có thể theo dõi file bằng `Get-Content -Wait -LiteralPath capture.txt` ở cửa sổ khác. Đợi dòng kết thúc của profile rồi bấm `Ctrl+]` để thoát miniterm. Giữ nguyên các dòng để công cụ phân tích kiểm tra số mẫu và checksum.

## 9. Kiểm thử offline

~~~powershell
python tests/regression/classic_spp_protocol_test.py
python -m py_compile tools/classic_spp_ports.py tools/classic_spp_protocol.py tools/classic_spp_link_diag.py tools/classic_spp_dashboard.py
~~~

Xem thêm:

- [JDY-33 desktop console](../system_debug/JDY33_CLASSIC_SPP_DESKTOP_20261028.md)
- [Windows Bluetooth connection debug](../system_debug/WINDOWS_CLASSIC_SPP_CONNECTION_DEBUG_20261028.md)
- [Chẩn đoán Flash Map qua UART1](../system_debug/FLASH_MAP_WEB_PIPELINE.md)

**Không cần đổi lại tên Bluetooth, PIN, baudrate, hoặc firmware khi kết nối SPP đã hoạt động tốt.**
