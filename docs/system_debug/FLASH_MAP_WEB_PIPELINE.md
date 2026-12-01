# Chẩn đoán Flash Map qua UART1 và Classic SPP

Profile `flash_map_diag_96m` trong `platformio_legacy.ini` khóa motor đến khi reset và không khởi động TIM11, IR hoặc MPU6050. Firmware tạo map mẫu 5×5 hoặc 16×16 để kiểm tra giao thức và bản ghi Flash.

## Hai đường dữ liệu

| Kết nối | Vai trò |
|---|---|
| USART1 PA9/PA10 qua USB–TTL, 115200 8N1 | Gửi lệnh và nhận các bản tin `FM_*` để xác minh độc lập |
| USART2 PA2 TX qua JDY-33, COM Classic SPP Outgoing | Nhận `MAPCFG`, `MAPROW` và `MAPEND`. Profile tắt USART2 RX. |

Map dùng header `MAP1`, chiều rộng, chiều cao, hai byte dành riêng và các ô theo hàng. Hàng 0 ở dưới cùng. Bốn cạnh N/E/S/W có bit 1/2/4/8. Journal hỗ trợ map 5×5 và 16×16 có CRC32, đồng thời đọc được bản lưu 5×5 đời cũ ở sector 7.

## Chạy chẩn đoán

1. Ngắt VM motor và sao lưu dữ liệu Flash cần giữ. Dùng ST-Link để nạp profile chẩn đoán và tránh mass erase các sector lưu dữ liệu 6 và 7.

   ```powershell
   python -m platformio run -c platformio_legacy.ini -e flash_map_diag_96m -t upload
   ```

2. Thay COM7 bằng cổng USB–TTL của USART1 rồi chạy preview chỉ đọc.

   ```powershell
   python tools/flash_map_pipeline.py --port COM7
   ```

   Công cụ gửi `INFO`, `PREVIEW 16`, `PREVIEW 5`, `READ` và `INFO`. Hai lệnh preview tạo map trong RAM. Công cụ kiểm tra từng hàng và CRC32 theo bản mẫu độc lập rồi lưu JSON và UART log vào `results/flash_map_diag/`.

3. Nếu cần kiểm tra luồng nhận qua JDY-33, thu văn bản raw bằng cổng COM SPP Outgoing. Firmware phát lại map được chọn khoảng 12 giây sau mỗi lần truyền xong. Chờ đủ `MAPCFG`, các dòng `MAPROW` và `MAPEND` trước khi đóng terminal.

   ```powershell
   python tools/flash_map_pipeline.py --map-log capture.txt
   ```

   [Cách thu log nguyên gốc](../classic_spp/README.md#thu-log-văn-bản-nguyên-gốc).

4. Nếu cần thử ghi một map, thao tác dưới đây dùng một slot journal trống 1 KiB. Firmware chỉ ghi khi nhận `SAVE N CONFIRM` qua UART1 và không tự xóa sector.

   ```powershell
   python tools/flash_map_pipeline.py --port COM7 --write-size 16 --allow-flash-write --backup-confirmed
   ```

   Có thể dùng `--write-size 5`. Kiểm tra `FM_SAVE,status=0`, `FM_VERIFY,status=PASS` và `FM_READ,status=0`. Sau reset, map phát lúc boot là map thử trong RAM. Gửi `READ` qua UART1 để chọn map lưu trong Flash.

## Kiểm tra offline

- `python tests/regression/flash_map_protocol_test.py` kiểm tra map C 5×5/16×16, CRC32 và dữ liệu lỗi.
- `python tests/regression/flash_record_native_test.py` kiểm tra định dạng bản ghi Flash.
- `python -m platformio run -c platformio_legacy.ini -e flash_map_diag_96m` biên dịch profile.

Đợt chuyển sang Classic SPP chưa nghiệm thu truyền map trên robot hoặc khả năng giữ dữ liệu khi mất điện.
