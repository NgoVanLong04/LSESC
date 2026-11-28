# STM32 USB CDC Speed Monitor

## 1. Cài đặt Python

Windows:

```powershell
cd usb_cdc_speed_monitor
py -m venv .venv
.venv\Scripts\activate
python -m pip install -r requirements.txt
```

## 2. Chạy web UI

```powershell
python app.py
```

Mở trình duyệt tại:

http://127.0.0.1:5000

Chọn COM port tương ứng với STM32, nhấn Connect, nhập setpoint từ -1.0 đến 1.0 rồi nhấn Send.

## 3. Giao thức

Host -> STM32: ASCII float, kết thúc bằng LF.

```text
0.500000\n
-0.250000\n
```

STM32 -> Host: log có định dạng:

```text
I (91025) SPEED: 7930.00
```

Parser host tìm chuỗi `I (timestamp) SPEED: value`; các log khác bị bỏ qua.

## 4. STM32 integration

Xem:
- `stm32/usb_float_parser.h`
- `stm32/usb_float_parser.c`
- `stm32/usbd_cdc_if.c.integration.txt`

Thêm `usb_float_parser.c` vào project, include header trong `usbd_cdc_if.c`,
gọi `USB_FloatParser_Push()` trong `CDC_Receive_FS()`, rồi poll
`USB_FloatParser_TakeCommand()` từ main loop/task.

## 5. Lưu ý

- USB CDC là virtual COM; baudrate trong pyserial không quyết định tốc độ truyền USB.
- Không mở cùng một COM port bằng STM32CubeMonitor/Serial Terminal và ứng dụng Python cùng lúc.
- Web server chỉ bind `127.0.0.1`, không expose ra LAN.
- Trang dùng Plotly CDN, vì vậy trình duyệt cần Internet để tải thư viện đồ thị.
- Đồ thị giữ tối đa 1500 mẫu gần nhất.
- Ví dụ log phải được gửi qua cùng USB CDC COM port mà Python đang đọc. Nếu SPEED hiện chỉ được in ra UART khác, cần chuyển log sang USB CDC hoặc dùng cổng COM tương ứng.
