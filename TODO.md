# TODO.md — Checklist Giai đoạn 1 & Lộ trình Giai đoạn 2

## Giai đoạn 1: Nghiệm thu trên mạch thật
- [ ] Nạp `target_s3_led` lên ESP32-S3 DevKitC-1 N16R8, kiểm tra log `Advertising started as 'SmartAir-S3'`.
- [ ] Nạp `remote_c3_proto` lên ESP32-C3 SuperMini, kiểm tra log quét I2C thấy `0x3C`.
- [ ] Kiểm tra hiển thị OLED 1.3" SH1106 không bị lệch cột/ngược màu; nếu dùng màn SSD1306 đổi `OLED_USE_SH1106` thành `0` trong `main/board_config.h`.
- [ ] Kiểm tra 2 nút nhấn: `BTN_MOVE` (nhắn ngắn `NEXT`, giữ >= 600 ms `PREV`) và `BTN_OK` (nhấn ngắn `OK`, giữ >= 600 ms `BACK`).
- [ ] Kiểm tra 6 màn hình: `HOME`, `SMART-AIR`, `STUDY HUB`, `THIET BI IR`, `HOC LENH IR`, `CAI DAT`.
- [ ] Kiểm tra kết nối BLE thật: góc trên chuyển `BLE:OK`, vào `SMART-AIR` -> bấm `OK` trên `Den LED` -> LED rời `GPIO4` trên S3 bật/tắt, log S3 in `LED BAT`/`LED TAT`, nhãn trên OLED chỉ cập nhật theo Notify/READ từ S3.
- [ ] Kiểm tra rút nguồn S3 -> C3 báo `BLE:..` và tự kết nối lại khi S3 bật lại; kiểm tra `CAI DAT -> Quet lai BLE` và `Do sang` (lệnh contrast `0x81`).

## Giai đoạn 2: Mở rộng tính năng (không phải sửa kiến trúc UI/BLE)
- [ ] **Bàn phím ma trận 3×3**: thay `input_2btn.c` bằng `input_matrix3x3.c` (giữ nguyên giao diện `void input_init(void)` và đẩy sự kiện vào `g_ui_evt_queue`).
- [ ] **Phát & học lệnh IR thật (RMT + NVS)**: thay `ir_rmt_stub.c` bằng `ir_rmt.c` + `ir_storage.c`, lưu mã IR vào NVS namespace `ir_codes`, bắn `UI_EVT_IR_LEARN_OK` / `UI_EVT_IR_LEARN_FAIL` về UI.
- [ ] **Kết nối Study Hub qua BLE**: mở rộng `ble_client.c` hỗ trợ đa thiết bị hoặc chuyển profile giữa `SmartAir-S3` và `Study Hub`, nối thật các nút `Play / Pause`, `Bai tiep`, `Luu tu`.
- [ ] **Đo pin LiPo qua ADC**: thêm module đọc điện áp pin bằng `esp_adc/adc_oneshot.h`, cập nhật phần trăm pin trên thanh trạng thái (`--` -> `XX%`) và mục `Pin` trong `CAI DAT`.
