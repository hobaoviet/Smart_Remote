# AGENTS.md — Hệ thống Remote đa thiết bị (ESP-IDF v5.4)

## 1. Tổng quan dự án
- Môi trường: ESP-IDF `v5.4.2` tại `~/esp/esp-idf/export.sh` (luôn chạy `source ~/esp/esp-idf/export.sh` trước `idf.py`).
- Hai dự án độc lập trong `~/Practice_ESP/`:
  1. `target_s3_led`: ESP32-S3 DevKitC-1 N16R8 — NimBLE GATT Server (`SmartAir-S3`) điều khiển LED rời.
  2. `remote_c3_proto`: ESP32-C3 SuperMini — NimBLE GATT Client + OLED 1.3" I2C (LVGL 8.4.0) + 2 nút nhấn.

## 2. Giao thức BLE dùng chung (128-bit UUID, little-endian)
- Tên quảng cáo (Scan Response): `SmartAir-S3`
- Service UUID: `a7e10001-4c2b-4f8a-9b3e-1234567890ab`
  ```c
  BLE_UUID128_INIT(0xab, 0x90, 0x78, 0x56, 0x34, 0x12, 0x3e, 0x9b,
                   0x8a, 0x4f, 0x2b, 0x4c, 0x01, 0x00, 0xe1, 0xa7)
  ```
- Characteristic `LED_CTRL` UUID: `a7e10002-4c2b-4f8a-9b3e-1234567890ab`
  ```c
  BLE_UUID128_INIT(0xab, 0x90, 0x78, 0x56, 0x34, 0x12, 0x3e, 0x9b,
                   0x8a, 0x4f, 0x2b, 0x4c, 0x02, 0x00, 0xe1, 0xa7)
  ```
- Thuộc tính: `READ | WRITE | NOTIFY`, payload đúng 1 byte (`0x00` = Tắt, `0x01` = Bật).

## 3. Sơ đồ chân phần cứng

### `target_s3_led` (ESP32-S3 DevKitC-1 N16R8)
- Flash 16 MB DIO, Octal PSRAM 8 MB (`80 MHz`).
- `GPIO4`: LED rời (nối qua điện trở 220–330 Ω xuống `GND`, tích cực cao: `1` = BẬT, `0` = TẮT).
- Tránh sử dụng: `GPIO35–37` (Octal PSRAM), `GPIO19/20` (USB D-/D+), `GPIO0/3/45/46` (strapping).

### `remote_c3_proto` (ESP32-C3 SuperMini)
- Flash 4 MB DIO.
- OLED 1.3" I2C (lô `0525`, cầu `ADD_SELECT` hàn `0X78` -> địa chỉ 7-bit `0x3C`, 400 kHz, `reset = -1`):
  - `GPIO4`: I2C `SDA`
  - `GPIO5`: I2C `SCL`
  - Macro chuyển driver trong `main/board_config.h`: `#define OLED_USE_SH1106 1` (`1` = SH1106 qua `tny-robotics/sh1106-esp-idf`, `0` = SSD1306 có sẵn trong ESP-IDF).
  - Khởi động luôn quét I2C (`0x03–0x77`) bằng `driver/i2c_master.h`; nếu không thấy `0x3C` sẽ cảnh báo và chạy tiếp không reboot.
- 2 nút nhấn (`GPIO_PULLUP_ONLY`, nhấn xuống `GND` = `0`):
  - `GPIO3` (`BTN_MOVE`): nhấn ngắn -> `UI_EVT_NEXT`, giữ >= 600 ms -> `UI_EVT_PREV`.
  - `GPIO1` (`BTN_OK`): nhấn ngắn -> `UI_EVT_OK`, giữ >= 600 ms -> `UI_EVT_BACK`.

## 4. Kiến trúc module (`remote_c3_proto/main/`)
- `board_config.h`: Toàn bộ GPIO, thông số I2C, `OLED_USE_SH1106`, `OLED_I2C_ADDR`, BLE UUID.
- `app_events.h`: Hàng đợi sự kiện `g_ui_evt_queue`, enum `ui_evt_type_t`, hàm `input_init()`.
- `input_2btn.c`: Quét 2 nút chu kỳ 10 ms, chống dội 30 ms, chỉ xuất `void input_init(void)`.
- `ble_client.c/.h`: NimBLE Central (scan, connect, discover, bật CCCD Notify, read ban đầu, write 1 byte, auto-rescan). Chỉ đẩy sự kiện vào `g_ui_evt_queue`, không gọi LVGL trực tiếp.
- `ui_lvgl.c/.h`: Giao diện LVGL v8.4 đơn sắc 128×64 (6 màn hình, ASCII không dấu, mọi lệnh LVGL bọc `lvgl_port_lock(0)`/`lvgl_port_unlock()`).
- `ir_rmt_stub.c/.h`: Stub IR Giai đoạn 1 (`ir_init`, `ir_send_slot`, `ir_start_learn`, `ir_cancel_learn`).
- `main.c`: Khởi tạo NVS, queue, I2C scan + OLED/LVGL, IR stub, input, BLE và vòng lặp dispatcher.

## 5. Lưu ý USB / Console khi build & flash
- **`target_s3_led`**: mặc định `CONFIG_ESP_CONSOLE_UART_DEFAULT=y` (cắm cổng **USB-UART** -> `/dev/ttyUSB0`). Nếu cắm cổng **USB native** (`/dev/ttyACM0`), đổi `sdkconfig.defaults` sang `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y` (xóa `sdkconfig` cũ rồi build lại).
- **`remote_c3_proto`**: dùng `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y` (cắm trực tiếp USB-C -> `/dev/ttyACM0`).
