# SmartRemote-V2 (`remote_c3_proto`) — Phase 1 Architecture

## 1. Phần cứng & Sơ đồ chân (`main/board_config.h`)
Board: **ESP32-C3 SuperMini** trên mạch **Remote_v2** (Flash 4 MB DIO, Console `USB_SERIAL_JTAG`).

| Ngoại vi | Tín hiệu | GPIO | Ghi chú |
| :--- | :--- | :--- | :--- |
| **OLED 1.3" SH1106** | `SDA` / `SCL` | `GPIO8` / `GPIO2` | I2C 400 kHz, addr `0x3C`, `col_offset = 2` (driver xử lý nội bộ), `reset = -1`. Strapping pins giữ `HIGH` nhờ pull-up I2C. |
| **Matrix 3×3** (không diode) | `ROW_1/2/3` | `GPIO5` / `GPIO20` / `GPIO21` | Quét từng hàng kéo `LOW`, 2 hàng còn lại Hi-Z `INPUT` tránh chập; `GPIO20/21` rảnh do dùng USB Serial/JTAG. |
| **Matrix 3×3** (kéo lên 100 kΩ) | `COL_1/2/3` | `GPIO0` / `GPIO1` / `GPIO3` | Chỉ chấp nhận đúng 1 phím nhấn (anti-ghosting). |
| **IR (dự phòng Phase 2–3)** | `IR_TX` / `IR_RX` | `GPIO6` / `GPIO7` | Chưa init ở Phase 1 mock. |
| **Buzzer (dự phòng Phase 4)** | `BUZZER` | `GPIO10` | Active buzzer (NPN S8050, active-high). Chưa init ở Phase 1 mock. |
| **Pin LiPo (dự phòng Phase 4)** | `BAT_ADC` | `GPIO4` | ADC1_CH4. Hiện `svc_battery_get_pct()` trả `-1` (`--%`). |

**Mapping ma trận 3×3:**
- Row 1: `KEY_PWR`, `KEY_UP`, `KEY_BACK`
- Row 2: `KEY_LEFT`, `KEY_OK`, `KEY_RIGHT`
- Row 3: `KEY_MODE`, `KEY_DOWN`, `KEY_REPEAT`

**Timing constants:** `DEBOUNCE_MS=25`, `LONG_PRESS_MS=600`, `TOAST_MS=1500`, `IR_CAP_TIMEOUT_S=10`, `TX_FLASH_MS=150`.

## 2. Cây thư mục Phase 1 (Ports & Adapters + Event Queue)
```text
remote_c3_proto/main/
├── Kconfig.projbuild          # CONFIG_REMOTE_USE_MOCK_SERVICES (default y)
├── CMakeLists.txt
├── board_config.h             # Nguồn duy nhất GPIO, I2C, SH1106, timing
├── app_types.h                # Enum/struct cho 18 màn, 9 phím, AC, IR, BLE, settings
├── app_events.h               # app_event_t union + g_app_evt_queue + app_post_event()
├── app_services.h             # Interface thuần C (KHÔNG lộ RMT/NimBLE/NVS)
├── main.c                     # Init NVS, queue, svc_init(), task_ui, task_input
├── input/
│   ├── keypad_matrix.h
│   └── keypad_matrix.c        # task_input: quét 3×3 active-low, debounce 25ms, long 600ms
├── services/
│   ├── ir_ac_encoder.h        # Hợp đồng encoder AC table-driven (Phase 3)
│   └── services_mock.c        # Mock đầy đủ dưới CONFIG_REMOTE_USE_MOCK_SERVICES
└── ui/
    ├── display_sh1106.h/.c    # Adapter SH1106 + LVGL 8.4 indexed 1-bit canvas (1032 B)
    ├── ui_gfx.h/.c            # 1-bit framebuffer 128×64 (1024 B SRAM), font 4×6 ASCII
    ├── font_4x6.h             # Font ASCII 0x20..0x7E (const Flash)
    ├── logo_ute.h             # Logo HCM-UTE 40×40 1-bit (const Flash)
    └── ui_manager.h/.c        # Đủ 18 màn, bảng k_screens[] const trong Flash, sleep/wake
```

## 3. Ranh giới luồng & an toàn tài nguyên
- **`task_ui`** là chủ sở hữu **duy nhất** của `display_sh1106` và `ui_manager`.
- **`task_input`** chỉ quét ma trận và đẩy `EVT_KEY` vào `g_app_evt_queue` (không chạm OLED/NVS).
- **`main/ui/`** không bao giờ `#include` `driver/rmt_*`, `nimble/*`, `host/ble_*`, hay `nvs_flash.h`.
- Không vẽ footer hint bar trên bất kỳ màn hình nào; dùng toàn bộ 64 px cho nội dung.
- `screen_timeout` gửi `0xAE` (tắt) / `0xAF` (bật) và **nuốt phím đánh thức đầu tiên**.

## 4. Hướng dẫn thay Mock ở Phase 2–4 (không sửa `main/ui/`)
1. Tắt `CONFIG_REMOTE_USE_MOCK_SERVICES` trong `sdkconfig.defaults` / `menuconfig` và bổ sung các file thật vào `main/CMakeLists.txt`:
   - **`services/nvs_store.c`**: cài đặt `svc_settings_*`, lưu/đọc slot IR (`offsetof` tránh struct padding, check bounds `count <= MAX_IR_SYMS`) với debounce ghi Flash.
   - **`services/ir_service.c`** (tái sử dụng RMT v5 từ `ir_test_c3/main/main.c`): chạy `task_ir` sở hữu **duy nhất** `tx_chan`, `rx_chan` và 1 buffer tĩnh `512` symbols; chống self-echo (`rmt_disable` -> `xQueueReset` -> `rmt_transmit` -> chờ `15 ms` -> `rmt_enable`); đẩy `EVT_IR_CAP_DONE`, `EVT_IR_CAP_TIMEOUT`, `EVT_IR_TX_DONE` vào `g_app_evt_queue`.
   - **`services/ir_ac_encoder.c`** (Phase 3): hiện thực `ir_encode_generic()` theo `ir_ac_encoder.h`; tách mọi khoảng nghỉ `frame_gap_us > 32767 us` thành nhiều symbol space nối tiếp cho RMT 1 MHz (15-bit duration).
   - **`services/ble_service.c`** (Phase 4): chuyển logic NimBLE Central từ `ble_client.c` cũ (giữ `CONFIG_BT_NIMBLE_ROLE_PERIPHERAL=y` + `CONFIG_BT_NIMBLE_GATT_SERVER=y` trên ESP-IDF v5.4 để nhận `BLE_ATT_OP_NOTIFY_REQ`); đẩy `EVT_BLE_STATE`, `EVT_BLE_SCAN_DONE`, `EVT_AIR_TELEMETRY` vào `g_app_evt_queue`.
   - **`services/hw_misc.c`**: hiện thực `svc_buzzer_beep()` trên `GPIO10` và `svc_battery_get_pct()` qua `esp_adc/adc_oneshot.h` trên `GPIO4` (đẩy `EVT_BAT_UPDATE`).
2. Giữ nguyên chữ ký hàm trong `main/app_services.h` — toàn bộ 18 màn hình trong `main/ui/` tự động chạy với phần cứng thật mà không cần chỉnh sửa.
