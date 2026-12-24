# SmartRemote-V2 (`remote_c3_proto`) — Firmware Architecture

## 1. Phần cứng & Sơ đồ chân (`main/board_config.h`)
Board: **ESP32-C3 SuperMini** trên mạch **Remote_v2** (Flash 4 MB DIO, phân vùng tùy chỉnh `partitions.csv`: `128 KB NVS` + `1.5 MB factory`, Console `USB_SERIAL_JTAG`).

| Ngoại vi | Tín hiệu | GPIO | Trạng thái & Ghi chú |
| :--- | :--- | :--- | :--- |
| **OLED 1.3" SH1106** | `SDA` / `SCL` | `GPIO8` / `GPIO2` | Đã chạy thật. I2C 400 kHz, addr `0x3C`, `col_offset = 2`, `reset = -1`. Pull-up I2C giữ strapping `HIGH`. |
| **Matrix 3×3** (không diode) | `ROW_1/2/3` | `GPIO5` / `GPIO20` / `GPIO21` | Đã chạy thật. Quét từng hàng kéo `LOW`, 2 hàng còn lại Hi-Z `INPUT` tránh chập; `GPIO20/21` rảnh nhờ USB Serial/JTAG. |
| **Matrix 3×3** (pull-up 100 kΩ) | `COL_1/2/3` | `GPIO0` / `GPIO1` / `GPIO3` | Chỉ chấp nhận đúng 1 phím đơn (anti-ghosting). Phản hồi tức thì khi nhấn xuống (trừ `KEY_OK` tại `SCR_CONFIRM` cần giữ `>= 600 ms`). |
| **IR Phát (38 kHz)** | `IR_TX` | `GPIO6` | Đã chạy thật (RMT v5 TX, 38 kHz, 33% duty, mức nghỉ `LOW`, lái `TSAL6200` qua `220 Ω` → `S8050`). |
| **IR Thu (`VS1838B`)** | `IR_RX` | `GPIO7` | Đã chạy thật (RMT v5 RX, active-low, chỉ bật khi vào `SCR_IR_CAP`, guard chống self-echo `15 ms`). |
| **Buzzer chủ động** | `BUZZER` | `GPIO10` | Đã chạy thật (`hw_misc.c`, non-blocking `esp_timer`, lái qua `1 kΩ` → `S8050`, mức nghỉ `LOW`). |
| **Pin LiPo (chờ PCB)** | `BAT_ADC` | `GPIO4` | Dự phòng `ADC1_CH4`. Hiện `svc_battery_get_pct()` trả `-1` (`--%`) cho đến khi gắn cầu phân áp pin. |

**Mapping ma trận 3×3:**
- Row 1: `KEY_PWR`, `KEY_UP`, `KEY_BACK`
- Row 2: `KEY_LEFT`, `KEY_OK`, `KEY_RIGHT`
- Row 3: `KEY_MODE`, `KEY_DOWN`, `KEY_REPEAT`

**Timing constants:** `DEBOUNCE_MS=25`, `LONG_PRESS_MS=600`, `TOAST_MS=1500`, `IR_CAP_TIMEOUT_S=10`, `TX_FLASH_MS=150`.

## 2. Cấu trúc module (Ports & Adapters + Event Queue)
```text
remote_c3_proto/
├── partitions.csv                 # 128 KB NVS (0x9000) + 1.5 MB factory (0x30000)
├── sdkconfig.defaults             # Production flags: MOCK=n, IR_NVS=y, IR_AC=y, BLE=y
└── main/
    ├── Kconfig.projbuild          # Cờ bật/tắt từng service thật hoặc mock fallback
    ├── CMakeLists.txt
    ├── board_config.h             # Nguồn duy nhất GPIO, I2C, SH1106, timing
    ├── app_types.h                # Enum/struct cho 23 màn, 9 phím, AC, IR, BLE, clock, alarm, settings
    ├── app_events.h               # app_event_t union + g_app_evt_queue + app_post_event()
    ├── app_services.h             # Interface thuần C (KHÔNG lộ RMT/NimBLE/NVS cho UI)
    ├── main.c                     # Init NVS, queue, svc_init(), task_ui, task_input
    ├── input/
    │   ├── keypad_matrix.h
    │   └── keypad_matrix.c        # task_input: quét 3×3 active-low, debounce 25 ms, long 600 ms
    ├── services/
    │   ├── hw_misc.h/.c           # svc_init(), 1 Hz tick, GPIO10 buzzer, đồng hồ UTC+7 (đồng bộ S3), BAT_ADC hook
    │   ├── nvs_store.h/.c         # Namespace "sr_v2": settings, ir_meta, ac_st (deferred 500 ms), al_hist (5 mốc BT), w<id> blobs
    │   ├── ir_service.h/.c        # task_ir: sở hữu độc quyền RMT v5 TX/RX + buffer tĩnh 512 symbols
    │   ├── ir_ac_encoder.h/.c     # Bộ mã hóa AC table-driven 4 hãng (DAIKIN, PANASONIC, GREE, LG)
    │   ├── ble_service.h/.c       # NimBLE Central kết nối Smart-Air-S3 (3 relay + telemetry/RTC + OTA 2 chiều)
    │   └── services_mock.c        # Mock fallback tùy chọn (chỉ biên dịch khi CONFIG_REMOTE_USE_MOCK_SERVICES=y)
    └── ui/
        ├── display_sh1106.h/.c    # Adapter SH1106 + LVGL 8.4 indexed 1-bit canvas
        ├── ui_gfx.h/.c            # 1-bit framebuffer 128×64 (1024 B SRAM), font 5×8 rõ nét
        ├── font_5x8.h             # Font ASCII 0x20..0x7E (const Flash)
        ├── logo_ute.h             # Logo HCM-UTE 40×40 1-bit (const Flash)
        └── ui_manager.h/.c        # Đủ 23 màn, bảng k_screens[] const trong Flash, sleep/wake, timer/alarm toàn cục
```

## 3. Ranh giới luồng & an toàn tài nguyên
- **`task_ui`** (prio 5, stack 6 KB) là chủ sở hữu **duy nhất** của `display_sh1106` và `ui_manager`.
- **`task_input`** (prio 6, stack 2.5 KB) chỉ quét ma trận 3×3 và đẩy `EVT_KEY` vào `g_app_evt_queue`.
- **`task_ir`** (prio 6, stack 3.5 KB) là chủ sở hữu **duy nhất** của RMT TX/RX và 1 buffer tĩnh `s_ir_buf[512]` (`2 KB` DRAM).
  - Trong lúc phát TX, RX luôn tắt; khi phát xong chờ `rmt_tx_wait_all_done(chan, timeout_ms)` (đơn vị `ms` trực tiếp) và giữ guard `15 ms` trước khi mở lại RX.
  - Callback `on_rmt_rx_done` (IRAM ISR) chỉ đẩy metadata vào `s_rx_queue`, tuyệt đối không log hay ghi NVS trong ISR.
- **`main/ui/`** tuyệt đối không `#include` `driver/rmt_*`, `nimble/*`, `host/ble_*`, `nvs_flash.h`, hay `ir_ac_encoder.h`.
- Không vẽ footer hint bar trên bất kỳ màn hình nào; `screen_timeout` gửi `0xAE`/`0xAF` và nuốt phím đánh thức đầu tiên.

## 4. Các giao thức & đặc tả tích hợp
1. **IR Học sóng thô (`ir_service.c` + `nvs_store.c`)**:
   - Đảo mức `VS1838B` (active-low) → `S8050` (active-high), ép symbol cuối `level1 = 0, duration1 = 0`.
   - Tối đa `256` symbols/slot (`1028 B` blob), dùng `offsetof()` + kiểm tra kích thước chặt khi đọc/ghi NVS.
2. **IR Điều hòa (`ir_ac_encoder.c`)**:
   - Hỗ trợ 4 hãng đặt `const` trong Flash: **`DAIKIN`** (3-section ARC, `288` syms, tự tách khoảng nghỉ `35 ms > 32767 µs`), **`PANASONIC`** (Kaseikyo 2-section, `220` syms), **`GREE`** (`70` syms), **`LG`** (28-bit MSB, `30` syms).
   - Mục `Dieu hoa` tách rõ 3 nhánh: `1. Learn` (khởi đầu trống cho nút lạ), `2. Dieu khien AC` (`LEFT`/`RIGHT` chọn hãng hoặc chọn Mode/Gió/Swing rồi nhấn `OK` gửi), và `3. Nut tu hoc` (phát các nút lạ tự học).
   - Unit test chạy trên máy chủ Linux: `tests/test_ac_encoder.c`.
3. **BLE Smart-Air & OTA 2 chiều (`ble_service.c`)**:
   - NimBLE Central kết nối `Smart-Air-S3` (`ATT MTU = 256 B`, interval `15–20 ms`, `slave latency = 4` giúp nhường 80% radio 2.4 GHz cho Wi-Fi S3 khi rảnh nhưng vẫn phản hồi 15 ms khi bấm nút, optimistic UI + `s_inflight_cmds`, poll RSSI 5s, tự quét lại khi mất kết nối).
   - 4 GATT Characteristics dưới Service `a7e10100-...`:
     - `a7e10101` (`CTRL_CMD`, Write/WriteNoRsp): relay, sync, `0x05` tải danh sách OTA, `0x06` kích OTA, `0x07` xác nhận kết quả OTA.
     - `a7e10102` (`STATE_SYNC`, Read | Notify): trạng thái 3 relay + mode.
     - `a7e10103` (`TELEMETRY`, Read | Notify, `16 byte`): nhiệt độ, độ ẩm, CO, NO2 và `unix_ts` (4 byte từ DS3231/SNTP của S3, cờ `valid_mask |= 0x08`, tương thích ngược gói v1 `12 byte`).
     - `a7e10104` (`OTA_INFO`, Read | Notify, `88 byte`): phiên bản S3 đang chạy, danh sách tối đa 6 bản `.bin` từ server, tiến độ `0–100%`, và kết quả `SUCCESS`/`FAILED` xác thực sau khi S3 reboot.
   - Giữ `CONFIG_BT_NIMBLE_ROLE_PERIPHERAL=y` + `CONFIG_BT_NIMBLE_GATT_SERVER=y` do NimBLE v5.4 bảo vệ `BLE_ATT_OP_NOTIFY_REQ` dưới `MYNEWT_VAL(BLE_GATTS)`.
   - Đồng bộ 3 chiều realtime với hệ thống `aiot-edge` (ESP32-S3 + Fastify/EMQX + Flutter App).
4. **Kịch bản 1 chạm, Đồng hồ màn hình chờ & Hẹn giờ/Báo thức (`ui_manager.c` + `hw_misc.c` + `nvs_store.c`)**:
   - **Đồng hồ chờ (`SCR_SPLASH`)**: đồng bộ `unix_ts` từ S3 qua BLE sang giờ UTC+7, tự chạy tiếp bằng `esp_timer` kể cả khi tạm mất BLE; hiển thị `HH:MM:SS` và `DD/MM/YY` (hoặc trạng thái đếm ngược/báo thức).
   - **Kịch bản 1 chạm (`SCR_SCENES`)**: 4 kịch bản (`Di ngu`, `Lam mat`, `Ra ngoai`, `Ve nha`) điều khiển đồng thời 3 relay BLE Smart-Air + phát IR điều hòa theo hãng đang chọn.
   - **Hẹn giờ đếm ngược (`SCR_TIMER_EDIT`) & Báo thức (`SCR_ALARM_EDIT`)**: bộ chọn 3 ô `HH : MM : SS` (`LEFT`/`RIGHT` chuyển ô, `UP`/`DOWN` tăng/giảm, `OK` kích hoạt), chạy ngầm toàn cục kể cả khi OLED tắt; đếm ngược hỗ trợ hành động khi hết giờ (`Bao coi` / `Tat Air` / `Tat AC` / `Tat het`).
   - **Lịch sử báo thức (`SCR_ALARM_HIST`)**: tự lưu tối đa 5 mốc `HH:MM:SS` gần nhất vào NVS (`al_hist`), loại trùng và xếp mới nhất lên đầu để chọn lại nhanh mà không cần cài lại.

## 5. Cờ Kconfig & mở rộng tiếp theo
- Mặc định release (`sdkconfig.defaults`):
  - `CONFIG_REMOTE_USE_MOCK_SERVICES=n`
  - `CONFIG_REMOTE_ENABLE_IR_NVS_REAL=y`
  - `CONFIG_REMOTE_ENABLE_IR_AC_REAL=y`
  - `CONFIG_REMOTE_ENABLE_BLE_REAL=y`
- **Mở rộng khi hoàn thiện PCB:**
  - `BAT_ADC` (`GPIO4`): bổ sung đọc `esp_adc/adc_oneshot.h` trong `services/hw_misc.c` (thay giá trị trả `-1` của `svc_battery_get_pct()` và đẩy `EVT_BAT_UPDATE`).
  - Hãng điều hòa mới: thêm 1 entry `ac_proto_desc_t` vào `k_ac_protos[]` trong `services/ir_ac_encoder.c` mà không cần sửa UI.
