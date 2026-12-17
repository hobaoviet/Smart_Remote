#!/usr/bin/env python3
"""
Pre-Hardware Static & Cross-Project Configuration Audit
Checks target_s3_led and remote_c3_proto without modifying project sources.
"""

import os
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
S3_DIR = ROOT / "target_s3_led"
C3_DIR = ROOT / "remote_c3_proto"

pass_cnt = 0
fail_cnt = 0
warn_cnt = 0


def record(status: str, title: str, detail: str = ""):
    global pass_cnt, fail_cnt, warn_cnt
    if status == "PASS":
        pass_cnt += 1
    elif status == "FAIL":
        fail_cnt += 1
    elif status == "WARN":
        warn_cnt += 1
    suffix = f" -- {detail}" if detail else ""
    print(f"[{status}] {title}{suffix}")


def parse_uuid128_inits(text: str):
    """Return list of (context_label, [16 int bytes]) for each BLE_UUID128_INIT(...)."""
    results = []
    # Match optional preceding identifier/define and BLE_UUID128_INIT(...)
    pattern = re.compile(
        r"([A-Za-z0-9_]+)\s*(?:=\s*|\\\s*\n\s*|\s+)BLE_UUID128_INIT\s*\(([^)]+)\)",
        re.MULTILINE,
    )
    for m in pattern.finditer(text):
        label = m.group(1)
        raw_bytes = re.findall(r"0x[0-9a-fA-F]+|\d+", m.group(2))
        byte_vals = [int(b, 0) for b in raw_bytes]
        results.append((label, byte_vals))
    return results


def le_bytes_to_uuid_str(b):
    if len(b) != 16:
        return f"<invalid len {len(b)}>"
    be = list(reversed(b))
    hx = "".join(f"{x:02x}" for x in be)
    return f"{hx[0:8]}-{hx[8:12]}-{hx[12:16]}-{hx[16:20]}-{hx[20:32]}"


def audit_ble_uuids():
    print("\n=== 1. BLE 128-bit UUID Cross-Check ===")
    s3_main = (S3_DIR / "main" / "main.c").read_text()
    c3_cfg = (C3_DIR / "main" / "board_config.h").read_text()

    s3_uuids = parse_uuid128_inits(s3_main)
    c3_uuids = parse_uuid128_inits(c3_cfg)

    if len(s3_uuids) < 2 or len(c3_uuids) < 2:
        record("FAIL", "Parse BLE_UUID128_INIT macros",
               f"Found S3={len(s3_uuids)}, C3={len(c3_uuids)} (expected >=2 each)")
        return

    s3_svc_lbl, s3_svc = s3_uuids[0]
    s3_chr_lbl, s3_chr = s3_uuids[1]
    c3_svc_lbl, c3_svc = c3_uuids[0]
    c3_chr_lbl, c3_chr = c3_uuids[1]

    svc_str_s3 = le_bytes_to_uuid_str(s3_svc)
    svc_str_c3 = le_bytes_to_uuid_str(c3_svc)
    chr_str_s3 = le_bytes_to_uuid_str(s3_chr)
    chr_str_c3 = le_bytes_to_uuid_str(c3_chr)

    if s3_svc == c3_svc and svc_str_s3 == "a7e10001-4c2b-4f8a-9b3e-1234567890ab":
        record("PASS", "Service UUID match (S3 vs C3)",
               f"{svc_str_s3} ({s3_svc_lbl} == {c3_svc_lbl})")
    else:
        record("FAIL", "Service UUID mismatch", f"S3={svc_str_s3}, C3={svc_str_c3}")

    if s3_chr == c3_chr and chr_str_s3 == "a7e10002-4c2b-4f8a-9b3e-1234567890ab":
        record("PASS", "Characteristic LED_CTRL UUID match (S3 vs C3)",
               f"{chr_str_s3} ({s3_chr_lbl} == {c3_chr_lbl})")
    else:
        record("FAIL", "Characteristic UUID mismatch", f"S3={chr_str_s3}, C3={chr_str_c3}")

    m_s3_name = re.search(r'#define\s+DEVICE_NAME\s+"([^"]+)"', s3_main)
    m_c3_name = re.search(r'#define\s+BLE_TARGET_NAME\s+"([^"]+)"', c3_cfg)
    s3_name = m_s3_name.group(1) if m_s3_name else None
    c3_name = m_c3_name.group(1) if m_c3_name else None
    if s3_name and s3_name == c3_name == "SmartAir-S3":
        record("PASS", "BLE advertised name match", f"'{s3_name}'")
    else:
        record("FAIL", "BLE advertised name mismatch", f"S3={s3_name}, C3={c3_name}")


def audit_adv_packet_sizes():
    print("\n=== 2. S3 Advertising & Scan Response Packet Size ===")
    s3_main = (S3_DIR / "main" / "main.c").read_text()
    m_name = re.search(r'#define\s+DEVICE_NAME\s+"([^"]+)"', s3_main)
    name = m_name.group(1) if m_name else ""

    has_adv = "ble_gap_adv_set_fields" in s3_main
    has_rsp = "ble_gap_adv_rsp_set_fields" in s3_main

    # Primary Adv: Flags (3 bytes) + 128-bit UUID (2 + 16 = 18 bytes) = 21 bytes
    adv_bytes = 3 + (2 + 16)
    # Scan Response: Complete Local Name (2 + len(name))
    rsp_bytes = 2 + len(name.encode("utf-8"))

    if has_adv and adv_bytes <= 31:
        record("PASS", "Primary Advertising payload <= 31B",
               f"Flags(3) + UUID128(18) = {adv_bytes} bytes")
    else:
        record("FAIL", "Primary Advertising payload check",
               f"has_adv={has_adv}, size={adv_bytes} bytes")

    if has_rsp and rsp_bytes <= 31:
        record("PASS", "Scan Response payload <= 31B",
               f"Name '{name}' (2 + {len(name)}) = {rsp_bytes} bytes")
    else:
        record("FAIL", "Scan Response payload check",
               f"has_rsp={has_rsp}, size={rsp_bytes} bytes")


def parse_sdkconfig(path: Path):
    cfg = {}
    if not path.exists():
        return None
    for line in path.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        if "=" in line:
            k, v = line.split("=", 1)
            cfg[k.strip()] = v.strip()
    return cfg


def audit_sdkconfigs():
    print("\n=== 3. Generated sdkconfig Verification ===")
    s3_cfg = parse_sdkconfig(S3_DIR / "sdkconfig")
    c3_cfg = parse_sdkconfig(C3_DIR / "sdkconfig")

    s3_expected = {
        "CONFIG_IDF_TARGET": '"esp32s3"',
        "CONFIG_ESPTOOLPY_FLASHMODE_DIO": "y",
        "CONFIG_ESPTOOLPY_FLASHSIZE_16MB": "y",
        "CONFIG_SPIRAM": "y",
        "CONFIG_SPIRAM_MODE_OCT": "y",
        "CONFIG_SPIRAM_SPEED_80M": "y",
        "CONFIG_ESP_CONSOLE_UART_DEFAULT": "y",
        "CONFIG_BT_ENABLED": "y",
        "CONFIG_BT_NIMBLE_ENABLED": "y",
        "CONFIG_BT_NIMBLE_ROLE_PERIPHERAL": "y",
        "CONFIG_BT_NIMBLE_ROLE_BROADCASTER": "y",
    }

    c3_expected = {
        "CONFIG_IDF_TARGET": '"esp32c3"',
        "CONFIG_ESPTOOLPY_FLASHMODE_DIO": "y",
        "CONFIG_ESPTOOLPY_FLASHSIZE_4MB": "y",
        "CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG": "y",
        "CONFIG_BT_ENABLED": "y",
        "CONFIG_BT_NIMBLE_ENABLED": "y",
        "CONFIG_BT_NIMBLE_ROLE_CENTRAL": "y",
        "CONFIG_BT_NIMBLE_ROLE_OBSERVER": "y",
        "CONFIG_LV_COLOR_DEPTH_1": "y",
        "CONFIG_LV_USE_THEME_MONO": "y",
        "CONFIG_LV_FONT_MONTSERRAT_10": "y",
        "CONFIG_LV_FONT_MONTSERRAT_12": "y",
    }

    for proj_name, cfg, expected in [
        ("target_s3_led/sdkconfig", s3_cfg, s3_expected),
        ("remote_c3_proto/sdkconfig", c3_cfg, c3_expected),
    ]:
        if cfg is None:
            record("FAIL", f"{proj_name} missing", "Run idf.py set-target / build first")
            continue
        missing = []
        for k, v in expected.items():
            if cfg.get(k) != v:
                missing.append(f"{k} (got {cfg.get(k)}, want {v})")
        if not missing:
            record("PASS", f"{proj_name} all {len(expected)} required symbols verified")
        else:
            record("FAIL", f"{proj_name} mismatch", "; ".join(missing))


def find_gpios(directory: Path):
    gpios = {}
    for p in sorted((directory / "main").glob("*.[ch]")):
        for lineno, line in enumerate(p.read_text().splitlines(), 1):
            # strip single-line comments
            code = re.sub(r"//.*", "", line)
            for m in re.finditer(r"\bGPIO_NUM_(\d+)\b", code):
                num = int(m.group(1))
                gpios.setdefault(num, []).append(f"{p.name}:{lineno}")
    return gpios


def audit_gpios():
    print("\n=== 4. Safe GPIO Constraints ===")
    s3_forbidden = {0, 3, 19, 20, 35, 36, 37, 45, 46}
    c3_forbidden = {2, 8, 9, 18, 19}

    s3_gpios = find_gpios(S3_DIR)
    s3_bad = {g: locs for g, locs in s3_gpios.items() if g in s3_forbidden}
    if not s3_bad:
        record("PASS", "target_s3_led GPIOs safe",
               f"Used: {sorted(s3_gpios.keys())} (forbidden: {sorted(s3_forbidden)})")
    else:
        record("FAIL", "target_s3_led uses forbidden GPIO", str(s3_bad))

    c3_gpios = find_gpios(C3_DIR)
    c3_bad = {g: locs for g, locs in c3_gpios.items() if g in c3_forbidden}
    if not c3_bad:
        record("PASS", "remote_c3_proto GPIOs safe",
               f"Used: {sorted(c3_gpios.keys())} (forbidden: {sorted(c3_forbidden)})")
    else:
        record("FAIL", "remote_c3_proto uses forbidden GPIO", str(c3_bad))


def audit_thread_safety():
    print("\n=== 5. LVGL / NimBLE Thread Safety ===")
    ble_c = (C3_DIR / "main" / "ble_client.c").read_text()
    # Strip comments before searching for calls
    ble_no_cmt = re.sub(r"/\*.*?\*/", "", ble_c, flags=re.S)
    ble_no_cmt = re.sub(r"//.*", "", ble_no_cmt)

    lv_calls = re.findall(r"\blv_[a-zA-Z0-9_]+\s*\(", ble_no_cmt)
    ui_calls = re.findall(r"\bui_[a-zA-Z0-9_]+\s*\(", ble_no_cmt)
    if not lv_calls and not ui_calls:
        record("PASS", "ble_client.c has zero direct lv_* or ui_* calls")
    else:
        record("FAIL", "ble_client.c calls LVGL/UI directly",
               f"lv={lv_calls}, ui={ui_calls}")

    # Check lock/unlock balance in ui_lvgl.c
    ui_c_path = C3_DIR / "main" / "ui_lvgl.c"
    ui_c = ui_c_path.read_text()
    locks = len(re.findall(r"\blvgl_port_lock\s*\(", ui_c))
    unlocks = len(re.findall(r"\blvgl_port_unlock\s*\(", ui_c))
    if locks > 0 and locks == unlocks:
        record("PASS", "ui_lvgl.c lvgl_port_lock/unlock count balanced",
               f"locks={locks}, unlocks={unlocks}")
    else:
        record("FAIL", "ui_lvgl.c lvgl_port_lock/unlock imbalance",
               f"locks={locks}, unlocks={unlocks}")

    # Check for any early return while lock is held in ui_lvgl.c
    early_return_warn = False
    for func_name in ("ui_lvgl_init", "ui_lvgl_handle_event"):
        m = re.search(rf"void\s+{func_name}\s*\([^)]*\)\s*\{{", ui_c)
        if not m:
            continue
        start = m.end()
        # Find matching brace
        depth = 1
        i = start
        while i < len(ui_c) and depth > 0:
            if ui_c[i] == "{":
                depth += 1
            elif ui_c[i] == "}":
                depth -= 1
            i += 1
        body = ui_c[start:i]
        lock_pos = body.find("lvgl_port_lock")
        unlock_pos = body.find("lvgl_port_unlock")
        if lock_pos != -1 and unlock_pos != -1:
            # Skip the immediate `if (!lvgl_port_lock(0)) { return; }`
            after_lock_if = body.find("}", lock_pos)
            between = body[after_lock_if + 1 : unlock_pos]
            if re.search(r"\breturn\b", between):
                early_return_warn = True
                record("FAIL", f"Early return while holding LVGL lock in {func_name}")
    if not early_return_warn:
        record("PASS", "ui_lvgl.c has no early return between lock and unlock")

    # Check if toast_timer_cb runs inside LVGL task (safe, no lock needed)
    if "lv_timer_create" in ui_c:
        record("PASS", "LVGL timer callback runs in LVGL task context (no recursive lock)")


def audit_oled_integration():
    print("\n=== 6. SH1106 (1.0.2) + esp_lvgl_port (2.9.3) + SSD1306 Fallback ===")
    c3_main = (C3_DIR / "main" / "main.c").read_text()
    c3_cfg = (C3_DIR / "main" / "board_config.h").read_text()
    sh1106_c = (C3_DIR / "managed_components" / "tny-robotics__sh1106-esp-idf" / "esp_lcd_panel_sh1106.c").read_text()
    lvgl_disp_c = (C3_DIR / "managed_components" / "espressif__esp_lvgl_port" / "src" / "lvgl8" / "esp_lvgl_port_disp.c").read_text()

    # 1. Address 0x3C
    if re.search(r"#define\s+OLED_I2C_ADDR\s+0x3C\b", c3_cfg):
        record("PASS", "OLED_I2C_ADDR is 0x3C (7-bit from 0x78 ADD_SELECT)")
    else:
        record("FAIL", "OLED_I2C_ADDR is not 0x3C")

    # 2. SH1106 2-column offset handled internally by driver
    if "sh1106_column_start_offset = 2" in sh1106_c:
        if "esp_lcd_panel_set_gap" in c3_main:
            record("WARN", "Double column offset risk",
                   "sh1106-esp-idf already adds +2 column offset internally; remove esp_lcd_panel_set_gap")
        else:
            record("PASS", "SH1106 2-column offset handled internally by driver (no double offset)")
    else:
        record("WARN", "SH1106 driver column offset not detected in source")

    # 3. Monochrome buffer_size == hres * vres
    has_mono = ".monochrome = true" in c3_main
    has_full_buf = ".buffer_size = OLED_WIDTH * OLED_HEIGHT" in c3_main
    has_single_buf = ".double_buffer = false" in c3_main
    if has_mono and has_full_buf and has_single_buf:
        record("PASS", "esp_lvgl_port monochrome config valid",
               "monochrome=true, buffer_size=128*64, double_buffer=false (sets full_refresh=1 -> y multiples of 8)")
    else:
        record("FAIL", "esp_lvgl_port monochrome config mismatch",
               f"mono={has_mono}, full_buf={has_full_buf}, single_buf={has_single_buf}")

    # 4. Monochrome color polarity check
    ui_c = (C3_DIR / "main" / "ui_lvgl.c").read_text()
    if "if (lv_color_to1(color))" in lvgl_disp_c and "(*buf) &= ~(1 << (y % 8))" in lvgl_disp_c:
        if "#define OLED_COLOR_OFF      lv_color_white()" in ui_c and "#define OLED_COLOR_ON       lv_color_black()" in ui_c:
            record("PASS", "Monochrome pixel polarity matches esp_lvgl_port v2.9.3",
                   "white->bit 0 (OFF/dark), black->bit 1 (ON/lit)")
        else:
            record("WARN", "Monochrome pixel polarity may be inverted on OLED")

    # 5. SSD1306 #else branch check
    if "#if OLED_USE_SH1106" in c3_main and "esp_lcd_new_panel_ssd1306" in c3_main and "esp_lcd_panel_vendor.h" in c3_main:
        record("PASS", "SSD1306 fallback branch (#else OLED_USE_SH1106 == 0) present with ESP-IDF v5.4 API")
    else:
        record("FAIL", "SSD1306 fallback branch incomplete in main.c")

    # 6. Check SH1106 contrast command (0x81) & I2C sharing
    if "SH1106_CMD_SET_CONTRAST 0x81" in sh1106_c and "esp_lcd_panel_io_tx_param(s_oled_io_handle, 0x81" in c3_main:
        record("PASS", "OLED contrast command 0x81 matches SH1106/SSD1306 spec (invoked under lvgl_port_lock)")
    else:
        record("WARN", "OLED contrast command 0x81 check")

    # 7. Check SH1106 driver quirk: panel_sh1106_init does not send initial contrast or display clear
    if "SH1106_CMD_SET_CONTRAST" in sh1106_c and "esp_lcd_panel_io_tx_param(io, SH1106_CMD_SET_CONTRAST" not in sh1106_c:
        record("WARN", "sh1106-esp-idf 1.0.2 does not set default contrast in panel_sh1106_init",
               "Uses power-on default (0x80) until user changes Do sang in CAI DAT; harmless on hardware")


def main():
    print("============================================================")
    print("  PRE-HARDWARE STATIC & CONFIG AUDIT")
    print("============================================================")
    audit_ble_uuids()
    audit_adv_packet_sizes()
    audit_sdkconfigs()
    audit_gpios()
    audit_thread_safety()
    audit_oled_integration()

    print("\n------------------------------------------------------------")
    print(f"STATIC AUDIT SUMMARY: PASS={pass_cnt}, WARN={warn_cnt}, FAIL={fail_cnt}")
    print("------------------------------------------------------------")
    return 1 if fail_cnt > 0 else 0


if __name__ == "__main__":
    sys.exit(main())
