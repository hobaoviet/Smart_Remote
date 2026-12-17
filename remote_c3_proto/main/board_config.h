#pragma once

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "host/ble_uuid.h"

/* ================= OLED 1.3" I2C (ADD_SELECT = 0x78 -> 7-bit 0x3C) ================= */
#define OLED_I2C_PORT           I2C_NUM_0
#define OLED_I2C_ADDR           0x3C
#define OLED_I2C_SDA            GPIO_NUM_4
#define OLED_I2C_SCL            GPIO_NUM_5
#define OLED_I2C_FREQ_HZ        (400 * 1000)
#define OLED_RESET_GPIO         (-1)
#define OLED_WIDTH              128
#define OLED_HEIGHT             64
#define OLED_USE_SH1106         1   /* 1: SH1106 (1.3" OLED), 0: SSD1306 built-in ESP-IDF */

/* ================= 2-Button Input (Active LOW, Internal Pull-Up) ================= */
#define BTN_MOVE_GPIO           GPIO_NUM_3
#define BTN_OK_GPIO             GPIO_NUM_1

/* ================= BLE Shared Protocol (Little-Endian 128-bit UUIDs) ================= */
#define BLE_TARGET_NAME         "SmartAir-S3"

/* Service UUID: a7e10001-4c2b-4f8a-9b3e-1234567890ab */
#define BLE_SMARTAIR_SVC_UUID_INIT \
    BLE_UUID128_INIT(0xab, 0x90, 0x78, 0x56, 0x34, 0x12, 0x3e, 0x9b, \
                     0x8a, 0x4f, 0x2b, 0x4c, 0x01, 0x00, 0xe1, 0xa7)

/* Characteristic LED_CTRL UUID: a7e10002-4c2b-4f8a-9b3e-1234567890ab */
#define BLE_SMARTAIR_LED_CHR_UUID_INIT \
    BLE_UUID128_INIT(0xab, 0x90, 0x78, 0x56, 0x34, 0x12, 0x3e, 0x9b, \
                     0x8a, 0x4f, 0x2b, 0x4c, 0x02, 0x00, 0xe1, 0xa7)
