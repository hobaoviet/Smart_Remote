#pragma once

#include "driver/gpio.h"
#include "driver/i2c_master.h"

/* ============================================================================
 * SmartRemote-V2 — Hardware Pinout & Timing (Single Source of Truth)
 * Board: ESP32-C3 SuperMini on Remote_v2 PCB
 * Note:  GPIO20/21 are UART0 pins, freed because console uses USB Serial/JTAG.
 *        GPIO2/8 are strapping pins; I2C external pull-ups keep both HIGH at boot.
 * ============================================================================ */

/* ================= OLED 1.3" SH1106 I2C (ADD_SELECT = 0x78 -> 0x3C) ================= */
#define OLED_I2C_PORT           I2C_NUM_0
#define OLED_I2C_ADDR           0x3C
#define OLED_I2C_SDA            GPIO_NUM_8
#define OLED_I2C_SCL            GPIO_NUM_2
#define OLED_I2C_FREQ_HZ        (400 * 1000)
#define OLED_RESET_GPIO         (-1)
#define OLED_WIDTH              128
#define OLED_HEIGHT             64
#define OLED_USE_SH1106         1       /* 1: SH1106 (1.3"), 0: SSD1306 built-in */
#define OLED_SH1106_COL_OFFSET  2       /* SH1106 132-col RAM -> 128-col glass (+2) */

/* ================= 3x3 Matrix Keypad (100k pull-up on cols, NO diodes) ================= */
#define MATRIX_ROW_COUNT        3
#define MATRIX_COL_COUNT        3

#define MATRIX_ROW_1_GPIO       GPIO_NUM_5
#define MATRIX_ROW_2_GPIO       GPIO_NUM_20
#define MATRIX_ROW_3_GPIO       GPIO_NUM_21

#define MATRIX_COL_1_GPIO       GPIO_NUM_0
#define MATRIX_COL_2_GPIO       GPIO_NUM_1
#define MATRIX_COL_3_GPIO       GPIO_NUM_3

/* ================= IR, Buzzer & Battery Peripherals ================= */
#define IR_TX_GPIO              GPIO_NUM_6
#define IR_RX_GPIO              GPIO_NUM_7
#define BUZZER_GPIO             GPIO_NUM_10
#define BAT_ADC_GPIO            GPIO_NUM_4      /* ADC1_CH4 (reserved until PCB divider populated) */

/* ================= Timing Constants ================= */
#define DEBOUNCE_MS             25
#define LONG_PRESS_MS           600
#define TOAST_MS                1500
#define IR_CAP_TIMEOUT_S        10
#define TX_FLASH_MS             150

/* ================= Limits ================= */
#define MAX_IR_DEVICES          4
#define MAX_IR_SLOTS_PER_DEV    8
#define MAX_BINDABLE_KEYS       7       /* PWR, UP, LEFT, OK, RIGHT, DOWN, REPEAT */
#define IR_LABEL_MAX_LEN        12      /* Max chars entered on SCR_KB */
#define MAX_BLE_DEVICES         4
#define APP_EVT_QUEUE_LEN       24
#define TASK_UI_STACK_BYTES     6144
#define TASK_INPUT_STACK_BYTES  2560
#define TASK_UI_PRIO            5
#define TASK_INPUT_PRIO         6
