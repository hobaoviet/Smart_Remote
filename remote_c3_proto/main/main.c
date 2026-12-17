#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/i2c_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lvgl_port.h"

#include "board_config.h"
#include "app_events.h"
#include "ble_client.h"
#include "ir_rmt_stub.h"
#include "ui_lvgl.h"

#if OLED_USE_SH1106
#include "esp_lcd_panel_sh1106.h"
#else
#include "esp_lcd_panel_vendor.h"
#endif

#define TAG "REMOTE_C3"

QueueHandle_t g_ui_evt_queue = NULL;

static esp_lcd_panel_io_handle_t s_oled_io_handle = NULL;

static void oled_set_contrast(uint8_t contrast)
{
    if (s_oled_io_handle == NULL) {
        return;
    }
    esp_err_t err = esp_lcd_panel_io_tx_param(s_oled_io_handle, 0x81, &contrast, 1);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to set OLED contrast 0x%02X (%s)",
                 contrast, esp_err_to_name(err));
    }
}

static bool i2c_scan_bus(i2c_master_bus_handle_t bus_handle)
{
    bool oled_found = false;
    int found_count = 0;

    ESP_LOGI(TAG, "Scanning I2C bus (SDA=GPIO%d, SCL=GPIO%d) [0x03..0x77]...",
             OLED_I2C_SDA, OLED_I2C_SCL);

    for (uint16_t addr = 0x03; addr <= 0x77; addr++) {
        esp_err_t ret = i2c_master_probe(bus_handle, addr, 50);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "  I2C device ACK at 0x%02X", addr);
            found_count++;
            if (addr == OLED_I2C_ADDR) {
                oled_found = true;
            }
        }
    }

    if (found_count == 0) {
        ESP_LOGW(TAG, "No I2C devices found on bus!");
    }

    if (!oled_found) {
        ESP_LOGW(TAG,
                 "OLED not detected at 0x%02X! Check SDA(GPIO%d)/SCL(GPIO%d), "
                 "VCC/GND, and ADD_SELECT address (0x3C vs 0x3D). Continuing without OLED.",
                 OLED_I2C_ADDR, OLED_I2C_SDA, OLED_I2C_SCL);
    }

    return oled_found;
}

static lv_disp_t *oled_lvgl_init(void)
{
    i2c_master_bus_handle_t i2c_bus = NULL;
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = OLED_I2C_PORT,
        .sda_io_num = OLED_I2C_SDA,
        .scl_io_num = OLED_I2C_SCL,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
        return NULL;
    }

    if (!i2c_scan_bus(i2c_bus)) {
        return NULL;
    }

    esp_lcd_panel_io_i2c_config_t io_cfg = {
        .dev_addr = OLED_I2C_ADDR,
        .scl_speed_hz = OLED_I2C_FREQ_HZ,
        .control_phase_bytes = 1,
        .dc_bit_offset = 6,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };

    err = esp_lcd_new_panel_io_i2c(i2c_bus, &io_cfg, &s_oled_io_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_new_panel_io_i2c failed: %s", esp_err_to_name(err));
        return NULL;
    }

    esp_lcd_panel_handle_t panel_handle = NULL;
    esp_lcd_panel_dev_config_t panel_cfg = {
        .bits_per_pixel = 1,
        .reset_gpio_num = OLED_RESET_GPIO,
    };

#if OLED_USE_SH1106
    esp_lcd_panel_sh1106_config_t sh1106_cfg = {};
    panel_cfg.vendor_config = &sh1106_cfg;
    err = esp_lcd_new_panel_sh1106(s_oled_io_handle, &panel_cfg, &panel_handle);
    ESP_LOGI(TAG, "OLED driver: SH1106 (0x%02X)", OLED_I2C_ADDR);
#else
    esp_lcd_panel_ssd1306_config_t ssd1306_cfg = {
        .height = OLED_HEIGHT,
    };
    panel_cfg.vendor_config = &ssd1306_cfg;
    err = esp_lcd_new_panel_ssd1306(s_oled_io_handle, &panel_cfg, &panel_handle);
    ESP_LOGI(TAG, "OLED driver: SSD1306 (0x%02X)", OLED_I2C_ADDR);
#endif

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "OLED panel creation failed: %s", esp_err_to_name(err));
        return NULL;
    }

    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));

    lvgl_port_cfg_t lvgl_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    lvgl_cfg.task_stack = 4096;
    lvgl_cfg.task_priority = 4;
    ESP_ERROR_CHECK(lvgl_port_init(&lvgl_cfg));

    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = s_oled_io_handle,
        .panel_handle = panel_handle,
        .buffer_size = OLED_WIDTH * OLED_HEIGHT,
        .double_buffer = false,
        .hres = OLED_WIDTH,
        .vres = OLED_HEIGHT,
        .monochrome = true,
        .rotation = {
            .swap_xy = false,
            .mirror_x = false,
            .mirror_y = false,
        },
    };

    lv_disp_t *disp = lvgl_port_add_disp(&disp_cfg);
    if (disp == NULL) {
        ESP_LOGE(TAG, "lvgl_port_add_disp failed");
        return NULL;
    }

    return disp;
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    g_ui_evt_queue = xQueueCreate(16, sizeof(ui_event_t));
    configASSERT(g_ui_evt_queue != NULL);

    lv_disp_t *disp = oled_lvgl_init();
    ui_lvgl_init(disp, oled_set_contrast);

    ir_init();
    input_init();
    ble_client_init();

    ESP_LOGI(TAG, "Remote C3 prototype ready");

    ui_event_t evt;
    while (1) {
        if (xQueueReceive(g_ui_evt_queue, &evt, portMAX_DELAY) == pdTRUE) {
            ui_lvgl_handle_event(&evt);
        }
    }
}
