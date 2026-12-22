#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"
#include "driver/i2c_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lvgl_port.h"
#include "lvgl.h"

#include "board_config.h"
#include "ui/display_sh1106.h"

#if OLED_USE_SH1106
#include "esp_lcd_panel_sh1106.h"
#else
#include "esp_lcd_panel_vendor.h"
#endif

#define TAG "DISP_SH1106"

#define FB_BYTES        ((OLED_WIDTH * OLED_HEIGHT) / 8)    /* 1024 bytes */
#define PALETTE_BYTES   8                                   /* 2 * sizeof(lv_color32_t) */

/* Single static LVGL indexed 1-bit canvas buffer: 8-byte palette + 1024-byte bitmap */
static uint8_t s_canvas_buf[PALETTE_BYTES + FB_BYTES];
static lv_obj_t *s_canvas = NULL;
static esp_lcd_panel_handle_t s_panel = NULL;
static esp_lcd_panel_io_handle_t s_io = NULL;
static bool s_ready = false;
static bool s_powered = true;

static bool i2c_scan_bus(i2c_master_bus_handle_t bus_handle)
{
    bool found_oled = false;
    int count = 0;

    ESP_LOGI(TAG, "Scanning I2C (SDA=GPIO%d, SCL=GPIO%d) [0x03..0x77]...",
             OLED_I2C_SDA, OLED_I2C_SCL);

    for (uint16_t addr = 0x03; addr <= 0x77; addr++) {
        if (i2c_master_probe(bus_handle, addr, 50) == ESP_OK) {
            ESP_LOGI(TAG, "  I2C ACK at 0x%02X", addr);
            count++;
            if (addr == OLED_I2C_ADDR) {
                found_oled = true;
            }
        }
    }

    if (count == 0) {
        ESP_LOGW(TAG, "No I2C devices found on bus");
    }
    if (!found_oled) {
        ESP_LOGW(TAG, "OLED 0x%02X not detected! Check SDA(GPIO%d)/SCL(GPIO%d)/VCC/GND. "
                      "Running headless.",
                 OLED_I2C_ADDR, OLED_I2C_SDA, OLED_I2C_SCL);
    }
    return found_oled;
}

bool display_sh1106_init(void)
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
        return false;
    }

    if (!i2c_scan_bus(i2c_bus)) {
        return false;
    }

    esp_lcd_panel_io_i2c_config_t io_cfg = {
        .dev_addr = OLED_I2C_ADDR,
        .scl_speed_hz = OLED_I2C_FREQ_HZ,
        .control_phase_bytes = 1,
        .dc_bit_offset = 6,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };

    err = esp_lcd_new_panel_io_i2c(i2c_bus, &io_cfg, &s_io);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_new_panel_io_i2c failed: %s", esp_err_to_name(err));
        return false;
    }

    esp_lcd_panel_dev_config_t panel_cfg = {
        .bits_per_pixel = 1,
        .reset_gpio_num = OLED_RESET_GPIO,
    };

#if OLED_USE_SH1106
    esp_lcd_panel_sh1106_config_t sh1106_cfg = {};
    panel_cfg.vendor_config = &sh1106_cfg;
    err = esp_lcd_new_panel_sh1106(s_io, &panel_cfg, &s_panel);
    ESP_LOGI(TAG, "OLED driver: SH1106 (addr=0x%02X, col_offset=%d handled by driver)",
             OLED_I2C_ADDR, OLED_SH1106_COL_OFFSET);
#else
    esp_lcd_panel_ssd1306_config_t ssd1306_cfg = {
        .height = OLED_HEIGHT,
    };
    panel_cfg.vendor_config = &ssd1306_cfg;
    err = esp_lcd_new_panel_ssd1306(s_io, &panel_cfg, &s_panel);
    ESP_LOGI(TAG, "OLED driver: SSD1306 (addr=0x%02X)", OLED_I2C_ADDR);
#endif

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "OLED panel creation failed: %s", esp_err_to_name(err));
        return false;
    }

    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));
    /* Set a crisp initial contrast (0xCF) */
    uint8_t contrast = 0xCF;
    esp_lcd_panel_io_tx_param(s_io, 0x81, &contrast, 1);
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel, true));
    s_powered = true;

    lvgl_port_cfg_t lvgl_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    lvgl_cfg.task_stack = 4096;
    lvgl_cfg.task_priority = 4;
    ESP_ERROR_CHECK(lvgl_port_init(&lvgl_cfg));

    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = s_io,
        .panel_handle = s_panel,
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
        return false;
    }

    memset(s_canvas_buf, 0, sizeof(s_canvas_buf));

    if (lvgl_port_lock(0)) {
        lv_obj_t *scr = lv_disp_get_scr_act(disp);
        lv_obj_clean(scr);
        lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_pad_all(scr, 0, 0);
        lv_obj_set_style_border_width(scr, 0, 0);

        s_canvas = lv_canvas_create(scr);
        lv_canvas_set_buffer(s_canvas, s_canvas_buf,
                             OLED_WIDTH, OLED_HEIGHT, LV_IMG_CF_INDEXED_1BIT);
        /* Match esp_lvgl_port LVGL8 monochrome callback: white=OFF(0), black=ON(1) */
        lv_canvas_set_palette(s_canvas, 0, lv_color_white());
        lv_canvas_set_palette(s_canvas, 1, lv_color_black());
        lv_obj_set_pos(s_canvas, 0, 0);
        lv_obj_invalidate(s_canvas);

        lvgl_port_unlock();
    }

    s_ready = true;
    ESP_LOGI(TAG, "SH1106 display ready via LVGL 8.4 indexed 1-bit canvas (%u B)",
             (unsigned)sizeof(s_canvas_buf));
    return true;
}

void display_sh1106_set_power(bool on)
{
    if (!s_ready || s_io == NULL || s_powered == on) {
        return;
    }
    if (lvgl_port_lock(0)) {
        uint8_t cmd = on ? 0xAF : 0xAE;
        esp_err_t err = esp_lcd_panel_io_tx_param(s_io, cmd, NULL, 0);
        if (err == ESP_OK) {
            s_powered = on;
            ESP_LOGI(TAG, "OLED power %s (0x%02X)", on ? "ON" : "OFF", cmd);
        } else {
            ESP_LOGW(TAG, "OLED power cmd failed: %s", esp_err_to_name(err));
        }
        lvgl_port_unlock();
    }
}

void display_sh1106_present(const uint8_t *fb_row_major_1024)
{
    if (!s_ready || s_canvas == NULL || fb_row_major_1024 == NULL || !s_powered) {
        return;
    }
    if (lvgl_port_lock(0)) {
        memcpy(s_canvas_buf + PALETTE_BYTES, fb_row_major_1024, FB_BYTES);
        lv_obj_invalidate(s_canvas);
        lvgl_port_unlock();
    }
}
