idf_component_register(
    SRCS
        "main.c"
        "input_2btn.c"
        "ui_lvgl.c"
        "ble_client.c"
        "ir_rmt_stub.c"
    INCLUDE_DIRS "."
    REQUIRES
        nvs_flash
        bt
        driver
        esp_driver_i2c
        esp_driver_gpio
        esp_lcd
        esp_timer
)
