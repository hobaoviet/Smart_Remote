set(REMOTE_SRCS
    "main.c"
    "input/keypad_matrix.c"
    "services/hw_misc.c"
    "ui/display_sh1106.c"
    "ui/ui_gfx.c"
    "ui/ui_manager.c"
)

if(CONFIG_REMOTE_USE_MOCK_SERVICES)
    list(APPEND REMOTE_SRCS "services/services_mock.c")
endif()

if(CONFIG_REMOTE_ENABLE_IR_NVS_REAL)
    list(APPEND REMOTE_SRCS
        "services/nvs_store.c"
        "services/ir_service.c"
    )
endif()

if(CONFIG_REMOTE_ENABLE_IR_AC_REAL)
    list(APPEND REMOTE_SRCS "services/ir_ac_encoder.c")
endif()

if(CONFIG_REMOTE_ENABLE_BLE_REAL)
    list(APPEND REMOTE_SRCS "services/ble_service.c")
endif()

idf_component_register(
    SRCS ${REMOTE_SRCS}
    INCLUDE_DIRS "."
    REQUIRES
        nvs_flash
        bt
        esp_driver_i2c
        esp_driver_gpio
        esp_driver_rmt
        esp_lcd
        esp_timer
)
