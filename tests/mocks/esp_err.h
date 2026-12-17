#pragma once

#include <assert.h>
#include <stdint.h>

typedef int esp_err_t;

#define ESP_OK                      0
#define ESP_FAIL                    (-1)
#define ESP_ERR_INVALID_ARG         0x102
#define ESP_ERR_INVALID_STATE       0x103
#define ESP_ERR_NVS_NO_FREE_PAGES   0x110D
#define ESP_ERR_NVS_NEW_VERSION_FOUND 0x1110

#define ESP_ERROR_CHECK(x) do { esp_err_t _rc = (x); assert(_rc == ESP_OK); } while (0)

static inline const char *esp_err_to_name(esp_err_t code)
{
    return (code == ESP_OK) ? "ESP_OK" : "ESP_ERR";
}
