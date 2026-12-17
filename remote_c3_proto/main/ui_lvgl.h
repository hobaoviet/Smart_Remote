#pragma once

#include <stdint.h>
#include "lvgl.h"
#include "app_events.h"

typedef void (*ui_contrast_cb_t)(uint8_t contrast);

void ui_lvgl_init(lv_disp_t *disp, ui_contrast_cb_t contrast_cb);
void ui_lvgl_handle_event(const ui_event_t *evt);
