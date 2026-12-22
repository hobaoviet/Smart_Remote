#pragma once

#include "app_events.h"

/**
 * UI Manager (18 screens, Flash const dispatch table, sole owner of display_sh1106).
 * Only task_ui should call these functions.
 */
void ui_manager_init(void);
void ui_manager_handle_event(const app_event_t *evt);
void ui_log_resources(void);
