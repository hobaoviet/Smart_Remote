#pragma once

#include <stdint.h>

/* Stop active buzzer immediately (called when user disables buzzer in settings) */
void svc_buzzer_stop(void);

/* Monotonic uptime in seconds tracked by the 1 Hz system tick */
uint32_t hw_misc_get_uptime_s(void);
