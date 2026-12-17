#pragma once
static inline void nimble_port_freertos_init(void (*host_task)(void *)) { (void)host_task; }
static inline void nimble_port_freertos_deinit(void) {}
