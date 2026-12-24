#pragma once

/*
 * Real IR RMT v5 service (Phase 2).
 * Single-owner task_ir manages TX (GPIO6, 38 kHz) and RX (GPIO7, VS1838B),
 * anti-self-echo gating, and NVS-backed raw waveform persistence.
 */

void ir_service_init(void);
