#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/rmt_types.h"
#include "board_config.h"
#include "app_types.h"

/* Max raw RMT symbols persisted per learned IR slot (256 * 4B = 1024B) */
#define IR_RAW_MAX_SYMBOLS      256
#define IR_RAW_MIN_SYMBOLS      4

/* Initialize NVS store (loads settings & verifies NVS namespace) */
void nvs_store_init(void);

/* Buzzer setting query used by svc_buzzer_beep() */
bool nvs_store_is_buzzer_on(void);

/* Load or seed IR devices metadata + per-slot wave IDs */
void nvs_store_load_ir_meta(ir_dev_t devs[MAX_IR_DEVICES],
                            uint16_t wave_ids[MAX_IR_DEVICES][MAX_IR_SLOTS_PER_DEV],
                            uint16_t *out_next_wave_id);

/* Persist IR devices metadata + per-slot wave IDs */
esp_err_t nvs_store_save_ir_meta(const ir_dev_t devs[MAX_IR_DEVICES],
                                 const uint16_t wave_ids[MAX_IR_DEVICES][MAX_IR_SLOTS_PER_DEV],
                                 uint16_t next_wave_id);

/* Persist/load/erase individual raw RMT waveform blobs keyed by wave_id */
esp_err_t nvs_store_save_wave(uint16_t wave_id,
                              const rmt_symbol_word_t *syms,
                              uint16_t count);

esp_err_t nvs_store_load_wave(uint16_t wave_id,
                              rmt_symbol_word_t *out_syms,
                              uint16_t max_syms,
                              uint16_t *out_count);

bool nvs_store_wave_exists(uint16_t wave_id);
void nvs_store_erase_wave(uint16_t wave_id);

/* Persist/load local Air Conditioner state (Phase 3) */
void nvs_store_load_ac_state(ac_state_t *out);
void nvs_store_save_ac_state_deferred(const ac_state_t *st);
