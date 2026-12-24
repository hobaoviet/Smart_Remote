#pragma once

/*
 * Pure C service interface (Ports & Adapters boundary).
 * UI modules MUST ONLY include this header — NEVER driver/rmt_*, nimble/...,
 * host/ble_..., or nvs_flash.h.
 */

#include <stdbool.h>
#include <stdint.h>
#include "app_types.h"

/* Core */
void svc_init(void);
void svc_buzzer_beep(beep_type_t type);
int8_t svc_battery_get_pct(void);   /* Returns -1 when battery not attached */
void svc_clock_set_unix_utc(uint32_t unix_utc);
bool svc_clock_get_local(app_clock_t *out);

/* BLE (single connection model) */
bool svc_ble_is_connected(void);
int8_t svc_ble_get_rssi_pct(void);
void svc_ble_start_scan(void);
bool svc_ble_is_scanning(void);
bool svc_ble_connect(uint8_t dev_idx);
void svc_ble_disconnect(void);
uint8_t svc_ble_get_devices(ble_dev_t *out, uint8_t max_count);

/* Smart-Air */
bool svc_air_set_mode(bool on);
bool svc_air_set_relay(uint8_t idx, bool on);
bool svc_air_set_all_relays(bool on);
bool svc_air_request_sync(void);
bool svc_air_send_ota_cmd(uint8_t ver_idx, const char *ver_str);
void svc_air_get_state(air_state_t *out);
void svc_air_get_ota_info(air_ota_info_t *out);
bool svc_air_request_ota_list(void);
void svc_air_ack_ota_result(void);

/* IR Devices & Learning */
uint8_t svc_ir_get_dev_count(void);
const ir_dev_t *svc_ir_get_dev(uint8_t dev_idx);
uint8_t svc_ir_count_learned(uint8_t dev_idx);
bool svc_ir_is_key_used(uint8_t dev_idx, key_id_t key, int ignore_slot_idx, char *out_label, uint8_t out_len);

bool svc_ir_send_slot(uint8_t dev_idx, uint8_t slot_idx);
bool svc_ir_send_by_key(uint8_t dev_idx, key_id_t key, char *out_label, uint8_t out_len);
bool svc_ir_start_capture(uint8_t dev_idx, uint8_t slot_idx);
void svc_ir_cancel_capture(void);

int svc_ir_add_slot(uint8_t dev_idx, const char *label);
bool svc_ir_rename_slot(uint8_t dev_idx, uint8_t slot_idx, const char *label);
bool svc_ir_bind_key(uint8_t dev_idx, uint8_t slot_idx, key_id_t key);
bool svc_ir_delete_slot(uint8_t dev_idx, uint8_t slot_idx);
bool svc_ir_clear_device(uint8_t dev_idx);

void svc_ir_get_ac_state(ac_state_t *out);
void svc_ir_set_ac_state(const ac_state_t *st);
bool svc_ir_send_ac_state(const ac_state_t *st);
void svc_ir_cycle_ac_proto(int8_t delta);

/* Settings persistence (deferred write to protect Flash) */
void svc_settings_load(app_settings_t *out);
void svc_settings_save_deferred(const app_settings_t *st);

/* Alarm history persistence (most-recent-first, max MAX_ALARM_HISTORY) */
void svc_alarm_hist_load(alarm_hist_t *out);
void svc_alarm_hist_add(uint8_t hour, uint8_t min, uint8_t sec);
void svc_alarm_hist_delete(uint8_t idx);
