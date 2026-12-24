#include "sdkconfig.h"

#if CONFIG_REMOTE_ENABLE_BLE_REAL

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"

#include "board_config.h"
#include "app_types.h"
#include "app_events.h"
#include "app_services.h"
#include "services/ble_service.h"

#define TAG                     "BLE_SVC"
#define BLE_TARGET_NAME         "Smart-Air-S3"
#define BLE_SCAN_DURATION_MS    6000
#define BLE_RESCAN_DELAY_US     (3000 * 1000)
#define BLE_RSSI_POLL_US        (5000 * 1000)
#define BLE_INFLIGHT_TIMEOUT_US (600 * 1000)

/* Opcodes matching aiot-edge ble_remote.c */
#define CMD_SET_RELAY           0x01
#define CMD_SET_ALL_RELAYS      0x02
#define CMD_REQUEST_SYNC        0x03
#define CMD_SET_DEVICE_MODE     0x04
#define CMD_OTA_REFRESH         0x05
#define CMD_OTA_START           0x06
#define CMD_OTA_ACK_RESULT      0x07

#define BLE_OTA_REBOOT_TIMEOUT_US (60LL * 1000 * 1000)

typedef struct __attribute__((packed)) {
    uint8_t relay_mask;
    uint8_t flags;
    uint8_t ota_idx;
    uint8_t seq;
} ble_state_pkt_t;

typedef struct __attribute__((packed)) {
    int16_t temp_x10;
    uint16_t hum_x10;
    uint16_t co_x10;
    uint16_t no2_x100;
    uint8_t valid_mask;
    uint8_t reserved[3];
    uint32_t unix_ts;
} ble_telemetry_pkt_t;

#define BLE_TELEMETRY_V1_LEN    12

typedef struct __attribute__((packed)) {
    char cur_ver[OTA_VER_STR_LEN];
    uint8_t status;
    uint8_t progress;
    uint8_t err_code;
    uint8_t count;
    char versions[MAX_OTA_VERSIONS][OTA_VER_STR_LEN];
} ble_ota_pkt_t; /* 88 bytes */

/* Service UUID: a7e10100-4c2b-4f8a-9b3e-1234567890ab (little-endian) */
static const ble_uuid128_t s_svc_uuid = BLE_UUID128_INIT(
    0xab, 0x90, 0x78, 0x56, 0x34, 0x12, 0x3e, 0x9b,
    0x8a, 0x4f, 0x2b, 0x4c, 0x00, 0x01, 0xe1, 0xa7
);

static const ble_uuid128_t s_cmd_chr_uuid = BLE_UUID128_INIT(
    0xab, 0x90, 0x78, 0x56, 0x34, 0x12, 0x3e, 0x9b,
    0x8a, 0x4f, 0x2b, 0x4c, 0x01, 0x01, 0xe1, 0xa7
);

static const ble_uuid128_t s_state_chr_uuid = BLE_UUID128_INIT(
    0xab, 0x90, 0x78, 0x56, 0x34, 0x12, 0x3e, 0x9b,
    0x8a, 0x4f, 0x2b, 0x4c, 0x02, 0x01, 0xe1, 0xa7
);

static const ble_uuid128_t s_tel_chr_uuid = BLE_UUID128_INIT(
    0xab, 0x90, 0x78, 0x56, 0x34, 0x12, 0x3e, 0x9b,
    0x8a, 0x4f, 0x2b, 0x4c, 0x03, 0x01, 0xe1, 0xa7
);

static const ble_uuid128_t s_ota_chr_uuid = BLE_UUID128_INIT(
    0xab, 0x90, 0x78, 0x56, 0x34, 0x12, 0x3e, 0x9b,
    0x8a, 0x4f, 0x2b, 0x4c, 0x04, 0x01, 0xe1, 0xa7
);

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static uint8_t s_own_addr_type = BLE_OWN_ADDR_PUBLIC;
static uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_svc_start = 0;
static uint16_t s_svc_end = 0;
static uint16_t s_cmd_val_handle = 0;
static uint16_t s_state_val_handle = 0;
static uint16_t s_tel_val_handle = 0;
static uint16_t s_ota_val_handle = 0;
static uint16_t s_state_cccd_handle = 0;
static uint16_t s_tel_cccd_handle = 0;
static uint16_t s_ota_cccd_handle = 0;

static volatile bool s_host_synced = false;
static volatile bool s_ready = false;
static volatile bool s_connecting = false;
static volatile bool s_scanning = false;
static volatile bool s_user_disconnected = false;
static volatile bool s_auto_connect_on_find = true;

static ble_addr_t s_target_addr;
static bool s_target_found = false;
static int8_t s_rssi_pct = 0;
static uint8_t s_inflight_cmds = 0;
static int64_t s_inflight_deadline_us = 0;

static ble_dev_t s_ble_devs[MAX_BLE_DEVICES] = {
    { .name = "Smart-Air-S3", .connected = false, .rssi_pct = 0, .supported = true },
    { .name = "Smart-Hub-P4", .connected = false, .rssi_pct = 0, .supported = false },
};
static uint8_t s_ble_count = 2;

static air_state_t s_air = {
    .mode_on = true,
    .relay = { false, false, false },
    .temp_c = 0.0f,
    .hum_pct = 0.0f,
    .co_ppm = 0,
    .gas_ppm = 0,
    .active_ota_idx = 0,
};

static air_ota_info_t s_ota = {
    .cur_ver = "---",
    .target_ver = "",
    .status = OTA_ST_IDLE,
    .progress = 0,
    .err_code = OTA_ERR_NONE,
    .count = 0,
};
static bool s_ota_awaiting_reboot = false;

static esp_timer_handle_t s_rescan_timer = NULL;
static esp_timer_handle_t s_rssi_timer = NULL;
static esp_timer_handle_t s_ota_reboot_timer = NULL;

static void start_scan_internal(bool auto_connect);
static int connect_to_target_addr(void);

static void ota_reboot_timer_cb(void *arg)
{
    (void)arg;
    bool timed_out = false;
    portENTER_CRITICAL(&s_lock);
    if (s_ota_awaiting_reboot) {
        s_ota_awaiting_reboot = false;
        s_ota.status = OTA_ST_FAILED;
        s_ota.progress = 0;
        s_ota.err_code = OTA_ERR_TIMEOUT;
        timed_out = true;
    }
    portEXIT_CRITICAL(&s_lock);

    if (timed_out) {
        ESP_LOGW(TAG, "OTA reboot verification timed out (60s)");
        app_event_t evt = {
            .type = EVT_AIR_OTA_UPDATE,
            .data.ota = {
                .status = OTA_ST_FAILED,
                .progress = 0,
                .err_code = OTA_ERR_TIMEOUT,
            },
        };
        app_post_event(&evt);
    }
}

static void rssi_timer_cb(void *arg)
{
    (void)arg;
    uint16_t conn = s_conn_handle;
    if (!s_ready || conn == BLE_HS_CONN_HANDLE_NONE) {
        return;
    }
    uint8_t inflight = 0;
    portENTER_CRITICAL(&s_lock);
    inflight = s_inflight_cmds;
    portEXIT_CRITICAL(&s_lock);
    if (inflight > 0) {
        return;
    }
    int8_t rssi = 0;
    if (ble_gap_conn_rssi(conn, &rssi) == 0) {
        int8_t pct = (rssi >= -45) ? 100 : ((rssi <= -95) ? 5 : (int8_t)(((int)rssi + 95) * 95 / 50 + 5));
        s_rssi_pct = pct;
        s_ble_devs[0].rssi_pct = pct;
    }
}

static int8_t rssi_dbm_to_pct(int8_t dbm)
{
    if (dbm >= -45) return 100;
    if (dbm <= -95) return 5;
    return (int8_t)(((int)dbm + 95) * 95 / 50 + 5);
}

static void reset_handles(void)
{
    if (s_rssi_timer != NULL) {
        esp_timer_stop(s_rssi_timer);
    }
    s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    s_svc_start = 0;
    s_svc_end = 0;
    s_cmd_val_handle = 0;
    s_state_val_handle = 0;
    s_tel_val_handle = 0;
    s_ota_val_handle = 0;
    s_state_cccd_handle = 0;
    s_tel_cccd_handle = 0;
    s_ota_cccd_handle = 0;
    s_ready = false;
    s_connecting = false;
    s_ble_devs[0].connected = false;
    portENTER_CRITICAL(&s_lock);
    s_inflight_cmds = 0;
    s_inflight_deadline_us = 0;
    portEXIT_CRITICAL(&s_lock);
}

static void schedule_rescan(void)
{
    if (s_rescan_timer == NULL || s_user_disconnected) {
        return;
    }
    esp_timer_stop(s_rescan_timer);
    esp_timer_start_once(s_rescan_timer, BLE_RESCAN_DELAY_US);
}

static void rescan_timer_cb(void *arg)
{
    (void)arg;
    if (!s_host_synced || s_conn_handle != BLE_HS_CONN_HANDLE_NONE ||
        s_connecting || s_user_disconnected) {
        return;
    }
    start_scan_internal(true);
}

static void apply_state_pkt(const ble_state_pkt_t *pkt)
{
    bool r0 = ((pkt->relay_mask & 0x01U) != 0);
    bool r1 = ((pkt->relay_mask & 0x02U) != 0);
    bool r2 = ((pkt->relay_mask & 0x04U) != 0);
    bool mode_on = ((pkt->flags & 0x01U) != 0);
    int64_t now_us = esp_timer_get_time();
    bool apply = true;

    portENTER_CRITICAL(&s_lock);
    if (s_inflight_cmds > 0) {
        s_inflight_cmds--;
        if (s_inflight_cmds > 0 && now_us < s_inflight_deadline_us) {
            /* Newer local command still in flight; wait for its STATE_SYNC to avoid flicker */
            apply = false;
        } else {
            s_inflight_cmds = 0;
        }
    }
    if (apply) {
        s_air.mode_on = mode_on;
        s_air.relay[0] = r0;
        s_air.relay[1] = r1;
        s_air.relay[2] = r2;
    }
    portEXIT_CRITICAL(&s_lock);

    ESP_LOGI(TAG, "STATE_SYNC: R1=%d R2=%d R3=%d mode=%d seq=%u",
             r0, r1, r2, mode_on ? 1 : 0, (unsigned)pkt->seq);

    if (apply) {
        app_event_t evt = { .type = EVT_AIR_TELEMETRY };
        app_post_event(&evt);
    }
}

static void apply_telemetry_pkt(const ble_telemetry_pkt_t *pkt)
{
    portENTER_CRITICAL(&s_lock);
    if ((pkt->valid_mask & 0x01U) && pkt->temp_x10 != INT16_MIN && pkt->hum_x10 != 0xFFFF) {
        s_air.temp_c = (float)pkt->temp_x10 / 10.0f;
        s_air.hum_pct = (float)pkt->hum_x10 / 10.0f;
    }
    if ((pkt->valid_mask & 0x02U) && pkt->co_x10 != 0xFFFF) {
        s_air.co_ppm = (uint16_t)(pkt->co_x10 / 10U);
    }
    if ((pkt->valid_mask & 0x04U) && pkt->no2_x100 != 0xFFFF) {
        s_air.gas_ppm = (uint16_t)(pkt->no2_x100 / 100U);
    }
    portEXIT_CRITICAL(&s_lock);

    if ((pkt->valid_mask & 0x08U) && pkt->unix_ts >= 1700000000U) {
        svc_clock_set_unix_utc(pkt->unix_ts);
    }

    ESP_LOGI(TAG, "TELEMETRY: T=%.1fC H=%.1f%% CO=%u NO2=%u (valid=0x%02X)",
             s_air.temp_c, s_air.hum_pct, (unsigned)s_air.co_ppm,
             (unsigned)s_air.gas_ppm, (unsigned)pkt->valid_mask);

    app_event_t evt = { .type = EVT_AIR_TELEMETRY };
    app_post_event(&evt);
}

static void apply_ota_pkt(const ble_ota_pkt_t *pkt)
{
    uint8_t cnt = (pkt->count <= MAX_OTA_VERSIONS) ? pkt->count : MAX_OTA_VERSIONS;
    ota_status_t st = (pkt->status <= OTA_ST_FAILED) ? (ota_status_t)pkt->status : OTA_ST_IDLE;
    ota_err_t err = (pkt->err_code <= OTA_ERR_TIMEOUT) ? (ota_err_t)pkt->err_code : OTA_ERR_NONE;

    portENTER_CRITICAL(&s_lock);
    strlcpy(s_ota.cur_ver, pkt->cur_ver, sizeof(s_ota.cur_ver));
    if (s_ota.cur_ver[0] == '\0') {
        strlcpy(s_ota.cur_ver, "---", sizeof(s_ota.cur_ver));
    }
    s_ota.count = cnt;
    memset(s_ota.versions, 0, sizeof(s_ota.versions));
    for (uint8_t i = 0; i < cnt; i++) {
        strlcpy(s_ota.versions[i], pkt->versions[i], sizeof(s_ota.versions[i]));
    }
    s_ota.status = st;
    s_ota.progress = (pkt->progress <= 100) ? pkt->progress : 100;
    s_ota.err_code = err;

    if (st == OTA_ST_REBOOTING) {
        s_ota_awaiting_reboot = true;
    } else if (st == OTA_ST_SUCCESS || st == OTA_ST_FAILED || st == OTA_ST_IDLE) {
        s_ota_awaiting_reboot = false;
    }
    portEXIT_CRITICAL(&s_lock);

    if (st == OTA_ST_REBOOTING && s_ota_reboot_timer != NULL) {
        esp_timer_stop(s_ota_reboot_timer);
        esp_timer_start_once(s_ota_reboot_timer, BLE_OTA_REBOOT_TIMEOUT_US);
    } else if ((st == OTA_ST_SUCCESS || st == OTA_ST_FAILED || st == OTA_ST_IDLE) &&
               s_ota_reboot_timer != NULL) {
        esp_timer_stop(s_ota_reboot_timer);
    }

    ESP_LOGI(TAG, "OTA_INFO: cur=%s status=%u pct=%u err=%u count=%u",
             s_ota.cur_ver, (unsigned)st, (unsigned)pkt->progress,
             (unsigned)err, (unsigned)cnt);

    app_event_t evt = {
        .type = EVT_AIR_OTA_UPDATE,
        .data.ota = {
            .status = (uint8_t)st,
            .progress = (pkt->progress <= 100) ? pkt->progress : 100,
            .err_code = (uint8_t)err,
        },
    };
    app_post_event(&evt);
}

static int on_read_cb(uint16_t conn_handle,
                      const struct ble_gatt_error *error,
                      struct ble_gatt_attr *attr,
                      void *arg)
{
    (void)arg;

    if (error->status != 0 || attr == NULL || attr->om == NULL) {
        return 0;
    }

    uint16_t len = OS_MBUF_PKTLEN(attr->om);
    if (attr->handle == s_state_val_handle && len == sizeof(ble_state_pkt_t)) {
        ble_state_pkt_t pkt;
        uint16_t copied = 0;
        if (ble_hs_mbuf_to_flat(attr->om, &pkt, sizeof(pkt), &copied) == 0 && copied == sizeof(pkt)) {
            apply_state_pkt(&pkt);
        }
        /* Chain TELEMETRY read sequentially to avoid overlapping GATT procedures */
        if (s_tel_val_handle != 0) {
            ble_gattc_read(conn_handle, s_tel_val_handle, on_read_cb, NULL);
        } else if (s_ota_val_handle != 0) {
            ble_gattc_read(conn_handle, s_ota_val_handle, on_read_cb, NULL);
        }
    } else if (attr->handle == s_tel_val_handle &&
               (len == BLE_TELEMETRY_V1_LEN || len == sizeof(ble_telemetry_pkt_t))) {
        ble_telemetry_pkt_t pkt;
        memset(&pkt, 0, sizeof(pkt));
        uint16_t copied = 0;
        if (ble_hs_mbuf_to_flat(attr->om, &pkt, len, &copied) == 0 && copied == len) {
            apply_telemetry_pkt(&pkt);
        }
        /* Chain OTA_INFO read */
        if (s_ota_val_handle != 0) {
            ble_gattc_read(conn_handle, s_ota_val_handle, on_read_cb, NULL);
        }
    } else if (attr->handle == s_ota_val_handle && len == sizeof(ble_ota_pkt_t)) {
        ble_ota_pkt_t pkt;
        uint16_t copied = 0;
        if (ble_hs_mbuf_to_flat(attr->om, &pkt, sizeof(pkt), &copied) == 0 && copied == sizeof(pkt)) {
            apply_ota_pkt(&pkt);
        }
    }
    return 0;
}

static void finish_ble_ready(uint16_t conn_handle)
{
    s_ready = true;
    s_ble_devs[0].connected = true;
    if (s_rssi_timer != NULL) {
        esp_timer_stop(s_rssi_timer);
        esp_timer_start_periodic(s_rssi_timer, BLE_RSSI_POLL_US);
    }
    ESP_LOGI(TAG, "Smart-Air-S3 ready (subscribed STATE + TELEMETRY%s)",
             (s_ota_cccd_handle != 0) ? " + OTA_INFO" : "");

    app_event_t evt = {
        .type = EVT_BLE_STATE,
        .data.ble = {
            .connected = true,
            .rssi_pct = s_rssi_pct,
            .dev_idx = 0,
        },
    };
    app_post_event(&evt);

    /* Read initial STATE_SYNC (chains TELEMETRY -> OTA_INFO sequentially) */
    if (s_state_val_handle != 0) {
        ble_gattc_read(conn_handle, s_state_val_handle, on_read_cb, NULL);
    } else if (s_tel_val_handle != 0) {
        ble_gattc_read(conn_handle, s_tel_val_handle, on_read_cb, NULL);
    } else if (s_ota_val_handle != 0) {
        ble_gattc_read(conn_handle, s_ota_val_handle, on_read_cb, NULL);
    }
}

static int on_ota_cccd_write_cb(uint16_t conn_handle,
                                const struct ble_gatt_error *error,
                                struct ble_gatt_attr *attr,
                                void *arg)
{
    (void)attr;
    (void)arg;
    if (error->status != 0) {
        ESP_LOGW(TAG, "OTA_INFO CCCD write failed (status=%d)", error->status);
    }
    finish_ble_ready(conn_handle);
    return 0;
}

static int on_tel_cccd_write_cb(uint16_t conn_handle,
                                const struct ble_gatt_error *error,
                                struct ble_gatt_attr *attr,
                                void *arg)
{
    (void)attr;
    (void)arg;

    if (error->status != 0) {
        ESP_LOGW(TAG, "TELEMETRY CCCD write failed (status=%d)", error->status);
    }

    if (s_ota_cccd_handle != 0) {
        uint8_t cccd[2] = {0x01, 0x00};
        int rc = ble_gattc_write_flat(conn_handle, s_ota_cccd_handle,
                                      cccd, sizeof(cccd), on_ota_cccd_write_cb, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "OTA_INFO CCCD write start failed (rc=%d)", rc);
            finish_ble_ready(conn_handle);
        }
    } else {
        finish_ble_ready(conn_handle);
    }
    return 0;
}

static int on_state_cccd_write_cb(uint16_t conn_handle,
                                  const struct ble_gatt_error *error,
                                  struct ble_gatt_attr *attr,
                                  void *arg)
{
    (void)attr;
    (void)arg;

    if (error->status != 0) {
        ESP_LOGW(TAG, "STATE_SYNC CCCD write failed (status=%d)", error->status);
        ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        return 0;
    }

    if (s_tel_cccd_handle != 0) {
        uint8_t cccd[2] = {0x01, 0x00};
        int rc = ble_gattc_write_flat(conn_handle, s_tel_cccd_handle,
                                      cccd, sizeof(cccd), on_tel_cccd_write_cb, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "TELEMETRY CCCD write start failed (rc=%d)", rc);
            on_tel_cccd_write_cb(conn_handle, error, NULL, NULL);
        }
    } else {
        on_tel_cccd_write_cb(conn_handle, error, NULL, NULL);
    }
    return 0;
}

static int on_dsc_disc_cb(uint16_t conn_handle,
                          const struct ble_gatt_error *error,
                          uint16_t chr_val_handle,
                          const struct ble_gatt_dsc *dsc,
                          void *arg)
{
    (void)chr_val_handle;
    (void)arg;

    if (error->status == 0 && dsc != NULL) {
        if (ble_uuid_u16(&dsc->uuid.u) == BLE_GATT_DSC_CLT_CFG_UUID16) {
            if (s_state_cccd_handle == 0 && dsc->handle > s_state_val_handle &&
                (s_tel_val_handle == 0 || dsc->handle < s_tel_val_handle)) {
                s_state_cccd_handle = dsc->handle;
                ESP_LOGI(TAG, "Found STATE_SYNC CCCD=0x%04X", s_state_cccd_handle);
            } else if (s_tel_cccd_handle == 0 && s_tel_val_handle != 0 &&
                       dsc->handle > s_tel_val_handle &&
                       (s_ota_val_handle == 0 || dsc->handle < s_ota_val_handle)) {
                s_tel_cccd_handle = dsc->handle;
                ESP_LOGI(TAG, "Found TELEMETRY CCCD=0x%04X", s_tel_cccd_handle);
            } else if (s_ota_cccd_handle == 0 && s_ota_val_handle != 0 &&
                       dsc->handle > s_ota_val_handle) {
                s_ota_cccd_handle = dsc->handle;
                ESP_LOGI(TAG, "Found OTA_INFO CCCD=0x%04X", s_ota_cccd_handle);
            }
        }
        return 0;
    }

    if (error->status == BLE_HS_EDONE) {
        if (s_state_cccd_handle == 0) {
            ESP_LOGW(TAG, "STATE_SYNC CCCD not found, disconnecting");
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        uint8_t cccd[2] = {0x01, 0x00};
        int rc = ble_gattc_write_flat(conn_handle, s_state_cccd_handle,
                                      cccd, sizeof(cccd), on_state_cccd_write_cb, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "STATE_SYNC CCCD write start failed (rc=%d)", rc);
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
        return 0;
    }

    ESP_LOGW(TAG, "Descriptor discovery error (status=%d)", error->status);
    ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    return 0;
}

static int on_chr_disc_cb(uint16_t conn_handle,
                          const struct ble_gatt_error *error,
                          const struct ble_gatt_chr *chr,
                          void *arg)
{
    (void)arg;

    if (error->status == 0 && chr != NULL) {
        if (ble_uuid_cmp(&chr->uuid.u, &s_cmd_chr_uuid.u) == 0) {
            s_cmd_val_handle = chr->val_handle;
            ESP_LOGI(TAG, "Found CTRL_CMD=0x%04X", s_cmd_val_handle);
        } else if (ble_uuid_cmp(&chr->uuid.u, &s_state_chr_uuid.u) == 0) {
            s_state_val_handle = chr->val_handle;
            ESP_LOGI(TAG, "Found STATE_SYNC=0x%04X", s_state_val_handle);
        } else if (ble_uuid_cmp(&chr->uuid.u, &s_tel_chr_uuid.u) == 0) {
            s_tel_val_handle = chr->val_handle;
            ESP_LOGI(TAG, "Found TELEMETRY=0x%04X", s_tel_val_handle);
        } else if (ble_uuid_cmp(&chr->uuid.u, &s_ota_chr_uuid.u) == 0) {
            s_ota_val_handle = chr->val_handle;
            ESP_LOGI(TAG, "Found OTA_INFO=0x%04X", s_ota_val_handle);
        }
        return 0;
    }

    if (error->status == BLE_HS_EDONE) {
        if (s_cmd_val_handle == 0 || s_state_val_handle == 0) {
            ESP_LOGW(TAG, "Required Smart-Air characteristics missing, disconnecting");
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        int rc = ble_gattc_disc_all_dscs(conn_handle, s_state_val_handle,
                                         s_svc_end, on_dsc_disc_cb, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "disc_all_dscs failed (rc=%d)", rc);
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
        return 0;
    }

    ESP_LOGW(TAG, "Characteristic discovery error (status=%d)", error->status);
    ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    return 0;
}

static int on_svc_disc_cb(uint16_t conn_handle,
                          const struct ble_gatt_error *error,
                          const struct ble_gatt_svc *service,
                          void *arg)
{
    (void)arg;

    if (error->status == 0 && service != NULL) {
        s_svc_start = service->start_handle;
        s_svc_end = service->end_handle;
        ESP_LOGI(TAG, "Found Smart-Air service [0x%04X..0x%04X]", s_svc_start, s_svc_end);
        return 0;
    }

    if (error->status == BLE_HS_EDONE) {
        if (s_svc_start == 0) {
            ESP_LOGW(TAG, "Smart-Air service not found, disconnecting");
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        int rc = ble_gattc_disc_all_chrs(conn_handle, s_svc_start, s_svc_end,
                                         on_chr_disc_cb, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "disc_all_chrs failed (rc=%d)", rc);
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
        return 0;
    }

    ESP_LOGW(TAG, "Service discovery error (status=%d)", error->status);
    ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    return 0;
}

static int on_mtu_cb(uint16_t conn_handle,
                     const struct ble_gatt_error *error,
                     uint16_t mtu,
                     void *arg)
{
    (void)arg;
    if (error->status == 0) {
        ESP_LOGI(TAG, "ATT MTU negotiated: %u bytes", (unsigned)mtu);
    } else {
        ESP_LOGW(TAG, "ATT MTU exchange status=%d (continuing)", error->status);
    }
    int rc = ble_gattc_disc_svc_by_uuid(conn_handle, &s_svc_uuid.u,
                                        on_svc_disc_cb, NULL);
    if (rc != 0) {
        ESP_LOGW(TAG, "disc_svc_by_uuid failed (rc=%d)", rc);
        ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
    return 0;
}

static bool adv_matches_smart_air(const struct ble_gap_disc_desc *disc)
{
    struct ble_hs_adv_fields fields;
    if (ble_hs_adv_parse_fields(&fields, disc->data, disc->length_data) != 0) {
        return false;
    }
    for (int i = 0; i < fields.num_uuids128; i++) {
        if (ble_uuid_cmp(&fields.uuids128[i].u, &s_svc_uuid.u) == 0) {
            return true;
        }
    }
    if (fields.name != NULL && fields.name_len == strlen(BLE_TARGET_NAME)) {
        if (memcmp(fields.name, BLE_TARGET_NAME, fields.name_len) == 0) {
            return true;
        }
    }
    return false;
}

static int gap_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    switch (event->type) {
    case BLE_GAP_EVENT_DISC:
        if (!adv_matches_smart_air(&event->disc)) {
            return 0;
        }
        s_target_addr = event->disc.addr;
        s_target_found = true;
        s_rssi_pct = rssi_dbm_to_pct(event->disc.rssi);
        s_ble_devs[0].rssi_pct = s_rssi_pct;
        ESP_LOGI(TAG, "Found '%s' (RSSI=%d dBm -> %d%%)",
                 BLE_TARGET_NAME, (int)event->disc.rssi, (int)s_rssi_pct);

        if (s_auto_connect_on_find && !s_connecting && s_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
            ble_gap_disc_cancel();
            s_scanning = false;
            connect_to_target_addr();
        }
        return 0;

    case BLE_GAP_EVENT_DISC_COMPLETE:
        s_scanning = false;
        {
            app_event_t evt = {
                .type = EVT_BLE_SCAN_DONE,
                .data.ble_scan.count = s_ble_count,
            };
            app_post_event(&evt);
        }
        if (!s_connecting && s_conn_handle == BLE_HS_CONN_HANDLE_NONE && !s_user_disconnected) {
            schedule_rescan();
        }
        return 0;

    case BLE_GAP_EVENT_CONNECT:
        s_connecting = false;
        if (event->connect.status == 0) {
            reset_handles();
            s_conn_handle = event->connect.conn_handle;
            ESP_LOGI(TAG, "Connected (handle=%u), negotiating MTU & discovering GATT...", s_conn_handle);
            int rc = ble_gattc_exchange_mtu(s_conn_handle, on_mtu_cb, NULL);
            if (rc != 0) {
                ESP_LOGW(TAG, "exchange_mtu failed (rc=%d), discovering GATT directly", rc);
                rc = ble_gattc_disc_svc_by_uuid(s_conn_handle, &s_svc_uuid.u,
                                                on_svc_disc_cb, NULL);
                if (rc != 0) {
                    ble_gap_terminate(s_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
                }
            }
        } else {
            ESP_LOGW(TAG, "Connect failed (status=%d)", event->connect.status);
            reset_handles();
            app_event_t evt = {
                .type = EVT_BLE_STATE,
                .data.ble = { .connected = false, .rssi_pct = 0, .dev_idx = -1 },
            };
            app_post_event(&evt);
            schedule_rescan();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "Disconnected (reason=%d)", event->disconnect.reason);
        reset_handles();
        portENTER_CRITICAL(&s_lock);
        if (!s_ota_awaiting_reboot && s_ota.status != OTA_ST_IDLE) {
            s_ota.status = OTA_ST_IDLE;
            s_ota.progress = 0;
        }
        portEXIT_CRITICAL(&s_lock);
        {
            app_event_t evt = {
                .type = EVT_BLE_STATE,
                .data.ble = { .connected = false, .rssi_pct = 0, .dev_idx = -1 },
            };
            app_post_event(&evt);
        }
        schedule_rescan();
        return 0;

    case BLE_GAP_EVENT_NOTIFY_RX:
        if (event->notify_rx.om == NULL) {
            return 0;
        }
        if (event->notify_rx.attr_handle == s_state_val_handle &&
            OS_MBUF_PKTLEN(event->notify_rx.om) == sizeof(ble_state_pkt_t)) {
            ble_state_pkt_t pkt;
            uint16_t copied = 0;
            if (ble_hs_mbuf_to_flat(event->notify_rx.om, &pkt, sizeof(pkt), &copied) == 0 &&
                copied == sizeof(pkt)) {
                apply_state_pkt(&pkt);
            }
        } else if (event->notify_rx.attr_handle == s_tel_val_handle &&
                   (OS_MBUF_PKTLEN(event->notify_rx.om) == BLE_TELEMETRY_V1_LEN ||
                    OS_MBUF_PKTLEN(event->notify_rx.om) == sizeof(ble_telemetry_pkt_t))) {
            uint16_t pkt_len = OS_MBUF_PKTLEN(event->notify_rx.om);
            ble_telemetry_pkt_t pkt;
            memset(&pkt, 0, sizeof(pkt));
            uint16_t copied = 0;
            if (ble_hs_mbuf_to_flat(event->notify_rx.om, &pkt, pkt_len, &copied) == 0 &&
                copied == pkt_len) {
                apply_telemetry_pkt(&pkt);
            }
        } else if (event->notify_rx.attr_handle == s_ota_val_handle &&
                   OS_MBUF_PKTLEN(event->notify_rx.om) == sizeof(ble_ota_pkt_t)) {
            ble_ota_pkt_t pkt;
            uint16_t copied = 0;
            if (ble_hs_mbuf_to_flat(event->notify_rx.om, &pkt, sizeof(pkt), &copied) == 0 &&
                copied == sizeof(pkt)) {
                apply_ota_pkt(&pkt);
            }
        }
        return 0;

    default:
        return 0;
    }
}

static int connect_to_target_addr(void)
{
    if (!s_host_synced || !s_target_found || s_connecting ||
        s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        return -1;
    }
    s_connecting = true;

    struct ble_gap_conn_params conn_params = {
        .scan_itvl = 16,
        .scan_window = 16,
        .itvl_min = 12,               /* 15 ms */
        .itvl_max = 16,               /* 20 ms */
        .latency = 4,                 /* Skip idle intervals for S3 Wi-Fi coex; 0-latency on active TX/RX */
        .supervision_timeout = 600,   /* 6 s */
        .min_ce_len = 0,
        .max_ce_len = 0,
    };

    int rc = ble_gap_connect(s_own_addr_type, &s_target_addr,
                             8000, &conn_params, gap_event_cb, NULL);
    if (rc != 0) {
        ESP_LOGW(TAG, "ble_gap_connect failed (rc=%d)", rc);
        s_connecting = false;
        schedule_rescan();
    }
    return rc;
}

static void start_scan_internal(bool auto_connect)
{
    if (!s_host_synced || s_conn_handle != BLE_HS_CONN_HANDLE_NONE || s_connecting) {
        return;
    }
    s_auto_connect_on_find = auto_connect;
    if (ble_gap_disc_active()) {
        return;
    }

    struct ble_gap_disc_params params;
    memset(&params, 0, sizeof(params));
    params.filter_duplicates = 1;
    params.passive = 0; /* Active scan for Scan Response name */

    int rc = ble_gap_disc(s_own_addr_type, BLE_SCAN_DURATION_MS,
                          &params, gap_event_cb, NULL);
    if (rc == 0) {
        s_scanning = true;
        ESP_LOGI(TAG, "Scanning for '%s'...", BLE_TARGET_NAME);
    } else if (rc != BLE_HS_EALREADY) {
        ESP_LOGW(TAG, "ble_gap_disc failed (rc=%d)", rc);
    }
}

static void on_ble_reset(int reason)
{
    ESP_LOGW(TAG, "NimBLE host reset (reason=%d)", reason);
    s_host_synced = false;
    reset_handles();
}

static void on_ble_sync(void)
{
    if (ble_hs_util_ensure_addr(0) != 0) {
        ESP_LOGE(TAG, "ble_hs_util_ensure_addr failed");
        return;
    }
    if (ble_hs_id_infer_auto(0, &s_own_addr_type) != 0) {
        ESP_LOGE(TAG, "ble_hs_id_infer_auto failed");
        return;
    }
    s_host_synced = true;
    s_user_disconnected = false;
    start_scan_internal(true);
}

static void nimble_host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static bool send_ctrl_cmd(uint8_t opcode, uint8_t arg)
{
    if (!s_ready || s_conn_handle == BLE_HS_CONN_HANDLE_NONE || s_cmd_val_handle == 0) {
        ESP_LOGW(TAG, "Cannot send cmd 0x%02X: BLE not connected", opcode);
        return false;
    }
    uint8_t payload[2] = { opcode, arg };
    int rc = ble_gattc_write_no_rsp_flat(s_conn_handle, s_cmd_val_handle,
                                         payload, sizeof(payload));
    if (rc != 0) {
        ESP_LOGW(TAG, "CTRL_CMD write failed (rc=%d)", rc);
        return false;
    }
    return true;
}

/* ================= Public Service Implementation (app_services.h) ================= */
void ble_service_init(void)
{
    const esp_timer_create_args_t timer_args = {
        .callback = rescan_timer_cb,
        .name = "ble_svc_rescan",
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_rescan_timer));

    const esp_timer_create_args_t rssi_args = {
        .callback = rssi_timer_cb,
        .name = "ble_svc_rssi",
    };
    ESP_ERROR_CHECK(esp_timer_create(&rssi_args, &s_rssi_timer));

    const esp_timer_create_args_t ota_to_args = {
        .callback = ota_reboot_timer_cb,
        .name = "ble_ota_reboot",
    };
    ESP_ERROR_CHECK(esp_timer_create(&ota_to_args, &s_ota_reboot_timer));

    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.reset_cb = on_ble_reset;
    ble_hs_cfg.sync_cb = on_ble_sync;

    nimble_port_freertos_init(nimble_host_task);
    ESP_LOGI(TAG, "Real NimBLE Central service initialized");
}

bool svc_ble_is_connected(void)
{
    return s_ready && (s_conn_handle != BLE_HS_CONN_HANDLE_NONE);
}

int8_t svc_ble_get_rssi_pct(void)
{
    if (!svc_ble_is_connected()) {
        return 0;
    }
    return s_rssi_pct;
}

void svc_ble_start_scan(void)
{
    s_user_disconnected = false;
    s_target_found = false;
    s_ble_devs[0].rssi_pct = 0;
    if (s_rescan_timer != NULL) {
        esp_timer_stop(s_rescan_timer);
    }
    if (ble_gap_disc_active()) {
        ble_gap_disc_cancel();
    }
    start_scan_internal(false);
}

bool svc_ble_is_scanning(void)
{
    return s_scanning;
}

bool svc_ble_connect(uint8_t dev_idx)
{
    if (dev_idx >= s_ble_count || !s_ble_devs[dev_idx].supported) {
        return false;
    }
    s_user_disconnected = false;
    if (svc_ble_is_connected()) {
        return true;
    }
    if (s_target_found) {
        if (ble_gap_disc_active()) {
            ble_gap_disc_cancel();
            s_scanning = false;
        }
        return (connect_to_target_addr() == 0);
    }
    /* Not seen yet -> scan and auto-connect as soon as found */
    start_scan_internal(true);
    return true;
}

void svc_ble_disconnect(void)
{
    s_user_disconnected = true;
    if (s_rescan_timer != NULL) {
        esp_timer_stop(s_rescan_timer);
    }
    if (s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(s_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
}

uint8_t svc_ble_get_devices(ble_dev_t *out, uint8_t max_count)
{
    uint8_t n = (s_ble_count < max_count) ? s_ble_count : max_count;
    if (out != NULL) {
        memcpy(out, s_ble_devs, n * sizeof(ble_dev_t));
    }
    return n;
}

bool svc_air_set_mode(bool on)
{
    if (!send_ctrl_cmd(CMD_SET_DEVICE_MODE, on ? 0x01U : 0x00U)) {
        return false;
    }
    int64_t deadline = esp_timer_get_time() + BLE_INFLIGHT_TIMEOUT_US;
    portENTER_CRITICAL(&s_lock);
    s_air.mode_on = on;
    if (!on) {
        s_air.relay[0] = false;
        s_air.relay[1] = false;
        s_air.relay[2] = false;
    }
    if (s_inflight_cmds < 16) {
        s_inflight_cmds++;
    }
    s_inflight_deadline_us = deadline;
    portEXIT_CRITICAL(&s_lock);
    return true;
}

bool svc_air_set_relay(uint8_t idx, bool on)
{
    if (idx >= 3) {
        return false;
    }
    uint8_t arg = (uint8_t)((idx & 0x03U) | (on ? 0x80U : 0x00U));
    if (!send_ctrl_cmd(CMD_SET_RELAY, arg)) {
        return false;
    }
    /* Optimistic local update for instant UI & rapid double-tap accuracy;
     * reconciled authoritatively by S3 STATE_SYNC notify. */
    int64_t deadline = esp_timer_get_time() + BLE_INFLIGHT_TIMEOUT_US;
    portENTER_CRITICAL(&s_lock);
    if (on) {
        s_air.mode_on = true;
    }
    s_air.relay[idx] = on;
    if (s_inflight_cmds < 16) {
        s_inflight_cmds++;
    }
    s_inflight_deadline_us = deadline;
    portEXIT_CRITICAL(&s_lock);
    return true;
}

bool svc_air_set_all_relays(bool on)
{
    if (!send_ctrl_cmd(CMD_SET_ALL_RELAYS, on ? 0x01U : 0x00U)) {
        return false;
    }
    int64_t deadline = esp_timer_get_time() + BLE_INFLIGHT_TIMEOUT_US;
    portENTER_CRITICAL(&s_lock);
    if (on) {
        s_air.mode_on = true;
    }
    s_air.relay[0] = on;
    s_air.relay[1] = on;
    s_air.relay[2] = on;
    if (s_inflight_cmds < 16) {
        s_inflight_cmds++;
    }
    s_inflight_deadline_us = deadline;
    portEXIT_CRITICAL(&s_lock);
    return true;
}

bool svc_air_request_sync(void)
{
    return send_ctrl_cmd(CMD_REQUEST_SYNC, 0x00U);
}

bool svc_air_send_ota_cmd(uint8_t ver_idx, const char *ver_str)
{
    if (!svc_ble_is_connected() || s_ota_val_handle == 0) {
        return false;
    }
    if (!send_ctrl_cmd(CMD_OTA_START, ver_idx)) {
        return false;
    }
    portENTER_CRITICAL(&s_lock);
    s_air.active_ota_idx = ver_idx;
    if (ver_str != NULL) {
        strlcpy(s_ota.target_ver, ver_str, sizeof(s_ota.target_ver));
    }
    s_ota.status = OTA_ST_STARTING;
    s_ota.progress = 0;
    s_ota.err_code = OTA_ERR_NONE;
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "OTA start requested via BLE: %s (idx=%u)",
             ver_str ? ver_str : "?", (unsigned)ver_idx);
    return true;
}

void svc_air_get_ota_info(air_ota_info_t *out)
{
    if (out != NULL) {
        portENTER_CRITICAL(&s_lock);
        *out = s_ota;
        portEXIT_CRITICAL(&s_lock);
    }
}

bool svc_air_request_ota_list(void)
{
    if (!svc_ble_is_connected() || s_ota_val_handle == 0) {
        return false;
    }
    if (!send_ctrl_cmd(CMD_OTA_REFRESH, 0x00U)) {
        return false;
    }
    portENTER_CRITICAL(&s_lock);
    if (s_ota.status == OTA_ST_IDLE) {
        s_ota.status = OTA_ST_LOADING;
    }
    portEXIT_CRITICAL(&s_lock);
    return true;
}

void svc_air_ack_ota_result(void)
{
    portENTER_CRITICAL(&s_lock);
    if (s_ota.status == OTA_ST_SUCCESS || s_ota.status == OTA_ST_FAILED) {
        s_ota.status = OTA_ST_IDLE;
        s_ota.progress = 0;
        s_ota.err_code = OTA_ERR_NONE;
    }
    portEXIT_CRITICAL(&s_lock);
    if (svc_ble_is_connected() && s_ota_val_handle != 0) {
        send_ctrl_cmd(CMD_OTA_ACK_RESULT, 0x00U);
    }
}

void svc_air_get_state(air_state_t *out)
{
    if (out != NULL) {
        portENTER_CRITICAL(&s_lock);
        *out = s_air;
        portEXIT_CRITICAL(&s_lock);
    }
}

#endif /* CONFIG_REMOTE_ENABLE_BLE_REAL */
