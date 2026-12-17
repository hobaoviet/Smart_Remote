#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"

#include "board_config.h"
#include "app_events.h"
#include "ble_client.h"

#define TAG                     "BLE_CLI"
#define BLE_SCAN_DURATION_MS    10000
#define BLE_RESCAN_DELAY_US     (2500 * 1000)

static const ble_uuid128_t s_svc_uuid = BLE_SMARTAIR_SVC_UUID_INIT;
static const ble_uuid128_t s_led_chr_uuid = BLE_SMARTAIR_LED_CHR_UUID_INIT;

static uint8_t s_own_addr_type = BLE_OWN_ADDR_PUBLIC;
static uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_svc_start_handle = 0;
static uint16_t s_svc_end_handle = 0;
static uint16_t s_led_val_handle = 0;
static uint16_t s_led_cccd_handle = 0;

static volatile bool s_host_synced = false;
static volatile bool s_ready = false;
static volatile bool s_connecting = false;
static esp_timer_handle_t s_rescan_timer = NULL;

static void start_scan_internal(void);

static void post_event(ui_evt_type_t type, int32_t value)
{
    if (g_ui_evt_queue == NULL) {
        return;
    }
    ui_event_t evt = {
        .type = type,
        .value = value,
    };
    xQueueSend(g_ui_evt_queue, &evt, 0);
}

static void reset_conn_handles(void)
{
    s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    s_svc_start_handle = 0;
    s_svc_end_handle = 0;
    s_led_val_handle = 0;
    s_led_cccd_handle = 0;
    s_ready = false;
    s_connecting = false;
}

static void schedule_rescan(void)
{
    if (s_rescan_timer == NULL) {
        return;
    }
    esp_timer_stop(s_rescan_timer);
    esp_timer_start_once(s_rescan_timer, BLE_RESCAN_DELAY_US);
}

static void rescan_timer_cb(void *arg)
{
    (void)arg;
    if (!s_host_synced || s_conn_handle != BLE_HS_CONN_HANDLE_NONE || s_connecting) {
        return;
    }
    start_scan_internal();
}

static int on_led_read_cb(uint16_t conn_handle,
                          const struct ble_gatt_error *error,
                          struct ble_gatt_attr *attr,
                          void *arg)
{
    (void)conn_handle;
    (void)arg;

    if (error->status != 0) {
        ESP_LOGW(TAG, "LED_CTRL read failed (status=%d)", error->status);
        return 0;
    }

    if (attr != NULL && attr->om != NULL && OS_MBUF_PKTLEN(attr->om) == 1) {
        uint8_t val = 0;
        uint16_t copied = 0;
        if (ble_hs_mbuf_to_flat(attr->om, &val, sizeof(val), &copied) == 0 && copied == 1) {
            ESP_LOGI(TAG, "Initial LED state from S3: %u", (unsigned)val);
            post_event(UI_EVT_LED_STATE, val ? 1 : 0);
        }
    }
    return 0;
}

static int on_led_write_cb(uint16_t conn_handle,
                           const struct ble_gatt_error *error,
                           struct ble_gatt_attr *attr,
                           void *arg)
{
    (void)conn_handle;
    (void)attr;
    (void)arg;

    if (error->status != 0) {
        ESP_LOGW(TAG, "LED_CTRL write failed (status=%d)", error->status);
    }
    return 0;
}

static int on_cccd_write_cb(uint16_t conn_handle,
                            const struct ble_gatt_error *error,
                            struct ble_gatt_attr *attr,
                            void *arg)
{
    (void)attr;
    (void)arg;

    if (error->status != 0) {
        ESP_LOGW(TAG, "CCCD subscribe failed (status=%d)", error->status);
        ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        return 0;
    }

    s_ready = true;
    ESP_LOGI(TAG, "Subscribed to LED_CTRL Notify; reading initial state");
    post_event(UI_EVT_BLE_STATE, 1);

    int rc = ble_gattc_read(conn_handle, s_led_val_handle, on_led_read_cb, NULL);
    if (rc != 0) {
        ESP_LOGW(TAG, "ble_gattc_read failed (rc=%d)", rc);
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
            s_led_cccd_handle = dsc->handle;
            ESP_LOGI(TAG, "Found CCCD handle=0x%04X", s_led_cccd_handle);
        }
        return 0;
    }

    if (error->status == BLE_HS_EDONE) {
        if (s_led_cccd_handle == 0) {
            ESP_LOGW(TAG, "CCCD descriptor not found, disconnecting");
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        uint8_t cccd_val[2] = {0x01, 0x00};
        int rc = ble_gattc_write_flat(conn_handle, s_led_cccd_handle,
                                      cccd_val, sizeof(cccd_val),
                                      on_cccd_write_cb, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "CCCD write start failed (rc=%d)", rc);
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
        s_led_val_handle = chr->val_handle;
        ESP_LOGI(TAG, "Found LED_CTRL val_handle=0x%04X", s_led_val_handle);
        return 0;
    }

    if (error->status == BLE_HS_EDONE) {
        if (s_led_val_handle == 0) {
            ESP_LOGW(TAG, "LED_CTRL characteristic not found, disconnecting");
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        int rc = ble_gattc_disc_all_dscs(conn_handle,
                                         s_led_val_handle,
                                         s_svc_end_handle,
                                         on_dsc_disc_cb, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "ble_gattc_disc_all_dscs failed (rc=%d)", rc);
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
        s_svc_start_handle = service->start_handle;
        s_svc_end_handle = service->end_handle;
        ESP_LOGI(TAG, "Found SmartAir service [0x%04X..0x%04X]",
                 s_svc_start_handle, s_svc_end_handle);
        return 0;
    }

    if (error->status == BLE_HS_EDONE) {
        if (s_svc_start_handle == 0) {
            ESP_LOGW(TAG, "SmartAir service not found, disconnecting");
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        int rc = ble_gattc_disc_chrs_by_uuid(conn_handle,
                                             s_svc_start_handle,
                                             s_svc_end_handle,
                                             &s_led_chr_uuid.u,
                                             on_chr_disc_cb, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "ble_gattc_disc_chrs_by_uuid failed (rc=%d)", rc);
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
        return 0;
    }

    ESP_LOGW(TAG, "Service discovery error (status=%d)", error->status);
    ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    return 0;
}

static bool adv_matches_target(const struct ble_gap_disc_desc *disc)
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
        if (s_connecting || s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            return 0;
        }
        if (event->disc.event_type != BLE_HCI_ADV_RPT_EVTYPE_ADV_IND &&
            event->disc.event_type != BLE_HCI_ADV_RPT_EVTYPE_DIR_IND &&
            event->disc.event_type != BLE_HCI_ADV_RPT_EVTYPE_SCAN_RSP) {
            return 0;
        }
        if (!adv_matches_target(&event->disc)) {
            return 0;
        }

        ESP_LOGI(TAG, "Target '%s' found, connecting...", BLE_TARGET_NAME);
        s_connecting = true;
        ble_gap_disc_cancel();

        int rc = ble_gap_connect(s_own_addr_type, &event->disc.addr,
                                 10000, NULL, gap_event_cb, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "ble_gap_connect failed (rc=%d)", rc);
            s_connecting = false;
            schedule_rescan();
        }
        return 0;

    case BLE_GAP_EVENT_DISC_COMPLETE:
        if (!s_connecting && s_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
            schedule_rescan();
        }
        return 0;

    case BLE_GAP_EVENT_CONNECT:
        s_connecting = false;
        if (event->connect.status == 0) {
            s_conn_handle = event->connect.conn_handle;
            ESP_LOGI(TAG, "Connected (handle=%u), discovering GATT...", s_conn_handle);
            int drc = ble_gattc_disc_svc_by_uuid(s_conn_handle, &s_svc_uuid.u,
                                                 on_svc_disc_cb, NULL);
            if (drc != 0) {
                ESP_LOGW(TAG, "Service discovery start failed (rc=%d)", drc);
                ble_gap_terminate(s_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            }
        } else {
            ESP_LOGW(TAG, "Connect failed (status=%d)", event->connect.status);
            reset_conn_handles();
            post_event(UI_EVT_BLE_STATE, 0);
            schedule_rescan();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "Disconnected (reason=%d)", event->disconnect.reason);
        reset_conn_handles();
        post_event(UI_EVT_BLE_STATE, 0);
        schedule_rescan();
        return 0;

    case BLE_GAP_EVENT_NOTIFY_RX:
        if (event->notify_rx.attr_handle == s_led_val_handle &&
            event->notify_rx.om != NULL &&
            OS_MBUF_PKTLEN(event->notify_rx.om) == 1) {
            uint8_t val = 0;
            uint16_t copied = 0;
            if (ble_hs_mbuf_to_flat(event->notify_rx.om, &val, sizeof(val), &copied) == 0 &&
                copied == 1) {
                ESP_LOGI(TAG, "Notify LED_CTRL: %u", (unsigned)val);
                post_event(UI_EVT_LED_STATE, val ? 1 : 0);
            }
        }
        return 0;

    default:
        return 0;
    }
}

static void start_scan_internal(void)
{
    if (!s_host_synced) {
        return;
    }
    if (s_conn_handle != BLE_HS_CONN_HANDLE_NONE || s_connecting) {
        return;
    }
    if (ble_gap_disc_active()) {
        return;
    }

    struct ble_gap_disc_params disc_params;
    memset(&disc_params, 0, sizeof(disc_params));
    disc_params.filter_duplicates = 1;
    disc_params.passive = 0;    /* Active scan to receive Scan Response with name */
    disc_params.itvl = 0;
    disc_params.window = 0;
    disc_params.filter_policy = 0;
    disc_params.limited = 0;

    int rc = ble_gap_disc(s_own_addr_type, BLE_SCAN_DURATION_MS,
                          &disc_params, gap_event_cb, NULL);
    if (rc == 0) {
        ESP_LOGI(TAG, "Scanning for '%s'...", BLE_TARGET_NAME);
    } else if (rc != BLE_HS_EALREADY) {
        ESP_LOGW(TAG, "ble_gap_disc failed (rc=%d)", rc);
        schedule_rescan();
    }
}

static void on_ble_reset(int reason)
{
    ESP_LOGW(TAG, "NimBLE host reset (reason=%d)", reason);
    s_host_synced = false;
    reset_conn_handles();
    post_event(UI_EVT_BLE_STATE, 0);
}

static void on_ble_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_util_ensure_addr failed (rc=%d)", rc);
        return;
    }

    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_id_infer_auto failed (rc=%d)", rc);
        return;
    }

    s_host_synced = true;
    start_scan_internal();
}

static void nimble_host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void ble_client_init(void)
{
    const esp_timer_create_args_t timer_args = {
        .callback = rescan_timer_cb,
        .name = "ble_rescan",
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_rescan_timer));

    ESP_ERROR_CHECK(nimble_port_init());

    ble_hs_cfg.reset_cb = on_ble_reset;
    ble_hs_cfg.sync_cb = on_ble_sync;

    nimble_port_freertos_init(nimble_host_task);
    ESP_LOGI(TAG, "BLE Central initialized");
}

void ble_client_start_scan(void)
{
    if (!s_host_synced) {
        ESP_LOGW(TAG, "BLE host not synced yet");
        return;
    }
    if (s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGI(TAG, "Already connected to target");
        return;
    }
    if (s_rescan_timer != NULL) {
        esp_timer_stop(s_rescan_timer);
    }
    if (ble_gap_disc_active()) {
        ble_gap_disc_cancel();
    }
    start_scan_internal();
}

bool ble_client_is_connected(void)
{
    return s_ready && (s_conn_handle != BLE_HS_CONN_HANDLE_NONE);
}

esp_err_t ble_client_send_led(uint8_t on)
{
    if (!ble_client_is_connected() || s_led_val_handle == 0) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t payload = on ? 0x01 : 0x00;
    int rc = ble_gattc_write_flat(s_conn_handle, s_led_val_handle,
                                  &payload, sizeof(payload),
                                  on_led_write_cb, NULL);
    if (rc != 0) {
        ESP_LOGW(TAG, "ble_gattc_write_flat failed (rc=%d)", rc);
        return ESP_FAIL;
    }
    return ESP_OK;
}
