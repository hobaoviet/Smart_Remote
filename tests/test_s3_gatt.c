/*
 * Host Unit Test for target_s3_led/main/main.c GATT Server logic
 * Directly includes target_s3_led/main/main.c with minimal NimBLE/GPIO mocks.
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define MOCK_SILENT_LOGS 1
#include "driver/gpio.h"
#include "host/ble_hs.h"
#include "services/gap/ble_svc_gap.h"

/* ================= Mock State ================= */
struct ble_hs_cfg_s ble_hs_cfg;

static int s_gpio_levels[48];
static char s_mock_dev_name[64];
static int s_notify_count = 0;
static uint16_t s_notify_conn_handle = 0;
static uint16_t s_notify_attr_handle = 0;
static uint8_t s_notify_payload[16];
static uint16_t s_notify_len = 0;
static int s_adv_start_count = 0;
static struct os_mbuf s_notify_mbuf_pool;

esp_err_t gpio_config(const gpio_config_t *pGPIOConfig)
{
    (void)pGPIOConfig;
    return ESP_OK;
}

int gpio_get_level(gpio_num_t gpio_num)
{
    return s_gpio_levels[gpio_num];
}

esp_err_t gpio_set_level(gpio_num_t gpio_num, uint32_t level)
{
    s_gpio_levels[gpio_num] = level ? 1 : 0;
    return ESP_OK;
}

int os_mbuf_append(struct os_mbuf *om, const void *data, uint16_t len)
{
    if (om->len + len > sizeof(om->data)) {
        return -1;
    }
    memcpy(om->data + om->len, data, len);
    om->len += len;
    return 0;
}

struct os_mbuf *ble_hs_mbuf_from_flat(const void *buf, uint16_t len)
{
    if (len > sizeof(s_notify_mbuf_pool.data)) {
        return NULL;
    }
    memcpy(s_notify_mbuf_pool.data, buf, len);
    s_notify_mbuf_pool.len = len;
    return &s_notify_mbuf_pool;
}

int ble_hs_mbuf_to_flat(const struct os_mbuf *om, void *flat, uint16_t max_len, uint16_t *out_copy_len)
{
    uint16_t to_copy = (om->len < max_len) ? om->len : max_len;
    memcpy(flat, om->data, to_copy);
    if (out_copy_len) {
        *out_copy_len = to_copy;
    }
    return 0;
}

int ble_gatts_notify_custom(uint16_t conn_handle, uint16_t att_handle, struct os_mbuf *om)
{
    s_notify_count++;
    s_notify_conn_handle = conn_handle;
    s_notify_attr_handle = att_handle;
    s_notify_len = om->len;
    memcpy(s_notify_payload, om->data, om->len);
    return 0;
}

int ble_gatts_count_cfg(const struct ble_gatt_svc_def *defs) { (void)defs; return 0; }
int ble_gatts_add_svcs(const struct ble_gatt_svc_def *svcs) { (void)svcs; return 0; }
int ble_gap_adv_set_fields(const struct ble_hs_adv_fields *adv_fields) { (void)adv_fields; return 0; }
int ble_gap_adv_rsp_set_fields(const struct ble_hs_adv_fields *rsp_fields) { (void)rsp_fields; return 0; }

int ble_gap_adv_start(uint8_t own_addr_type, const void *direct_addr, int32_t duration_ms,
                      const struct ble_gap_adv_params *adv_params, ble_gap_event_fn cb, void *cb_arg)
{
    (void)own_addr_type;
    (void)direct_addr;
    (void)duration_ms;
    (void)adv_params;
    (void)cb;
    (void)cb_arg;
    s_adv_start_count++;
    return 0;
}

int ble_hs_id_infer_auto(int privacy, uint8_t *out_addr_type)
{
    (void)privacy;
    *out_addr_type = BLE_OWN_ADDR_PUBLIC;
    return 0;
}

int ble_hs_id_copy_addr(uint8_t id_addr_type, uint8_t *out_id_addr, int *out_is_nrpa)
{
    (void)id_addr_type;
    memset(out_id_addr, 0xAA, 6);
    if (out_is_nrpa) {
        *out_is_nrpa = 0;
    }
    return 0;
}

void ble_svc_gap_init(void) {}
int ble_svc_gap_device_name_set(const char *name)
{
    strncpy(s_mock_dev_name, name, sizeof(s_mock_dev_name) - 1);
    return 0;
}
const char *ble_svc_gap_device_name(void) { return s_mock_dev_name; }

/* Include the actual S3 firmware source */
#include "../target_s3_led/main/main.c"

/* ================= Test Helpers ================= */
static int s_pass = 0;
static int s_fail = 0;

static void check(bool cond, const char *name)
{
    if (cond) {
        s_pass++;
        printf("[PASS] %s\n", name);
    } else {
        s_fail++;
        printf("[FAIL] %s\n", name);
    }
}

static int do_write(const uint8_t *bytes, uint16_t len)
{
    struct os_mbuf om;
    memset(&om, 0, sizeof(om));
    if (len > 0 && bytes != NULL) {
        memcpy(om.data, bytes, len);
    }
    om.len = len;

    struct ble_gatt_access_ctxt ctxt = {
        .op = BLE_GATT_ACCESS_OP_WRITE_CHR,
        .om = &om,
    };
    return led_ctrl_access_cb(s_conn_handle, s_led_val_handle, &ctxt, NULL);
}

static int do_read(uint8_t *out_byte, uint16_t *out_len)
{
    struct os_mbuf om;
    memset(&om, 0, sizeof(om));

    struct ble_gatt_access_ctxt ctxt = {
        .op = BLE_GATT_ACCESS_OP_READ_CHR,
        .om = &om,
    };
    int rc = led_ctrl_access_cb(s_conn_handle, s_led_val_handle, &ctxt, NULL);
    *out_len = om.len;
    if (om.len >= 1) {
        *out_byte = om.data[0];
    }
    return rc;
}

int main(void)
{
    printf("============================================================\n");
    printf("  UNIT TEST: target_s3_led GATT LED_CTRL Callback\n");
    printf("============================================================\n");

    led_gpio_init();
    ble_svc_gap_device_name_set(DEVICE_NAME);
    s_led_val_handle = 0x0012;

    /* Simulate client connect + subscribe Notify */
    struct ble_gap_event ev_conn = {
        .type = BLE_GAP_EVENT_CONNECT,
        .connect = { .status = 0, .conn_handle = 1 },
    };
    gap_event_cb(&ev_conn, NULL);

    struct ble_gap_event ev_sub = {
        .type = BLE_GAP_EVENT_SUBSCRIBE,
        .subscribe = { .attr_handle = s_led_val_handle, .cur_notify = 1 },
    };
    gap_event_cb(&ev_sub, NULL);

    /* Initial READ -> 0x00 */
    uint8_t val = 0xFF;
    uint16_t rlen = 0;
    int rc = do_read(&val, &rlen);
    check(rc == 0 && rlen == 1 && val == 0x00 && s_gpio_levels[LED_GPIO] == 0,
          "Initial READ returns 1 byte (0x00) and GPIO4 is LOW");

    /* WRITE len = 0 -> BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN */
    s_notify_count = 0;
    rc = do_write(NULL, 0);
    check(rc == BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN && s_led_state == 0 &&
          s_gpio_levels[LED_GPIO] == 0 && s_notify_count == 0,
          "WRITE len=0 returns BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN, preserves state & no Notify");

    /* WRITE len = 2 -> BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN */
    uint8_t two_bytes[2] = {0x01, 0x00};
    rc = do_write(two_bytes, 2);
    check(rc == BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN && s_led_state == 0 &&
          s_gpio_levels[LED_GPIO] == 0 && s_notify_count == 0,
          "WRITE len=2 returns BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN, preserves state & no Notify");

    /* WRITE invalid 1-byte values: 0x02 and 0xFF */
    uint8_t bad1 = 0x02, bad2 = 0xFF;
    int rc1 = do_write(&bad1, 1);
    int rc2 = do_write(&bad2, 1);
    check(rc1 == BLE_ATT_ERR_UNLIKELY && rc2 == BLE_ATT_ERR_UNLIKELY &&
          s_led_state == 0 && s_gpio_levels[LED_GPIO] == 0 && s_notify_count == 0,
          "WRITE 0x02 and 0xFF rejected with BLE_ATT_ERR_UNLIKELY, preserves state");

    /* WRITE 0x01 -> GPIO4=1, state=1, Notify(0x01), READ=0x01 */
    uint8_t on = 0x01;
    s_notify_count = 0;
    rc = do_write(&on, 1);
    int rrc = do_read(&val, &rlen);
    check(rc == 0 && s_led_state == 1 && s_gpio_levels[LED_GPIO] == 1 &&
          s_notify_count == 1 && s_notify_len == 1 && s_notify_payload[0] == 0x01 &&
          s_notify_conn_handle == 1 && s_notify_attr_handle == s_led_val_handle &&
          rrc == 0 && rlen == 1 && val == 0x01,
          "WRITE 0x01 sets GPIO4=1, notifies 0x01, subsequent READ returns 0x01");

    /* WRITE 0x00 -> GPIO4=0, state=0, Notify(0x00), READ=0x00 */
    uint8_t off = 0x00;
    s_notify_count = 0;
    rc = do_write(&off, 1);
    rrc = do_read(&val, &rlen);
    check(rc == 0 && s_led_state == 0 && s_gpio_levels[LED_GPIO] == 0 &&
          s_notify_count == 1 && s_notify_len == 1 && s_notify_payload[0] == 0x00 &&
          rrc == 0 && rlen == 1 && val == 0x00,
          "WRITE 0x00 sets GPIO4=0, notifies 0x00, subsequent READ returns 0x00");

    /* Disconnect -> auto re-advertise & clear notify subscription */
    s_adv_start_count = 0;
    struct ble_gap_event ev_disc = {
        .type = BLE_GAP_EVENT_DISCONNECT,
        .disconnect = { .reason = 0x13 },
    };
    gap_event_cb(&ev_disc, NULL);
    check(s_adv_start_count == 1 && s_conn_handle == BLE_HS_CONN_HANDLE_NONE && !s_notify_enabled,
          "BLE_GAP_EVENT_DISCONNECT clears conn/notify and restarts advertising");

    printf("------------------------------------------------------------\n");
    printf("S3_GATT SUMMARY: PASS=%d, FAIL=%d\n", s_pass, s_fail);
    printf("------------------------------------------------------------\n");
    return (s_fail == 0) ? 0 : 1;
}
