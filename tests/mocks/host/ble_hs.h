#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "ble_uuid.h"

#define BLE_OWN_ADDR_PUBLIC                 0
#define BLE_HS_CONN_HANDLE_NONE             0xFFFF
#define BLE_HS_FOREVER                      INT32_MAX

#define BLE_HS_ADV_F_DISC_GEN               0x02
#define BLE_HS_ADV_F_BREDR_UNSUP            0x04

#define BLE_GAP_CONN_MODE_UND               2
#define BLE_GAP_DISC_MODE_GEN               2

#define BLE_GAP_EVENT_CONNECT               0
#define BLE_GAP_EVENT_DISCONNECT            1
#define BLE_GAP_EVENT_ADV_COMPLETE          9
#define BLE_GAP_EVENT_SUBSCRIBE             13

#define BLE_GATT_SVC_TYPE_PRIMARY           1
#define BLE_GATT_CHR_F_READ                 0x0002
#define BLE_GATT_CHR_F_WRITE                0x0008
#define BLE_GATT_CHR_F_NOTIFY               0x0010

#define BLE_GATT_ACCESS_OP_READ_CHR         0
#define BLE_GATT_ACCESS_OP_WRITE_CHR        1

#define BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN  0x0D
#define BLE_ATT_ERR_UNLIKELY                0x0E
#define BLE_ATT_ERR_INSUFFICIENT_RES        0x11

struct os_mbuf {
    uint8_t data[64];
    uint16_t len;
};

#define OS_MBUF_PKTLEN(om) ((om)->len)

struct ble_gatt_access_ctxt {
    uint8_t op;
    struct os_mbuf *om;
};

typedef int (*ble_gatt_access_fn)(uint16_t conn_handle,
                                  uint16_t attr_handle,
                                  struct ble_gatt_access_ctxt *ctxt,
                                  void *arg);

struct ble_gatt_chr_def {
    const ble_uuid_t *uuid;
    ble_gatt_access_fn access_cb;
    uint16_t *val_handle;
    uint16_t flags;
};

struct ble_gatt_svc_def {
    uint8_t type;
    const ble_uuid_t *uuid;
    const struct ble_gatt_chr_def *characteristics;
};

struct ble_gap_event {
    uint8_t type;
    union {
        struct { int status; uint16_t conn_handle; } connect;
        struct { int reason; } disconnect;
        struct { int reason; } adv_complete;
        struct { uint16_t attr_handle; uint8_t cur_notify; } subscribe;
    };
};

typedef int (*ble_gap_event_fn)(struct ble_gap_event *event, void *arg);

struct ble_hs_adv_fields {
    uint8_t flags;
    ble_uuid128_t *uuids128;
    uint8_t num_uuids128;
    unsigned uuids128_is_complete : 1;
    uint8_t *name;
    uint8_t name_len;
    unsigned name_is_complete : 1;
};

struct ble_gap_adv_params {
    uint8_t conn_mode;
    uint8_t disc_mode;
};

struct ble_hs_cfg_s {
    void (*reset_cb)(int reason);
    void (*sync_cb)(void);
};

extern struct ble_hs_cfg_s ble_hs_cfg;

int os_mbuf_append(struct os_mbuf *om, const void *data, uint16_t len);
struct os_mbuf *ble_hs_mbuf_from_flat(const void *buf, uint16_t len);
int ble_hs_mbuf_to_flat(const struct os_mbuf *om, void *flat, uint16_t max_len, uint16_t *out_copy_len);
int ble_gatts_notify_custom(uint16_t conn_handle, uint16_t att_handle, struct os_mbuf *om);
int ble_gatts_count_cfg(const struct ble_gatt_svc_def *defs);
int ble_gatts_add_svcs(const struct ble_gatt_svc_def *svcs);
int ble_gap_adv_set_fields(const struct ble_hs_adv_fields *adv_fields);
int ble_gap_adv_rsp_set_fields(const struct ble_hs_adv_fields *rsp_fields);
int ble_gap_adv_start(uint8_t own_addr_type, const void *direct_addr, int32_t duration_ms,
                      const struct ble_gap_adv_params *adv_params, ble_gap_event_fn cb, void *cb_arg);
int ble_hs_id_infer_auto(int privacy, uint8_t *out_addr_type);
int ble_hs_id_copy_addr(uint8_t id_addr_type, uint8_t *out_id_addr, int *out_is_nrpa);
