#pragma once

/*
 * Table-driven IR Air Conditioner Encoder Interface (Phase 3 Contract)
 *
 * IMPORTANT RMT v5 CONSTRAINT (ESP32-C3, resolution = 1 MHz / 1 us per tick):
 *   rmt_symbol_word_t duration fields are 15-bit unsigned (max 32767 us).
 *   For AC protocols with inter-frame gaps > 32767 us (e.g. Daikin 29-35 ms,
 *   Mitsubishi 17-35 ms, Gree 40 ms), Phase 3 implementation MUST split any
 *   gap > 32767 us into multiple consecutive LOW-level space symbols.
 *   Use a SINGLE static 512-symbol buffer owned exclusively by task_ir to
 *   avoid heap fragmentation and concurrent access races.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_types.h"

#define IR_AC_MAX_TX_SYMS       512
#define IR_RMT_MAX_DURATION_US  32767

typedef enum {
    IR_BIT_ORDER_LSB = 0,
    IR_BIT_ORDER_MSB,
} ir_bit_order_t;

typedef struct {
    uint16_t carrier_hz;        /* Typically 38000 Hz */
    uint16_t hdr_mark_us;
    uint16_t hdr_space_us;
    uint16_t bit_mark_us;
    uint16_t one_space_us;
    uint16_t zero_space_us;
    uint16_t footer_mark_us;
    uint32_t frame_gap_us;      /* May exceed 32767 us -> split in encoder */
    ir_bit_order_t bit_order;
} ir_ac_timing_t;

/* Forward declaration of RMT symbol word to keep UI decoupled from driver/rmt_*.h */
typedef struct {
    uint32_t raw_word;
} ir_sym_word_t;

typedef struct {
    const char *name;
    ir_ac_timing_t timing;
    size_t (*build_frame)(const ac_state_t *st, uint8_t *out_bytes, size_t max_bytes);
    size_t (*custom_encode)(const ac_state_t *st, ir_sym_word_t *out_syms, size_t max_syms);
} ac_proto_desc_t;

/**
 * Generic table-driven encoder (Phase 3 implementation).
 * Encodes one byte frame into RMT symbols inside caller-provided static buffer
 * (capacity IR_AC_MAX_TX_SYMS), automatically splitting gaps > 32767 us.
 */
size_t ir_encode_generic(const ir_ac_timing_t *timing,
                         const uint8_t *frame_bytes,
                         size_t frame_len,
                         ir_sym_word_t *out_syms,
                         size_t max_syms);

/**
 * Append a pure LOW space gap (splitting > 32767 us across multiple symbols).
 * Returns number of symbols appended, or 0 on overflow.
 */
size_t ir_append_space_gap(uint32_t gap_us,
                           ir_sym_word_t *out_syms,
                           size_t max_syms);

/* Protocol registry & top-level AC encoder */
uint8_t ir_ac_proto_count(void);
const char *ir_ac_proto_name(uint8_t idx);
int ir_ac_proto_find(const char *name);
size_t ir_ac_encode(const ac_state_t *st,
                    ir_sym_word_t *out_syms,
                    size_t max_syms);
