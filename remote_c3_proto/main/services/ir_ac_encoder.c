#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "services/ir_ac_encoder.h"

/*
 * Pack an RMT v5 symbol word matching ESP32-C3 hardware layout:
 *   bits [14:0]  = duration0 (0..32767 us)
 *   bit  [15]    = level0    (0 or 1)
 *   bits [30:16] = duration1 (0..32767 us)
 *   bit  [31]    = level1    (0 or 1)
 *
 * CRITICAL RMT RULE:
 *   Any half-symbol with duration == 0 terminates RMT TX immediately.
 *   Therefore mid-frame space gaps MUST always use non-zero d0 and d1,
 *   and ONLY the very last symbol of the transmission uses (footer, 1, 0, 0).
 */
static inline ir_sym_word_t make_sym(uint16_t d0, uint8_t l0, uint16_t d1, uint8_t l1)
{
    uint32_t w = ((uint32_t)(d0 & 0x7FFFU))
               | ((uint32_t)(l0 & 0x01U) << 15)
               | ((uint32_t)(d1 & 0x7FFFU) << 16)
               | ((uint32_t)(l1 & 0x01U) << 31);
    ir_sym_word_t sym = { .raw_word = w };
    return sym;
}

static uint8_t clamp_temp(uint8_t temp_c, uint8_t min_c, uint8_t max_c)
{
    if (temp_c < min_c) return min_c;
    if (temp_c > max_c) return max_c;
    return temp_c;
}

static uint8_t sum_bytes_mod256(const uint8_t *buf, size_t len)
{
    uint32_t s = 0;
    for (size_t i = 0; i < len; i++) {
        s += buf[i];
    }
    return (uint8_t)(s & 0xFFU);
}

size_t ir_append_space_gap(uint32_t gap_us,
                           ir_sym_word_t *out_syms,
                           size_t max_syms)
{
    if (gap_us == 0 || out_syms == NULL || max_syms == 0) {
        return 0;
    }

    size_t n = 0;
    uint32_t rem = gap_us;
    const uint32_t max_pair = (uint32_t)IR_RMT_MAX_DURATION_US * 2U;

    while (rem > max_pair) {
        if (n >= max_syms) {
            return 0;
        }
        out_syms[n++] = make_sym(IR_RMT_MAX_DURATION_US, 0, IR_RMT_MAX_DURATION_US, 0);
        rem -= max_pair;
    }

    if (rem > 0) {
        if (n >= max_syms) {
            return 0;
        }
        if (rem == 1U) {
            /* Keep both halves non-zero so RMT does not treat duration1==0 as EOT */
            out_syms[n++] = make_sym(1, 0, 1, 0);
        } else {
            uint16_t d0 = (uint16_t)(rem / 2U);
            uint16_t d1 = (uint16_t)(rem - d0);
            out_syms[n++] = make_sym(d0, 0, d1, 0);
        }
    }
    return n;
}

static size_t append_bits_byte(const ir_ac_timing_t *t,
                               uint8_t byte_val,
                               ir_sym_word_t *out_syms,
                               size_t max_syms)
{
    if (max_syms < 8) {
        return 0;
    }
    for (int b = 0; b < 8; b++) {
        uint8_t bit = (t->bit_order == IR_BIT_ORDER_LSB)
                    ? (uint8_t)((byte_val >> b) & 1U)
                    : (uint8_t)((byte_val >> (7 - b)) & 1U);
        uint16_t sp = bit ? t->one_space_us : t->zero_space_us;
        out_syms[b] = make_sym(t->bit_mark_us, 1, sp, 0);
    }
    return 8;
}

static size_t encode_section(const ir_ac_timing_t *t,
                             const uint8_t *bytes,
                             size_t len,
                             bool append_gap,
                             ir_sym_word_t *out_syms,
                             size_t max_syms)
{
    size_t pos = 0;

    if (t->hdr_mark_us > 0 && t->hdr_space_us > 0) {
        if (pos >= max_syms) return 0;
        out_syms[pos++] = make_sym(t->hdr_mark_us, 1, t->hdr_space_us, 0);
    }

    for (size_t i = 0; i < len; i++) {
        size_t added = append_bits_byte(t, bytes[i], &out_syms[pos], max_syms - pos);
        if (added == 0) return 0;
        pos += added;
    }

    if (t->footer_mark_us > 0) {
        if (pos >= max_syms) return 0;
        if (!append_gap || t->frame_gap_us == 0) {
            out_syms[pos++] = make_sym(t->footer_mark_us, 1, 0, 0);
        } else if (t->frame_gap_us <= IR_RMT_MAX_DURATION_US) {
            out_syms[pos++] = make_sym(t->footer_mark_us, 1, (uint16_t)t->frame_gap_us, 0);
        } else {
            out_syms[pos++] = make_sym(t->footer_mark_us, 1, IR_RMT_MAX_DURATION_US, 0);
            uint32_t rem = t->frame_gap_us - IR_RMT_MAX_DURATION_US;
            size_t gap_syms = ir_append_space_gap(rem, &out_syms[pos], max_syms - pos);
            if (gap_syms == 0) return 0;
            pos += gap_syms;
        }
    }

    return pos;
}

size_t ir_encode_generic(const ir_ac_timing_t *timing,
                         const uint8_t *frame_bytes,
                         size_t frame_len,
                         ir_sym_word_t *out_syms,
                         size_t max_syms)
{
    if (timing == NULL || frame_bytes == NULL || frame_len == 0 || out_syms == NULL) {
        return 0;
    }
    return encode_section(timing, frame_bytes, frame_len, false, out_syms, max_syms);
}

/* ============================================================================
 * 1. DAIKIN (Standard 3-section ARC: 8B + 35ms gap + 8B + 35ms gap + 19B)
 *    38 kHz, LSB-first, per-section mod-256 checksum.
 *    frame_gap_us = 35000 us (> 32767 us -> split automatically across symbols).
 * ============================================================================ */
static const ir_ac_timing_t k_daikin_timing = {
    .carrier_hz     = 38000,
    .hdr_mark_us    = 3650,
    .hdr_space_us   = 1623,
    .bit_mark_us    = 428,
    .one_space_us   = 1280,
    .zero_space_us  = 428,
    .footer_mark_us = 428,
    .frame_gap_us   = 35000,
    .bit_order      = IR_BIT_ORDER_LSB,
};

static size_t daikin_build_sec3(const ac_state_t *st, uint8_t *out, size_t max_bytes)
{
    if (max_bytes < 19) return 0;
    memset(out, 0, 19);

    static const uint8_t k_mode_map[AC_MODE_COUNT] = {
        [AC_MODE_COOL] = 0x03,
        [AC_MODE_DRY]  = 0x02,
        [AC_MODE_FAN]  = 0x06,
        [AC_MODE_AUTO] = 0x00,
    };
    static const uint8_t k_fan_map[AC_FAN_COUNT] = {
        [AC_FAN_AUTO] = 0x0A,
        [AC_FAN_LOW]  = 0x03,
        [AC_FAN_MED]  = 0x05,
        [AC_FAN_HIGH] = 0x07,
    };

    uint8_t mode_code = (st->mode < AC_MODE_COUNT) ? k_mode_map[st->mode] : 0x03;
    uint8_t fan_code  = (st->fan  < AC_FAN_COUNT)  ? k_fan_map[st->fan]   : 0x0A;
    uint8_t temp_c    = clamp_temp(st->temp_c, 16, 30);

    out[0] = 0x11;
    out[1] = 0xDA;
    out[2] = 0x27;
    out[3] = 0x00;
    out[4] = 0x00;
    out[5] = (uint8_t)((mode_code << 4) | 0x08U | (st->power_on ? 0x01U : 0x00U));
    out[6] = (st->mode == AC_MODE_FAN) ? 0x32U : (uint8_t)(temp_c * 2U);
    out[7] = 0x00;
    out[8] = (uint8_t)((fan_code << 4) | (st->swing_on ? 0x0FU : 0x00U));
    out[11] = 0x06;
    out[12] = 0x60;
    out[15] = 0xC0;
    out[18] = sum_bytes_mod256(out, 18);
    return 19;
}

static size_t daikin_encode(const ac_state_t *st, ir_sym_word_t *out_syms, size_t max_syms)
{
    static const uint8_t sec1[8] = { 0x11, 0xDA, 0x27, 0x00, 0xC5, 0x00, 0x00, 0xD7 };
    static const uint8_t sec2[8] = { 0x11, 0xDA, 0x27, 0x00, 0x42, 0x00, 0x00, 0x54 };
    uint8_t sec3[19];
    if (daikin_build_sec3(st, sec3, sizeof(sec3)) != 19) return 0;

    size_t pos = 0;
    size_t n1 = encode_section(&k_daikin_timing, sec1, sizeof(sec1), true, &out_syms[pos], max_syms - pos);
    if (n1 == 0) return 0;
    pos += n1;

    size_t n2 = encode_section(&k_daikin_timing, sec2, sizeof(sec2), true, &out_syms[pos], max_syms - pos);
    if (n2 == 0) return 0;
    pos += n2;

    size_t n3 = encode_section(&k_daikin_timing, sec3, sizeof(sec3), false, &out_syms[pos], max_syms - pos);
    if (n3 == 0) return 0;
    pos += n3;

    return pos;
}

/* ============================================================================
 * 2. PANASONIC (Standard Kaseikyo 2-section: 8B header + 10ms gap + 19B state)
 *    38 kHz, LSB-first, mod-256 checksum on byte[18].
 * ============================================================================ */
static const ir_ac_timing_t k_panasonic_timing = {
    .carrier_hz     = 38000,
    .hdr_mark_us    = 3456,
    .hdr_space_us   = 1728,
    .bit_mark_us    = 432,
    .one_space_us   = 1296,
    .zero_space_us  = 432,
    .footer_mark_us = 432,
    .frame_gap_us   = 10000,
    .bit_order      = IR_BIT_ORDER_LSB,
};

static size_t panasonic_build_sec2(const ac_state_t *st, uint8_t *out, size_t max_bytes)
{
    if (max_bytes < 19) return 0;
    memset(out, 0, 19);

    static const uint8_t k_mode_map[AC_MODE_COUNT] = {
        [AC_MODE_COOL] = 0x03,
        [AC_MODE_DRY]  = 0x02,
        [AC_MODE_FAN]  = 0x06,
        [AC_MODE_AUTO] = 0x00,
    };
    static const uint8_t k_fan_map[AC_FAN_COUNT] = {
        [AC_FAN_AUTO] = 0x0A,
        [AC_FAN_LOW]  = 0x03,
        [AC_FAN_MED]  = 0x05,
        [AC_FAN_HIGH] = 0x07,
    };

    uint8_t mode_code = (st->mode < AC_MODE_COUNT) ? k_mode_map[st->mode] : 0x03;
    uint8_t fan_code  = (st->fan  < AC_FAN_COUNT)  ? k_fan_map[st->fan]   : 0x0A;
    uint8_t temp_c    = clamp_temp(st->temp_c, 16, 30);

    out[0] = 0x02;
    out[1] = 0x20;
    out[2] = 0xE0;
    out[3] = 0x04;
    out[4] = 0x00;
    out[5] = (uint8_t)((mode_code << 4) | 0x08U | (st->power_on ? 0x01U : 0x00U));
    out[6] = (uint8_t)(temp_c << 1);
    out[7] = 0x80;
    out[8] = (uint8_t)((fan_code << 4) | (st->swing_on ? 0x0FU : 0x01U));
    out[11] = 0x0E;
    out[12] = 0xE0;
    out[15] = 0x89;
    out[18] = sum_bytes_mod256(out, 18);
    return 19;
}

static size_t panasonic_encode(const ac_state_t *st, ir_sym_word_t *out_syms, size_t max_syms)
{
    static const uint8_t sec1[8] = { 0x02, 0x20, 0xE0, 0x04, 0x00, 0x00, 0x00, 0x06 };
    uint8_t sec2[19];
    if (panasonic_build_sec2(st, sec2, sizeof(sec2)) != 19) return 0;

    size_t pos = 0;
    size_t n1 = encode_section(&k_panasonic_timing, sec1, sizeof(sec1), true, &out_syms[pos], max_syms - pos);
    if (n1 == 0) return 0;
    pos += n1;

    size_t n2 = encode_section(&k_panasonic_timing, sec2, sizeof(sec2), false, &out_syms[pos], max_syms - pos);
    if (n2 == 0) return 0;
    pos += n2;

    return pos;
}

/* ============================================================================
 * 3. GREE / CASPER (64-bit split: 4B + 3-bit '010' + 20ms gap + 4B)
 *    38 kHz, LSB-first, 4-bit checksum in upper nibble of byte[7].
 * ============================================================================ */
static const ir_ac_timing_t k_gree_timing = {
    .carrier_hz     = 38000,
    .hdr_mark_us    = 9000,
    .hdr_space_us   = 4500,
    .bit_mark_us    = 620,
    .one_space_us   = 1660,
    .zero_space_us  = 540,
    .footer_mark_us = 620,
    .frame_gap_us   = 20000,
    .bit_order      = IR_BIT_ORDER_LSB,
};

static size_t gree_build_frame(const ac_state_t *st, uint8_t *out, size_t max_bytes)
{
    if (max_bytes < 8) return 0;
    memset(out, 0, 8);

    static const uint8_t k_mode_map[AC_MODE_COUNT] = {
        [AC_MODE_AUTO] = 0,
        [AC_MODE_COOL] = 1,
        [AC_MODE_DRY]  = 2,
        [AC_MODE_FAN]  = 3,
    };
    static const uint8_t k_fan_map[AC_FAN_COUNT] = {
        [AC_FAN_AUTO] = 0,
        [AC_FAN_LOW]  = 1,
        [AC_FAN_MED]  = 2,
        [AC_FAN_HIGH] = 3,
    };

    uint8_t mode_code = (st->mode < AC_MODE_COUNT) ? k_mode_map[st->mode] : 1;
    uint8_t fan_code  = (st->fan  < AC_FAN_COUNT)  ? k_fan_map[st->fan]   : 0;
    uint8_t temp_c    = clamp_temp(st->temp_c, 16, 30);

    out[0] = (uint8_t)((mode_code & 0x07U)
                     | (st->power_on ? 0x08U : 0x00U)
                     | ((fan_code & 0x03U) << 4)
                     | (st->swing_on ? 0x40U : 0x00U));
    out[1] = (uint8_t)((temp_c - 16U) & 0x0FU);
    out[2] = 0x20;
    out[3] = 0x50;
    out[4] = st->swing_on ? 0x01U : 0x00U;
    out[5] = 0x00;
    out[6] = 0x00;

    uint8_t sum = (uint8_t)((out[0] & 0x0FU)
                          + (out[1] & 0x0FU)
                          + (out[2] & 0x0FU)
                          + (out[3] & 0x0FU)
                          + ((out[4] >> 4) & 0x0FU)
                          + ((out[5] >> 4) & 0x0FU)
                          + ((out[6] >> 4) & 0x0FU)
                          + 10U);
    out[7] = (uint8_t)((sum & 0x0FU) << 4);
    return 8;
}

static size_t gree_encode(const ac_state_t *st, ir_sym_word_t *out_syms, size_t max_syms)
{
    uint8_t frame[8];
    if (gree_build_frame(st, frame, sizeof(frame)) != 8) return 0;

    const ir_ac_timing_t *t = &k_gree_timing;
    size_t pos = 0;

    if (max_syms < 70) return 0;

    /* Header */
    out_syms[pos++] = make_sym(t->hdr_mark_us, 1, t->hdr_space_us, 0);

    /* First 4 bytes (LSB-first) */
    for (int i = 0; i < 4; i++) {
        pos += append_bits_byte(t, frame[i], &out_syms[pos], max_syms - pos);
    }

    /* 3-bit separator '0', '1', '0' */
    out_syms[pos++] = make_sym(t->bit_mark_us, 1, t->zero_space_us, 0);
    out_syms[pos++] = make_sym(t->bit_mark_us, 1, t->one_space_us, 0);
    out_syms[pos++] = make_sym(t->bit_mark_us, 1, t->zero_space_us, 0);

    /* Mid-frame footer mark + 20 ms space */
    out_syms[pos++] = make_sym(t->footer_mark_us, 1, (uint16_t)t->frame_gap_us, 0);

    /* Last 4 bytes (LSB-first) */
    for (int i = 4; i < 8; i++) {
        pos += append_bits_byte(t, frame[i], &out_syms[pos], max_syms - pos);
    }

    /* Final stop mark ending LOW */
    out_syms[pos++] = make_sym(t->footer_mark_us, 1, 0, 0);
    return pos;
}

/* ============================================================================
 * 4. LG (Standard 28-bit AC protocol, 38 kHz, MSB-first, 4-bit checksum)
 * ============================================================================ */
static const ir_ac_timing_t k_lg_timing = {
    .carrier_hz     = 38000,
    .hdr_mark_us    = 8500,
    .hdr_space_us   = 4250,
    .bit_mark_us    = 550,
    .one_space_us   = 1600,
    .zero_space_us  = 550,
    .footer_mark_us = 550,
    .frame_gap_us   = 0,
    .bit_order      = IR_BIT_ORDER_MSB,
};

static uint32_t lg_build_code28(const ac_state_t *st)
{
    uint32_t code24;
    if (!st->power_on) {
        code24 = 0x88C005U;
    } else {
        static const uint8_t k_mode_map[AC_MODE_COUNT] = {
            [AC_MODE_COOL] = 0x00,
            [AC_MODE_DRY]  = 0x01,
            [AC_MODE_FAN]  = 0x02,
            [AC_MODE_AUTO] = 0x03,
        };
        static const uint8_t k_fan_map[AC_FAN_COUNT] = {
            [AC_FAN_LOW]  = 0x00,
            [AC_FAN_MED]  = 0x02,
            [AC_FAN_HIGH] = 0x04,
            [AC_FAN_AUTO] = 0x05,
        };
        uint8_t mode_nib = (st->mode < AC_MODE_COUNT) ? k_mode_map[st->mode] : 0x00;
        uint8_t fan_nib  = (st->fan  < AC_FAN_COUNT)  ? k_fan_map[st->fan]   : 0x05;
        uint8_t temp_c   = clamp_temp(st->temp_c, 18, 30);
        uint8_t temp_nib = (uint8_t)((temp_c - 15U) & 0x0FU);
        /* Signature 0x88 + 0x00 (power-on + apply state, works from OFF or ON) + mode + temp + fan */
        code24 = 0x880000U
               | ((uint32_t)mode_nib << 8)
               | ((uint32_t)temp_nib << 4)
               | (uint32_t)fan_nib;
    }

    uint32_t checksum = (((code24 >> 12) & 0x0FU)
                       + ((code24 >> 8)  & 0x0FU)
                       + ((code24 >> 4)  & 0x0FU)
                       + (code24         & 0x0FU)) & 0x0FU;
    return (code24 << 4) | checksum;
}

static size_t lg_build_frame(const ac_state_t *st, uint8_t *out, size_t max_bytes)
{
    if (max_bytes < 4) return 0;
    uint32_t code28 = lg_build_code28(st);
    out[0] = (uint8_t)((code28 >> 20) & 0xFFU);
    out[1] = (uint8_t)((code28 >> 12) & 0xFFU);
    out[2] = (uint8_t)((code28 >> 4)  & 0xFFU);
    out[3] = (uint8_t)((code28 & 0x0FU) << 4);
    return 4;
}

static size_t lg_encode(const ac_state_t *st, ir_sym_word_t *out_syms, size_t max_syms)
{
    if (max_syms < 30) return 0;

    const ir_ac_timing_t *t = &k_lg_timing;
    uint32_t code28 = lg_build_code28(st);
    size_t pos = 0;

    out_syms[pos++] = make_sym(t->hdr_mark_us, 1, t->hdr_space_us, 0);
    for (int bit_idx = 27; bit_idx >= 0; bit_idx--) {
        uint8_t bit = (uint8_t)((code28 >> bit_idx) & 1U);
        uint16_t sp = bit ? t->one_space_us : t->zero_space_us;
        out_syms[pos++] = make_sym(t->bit_mark_us, 1, sp, 0);
    }
    out_syms[pos++] = make_sym(t->footer_mark_us, 1, 0, 0);
    return pos;
}

/* ============================================================================
 * Flash-resident Protocol Registry
 * ============================================================================ */
static const ac_proto_desc_t k_ac_protos[] = {
    {
        .name          = "DAIKIN",
        .timing        = k_daikin_timing,
        .build_frame   = daikin_build_sec3,
        .custom_encode = daikin_encode,
    },
    {
        .name          = "PANASONIC",
        .timing        = k_panasonic_timing,
        .build_frame   = panasonic_build_sec2,
        .custom_encode = panasonic_encode,
    },
    {
        .name          = "GREE",
        .timing        = k_gree_timing,
        .build_frame   = gree_build_frame,
        .custom_encode = gree_encode,
    },
    {
        .name          = "LG",
        .timing        = k_lg_timing,
        .build_frame   = lg_build_frame,
        .custom_encode = lg_encode,
    },
};

#define AC_PROTO_COUNT ((uint8_t)(sizeof(k_ac_protos) / sizeof(k_ac_protos[0])))

uint8_t ir_ac_proto_count(void)
{
    return AC_PROTO_COUNT;
}

const char *ir_ac_proto_name(uint8_t idx)
{
    if (idx >= AC_PROTO_COUNT) {
        return k_ac_protos[0].name;
    }
    return k_ac_protos[idx].name;
}

int ir_ac_proto_find(const char *name)
{
    if (name == NULL || name[0] == '\0') {
        return 0;
    }
    for (uint8_t i = 0; i < AC_PROTO_COUNT; i++) {
        if (strcmp(k_ac_protos[i].name, name) == 0) {
            return (int)i;
        }
    }
    return -1;
}

size_t ir_ac_encode(const ac_state_t *st,
                    ir_sym_word_t *out_syms,
                    size_t max_syms)
{
    if (st == NULL || out_syms == NULL || max_syms == 0) {
        return 0;
    }
    int idx = ir_ac_proto_find(st->proto);
    if (idx < 0) {
        idx = 0; /* Safe fallback to DAIKIN */
    }
    const ac_proto_desc_t *desc = &k_ac_protos[idx];

    if (desc->custom_encode != NULL) {
        return desc->custom_encode(st, out_syms, max_syms);
    }
    if (desc->build_frame != NULL) {
        uint8_t raw_bytes[32];
        size_t len = desc->build_frame(st, raw_bytes, sizeof(raw_bytes));
        if (len == 0) return 0;
        return ir_encode_generic(&desc->timing, raw_bytes, len, out_syms, max_syms);
    }
    return 0;
}
