#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "services/ir_ac_encoder.h"

/* Unpack ESP32 RMT v5 symbol word fields */
static inline uint16_t sym_d0(ir_sym_word_t s) { return (uint16_t)(s.raw_word & 0x7FFFU); }
static inline uint8_t  sym_l0(ir_sym_word_t s) { return (uint8_t)((s.raw_word >> 15) & 1U); }
static inline uint16_t sym_d1(ir_sym_word_t s) { return (uint16_t)((s.raw_word >> 16) & 0x7FFFU); }
static inline uint8_t  sym_l1(ir_sym_word_t s) { return (uint8_t)((s.raw_word >> 31) & 1U); }

/* Universal RMT v5 structural invariant checker */
static void assert_valid_rmt_stream(const ir_sym_word_t *syms, size_t count, const char *label)
{
    assert(count > 0 && count <= IR_AC_MAX_TX_SYMS);
    for (size_t i = 0; i < count; i++) {
        uint16_t d0 = sym_d0(syms[i]);
        uint16_t d1 = sym_d1(syms[i]);
        uint8_t  l0 = sym_l0(syms[i]);
        uint8_t  l1 = sym_l1(syms[i]);

        assert(d0 > 0 && d0 <= IR_RMT_MAX_DURATION_US);
        if (i + 1 < count) {
            /* Mid-frame duration1 MUST be non-zero so RMT does not stop early */
            if (d1 == 0 || d1 > IR_RMT_MAX_DURATION_US) {
                fprintf(stderr, "FAIL [%s] mid-frame sym[%zu]: d0=%u l0=%u d1=%u l1=%u\n",
                        label, i, d0, l0, d1, l1);
                assert(0);
            }
        } else {
            /* Final symbol MUST terminate LOW with duration1 == 0 */
            assert(l0 == 1);
            assert(l1 == 0 && d1 == 0);
        }
    }
}

static uint8_t decode_byte_lsb(const ir_sym_word_t *syms, uint16_t threshold_us)
{
    uint8_t val = 0;
    for (int b = 0; b < 8; b++) {
        assert(sym_l0(syms[b]) == 1 && sym_l1(syms[b]) == 0);
        if (sym_d1(syms[b]) > threshold_us) {
            val |= (uint8_t)(1U << b);
        }
    }
    return val;
}

static void test_space_gap_splitting(void)
{
    ir_sym_word_t buf[16];

    /* 35000 us (> 32767 us) -> 1 symbol of (17500, 0, 17500, 0) */
    size_t n = ir_append_space_gap(35000, buf, 16);
    assert(n == 1);
    assert(sym_l0(buf[0]) == 0 && sym_l1(buf[0]) == 0);
    assert(sym_d0(buf[0]) > 0 && sym_d0(buf[0]) <= IR_RMT_MAX_DURATION_US);
    assert(sym_d1(buf[0]) > 0 && sym_d1(buf[0]) <= IR_RMT_MAX_DURATION_US);
    assert((uint32_t)sym_d0(buf[0]) + (uint32_t)sym_d1(buf[0]) == 35000U);

    /* 80000 us (> 2 * 32767) -> 2 symbols summing to exactly 80000 us */
    n = ir_append_space_gap(80000, buf, 16);
    assert(n == 2);
    uint32_t total = 0;
    for (size_t i = 0; i < n; i++) {
        assert(sym_l0(buf[i]) == 0 && sym_l1(buf[i]) == 0);
        assert(sym_d0(buf[i]) > 0 && sym_d0(buf[i]) <= IR_RMT_MAX_DURATION_US);
        assert(sym_d1(buf[i]) > 0 && sym_d1(buf[i]) <= IR_RMT_MAX_DURATION_US);
        total += (uint32_t)sym_d0(buf[i]) + (uint32_t)sym_d1(buf[i]);
    }
    assert(total == 80000U);

    /* Edge case: 1 us -> both halves non-zero */
    n = ir_append_space_gap(1, buf, 16);
    assert(n == 1 && sym_d0(buf[0]) >= 1 && sym_d1(buf[0]) >= 1);

    printf("[PASS] test_space_gap_splitting\n");
}

static void test_registry(void)
{
    assert(ir_ac_proto_count() == 4);
    assert(strcmp(ir_ac_proto_name(0), "DAIKIN") == 0);
    assert(strcmp(ir_ac_proto_name(1), "PANASONIC") == 0);
    assert(strcmp(ir_ac_proto_name(2), "GREE") == 0);
    assert(strcmp(ir_ac_proto_name(3), "LG") == 0);
    assert(ir_ac_proto_find("DAIKIN") == 0);
    assert(ir_ac_proto_find("PANASONIC") == 1);
    assert(ir_ac_proto_find("GREE") == 2);
    assert(ir_ac_proto_find("LG") == 3);
    assert(ir_ac_proto_find("UNKNOWN") == -1);
    printf("[PASS] test_registry\n");
}

static void test_daikin(void)
{
    ac_state_t st = {
        .power_on = true,
        .temp_c = 25,
        .mode = AC_MODE_COOL,
        .fan = AC_FAN_AUTO,
        .swing_on = true,
        .proto = "DAIKIN",
    };
    ir_sym_word_t syms[IR_AC_MAX_TX_SYMS];
    size_t n = ir_ac_encode(&st, syms, IR_AC_MAX_TX_SYMS);
    /* Sec1(1+64+1+1=67) + Sec2(67) + Sec3(1+152+1=154) = 288 symbols */
    assert(n == 288);
    assert_valid_rmt_stream(syms, n, "DAIKIN_ON");

    /* Verify 35 ms inter-frame gap split after Sec1 footer (sym[65] + sym[66]) */
    assert(sym_l0(syms[65]) == 1 && sym_d0(syms[65]) == 428);
    assert(sym_l1(syms[65]) == 0 && sym_d1(syms[65]) == IR_RMT_MAX_DURATION_US);
    assert(sym_l0(syms[66]) == 0 && sym_l1(syms[66]) == 0);
    uint32_t gap1 = (uint32_t)sym_d1(syms[65]) + (uint32_t)sym_d0(syms[66]) + (uint32_t)sym_d1(syms[66]);
    assert(gap1 == 35000U);

    /* Decode Sec3 (starts at index 134: hdr at 134, 19 bytes at 135..286) */
    uint8_t sec3[19];
    for (int i = 0; i < 19; i++) {
        sec3[i] = decode_byte_lsb(&syms[135 + i * 8], 850);
    }
    assert(sec3[0] == 0x11 && sec3[1] == 0xDA && sec3[2] == 0x27);
    assert(sec3[5] == 0x39); /* COOL(3)<<4 | 0x08 | ON(1) */
    assert(sec3[6] == 50);   /* 25C * 2 */
    assert(sec3[8] == 0xAF); /* AUTO(0xA)<<4 | SWING_ON(0xF) */

    uint32_t sum = 0;
    for (int i = 0; i < 18; i++) sum += sec3[i];
    assert(sec3[18] == (uint8_t)(sum & 0xFFU));

    /* Power OFF & boundary temp clamp */
    st.power_on = false;
    st.temp_c = 10; /* clamps to 16 */
    st.swing_on = false;
    n = ir_ac_encode(&st, syms, IR_AC_MAX_TX_SYMS);
    assert(n == 288);
    assert_valid_rmt_stream(syms, n, "DAIKIN_OFF");
    assert(decode_byte_lsb(&syms[135 + 5 * 8], 850) == 0x38); /* power bit 0 */
    assert(decode_byte_lsb(&syms[135 + 6 * 8], 850) == 32);   /* 16C * 2 */
    assert(decode_byte_lsb(&syms[135 + 8 * 8], 850) == 0xA0); /* swing 0 */

    printf("[PASS] test_daikin (288 syms, 35ms gap split, checksum OK)\n");
}

static void test_panasonic(void)
{
    ac_state_t st = {
        .power_on = true,
        .temp_c = 24,
        .mode = AC_MODE_DRY,
        .fan = AC_FAN_MED,
        .swing_on = false,
        .proto = "PANASONIC",
    };
    ir_sym_word_t syms[IR_AC_MAX_TX_SYMS];
    size_t n = ir_ac_encode(&st, syms, IR_AC_MAX_TX_SYMS);
    /* Sec1(1+64+1=66) + Sec2(1+152+1=154) = 220 symbols */
    assert(n == 220);
    assert_valid_rmt_stream(syms, n, "PANASONIC");

    /* Verify Sec1 bytes + 10ms gap */
    uint8_t sec1[8];
    for (int i = 0; i < 8; i++) {
        sec1[i] = decode_byte_lsb(&syms[1 + i * 8], 860);
    }
    assert(sec1[0] == 0x02 && sec1[1] == 0x20 && sec1[2] == 0xE0 && sec1[7] == 0x06);
    assert(sym_d1(syms[65]) == 10000);

    /* Verify Sec2 bytes + IRremoteESP8266 0xF4 checksum equivalence */
    uint8_t sec2[19];
    for (int i = 0; i < 19; i++) {
        sec2[i] = decode_byte_lsb(&syms[67 + i * 8], 860);
    }
    assert(sec2[0] == 0x02 && sec2[1] == 0x20 && sec2[2] == 0xE0 && sec2[3] == 0x04);
    assert(sec2[5] == 0x29); /* DRY(2)<<4 | 0x08 | ON(1) */
    assert(sec2[6] == 48);   /* 24C << 1 */
    assert(sec2[8] == 0x51); /* MED(5)<<4 | SWING_OFF(1) */

    uint32_t sum_full = 0xF4;
    for (int i = 0; i < 8; i++) sum_full += sec1[i];
    for (int i = 0; i < 18; i++) sum_full += sec2[i];
    assert(sec2[18] == (uint8_t)(sum_full & 0xFFU));

    printf("[PASS] test_panasonic (220 syms, Kaseikyo 0xF4 checksum OK)\n");
}

static void test_gree(void)
{
    ac_state_t st = {
        .power_on = true,
        .temp_c = 26,
        .mode = AC_MODE_COOL,
        .fan = AC_FAN_HIGH,
        .swing_on = true,
        .proto = "GREE",
    };
    ir_sym_word_t syms[IR_AC_MAX_TX_SYMS];
    size_t n = ir_ac_encode(&st, syms, IR_AC_MAX_TX_SYMS);
    /* hdr(1) + 4B(32) + sep(3) + mid_gap(1) + 4B(32) + footer(1) = 70 */
    assert(n == 70);
    assert_valid_rmt_stream(syms, n, "GREE");

    /* Check 3-bit separator '0','1','0' at syms[33..35] & 20ms gap at syms[36] */
    assert(sym_d1(syms[33]) == 540);
    assert(sym_d1(syms[34]) == 1660);
    assert(sym_d1(syms[35]) == 540);
    assert(sym_d1(syms[36]) == 20000);

    uint8_t f[8];
    for (int i = 0; i < 4; i++) f[i] = decode_byte_lsb(&syms[1 + i * 8], 1100);
    for (int i = 0; i < 4; i++) f[4 + i] = decode_byte_lsb(&syms[37 + i * 8], 1100);

    assert(f[0] == (1U | 0x08U | (3U << 4) | 0x40U)); /* COOL|ON|HIGH|SWING */
    assert(f[1] == (26 - 16));
    assert(f[2] == 0x20 && f[3] == 0x50);
    uint8_t expected_chk = (uint8_t)(((f[0] & 0xF) + (f[1] & 0xF) + (f[2] & 0xF) + (f[3] & 0xF)
                                    + (f[4] >> 4) + (f[5] >> 4) + (f[6] >> 4) + 10U) & 0x0FU);
    assert((f[7] >> 4) == expected_chk);

    printf("[PASS] test_gree (70 syms, 010 sep + 20ms gap + nibble checksum OK)\n");
}

static void test_lg(void)
{
    ir_sym_word_t syms[IR_AC_MAX_TX_SYMS];

    /* Power OFF -> classic 0x88C0051 */
    ac_state_t st_off = {
        .power_on = false,
        .temp_c = 25,
        .mode = AC_MODE_COOL,
        .fan = AC_FAN_AUTO,
        .swing_on = false,
        .proto = "LG",
    };
    size_t n = ir_ac_encode(&st_off, syms, IR_AC_MAX_TX_SYMS);
    assert(n == 30);
    assert_valid_rmt_stream(syms, n, "LG_OFF");

    uint32_t code = 0;
    for (int i = 0; i < 28; i++) {
        code <<= 1;
        if (sym_d1(syms[1 + i]) > 1050) code |= 1U;
    }
    assert(code == 0x88C0051U);

    /* Power ON COOL 25C AUTO -> 0x8800A5 + checksum (0+0+A+5=F) -> 0x8800A5F */
    ac_state_t st_on = st_off;
    st_on.power_on = true;
    n = ir_ac_encode(&st_on, syms, IR_AC_MAX_TX_SYMS);
    assert(n == 30);
    assert_valid_rmt_stream(syms, n, "LG_ON");

    code = 0;
    for (int i = 0; i < 28; i++) {
        code <<= 1;
        if (sym_d1(syms[1 + i]) > 1050) code |= 1U;
    }
    assert((code >> 20) == 0x88U);
    assert(code == 0x8800A5FU);

    printf("[PASS] test_lg (30 syms, MSB 28-bit ON=0x8800A5F OFF=0x88C0051 OK)\n");
}

int main(void)
{
    test_space_gap_splitting();
    test_registry();
    test_daikin();
    test_panasonic();
    test_gree();
    test_lg();
    printf("ALL AC ENCODER UNIT TESTS PASSED!\n");
    return 0;
}
