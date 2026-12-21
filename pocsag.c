/*
 * POCS.APP - 3-Baud Auto-Detect POCSAG Decoder (512/1200/2400) for ICAP ABI v3
 * Runs on stock Icom IC-705 (E/J 1.40/1.41) & IC-9700 (E 1.50) via SQ6EMM ICAP.
 * Tested target (amateur): DAPNET 439.9875 MHz FM.
 * Credits: SQ6EMM (ICAP SDK & A/B bootloader), VA3BPF (Open705), Chertsey Radio Club.
 * SPDX-License-Identifier: MIT
 */
#include "icap.h"

void *memset(void *d, int c, size_t n) { unsigned char *p = d; while (n--) *p++ = (unsigned char)c; return d; }

#define AUDIO_FS 8000
#define POCSAG_SYNC     0x7CD215D8u
#define POCSAG_SYNC_INV 0x832DEA27u
#define POCSAG_IDLE     0x7A89C197u

struct poc_dec {
    int baud, synced, sync_inv, bit_cnt, word_idx, last_bit, in_msg, raw_n;
    uint32_t phase, shift, cur_ric, raw_w[28];
    uint8_t cur_func;
};

static uint32_t total_syncs, total_words, total_msgs;

static uint32_t bch_syndrome(uint32_t cw)
{
    uint32_t r = cw >> 1;
    for (int i = 30; i >= 10; i--)
        if (r & (1u << i)) r ^= 0x769u << (i - 10);
    return r & 0x3FFu;
}

static int bch_repair(uint32_t *cw)
{
    uint32_t s = bch_syndrome(*cw);
    if (s == 0) return 1;
    for (int i = 0; i < 31; i++) {
        uint32_t t = *cw ^ (1u << (i + 1));
        if (bch_syndrome(t) == 0) { *cw = t; return 1; }
    }
    return 0;
}

static void fmt_u32(char *dst, int *p, int max, uint32_t v)
{
    char tmp[12]; int n = 0;
    if (!v) tmp[n++] = '0';
    while (v && n < 11) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n > 0 && *p < max - 1) dst[(*p)++] = tmp[--n];
    dst[*p] = 0;
}

static void poc_flush(struct poc_dec *d)
{
    if (!d->in_msg || d->raw_n == 0) { d->in_msg = 0; d->raw_n = 0; return; }
    char msg[64];
    int ml = 0;
    uint32_t acc = 0; int ab = 0;
    for (int i = 0; i < d->raw_n && ml < 50; i++) {
        acc = (acc << 20) | (d->raw_w[i] & 0xFFFFFu);
        ab += 20;
        while (ab >= 7 && ml < 50) {
            ab -= 7;
            uint8_t raw = (uint8_t)((acc >> ab) & 0x7Fu);
            uint8_t ch = 0;
            for (int b = 0; b < 7; b++) ch |= (uint8_t)(((raw >> b) & 1u) << (6 - b));
            if (ch == 0x00 || ch == 0x03 || ch == 0x04) { ab = 0; break; }
            if (ch >= 0x20 && ch <= 0x7E) msg[ml++] = (char)ch;
        }
    }
    msg[ml] = 0;
    if (ml >= 2) {
        char out[96];
        int p = 0;
        out[p++] = 'R'; out[p++] = 'I'; out[p++] = 'C'; out[p++] = ' ';
        fmt_u32(out, &p, sizeof out, d->cur_ric);
        if (p < (int)sizeof(out) - 4) { out[p++] = ':'; out[p++] = ' '; }
        for (int i = 0; i < ml && p < (int)sizeof(out) - 1; i++) out[p++] = msg[i];
        out[p] = 0;
        icap_decode_out(out);
        total_msgs++;
    }
    d->in_msg = 0;
    d->raw_n = 0;
}

static void poc_word(struct poc_dec *d, uint32_t cw)
{
    if (cw == POCSAG_SYNC) { d->word_idx = 0; total_syncs++; return; }
    if (!bch_repair(&cw)) { if (d->word_idx >= 16) d->synced = 0; return; }
    total_words++;
    if (cw == POCSAG_IDLE) { poc_flush(d); return; }
    if ((cw & 0x80000000u) == 0) {
        poc_flush(d);
        uint32_t addr18 = (cw >> 13) & 0x3FFFFu;
        uint32_t frame = (uint32_t)(d->word_idx >> 1) & 7u;
        d->cur_ric = (addr18 << 3) | frame;
        d->cur_func = (uint8_t)((cw >> 11) & 3u);
        d->in_msg = 1;
        d->raw_n = 0;
    } else if (d->in_msg && d->raw_n < 28) {
        d->raw_w[d->raw_n++] = (cw >> 11) & 0xFFFFFu;
    }
}

static void poc_bit(struct poc_dec *d, int bit)
{
    d->shift = (d->shift << 1) | (uint32_t)(bit & 1);
    if (!d->synced) {
        if (__builtin_popcount(d->shift ^ POCSAG_SYNC) <= 1) {
            d->synced = 1; d->sync_inv = 0; d->bit_cnt = 0; d->word_idx = 0; total_syncs++;
        } else if (__builtin_popcount(d->shift ^ POCSAG_SYNC_INV) <= 1) {
            d->synced = 1; d->sync_inv = 1; d->bit_cnt = 0; d->word_idx = 0; total_syncs++;
        }
        return;
    }
    if (++d->bit_cnt == 32) {
        uint32_t cw = d->sync_inv ? ~d->shift : d->shift;
        d->bit_cnt = 0;
        poc_word(d, cw);
        if (++d->word_idx > 16) d->synced = 0;
    }
}

int app_main(const struct icap_svc *svc)
{
    icap_use(svc);
    icap_clear();
    icap_set_line(0, "POCSAG 512/1200/2400 AUTO");
    icap_set_line(1, "DAPNET: 439.9875 MHz FM");
    icap_set_line(2, "Mode: FM   Rate: 8000 Hz");

    static struct poc_dec dec[3] = { {512}, {1200}, {2400} };
    int16_t buf[256];
    int32_t dc = 0;
    uint32_t last_ui = 0;

    while (!icap_should_stop()) {
        int n = icap_audio_read(buf, 256);
        if (n <= 0) { icap_sleep_ms(10); continue; }
        for (int k = 0; k < n; k++) {
            int16_t s = buf[k];
            dc += (((int32_t)s << 8) - dc) >> 9;
            int bit = (s > (dc >> 8)) ? 1 : 0;
            for (int i = 0; i < 3; i++) {
                struct poc_dec *d = &dec[i];
                uint32_t step = ((uint32_t)d->baud << 16) / AUDIO_FS;
                if (bit != d->last_bit) {
                    d->last_bit = bit;
                    int32_t err = (int32_t)d->phase - 0x8000;
                    d->phase = (uint32_t)((int32_t)d->phase - (err >> 2));
                }
                d->phase += step;
                if (d->phase >= 0x10000u) {
                    d->phase -= 0x10000u;
                    poc_bit(d, bit);
                }
            }
        }
        uint32_t now = icap_ticks();
        if (now - last_ui >= 500) {
            last_ui = now;
            char st[48] = "S:"; int p = 2;
            fmt_u32(st, &p, sizeof st, total_syncs);
            st[p++] = ' '; st[p++] = 'W'; st[p++] = ':';
            fmt_u32(st, &p, sizeof st, total_words);
            st[p++] = ' '; st[p++] = 'M'; st[p++] = ':';
            fmt_u32(st, &p, sizeof st, total_msgs);
            icap_set_line(4, st);
        }
    }
    return 0;
}
