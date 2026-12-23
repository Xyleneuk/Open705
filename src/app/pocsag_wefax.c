/* POCSAG (512/1200/2400 baud, UK DAPNET 439.9875 MHz) and HF WEFAX
 * (120 LPM, 1500-2300 Hz USB, e.g. Northwood GYA 4610/8040/11087 kHz)
 * decoders running on Open705's 16 kHz receive audio stream. */
#include "pocsag_wefax.h"
#include "app_math.h"
#include "theme.h"
#include "radio.h"
#include "menu_ui.h"
#include "fat.h"
#include "remote.h"
#include "lib.h"

#define AUDIO_FS 16000

/* ============================================================================
 * 1. POCSAG DECODER (16 kHz FM audio -> 2-FSK -> BCH(31,21) -> 7-bit ASCII)
 * ============================================================================ */
#define POCSAG_SYNC     0x7CD215D8u
#define POCSAG_SYNC_INV 0x832DEA27u
#define POCSAG_IDLE     0x7A89C197u
#define POCSAG_MAX_MSGS 10
#define POCSAG_MSG_LEN  68
#define PAGER_MAX_CH    24
#define PAGER_MAGIC     0x50414731u     /* "PAG1" */

struct pocsag_msg {
    uint32_t ric;
    uint32_t hz;
    uint8_t func;
    uint8_t inv;
    uint16_t baud;
    char text[POCSAG_MSG_LEN];
};

struct pager_ch {
    uint32_t hz;
    uint16_t baud;
    uint8_t inv;
    uint8_t _pad;
    uint32_t syncs;
    uint32_t msgs;
    uint32_t last_ric;
};

struct pager_store {
    uint32_t magic;
    uint32_t count;
    struct pager_ch ch[PAGER_MAX_CH];
    uint8_t _pad[512 - 8 - PAGER_MAX_CH * sizeof(struct pager_ch)];
};

struct poc_dec {
    int baud;
    int last_bit;
    uint32_t phase;
    uint32_t shift;
    int synced;
    int sync_inv;
    int bit_cnt;
    int word_idx;
    uint32_t cur_ric;
    uint8_t cur_func;
    int in_msg;
    uint32_t raw_w[28];                 /* 28 x 20-bit raw payload words for auto ASCII/BCD */
    int raw_n;
    char buf[POCSAG_MSG_LEN];
    int buf_len;
};

static const uint32_t uk_pager_freqs[] = {
    153025000u, 153075000u, 153100000u, 153125000u, 153150000u,
    153175000u, 153200000u, 153225000u, 153250000u, 153275000u,
    153300000u, 153325000u, 153350000u, 153375000u, 153400000u,
    153425000u, 153450000u, 153475000u, 138000000u, 439987500u
};
#define UK_PAGER_N ((int)(sizeof uk_pager_freqs / sizeof uk_pager_freqs[0]))

/* Motorola FLEX 1600 bps 2-FSK decoder state (runs alongside POCSAG in AUTO!) */
#define FLEX_SYNC1_1600_2   0x78F35939u /* ~A1 (~0x870C) + ~B (~0xA6C6) */
#define FLEX_SYNC1_1600_2I  0x870CA6C6u /* inverted discriminator polarity */

static struct {
    int last_bit;
    uint32_t phase;
    uint32_t shift;
    int state;                          /* 0=hunt, 1=FIW, 2=sync2, 3=blocks */
    int inv;
    int bit_cnt;
    int blk_idx;                        /* 0..10 (11 blocks x 8 words = 88 words) */
    uint32_t fiw;
    uint32_t blk_w[8];
    uint32_t frame_w[88];
    volatile uint32_t frames;
    volatile uint8_t cur_cyc, cur_frm;
} flx;

static struct pager_store pagers __attribute__((aligned(4)));
static volatile int pagers_loaded, pagers_dirty;

static struct {
    volatile int active;
    volatile int baud;                  /* 0=AUTO (512+1200+2400), or fixed 512/1200/2400 */
    int32_t dc;                         /* Q8 DC tracker */
    struct poc_dec dec[3];              /* 0:512, 1:1200, 2:2400 */
    volatile uint32_t syncs, words, bad_words;
    volatile int last_baud, last_inv;
    struct pocsag_msg msgs[POCSAG_MAX_MSGS];
    volatile int msg_count;
    volatile uint32_t msg_seq;
    /* UK Pager Band Scanner */
    volatile int scanning;
    int scan_idx;
    uint32_t scan_next_ms;
    uint32_t scan_dwell_hits;
    int scan_extended;
    int saved_pick;
} poc;

static void pager_record_hit(uint32_t hz, int baud, int inv, int is_msg, uint32_t ric)
{
    if (!hz) return;
    int idx = -1;
    for (uint32_t i = 0; i < pagers.count && i < PAGER_MAX_CH; i++) {
        if (pagers.ch[i].hz == hz) { idx = (int)i; break; }
    }
    if (idx < 0) {
        if (pagers.count >= PAGER_MAX_CH) return;
        idx = (int)pagers.count++;
        memset(&pagers.ch[idx], 0, sizeof pagers.ch[idx]);
        pagers.ch[idx].hz = hz;
        pagers.ch[idx].baud = (uint16_t)baud;
        pagers.ch[idx].inv = (uint8_t)inv;
    }
    pagers.ch[idx].syncs++;
    if (is_msg) {
        pagers.ch[idx].msgs++;
        pagers.ch[idx].baud = (uint16_t)baud;
        pagers.ch[idx].inv = (uint8_t)inv;
        if (ric) pagers.ch[idx].last_ric = ric;
    } else if (pagers.ch[idx].msgs == 0) {
        pagers.ch[idx].baud = (uint16_t)baud;
        pagers.ch[idx].inv = (uint8_t)inv;
    }
    pagers.magic = PAGER_MAGIC;
    pagers_dirty = 1;
    poc.scan_dwell_hits++;
    poc.msg_seq++;
}

static uint32_t bch_syndrome(uint32_t cw)
{
    uint32_t reg = cw >> 1;             /* 31 bits */
    for (int i = 30; i >= 10; i--)
        if (reg & (1u << i))
            reg ^= (0x769u << (i - 10));
    return reg & 0x3FFu;
}

static int bch_repair(uint32_t *cw)
{
    uint32_t w = *cw;
    uint32_t syn = bch_syndrome(w);
    if (syn == 0)
        return 1;
    /* Try single-bit correction across the 31 BCH bits */
    for (int i = 1; i <= 31; i++) {
        uint32_t cand = w ^ (1u << i);
        if (bch_syndrome(cand) == 0) {
            *cw = cand;
            return 1;
        }
    }
    return 0;
}

static void pocsag_flush_msg(struct poc_dec *d)
{
    if (!d->in_msg || d->raw_n == 0) {
        d->in_msg = 0;
        d->raw_n = 0;
        return;
    }
    /* Decode raw 20-bit words as 7-bit ASCII first and score printability */
    char asc[POCSAG_MSG_LEN];
    int alen = 0, good = 0, bad = 0;
    uint32_t acc = 0;
    int ab = 0;
    for (int i = 0; i < d->raw_n; i++) {
        uint32_t data = d->raw_w[i];
        for (int b = 19; b >= 0; b--) {
            acc |= ((data >> b) & 1u) << ab;
            if (++ab == 7) {
                uint8_t ch = (uint8_t)(acc & 0x7Fu);
                acc = 0; ab = 0;
                if (ch == 0x00 || ch == 0x04) continue; /* NUL / EOT padding */
                if (ch >= 0x20 && ch <= 0x7E) {
                    good++;
                    if (alen < POCSAG_MSG_LEN - 1) asc[alen++] = (char)ch;
                } else if (ch == '\r' || ch == '\n') {
                    good++;
                    if (alen > 0 && alen < POCSAG_MSG_LEN - 1) asc[alen++] = ' ';
                } else {
                    bad++;
                }
            }
        }
    }
    asc[alen] = 0;

    /* Use 7-bit ASCII whenever >=85% printable (handles UK func=0 alphanumeric!),
     * otherwise fall back to 4-bit BCD numeric when func==0. */
    if (alen > 0 && (bad == 0 || good * 100 >= (good + bad) * 85 || d->cur_func != 0)) {
        memcpy(d->buf, asc, (size_t)(alen + 1));
        d->buf_len = alen;
    } else {
        static const char bcd[16] = "0123456789*U -][";
        int nlen = 0;
        for (int i = 0; i < d->raw_n && nlen < POCSAG_MSG_LEN - 1; i++) {
            uint32_t data = d->raw_w[i];
            for (int nib = 4; nib >= 0 && nlen < POCSAG_MSG_LEN - 1; nib--) {
                uint32_t v = (data >> (nib * 4)) & 0xFu;
                uint32_t r = ((v & 1u) << 3) | ((v & 2u) << 1) | ((v & 4u) >> 1) | ((v & 8u) >> 3);
                d->buf[nlen++] = bcd[r];
            }
        }
        while (nlen > 0 && d->buf[nlen - 1] == ' ') nlen--;
        d->buf[nlen] = 0;
        d->buf_len = nlen;
    }
    if (d->buf_len == 0) {
        d->in_msg = 0;
        d->raw_n = 0;
        return;
    }

    /* Shift older messages down */
    int n = poc.msg_count < POCSAG_MAX_MSGS ? poc.msg_count : POCSAG_MAX_MSGS - 1;
    for (int i = n; i > 0; i--)
        poc.msgs[i] = poc.msgs[i - 1];
    poc.msgs[0].ric = d->cur_ric;
    poc.msgs[0].hz = radio.hz;
    poc.msgs[0].func = d->cur_func;
    poc.msgs[0].inv = (uint8_t)d->sync_inv;
    poc.msgs[0].baud = (uint16_t)d->baud;
    memcpy(poc.msgs[0].text, d->buf, (size_t)(d->buf_len + 1));
    if (poc.msg_count < POCSAG_MAX_MSGS)
        poc.msg_count++;
    poc.last_baud = d->baud;
    poc.last_inv = d->sync_inv;
    pager_record_hit(radio.hz, d->baud, d->sync_inv, 1, d->cur_ric);
    d->in_msg = 0;
    d->raw_n = 0;
    d->buf_len = 0;
}

static void pocsag_word(struct poc_dec *d, uint32_t cw)
{
    if (cw == POCSAG_SYNC) {
        d->word_idx = 0;
        poc.syncs++;
        poc.last_baud = d->baud;
        poc.last_inv = d->sync_inv;
        return;
    }
    if (!bch_repair(&cw)) {
        poc.bad_words++;
        if (d->word_idx >= 16)
            d->synced = 0;
        return;
    }
    poc.words++;
    if (cw == POCSAG_IDLE) {
        pocsag_flush_msg(d);
        return;
    }
    if ((cw & 0x80000000u) == 0) {      /* Address codeword */
        pocsag_flush_msg(d);
        uint32_t addr18 = (cw >> 13) & 0x3FFFFu;
        uint32_t frame = (uint32_t)(d->word_idx >> 1) & 7u;
        d->cur_ric = (addr18 << 3) | frame;
        d->cur_func = (uint8_t)((cw >> 11) & 3u);
        d->in_msg = 1;
        d->raw_n = 0;
        d->buf_len = 0;
        pager_record_hit(radio.hz, d->baud, d->sync_inv, 0, d->cur_ric);
    } else if (d->in_msg) {             /* Message codeword: 20 payload bits */
        if (d->raw_n < 28)
            d->raw_w[d->raw_n++] = (cw >> 11) & 0xFFFFFu;
    }
}

static void pocsag_bit(struct poc_dec *d, int bit)
{
    d->shift = (d->shift << 1) | (uint32_t)(bit & 1);
    if (!d->synced) {
        if (__builtin_popcount(d->shift ^ POCSAG_SYNC) <= 1) {
            d->synced = 1;
            d->sync_inv = 0;
            d->bit_cnt = 0;
            d->word_idx = 0;
            poc.syncs++;
            poc.last_baud = d->baud;
            poc.last_inv = 0;
            pager_record_hit(radio.hz, d->baud, 0, 0, 0);
        } else if (__builtin_popcount(d->shift ^ POCSAG_SYNC_INV) <= 1) {
            d->synced = 1;
            d->sync_inv = 1;
            d->bit_cnt = 0;
            d->word_idx = 0;
            poc.syncs++;
            poc.last_baud = d->baud;
            poc.last_inv = 1;
            pager_record_hit(radio.hz, d->baud, 1, 0, 0);
        }
        return;
    }
    if (++d->bit_cnt == 32) {
        d->bit_cnt = 0;
        uint32_t w = d->sync_inv ? ~d->shift : d->shift;
        if (d->word_idx == 16) {
            if (__builtin_popcount(w ^ POCSAG_SYNC) <= 2) {
                d->word_idx = 0;
                poc.syncs++;
            } else {
                pocsag_flush_msg(d);
                d->synced = 0;
            }
        } else {
            pocsag_word(d, w);
            d->word_idx++;
        }
    }
}

static void pocsag_reset_decoders(void)
{
    static const int bauds[3] = { 512, 1200, 2400 };
    for (int i = 0; i < 3; i++) {
        memset(&poc.dec[i], 0, sizeof poc.dec[i]);
        poc.dec[i].baud = bauds[i];
    }
    memset(&flx, 0, sizeof flx);
}

/* ---- Motorola FLEX 1600/2-FSK BCH(31,21) & Frame Parser ---- */
static uint32_t rev32(uint32_t v)
{
    uint32_t r = 0;
    for (int i = 0; i < 32; i++) r = (r << 1) | ((v >> i) & 1u);
    return r;
}

static int flex_bch_repair(uint32_t *cw)
{
    uint32_t rev = rev32(*cw);
    if (!bch_repair(&rev))
        return 0;
    *cw = rev32(rev);
    return 1;
}

static void flex_push_msg(uint32_t capcode, const char *txt)
{
    if (!txt[0]) return;
    int n = poc.msg_count < POCSAG_MAX_MSGS ? poc.msg_count : POCSAG_MAX_MSGS - 1;
    for (int i = n; i > 0; i--)
        poc.msgs[i] = poc.msgs[i - 1];
    poc.msgs[0].ric = capcode;
    poc.msgs[0].hz = radio.hz;
    poc.msgs[0].func = 9;               /* 9 = FLEX */
    poc.msgs[0].inv = (uint8_t)flx.inv;
    poc.msgs[0].baud = 1600;
    m_strcopy(poc.msgs[0].text, txt, POCSAG_MSG_LEN);
    if (poc.msg_count < POCSAG_MAX_MSGS)
        poc.msg_count++;
    poc.last_baud = 1600;
    poc.last_inv = flx.inv;
    pager_record_hit(radio.hz, 1600, flx.inv, 1, capcode);
}

static void flex_parse_frame(void)
{
    uint32_t biw = flx.frame_w[0];
    if (!flex_bch_repair(&biw))
        return;
    int addr_start = (int)((biw >> 8) & 3u) + 1;
    int vec_start  = (int)((biw >> 10) & 0x3Fu);
    if (vec_start <= addr_start || vec_start >= 87)
        return;

    for (int i = addr_start; i < vec_start; i++) {
        uint32_t aw = flx.frame_w[i];
        if (!flex_bch_repair(&aw)) continue;
        uint32_t a21 = aw & 0x1FFFFFu;
        if (a21 == 0 || a21 == 0x1FFFFFu) continue;     /* idle */

        uint32_t cap = 0;
        int vi = vec_start + (i - addr_start);
        int is_long = (a21 <= 0x008000u || a21 >= 0x1E8000u);
        if (is_long) {
            if (i + 1 >= vec_start) break;
            uint32_t aw2 = flx.frame_w[i + 1];
            if (!flex_bch_repair(&aw2)) { i++; continue; }
            uint32_t b21 = (aw2 & 0x1FFFFFu) ^ 0x1FFFFFu;
            cap = b21 * 32768u + a21 + 2068480u;
            i++;                        /* long address consumes 2 words */
        } else {
            cap = a21 - 32768u;
        }
        if (vi >= 88) break;
        uint32_t vw = flx.frame_w[vi];
        if (!flex_bch_repair(&vw)) continue;

        int vtype = (int)((vw >> 4) & 7u);
        int mstart = (int)((vw >> 7) & 0x7Fu);
        if (vtype == 5) {               /* Alphanumeric FLEX message */
            int mlen = (int)((vw >> 14) & 0x7Fu);
            if (mstart < vec_start || mstart >= 88 || mlen < 2 || mstart + mlen > 88) continue;
            char txt[POCSAG_MSG_LEN];
            int tl = 0;
            for (int k = 1; k < mlen && (mstart + k) < 88 && tl < POCSAG_MSG_LEN - 1; k++) {
                uint32_t mw = flx.frame_w[mstart + k];
                if (mw == 0u || mw == 0xFFFFFFFFu) break; /* idle fill */
                if (!flex_bch_repair(&mw)) continue;
                int c0 = (k == 1) ? 1 : 0; /* skip signature byte in word 1 */
                for (int c = c0; c < 3 && tl < POCSAG_MSG_LEN - 1; c++) {
                    uint8_t ch = (uint8_t)((mw >> (c * 7)) & 0x7Fu);
                    if (ch == 0x03 || ch == 0x04 || ch == 0x00) break;
                    if (ch >= 0x20 && ch <= 0x7E) txt[tl++] = (char)ch;
                    else if ((ch == '\r' || ch == '\n') && tl > 0) txt[tl++] = ' ';
                }
            }
            txt[tl] = 0;
            if (tl >= 2) flex_push_msg(cap, txt);
        } else if (vtype == 3 || vtype == 4) {  /* Numeric FLEX message */
            int mlen = (int)((vw >> 14) & 7u) + 1;
            if (mstart < vec_start || mstart >= 88 || mstart + mlen > 88) continue;
            static const char nbcd[16] = "0123456789 U -][";
            char txt[POCSAG_MSG_LEN];
            int tl = 0, digits = 0, junk = 0;
            for (int k = 0; k < mlen && (mstart + k) < 88 && tl < POCSAG_MSG_LEN - 1; k++) {
                uint32_t mw = flx.frame_w[mstart + k];
                if (mw == 0u || mw == 0xFFFFFFFFu) break; /* idle fill - never message data! */
                if (!flex_bch_repair(&mw)) continue;
                int start_nib = (k == 0) ? 1 : 0;
                for (int nib = start_nib; nib < 5 && tl < POCSAG_MSG_LEN - 1; nib++) {
                    uint32_t v = (mw >> (nib * 4)) & 0xFu;
                    char ch = nbcd[v];
                    if (ch >= '0' && ch <= '9') digits++;
                    else if (ch == '[' || ch == ']' || ch == 'U') junk++;
                    txt[tl++] = ch;
                }
            }
            while (tl > 0 && txt[tl - 1] == ' ') tl--;
            txt[tl] = 0;
            if (tl >= 3 && digits >= 3 && junk * 4 < tl) flex_push_msg(cap, txt);
        }
    }
}

static void flex_bit(int raw_bit)
{
    flx.shift = (flx.shift << 1) | (uint32_t)(raw_bit & 1);
    if (flx.state == 0) {
        if (__builtin_popcount(flx.shift ^ FLEX_SYNC1_1600_2) <= 1) {
            flx.state = 1; flx.inv = 1; flx.bit_cnt = 0; flx.fiw = 0;
        } else if (__builtin_popcount(flx.shift ^ FLEX_SYNC1_1600_2I) <= 1) {
            flx.state = 1; flx.inv = 0; flx.bit_cnt = 0; flx.fiw = 0;
        }
        return;
    }
    uint32_t b = (uint32_t)(flx.inv ? (raw_bit ^ 1) : raw_bit) & 1u;
    if (flx.state == 1) {               /* 32-bit FIW (LSB-first) */
        flx.fiw |= b << flx.bit_cnt;
        if (++flx.bit_cnt == 32) {
            uint32_t f = flx.fiw;
            if (flex_bch_repair(&f)) {
                flx.cur_cyc = (uint8_t)((f >> 4) & 0x0Fu);
                flx.cur_frm = (uint8_t)((f >> 8) & 0x7Fu);
                flx.frames++;
                poc.syncs++;
                poc.words++;
                poc.last_baud = 1600;
                poc.last_inv = flx.inv;
                pager_record_hit(radio.hz, 1600, flx.inv, 0, 0);
                flx.state = 2;
                flx.bit_cnt = 0;
            } else {
                flx.state = 0;
            }
        }
    } else if (flx.state == 2) {        /* 40-bit Sync 2 (25 ms @ 1600 bps) */
        if (++flx.bit_cnt == 40) {
            flx.state = 3;
            flx.bit_cnt = 0;
            flx.blk_idx = 0;
            memset(flx.blk_w, 0, sizeof flx.blk_w);
        }
    } else if (flx.state == 3) {        /* 11 blocks x 8 words x 32 bits interleaved */
        int w = flx.bit_cnt & 7;
        int k = flx.bit_cnt >> 3;
        flx.blk_w[w] |= b << k;
        if (++flx.bit_cnt == 256) {
            for (int j = 0; j < 8; j++) {
                uint32_t cw = flx.blk_w[j];
                if (flex_bch_repair(&cw)) poc.words++;
                flx.frame_w[flx.blk_idx * 8 + j] = cw;
            }
            memset(flx.blk_w, 0, sizeof flx.blk_w);
            flx.bit_cnt = 0;
            if (++flx.blk_idx == 11) {
                flex_parse_frame();
                flx.state = 0;
            }
        }
    }
}

static void pocsag_sample(int16_t s)
{
    /* Slow DC tracker so discriminator offset doesn't bias slicing */
    poc.dc += (((int32_t)s << 8) - poc.dc) >> 9;
    int bit = (s > (poc.dc >> 8)) ? 1 : 0;

    /* 1. Parallel POCSAG 512 / 1200 / 2400 bps */
    for (int i = 0; i < 3; i++) {
        struct poc_dec *d = &poc.dec[i];
        if (poc.baud && poc.baud != d->baud)
            continue;
        uint32_t step = ((uint32_t)d->baud << 16) / AUDIO_FS;
        if (bit != d->last_bit) {
            d->last_bit = bit;
            /* Nudge phase toward half-bit (0x8000) for clean center sampling */
            int32_t err = (int32_t)d->phase - 0x8000;
            d->phase = (uint32_t)((int32_t)d->phase - (err >> 2));
        }
        d->phase += step;
        if (d->phase >= 0x10000u) {
            d->phase -= 0x10000u;
            pocsag_bit(d, bit);
        }
    }

    /* 2. Parallel Motorola FLEX 1600 bps 2-FSK (runs whenever AUTO or 1600!) */
    if (!poc.baud || poc.baud == 1600) {
        if (bit != flx.last_bit) {
            flx.last_bit = bit;
            int32_t err = (int32_t)flx.phase - 0x8000;
            flx.phase = (uint32_t)((int32_t)flx.phase - (err >> 2));
        }
        flx.phase += ((1600u << 16) / AUDIO_FS);
        if (flx.phase >= 0x10000u) {
            flx.phase -= 0x10000u;
            flex_bit(bit);
        }
    }
}

/* ============================================================================
 * 2. HF WEFAX DECODER (16 kHz USB -> 1900 Hz I/Q FM Discriminator ->
 *    400x150 live preview + full 400x500 8-bit BMP chart capture & SD/Web save)
 * ============================================================================ */
#define WF_W 400
#define WF_H 150
#define WF_FULL_H 1200                          /* 600 seconds (10 min) = full DWD chart */
#define WF_BMP_HDR (14 + 40 + 1024)             /* 8-bit greyscale BMP header */
#define WF_SAMPLES_PER_LINE (AUDIO_FS / 2)      /* 120 LPM = 2 lines/sec = 8000 samples */
#define WF_PI 3.14159265f

static uint16_t wf_buf[WF_W * WF_H];            /* RGB565 live preview canvas */
static uint8_t wf_bmp[WF_BMP_HDR + WF_W * WF_FULL_H] __attribute__((aligned(4)));

static struct {
    volatile int active;
    float ph, fi, fq, pi, pq, dacc;
    int pix_samples;
    int cur_x, cur_y, full_y;
    int shift_x;
    uint32_t col_sum[WF_W];                     /* auto-margin black-bar tracker */
    volatile int tone_hz;
    volatile uint32_t lines;
    volatile uint32_t dirty;
    volatile int want_save;
    volatile int save_auto;
    uint32_t save_seq;
    /* APT 300 Hz start / 450 Hz stop detector */
    int apt_prev, apt_edges, apt_samples;
    int apt_start_cnt, apt_stop_cnt;
    volatile int auto_on;
} wf;

static void wf_put_le16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wf_put_le32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

static uint32_t wf_build_bmp_hdr(int rows)
{
    if (rows < 16) rows = 16;
    if (rows > WF_FULL_H) rows = WF_FULL_H;
    uint32_t img_sz = (uint32_t)WF_W * (uint32_t)rows;
    uint32_t tot = WF_BMP_HDR + img_sz;
    memset(wf_bmp, 0, WF_BMP_HDR);
    wf_bmp[0] = 'B'; wf_bmp[1] = 'M';
    wf_put_le32(wf_bmp + 2, tot);
    wf_put_le32(wf_bmp + 10, WF_BMP_HDR);
    wf_put_le32(wf_bmp + 14, 40);               /* BITMAPINFOHEADER */
    wf_put_le32(wf_bmp + 18, WF_W);
    wf_put_le32(wf_bmp + 22, (uint32_t)(-rows));/* negative = top-down rows */
    wf_put_le16(wf_bmp + 26, 1);                /* planes */
    wf_put_le16(wf_bmp + 28, 8);                /* 8-bit greyscale */
    wf_put_le32(wf_bmp + 34, img_sz);
    wf_put_le32(wf_bmp + 46, 256);              /* palette entries */
    for (int i = 0; i < 256; i++) {
        uint8_t *e = wf_bmp + 54 + i * 4;
        e[0] = e[1] = e[2] = (uint8_t)i;
        e[3] = 0;
    }
    return tot;
}

const uint8_t *wefax_get_bmp(uint32_t *out_len)
{
    int rows = (wf.lines < WF_FULL_H) ? (int)wf.lines : WF_FULL_H;
    if (rows < 16) rows = WF_H;
    uint32_t tot = wf_build_bmp_hdr(rows);
    if (out_len) *out_len = tot;
    return wf_bmp;
}

/* Forward declarations for SD Card File Manager hooks in wefax_file_poll() */
static void sd_file_poll(void);

void wefax_file_poll(void)
{
    if (!ic705_dir)
        return;
    sd_file_poll();
    if (!pagers_loaded) {
        pagers_loaded = 1;
        struct pager_store tmp;
        uint32_t cl = 0, sz = 0;
        if (fat_find_in(ic705_dir, "PAGERS.BIN", 0, &cl, &sz) == 0 &&
            sz == sizeof tmp &&
            fat_load(cl, sz, (uint8_t *)&tmp, sizeof tmp) == 0 &&
            tmp.magic == PAGER_MAGIC && tmp.count <= PAGER_MAX_CH) {
            pagers = tmp;
            poc.msg_seq++;
        }
    }
    if (pagers_dirty) {
        pagers_dirty = 0;
        fat_write(ic705_dir, "PAGERS.BIN", (const uint8_t *)&pagers, sizeof pagers, 0x5B87, 0);
    }
    if (wf.want_save) {
        int is_auto = wf.save_auto;
        wf.want_save = 0;
        wf.save_auto = 0;
        int rows = (wf.lines < WF_FULL_H) ? (int)wf.lines : WF_FULL_H;
        if (rows < 16) rows = 16;
        uint32_t tot = wf_build_bmp_hdr(rows);
        fat_write(ic705_dir, "WEFAX.BMP", wf_bmp, tot, 0x5B87, 0);
        if (is_auto && rows >= 40) {
            char nm[16];
            uint32_t n = ++wf.save_seq;
            if (n > 999) n = 1;
            nm[0]='W'; nm[1]='E'; nm[2]='F'; nm[3]='A'; nm[4]='X';
            nm[5]=(char)('0' + (n / 100) % 10);
            nm[6]=(char)('0' + (n / 10) % 10);
            nm[7]=(char)('0' + n % 10);
            nm[8]='.'; nm[9]='B'; nm[10]='M'; nm[11]='P'; nm[12]=0;
            fat_write(ic705_dir, nm, wf_bmp, tot, 0x5B87, 0);
        }
    }
}

static uint16_t gray565(int v)
{
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    return (uint16_t)(((v >> 3) << 11) | ((v >> 2) << 5) | (v >> 3));
}

static void wefax_sample(int16_t s)
{
    /* Razor-sharp quadrature 1900 Hz I/Q FM discriminator (zero multi-pixel smear!) */
    float x = (float)s * (1.0f / 32768.0f);
    wf.ph += 2.0f * WF_PI * 1900.0f / (float)AUDIO_FS;
    if (wf.ph > 2.0f * WF_PI) wf.ph -= 2.0f * WF_PI;
    float ci = x * m_cosf(wf.ph);
    float cq = -x * m_sinf(wf.ph);
    wf.fi = 0.72f * wf.fi + 0.28f * ci;
    wf.fq = 0.72f * wf.fq + 0.28f * cq;

    float num = wf.fq * wf.pi - wf.fi * wf.pq;
    float den = wf.fi * wf.fi + wf.fq * wf.fq + 1e-6f;
    wf.pi = wf.fi;
    wf.pq = wf.fq;
    /* Instantaneous frequency offset in Hz (1500..2300 Hz -> -400..+400 Hz) */
    float df = (num / den) * ((float)AUDIO_FS / (2.0f * WF_PI));
    if (df < -600.0f) df = -600.0f;
    if (df >  600.0f) df =  600.0f;
    wf.dacc += df;

    /* APT 300 Hz start / 450 Hz stop tone detector on raw 8 kHz stream (zero aliasing!) */
    int hi = (df > 0.0f);
    if (hi != wf.apt_prev) {
        wf.apt_prev = hi;
        wf.apt_edges++;
    }

    if (++wf.pix_samples >= (WF_SAMPLES_PER_LINE / WF_W)) {
        float hz = 1900.0f + (wf.dacc / (float)wf.pix_samples);
        wf.dacc = 0.0f;
        wf.pix_samples = 0;
        /* Map 1500 Hz (black) .. 2300 Hz (white) with crisp contrast; guard against NaN/dropout */
        int lum;
        if (!(hz == hz) || hz < 800.0f || hz > 3200.0f || den < 1e-5f) {
            lum = 220; /* hold soft light grey on brief fade/dropout instead of black bar */
        } else {
            lum = (int)((hz - 1500.0f) * (255.0f / 800.0f));
            if (lum < 0) lum = 0;
            if (lum > 255) lum = 255;
            wf.tone_hz = (wf.tone_hz * 3 + (int)hz) / 4;
        }

        int raw_x = wf.cur_x;
        wf.col_sum[raw_x] = (wf.col_sum[raw_x] * 7u + (uint32_t)lum) / 8u;
        int px = (raw_x + wf.shift_x) % WF_W;
        wf_bmp[WF_BMP_HDR + wf.full_y * WF_W + px] = (uint8_t)lum;

        if (++wf.cur_x >= WF_W) {
            /* Edges per 0.5 s line: 300 Hz ~= 300 edges, 450 Hz ~= 450 edges */
            int e = wf.apt_edges;
            wf.apt_edges = 0;
            if (e >= 260 && e <= 340) {
                wf.apt_stop_cnt = 0;
                if (++wf.apt_start_cnt >= 4 && wf.lines > 20) {
                    /* New chart starting! Auto-reset cleanly */
                    wf.apt_start_cnt = 0;
                    wf.cur_y = wf.full_y = 0;
                    wf.lines = 0;
                    memset(wf_bmp + WF_BMP_HDR, 0, WF_W * WF_FULL_H);
                }
            } else if (e >= 410 && e <= 490) {
                wf.apt_start_cnt = 0;
                if (++wf.apt_stop_cnt >= 4 && wf.lines >= 40) {
                    /* Chart finished! Auto-save numbered WEFAXnnn.BMP */
                    wf.apt_stop_cnt = 0;
                    wf.save_auto = 1;
                    wf.want_save = 1;
                }
            } else {
                if (wf.apt_start_cnt > 0) wf.apt_start_cnt--;
                if (wf.apt_stop_cnt > 0) wf.apt_stop_cnt--;
            }

            wf.cur_x = 0;
            wf.lines++;
            /* Ring-buffer wrap in wf_bmp (ZERO memmove inside audio DMA callback!) */
            if (++wf.full_y >= WF_FULL_H)
                wf.full_y = 0;
            wf.dirty++;
        }
    }
}

void pocsag_wefax_audio(int16_t s)
{
    if (poc.active)
        pocsag_sample(s);
    if (wf.active)
        wefax_sample(s);
}

/* ============================================================================
 * 3. POCSAG UI PAGE + UK PAGER BAND SCANNER & SAVED CHANNEL MEMORY
 * ============================================================================ */
static lv_obj_t *poc_status, *poc_list, *poc_baud_lbl, *poc_scan_lbl, *poc_saved_lbl;
static uint32_t poc_shown_seq;

static lv_obj_t *small_btn(lv_obj_t *parent, int x, int y, int w, int h, const char *txt,
                           lv_event_cb_t cb, void *ud, lv_obj_t **lbl_out)
{
    lv_obj_t *b = ui_box(parent, x, y, w, h);
    ui_panel_style(b, 4, UI_KEY, UI_KEY_HI, UI_EDGE);
    lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, ud);
    lv_obj_t *l = ui_text(b, &ui_font_semi_12, UI_AMBER, txt);
    lv_obj_center(l);
    if (lbl_out)
        *lbl_out = l;
    return b;
}

static void on_poc_dapnet(lv_event_t *e)
{
    (void)e;
    poc.scanning = 0;
    if (poc_scan_lbl) lv_label_set_text(poc_scan_lbl, "SCAN UK");
    pocsag_reset_decoders();
    radio_request(439987500u, RADIO_FM);
}

static void on_poc_scan(lv_event_t *e)
{
    (void)e;
    poc.scanning ^= 1;
    if (poc.scanning) {
        poc.baud = 0;                   /* AUTO 512/1200/2400 + Normal/Inv */
        if (poc_baud_lbl) lv_label_set_text(poc_baud_lbl, "AUTO");
        poc.scan_idx = 0;
        poc.scan_dwell_hits = 0;
        poc.scan_extended = 0;
        pocsag_reset_decoders();
        radio_request(uk_pager_freqs[0], RADIO_FM);
        poc.scan_next_ms = lv_tick_get() + 12000u;
        if (poc_scan_lbl) lv_label_set_text(poc_scan_lbl, "STOP");
        menu_ui_note("UK Pager Scan: 20 ch (12s dwell)");
    } else {
        if (poc_scan_lbl) lv_label_set_text(poc_scan_lbl, "SCAN UK");
        menu_ui_note("UK Pager Scan Stopped");
    }
    poc.msg_seq++;
}

static void on_poc_saved(lv_event_t *e)
{
    (void)e;
    if (pagers.count == 0) {
        menu_ui_note("No saved pagers yet - tap SCAN UK!");
        return;
    }
    poc.scanning = 0;
    if (poc_scan_lbl) lv_label_set_text(poc_scan_lbl, "SCAN UK");
    if (poc.saved_pick >= (int)pagers.count) poc.saved_pick = 0;
    const struct pager_ch *c = &pagers.ch[poc.saved_pick];
    poc.saved_pick = (poc.saved_pick + 1) % (int)pagers.count;
    poc.baud = 0;
    if (poc_baud_lbl) lv_label_set_text(poc_baud_lbl, "AUTO");
    pocsag_reset_decoders();
    radio_request(c->hz, RADIO_FM);
    char note[48];
    lv_snprintf(note, sizeof note, "Saved: %lu.%04lu MHz (%u%c)",
                (unsigned long)(c->hz / 1000000), (unsigned long)(c->hz % 1000000 / 100),
                (unsigned)c->baud, c->inv ? 'I' : 'N');
    menu_ui_note(note);
}

static void on_poc_baud(lv_event_t *e)
{
    (void)e;
    poc.baud = poc.baud == 0 ? 1200 : poc.baud == 1200 ? 1600 : poc.baud == 1600 ? 512 : poc.baud == 512 ? 2400 : 0;
    pocsag_reset_decoders();
    if (poc_baud_lbl) {
        char t[16];
        if (!poc.baud) lv_snprintf(t, sizeof t, "AUTO");
        else if (poc.baud == 1600) lv_snprintf(t, sizeof t, "FLEX");
        else lv_snprintf(t, sizeof t, "%d bps", poc.baud);
        lv_label_set_text(poc_baud_lbl, t);
    }
}

static void on_poc_clear(lv_event_t *e)
{
    (void)e;
    poc.msg_count = 0;
    poc.syncs = poc.words = poc.bad_words = 0;
    poc.msg_seq++;
}

void pocsag_ui_open(lv_obj_t *parent)
{
    pocsag_reset_decoders();
    poc.active = 1;
    radio_want_audio = 1;
    poc_shown_seq = poc.msg_seq - 1;

    small_btn(parent,  12, 34, 86, 26, poc.scanning ? "STOP" : "SCAN UK", on_poc_scan, 0, &poc_scan_lbl);
    char sv[20];
    lv_snprintf(sv, sizeof sv, "SAVED (%lu)", (unsigned long)pagers.count);
    small_btn(parent, 104, 34, 92, 26, sv, on_poc_saved, 0, &poc_saved_lbl);
    char bt[16];
    if (!poc.baud) lv_snprintf(bt, sizeof bt, "AUTO");
    else lv_snprintf(bt, sizeof bt, "%d bps", poc.baud);
    small_btn(parent, 202, 34, 76, 26, bt, on_poc_baud, 0, &poc_baud_lbl);
    small_btn(parent, 284, 34, 114, 26, "DAPNET 439.9875", on_poc_dapnet, 0, 0);
    small_btn(parent, 404, 34, 64, 26, "CLEAR", on_poc_clear, 0, 0);

    poc_status = ui_text(parent, &ui_font_semi_12, UI_CYAN, "Listening...");
    lv_obj_set_pos(poc_status, 12, 66);

    lv_obj_t *box = ui_box(parent, 12, 86, 456, 174);
    ui_panel_style(box, 5, UI_BG0, UI_PANEL, UI_EDGE);
    poc_list = ui_text(box, &ui_font_semi_12, UI_FG,
                       "AUTO 512/1200/2400 bps (Normal + Inv) ready!\nTap SCAN UK to sweep 20 UK pager channels & save active freqs.");
    lv_obj_set_pos(poc_list, 8, 6);
    lv_obj_set_width(poc_list, 440);
    lv_label_set_long_mode(poc_list, LV_LABEL_LONG_WRAP);
}

void pocsag_ui_close(void)
{
    poc.active = 0;
    poc.scanning = 0;
    if (!wf.active)
        radio_want_audio = 0;
    poc_status = poc_list = poc_baud_lbl = poc_scan_lbl = poc_saved_lbl = 0;
}

void pocsag_ui_update(void)
{
    if (!poc_status || !poc_list)
        return;

    /* Advance UK Pager Band Scanner */
    if (poc.scanning) {
        uint32_t now = lv_tick_get();
        if (poc.scan_dwell_hits > 0) {
            poc.scan_dwell_hits = 0;
            /* Extend dwell ONCE (+10s, max 22s total) so continuous FLEX beacons never trap the scanner */
            if (!poc.scan_extended) {
                poc.scan_extended = 1;
                if ((int32_t)(poc.scan_next_ms - now) < 10000)
                    poc.scan_next_ms = now + 10000u;
            }
        }
        if ((int32_t)(now - poc.scan_next_ms) >= 0) {
            poc.scan_idx = (poc.scan_idx + 1) % UK_PAGER_N;
            poc.scan_extended = 0;
            poc.scan_dwell_hits = 0;
            pocsag_reset_decoders();
            radio_request(uk_pager_freqs[poc.scan_idx], RADIO_FM);
            poc.scan_next_ms = now + 12000u;
        }
    }

    if (poc_saved_lbl) {
        char sv[20];
        lv_snprintf(sv, sizeof sv, "SAVED (%lu)", (unsigned long)pagers.count);
        lv_label_set_text(poc_saved_lbl, sv);
    }

    int any_sync = poc.dec[0].synced || poc.dec[1].synced || poc.dec[2].synced || (flx.state > 0);
    char st[96];
    if (poc.scanning) {
        uint32_t rem = ((int32_t)(poc.scan_next_ms - lv_tick_get()) > 0)
                           ? (poc.scan_next_ms - lv_tick_get()) / 1000u : 0u;
        lv_snprintf(st, sizeof st, "%lu.%04lu FM | SCAN %d/%d (%lus) | found %lu | ok %lu",
                    (unsigned long)(radio.hz / 1000000), (unsigned long)(radio.hz % 1000000 / 100),
                    poc.scan_idx + 1, UK_PAGER_N, (unsigned long)rem,
                    (unsigned long)pagers.count, (unsigned long)poc.words);
    } else if (poc.last_baud == 1600) {
        lv_snprintf(st, sizeof st, "%lu.%04lu FM | FLEX 1600%c C%u/F%03u | frm %lu ok %lu",
                    (unsigned long)(radio.hz / 1000000), (unsigned long)(radio.hz % 1000000 / 100),
                    poc.last_inv ? 'I' : 'N',
                    (unsigned)flx.cur_cyc, (unsigned)flx.cur_frm,
                    (unsigned long)flx.frames, (unsigned long)poc.words);
    } else {
        lv_snprintf(st, sizeof st, "%lu.%04lu FM | %s %d%c | sync %lu ok %lu err %lu",
                    (unsigned long)(radio.hz / 1000000), (unsigned long)(radio.hz % 1000000 / 100),
                    any_sync ? "SYNC" : "IDLE",
                    poc.last_baud ? poc.last_baud : (poc.baud ? poc.baud : 1200),
                    poc.last_inv ? 'I' : 'N',
                    (unsigned long)poc.syncs, (unsigned long)poc.words, (unsigned long)poc.bad_words);
    }
    lv_label_set_text(poc_status, st);

    if (poc_shown_seq != poc.msg_seq) {
        poc_shown_seq = poc.msg_seq;
        static char out[1024];
        int p = 0;
        if (pagers.count > 0) {
            p += lv_snprintf(out + p, (size_t)((int)sizeof(out) - p), "SAVED CH: ");
            for (uint32_t i = 0; i < pagers.count && i < 6 && p < (int)sizeof(out) - 40; i++) {
                const struct pager_ch *c = &pagers.ch[i];
                p += lv_snprintf(out + p, (size_t)((int)sizeof(out) - p),
                                 "%s%s%lu.%04lu(%u%c:%lu)",
                                 i ? ", " : "",
                                 c->hz == radio.hz ? "*" : "",
                                 (unsigned long)(c->hz / 1000000),
                                 (unsigned long)(c->hz % 1000000 / 100),
                                 (unsigned)c->baud, c->inv ? 'I' : 'N',
                                 (unsigned long)c->syncs);
            }
            p += lv_snprintf(out + p, (size_t)((int)sizeof(out) - p), "\n");
        }
        if (poc.msg_count == 0) {
            p += lv_snprintf(out + p, (size_t)((int)sizeof(out) - p),
                             poc.scanning
                                 ? "Sweeping UK VHF 153 MHz + 138 MHz + 439.9875 DAPNET...\nActive channels auto-save to \\IC-705\\PAGERS.BIN with best baud."
                                 : (poc.last_baud == 1600 && flx.frames > 0)
                                     ? "FLEX 1600 locked on idle frames - waiting for a page burst...\n(Tap SAVED to jump to 153.3500 POCSAG or DAPNET 439.9875)"
                                     : "AUTO 512/1200/2400 POCSAG + FLEX 1600 ready!\nTap SCAN UK to sweep 20 UK pager channels & save active freqs.");
        } else {
            for (int i = 0; i < poc.msg_count && p < (int)sizeof(out) - 96; i++) {
                p += lv_snprintf(out + p, (size_t)((int)sizeof(out) - p),
                                 "[%07lu %u%c] %s\n",
                                 (unsigned long)poc.msgs[i].ric,
                                 (unsigned)poc.msgs[i].baud,
                                 poc.msgs[i].inv ? 'I' : 'N',
                                 poc.msgs[i].text);
            }
        }
        lv_label_set_text(poc_list, out);
    }
}

int pocsag_web_append_json(char *out, int pos, int max)
{
    pos += lv_snprintf(out + pos, (size_t)(max - pos),
                       "\"pocsag\":{\"open\":%d,\"scan\":%d,\"idx\":%d,\"total\":%d,\"syncs\":%lu,\"words\":%lu,\"found\":[",
                       poc.active ? 1 : 0, poc.scanning ? 1 : 0, poc.scan_idx + 1, UK_PAGER_N,
                       (unsigned long)poc.syncs, (unsigned long)poc.words);
    for (uint32_t i = 0; i < pagers.count && i < PAGER_MAX_CH && pos + 80 < max; i++) {
        const struct pager_ch *c = &pagers.ch[i];
        pos += lv_snprintf(out + pos, (size_t)(max - pos),
                           "%s{\"hz\":%lu,\"baud\":%u,\"inv\":%u,\"syncs\":%lu,\"msgs\":%lu,\"ric\":%lu}",
                           i ? "," : "", (unsigned long)c->hz, (unsigned)c->baud, (unsigned)c->inv,
                           (unsigned long)c->syncs, (unsigned long)c->msgs, (unsigned long)c->last_ric);
    }
    pos += lv_snprintf(out + pos, (size_t)(max - pos), "],\"msgs\":[");
    for (int i = 0; i < poc.msg_count && i < 6 && pos + 96 < max; i++) {
        const struct pocsag_msg *m = &poc.msgs[i];
        pos += lv_snprintf(out + pos, (size_t)(max - pos),
                           "%s{\"ric\":%lu,\"hz\":%lu,\"baud\":%u,\"inv\":%u,\"txt\":\"",
                           i ? "," : "", (unsigned long)m->ric, (unsigned long)m->hz,
                           (unsigned)m->baud, (unsigned)m->inv);
        for (const char *s = m->text; *s && pos + 8 < max; s++) {
            if (*s == '"' || *s == '\\') out[pos++] = '\\';
            if ((unsigned char)*s >= 0x20) out[pos++] = *s;
        }
        pos += lv_snprintf(out + pos, (size_t)(max - pos), "\"}");
    }
    pos += lv_snprintf(out + pos, (size_t)(max - pos), "]}");
    return pos;
}

/* ============================================================================
 * 4. HF WEFAX UI PAGE
 * ============================================================================ */
static lv_obj_t *wf_canvas, *wf_status;
static uint32_t wf_shown_dirty;

static void on_wf_freq(lv_event_t *e)
{
    uint32_t hz = (uint32_t)(uintptr_t)lv_event_get_user_data(e);
    radio_request(hz, RADIO_USB);
}

static void on_wf_clear(lv_event_t *e)
{
    (void)e;
    memset(wf_buf, 0, sizeof wf_buf);
    memset(wf_bmp + WF_BMP_HDR, 0, WF_W * WF_FULL_H);
    wf.cur_x = wf.cur_y = wf.full_y = 0;
    wf.lines = 0;
    wf.dirty++;
}

static void on_wf_shift(lv_event_t *e)
{
    (void)e;
    /* Auto-align darkest 16-px black margin bar to x=0, else nudge +25 px */
    uint32_t best = 0xFFFFFFFFu;
    int best_x = -1;
    for (int x = 0; x < WF_W; x++) {
        uint32_t s = 0;
        for (int k = 0; k < 16; k++) s += wf.col_sum[(x + k) % WF_W];
        if (s < best) { best = s; best_x = x; }
    }
    int want = (best_x >= 0) ? ((WF_W - best_x) % WF_W) : ((wf.shift_x + 25) % WF_W);
    if (want == wf.shift_x) want = (wf.shift_x + 25) % WF_W;
    wf.shift_x = want;
    menu_ui_note("WEFAX Margin Aligned");
}

static void on_wf_save(lv_event_t *e)
{
    (void)e;
    wf.want_save = 1;
    menu_ui_note("Saved \\IC-705\\WEFAX.BMP!");
}

void wefax_ui_open(lv_obj_t *parent)
{
    wf.active = 1;
    wf.tone_hz = 1900;
    radio_want_audio = 1;
    wf_shown_dirty = wf.dirty - 1;
    radio_request(3853100u, RADIO_USB);

    small_btn(parent,  12, 34, 74, 26, "3853 DWD", on_wf_freq, (void *)(uintptr_t)3853100u, 0);
    small_btn(parent,  90, 34, 74, 26, "4608 GYA", on_wf_freq, (void *)(uintptr_t)4608100u, 0);
    small_btn(parent, 168, 34, 74, 26, "7878 DWD", on_wf_freq, (void *)(uintptr_t)7878100u, 0);
    small_btn(parent, 246, 34, 68, 26, "PHASE",    on_wf_shift, 0, 0);
    small_btn(parent, 318, 34, 72, 26, "SAVE BMP", on_wf_save,  0, 0);
    small_btn(parent, 394, 34, 74, 26, "CLEAR",    on_wf_clear, 0, 0);

    wf_status = ui_text(parent, &ui_font_semi_12, UI_CYAN, "WEFAX 120 LPM...");
    lv_obj_set_pos(wf_status, 12, 66);

    lv_obj_t *frame = ui_box(parent, 36, 84, WF_W + 8, WF_H + 8);
    ui_panel_style(frame, 4, UI_BG0, UI_PANEL, UI_EDGE);
    wf_canvas = lv_canvas_create(frame);
    lv_canvas_set_buffer(wf_canvas, wf_buf, WF_W, WF_H, LV_COLOR_FORMAT_RGB565);
    lv_obj_set_pos(wf_canvas, 4, 4);
}

void wefax_ui_close(void)
{
    wf.active = 0;
    if (!poc.active)
        radio_want_audio = 0;
    wf_canvas = wf_status = 0;
}

void wefax_ui_update(void)
{
    if (!wf_status || !wf_canvas)
        return;
    static uint32_t last_lines = 0xFFFFFFFFu, last_hz = 0;
    static int last_tone = -1;
    if (last_lines != wf.lines || last_hz != radio.hz || last_tone != wf.tone_hz) {
        last_lines = wf.lines; last_hz = radio.hz; last_tone = wf.tone_hz;
        char st[80];
        lv_snprintf(st, sizeof st, "%lu.%03lu kHz USB | 120 LPM | %d Hz | lines %lu",
                    (unsigned long)(radio.hz / 1000), (unsigned long)(radio.hz % 1000),
                    wf.tone_hz, (unsigned long)wf.lines);
        lv_label_set_text(wf_status, st);
    }
    if (wf_shown_dirty != wf.dirty) {
        wf_shown_dirty = wf.dirty;
        /* Render latest WF_H rows from wf_bmp ring buffer on GUI task (scrolls UP once full!) */
        uint32_t total = wf.lines;
        int show = (total < WF_H) ? (int)total : WF_H;
        int cur_row = wf.full_y; /* next row being written (last completed row is cur_row - 1) */
        int start = (total < WF_H) ? 0 : ((cur_row - WF_H + WF_FULL_H) % WF_FULL_H);
        for (int y = 0; y < show; y++) {
            int sy = (start + y) % WF_FULL_H;
            const uint8_t *src = wf_bmp + WF_BMP_HDR + sy * WF_W;
            uint16_t *dst = wf_buf + y * WF_W;
            for (int x = 0; x < WF_W; x++)
                dst[x] = gray565(src[x]);
        }
        if (show < WF_H)
            memset(wf_buf + show * WF_W, 0, (size_t)((WF_H - show) * WF_W) * sizeof(uint16_t));
        lv_obj_invalidate(wf_canvas);
    }
}

/* ============================================================================
 * 5. SD CARD FILE MANAGER (SET -> SD Card: view & delete logs / pictures)
 * ============================================================================ */
#define SD_MAX_FILES 40
#define SD_ROWS      6

struct sd_item {
    char name[14];
    uint32_t size;
    uint8_t is_dir;
    uint8_t is_sys;
};

static struct {
    struct sd_item items[SD_MAX_FILES];
    int count;
    int sel, top;
    volatile int want_scan;
    volatile int want_del;
    char del_name[14];
    volatile uint32_t seq;
} sdm;

static lv_obj_t *sd_status, *sd_row[SD_ROWS], *sd_row_lbl[SD_ROWS];
static uint32_t sd_shown_seq;

static int sd_is_protected(const char *n)
{
    static const char *const prot[] = {
        "APP.BIN", "BOOT.BIN", "FPGA.BIN", "DSPPROG.BIN",
        "WIFI.TXT", "SETTINGS.BIN", "MEMS.BIN", "705E140.DAT"
    };
    for (int i = 0; i < (int)(sizeof prot / sizeof prot[0]); i++)
        if (!strcmp(n, prot[i])) return 1;
    return 0;
}

static void sd_dir_cb(const char *name, uint32_t size, int is_dir, void *ctx)
{
    (void)ctx;
    if (is_dir || sdm.count >= SD_MAX_FILES)
        return;
    struct sd_item *it = &sdm.items[sdm.count++];
    m_strcopy(it->name, name, sizeof it->name);
    it->size = size;
    it->is_dir = (uint8_t)is_dir;
    it->is_sys = (uint8_t)sd_is_protected(name);
}

static void sd_file_poll(void)
{
    if (sdm.want_del) {
        sdm.want_del = 0;
        if (sdm.del_name[0] && !sd_is_protected(sdm.del_name))
            fat_delete(ic705_dir, sdm.del_name);
        sdm.del_name[0] = 0;
        sdm.want_scan = 1;
    }
    if (sdm.want_scan) {
        sdm.want_scan = 0;
        sdm.count = 0;
        fat_dir(ic705_dir, sd_dir_cb, 0);
        if (sdm.sel >= sdm.count) sdm.sel = sdm.count > 0 ? sdm.count - 1 : 0;
        if (sdm.top > sdm.sel) sdm.top = sdm.sel;
        sdm.seq++;
    }
}

static void on_sd_row(lv_event_t *e)
{
    int idx = sdm.top + (int)(intptr_t)lv_event_get_user_data(e);
    if (idx >= 0 && idx < sdm.count) {
        sdm.sel = idx;
        sdm.seq++;
    }
}

static void on_sd_up(lv_event_t *e)
{
    (void)e;
    if (sdm.sel > 0) sdm.sel--;
    if (sdm.sel < sdm.top) sdm.top = sdm.sel;
    sdm.seq++;
}

static void on_sd_dn(lv_event_t *e)
{
    (void)e;
    if (sdm.sel + 1 < sdm.count) sdm.sel++;
    if (sdm.sel >= sdm.top + SD_ROWS) sdm.top = sdm.sel - SD_ROWS + 1;
    sdm.seq++;
}

static void on_sd_refresh(lv_event_t *e)
{
    (void)e;
    sdm.want_scan = 1;
}

static void on_sd_delete(lv_event_t *e)
{
    (void)e;
    if (sdm.count <= 0 || sdm.sel < 0 || sdm.sel >= sdm.count)
        return;
    const struct sd_item *it = &sdm.items[sdm.sel];
    if (it->is_sys) {
        menu_ui_note("System file protected!");
        return;
    }
    m_strcopy(sdm.del_name, it->name, sizeof sdm.del_name);
    sdm.want_del = 1;
    char msg[40];
    lv_snprintf(msg, sizeof msg, "Deleted %s", it->name);
    menu_ui_note(msg);
}

void sd_ui_open(lv_obj_t *parent)
{
    sdm.sel = sdm.top = 0;
    sdm.want_scan = 1;
    sd_shown_seq = sdm.seq - 1;

    small_btn(parent,  12, 34,  76, 26, "UP",      on_sd_up,      0, 0);
    small_btn(parent,  94, 34,  76, 26, "DOWN",    on_sd_dn,      0, 0);
    small_btn(parent, 176, 34,  96, 26, "REFRESH", on_sd_refresh, 0, 0);
    lv_obj_t *del = small_btn(parent, 278, 34, 110, 26, "DELETE FILE", on_sd_delete, 0, 0);
    lv_obj_set_style_border_color(del, ui_c(UI_RED), 0);

    sd_status = ui_text(parent, &ui_font_semi_12, UI_CYAN, "Reading \\IC-705\\ on SD...");
    lv_obj_set_pos(sd_status, 12, 65);

    lv_obj_t *box = ui_box(parent, 12, 84, 456, 158);
    ui_panel_style(box, 5, UI_BG0, UI_PANEL, UI_EDGE);
    for (int r = 0; r < SD_ROWS; r++) {
        sd_row[r] = ui_box(box, 4, 4 + r * 25, 448, 24);
        lv_obj_set_style_bg_color(sd_row[r], ui_c(UI_KEY_HI), 0);
        lv_obj_set_style_radius(sd_row[r], 3, 0);
        lv_obj_add_flag(sd_row[r], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(sd_row[r], on_sd_row, LV_EVENT_CLICKED, (void *)(intptr_t)r);
        sd_row_lbl[r] = ui_text(sd_row[r], &ui_font_semi_12, UI_FG, "");
        lv_obj_set_pos(sd_row_lbl[r], 6, 4);
    }
}

void sd_ui_close(void)
{
    sd_status = 0;
    for (int r = 0; r < SD_ROWS; r++) sd_row[r] = sd_row_lbl[r] = 0;
}

void sd_ui_update(void)
{
    if (!sd_status || sd_shown_seq == sdm.seq)
        return;
    sd_shown_seq = sdm.seq;
    char st[64];
    lv_snprintf(st, sizeof st, "\\IC-705\\  |  %d files  (tap a file + DELETE to remove)", sdm.count);
    lv_label_set_text(sd_status, st);
    for (int r = 0; r < SD_ROWS; r++) {
        int i = sdm.top + r;
        if (i < sdm.count) {
            const struct sd_item *it = &sdm.items[i];
            char line[64];
            if (it->size >= 1024u)
                lv_snprintf(line, sizeof line, "%-14s  %6lu KB  %s",
                            it->name, (unsigned long)((it->size + 512u) / 1024u),
                            it->is_sys ? "[SYS PROTECTED]" : "[LOG/DATA]");
            else
                lv_snprintf(line, sizeof line, "%-14s  %6lu B   %s",
                            it->name, (unsigned long)it->size,
                            it->is_sys ? "[SYS PROTECTED]" : "[LOG/DATA]");
            lv_label_set_text(sd_row_lbl[r], line);
            lv_obj_set_style_text_color(sd_row_lbl[r], ui_c(it->is_sys ? UI_DIM : UI_FG), 0);
            lv_obj_set_style_bg_opa(sd_row[r], i == sdm.sel ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        } else {
            lv_label_set_text(sd_row_lbl[r], "");
            lv_obj_set_style_bg_opa(sd_row[r], LV_OPA_TRANSP, 0);
        }
    }
}
