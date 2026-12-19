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
#define POCSAG_SYNC 0x7CD215D8u
#define POCSAG_IDLE 0x7A89C197u
#define POCSAG_MAX_MSGS 10
#define POCSAG_MSG_LEN  68

struct pocsag_msg {
    uint32_t ric;
    uint8_t func;
    uint16_t baud;
    char text[POCSAG_MSG_LEN];
};

static struct {
    volatile int active;
    volatile int baud;                  /* 512, 1200, 2400 */
    volatile int invert;                /* 0 normal, 1 inverted */
    int32_t dc;                         /* Q8 DC tracker */
    int last_bit;
    uint32_t phase;                     /* Q16 bit phase */
    uint32_t shift;
    int synced;
    int bit_cnt;
    int word_idx;                       /* 0..15 inside a batch */
    uint32_t cur_ric;
    uint8_t cur_func;
    int in_msg;
    uint32_t acc;
    int acc_bits;
    char buf[POCSAG_MSG_LEN];
    int buf_len;
    volatile uint32_t syncs, words, bad_words;
    struct pocsag_msg msgs[POCSAG_MAX_MSGS];
    volatile int msg_count;
    volatile uint32_t msg_seq;
} poc;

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

static void pocsag_flush_msg(void)
{
    if (!poc.in_msg || poc.buf_len == 0) {
        poc.in_msg = 0;
        poc.buf_len = 0;
        return;
    }
    poc.buf[poc.buf_len] = 0;
    /* Shift older messages down */
    int n = poc.msg_count < POCSAG_MAX_MSGS ? poc.msg_count : POCSAG_MAX_MSGS - 1;
    for (int i = n; i > 0; i--)
        poc.msgs[i] = poc.msgs[i - 1];
    poc.msgs[0].ric = poc.cur_ric;
    poc.msgs[0].func = poc.cur_func;
    poc.msgs[0].baud = (uint16_t)poc.baud;
    memcpy(poc.msgs[0].text, poc.buf, (size_t)(poc.buf_len + 1));
    if (poc.msg_count < POCSAG_MAX_MSGS)
        poc.msg_count++;
    poc.msg_seq++;
    poc.in_msg = 0;
    poc.buf_len = 0;
    poc.acc = 0;
    poc.acc_bits = 0;
}

static void pocsag_word(uint32_t cw)
{
    if (cw == POCSAG_SYNC) {
        poc.word_idx = 0;
        poc.syncs++;
        return;
    }
    if (!bch_repair(&cw)) {
        poc.bad_words++;
        if (poc.word_idx >= 16)
            poc.synced = 0;
        return;
    }
    poc.words++;
    if (cw == POCSAG_IDLE) {
        pocsag_flush_msg();
        return;
    }
    if ((cw & 0x80000000u) == 0) {      /* Address codeword */
        pocsag_flush_msg();
        uint32_t addr18 = (cw >> 13) & 0x3FFFFu;
        uint32_t frame = (uint32_t)(poc.word_idx >> 1) & 7u;
        poc.cur_ric = (addr18 << 3) | frame;
        poc.cur_func = (uint8_t)((cw >> 11) & 3u);
        poc.in_msg = 1;
        poc.buf_len = 0;
        poc.acc = 0;
        poc.acc_bits = 0;
    } else if (poc.in_msg) {            /* Message codeword: 20 payload bits */
        uint32_t data = (cw >> 11) & 0xFFFFFu;
        for (int b = 19; b >= 0; b--) {
            poc.acc |= ((data >> b) & 1u) << poc.acc_bits;
            poc.acc_bits++;
            if (poc.acc_bits == 7) {
                char ch = (char)(poc.acc & 0x7Fu);
                poc.acc = 0;
                poc.acc_bits = 0;
                if (ch >= 0x20 && ch <= 0x7E) {
                    if (poc.buf_len < POCSAG_MSG_LEN - 1)
                        poc.buf[poc.buf_len++] = ch;
                } else if (ch == '\r' || ch == '\n') {
                    if (poc.buf_len > 0 && poc.buf_len < POCSAG_MSG_LEN - 1)
                        poc.buf[poc.buf_len++] = ' ';
                }
            }
        }
    }
}

static void pocsag_bit(int bit)
{
    poc.shift = (poc.shift << 1) | (uint32_t)(bit & 1);
    if (!poc.synced) {
        uint32_t diff = poc.shift ^ POCSAG_SYNC;
        if (__builtin_popcount(diff) <= 1) {
            poc.synced = 1;
            poc.bit_cnt = 0;
            poc.word_idx = 0;
            poc.syncs++;
        }
        return;
    }
    if (++poc.bit_cnt == 32) {
        poc.bit_cnt = 0;
        if (poc.word_idx == 16) {
            uint32_t diff = poc.shift ^ POCSAG_SYNC;
            if (__builtin_popcount(diff) <= 2) {
                poc.word_idx = 0;
                poc.syncs++;
            } else {
                pocsag_flush_msg();
                poc.synced = 0;
            }
        } else {
            pocsag_word(poc.shift);
            poc.word_idx++;
        }
    }
}

static void pocsag_sample(int16_t s)
{
    /* Slow DC tracker so discriminator offset doesn't bias slicing */
    poc.dc += (((int32_t)s << 8) - poc.dc) >> 9;
    int bit = (s > (poc.dc >> 8)) ? 1 : 0;
    if (poc.invert)
        bit ^= 1;

    uint32_t step = ((uint32_t)poc.baud << 16) / AUDIO_FS;
    if (bit != poc.last_bit) {
        poc.last_bit = bit;
        /* Nudge phase toward half-bit (0x8000) for clean center sampling */
        int32_t err = (int32_t)poc.phase - 0x8000;
        poc.phase = (uint32_t)((int32_t)poc.phase - (err >> 2));
    }
    poc.phase += step;
    if (poc.phase >= 0x10000u) {
        poc.phase -= 0x10000u;
        pocsag_bit(bit);
    }
}

/* ============================================================================
 * 2. HF WEFAX DECODER (16 kHz USB -> 1900 Hz I/Q FM Discriminator ->
 *    400x150 live preview + full 400x500 8-bit BMP chart capture & SD/Web save)
 * ============================================================================ */
#define WF_W 400
#define WF_H 150
#define WF_FULL_H 500                           /* 250 seconds = full weather fax chart */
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
    uint32_t tot = wf_build_bmp_hdr(wf.full_y > 0 ? wf.full_y : WF_H);
    if (out_len) *out_len = tot;
    return wf_bmp;
}

void wefax_file_poll(void)
{
    if (!wf.want_save || !ic705_dir)
        return;
    wf.want_save = 0;
    uint32_t tot = wf_build_bmp_hdr(wf.full_y > 0 ? wf.full_y : WF_H);
    fat_write(ic705_dir, "WEFAX.BMP", wf_bmp, tot, 0x5B87, 0);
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

    if (++wf.pix_samples >= (WF_SAMPLES_PER_LINE / WF_W)) {
        float hz = 1900.0f + (wf.dacc / (float)wf.pix_samples);
        wf.dacc = 0.0f;
        wf.pix_samples = 0;
        wf.tone_hz = (wf.tone_hz * 3 + (int)hz) / 4;

        /* Map 1500 Hz (black) .. 2300 Hz (white) with crisp contrast */
        int lum = (int)((hz - 1500.0f) * (255.0f / 800.0f));
        if (lum < 0) lum = 0;
        if (lum > 255) lum = 255;

        int raw_x = wf.cur_x;
        wf.col_sum[raw_x] = (wf.col_sum[raw_x] * 7u + (uint32_t)lum) / 8u;
        int px = (raw_x + wf.shift_x) % WF_W;
        wf_buf[wf.cur_y * WF_W + px] = gray565(lum);
        if (wf.full_y < WF_FULL_H)
            wf_bmp[WF_BMP_HDR + wf.full_y * WF_W + px] = (uint8_t)lum;

        if (++wf.cur_x >= WF_W) {
            wf.cur_x = 0;
            wf.lines++;
            if (wf.full_y < WF_FULL_H) {
                wf.full_y++;
            } else {
                memmove(wf_bmp + WF_BMP_HDR, wf_bmp + WF_BMP_HDR + WF_W,
                        (size_t)(WF_W * (WF_FULL_H - 1)));
            }
            if (++wf.cur_y >= WF_H) {
                memmove(wf_buf, wf_buf + WF_W, (size_t)(WF_W * (WF_H - 1)) * sizeof(uint16_t));
                wf.cur_y = WF_H - 1;
            }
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
 * 3. POCSAG UI PAGE
 * ============================================================================ */
static lv_obj_t *poc_status, *poc_list, *poc_baud_lbl, *poc_inv_lbl;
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

static void on_poc_dapnet(lv_event_t *e) { (void)e; radio_request(439987500u, RADIO_FM); }

static void on_poc_baud(lv_event_t *e)
{
    (void)e;
    poc.baud = poc.baud == 1200 ? 512 : poc.baud == 512 ? 2400 : 1200;
    poc.synced = 0;
    if (poc_baud_lbl) {
        char t[16];
        lv_snprintf(t, sizeof t, "%d bps", poc.baud);
        lv_label_set_text(poc_baud_lbl, t);
    }
}

static void on_poc_inv(lv_event_t *e)
{
    (void)e;
    poc.invert ^= 1;
    poc.synced = 0;
    if (poc_inv_lbl)
        lv_label_set_text(poc_inv_lbl, poc.invert ? "INV: ON" : "INV: OFF");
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
    if (!poc.baud)
        poc.baud = 1200;
    poc.active = 1;
    radio_want_audio = 1;
    poc_shown_seq = poc.msg_seq - 1;

    small_btn(parent, 12,  34, 118, 26, "DAPNET 439.9875", on_poc_dapnet, 0, 0);
    char bt[16];
    lv_snprintf(bt, sizeof bt, "%d bps", poc.baud);
    small_btn(parent, 136, 34, 78,  26, bt, on_poc_baud, 0, &poc_baud_lbl);
    small_btn(parent, 220, 34, 72,  26, poc.invert ? "INV: ON" : "INV: OFF", on_poc_inv, 0, &poc_inv_lbl);
    small_btn(parent, 298, 34, 62,  26, "CLEAR", on_poc_clear, 0, 0);

    poc_status = ui_text(parent, &ui_font_semi_12, UI_CYAN, "Listening...");
    lv_obj_set_pos(poc_status, 12, 66);

    lv_obj_t *box = ui_box(parent, 12, 86, 456, 174);
    ui_panel_style(box, 5, UI_BG0, UI_PANEL, UI_EDGE);
    poc_list = ui_text(box, &ui_font_semi_12, UI_FG,
                       "Waiting for POCSAG frames...\nTip: Tap DAPNET 439.9875 (1200 bps).");
    lv_obj_set_pos(poc_list, 8, 6);
    lv_obj_set_width(poc_list, 440);
    lv_label_set_long_mode(poc_list, LV_LABEL_LONG_WRAP);
}

void pocsag_ui_close(void)
{
    poc.active = 0;
    if (!wf.active)
        radio_want_audio = 0;
    poc_status = poc_list = poc_baud_lbl = poc_inv_lbl = 0;
}

void pocsag_ui_update(void)
{
    if (!poc_status || !poc_list)
        return;
    char st[80];
    lv_snprintf(st, sizeof st, "%lu.%04lu MHz  |  %s  |  sync %lu  ok %lu  err %lu",
                (unsigned long)(radio.hz / 1000000), (unsigned long)(radio.hz % 1000000 / 100),
                poc.synced ? "SYNC" : "IDLE",
                (unsigned long)poc.syncs, (unsigned long)poc.words, (unsigned long)poc.bad_words);
    lv_label_set_text(poc_status, st);

    if (poc_shown_seq != poc.msg_seq) {
        poc_shown_seq = poc.msg_seq;
        if (poc.msg_count == 0) {
            lv_label_set_text(poc_list,
                              "Waiting for POCSAG frames...\nTip: Tap DAPNET 439.9875 (1200 bps).");
            return;
        }
        static char out[900];
        int p = 0;
        for (int i = 0; i < poc.msg_count && p < (int)sizeof(out) - 96; i++) {
            p += lv_snprintf(out + p, (size_t)((int)sizeof(out) - p),
                             "[%07lu] %s\n", (unsigned long)poc.msgs[i].ric, poc.msgs[i].text);
        }
        lv_label_set_text(poc_list, out);
    }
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
    char st[80];
    lv_snprintf(st, sizeof st, "%lu.%03lu kHz USB  |  120 LPM  |  tone %d Hz  |  lines %lu",
                (unsigned long)(radio.hz / 1000), (unsigned long)(radio.hz % 1000),
                wf.tone_hz, (unsigned long)wf.lines);
    lv_label_set_text(wf_status, st);
    if (wf_shown_dirty != wf.dirty) {
        wf_shown_dirty = wf.dirty;
        lv_obj_invalidate(wf_canvas);
    }
}
