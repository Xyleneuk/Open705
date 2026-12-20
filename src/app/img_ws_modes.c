/* Phase 3 Image & Weak-Signal Modes (Docked Pro UI, 480x166 under big VFO):
 * - SSTV: Side-by-side RX Canvas (144x108) + TX Test Card Preview (120x90) + 6 Modes
 * - D-STAR Picture / SSDV Slow-Data Sender (\IC-705\PICTURE.JPG or built-in)
 * - FT8 / FT4 / JS8Call: Slot A/B progress bar, Country Flag RX rows, Tap-to-QSO,
 *   and automatic ADIF logging to \IC-705\QSOLOG.ADI */
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "app_math.h"
#include "img_ws_modes.h"
#include "theme.h"
#include "radio.h"
#include "gps.h"
#include "settings.h"
#include "fat.h"
#include "remote.h"
#include "menu_ui.h"
#include "../modes/ft8_engine.h"

#define cosf   m_cosf
#define sinf   m_sinf
#define atan2f m_atan2f
#define fabsf  m_fabsf

#define FS_AUD 16000.0f
#define PI_F   3.14159265f

static uint16_t mk565(uint8_t r, uint8_t g, uint8_t b)
{
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

static void mk_btn(lv_obj_t *p, int x, int y, int w, int h, const char *t, lv_event_cb_t cb)
{
    lv_obj_t *b = ui_box(p, x, y, w, h);
    ui_tile_style(b, UI_TILE_NORMAL);
    lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *l = ui_text(b, &ui_font_semi_12, UI_FG, t);
    lv_obj_center(l);
}

/* ============================================================================
 * 1. SSTV PRO UI: Side-by-Side RX (144x108) + TX Card Preview (120x90) + 6 Modes
 * ============================================================================ */
#define SSTV_W  144
#define SSTV_H  108
#define TXP_W   120
#define TXP_H    90

static uint16_t sstv_fb[SSTV_W * SSTV_H];
static uint16_t sstv_tx_prev[TXP_W * TXP_H];
static lv_obj_t *ss_canvas, *ss_tx_canvas, *ss_info, *ss_tx_lbl;
static volatile int ss_open;
static int ss_mode;                     /* 0:Robot36 (colour) - the only mode for now */
static int ss_armed = 1, ss_rx_active, ss_ldr_cnt;
static int ss_x, ss_y, ss_dirty;
static float ss_ph, ss_i1, ss_q1, ss_i, ss_q, ss_pi, ss_pq, ss_freq, ss_pwr;
/* Robot 36 RX state: 0 wait leader, 1 wait VIS start bit, 2 skip VIS, 3 image */
static int ss_state, ss_cnt, ss_low, ss_lpos, ss_line, ss_locked, ss_have_v;
static float ss_yacc[SSTV_W], ss_cacc[SSTV_W], ss_sep_acc;
static uint16_t ss_yn[SSTV_W], ss_cn[SSTV_W];
static int ss_sep_n;
static uint8_t ss_prev_y[SSTV_W], ss_prev_v[SSTV_W];
static int tx_card_idx;                 /* shared scrollable picture index for SSTV & SSDV */

static const char *const sstv_names[6] = {
    "Robot 36", "Martin M1", "Martin M2", "Scottie S1", "Scottie S2", "PD 120"
};

static void sstv_draw_tx_preview_idx(int idx, const char *fname, uint32_t fsize)
{
    (void)fname; (void)fsize;
    if ((idx & 1) == 0) {
        /* Card 0: SMPTE Colour Bars Test Card */
        static const uint8_t bars[7][3] = {
            {235,235,235}, {235,235,16}, {16,235,235}, {16,235,16},
            {235,16,235},  {235,16,16},  {16,16,235}
        };
        for (int y = 0; y < TXP_H; y++) {
            for (int x = 0; x < TXP_W; x++) {
                uint16_t c;
                if (y < 54) {
                    int b = (x * 7) / TXP_W; if (b > 6) b = 6;
                    c = mk565(bars[b][0], bars[b][1], bars[b][2]);
                } else if (y < 57) c = mk565(64, 206, 236);
                else c = mk565(12, 24, 44);
                sstv_tx_prev[y * TXP_W + x] = c;
            }
        }
    } else {
        /* Card 1: Chertsey Radio Club Deep-Blue Grid + Amber Radar Target Card */
        int cx = TXP_W / 2, cy = 32;
        for (int y = 0; y < TXP_H; y++) {
            for (int x = 0; x < TXP_W; x++) {
                uint16_t c = mk565(8, 22, 48);
                if (y >= 56) c = mk565(18, 34, 22);
                else if ((x % 15 == 0) || (y % 15 == 0)) c = mk565(20, 62, 110);
                int dx = x - cx, dy = y - cy;
                int d2 = dx * dx + dy * dy;
                if (d2 > 360 && d2 < 460) c = mk565(255, 190, 40);
                if (d2 < 64) c = mk565(64, 220, 140);
                sstv_tx_prev[y * TXP_W + x] = c;
            }
        }
    }
    if (ss_tx_canvas) lv_obj_invalidate(ss_tx_canvas);
}

static void sstv_draw_tx_preview(void)
{
    sstv_draw_tx_preview_idx(tx_card_idx, NULL, 0);
}

static void sstv_line_reset(void)
{
    memset(ss_yacc, 0, sizeof ss_yacc); memset(ss_yn, 0, sizeof ss_yn);
    memset(ss_cacc, 0, sizeof ss_cacc); memset(ss_cn, 0, sizeof ss_cn);
    ss_sep_acc = 0.0f; ss_sep_n = 0;
}

static int ss_lvl(float acc, int n)
{
    if (!n) return 128;
    int v = (int)(((acc / (float)n) - 1500.0f) * (255.0f / 800.0f));
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

static uint16_t ss_yuv(int y, int u, int v)
{
    int r = y + ((359 * (v - 128)) >> 8);
    int g = y - ((88 * (u - 128) + 183 * (v - 128)) >> 8);
    int b = y + ((454 * (u - 128)) >> 8);
    r = r < 0 ? 0 : r > 255 ? 255 : r;
    g = g < 0 ? 0 : g > 255 ? 255 : g;
    b = b < 0 ? 0 : b > 255 ? 255 : b;
    return mk565((uint8_t)r, (uint8_t)g, (uint8_t)b);
}

/* One Robot 36 line received: R-Y lines are kept, each B-Y line then draws
 * the pair (240 lines onto the 108 rows of the window) */
static void sstv_finish_line(void)
{
    if (ss_line >= 240) { ss_state = 0; ss_rx_active = 0; return; }
    uint8_t y[SSTV_W], c[SSTV_W];
    for (int k = 0; k < SSTV_W; k++) {
        y[k] = (uint8_t)ss_lvl(ss_yacc[k], ss_yn[k]);
        c[k] = (uint8_t)ss_lvl(ss_cacc[k], ss_cn[k]);
    }
    int is_by = ss_sep_n ? (ss_sep_acc / (float)ss_sep_n > 1900.0f) : (ss_line & 1);
    if (!is_by) {
        memcpy(ss_prev_y, y, sizeof y);
        memcpy(ss_prev_v, c, sizeof c);
        ss_have_v = 1;
    } else {
        int r1 = ss_line * SSTV_H / 240, r0 = (ss_line > 0 ? ss_line - 1 : 0) * SSTV_H / 240;
        for (int k = 0; k < SSTV_W; k++) {
            int v = ss_have_v ? ss_prev_v[k] : 128;
            if (ss_have_v) sstv_fb[r0 * SSTV_W + k] = ss_yuv(ss_prev_y[k], c[k], v);
            sstv_fb[r1 * SSTV_W + k] = ss_yuv(y[k], c[k], v);
        }
        ss_have_v = 0;
        ss_y = r1;
        ss_dirty = 1;
    }
    sstv_line_reset();
    if (++ss_line >= 240) { ss_state = 0; ss_rx_active = 0; }
}

static void sstv_sample(int16_t s)
{
    float x = (float)s * (1.0f / 32768.0f);
    ss_ph += 2.0f * PI_F * 1900.0f / FS_AUD;
    if (ss_ph > 2.0f * PI_F) ss_ph -= 2.0f * PI_F;
    /* 2-pole I/Q LPF at 1900 Hz kills the 3800 Hz double-frequency image by >36 dB */
    ss_i1 = 0.82f * ss_i1 + 0.18f * x * cosf(ss_ph);
    ss_q1 = 0.82f * ss_q1 - 0.18f * x * sinf(ss_ph);
    float i = 0.82f * ss_i + 0.18f * ss_i1;
    float q = 0.82f * ss_q + 0.18f * ss_q1;
    float dph = atan2f(q * ss_pi - i * ss_pq, i * ss_pi + q * ss_pq);
    ss_pi = ss_i = i; ss_pq = ss_q = q;
    float f = 1900.0f + dph * (FS_AUD / (2.0f * PI_F));
    if (f < 900.0f) f = 900.0f;
    if (f > 2600.0f) f = 2600.0f;
    ss_freq = 0.80f * ss_freq + 0.20f * f;
    ss_pwr = 0.98f * ss_pwr + 0.02f * (i * i + q * q);

    /* ---- Robot 36 colour: leader -> VIS -> 240 lines of 150 ms ----
     * Line (16 kHz samples from sync start): sync 0-144, porch -192,
     * Y 192-1600, separator 1600-1672 (1500 Hz: R-Y line, 2300 Hz: B-Y
     * line), porch -1696, chroma 1696-2400. */
    if (ss_state == 0) {
        ss_rx_active = 0;
        if (!ss_armed) return;
        if (ss_pwr > 0.00001f && ss_freq > 1780.0f && ss_freq < 2020.0f) {
            if (++ss_ldr_cnt >= 800) {  /* 50 ms of the 1900 Hz leader */
                ss_state = 1; ss_cnt = 0; ss_low = 0; ss_ldr_cnt = 0;
                ss_rx_active = 1;
            }
        } else if (ss_ldr_cnt > 0) {
            ss_ldr_cnt--;
        }
        return;
    }
    if (ss_state == 1) {                /* the VIS start bit: 30 ms of 1200 Hz (the break is 10) */
        if (ss_freq < 1350.0f) {
            if (++ss_low >= 320) { ss_state = 2; ss_cnt = 160 + 3840; ss_low = 0; }
        } else {
            ss_low = 0;
        }
        if (++ss_cnt > 16000) ss_state = 0;   /* 1 s: no VIS, start again */
        return;
    }
    if (ss_state == 2) {                /* the 8 VIS bits: to the stop bit */
        if (--ss_cnt <= 0) {
            ss_state = 3; ss_locked = 0; ss_low = 0; ss_cnt = 0;
            ss_line = 0; ss_have_v = 0; ss_y = 0;
            sstv_line_reset();
            memset(sstv_fb, 0, sizeof sstv_fb);
            ss_dirty = 1;
        }
        return;
    }
    /* the image: lines timed from the end of each sync pulse */
    if (ss_freq < 1350.0f) {
        ss_low++;
    } else {
        if (ss_low >= 64) {             /* >= 4 ms of 1200 Hz just ended: a sync */
            if (ss_locked && ss_lpos > 2000) sstv_finish_line();
            ss_locked = 1;
            ss_lpos = 144;
            sstv_line_reset();
        }
        ss_low = 0;
    }
    if (!ss_locked) {
        if (++ss_cnt > 32000) ss_state = 0;   /* 2 s without a sync */
        return;
    }
    if (ss_state != 3) return;
    int p = ss_lpos++;
    if (p >= 192 && p < 1600) {
        int k = (p - 192) * SSTV_W / 1408;
        ss_yacc[k] += ss_freq; ss_yn[k]++;
    } else if (p >= 1610 && p < 1665) {
        ss_sep_acc += ss_freq; ss_sep_n++;
    } else if (p >= 1696 && p < 2400) {
        int k = (p - 1696) * SSTV_W / 704;
        ss_cacc[k] += ss_freq; ss_cn[k]++;
    }
    if (ss_lpos >= 2400) {              /* no sync seen: free-run to the next line */
        sstv_finish_line();
        ss_lpos = 0;
    }
}

static void on_ss_20m(lv_event_t *e)  { (void)e; radio_request(14230000u, RADIO_USB); }
static void on_ss_2m(lv_event_t *e)   { (void)e; radio_request(144500000u, RADIO_FM); }
static void on_ss_mode(lv_event_t *e) { (void)e; ss_mode = 0; menu_ui_note("Robot 36 colour (only mode so far)"); }
static void on_ss_card(lv_event_t *e)
{
    (void)e;
    tx_card_idx = (tx_card_idx + 1) % 2;
    sstv_draw_tx_preview();
    if (ss_tx_lbl)
        lv_label_set_text(ss_tx_lbl, (tx_card_idx & 1) ? "TX: CARD #2" : "TX: CARD #1");
}
static void on_ss_clr(lv_event_t *e)
{
    (void)e;
    memset(sstv_fb, 0, sizeof sstv_fb);
    ss_x = ss_y = 0;
    ss_state = 0; ss_line = 0;
    ss_rx_active = 0;
    if (ss_canvas) lv_obj_invalidate(ss_canvas);
}

/* ---- Robot 36 colour TX: the preview card, tone by tone (0.5 ms symbols) ----
 * Header: 300 ms 1900, 10 ms 1200, 300 ms 1900, VIS 8 (start, 7 bits LSB
 * first + even parity, stop; 30 ms each) = 1820 symbols. Each line = 300
 * symbols: sync 18, porch 6, Y 176, separator 9, porch 3, chroma 88. */
#define R36_HDR   1820
#define R36_LINE  300
#define R36_LINES 240

static uint32_t r36_mhz(int v)
{
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    return 1500000u + (uint32_t)v * 800000u / 255u;
}

static void r36_rgb(int line, int col_num, int col_den, int *r, int *g, int *b)
{
    int sy = line * TXP_H / R36_LINES;
    int sx = col_num * TXP_W / col_den;
    if (sx >= TXP_W) sx = TXP_W - 1;
    uint16_t c = sstv_tx_prev[sy * TXP_W + sx];
    *r = ((c >> 11) & 0x1F) * 255 / 31;
    *g = ((c >> 5) & 0x3F) * 255 / 63;
    *b = (c & 0x1F) * 255 / 31;
}

static uint32_t r36_gen(int i)
{
    if (i < R36_HDR) {
        if (i < 600) return 1900000u;
        if (i < 620) return 1200000u;
        if (i < 1220) return 1900000u;
        int bit = (i - 1220) / 60;      /* 0 start, 1-7 data, 8 parity, 9 stop */
        if (bit == 0 || bit >= 9) return 1200000u;
        static const uint8_t vis_bits[8] = { 0, 0, 0, 1, 0, 0, 0, 1 }; /* 8 = 0001000b, parity 1 */
        return vis_bits[bit - 1] ? 1100000u : 1300000u;
    }
    int j = i - R36_HDR;
    int line = j / R36_LINE, s = j % R36_LINE;
    int r, g, b;
    if (s < 18)  return 1200000u;
    if (s < 24)  return 1500000u;
    if (s < 200) {
        r36_rgb(line, s - 24, 176, &r, &g, &b);
        return r36_mhz((77 * r + 150 * g + 29 * b) >> 8);
    }
    if (s < 209) return (line & 1) ? 2300000u : 1500000u;
    if (s < 212) return 1900000u;
    r36_rgb(line, s - 212, 88, &r, &g, &b);
    if (line & 1)                       /* odd: B-Y */
        return r36_mhz(128 + ((-43 * r - 85 * g + 128 * b) >> 8));
    return r36_mhz(128 + ((128 * r - 107 * g - 21 * b) >> 8));   /* even: R-Y */
}

static void on_ss_tx_card(lv_event_t *e)
{
    (void)e;
    if (radio_dig_tx_busy()) { radio_dig_tx_abort(); menu_ui_note("SSTV TX stopped"); return; }
    if (radio_dig_tx_start_gen(r36_gen, R36_HDR + R36_LINES * R36_LINE, 500u, 0x3800) == 0)
        menu_ui_note("TX Robot 36 colour (37 s)");
}

void sstv_ui_open(lv_obj_t *parent)
{
    ss_open = 1; radio_want_audio = 1;
    sstv_draw_tx_preview();

    /* Left: RX Live Image */
    ss_canvas = lv_canvas_create(parent);
    lv_canvas_set_buffer(ss_canvas, sstv_fb, SSTV_W, SSTV_H, LV_COLOR_FORMAT_RGB565);
    lv_obj_set_pos(ss_canvas, 8, 22);
    lv_obj_t *rl = ui_text(parent, &ui_font_semi_12, UI_CYAN, "RX LIVE");
    lv_obj_set_pos(rl, 12, 23);

    /* Center: TX Test Card Preview */
    ss_tx_canvas = lv_canvas_create(parent);
    lv_canvas_set_buffer(ss_tx_canvas, sstv_tx_prev, TXP_W, TXP_H, LV_COLOR_FORMAT_RGB565);
    lv_obj_set_pos(ss_tx_canvas, 160, 32);
    ss_tx_lbl = ui_text(parent, &ui_font_semi_12, UI_AMBER, (tx_card_idx & 1) ? "TX: CARD #2" : "TX: CARD #1");
    lv_obj_set_pos(ss_tx_lbl, 166, 94);
    lv_obj_t *tl2 = ui_text(parent, &ui_font_semi_12, UI_FG, "Open705 Card");
    lv_obj_set_pos(tl2, 166, 107);

    /* Right: Mode & Options panel */
    lv_obj_t *box = ui_box(parent, 288, 22, 184, 108);
    ui_panel_style(box, 4, UI_BG1, UI_BG1, UI_EDGE);
    ss_info = ui_text(box, &ui_font_semi_12, UI_FG, "");
    lv_obj_set_pos(ss_info, 8, 6); lv_obj_set_width(ss_info, 168);

    mk_btn(parent,   8, 136, 86, 26, "14.230 USB", on_ss_20m);
    mk_btn(parent,  98, 136, 76, 26, "MODE",       on_ss_mode);
    mk_btn(parent, 178, 136, 92, 26, "NEXT CARD",  on_ss_card);
    mk_btn(parent, 274, 136, 82, 26, "ARM/CLR",    on_ss_clr);
    mk_btn(parent, 360, 136, 112, 26, "TX CARD",   on_ss_tx_card);
}

void sstv_ui_close(void) { ss_open = 0; ss_canvas = ss_tx_canvas = ss_info = ss_tx_lbl = NULL; }

void sstv_ui_update(void)
{
    if (!ss_open || !ss_info) return;
    char st[112];
    lv_snprintf(st, sizeof st, "Mode: Robot 36 colour\nRX: %s (%d/240)\nTone: %d Hz\nCard: #%d\nState: %s",
                ss_state == 3 ? "DECODING" : ss_state ? "VIS..." : "WAIT 1900Hz", ss_line,
                (int)ss_freq, (tx_card_idx & 1) + 1,
                radio_dig_tx_busy() ? "TX ON AIR" : "VIS Auto-Start");
    lv_label_set_text(ss_info, st);
    if (ss_dirty && ss_canvas) { ss_dirty = 0; lv_obj_invalidate(ss_canvas); }
}

/* ============================================================================
 * 2. D-STAR PICTURE / SSDV SIDE-BY-SIDE + \IC-705\Picture\ FOLDER SCROLL
 * ============================================================================ */
#define PIC_MAX_FILES 16
static uint8_t pic_buf[8192];
static uint32_t pic_size;
static volatile uint32_t pic_pos;
static volatile int pic_sending, pic_loaded, pic_want_load;
static char pic_files[PIC_MAX_FILES][16];
static uint32_t pic_sizes[PIC_MAX_FILES];
static int pic_file_cnt, pic_file_idx;
static uint32_t pic_dir_cl;
static char pic_name[36] = "BUILTIN_CARD.JPG";
static lv_obj_t *pic_info, *pic_bar_fill, *pic_rx_lbl, *pic_tx_canvas;
static volatile int pic_open;

static void pic_dir_cb(const char *name, uint32_t size, int is_dir, void *ctx)
{
    (void)ctx;
    if (is_dir || size == 0 || pic_file_cnt >= PIC_MAX_FILES) return;
    size_t n = strlen(name);
    if (n < 4) return;
    const char *ext = name + n - 4;
    if (!memcmp(ext, ".JPG", 4) || !memcmp(ext, ".jpg", 4) ||
        !memcmp(ext, ".BIN", 4) || !memcmp(ext, ".bin", 4)) {
        m_strcopy(pic_files[pic_file_cnt], name, sizeof pic_files[0]);
        pic_sizes[pic_file_cnt] = size;
        pic_file_cnt++;
    }
}

static void pic_load_index(int idx)
{
    uint32_t cl, sz;
    if (pic_file_cnt > 0 && idx >= 0 && idx < pic_file_cnt) {
        uint32_t dir = pic_dir_cl ? pic_dir_cl : ic705_dir;
        if (!fat_find_in(dir, pic_files[idx], 0, &cl, &sz) && sz > 0) {
            if (sz > sizeof pic_buf) sz = sizeof pic_buf;
            if (!fat_load(cl, sz, pic_buf, sizeof pic_buf)) {
                pic_size = sz;
                lv_snprintf(pic_name, sizeof pic_name, "%s%s",
                            pic_dir_cl ? "\\IC-705\\Picture\\" : "\\IC-705\\", pic_files[idx]);
                pic_loaded = 1;
                return;
            }
        }
    }
    const char *t = "SSDV-OPEN705:COMMUNITY-FORK:IC-705";
    memcpy(pic_buf, t, strlen(t) + 1);
    pic_size = (uint32_t)strlen(t);
    strcpy(pic_name, "BUILTIN_TEST.JPG");
    pic_loaded = 1;
}

void pic_file_load(void)
{
    uint32_t sz;
    pic_file_cnt = 0;
    pic_file_idx = 0;
    pic_dir_cl = 0;
    if (ic705_dir && !fat_find_in(ic705_dir, "PICTURE", 1, &pic_dir_cl, &sz))
        fat_dir(pic_dir_cl, pic_dir_cb, NULL);
    if (pic_file_cnt == 0 && ic705_dir) {
        pic_dir_cl = 0;
        fat_dir(ic705_dir, pic_dir_cb, NULL);
    }
    pic_load_index(0);
}

int dstar_pic_slow_data(uint8_t out[3], uint32_t frame)
{
    if (!pic_sending) return 0;
    if (frame % 21 == 0) { out[0] = 0x55; out[1] = 0x2D; out[2] = 0x16; return 1; }
    uint8_t raw[3] = { 0x66, 0x66, 0x66 };
    if (pic_pos < pic_size) {
        int rem = (int)(pic_size - pic_pos);
        if ((frame % 2) == 1) {
            int chunk = rem > 5 ? 5 : rem;
            raw[0] = (uint8_t)(0x30 + chunk);
            raw[1] = (chunk >= 1) ? pic_buf[pic_pos++] : 0x66;
            raw[2] = (chunk >= 2) ? pic_buf[pic_pos++] : 0x66;
        } else {
            raw[0] = (pic_pos < pic_size) ? pic_buf[pic_pos++] : 0x66;
            raw[1] = (pic_pos < pic_size) ? pic_buf[pic_pos++] : 0x66;
            raw[2] = (pic_pos < pic_size) ? pic_buf[pic_pos++] : 0x66;
        }
    } else {
        pic_sending = 0; radio_want_tx = 0;
    }
    out[0] = raw[0] ^ 0x70; out[1] = raw[1] ^ 0x4F; out[2] = raw[2] ^ 0x93;
    return 1;
}

static void on_pic_send(lv_event_t *e)
{
    (void)e;
    if (pic_sending) { pic_sending = 0; radio_want_tx = 0; menu_ui_note("Pic stopped"); return; }
    if (radio.mode != RADIO_DV) radio_request(radio.hz, RADIO_DV);
    pic_pos = 0; pic_sending = 1; radio_want_tx = 30;
    menu_ui_note("Sending D-STAR Picture!");
}

static void on_pic_prev(lv_event_t *e)
{
    (void)e;
    if (pic_file_cnt <= 1) return;
    pic_file_idx = (pic_file_idx + pic_file_cnt - 1) % pic_file_cnt;
    tx_card_idx = pic_file_idx;
    sstv_draw_tx_preview();
    if (pic_tx_canvas) lv_obj_invalidate(pic_tx_canvas);
    pic_want_load = 1;
}
static void on_pic_next(lv_event_t *e)
{
    (void)e;
    if (pic_file_cnt <= 1) return;
    pic_file_idx = (pic_file_idx + 1) % pic_file_cnt;
    tx_card_idx = pic_file_idx;
    sstv_draw_tx_preview();
    if (pic_tx_canvas) lv_obj_invalidate(pic_tx_canvas);
    pic_want_load = 1;
}

void pic_ui_open(lv_obj_t *parent)
{
    pic_open = 1;
    sstv_draw_tx_preview();

    /* Left: RX Picture / SSDV box */
    lv_obj_t *rbox = ui_box(parent, 8, 22, 140, 90);
    ui_panel_style(rbox, 4, UI_BG1, UI_BG1, UI_EDGE);
    pic_rx_lbl = ui_text(rbox, &ui_font_semi_12, UI_CYAN, "RX D-STAR PIC\nWaiting for\nDV slow-data...");
    lv_obj_set_pos(pic_rx_lbl, 8, 8);

    /* Center: TX Picture Preview */
    pic_tx_canvas = lv_canvas_create(parent);
    lv_canvas_set_buffer(pic_tx_canvas, sstv_tx_prev, TXP_W, TXP_H, LV_COLOR_FORMAT_RGB565);
    lv_obj_set_pos(pic_tx_canvas, 156, 22);
    lv_obj_t *tl = ui_text(parent, &ui_font_semi_12, UI_AMBER, "TX PREVIEW");
    lv_obj_set_pos(tl, 162, 82);

    /* Right: File info + SD path */
    lv_obj_t *ibox = ui_box(parent, 284, 22, 188, 90);
    ui_panel_style(ibox, 4, UI_BG1, UI_BG1, UI_EDGE);
    pic_info = ui_text(ibox, &ui_font_semi_12, UI_FG, "");
    lv_obj_set_pos(pic_info, 6, 6); lv_obj_set_width(pic_info, 176);

    lv_obj_t *bar_bg = ui_box(parent, 8, 116, 464, 12);
    ui_panel_style(bar_bg, 3, UI_BG1, UI_BG1, UI_EDGE);
    pic_bar_fill = ui_box(bar_bg, 2, 2, 4, 8);
    lv_obj_set_style_bg_color(pic_bar_fill, ui_c(0x60DC8C), 0);
    lv_obj_set_style_bg_opa(pic_bar_fill, LV_OPA_COVER, 0);

    mk_btn(parent,   8, 134,  90, 28, "< PREV",    on_pic_prev);
    mk_btn(parent, 104, 134,  90, 28, "NEXT >",    on_pic_next);
    mk_btn(parent, 200, 134, 272, 28, "SEND / STOP D-STAR PIC", on_pic_send);
}

void pic_ui_close(void) { pic_open = 0; pic_info = pic_bar_fill = pic_rx_lbl = pic_tx_canvas = NULL; }

void pic_ui_update(void)
{
    if (!pic_open || !pic_info) return;
    int pct = pic_size ? (int)((pic_pos * 100u) / pic_size) : 0;
    char s[140];
    lv_snprintf(s, sizeof s, "Pic %d/%d:\n%s\n%lu B (%d%%)\nSD: \\IC-705\\Picture\\",
                pic_file_cnt ? pic_file_idx + 1 : 1, pic_file_cnt ? pic_file_cnt : 1,
                pic_name, (unsigned long)pic_size, pct);
    lv_label_set_text(pic_info, s);
    if (pic_bar_fill)
        lv_obj_set_width(pic_bar_fill, 4 + (pct * 456) / 100);
}

/* ============================================================================
 * 3. FT8 / FT4 / JS8CALL PRO UI: Slot A/B, Country Flags, Tap-to-QSO, ADIF Log
 * ============================================================================ */
#define FT8_ROWS 5
#define FT8_HIST 20

struct ft8_rx_row {
    char utc[8];
    int snr;
    int hz;
    char call[12];
    char msg[32];
    char cc[4];
    uint32_t fc1, fc2, fc3;
    int is_cq;
    int is_to_me;
    int rx_slot_par;                    /* 0=even, 1=odd slot when heard */
};

struct ham_pfx { const char *p; const char *cc; uint32_t c1, c2, c3; };
static const struct ham_pfx ham_pfxs[] = {
    {"G",  "UK", 0x012169, 0xFFFFFF, 0xC8102E}, {"M",  "UK", 0x012169, 0xFFFFFF, 0xC8102E},
    {"2E", "UK", 0x012169, 0xFFFFFF, 0xC8102E}, {"EI", "IE", 0x169B62, 0xFFFFFF, 0xFF883E},
    {"DL", "DE", 0x111111, 0xDD0000, 0xFFCE00}, {"DF", "DE", 0x111111, 0xDD0000, 0xFFCE00},
    {"DK", "DE", 0x111111, 0xDD0000, 0xFFCE00}, {"DJ", "DE", 0x111111, 0xDD0000, 0xFFCE00},
    {"DO", "DE", 0x111111, 0xDD0000, 0xFFCE00}, {"DB", "DE", 0x111111, 0xDD0000, 0xFFCE00},
    {"F",  "FR", 0x0055A4, 0xFFFFFF, 0xEF4135}, {"PA", "NL", 0xAE1C28, 0xFFFFFF, 0x21468B},
    {"PD", "NL", 0xAE1C28, 0xFFFFFF, 0x21468B}, {"PE", "NL", 0xAE1C28, 0xFFFFFF, 0x21468B},
    {"ON", "BE", 0x111111, 0xFDDA24, 0xEF3340}, {"EA", "ES", 0xAA151B, 0xF1BF00, 0xAA151B},
    {"EB", "ES", 0xAA151B, 0xF1BF00, 0xAA151B}, {"EC", "ES", 0xAA151B, 0xF1BF00, 0xAA151B},
    {"EG", "ES", 0xAA151B, 0xF1BF00, 0xAA151B}, {"CT", "PT", 0x006600, 0xFFCC00, 0xFF0000},
    {"I",  "IT", 0x009246, 0xFFFFFF, 0xCE2B37}, {"HB", "CH", 0xD52B1E, 0xFFFFFF, 0xD52B1E},
    {"OE", "AT", 0xED2939, 0xFFFFFF, 0xED2939}, {"SM", "SE", 0x006AA7, 0xFECC00, 0x006AA7},
    {"LA", "NO", 0xBA0C2F, 0xFFFFFF, 0x00205B}, {"OH", "FI", 0xFFFFFF, 0x003580, 0xFFFFFF},
    {"OZ", "DK", 0xC60C30, 0xFFFFFF, 0xC60C30}, {"SP", "PL", 0xFFFFFF, 0xDC143C, 0xDC143C},
    {"SQ", "PL", 0xFFFFFF, 0xDC143C, 0xDC143C}, {"OK", "CZ", 0xFFFFFF, 0x11457E, 0xD7141A},
    {"OM", "SK", 0xFFFFFF, 0x0B4EA2, 0xEE1C25}, {"HA", "HU", 0xCD2A3E, 0xFFFFFF, 0x436F4D},
    {"9A", "HR", 0xFF0000, 0xFFFFFF, 0x171796}, {"S5", "SI", 0xFFFFFF, 0x005CE6, 0xED1C24},
    {"YU", "RS", 0xC6363C, 0x0C4076, 0xFFFFFF}, {"YO", "RO", 0x002B7F, 0xFCD116, 0xCE1126},
    {"LZ", "BG", 0xFFFFFF, 0x00966E, 0xD62612}, {"SV", "GR", 0x0D5EAF, 0xFFFFFF, 0x0D5EAF},
    {"TA", "TR", 0xE30A17, 0xFFFFFF, 0xE30A17}, {"UR", "UA", 0x0057B7, 0xFFD700, 0xFFD700},
    {"UT", "UA", 0x0057B7, 0xFFD700, 0xFFD700}, {"US", "UA", 0x0057B7, 0xFFD700, 0xFFD700},
    {"UA", "RU", 0xFFFFFF, 0x0039A6, 0xD52B1E}, {"RA", "RU", 0xFFFFFF, 0x0039A6, 0xD52B1E},
    {"K",  "US", 0x3C3B6E, 0xFFFFFF, 0xB22234}, {"W",  "US", 0x3C3B6E, 0xFFFFFF, 0xB22234},
    {"N",  "US", 0x3C3B6E, 0xFFFFFF, 0xB22234}, {"AA", "US", 0x3C3B6E, 0xFFFFFF, 0xB22234},
    {"VA", "CA", 0xFF0000, 0xFFFFFF, 0xFF0000}, {"VE", "CA", 0xFF0000, 0xFFFFFF, 0xFF0000},
    {"JA", "JP", 0xFFFFFF, 0xBC002D, 0xFFFFFF}, {"JF", "JP", 0xFFFFFF, 0xBC002D, 0xFFFFFF},
    {"JH", "JP", 0xFFFFFF, 0xBC002D, 0xFFFFFF}, {"JR", "JP", 0xFFFFFF, 0xBC002D, 0xFFFFFF},
    {"VK", "AU", 0x00008B, 0xFFFFFF, 0xFF0000}, {"ZL", "NZ", 0x00247D, 0xFFFFFF, 0xCC142B},
    {"PY", "BR", 0x009C3B, 0xFFDF00, 0x002776}, {"LU", "AR", 0x74ACDF, 0xFFFFFF, 0x74ACDF},
};

static const struct ham_pfx *lookup_ham(const char *call)
{
    for (int i = 0; i < (int)(sizeof ham_pfxs / sizeof ham_pfxs[0]); i++) {
        size_t n = strlen(ham_pfxs[i].p);
        if (!memcmp(call, ham_pfxs[i].p, n)) return &ham_pfxs[i];
    }
    return NULL;
}

/* ADIF QSO Auto-Logger (flushed safely to \IC-705\QSOLOG.ADI on remote_task) */
static char adif_buf[4096] __attribute__((aligned(4)));
static uint32_t adif_len;
static volatile int adif_dirty;
static uint32_t qso_logged_cnt;

static void qso_log_add(const char *dx_call, const char *mode, uint32_t hz, int snr)
{
    char rec[160];
    int n = lv_snprintf(rec, sizeof rec,
                        "<CALL:%d>%s<MODE:%d>%s<FREQ:7>%lu.%03lu<RST_RCVD:3>%+03d"
                        "<QSO_DATE:8>%04d%02d%02d<TIME_ON:6>%02d%02d%02d<EOR>\r\n",
                        (int)strlen(dx_call), dx_call, (int)strlen(mode), mode,
                        (unsigned long)(hz / 1000000), (unsigned long)(hz % 1000000 / 1000),
                        snr, gps.year ? gps.year : 2026, gps.month ? gps.month : 12,
                        gps.day ? gps.day : 17, gps.hh, gps.mm, gps.ss);
    if (adif_len + (uint32_t)n < sizeof adif_buf - 1) {
        if (adif_len == 0) {
            const char *hdr = "Open705 ADIF QSO Log <EOH>\r\n";
            size_t hl = strlen(hdr);
            memcpy(adif_buf, hdr, hl);
            adif_len = (uint32_t)hl;
        }
        memcpy(adif_buf + adif_len, rec, (size_t)n);
        adif_len += (uint32_t)n;
        adif_buf[adif_len] = 0;
        adif_dirty = 1;
        qso_logged_cnt++;
    }
}

void qso_log_poll(void)
{
    if (pic_want_load) {
        pic_want_load = 0;
        pic_load_index(pic_file_idx);
    }
    if (!adif_dirty || !ic705_dir || !adif_len) return;
    adif_dirty = 0;
    fat_write(ic705_dir, "QSOLOG.ADI", (const uint8_t *)adif_buf, adif_len, 0x5B87, 0);
}

/* Expose ADIF buffer for the external Wi-Fi web page (/qsolog.adi) */
const char *qso_log_get_adif(uint32_t *out_len)
{
    if (out_len) *out_len = adif_len;
    return adif_len ? adif_buf : "Open705 ADIF QSO Log <EOH>\r\n";
}

static lv_obj_t *f8_parent, *f8_slot_lbl, *f8_slot_bar, *f8_tx_box, *f8_tx_lbl;
static lv_obj_t *f8_auto_btn_lbl, *f8_auto_pop;
static lv_obj_t *f8_rbox[FT8_ROWS], *f8_rlbl[FT8_ROWS];
static lv_obj_t *f8_f1[FT8_ROWS], *f8_f2[FT8_ROWS], *f8_f3[FT8_ROWS], *f8_fv[FT8_ROWS];
static volatile int f8_open;
static int f8_submode;                  /* 0:FT8, 1:FT4, 2:JS8Call */
static int f8_tx_slot;                  /* 0: Slot A (Even 00/30), 1: Slot B (Odd 15/45) */
/* f8_auto_qso modes:
 * 0 = OFF (RX only)
 * 1 = CALL CQ (call CQ & auto-complete callers)
 * 2 = CHASE STRONGEST (pick strongest unworked CQ, auto-complete)
 * 3 = CHASE WEAKEST (pick weakest/DX unworked CQ, auto-complete)
 * 4 = AUTO (chase strongest CQ if heard, else call CQ) */
static int f8_auto_qso, f8_arm_once, f8_last_slot = -1, f8_rx_slot = -1;
static int f8_rx_slot_seq;              /* increments each RX slot so chase picks from latest batch */
static char f8_last_grid[8];
static char f8_last_tx[40];
static struct ft8_rx_row f8_rows[FT8_HIST];
static int f8_row_seq[FT8_HIST];
static volatile int f8_row_n;
static int f8_scroll;
static char f8_target[12];
static int f8_stage;                    /* 0:CQ, 1:Grid, 2:Rpt, 3:R-Rpt, 4:RR73, 5:73 */
static int f8_his_snr = -10, f8_retries;
static char f8_worked[16][12];
static int f8_worked_n;
static uint32_t f8_tx_tones[110];
static float f8_sig_rms;
static uint32_t f8_tx_cnt, f8_rx_cnt;

static const char *const f8_auto_short[5] = {
    "AUTO:OFF", "AUTO:CQ", "AUTO:STR", "AUTO:WK", "AUTO:ALL"
};
static const char *const f8_auto_names[5] = {
    "OFF (RX Only)",
    "CALL CQ (Answer Callers)",
    "CHASE STRONGEST CQ",
    "CHASE WEAKEST / DX CQ",
    "AUTO (Strongest -> CQ)"
};

static const uint8_t ft8_costas[7] = { 3, 1, 4, 0, 6, 5, 2 };
static const uint8_t js8_costas[7] = { 0, 6, 2, 3, 5, 4, 1 };
static const uint8_t ft4_costas[4][4] = {
    { 0, 1, 3, 2 }, { 1, 0, 2, 3 }, { 2, 3, 1, 0 }, { 3, 2, 0, 1 }
};

static uint16_t crc14(const uint8_t *bits, int nbits)
{
    uint16_t crc = 0;
    for (int i = 0; i < nbits; i++) {
        int fb = ((crc >> 13) & 1) ^ (bits[i] & 1);
        crc = (uint16_t)((crc << 1) & 0x3FFF);
        if (fb) crc ^= 0x2757;
    }
    return crc;
}

static void f8_push_row(const char *call, const char *msg, int snr, int hz, int is_cq)
{
    if (f8_row_n >= FT8_HIST) {
        memmove(&f8_rows[0], &f8_rows[1], sizeof(f8_rows[0]) * (FT8_HIST - 1));
        memmove(&f8_row_seq[0], &f8_row_seq[1], sizeof(f8_row_seq[0]) * (FT8_HIST - 1));
        f8_row_n = FT8_HIST - 1;
    }
    int slot_ds = (f8_submode == 1) ? 75 : 150;
    int ds = gps.time_ok ? ((gps.mm * 60 + gps.ss) * 10) : 0;
    f8_row_seq[f8_row_n] = f8_rx_slot_seq;
    struct ft8_rx_row *r = &f8_rows[f8_row_n++];
    lv_snprintf(r->utc, sizeof r->utc, "%02d%02d%02d", gps.hh, gps.mm, gps.ss);
    r->snr = snr; r->hz = hz; r->is_cq = is_cq;
    r->rx_slot_par = ((ds / slot_ds) & 1) ^ 1; /* Decode finishes at start of next slot */
    struct settings s; settings_get(&s);
    const char *my = s.my_call[0] ? s.my_call : "N0CALL";
    size_t ml = strlen(my);
    r->is_to_me = (ml >= 3 && !memcmp(msg, my, ml) && (msg[ml] == ' ' || msg[ml] == 0)) ? 1 : 0;
    m_strcopy(r->call, call, sizeof r->call);
    m_strcopy(r->msg, msg, sizeof r->msg);
    const struct ham_pfx *p = lookup_ham(call);
    if (p) { m_strcopy(r->cc, p->cc, sizeof r->cc); r->fc1 = p->c1; r->fc2 = p->c2; r->fc3 = p->c3; }
    else   { m_strcopy(r->cc, "--", sizeof r->cc); r->fc1 = 0x405060; r->fc2 = 0x607080; r->fc3 = 0x405060; }
}

static int f8_is_worked(const char *call)
{
    for (int i = 0; i < f8_worked_n && i < 16; i++)
        if (!strcmp(f8_worked[i], call)) return 1;
    return 0;
}

static void f8_mark_worked(const char *call)
{
    if (!call[0] || f8_is_worked(call)) return;
    m_strcopy(f8_worked[f8_worked_n & 15], call, sizeof f8_worked[0]);
    if (f8_worked_n < 16) f8_worked_n++;
}

static void f8_log_completed(const char *call, int snr)
{
    if (!call[0] || f8_is_worked(call)) return;
    static const char *mtags[3] = { "FT8", "FT4", "JS8" };
    qso_log_add(call, mtags[f8_submode % 3], radio.hz, snr);
    f8_mark_worked(call);
}

static void f8_on_rx(const char *call, const char *msg, int snr, int hz, int is_cq)
{
    f8_rx_cnt++;
    f8_push_row(call, msg, snr, hz, is_cq);

    struct settings s; settings_get(&s);
    const char *mycall = s.my_call[0] ? s.my_call : "N0CALL";
    size_t mlen = strlen(mycall);

    /* 1. Check if someone is calling US directly: "<MYCALL> <DXCALL> <TOK3>" */
    if (!strncmp(msg, mycall, mlen) && msg[mlen] == ' ' && call[0] && strcmp(call, mycall)) {
        const char *p = msg + mlen + 1;
        while (*p && *p != ' ') p++;    /* skip sender call */
        while (*p == ' ') p++;          /* now at 3rd token */
        m_strcopy(f8_target, call, sizeof f8_target);
        f8_his_snr = snr;
        f8_retries = 0;
        if (f8_rx_slot >= 0) f8_tx_slot = !(f8_rx_slot & 1);
        if (!strncmp(p, "RR73", 4) || !strncmp(p, "RRR", 3)) {
            f8_stage = 5;               /* send 73 & log */
        } else if (!strncmp(p, "73", 2)) {
            f8_log_completed(call, snr);
            f8_target[0] = 0; f8_stage = 0;
        } else if (p[0] == 'R' && (p[1] == '-' || p[1] == '+')) {
            f8_stage = 4;               /* send RR73 & log */
        } else if (p[0] == '-' || p[0] == '+') {
            f8_stage = 3;               /* send R-xx */
        } else {
            f8_stage = 2;               /* they sent grid -> send -xx */
        }
        return;
    }

    /* 2. Auto-chase selection is handled cleanly across the full decoded slot batch
     *    in f8_pick_chase_target() right before TX so Strongest / Weakest compares ALL CQs! */
}

static int f8_pick_chase_target(int pick_weakest)
{
    struct settings s; settings_get(&s);
    const char *mycall = s.my_call[0] ? s.my_call : "N0CALL";
    int best = -1;
    for (int i = 0; i < f8_row_n; i++) {
        const struct ft8_rx_row *r = &f8_rows[i];
        if (!r->is_cq || !r->call[0] || r->call[0] == '<') continue;
        if (!strcmp(r->call, mycall) || f8_is_worked(r->call)) continue;
        if (f8_rx_slot_seq - f8_row_seq[i] > 2) continue; /* Recent 2 slots only */
        if (best < 0 ||
            (pick_weakest ? (r->snr < f8_rows[best].snr) : (r->snr > f8_rows[best].snr)))
            best = i;
    }
    if (best < 0) return 0;
    m_strcopy(f8_target, f8_rows[best].call, sizeof f8_target);
    f8_his_snr = f8_rows[best].snr;
    f8_stage = 1;
    f8_retries = 0;
    f8_tx_slot = f8_rows[best].rx_slot_par ^ 1;
    return 1;
}

void img_ws_init(void)
{
    ft8_engine_start(f8_on_rx);
}

static void f8_build_and_tx(void)
{
    if (radio_dig_tx_busy()) return;
    struct settings s; settings_get(&s);
    const char *call = s.my_call[0] ? s.my_call : "N0CALL";
    char grid[8]; gps_grid(grid);
    if (grid[0] && memcmp(grid, "AA00", 4) != 0)
        m_strcopy(f8_last_grid, grid, sizeof f8_last_grid);
    else if (f8_last_grid[0])
        m_strcopy(grid, f8_last_grid, sizeof grid);
    else
        strcpy(grid, "JJ00");
    grid[4] = 0;

    char msg[32];
    int finish_qso = 0;
    if (f8_target[0]) {
        if (f8_stage == 2)
            lv_snprintf(msg, sizeof msg, "%s %s %+03d", f8_target, call, f8_his_snr);
        else if (f8_stage == 3)
            lv_snprintf(msg, sizeof msg, "%s %s R%+03d", f8_target, call, f8_his_snr);
        else if (f8_stage == 4) {
            lv_snprintf(msg, sizeof msg, "%s %s RR73", f8_target, call);
            finish_qso = 1;
        } else if (f8_stage == 5) {
            lv_snprintf(msg, sizeof msg, "%s %s 73", f8_target, call);
            finish_qso = 1;
        } else {
            lv_snprintf(msg, sizeof msg, "%s %s %s", f8_target, call, grid);
            f8_stage = 1;
        }
    } else {
        f8_stage = 0;
        lv_snprintf(msg, sizeof msg, "%s %s %s", f8_submode == 2 ? "@HB" : "CQ", call, grid);
    }

    uint32_t base_mhz = 1500000u;
    uint8_t tones[110];
    if (f8_submode == 0 || f8_submode == 1) {
        /* Authentic WSJT-X-compatible 174-bit LDPC encoder via ft8_lib! */
        int nt = ft8_engine_encode(f8_submode == 1, msg, tones);
        if (nt > 0) {
            uint32_t sp = (f8_submode == 1) ? 20833u : 6250u;
            uint32_t dur = (f8_submode == 1) ? 48000u : 160000u;
            for (int i = 0; i < nt; i++)
                f8_tx_tones[i] = base_mhz + (uint32_t)tones[i] * sp;
            radio_dig_tx_start(f8_tx_tones, nt, dur, 0x3800);
        }
    } else {
        /* JS8Call Normal: 79 symbols, 8-FSK, 6.250 Hz spacing, 160 ms/sym */
        uint8_t bits[174]; memset(bits, 0, sizeof bits);
        int mlen = (int)strlen(msg);
        for (int i = 0; i < mlen && i < 10; i++)
            for (int b = 0; b < 8 && i * 8 + b < 77; b++)
                bits[i * 8 + b] = (uint8_t)((msg[i] >> (7 - b)) & 1);
        uint16_t c = crc14(bits, 77);
        for (int b = 0; b < 14; b++) bits[77 + b] = (uint8_t)((c >> (13 - b)) & 1);
        for (int i = 91; i < 174; i++) bits[i] = (uint8_t)(bits[i - 91] ^ bits[(i * 7) % 91]);
        static const uint8_t gray8[8] = { 0, 1, 3, 2, 5, 6, 4, 7 };
        int bi = 0;
        for (int i = 0; i < 79; i++) {
            uint8_t sym;
            if (i < 7) sym = js8_costas[i];
            else if (i >= 36 && i < 43) sym = js8_costas[i - 36];
            else if (i >= 72) sym = js8_costas[i - 72];
            else {
                int v = (bits[bi % 174] << 2) | (bits[(bi + 1) % 174] << 1) | bits[(bi + 2) % 174];
                sym = gray8[v & 7]; bi += 3;
            }
            f8_tx_tones[i] = base_mhz + (uint32_t)sym * 6250u;
        }
        radio_dig_tx_start(f8_tx_tones, 79, 160000u, 0x3800);
    }
    f8_tx_cnt++;
    m_strcopy(f8_last_tx, msg, sizeof f8_last_tx); /* Show in dedicated TX bar, never clutter RX rows! */
    if (finish_qso && f8_target[0]) {
        f8_log_completed(f8_target, f8_his_snr);
        menu_ui_note("QSO Complete & Logged!");
        f8_target[0] = 0;
        f8_stage = 0;
        f8_retries = 0;
    } else if (f8_target[0] && f8_auto_qso) {
        if (++f8_retries >= 3) {
            f8_target[0] = 0;
            f8_stage = 0;
            f8_retries = 0;
        }
    }
}

static void f8_tune_band(int band)
{
    static const uint32_t f_ft8[4] = { 7074000u, 14074000u, 21074000u, 28074000u };
    static const uint32_t f_ft4[4] = { 7047500u, 14080000u, 21140000u, 28180000u };
    static const uint32_t f_js8[4] = { 7078000u, 14078000u, 21078000u, 28078000u };
    uint32_t hz = (f8_submode == 1) ? f_ft4[band] : (f8_submode == 2) ? f_js8[band] : f_ft8[band];
    radio_request(hz, RADIO_USB);
}

static void on_f8_mode(lv_event_t *e)
{
    (void)e;
    int band = -1;
    if (radio.hz >= 7040000u && radio.hz <= 7090000u) band = 0;
    else if (radio.hz >= 14070000u && radio.hz <= 14090000u) band = 1;
    f8_submode = (f8_submode + 1) % 3;
    ft8_engine_set_active(1, f8_submode == 1);
    if (band >= 0) f8_tune_band(band);
    static const char *const mn[3] = { "Mode: FT8 (15s)", "Mode: FT4 (7.5s)", "Mode: JS8 (15s)" };
    menu_ui_note(mn[f8_submode]);
}
static void on_f8_slot(lv_event_t *e) { (void)e; f8_tx_slot = !f8_tx_slot; }
static void on_f8_20m(lv_event_t *e)  { (void)e; f8_tune_band(1); }
static void on_f8_40m(lv_event_t *e)  { (void)e; f8_tune_band(0); }
static void on_f8_tx(lv_event_t *e)
{
    (void)e;
    if (radio_dig_tx_busy() || f8_arm_once) {
        radio_dig_tx_abort(); f8_auto_qso = 0; f8_arm_once = 0;
        if (f8_auto_btn_lbl) lv_label_set_text(f8_auto_btn_lbl, f8_auto_short[0]);
        menu_ui_note("TX Stopped");
    } else {
        f8_arm_once = 1; menu_ui_note("TX Armed (Next Slot)");
    }
}
static void f8_close_auto_pop(void)
{
    if (f8_auto_pop) { lv_obj_delete(f8_auto_pop); f8_auto_pop = NULL; }
}
static void on_f8_auto_pick(lv_event_t *e)
{
    int m = (int)(intptr_t)lv_event_get_user_data(e);
    if (m < 0 || m > 4) m = 0;
    f8_auto_qso = m;
    if (m == 0) {
        radio_dig_tx_abort();
        f8_arm_once = 0;
        f8_target[0] = 0;
        f8_stage = 0;
    } else if (m == 1) {
        f8_target[0] = 0;
        f8_stage = 0;
    }
    if (f8_auto_btn_lbl) lv_label_set_text(f8_auto_btn_lbl, f8_auto_short[m]);
    f8_close_auto_pop();
    menu_ui_note(f8_auto_names[m]);
}
static void on_f8_auto(lv_event_t *e)
{
    (void)e;
    if (f8_auto_pop) { f8_close_auto_pop(); return; }
    if (!f8_parent) return;
    f8_auto_pop = ui_box(f8_parent, 96, 18, 288, 138);
    ui_panel_style(f8_auto_pop, 5, UI_BG0, UI_BG1, UI_CYAN);
    lv_obj_t *hdr = ui_text(f8_auto_pop, &ui_font_semi_12, UI_AMBER, "AUTO QSO MODE (Tap to Select)");
    lv_obj_set_pos(hdr, 10, 4);
    for (int i = 0; i < 5; i++) {
        lv_obj_t *b = ui_box(f8_auto_pop, 8, 21 + i * 22, 272, 20);
        ui_tile_style(b, UI_TILE_NORMAL);
        if (i == f8_auto_qso) {
            lv_obj_set_style_bg_color(b, ui_c(0x143850), 0);
            lv_obj_set_style_border_color(b, ui_c(0x40CEEC), 0);
        }
        lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(b, on_f8_auto_pick, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        lv_obj_t *l = ui_text(b, &ui_font_semi_12, i == f8_auto_qso ? UI_CYAN : UI_FG, f8_auto_names[i]);
        lv_obj_center(l);
    }
}
static void on_f8_up(lv_event_t *e) { (void)e; if (f8_scroll > 0) f8_scroll--; }
static void on_f8_dn(lv_event_t *e)
{
    (void)e;
    if (f8_scroll + FT8_ROWS < f8_row_n) f8_scroll++;
}
static void on_f8_row(lv_event_t *e)
{
    int r = (int)(intptr_t)lv_event_get_user_data(e);
    int idx = f8_row_n - 1 - (f8_scroll + r);
    if (idx >= 0 && idx < f8_row_n) {
        m_strcopy(f8_target, f8_rows[idx].call, sizeof f8_target);
        f8_his_snr = f8_rows[idx].snr;
        f8_stage = 1;
        f8_retries = 0;
        f8_tx_slot = f8_rows[idx].rx_slot_par ^ 1; /* Transmit on opposite slot! */
        if (f8_auto_qso == 0) f8_auto_qso = 2;     /* Auto-complete QSO */
        if (f8_auto_btn_lbl) lv_label_set_text(f8_auto_btn_lbl, f8_auto_short[f8_auto_qso]);
        char n[40]; lv_snprintf(n, sizeof n, "Calling %s (Slot %s)", f8_target, f8_tx_slot ? "B" : "A");
        menu_ui_note(n);
    }
}

void ft8_ui_open(lv_obj_t *parent)
{
    f8_parent = parent;
    f8_auto_pop = NULL;
    f8_open = 1; f8_scroll = 0;
    radio_want_audio = 1;
    radio_want_filter = 0;              /* Always ensure wide USB filter for FT8! */
    ft8_engine_set_active(1, f8_submode == 1);

    /* Top Slot A/B + UTC + ADIF count bar */
    f8_slot_lbl = ui_text(parent, &ui_font_semi_12, UI_AMBER, "FT8 | SLOT A | UTC 00:00:00 | LOG:0");
    lv_obj_set_pos(f8_slot_lbl, 8, 19);

    lv_obj_t *sbg = ui_box(parent, 340, 21, 130, 10);
    ui_panel_style(sbg, 3, UI_BG1, UI_BG1, UI_EDGE);
    f8_slot_bar = ui_box(sbg, 1, 1, 4, 8);
    lv_obj_set_style_bg_color(f8_slot_bar, ui_c(0x40CEEC), 0);
    lv_obj_set_style_bg_opa(f8_slot_bar, LV_OPA_COVER, 0);

    /* 5 Compact RX-ONLY decode rows with country flags + scroll buttons */
    for (int r = 0; r < FT8_ROWS; r++) {
        f8_rbox[r] = ui_box(parent, 8, 34 + r * 16, 442, 15);
        ui_panel_style(f8_rbox[r], 2, UI_BG1, UI_KEY, UI_EDGE);
        lv_obj_add_flag(f8_rbox[r], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(f8_rbox[r], on_f8_row, LV_EVENT_CLICKED, (void *)(intptr_t)r);

        f8_f1[r] = ui_box(f8_rbox[r], 3,  1, 14, 4);
        f8_f2[r] = ui_box(f8_rbox[r], 3,  5, 14, 4);
        f8_f3[r] = ui_box(f8_rbox[r], 3,  9, 14, 4);
        f8_fv[r] = ui_box(f8_rbox[r], 8,  1,  4, 12);
        lv_obj_set_style_bg_opa(f8_f1[r], LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_opa(f8_f2[r], LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_opa(f8_f3[r], LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_opa(f8_fv[r], LV_OPA_TRANSP, 0);
        lv_obj_remove_flag(f8_f1[r], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_remove_flag(f8_f2[r], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_remove_flag(f8_f3[r], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_remove_flag(f8_fv[r], LV_OBJ_FLAG_CLICKABLE);

        f8_rlbl[r] = ui_text(f8_rbox[r], &ui_font_semi_12, UI_FG, r == 0 ? "Listening on UTC slot (RX only)..." : "");
        lv_obj_set_pos(f8_rlbl[r], 21, 0);
        lv_obj_set_width(f8_rlbl[r], 418);
        lv_label_set_long_mode(f8_rlbl[r], LV_LABEL_LONG_CLIP);
    }
    mk_btn(parent, 453, 34, 21, 39, "^", on_f8_up);
    mk_btn(parent, 453, 75, 21, 39, "v", on_f8_dn);

    /* Dedicated TX / QSO Status Strip (never clutters RX rows!) */
    f8_tx_box = ui_box(parent, 8, 116, 466, 17);
    ui_panel_style(f8_tx_box, 3, UI_BG0, UI_BG1, UI_EDGE);
    f8_tx_lbl = ui_text(f8_tx_box, &ui_font_semi_12, UI_CYAN, "RX Ready | Tap any green CQ row to call & auto-QSO");
    lv_obj_set_pos(f8_tx_lbl, 6, 1);

    mk_btn(parent,   8, 136, 70, 26, "MODE",     on_f8_mode);
    mk_btn(parent,  82, 136, 74, 26, "SLOT A/B", on_f8_slot);
    mk_btn(parent, 160, 136, 56, 26, "40m",      on_f8_40m);
    mk_btn(parent, 220, 136, 56, 26, "20m",      on_f8_20m);
    mk_btn(parent, 280, 136, 86, 26, "TX CQ",    on_f8_tx);
    lv_obj_t *ab = ui_box(parent, 370, 136, 102, 26);
    ui_tile_style(ab, UI_TILE_NORMAL);
    lv_obj_add_flag(ab, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(ab, on_f8_auto, LV_EVENT_CLICKED, NULL);
    f8_auto_btn_lbl = ui_text(ab, &ui_font_semi_12, UI_FG, f8_auto_short[f8_auto_qso % 5]);
    lv_obj_center(f8_auto_btn_lbl);
}

void ft8_ui_close(void)
{
    f8_close_auto_pop();
    f8_open = 0; f8_parent = f8_slot_lbl = f8_slot_bar = f8_tx_box = f8_tx_lbl = f8_auto_btn_lbl = NULL;
    ft8_engine_set_active(0, 0);
    for (int r = 0; r < FT8_ROWS; r++)
        f8_rbox[r] = f8_rlbl[r] = f8_f1[r] = f8_f2[r] = f8_f3[r] = f8_fv[r] = NULL;
}

void ft8_ui_update(void)
{
    if (!f8_open || !f8_slot_lbl) return;
    static const char *mn[] = { "FT8", "FT4", "JS8" };
    int slot_ds = (f8_submode == 1) ? 75 : 150; /* Exact 7.5s for FT4, 15.0s for FT8/JS8 */
    int ds = gps.time_ok ? ((gps.mm * 60 + gps.ss) * 10 + (int)((xTaskGetTickCount() * portTICK_PERIOD_MS) % 1000) / 100) : 0;
    int slot = ds / slot_ds;
    int in_slot = ds % slot_ds;

    if (gps.time_ok && slot != f8_rx_slot) {
        f8_rx_slot = slot;
        f8_rx_slot_seq++;
        ft8_engine_trigger_decode();
    }

    /* For Chase modes (2=Strongest, 3=Weakest, 4=Auto), wait 600ms into slot for decode pass,
     * then select the strongest or weakest CQ from the completed slot before transmitting! */
    if (f8_auto_qso >= 2 && !f8_target[0] && in_slot >= 6 && in_slot <= 20) {
        f8_pick_chase_target(f8_auto_qso == 3);
    }

    if ((f8_auto_qso || f8_arm_once) && gps.time_ok && slot != f8_last_slot &&
        ((slot & 1) == f8_tx_slot || f8_arm_once) && !radio_dig_tx_busy()) {
        int can_tx = 1;
        if (!f8_arm_once && (f8_auto_qso == 2 || f8_auto_qso == 3) && !f8_target[0])
            can_tx = 0;                 /* Pure Chase modes stay RX until a CQ is picked! */
        if (can_tx && in_slot >= 5) {   /* Start cleanly right after slot decode completes */
            f8_last_slot = slot;
            f8_arm_once = 0;
            f8_build_and_tx();
        }
    }

    char h[72];
    lv_snprintf(h, sizeof h, "%s | SLOT %s | UTC %02d:%02d:%02d | LOG:%lu | %s",
                mn[f8_submode], f8_tx_slot ? "B(ODD)" : "A(EVN)",
                gps.hh, gps.mm, gps.ss, (unsigned long)qso_logged_cnt,
                radio_dig_tx_busy() ? "TX!" : (f8_auto_qso ? (f8_target[0] ? f8_target : "AUTO") : "RX"));
    lv_label_set_text(f8_slot_lbl, h);

    if (f8_slot_bar) {
        lv_obj_set_width(f8_slot_bar, 4 + (in_slot * 124) / slot_ds);
        lv_obj_set_style_bg_color(f8_slot_bar, ui_c(radio_dig_tx_busy() ? 0xFF5A5A : 0x40CEEC), 0);
    }

    if (f8_tx_lbl && f8_tx_box) {
        char tb[72];
        if (radio_dig_tx_busy()) {
            lv_snprintf(tb, sizeof tb, "TX ON AIR (1500Hz): %s", f8_last_tx[0] ? f8_last_tx : "...");
            lv_obj_set_style_border_color(f8_tx_box, ui_c(0xFF5A5A), 0);
            lv_obj_set_style_text_color(f8_tx_lbl, ui_c(0xFF8080), 0);
        } else if (f8_target[0]) {
            lv_snprintf(tb, sizeof tb, "QSO -> %s (Stage %d/4) | Last TX: %s",
                        f8_target, f8_stage ? f8_stage : 1, f8_last_tx[0] ? f8_last_tx : "Next slot");
            lv_obj_set_style_border_color(f8_tx_box, ui_c(0xFFB840), 0);
            lv_obj_set_style_text_color(f8_tx_lbl, ui_c(0xFFE080), 0);
        } else if (f8_auto_qso) {
            lv_snprintf(tb, sizeof tb, "%s (Slot %s) | Last TX: %s",
                        f8_auto_names[f8_auto_qso % 5], f8_tx_slot ? "B" : "A",
                        f8_last_tx[0] ? f8_last_tx : "Listening...");
            lv_obj_set_style_border_color(f8_tx_box, ui_c(0x40CEEC), 0);
            lv_obj_set_style_text_color(f8_tx_lbl, ui_c(0x40CEEC), 0);
        } else {
            lv_snprintf(tb, sizeof tb, "RX ONLY | Tap any green CQ row to call & auto-QSO");
            lv_obj_set_style_border_color(f8_tx_box, ui_c(UI_EDGE), 0);
            lv_obj_set_style_text_color(f8_tx_lbl, ui_c(UI_DIM), 0);
        }
        lv_label_set_text(f8_tx_lbl, tb);
    }

    if (f8_scroll > 0 && f8_scroll + FT8_ROWS > f8_row_n)
        f8_scroll = f8_row_n > FT8_ROWS ? f8_row_n - FT8_ROWS : 0;
    for (int r = 0; r < FT8_ROWS; r++) {
        int idx = f8_row_n - 1 - (f8_scroll + r);
        if (idx >= 0 && idx < f8_row_n) {
            const struct ft8_rx_row *x = &f8_rows[idx];
            lv_obj_set_style_bg_opa(f8_f1[r], LV_OPA_COVER, 0);
            lv_obj_set_style_bg_opa(f8_f2[r], LV_OPA_COVER, 0);
            lv_obj_set_style_bg_opa(f8_f3[r], LV_OPA_COVER, 0);
            if (!strcmp(x->cc, "UK")) {
                lv_obj_set_style_bg_color(f8_f1[r], ui_c(0xFFFFFF), 0);
                lv_obj_set_style_bg_color(f8_f2[r], ui_c(0xCE1124), 0);
                lv_obj_set_style_bg_color(f8_f3[r], ui_c(0xFFFFFF), 0);
                lv_obj_set_style_bg_color(f8_fv[r], ui_c(0xCE1124), 0);
                lv_obj_set_style_bg_opa(f8_fv[r], LV_OPA_COVER, 0);
            } else {
                lv_obj_set_style_bg_color(f8_f1[r], ui_c(x->fc1), 0);
                lv_obj_set_style_bg_color(f8_f2[r], ui_c(x->fc2), 0);
                lv_obj_set_style_bg_color(f8_f3[r], ui_c(x->fc3), 0);
                lv_obj_set_style_bg_opa(f8_fv[r], LV_OPA_TRANSP, 0);
            }
            char line[64];
            lv_snprintf(line, sizeof line, "%s %+03d %4dHz [%s] %s",
                        x->utc, x->snr, x->hz, x->cc, x->msg);
            lv_label_set_text(f8_rlbl[r], line);
            lv_obj_set_style_border_color(f8_rbox[r], ui_c(x->is_to_me ? 0xFF7090 : UI_EDGE), 0);
            lv_obj_set_style_text_color(f8_rlbl[r], ui_c(x->is_to_me ? 0xFF80A0 : x->is_cq ? 0x60DC8C : 0xECF0F5), 0);
        } else {
            lv_obj_set_style_bg_opa(f8_f1[r], LV_OPA_TRANSP, 0);
            lv_obj_set_style_bg_opa(f8_f2[r], LV_OPA_TRANSP, 0);
            lv_obj_set_style_bg_opa(f8_f3[r], LV_OPA_TRANSP, 0);
            lv_obj_set_style_bg_opa(f8_fv[r], LV_OPA_TRANSP, 0);
            lv_obj_set_style_border_color(f8_rbox[r], ui_c(UI_EDGE), 0);
            if (f8_row_n > 0) lv_label_set_text(f8_rlbl[r], "");
        }
    }
}

void img_ws_audio(int16_t s)
{
    if (ss_open) sstv_sample(s);
    if (f8_open) {
        ft8_engine_sample(s);
        float x = fabsf((float)s * (1.0f / 32768.0f));
        f8_sig_rms = 0.995f * f8_sig_rms + 0.005f * x;
    }
    extern void nbtv_sample_in(int16_t s);
    nbtv_sample_in(s);
}

/* Web GUI FT8 / FT4 / JS8 live RX rows + interactive TX / Reply / Slot / Auto */
int ft8_web_append_json(char *out, int p, int max)
{
    static const char *mnames[3] = { "FT8", "FT4", "JS8" };
    p += lv_snprintf(out + p, max - p, "\"ft8\":{\"open\":%d,\"mode\":\"%s\",\"slot\":\"%s\",\"auto\":%d,\"tgt\":\"%s\",\"rows\":[",
                     f8_open ? 1 : 0, mnames[f8_submode % 3], f8_tx_slot ? "B" : "A", f8_auto_qso ? 1 : 0, f8_target);
    for (int i = 0; i < f8_row_n && p + 100 < max; i++) {
        if (i) out[p++] = ',';
        p += lv_snprintf(out + p, max - p, "{\"t\":\"%s\",\"snr\":%d,\"hz\":%d,\"call\":\"%s\",\"cc\":\"%s\",\"cq\":%d,\"msg\":\"%s\"}",
                         f8_rows[i].utc, f8_rows[i].snr, f8_rows[i].hz,
                         f8_rows[i].call, f8_rows[i].cc, f8_rows[i].is_cq, f8_rows[i].msg);
    }
    p += lv_snprintf(out + p, max - p, "]}");
    return p;
}

int ft8_web_tx(const char *arg, char *resp, int resp_sz)
{
    if (!strcmp(arg, "STOP")) {
        radio_dig_tx_abort(); f8_auto_qso = 0;
        lv_snprintf(resp, resp_sz, "FT8 TX Stopped");
        return 0;
    }
    if (!strcmp(arg, "SLOT")) {
        f8_tx_slot = !f8_tx_slot;
        lv_snprintf(resp, resp_sz, "FT8 Slot %s", f8_tx_slot ? "B (ODD)" : "A (EVN)");
        return 0;
    }
    if (!strcmp(arg, "AUTO")) {
        f8_auto_qso = !f8_auto_qso;
        lv_snprintf(resp, resp_sz, "FT8 Auto-QSO %s", f8_auto_qso ? "ON" : "OFF");
        return 0;
    }
    if (!strcmp(arg, "MODE")) {
        f8_submode = (f8_submode + 1) % 3;
        ft8_engine_set_active(f8_open, f8_submode == 1);
        static const char *mnames[3] = { "FT8", "FT4", "JS8" };
        lv_snprintf(resp, resp_sz, "Mode: %s", mnames[f8_submode]);
        return 0;
    }
    if (!strcmp(arg, "CQ")) {
        f8_target[0] = 0;
        f8_build_and_tx();
        lv_snprintf(resp, resp_sz, "TX FT8 CQ!");
        return 0;
    }
    if (!strncmp(arg, "REPLY ", 6)) {
        m_strcopy(f8_target, arg + 6, sizeof f8_target);
        f8_build_and_tx();
        lv_snprintf(resp, resp_sz, "TX FT8 Reply -> %s", f8_target);
        return 0;
    }
    /* Custom FT8 / FT4 message via real kgoba/ft8_lib LDPC encoder */
    if (radio_dig_tx_busy()) { lv_snprintf(resp, resp_sz, "TX Busy"); return -1; }
    uint8_t tones[110];
    int nt = ft8_engine_encode(f8_submode == 1, arg, tones);
    if (nt <= 0) { lv_snprintf(resp, resp_sz, "Invalid FT8 msg (use std call/grid)"); return -1; }
    uint32_t sp = (f8_submode == 1) ? 20833u : 6250u;
    uint32_t dur = (f8_submode == 1) ? 48000u : 160000u;
    for (int i = 0; i < nt; i++) f8_tx_tones[i] = 1500000u + (uint32_t)tones[i] * sp;
    radio_dig_tx_start(f8_tx_tones, nt, dur, 0x3800);
    f8_tx_cnt++;
    f8_push_row("TX", arg, 0, 1500, 0);
    lv_snprintf(resp, resp_sz, "TX FT8: %.26s", arg);
    return 0;
}

/* ============================================================================
 * 4. NBTV (NARROWBAND 32-LINE COLOUR TV): SSB & WIDE FM (Frame-Sequential RGB)
 * ============================================================================ */
#define NBTV_W  48
#define NBTV_H  32
#define NBTV_CW 144
#define NBTV_CH  96

static uint16_t nbtv_fb[NBTV_CW * NBTV_CH];
static uint8_t nb_plane[3][NBTV_W * NBTV_H];
static lv_obj_t *nb_canvas, *nb_tx_canvas, *nb_info, *nb_tx_lbl;
static volatile int nb_open;
static int nb_mode;                     /* 0: SSB Colour (2.4kHz), 1: WFM Colour (12.5fps) */
static int nb_band;                     /* 0: 7.074 USB, 1: 144.500 FM, 2: 432.600 WFM */
static int nb_line, nb_lpos, nb_sync_cnt, nb_rgb, nb_locked, nb_frames, nb_dirty, nb_demo;
static float nb_ph, nb_i1, nb_q1, nb_i, nb_q, nb_pi, nb_pq, nb_freq, nb_dc;
static float nb_pacc[NBTV_W];
static uint16_t nb_pn[NBTV_W];

static void nb_render_frame(void)
{
    for (int y = 0; y < NBTV_H; y++) {
        for (int x = 0; x < NBTV_W; x++) {
            int idx = y * NBTV_W + x;
            uint16_t c = mk565(nb_plane[0][idx], nb_plane[1][idx], nb_plane[2][idx]);
            for (int dy = 0; dy < 3; dy++) {
                uint16_t *row = &nbtv_fb[(y * 3 + dy) * NBTV_CW + x * 3];
                row[0] = row[1] = row[2] = c;
            }
        }
    }
    nb_dirty = 1;
}

static void nb_finish_line(void)
{
    if (nb_line >= 0 && nb_line < NBTV_H) {
        int p = nb_rgb % 3;
        for (int x = 0; x < NBTV_W; x++) {
            if (nb_pn[x]) {
                int v;
                if (nb_mode == 0) {
                    v = (int)(((nb_pacc[x] / (float)nb_pn[x]) - 1500.0f) * (255.0f / 800.0f));
                } else {
                    v = (int)(((nb_pacc[x] / (float)nb_pn[x]) + 0.25f) * (255.0f / 1.10f));
                }
                if (v < 0) v = 0;
                if (v > 255) v = 255;
                nb_plane[p][nb_line * NBTV_W + x] = (uint8_t)v;
            }
        }
    }
    memset(nb_pacc, 0, sizeof nb_pacc);
    memset(nb_pn, 0, sizeof nb_pn);
    if (++nb_line >= NBTV_H) {
        nb_line = 0;
        nb_rgb = (nb_rgb + 1) % 3;
        nb_frames++;
        nb_render_frame();
    }
}

void nbtv_sample_in(int16_t s)
{
    if (!nb_open) return;
    float x = (float)s * (1.0f / 32768.0f);
    if (nb_mode == 0) {
        /* SSB 300-2700 Hz FM-subcarrier demodulator */
        nb_ph += 2.0f * PI_F * 1900.0f / FS_AUD;
        if (nb_ph > 2.0f * PI_F) nb_ph -= 2.0f * PI_F;
        nb_i1 = 0.82f * nb_i1 + 0.18f * x * cosf(nb_ph);
        nb_q1 = 0.82f * nb_q1 - 0.18f * x * sinf(nb_ph);
        float i = 0.82f * nb_i + 0.18f * nb_i1;
        float q = 0.82f * nb_q + 0.18f * nb_q1;
        float dph = atan2f(q * nb_pi - i * nb_pq, i * nb_pi + q * nb_pq);
        nb_pi = nb_i = i; nb_pq = nb_q = q;
        float f = 1900.0f + dph * (FS_AUD / (2.0f * PI_F));
        if (f < 900.0f) f = 900.0f;
        if (f > 2600.0f) f = 2600.0f;
        nb_freq = 0.70f * nb_freq + 0.30f * f;

        if (nb_freq < 1350.0f) {
            nb_sync_cnt++;
            return;
        }
        if (nb_sync_cnt >= 60) {        /* >= 3.75 ms: Frame Sync! */
            nb_locked = 1;
            nb_line = 0; nb_lpos = 0;
            nb_rgb = (nb_freq < 1750.0f) ? 0 : (nb_freq < 2050.0f) ? 1 : 2;
            memset(nb_pacc, 0, sizeof nb_pacc); memset(nb_pn, 0, sizeof nb_pn);
        } else if (nb_sync_cnt >= 16) { /* >= 1.0 ms: Horizontal Sync */
            if (nb_locked && nb_lpos > 120) nb_finish_line();
            nb_locked = 1;
            nb_lpos = 0;
        }
        nb_sync_cnt = 0;
        if (!nb_locked) return;
        int p = nb_lpos++;
        if (p < 192) {
            int col = (p * NBTV_W) / 192;
            nb_pacc[col] += nb_freq;
            nb_pn[col]++;
        } else if (nb_lpos >= 210) {
            nb_finish_line();
            nb_lpos = 0;
        }
    } else {
        /* Wide FM 32-line 12.5 fps (40 samples/line = 2.5 ms/line) */
        nb_dc = 0.999f * nb_dc + 0.001f * x;
        float v = x - nb_dc;
        nb_freq = 1500.0f + (v + 0.5f) * 800.0f;
        if (v < -0.32f) {
            nb_sync_cnt++;
            return;
        }
        if (nb_sync_cnt >= 16) {        /* >= 1.0 ms: Frame Sync */
            nb_locked = 1; nb_line = 0; nb_lpos = 0;
            nb_rgb = (nb_rgb + 1) % 3;
            nb_frames++;
            nb_render_frame();
        } else if (nb_sync_cnt >= 3) {  /* Horizontal Sync */
            if (nb_locked && nb_lpos > 24) nb_finish_line();
            nb_locked = 1; nb_lpos = 0;
        }
        nb_sync_cnt = 0;
        if (!nb_locked) return;
        int p = nb_lpos++;
        if (p < 36) {
            int col = (p * NBTV_W) / 36;
            nb_pacc[col] += v;
            nb_pn[col]++;
        } else if (nb_lpos >= 40) {
            nb_finish_line();
            nb_lpos = 0;
        }
    }
}

/* Streaming Colour NBTV TX (250 us symbols)
 * Card 0: Static SMPTE Colour Bars
 * Card 1: Chertsey Radio Club Animated Radar Sweep + Pulsing Beacon + Scrolling Banner */
static int nb_tx_is_wfm;

static int nb_anim_rgb(int cyc, int x, int y, int plane)
{
    if ((tx_card_idx & 1) == 0) {
        int sy = (y * TXP_H) / NBTV_H;
        int sx = (x * TXP_W) / NBTV_W;
        if (sx >= TXP_W) sx = TXP_W - 1;
        uint16_t c = sstv_tx_prev[sy * TXP_W + sx];
        return (plane == 0) ? (((c >> 11) & 0x1F) * 255 / 31)
             : (plane == 1) ? (((c >> 5) & 0x3F) * 255 / 63)
                            : ((c & 0x1F) * 255 / 31);
    }
    /* Chertsey Animated Radar (48x32): fast integer LUT, zero floats! */
    static const int8_t dir[16][2] = {
        {16,0},{15,6},{11,11},{6,15},{0,16},{-6,15},{-11,11},{-15,6},
        {-16,0},{-15,-6},{-11,-11},{-6,-15},{0,-16},{6,-15},{11,-11},{15,-6}
    };
    int r = 8, g = 22, b = 48;          /* Deep Chertsey Blue */
    int cx = 24, cy = 12;
    int dx = x - cx, dy = y - cy;
    int d2 = dx * dx + dy * dy;
    int ring = 50 + ((cyc & 3) * 14);   /* Pulsing gold radar ring */
    if (d2 >= ring - 14 && d2 <= ring + 14) { r = 255; g = 190; b = 40; }
    if (d2 <= 6) { r = 64; g = 240; b = 140; } /* Centre beacon */
    /* Rotating green radar sweep beam */
    int a = cyc & 15;
    int dot = dx * dir[a][0] + dy * dir[a][1];
    int cross = dx * dir[a][1] - dy * dir[a][0];
    if (dot >= 0 && d2 <= 144 && cross >= -16 && cross <= 16) {
        r = 32; g = 255; b = 120;
    }
    /* Bottom scrolling CRC / CHERTSEY banner (y >= 24): 3x5 pixel letters "C R C * I O 9 1 *" */
    if (y == 23) { r = 64; g = 206; b = 236; }
    else if (y >= 24) {
        static const uint16_t gly[8] = {
            /* C */ 0x7497, /* R */ 0x75E5, /* C */ 0x7497, /* * */ 0x0520,
            /* I */ 0x7247, /* O */ 0x7557, /* 9 */ 0x7571, /* 1 */ 0x2647
        };
        int sx = (x + cyc * 2) % 48;
        int ch = sx / 6, cx2 = sx % 6, cy2 = y - 25;
        r = 14; g = 28; b = 22;
        if (cy2 >= 0 && cy2 < 5 && cx2 < 3 && ch < 8) {
            int bit = (4 - cy2) * 3 + (2 - cx2);
            if ((gly[ch] >> bit) & 1) { r = 255; g = 200; b = 40; }
        }
    }
    return (plane == 0) ? r : (plane == 1) ? g : b;
}

static uint32_t nb_tx_gen(int i)
{
    if (!nb_tx_is_wfm) {
        /* SSB Colour: 18 frames (6 RGB cycles), 1824 syms/frame (32 sync + 32*56) */
        int f = i / 1824, j = i % 1824;
        int plane = f % 3, cyc = f / 3;
        if (j < 20) return 1100000u;    /* 5 ms Frame Sync */
        if (j < 32) return (plane == 0) ? 1600000u : (plane == 1) ? 1900000u : 2200000u;
        int k = j - 32;
        int line = k / 56, s = k % 56;
        if (s < 8) return 1200000u;     /* 2 ms H-Sync */
        int val = nb_anim_rgb(cyc, s - 8, line, plane);
        return 1500000u + (uint32_t)val * 800000u / 255u;
    } else {
        /* WFM 12.5 fps Colour: 60 frames (20 RGB cycles), 326 syms/frame (6 V-sync + 32*10) */
        int f = i / 326, j = i % 326;
        int plane = f % 3, cyc = f / 3;
        if (j < 6) return 1100000u;     /* 1.5 ms Frame Sync */
        int k = j - 6;
        int line = k / 10, s = k % 10;
        if (s == 0) return 1200000u;    /* 250 us H-Sync */
        int x = ((s - 1) * NBTV_W) / 9;
        int val = nb_anim_rgb(cyc, x, line, plane);
        return 1500000u + (uint32_t)val * 800000u / 255u;
    }
}

static void on_nb_band(lv_event_t *e)
{
    (void)e;
    nb_band = (nb_band + 1) % 3;
    if (nb_band == 0)      radio_request(7074000u, RADIO_USB);
    else if (nb_band == 1) radio_request(144500000u, RADIO_FM);
    else                   radio_request(432600000u, RADIO_WFM);
}
static void on_nb_mode(lv_event_t *e) { (void)e; nb_mode = !nb_mode; nb_locked = 0; nb_sync_cnt = 0; }
static void on_nb_card(lv_event_t *e)
{
    (void)e;
    tx_card_idx = (tx_card_idx + 1) % 2;
    sstv_draw_tx_preview();
    if (nb_tx_canvas) lv_obj_invalidate(nb_tx_canvas);
    if (nb_tx_lbl) lv_label_set_text(nb_tx_lbl, (tx_card_idx & 1) ? "TX: CHERTSEY" : "TX: MX0MXO");
}
static void on_nb_demo(lv_event_t *e)
{
    (void)e;
    nb_demo = !nb_demo;
    if (nb_demo) {
        tx_card_idx = 1;
        sstv_draw_tx_preview();
        if (nb_tx_canvas) lv_obj_invalidate(nb_tx_canvas);
        if (nb_tx_lbl) lv_label_set_text(nb_tx_lbl, "TX: CHERTSEY");
    }
    menu_ui_note(nb_demo ? "Chertsey NBTV Demo ON" : "NBTV Demo OFF");
}
static void on_nb_clr(lv_event_t *e)
{
    (void)e;
    nb_demo = 0;
    memset(nbtv_fb, 0, sizeof nbtv_fb);
    memset(nb_plane, 0, sizeof nb_plane);
    nb_line = nb_lpos = nb_locked = nb_frames = 0;
    if (nb_canvas) lv_obj_invalidate(nb_canvas);
}
static void on_nb_tx(lv_event_t *e)
{
    (void)e;
    if (radio_dig_tx_busy()) { radio_dig_tx_abort(); menu_ui_note("NBTV TX stopped"); return; }
    nb_tx_is_wfm = nb_mode;
    int syms = nb_tx_is_wfm ? (60 * 326) : (18 * 1824);
    if (radio_dig_tx_start_gen(nb_tx_gen, syms, 250u, 0x3800) == 0)
        menu_ui_note(nb_tx_is_wfm ? "TX NBTV WFM Colour (5s)" : "TX NBTV SSB Colour (8s)");
}

void nbtv_ui_open(lv_obj_t *parent)
{
    nb_open = 1; radio_want_audio = 1;
    sstv_draw_tx_preview();

    nb_canvas = lv_canvas_create(parent);
    lv_canvas_set_buffer(nb_canvas, nbtv_fb, NBTV_CW, NBTV_CH, LV_COLOR_FORMAT_RGB565);
    lv_obj_set_pos(nb_canvas, 8, 24);
    lv_obj_add_flag(nb_canvas, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(nb_canvas, on_nb_demo, LV_EVENT_CLICKED, NULL);
    lv_obj_t *rl = ui_text(parent, &ui_font_semi_12, UI_CYAN, "NBTV 32L (TAP:DEMO)");
    lv_obj_set_pos(rl, 12, 25);

    nb_tx_canvas = lv_canvas_create(parent);
    lv_canvas_set_buffer(nb_tx_canvas, sstv_tx_prev, TXP_W, TXP_H, LV_COLOR_FORMAT_RGB565);
    lv_obj_set_pos(nb_tx_canvas, 160, 32);
    nb_tx_lbl = ui_text(parent, &ui_font_semi_12, UI_AMBER, (tx_card_idx & 1) ? "TX: CHERTSEY" : "TX: MX0MXO");
    lv_obj_set_pos(nb_tx_lbl, 166, 94);

    lv_obj_t *box = ui_box(parent, 288, 22, 184, 108);
    ui_panel_style(box, 4, UI_BG1, UI_BG1, UI_EDGE);
    nb_info = ui_text(box, &ui_font_semi_12, UI_FG, "");
    lv_obj_set_pos(nb_info, 8, 6); lv_obj_set_width(nb_info, 168);

    mk_btn(parent,   8, 136, 78, 26, "BAND",      on_nb_band);
    mk_btn(parent,  90, 136, 90, 26, "SSB/WFM",   on_nb_mode);
    mk_btn(parent, 184, 136, 92, 26, "NEXT CARD", on_nb_card);
    mk_btn(parent, 280, 136, 86, 26, "CLR/SYNC",  on_nb_clr);
    mk_btn(parent, 370, 136, 102, 26, "TX NBTV",  on_nb_tx);
}

void nbtv_ui_close(void) { nb_open = 0; nb_demo = 0; nb_canvas = nb_tx_canvas = nb_info = nb_tx_lbl = NULL; }

void nbtv_ui_update(void)
{
    if (!nb_open || !nb_info) return;
    if (nb_demo) {
        static int demo_cyc;
        int saved = tx_card_idx;
        tx_card_idx = 1;
        for (int y = 0; y < NBTV_H; y++)
            for (int x = 0; x < NBTV_W; x++) {
                int idx = y * NBTV_W + x;
                nb_plane[0][idx] = (uint8_t)nb_anim_rgb(demo_cyc, x, y, 0);
                nb_plane[1][idx] = (uint8_t)nb_anim_rgb(demo_cyc, x, y, 1);
                nb_plane[2][idx] = (uint8_t)nb_anim_rgb(demo_cyc, x, y, 2);
            }
        tx_card_idx = saved;
        demo_cyc++;
        nb_frames++;
        nb_render_frame();
    }
    static const char *const rgb_n[3] = { "R", "G", "B" };
    char st[120];
    lv_snprintf(st, sizeof st, "Mode: %s\nSync: %s (L%d %s)\nFrames: %d\nCard: #%d\nState: %s",
                nb_mode ? "WFM 12.5fps Col" : "SSB 32L Colour",
                nb_demo ? "DEMO LIVE" : (nb_locked ? "LOCKED" : "WAIT SYNC"), nb_line, rgb_n[nb_rgb % 3],
                nb_frames, (tx_card_idx & 1) + 1,
                radio_dig_tx_busy() ? "TX ON AIR" : (nb_demo ? "CHERTSEY CRC!" : "RX Colour RGB"));
    lv_label_set_text(nb_info, st);
    if (nb_dirty && nb_canvas) { nb_dirty = 0; lv_obj_invalidate(nb_canvas); }
}
