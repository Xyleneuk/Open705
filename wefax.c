/*
 * WFAX.APP - HF WEFAX (120 LPM) Decoder -> BMP Saver (ICAP ABI v3)
 * Runs on stock Icom IC-705 & IC-9700 via SQ6EMM ICAP.
 * Tunes in USB-D (e.g. Northwood GYA 4610 / 8040 / 11087 kHz), 8000 Hz audio.
 * Saves received weather fax chart as WEFAX.BMP in the Apps folder.
 * Credits: SQ6EMM (ICAP SDK), VA3BPF (Open705), Chertsey Radio Club.
 * SPDX-License-Identifier: MIT
 */
#include "icap.h"

#define FS 8000.0f
#define TWO_PI 6.2831853f
#define WF_W 400
#define WF_H 240
#define WF_SPL 4000                     /* 120 LPM = 2 lines/sec = 4000 samples @ 8 kHz */
#define BMP_HDR (14 + 40 + 1024)

void *memset(void *d, int c, size_t n) { unsigned char *p = d; while (n--) *p++ = (unsigned char)c; return d; }

static float f_wrap(float x) { while (x > 3.14159265f) x -= TWO_PI; while (x < -3.14159265f) x += TWO_PI; return x; }
static float f_sin(float x) { x = f_wrap(x); float y = 1.27323954f * x - 0.405284735f * x * (x < 0 ? -x : x); return 0.225f * (y * (y < 0 ? -y : y) - y) + y; }
static float f_cos(float x) { return f_sin(x + 1.57079633f); }
static float f_fabs(float x) { return x < 0 ? -x : x; }
static float f_atan2(float y, float x)
{
    float ax = f_fabs(x), ay = f_fabs(y);
    if (ax == 0.0f && ay == 0.0f) return 0.0f;
    float z = (ay <= ax) ? (ay / ax) : (ax / ay);
    float z2 = z * z;
    float a = z * (0.99997726f + z2 * (-0.33262347f + z2 * (0.19354346f + z2 * (-0.11643287f + z2 * 0.05265332f))));
    if (ay > ax) a = 1.57079633f - a;
    if (x < 0.0f) a = 3.14159265f - a;
    if (y < 0.0f) a = -a;
    return a;
}

static void put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static void put16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }

static void fmt_u32(char *dst, int *p, int max, uint32_t v)
{
    char tmp[12]; int n = 0;
    if (!v) tmp[n++] = '0';
    while (v && n < 11) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n > 0 && *p < max - 1) dst[(*p)++] = tmp[--n];
    dst[*p] = 0;
}

static uint8_t img_buf[BMP_HDR + WF_W * WF_H];

static void save_bmp(int rows)
{
    if (rows <= 0) return;
    if (rows > WF_H) rows = WF_H;
    uint32_t img_sz = (uint32_t)(WF_W * rows);
    memset(img_buf, 0, BMP_HDR);
    img_buf[0] = 'B'; img_buf[1] = 'M';
    put32(img_buf + 2, BMP_HDR + img_sz);
    put32(img_buf + 10, BMP_HDR);
    put32(img_buf + 14, 40);
    put32(img_buf + 18, WF_W);
    put32(img_buf + 22, (uint32_t)(-rows));
    put16(img_buf + 26, 1);
    put16(img_buf + 28, 8);
    put32(img_buf + 34, img_sz);
    put32(img_buf + 46, 256);
    for (int i = 0; i < 256; i++) {
        img_buf[54 + i * 4 + 0] = (uint8_t)i;
        img_buf[54 + i * 4 + 1] = (uint8_t)i;
        img_buf[54 + i * 4 + 2] = (uint8_t)i;
    }
    int fd = icap_open("WEFAX.BMP", ICAP_O_WRITE);
    if (fd >= 0) {
        icap_write(fd, img_buf, BMP_HDR + img_sz);
        icap_close(fd);
    }
}

int app_main(const struct icap_svc *svc)
{
    icap_use(svc);
    icap_clear();
    icap_set_line(0, "HF WEFAX 120 LPM -> WEFAX.BMP");
    icap_set_line(1, "GYA: 4610 / 8040 / 11087 kHz");
    icap_set_line(2, "Mode: USB-D  (dial -1.9 kHz)");

    int16_t buf[256];
    float ph = 0, dph = TWO_PI * 1900.0f / FS;
    float i1 = 0, q1 = 0, ii = 0, qq = 0, pi = 1, pq = 0, freq = 1900.0f;
    int col_pos = 0, row = 0, saved_rows = 0;
    uint32_t last_ui = 0;
    float px_acc = 0; int px_n = 0, last_x = -1;

    while (!icap_should_stop()) {
        int n = icap_audio_read(buf, 256);
        if (n <= 0) { icap_sleep_ms(10); continue; }
        for (int k = 0; k < n; k++) {
            float x = (float)buf[k] * (1.0f / 32768.0f);
            ph += dph; if (ph > TWO_PI) ph -= TWO_PI;
            i1 = 0.72f * i1 + 0.28f * x * f_cos(ph);
            q1 = 0.72f * q1 - 0.28f * x * f_sin(ph);
            ii = 0.72f * ii + 0.28f * i1;
            qq = 0.72f * qq + 0.28f * q1;
            float a = f_atan2(qq * pi - ii * pq, ii * pi + qq * pq);
            pi = ii; pq = qq;
            float f = 1900.0f + a * (FS / TWO_PI);
            if (f < 1000.0f) f = 1000.0f;
            if (f > 2800.0f) f = 2800.0f;
            freq = 0.75f * freq + 0.25f * f;

            int px = (col_pos * WF_W) / WF_SPL;
            if (px != last_x && last_x >= 0 && last_x < WF_W && px_n > 0) {
                int lum = (int)(((px_acc / (float)px_n) - 1500.0f) * (255.0f / 800.0f));
                if (lum < 0) lum = 0;
                if (lum > 255) lum = 255;
                img_buf[BMP_HDR + row * WF_W + last_x] = (uint8_t)lum;
                px_acc = 0; px_n = 0;
            }
            last_x = px;
            px_acc += freq;
            px_n++;

            if (++col_pos >= WF_SPL) {
                col_pos = 0; last_x = -1; px_acc = 0; px_n = 0;
                row++;
                if (row >= WF_H) {
                    save_bmp(WF_H);
                    saved_rows = WF_H;
                    row = 0;
                } else if ((row % 30) == 0) {
                    save_bmp(row);
                    saved_rows = row;
                }
            }
        }
        uint32_t now = icap_ticks();
        if (now - last_ui >= 500) {
            last_ui = now;
            char st[48] = "Line: "; int p = 6;
            fmt_u32(st, &p, sizeof st, (uint32_t)row);
            st[p++] = '/';
            fmt_u32(st, &p, sizeof st, WF_H);
            icap_set_line(4, st);
            char st2[48] = "Tone: "; p = 6;
            fmt_u32(st2, &p, sizeof st2, (uint32_t)freq);
            st2[p++] = ' '; st2[p++] = 'H'; st2[p++] = 'z'; st2[p] = 0;
            icap_set_line(5, st2);
            char st3[48] = "Saved rows: "; p = 12;
            fmt_u32(st3, &p, sizeof st3, (uint32_t)saved_rows);
            icap_set_line(6, st3);
        }
    }
    if (row > 0) save_bmp(row);
    return 0;
}
