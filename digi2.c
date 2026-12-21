/*
 * DIGI2.APP - 2-in-1 POCSAG + Streaming WEFAX Bundle for ICAP ABI v3 (1 app slot!)
 * Registers: POCS (POCSAG 512/1200/2400), WFAX (HF WEFAX 120 LPM -> WEFAX.BMP)
 * WFAX streams 400-byte rows straight to SD (<2 KB BSS total!).
 * Credits: Dawid SQ6EMM (ICAP SDK), VA3BPF (Open705), Chertsey Radio Club.
 * SPDX-License-Identifier: MIT
 */
#include "icap.h"

#define FS 8000.0f
#define TWO_PI 6.2831853f
#define POCSAG_SYNC     0x7CD215D8u
#define POCSAG_SYNC_INV 0x832DEA27u
#define POCSAG_IDLE     0x7A89C197u

void *memset(void *d, int c, size_t n) { unsigned char *p = d; while (n--) *p++ = (unsigned char)c; return d; }

static float f_wrap(float x) { while (x > 3.14159265f) x -= TWO_PI; while (x < -3.14159265f) x += TWO_PI; return x; }
static float f_sin(float x) { x = f_wrap(x); float y = 1.27323954f * x - 0.405284735f * x * (x < 0 ? -x : x); return 0.225f * (y * (y < 0 ? -y : y) - y) + y; }
static float f_cos(float x) { return f_sin(x + 1.57079633f); }
static float f_fabs(float x) { return x < 0 ? -x : x; }
static float f_atan2(float y, float x)
{
    float ax = f_fabs(x), ay = f_fabs(y);
    if (ax == 0 && ay == 0) return 0;
    float z = (ay <= ax) ? (ay / ax) : (ax / ay), z2 = z * z;
    float a = z * (0.99997726f + z2 * (-0.33262347f + z2 * (0.19354346f + z2 * (-0.11643287f + z2 * 0.05265332f))));
    if (ay > ax) a = 1.57079633f - a;
    if (x < 0) a = 3.14159265f - a;
    return y < 0 ? -a : a;
}

static int eq4(const char *a, const char *b) { return a[0]==b[0] && a[1]==b[1] && a[2]==b[2] && a[3]==b[3]; }
static void put32(uint8_t *p, uint32_t v) { p[0]=v; p[1]=v>>8; p[2]=v>>16; p[3]=v>>24; }
static void put16(uint8_t *p, uint16_t v) { p[0]=v; p[1]=v>>8; }
static void fmt_u32(char *dst, int *p, int max, uint32_t v)
{
    char tmp[12]; int n = 0; if (!v) tmp[n++] = '0';
    while (v && n < 11) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n > 0 && *p < max - 1) dst[(*p)++] = tmp[--n];
    dst[*p] = 0;
}

/* ---- POCSAG 512/1200/2400 ---- */
struct poc_dec {
    int baud, synced, sync_inv, bit_cnt, word_idx, last_bit, in_msg, raw_n;
    uint32_t phase, shift, cur_ric, raw_w[28];
};
static uint32_t tot_s, tot_w, tot_m;

static uint32_t bch_syn(uint32_t cw)
{
    uint32_t r = cw >> 1;
    for (int i = 30; i >= 10; i--) if (r & (1u << i)) r ^= 0x769u << (i - 10);
    return r & 0x3FFu;
}
static int bch_fix(uint32_t *cw)
{
    if (!bch_syn(*cw)) return 1;
    for (int i = 0; i < 31; i++) { uint32_t t = *cw ^ (1u << (i + 1)); if (!bch_syn(t)) { *cw = t; return 1; } }
    return 0;
}
static void poc_flush(struct poc_dec *d)
{
    if (!d->in_msg || !d->raw_n) { d->in_msg=0; d->raw_n=0; return; }
    char msg[64]; int ml=0, ab=0; uint32_t acc=0;
    for (int i = 0; i < d->raw_n && ml < 50; i++) {
        acc = (acc << 20) | (d->raw_w[i] & 0xFFFFFu); ab += 20;
        while (ab >= 7 && ml < 50) {
            ab -= 7; uint8_t raw = (uint8_t)((acc >> ab) & 0x7Fu), ch = 0;
            for (int b = 0; b < 7; b++) ch |= (uint8_t)(((raw >> b) & 1u) << (6 - b));
            if (ch == 0 || ch == 3 || ch == 4) { ab = 0; break; }
            if (ch >= 0x20 && ch <= 0x7E) msg[ml++] = (char)ch;
        }
    }
    if (ml >= 2) {
        char out[96]; int p=0; out[p++]='R'; out[p++]='I'; out[p++]='C'; out[p++]=' ';
        fmt_u32(out, &p, sizeof out, d->cur_ric);
        if (p < (int)sizeof(out)-4) { out[p++]=':'; out[p++]=' '; }
        for (int i = 0; i < ml && p < (int)sizeof(out)-1; i++) out[p++] = msg[i];
        out[p]=0; icap_decode_out(out); tot_m++;
    }
    d->in_msg=0; d->raw_n=0;
}
static void poc_word(struct poc_dec *d, uint32_t cw)
{
    if (cw == POCSAG_SYNC) { d->word_idx=0; tot_s++; return; }
    if (!bch_fix(&cw)) { if (d->word_idx>=16) d->synced=0; return; }
    tot_w++;
    if (cw == POCSAG_IDLE) { poc_flush(d); return; }
    if (!(cw & 0x80000000u)) {
        poc_flush(d);
        d->cur_ric = (((cw >> 13) & 0x3FFFFu) << 3) | (((uint32_t)d->word_idx >> 1) & 7u);
        d->in_msg=1; d->raw_n=0;
    } else if (d->in_msg && d->raw_n < 28) d->raw_w[d->raw_n++] = (cw >> 11) & 0xFFFFFu;
}
static void poc_bit(struct poc_dec *d, int bit)
{
    d->shift = (d->shift << 1) | (uint32_t)(bit & 1);
    if (!d->synced) {
        if (__builtin_popcount(d->shift ^ POCSAG_SYNC) <= 1) { d->synced=1; d->sync_inv=0; d->bit_cnt=0; d->word_idx=0; tot_s++; }
        else if (__builtin_popcount(d->shift ^ POCSAG_SYNC_INV) <= 1) { d->synced=1; d->sync_inv=1; d->bit_cnt=0; d->word_idx=0; tot_s++; }
        return;
    }
    if (++d->bit_cnt == 32) {
        uint32_t cw = d->sync_inv ? ~d->shift : d->shift;
        d->bit_cnt=0; poc_word(d, cw);
        if (++d->word_idx > 16) d->synced=0;
    }
}
static void run_pocsag(void)
{
    icap_set_line(0, "POCSAG 512/1200/2400 (DIGI2)");
    icap_set_line(1, "DAPNET: 439.9875 MHz FM");
    static struct poc_dec dec[3] = { {512}, {1200}, {2400} };
    int16_t buf[256]; int32_t dc=0; uint32_t last_ui=0;
    while (!icap_should_stop()) {
        int n = icap_audio_read(buf, 256);
        if (n <= 0) { icap_sleep_ms(10); continue; }
        for (int k = 0; k < n; k++) {
            int16_t s = buf[k]; dc += (((int32_t)s << 8) - dc) >> 9;
            int bit = (s > (dc >> 8)) ? 1 : 0;
            for (int i = 0; i < 3; i++) {
                struct poc_dec *d = &dec[i];
                if (bit != d->last_bit) { d->last_bit=bit; d->phase = (uint32_t)((int32_t)d->phase - (((int32_t)d->phase - 0x8000) >> 2)); }
                d->phase += ((uint32_t)d->baud << 16) / 8000u;
                if (d->phase >= 0x10000u) { d->phase -= 0x10000u; poc_bit(d, bit); }
            }
        }
        uint32_t now = icap_ticks();
        if (now - last_ui >= 500) {
            last_ui = now;
            char st[48]="S:"; int p=2; fmt_u32(st,&p,sizeof st,tot_s);
            st[p++]=' '; st[p++]='W'; st[p++]=':'; fmt_u32(st,&p,sizeof st,tot_w);
            st[p++]=' '; st[p++]='M'; st[p++]=':'; fmt_u32(st,&p,sizeof st,tot_m);
            icap_set_line(4, st);
        }
    }
}

/* ---- Streaming HF WEFAX 120 LPM (<2 KB BSS!) ---- */
#define WF_W 400
#define WF_H 240
#define WF_SPL 4000
#define BMP_HDR (14 + 40 + 1024)

static void run_wefax(void)
{
    icap_set_line(0, "HF WEFAX 120 LPM (DIGI2)");
    icap_set_line(1, "GYA: 4610/8040/11087 kHz USB-D");
    icap_set_line(2, "Streaming -> Apps\\WEFAX.BMP");

    static uint8_t hdr[BMP_HDR];
    static uint8_t row_px[WF_W];
    memset(hdr, 0, sizeof hdr);
    hdr[0]='B'; hdr[1]='M';
    put32(hdr+2, BMP_HDR + WF_W * WF_H);
    put32(hdr+10, BMP_HDR);
    put32(hdr+14, 40); put32(hdr+18, WF_W); put32(hdr+22, (uint32_t)(-WF_H));
    put16(hdr+26, 1); put16(hdr+28, 8);
    put32(hdr+34, WF_W * WF_H); put32(hdr+46, 256);
    for (int i = 0; i < 256; i++) hdr[54+i*4] = hdr[54+i*4+1] = hdr[54+i*4+2] = (uint8_t)i;

    int fd = icap_open("WEFAX.BMP", ICAP_O_WRITE);
    if (fd >= 0) icap_write(fd, hdr, sizeof hdr);

    int16_t buf[256];
    float ph=0, dph=TWO_PI*1900.0f/FS, i1=0, q1=0, ii=0, qq=0, pi=1, pq=0, freq=1900.0f, px_acc=0;
    int col_pos=0, row=0, px_n=0, last_x=-1;
    uint32_t last_ui=0;

    while (!icap_should_stop()) {
        int n = icap_audio_read(buf, 256);
        if (n <= 0) { icap_sleep_ms(10); continue; }
        for (int k = 0; k < n; k++) {
            float x = (float)buf[k] * (1.0f / 32768.0f);
            ph += dph; if (ph > TWO_PI) ph -= TWO_PI;
            i1 = 0.72f*i1 + 0.28f*x*f_cos(ph); q1 = 0.72f*q1 - 0.28f*x*f_sin(ph);
            ii = 0.72f*ii + 0.28f*i1; qq = 0.72f*qq + 0.28f*q1;
            float a = f_atan2(qq*pi - ii*pq, ii*pi + qq*pq); pi = ii; pq = qq;
            float f = 1900.0f + a*(FS/TWO_PI); if (f<1000) f=1000; if (f>2800) f=2800;
            freq = 0.75f*freq + 0.25f*f;
            int px = (col_pos * WF_W) / WF_SPL;
            if (px != last_x && last_x >= 0 && last_x < WF_W && px_n > 0) {
                int lum = (int)(((px_acc / (float)px_n) - 1500.0f) * (255.0f / 800.0f));
                row_px[last_x] = (uint8_t)(lum < 0 ? 0 : lum > 255 ? 255 : lum);
                px_acc = 0; px_n = 0;
            }
            last_x = px; px_acc += freq; px_n++;
            if (++col_pos >= WF_SPL) {
                col_pos = 0; last_x = -1; px_acc = 0; px_n = 0;
                if (fd >= 0 && row < WF_H) icap_write(fd, row_px, WF_W);
                row++;
                if (row >= WF_H) { if (fd >= 0) { icap_close(fd); fd = -1; } }
            }
        }
        uint32_t now = icap_ticks();
        if (now - last_ui >= 500) {
            last_ui = now;
            char st[32]="Line: "; int p=6; fmt_u32(st,&p,sizeof st,(uint32_t)row);
            st[p++]='/'; fmt_u32(st,&p,sizeof st,WF_H); icap_set_line(4, st);
            char st2[32]="Tone: "; p=6; fmt_u32(st2,&p,sizeof st2,(uint32_t)freq);
            st2[p++]='H'; st2[p++]='z'; st2[p]=0; icap_set_line(5, st2);
        }
    }
    if (fd >= 0) icap_close(fd);
}

int app_main(const struct icap_svc *svc)
{
    icap_use(svc);
    icap_clear();
    char mode[8] = {0};
    icap_mode(mode, sizeof mode);
    if (eq4(mode, "WFAX")) run_wefax();
    else                   run_pocsag();
    return 0;
}
