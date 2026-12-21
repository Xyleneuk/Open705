/*
 * PSK.APP - BPSK31 Decoder (ICAP ABI v3)
 * Runs on stock Icom IC-705 & IC-9700 via SQ6EMM ICAP.
 * SPDX-License-Identifier: MIT
 */
#include "icap.h"

#define FS 8000.0f
#define TWO_PI 6.2831853f

void *memset(void *d, int c, size_t n) { unsigned char *p = d; while (n--) *p++ = (unsigned char)c; return d; }

static float f_wrap(float x) { while (x > 3.14159265f) x -= TWO_PI; while (x < -3.14159265f) x += TWO_PI; return x; }
static float f_sin(float x) { x = f_wrap(x); float y = 1.27323954f * x - 0.405284735f * x * (x < 0 ? -x : x); return 0.225f * (y * (y < 0 ? -y : y) - y) + y; }
static float f_cos(float x) { return f_sin(x + 1.57079633f); }

/* Compact PSK31 Varicode table for printable ASCII */
static char varicode_to_ascii(uint32_t v)
{
    static const struct { uint16_t code; char c; } vt[] = {
        {0x1,' '},{0xB,'e'},{0xD,'t'},{0x17,'o'},{0x1B,'a'},{0x1D,'n'},{0x1F,'i'},
        {0x2B,'s'},{0x2D,'r'},{0x2F,'h'},{0x35,'l'},{0x37,'d'},{0x3B,'c'},{0x3D,'u'},
        {0x3F,'m'},{0x57,'f'},{0x5B,'p'},{0x5D,'g'},{0x5F,'w'},{0x6B,'y'},{0x6D,'b'},
        {0x6F,'v'},{0x75,'k'},{0x77,'x'},{0x7B,'j'},{0x7D,'q'},{0x7F,'z'},
        {0xB7,'E'},{0xBB,'T'},{0xBD,'A'},{0xBF,'O'},{0xD5,'I'},{0xD7,'N'},{0xDB,'S'},
        {0xDD,'H'},{0xDF,'R'},{0xEB,'D'},{0xED,'L'},{0xEF,'C'},{0xF5,'U'},{0xF7,'M'},
        {0xFB,'W'},{0xFD,'F'},{0xFF,'G'},{0x157,'Y'},{0x15B,'P'},{0x15D,'B'},{0x15F,'V'},
        {0x16B,'K'},{0x16D,'J'},{0x16F,'X'},{0x175,'Q'},{0x177,'Z'},
        {0x17B,'0'},{0x17D,'1'},{0x17F,'2'},{0x1AB,'3'},{0x1AD,'4'},{0x1AF,'5'},
        {0x1B5,'6'},{0x1B7,'7'},{0x1BB,'8'},{0x1BD,'9'},{0x55,'.'},{0x5B5,','},{0x1D5,'/'}
    };
    for (int i = 0; i < (int)(sizeof vt / sizeof vt[0]); i++)
        if (vt[i].code == v) return vt[i].c;
    return 0;
}

int app_main(const struct icap_svc *svc)
{
    icap_use(svc);
    icap_clear();
    icap_set_line(0, "BPSK31 DECODER (ICAP)");
    icap_set_line(1, "Center: 1500 Hz  Mode: USB-D");
    icap_set_line(2, "31.25 bps Varicode");

    int16_t buf[256];
    float ph = 0, dph = TWO_PI * 1500.0f / FS;
    float i_lp = 0, q_lp = 0, pi = 1, pq = 0;
    int sym_cnt = 0, zeros = 0, llen = 0;
    uint32_t vreg = 0, chars = 0, last_ui = 0;
    char line[64]; line[0] = 0;

    while (!icap_should_stop()) {
        int n = icap_audio_read(buf, 256);
        if (n <= 0) { icap_sleep_ms(10); continue; }
        for (int k = 0; k < n; k++) {
            float x = (float)buf[k] * (1.0f / 32768.0f);
            ph += dph; if (ph > TWO_PI) ph -= TWO_PI;
            i_lp = 0.96f * i_lp + 0.04f * x * f_cos(ph);
            q_lp = 0.96f * q_lp - 0.04f * x * f_sin(ph);
            if (++sym_cnt >= 256) { /* 8000 / 31.25 = 256 samples/symbol */
                sym_cnt = 0;
                float dot = i_lp * pi + q_lp * pq;
                pi = i_lp; pq = q_lp;
                int bit = (dot >= 0.0f) ? 1 : 0;
                if (bit == 0) {
                    if (++zeros == 2) {
                        uint32_t code = vreg >> 1;
                        vreg = 0;
                        if (code) {
                            char c = varicode_to_ascii(code);
                            if (c) {
                                if (llen < 50) line[llen++] = c;
                                chars++;
                                if (llen >= 42) { line[llen] = 0; icap_decode_out(line); llen = 0; }
                            }
                        }
                    }
                } else {
                    zeros = 0;
                    vreg = (vreg << 1) | 1u;
                    if (vreg > 0xFFFFu) vreg = 0;
                }
            }
        }
        uint32_t now = icap_ticks();
        if (now - last_ui >= 500) {
            last_ui = now;
            line[llen] = 0;
            icap_set_line(6, llen ? line : "Listening...");
        }
    }
    return 0;
}
