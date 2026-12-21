/*
 * CW.APP - Adaptive Morse CW Decoder (ICAP ABI v3)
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

static char morse_to_char(const char *s, int len)
{
    static const struct { const char *m; char c; } tbl[] = {
        {".-",'A'},{"-...",'B'},{"-.-.",'C'},{"-..",'D'},{".",'E'},{"..-.",'F'},
        {"--.",'G'},{"....",'H'},{"..",'I'},{".---",'J'},{"-.-",'K'},{".-..",'L'},
        {"--",'M'},{"-.",'N'},{"---",'O'},{".--.",'P'},{"--.-",'Q'},{".-.",'R'},
        {"...",'S'},{"-",'T'},{"..-",'U'},{"...-",'V'},{".--",'W'},{"-..-",'X'},
        {"-.--",'Y'},{"--..",'Z'},{"-----",'0'},{".----",'1'},{"..---",'2'},
        {"...--",'3'},{"....-",'4'},{".....",'5'},{"-....",'6'},{"--...",'7'},
        {"---..",'8'},{"----.",'9'},{".-.-.-",'.'},{"--..--",','},{"..--..",'?'},
        {"-..-.",'/'},{"-...-",'='}
    };
    for (int i = 0; i < (int)(sizeof tbl / sizeof tbl[0]); i++) {
        int j = 0;
        while (j < len && tbl[i].m[j] && tbl[i].m[j] == s[j]) j++;
        if (j == len && tbl[i].m[j] == 0) return tbl[i].c;
    }
    return '?';
}

static void fmt_u32(char *dst, int *p, int max, uint32_t v)
{
    char tmp[12]; int n = 0;
    if (!v) tmp[n++] = '0';
    while (v && n < 11) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n > 0 && *p < max - 1) dst[(*p)++] = tmp[--n];
    dst[*p] = 0;
}

int app_main(const struct icap_svc *svc)
{
    icap_use(svc);
    icap_clear();
    icap_set_line(0, "CW MORSE DECODER (ICAP)");
    icap_set_line(1, "Tone: 700 Hz  Mode: USB-D");
    icap_set_line(2, "Adaptive WPM tracking");

    int16_t buf[256];
    float ph = 0, dph = TWO_PI * 700.0f / FS, ti = 0, tq = 0, env = 0, noise = 0.002f;
    float dit_s = 600.0f; /* ~16 WPM @ 8 kHz */
    int on = 0, dur = 0, mlen = 0, llen = 0;
    char morse[8], line[64];
    uint32_t last_ui = 0;

    while (!icap_should_stop()) {
        int n = icap_audio_read(buf, 256);
        if (n <= 0) { icap_sleep_ms(10); continue; }
        for (int k = 0; k < n; k++) {
            float x = (float)buf[k] * (1.0f / 32768.0f);
            ph += dph; if (ph > TWO_PI) ph -= TWO_PI;
            ti = 0.96f * ti + 0.04f * x * f_cos(ph);
            tq = 0.96f * tq - 0.04f * x * f_sin(ph);
            float p = ti * ti + tq * tq;
            env = 0.90f * env + 0.10f * p;
            if (env < noise * 2.0f) noise = 0.999f * noise + 0.001f * env;
            else noise = 0.9999f * noise + 0.0001f * env;
            int key = (env > noise * 4.5f && env > 0.00005f);
            dur++;
            if (key != on && dur > 40) {
                if (on) {
                    if (mlen < 7) morse[mlen++] = (dur < dit_s * 2.0f) ? '.' : '-';
                    if (dur < dit_s * 2.0f) dit_s = 0.85f * dit_s + 0.15f * (float)dur;
                    if (dit_s < 240.0f) dit_s = 240.0f;
                    if (dit_s > 1600.0f) dit_s = 1600.0f;
                } else {
                    if (dur > dit_s * 2.2f && mlen > 0) {
                        char ch = morse_to_char(morse, mlen);
                        mlen = 0;
                        if (llen < 50) line[llen++] = ch;
                    }
                    if (dur > dit_s * 5.5f && llen > 0 && line[llen - 1] != ' ') {
                        if (llen < 50) line[llen++] = ' ';
                        if (llen >= 36) { line[llen] = 0; icap_decode_out(line); llen = 0; }
                    }
                }
                on = key;
                dur = 0;
            }
            if (!on && dur > (int)(dit_s * 2.5f) && mlen > 0) {
                char ch = morse_to_char(morse, mlen);
                mlen = 0;
                if (llen < 50) line[llen++] = ch;
            }
        }
        uint32_t now = icap_ticks();
        if (now - last_ui >= 500) {
            last_ui = now;
            uint32_t wpm = (uint32_t)(9600.0f / dit_s);
            char st[32] = "WPM: "; int p = 5;
            fmt_u32(st, &p, sizeof st, wpm);
            icap_set_line(4, st);
            line[llen] = 0;
            icap_set_line(6, llen ? line : "Listening...");
        }
    }
    return 0;
}
