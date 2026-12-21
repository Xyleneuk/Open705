/*
 * RTTY.APP - DWD Pinneberg 50 bd / 450 Hz HF RTTY Weather Decoder (ICAP ABI v3)
 * Runs on stock Icom IC-705 (E/J 1.40/1.41) & IC-9700 (E 1.50) via SQ6EMM ICAP.
 * Credits: SQ6EMM (ICAP SDK & A/B bootloader), VA3BPF (Open705), Chertsey Radio Club.
 * SPDX-License-Identifier: MIT
 */
#include "icap.h"

void *memset(void *d, int c, size_t n) { unsigned char *p = d; while (n--) *p++ = (unsigned char)c; return d; }

#define FS 8000.0f
#define TWO_PI 6.2831853f

/* Fast polynomial sin/cos for freestanding ARM without libm */
static float f_wrap(float x)
{
    while (x > 3.14159265f) x -= TWO_PI;
    while (x < -3.14159265f) x += TWO_PI;
    return x;
}

static float f_sin(float x)
{
    x = f_wrap(x);
    float y = 1.27323954f * x - 0.405284735f * x * (x < 0.0f ? -x : x);
    return 0.225f * (y * (y < 0.0f ? -y : y) - y) + y;
}

static float f_cos(float x) { return f_sin(x + 1.57079633f); }

/* ITA2 Baudot tables (LTRS / FIGS) */
static const char ltrs[32] = {
    0,'E','\n','A',' ','S','I','U','\r','D','R','J','N','F','C','K',
    'T','Z','L','W','H','Y','P','Q','O','B','G',0,'M','X','V',0
};
static const char figs[32] = {
    0,'3','\n','-',' ','\'','8','7','\r','$','4',0,',','!',':','(',
    '5','"',')','2','#','6','0','1','9','?','&',0,'.','/',';',0
};

static int str_len(const char *s) { int n = 0; while (s[n]) n++; return n; }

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
    icap_set_line(0, "RTTY WX 50bd/450Hz (ICAP)");
    icap_set_line(1, "DWD: 4583 / 7646 / 10100.8 kHz");
    icap_set_line(2, "Mode: USB-D  Rate: 8000 Hz");

    int16_t buf[256];
    /* Mark = 1485 Hz, Space = 1035 Hz (center 1260 Hz, 450 Hz shift) */
    float m_ph = 0, s_ph = 0, m_i = 0, m_q = 0, s_i = 0, s_q = 0;
    float m_env = 0, s_env = 0;
    float d_m = TWO_PI * 1485.0f / FS;
    float d_s = TWO_PI * 1035.0f / FS;

    int bit_state = 0;          /* 0=idle(mark), 1=start, 2..6=data, 7=stop */
    int bit_cnt = 0;
    int rx_byte = 0;
    int shift_fig = 0;
    uint32_t chars = 0, last_ui = 0;
    char line[64];
    int llen = 0;
    line[0] = 0;

    while (!icap_should_stop()) {
        int n = icap_audio_read(buf, 256);
        if (n <= 0) {
            icap_sleep_ms(10);
            continue;
        }
        for (int k = 0; k < n; k++) {
            float x = (float)buf[k] * (1.0f / 32768.0f);
            m_ph += d_m; if (m_ph > TWO_PI) m_ph -= TWO_PI;
            s_ph += d_s; if (s_ph > TWO_PI) s_ph -= TWO_PI;

            m_i = 0.94f * m_i + 0.06f * x * f_cos(m_ph);
            m_q = 0.94f * m_q - 0.06f * x * f_sin(m_ph);
            s_i = 0.94f * s_i + 0.06f * x * f_cos(s_ph);
            s_q = 0.94f * s_q - 0.06f * x * f_sin(s_ph);

            float mp = m_i * m_i + m_q * m_q;
            float sp = s_i * s_i + s_q * s_q;
            m_env = 0.90f * m_env + 0.10f * mp;
            s_env = 0.90f * s_env + 0.10f * sp;

            int mark = (m_env >= s_env);

            /* 50 baud @ 8000 Hz = 160 samples per bit */
            if (bit_state == 0) {
                if (!mark) {            /* Space = start bit */
                    bit_state = 1;
                    bit_cnt = 80;       /* sample center of start bit */
                }
            } else {
                if (--bit_cnt <= 0) {
                    if (bit_state == 1) {
                        if (!mark) {    /* valid start bit */
                            bit_state = 2;
                            bit_cnt = 160;
                            rx_byte = 0;
                        } else {
                            bit_state = 0;
                        }
                    } else if (bit_state >= 2 && bit_state <= 6) {
                        if (mark) rx_byte |= (1 << (bit_state - 2));
                        bit_state++;
                        bit_cnt = 160;
                    } else {            /* stop bit */
                        if (mark) {
                            if (rx_byte == 0x1B) shift_fig = 1;
                            else if (rx_byte == 0x1F) shift_fig = 0;
                            else if (rx_byte == 0x02 || rx_byte == 0x08) {
                                shift_fig = 0;  /* CR/LF resets FIGS -> LTRS */
                                if (llen > 0) {
                                    line[llen] = 0;
                                    icap_decode_out(line);
                                    llen = 0;
                                }
                            } else {
                                char c = shift_fig ? figs[rx_byte & 31] : ltrs[rx_byte & 31];
                                if (c >= 0x20 && c <= 0x7E) {
                                    if (llen < 50) line[llen++] = c;
                                    chars++;
                                    if (llen >= 42) {
                                        line[llen] = 0;
                                        icap_decode_out(line);
                                        llen = 0;
                                    }
                                }
                            }
                        }
                        bit_state = 0;
                    }
                }
            }
        }

        uint32_t now = icap_ticks();
        if (now - last_ui >= 500) {
            last_ui = now;
            char st[48] = "Chars: ";
            int p = str_len(st);
            fmt_u32(st, &p, sizeof st, chars);
            icap_set_line(4, st);
            line[llen] = 0;
            icap_set_line(6, llen ? line : "Listening...");
        }
    }
    return 0;
}
