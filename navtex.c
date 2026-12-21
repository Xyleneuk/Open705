/*
 * NAVT.APP - 518 / 490 kHz NAVTEX SITOR-B (100 bd, 170 Hz shift, FEC) Decoder (ICAP ABI v3)
 * Runs on stock Icom IC-705 (E/J 1.40/1.41) & IC-9700 (E 1.50) via SQ6EMM ICAP.
 * Credits: SQ6EMM (ICAP SDK & A/B bootloader), VA3BPF (Open705), Chertsey Radio Club.
 * SPDX-License-Identifier: MIT
 */
#include "icap.h"

#define FS 8000.0f
#define TWO_PI 6.2831853f

void *memset(void *d, int c, size_t n) { unsigned char *p = d; while (n--) *p++ = (unsigned char)c; return d; }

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

/* CCIR-476 7-bit constant-weight (4 ones) -> ITA2 index (0..31), -1 if invalid */
static int ccir_to_ita2(uint8_t b)
{
    static const uint8_t tbl[32] = {
        0x78,0x74,0x6C,0x5C,0x3C,0x72,0x6A,0x5A,0x3A,0x66,0x56,0x36,0x4E,0x2E,0x1E,0x71,
        0x69,0x59,0x39,0x65,0x55,0x35,0x4D,0x2D,0x1D,0x63,0x53,0x33,0x4B,0x2B,0x1B,0x47
    };
    if (__builtin_popcount(b & 0x7Fu) != 4) return -1;
    for (int i = 0; i < 32; i++) if (tbl[i] == (b & 0x7Fu)) return i;
    return -1;
}

static const char ltrs[32] = {
    0,'T','\r','O',' ','H','N','M','\n','L','R','G','I','P','C','V',
    'E','Z','D','B','S','Y','F','X','A','W','J',0,'U','Q','K',0
};
static const char figs[32] = {
    0,'5','\r','9',' ','#',',','.', '\n',')','4','&','8','0',':','=',
    '3','+','?','?','\'','6','!','/','-','2',0,0,'7','1','(',0
};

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
    icap_set_line(0, "NAVTEX SITOR-B 100bd/170Hz");
    icap_set_line(1, "Tune: 518 kHz or 490 kHz USB-D");
    icap_set_line(2, "Audio center: 1700 Hz (8 kHz)");

    int16_t buf[256];
    float m_ph = 0, s_ph = 0, m_i = 0, m_q = 0, s_i = 0, s_q = 0, m_env = 0, s_env = 0;
    float d_m = TWO_PI * 1785.0f / FS;
    float d_s = TWO_PI * 1615.0f / FS;

    uint32_t phase = 0, step = (100u << 16) / 8000u;
    int last_b = 0, shift_fig = 0, bit_cnt = 0;
    uint8_t cur = 0, fec_q[4] = {0}, qi = 0;
    int synced = 0, bad = 0;
    uint32_t chars = 0, last_ui = 0;
    char line[64]; int llen = 0; line[0] = 0;

    while (!icap_should_stop()) {
        int n = icap_audio_read(buf, 256);
        if (n <= 0) { icap_sleep_ms(10); continue; }
        for (int k = 0; k < n; k++) {
            float x = (float)buf[k] * (1.0f / 32768.0f);
            m_ph += d_m; if (m_ph > TWO_PI) m_ph -= TWO_PI;
            s_ph += d_s; if (s_ph > TWO_PI) s_ph -= TWO_PI;
            m_i = 0.94f * m_i + 0.06f * x * f_cos(m_ph);
            m_q = 0.94f * m_q - 0.06f * x * f_sin(m_ph);
            s_i = 0.94f * s_i + 0.06f * x * f_cos(s_ph);
            s_q = 0.94f * s_q - 0.06f * x * f_sin(s_ph);
            m_env = 0.90f * m_env + 0.10f * (m_i * m_i + m_q * m_q);
            s_env = 0.90f * s_env + 0.10f * (s_i * s_i + s_q * s_q);
            int b = (m_env >= s_env) ? 1 : 0;
            if (b != last_b) {
                last_b = b;
                int32_t err = (int32_t)phase - 0x8000;
                phase = (uint32_t)((int32_t)phase - (err >> 2));
            }
            phase += step;
            if (phase >= 0x10000u) {
                phase -= 0x10000u;
                cur = (uint8_t)(((cur << 1) | (uint8_t)b) & 0x7Fu);
                if (!synced) {
                    if (cur == 0x5Au || cur == 0x33u) { /* Phasing Alpha / Beta */
                        synced = 1; bit_cnt = 0; bad = 0;
                    }
                } else if (++bit_cnt == 7) {
                    bit_cnt = 0;
                    int idx = ccir_to_ita2(cur);
                    fec_q[qi & 3] = (uint8_t)(idx >= 0 ? idx : 0xFF);
                    qi++;
                    if (idx < 0) {
                        if (++bad > 24) synced = 0;
                    } else {
                        bad = 0;
                        if (cur == 0x36u) shift_fig = 1;      /* FIGS */
                        else if (cur == 0x5Au) shift_fig = 0; /* LTRS */
                        else if (cur != 0x33u && cur != 0x0Fu) {
                            char c = shift_fig ? figs[idx] : ltrs[idx];
                            if (c == '\r' || c == '\n') {
                                shift_fig = 0;
                                if (llen > 0) { line[llen] = 0; icap_decode_out(line); llen = 0; }
                            } else if (c >= 0x20 && c <= 0x7E) {
                                if (llen < 50) line[llen++] = c;
                                chars++;
                                if (llen >= 42) { line[llen] = 0; icap_decode_out(line); llen = 0; }
                            }
                        }
                    }
                }
            }
        }
        uint32_t now = icap_ticks();
        if (now - last_ui >= 500) {
            last_ui = now;
            char st[48] = "Chars: "; int p = 7;
            fmt_u32(st, &p, sizeof st, chars);
            icap_set_line(4, st);
            line[llen] = 0;
            icap_set_line(6, llen ? line : (synced ? "SYNC LOCKED" : "WAIT PHASING..."));
        }
    }
    return 0;
}
