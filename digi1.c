/*
 * DIGI1.APP - 4-in-1 HF Decoder Bundle for ICAP ABI v3 (1 app slot!)
 * Registers: RTTW (DWD RTTY WX), NAVT (NAVTEX), CWDC (CW), PSK3 (BPSK31)
 * Works on both IC-705 (E/J 1.40/1.41) & IC-9700 (E 1.50) via SQ6EMM ICAP.
 * Credits: Dawid SQ6EMM (ICAP SDK), VA3BPF (Open705), Chertsey Radio Club.
 * SPDX-License-Identifier: MIT
 */
#include "icap.h"

#define FS 8000.0f
#define TWO_PI 6.2831853f

void *memset(void *d, int c, size_t n) { unsigned char *p = d; while (n--) *p++ = (unsigned char)c; return d; }

static float f_wrap(float x) { while (x > 3.14159265f) x -= TWO_PI; while (x < -3.14159265f) x += TWO_PI; return x; }
static float f_sin(float x) { x = f_wrap(x); float y = 1.27323954f * x - 0.405284735f * x * (x < 0 ? -x : x); return 0.225f * (y * (y < 0 ? -y : y) - y) + y; }
static float f_cos(float x) { return f_sin(x + 1.57079633f); }

static int eq4(const char *a, const char *b) { return a[0]==b[0] && a[1]==b[1] && a[2]==b[2] && a[3]==b[3]; }

static void fmt_u32(char *dst, int *p, int max, uint32_t v)
{
    char tmp[12]; int n = 0;
    if (!v) tmp[n++] = '0';
    while (v && n < 11) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n > 0 && *p < max - 1) dst[(*p)++] = tmp[--n];
    dst[*p] = 0;
}

static void run_rtty(void)
{
    static const char ltrs[32] = {0,'E','\n','A',' ','S','I','U','\r','D','R','J','N','F','C','K','T','Z','L','W','H','Y','P','Q','O','B','G',0,'M','X','V',0};
    static const char figs[32] = {0,'3','\n','-',' ','\'','8','7','\r','$','4',0,',','!',':','(','5','"',')','2','#','6','0','1','9','?','&',0,'.','/',';',0};
    icap_set_line(0, "RTTY WX 50bd/450Hz (DIGI1)");
    icap_set_line(1, "DWD: 4583 / 7646 / 10100.8 kHz");
    int16_t buf[256];
    float m_ph=0, s_ph=0, m_i=0, m_q=0, s_i=0, s_q=0, m_env=0, s_env=0;
    float d_m = TWO_PI * 1485.0f / FS, d_s = TWO_PI * 1035.0f / FS;
    int bit_state=0, bit_cnt=0, rx_byte=0, shift_fig=0, llen=0;
    uint32_t chars=0, last_ui=0;
    char line[64]; line[0]=0;
    while (!icap_should_stop()) {
        int n = icap_audio_read(buf, 256);
        if (n <= 0) { icap_sleep_ms(10); continue; }
        for (int k = 0; k < n; k++) {
            float x = (float)buf[k] * (1.0f / 32768.0f);
            m_ph += d_m; if (m_ph > TWO_PI) m_ph -= TWO_PI;
            s_ph += d_s; if (s_ph > TWO_PI) s_ph -= TWO_PI;
            m_i = 0.94f*m_i + 0.06f*x*f_cos(m_ph); m_q = 0.94f*m_q - 0.06f*x*f_sin(m_ph);
            s_i = 0.94f*s_i + 0.06f*x*f_cos(s_ph); s_q = 0.94f*s_q - 0.06f*x*f_sin(s_ph);
            m_env = 0.90f*m_env + 0.10f*(m_i*m_i+m_q*m_q);
            s_env = 0.90f*s_env + 0.10f*(s_i*s_i+s_q*s_q);
            int mark = (s_env >= m_env); /* DWD Pinneberg USB-D polarity (low=mark, high=space) */
            if (bit_state == 0) { if (!mark) { bit_state = 1; bit_cnt = 80; } }
            else if (--bit_cnt <= 0) {
                if (bit_state == 1) { if (!mark) { bit_state=2; bit_cnt=160; rx_byte=0; } else bit_state=0; }
                else if (bit_state <= 6) { if (mark) rx_byte |= (1 << (bit_state - 2)); bit_state++; bit_cnt = 160; }
                else {
                    if (mark) {
                        if (rx_byte == 0x1B) shift_fig = 1;
                        else if (rx_byte == 0x1F) shift_fig = 0;
                        else if (rx_byte == 0x02 || rx_byte == 0x08) {
                            shift_fig = 0;
                            if (llen > 0) { line[llen]=0; icap_decode_out(line); llen=0; }
                        } else {
                            char c = shift_fig ? figs[rx_byte & 31] : ltrs[rx_byte & 31];
                            if (c >= 0x20 && c <= 0x7E) {
                                if (llen < 50) line[llen++] = c;
                                chars++;
                                if (llen >= 42) { line[llen]=0; icap_decode_out(line); llen=0; }
                            }
                        }
                    }
                    bit_state = 0;
                }
            }
        }
        uint32_t now = icap_ticks();
        if (now - last_ui >= 500) {
            last_ui = now;
            char st[32] = "Chars: "; int p = 7; fmt_u32(st, &p, sizeof st, chars);
            icap_set_line(4, st); line[llen] = 0; icap_set_line(6, llen ? line : "Listening...");
        }
    }
}

static void run_navtex(void)
{
    static const uint8_t tbl[32] = {0x78,0x74,0x6C,0x5C,0x3C,0x72,0x6A,0x5A,0x3A,0x66,0x56,0x36,0x4E,0x2E,0x1E,0x71,0x69,0x59,0x39,0x65,0x55,0x35,0x4D,0x2D,0x1D,0x63,0x53,0x33,0x4B,0x2B,0x1B,0x47};
    static const char ltrs[32] = {0,'T','\r','O',' ','H','N','M','\n','L','R','G','I','P','C','V','E','Z','D','B','S','Y','F','X','A','W','J',0,'U','Q','K',0};
    static const char figs[32] = {0,'5','\r','9',' ','#',',','.','\n',')','4','&','8','0',':','=','3','+','?','?','\'','6','!','/','-','2',0,0,'7','1','(',0};
    icap_set_line(0, "NAVTEX SITOR-B 100bd (DIGI1)");
    icap_set_line(1, "Tune: 518 / 490 kHz USB-D");
    int16_t buf[256];
    float m_ph=0, s_ph=0, m_i=0, m_q=0, s_i=0, s_q=0, m_env=0, s_env=0;
    float d_m = TWO_PI * 1785.0f / FS, d_s = TWO_PI * 1615.0f / FS;
    uint32_t phase=0, step=(100u<<16)/8000u, chars=0, last_ui=0;
    int last_b=0, shift_fig=0, bit_cnt=0, synced=0, bad=0, llen=0;
    uint8_t cur=0; char line[64]; line[0]=0;
    while (!icap_should_stop()) {
        int n = icap_audio_read(buf, 256);
        if (n <= 0) { icap_sleep_ms(10); continue; }
        for (int k = 0; k < n; k++) {
            float x = (float)buf[k] * (1.0f / 32768.0f);
            m_ph += d_m; if (m_ph > TWO_PI) m_ph -= TWO_PI;
            s_ph += d_s; if (s_ph > TWO_PI) s_ph -= TWO_PI;
            m_i = 0.94f*m_i + 0.06f*x*f_cos(m_ph); m_q = 0.94f*m_q - 0.06f*x*f_sin(m_ph);
            s_i = 0.94f*s_i + 0.06f*x*f_cos(s_ph); s_q = 0.94f*s_q - 0.06f*x*f_sin(s_ph);
            m_env = 0.90f*m_env + 0.10f*(m_i*m_i+m_q*m_q);
            s_env = 0.90f*s_env + 0.10f*(s_i*s_i+s_q*s_q);
            int b = (m_env >= s_env) ? 1 : 0;
            if (b != last_b) { last_b = b; phase = (uint32_t)((int32_t)phase - (((int32_t)phase - 0x8000) >> 2)); }
            phase += step;
            if (phase >= 0x10000u) {
                phase -= 0x10000u;
                cur = (uint8_t)(((cur << 1) | (uint8_t)b) & 0x7Fu);
                if (!synced) { if (cur == 0x5Au || cur == 0x33u) { synced=1; bit_cnt=0; bad=0; } }
                else if (++bit_cnt == 7) {
                    bit_cnt = 0; int idx = -1;
                    if (__builtin_popcount(cur) == 4) for (int i = 0; i < 32; i++) if (tbl[i] == cur) { idx = i; break; }
                    if (idx < 0) { if (++bad > 24) synced = 0; }
                    else {
                        bad = 0;
                        if (cur == 0x36u) shift_fig = 1;
                        else if (cur == 0x5Au) shift_fig = 0;
                        else if (cur != 0x33u && cur != 0x0Fu) {
                            char c = shift_fig ? figs[idx] : ltrs[idx];
                            if (c == '\r' || c == '\n') { shift_fig=0; if (llen>0){line[llen]=0;icap_decode_out(line);llen=0;} }
                            else if (c >= 0x20 && c <= 0x7E) { if (llen<50) line[llen++]=c; chars++; if (llen>=42){line[llen]=0;icap_decode_out(line);llen=0;} }
                        }
                    }
                }
            }
        }
        uint32_t now = icap_ticks();
        if (now - last_ui >= 500) {
            last_ui = now;
            char st[32] = "Chars: "; int p = 7; fmt_u32(st, &p, sizeof st, chars);
            icap_set_line(4, st); line[llen] = 0;
            icap_set_line(6, llen ? line : (synced ? "SYNC LOCKED" : "WAIT PHASING..."));
        }
    }
}

static char morse_char(const char *s, int len)
{
    static const struct { const char *m; char c; } tbl[] = {
        {".-",'A'},{"-...",'B'},{"-.-.",'C'},{"-..",'D'},{".",'E'},{"..-.",'F'},{"--.",'G'},{"....",'H'},
        {"..",'I'},{".---",'J'},{"-.-",'K'},{".-..",'L'},{"--",'M'},{"-.",'N'},{"---",'O'},{".--.",'P'},
        {"--.-",'Q'},{".-.",'R'},{"...",'S'},{"-",'T'},{"..-",'U'},{"...-",'V'},{".--",'W'},{"-..-",'X'},
        {"-.--",'Y'},{"--..",'Z'},{"-----",'0'},{".----",'1'},{"..---",'2'},{"...--",'3'},{"....-",'4'},
        {".....",'5'},{"-....",'6'},{"--...",'7'},{"---..",'8'},{"----.",'9'},{".-.-.-",'.'},{"--..--",','},{"..--..",'?'},{"-..-.",'/'}
    };
    for (int i = 0; i < (int)(sizeof tbl / sizeof tbl[0]); i++) {
        int j = 0; while (j < len && tbl[i].m[j] && tbl[i].m[j] == s[j]) j++;
        if (j == len && tbl[i].m[j] == 0) return tbl[i].c;
    }
    return '?';
}

static void run_cw(void)
{
    icap_set_line(0, "CW MORSE DECODER (DIGI1)");
    icap_set_line(1, "Tone: 700 Hz  Mode: USB-D");
    int16_t buf[256];
    float ph=0, dph=TWO_PI*700.0f/FS, ti=0, tq=0, env=0, noise=0.002f, dit_s=600.0f;
    int on=0, dur=0, mlen=0, llen=0; char morse[8], line[64]; uint32_t last_ui=0;
    while (!icap_should_stop()) {
        int n = icap_audio_read(buf, 256);
        if (n <= 0) { icap_sleep_ms(10); continue; }
        for (int k = 0; k < n; k++) {
            float x = (float)buf[k] * (1.0f / 32768.0f);
            ph += dph; if (ph > TWO_PI) ph -= TWO_PI;
            ti = 0.96f*ti + 0.04f*x*f_cos(ph); tq = 0.96f*tq - 0.04f*x*f_sin(ph);
            env = 0.90f*env + 0.10f*(ti*ti+tq*tq);
            noise = (env < noise*2.0f) ? (0.999f*noise + 0.001f*env) : (0.9999f*noise + 0.0001f*env);
            int key = (env > noise*4.5f && env > 0.00005f);
            dur++;
            if (key != on && dur > 40) {
                if (on) {
                    if (mlen < 7) morse[mlen++] = (dur < dit_s*2.0f) ? '.' : '-';
                    if (dur < dit_s*2.0f) { dit_s = 0.85f*dit_s + 0.15f*(float)dur; if (dit_s<240) dit_s=240; if (dit_s>1600) dit_s=1600; }
                } else {
                    if (dur > dit_s*2.2f && mlen > 0) { if (llen<50) line[llen++]=morse_char(morse,mlen); mlen=0; }
                    if (dur > dit_s*5.5f && llen > 0 && line[llen-1] != ' ') {
                        if (llen<50) line[llen++]=' ';
                        if (llen>=36) { line[llen]=0; icap_decode_out(line); llen=0; }
                    }
                }
                on = key; dur = 0;
            }
            if (!on && dur > (int)(dit_s*2.5f) && mlen > 0) { if (llen<50) line[llen++]=morse_char(morse,mlen); mlen=0; }
        }
        uint32_t now = icap_ticks();
        if (now - last_ui >= 500) {
            last_ui = now;
            char st[32] = "WPM: "; int p = 5; fmt_u32(st, &p, sizeof st, (uint32_t)(9600.0f / dit_s));
            icap_set_line(4, st); line[llen] = 0; icap_set_line(6, llen ? line : "Listening...");
        }
    }
}

static void run_psk31(void)
{
    static const struct { uint16_t code; char c; } vt[] = {
        {0x1,' '},{0xB,'e'},{0xD,'t'},{0x17,'o'},{0x1B,'a'},{0x1D,'n'},{0x1F,'i'},{0x2B,'s'},
        {0x2D,'r'},{0x2F,'h'},{0x35,'l'},{0x37,'d'},{0x3B,'c'},{0x3D,'u'},{0x3F,'m'},{0x57,'f'},
        {0x5B,'p'},{0x5D,'g'},{0x5F,'w'},{0x6B,'y'},{0x6D,'b'},{0x6F,'v'},{0x75,'k'},{0x77,'x'},
        {0x7B,'j'},{0x7D,'q'},{0x7F,'z'},{0xB7,'E'},{0xBB,'T'},{0xBD,'A'},{0xBF,'O'},{0xD5,'I'},
        {0xD7,'N'},{0xDB,'S'},{0xDD,'H'},{0xDF,'R'},{0xEB,'D'},{0xED,'L'},{0xEF,'C'},{0xF5,'U'},
        {0xF7,'M'},{0xFB,'W'},{0xFD,'F'},{0xFF,'G'},{0x157,'Y'},{0x15B,'P'},{0x15D,'B'},{0x15F,'V'},
        {0x16B,'K'},{0x16D,'J'},{0x16F,'X'},{0x175,'Q'},{0x177,'Z'},{0x17B,'0'},{0x17D,'1'},
        {0x17F,'2'},{0x1AB,'3'},{0x1AD,'4'},{0x1AF,'5'},{0x1B5,'6'},{0x1B7,'7'},{0x1BB,'8'},{0x1BD,'9'},
        {0x55,'.'},{0x5B5,','},{0x1D5,'/'}
    };
    icap_set_line(0, "BPSK31 DECODER (DIGI1)");
    icap_set_line(1, "Center: 1500 Hz  Mode: USB-D");
    int16_t buf[256];
    float ph=0, dph=TWO_PI*1500.0f/FS, i_lp=0, q_lp=0, pi=1, pq=0;
    int sym_cnt=0, zeros=0, llen=0; uint32_t vreg=0, last_ui=0; char line[64]; line[0]=0;
    while (!icap_should_stop()) {
        int n = icap_audio_read(buf, 256);
        if (n <= 0) { icap_sleep_ms(10); continue; }
        for (int k = 0; k < n; k++) {
            float x = (float)buf[k] * (1.0f / 32768.0f);
            ph += dph; if (ph > TWO_PI) ph -= TWO_PI;
            i_lp = 0.96f*i_lp + 0.04f*x*f_cos(ph); q_lp = 0.96f*q_lp - 0.04f*x*f_sin(ph);
            if (++sym_cnt >= 256) {
                sym_cnt = 0;
                int bit = ((i_lp*pi + q_lp*pq) >= 0.0f) ? 1 : 0;
                pi = i_lp; pq = q_lp;
                if (bit == 0) {
                    if (++zeros == 2) {
                        uint32_t code = vreg >> 1; vreg = 0;
                        if (code) for (int i = 0; i < (int)(sizeof vt / sizeof vt[0]); i++) if (vt[i].code == code) {
                            if (llen<50) line[llen++]=vt[i].c;
                            if (llen>=42) { line[llen]=0; icap_decode_out(line); llen=0; }
                            break;
                        }
                    }
                } else { zeros=0; vreg=(vreg<<1)|1u; if (vreg>0xFFFFu) vreg=0; }
            }
        }
        uint32_t now = icap_ticks();
        if (now - last_ui >= 500) { last_ui=now; line[llen]=0; icap_set_line(6, llen ? line : "Listening..."); }
    }
}

int app_main(const struct icap_svc *svc)
{
    icap_use(svc);
    icap_clear();
    char mode[8] = {0};
    icap_mode(mode, sizeof mode);
    if (eq4(mode, "NAVT"))      run_navtex();
    else if (eq4(mode, "CWDC")) run_cw();
    else if (eq4(mode, "PSK3")) run_psk31();
    else                        run_rtty();
    return 0;
}
