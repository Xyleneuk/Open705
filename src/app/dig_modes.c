/* Phase 2 Digital Modes for Open705 (Pro UI):
 * - VHF ACARS (2400 bd AM-MSK) + Live GPS Radar + Country Flags + Click-for-History
 * - APRS (1200 bd VHF FM / 300 bd HF USB) RX + Live GPS TX Beacon
 * - CW Auto-Decoder (Narrowband SNR-gated, zero static garbage) + NAVTEX / GMDSS DSC */
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "app_math.h"
#include "dig_modes.h"
#include "../modes/vdl2.h"
#include "theme.h"
#include "radio.h"
#include "gps.h"
#include "settings.h"
#include "menu_ui.h"

#define cosf   m_cosf
#define sinf   m_sinf
#define sqrtf  m_sqrtf
#define atan2f m_atan2f
#define fabsf  m_fabsf

#define FS_AUD 16000.0f
#define PI_F   3.14159265f

/* Default fallback coordinates (0,0) until IC-705 GPS locks */
#define HOME_LAT_E6  0
#define HOME_LON_E6  0

static void get_my_pos(float *lat, float *lon, int *is_gps)
{
    if (gps.fix) {
        *lat = (float)gps.lat_e6 * 1e-6f;
        *lon = (float)gps.lon_e6 * 1e-6f;
        *is_gps = 1;
    } else {
        *lat = (float)HOME_LAT_E6 * 1e-6f;
        *lon = (float)HOME_LON_E6 * 1e-6f;
        *is_gps = 0;
    }
}

static void dist_bearing_km(float lat1, float lon1, float lat2, float lon2,
                            float *dist_km, float *brg_deg)
{
    float dlat = (lat2 - lat1) * 111.32f;
    float dlon = (lon2 - lon1) * 111.32f * cosf(lat1 * PI_F / 180.0f);
    *dist_km = sqrtf(dlat * dlat + dlon * dlon);
    float a = atan2f(dlon, dlat) * 180.0f / PI_F;
    if (a < 0.0f) a += 360.0f;
    *brg_deg = a;
}

static uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b)
{
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

static void mk_small_btn(lv_obj_t *p, int x, int y, int w, int h, const char *t, lv_event_cb_t cb)
{
    lv_obj_t *b = ui_box(p, x, y, w, h);
    ui_tile_style(b, UI_TILE_NORMAL);
    lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *l = ui_text(b, &ui_font_semi_12, UI_FG, t);
    lv_obj_center(l);
}

/* Country flag colour + 2-letter code lookup for aircraft registrations */
struct ac_ctry { const char *pfx; const char *cc; uint32_t c1, c2, c3; };
static const struct ac_ctry ac_ctries[] = {
    { "G-",  "UK", 0x012169, 0xFFFFFF, 0xC8102E },
    { "LHR", "UK", 0x012169, 0xFFFFFF, 0xC8102E },
    { "LGW", "UK", 0x012169, 0xFFFFFF, 0xC8102E },
    { "STN", "UK", 0x012169, 0xFFFFFF, 0xC8102E },
    { "LTN", "UK", 0x012169, 0xFFFFFF, 0xC8102E },
    { "EI-", "IE", 0x169B62, 0xFFFFFF, 0xFF883E },
    { "N",   "US", 0x3C3B6E, 0xFFFFFF, 0xB22234 },
    { "D-",  "DE", 0x111111, 0xDD0000, 0xFFCE00 },
    { "F-",  "FR", 0x0055A4, 0xFFFFFF, 0xEF4135 },
    { "PH-", "NL", 0xAE1C28, 0xFFFFFF, 0x21468B },
    { "EC-", "ES", 0xAA151B, 0xF1BF00, 0xAA151B },
    { "HZ-", "SA", 0x006C35, 0xFFFFFF, 0x006C35 },
    { "SP-", "PL", 0xFFFFFF, 0xFFFFFF, 0xDC143C },
    { "HB-", "CH", 0xD52B1E, 0xFFFFFF, 0xD52B1E },
    { "OO-", "BE", 0x111111, 0xFDDA24, 0xEF3340 },
    { "I-",  "IT", 0x009246, 0xFFFFFF, 0xCE2B37 },
    { "C-",  "CA", 0xFF0000, 0xFFFFFF, 0xFF0000 },
    { "9V-", "SG", 0xEF3340, 0xFFFFFF, 0xFFFFFF },
    { "A6-", "AE", 0x00732F, 0xFFFFFF, 0xFF0000 },
    { "A7-", "QA", 0xFFFFFF, 0x8D1B3D, 0x8D1B3D },
    { "TC-", "TR", 0xE30A17, 0xFFFFFF, 0xE30A17 },
    { "VH-", "AU", 0x00008B, 0xFFFFFF, 0xFF0000 },
    { "B-",  "CN", 0xDE2910, 0xFFDE00, 0xDE2910 },
    { "HL",  "KR", 0xFFFFFF, 0xCD2E3A, 0x0047A0 },
    { "JA",  "JP", 0xFFFFFF, 0xBC002D, 0xFFFFFF },
    { "TF-", "IS", 0x02529C, 0xFFFFFF, 0xDC1E35 },
    { "CS-", "PT", 0x006600, 0xFF0000, 0xFFCC00 },
    { "OH-", "FI", 0xFFFFFF, 0x003580, 0xFFFFFF },
    { "SX-", "GR", 0x0D5EAF, 0xFFFFFF, 0x0D5EAF },
    { "4X-", "IL", 0x0038B8, 0xFFFFFF, 0x0038B8 },
    { "VT-", "IN", 0xFF9933, 0xFFFFFF, 0x138808 },
    { "SE-", "SE", 0x006AA7, 0xFECC00, 0x006AA7 },
    { "LN-", "NO", 0xBA0C2F, 0xFFFFFF, 0x00205B },
    { "OY-", "DK", 0xC60C30, 0xFFFFFF, 0xC60C30 },
    { "OE-", "AT", 0xED2939, 0xFFFFFF, 0xED2939 },
    { "SP-", "PL", 0xFFFFFF, 0xDC143C, 0xDC143C },
};

static const struct ac_ctry *lookup_ac_ctry(const char *reg)
{
    for (int i = 0; i < (int)(sizeof ac_ctries / sizeof ac_ctries[0]); i++) {
        size_t n = strlen(ac_ctries[i].pfx);
        if (!memcmp(reg, ac_ctries[i].pfx, n))
            return &ac_ctries[i];
    }
    return NULL;
}

static const char *lookup_airline(const char *flt, const char *reg)
{
    static const struct { const char *c; const char *n; } al[] = {
        {"BAW","British Airways"},{"BA","British Airways"},{"SHT","BA Shuttle"},
        {"CFE","BA CityFlyer"},{"EFW","BA Euroflyer"},{"EZY","easyJet"},
        {"U2","easyJet"},{"RYR","Ryanair"},{"FR","Ryanair"},{"DLH","Lufthansa"},
        {"LH","Lufthansa"},{"AFR","Air France"},{"AF","Air France"},{"KLM","KLM"},
        {"KL","KLM"},{"VIR","Virgin Atlantic"},{"VS","Virgin Atlantic"},
        {"UAL","United"},{"UA","United"},{"AAL","American"},{"AA","American"},
        {"DAL","Delta"},{"DL","Delta"},{"EIN","Aer Lingus"},{"EI","Aer Lingus"},
        {"SWR","Swiss"},{"LX","Swiss"},{"IBE","Iberia"},{"IB","Iberia"},
        {"SAS","SAS"},{"SK","SAS"},{"UAE","Emirates"},{"EK","Emirates"},
        {"QTR","Qatar"},{"QR","Qatar"},{"SIA","Singapore Air"},{"SQ","Singapore Air"},
        {"ETD","Etihad"},{"EY","Etihad"},{"THY","Turkish Air"},{"TK","Turkish Air"},
        {"ACA","Air Canada"},{"AC","Air Canada"},{"QFA","Qantas"},{"QF","Qantas"},
        {"CPA","Cathay Pacific"},{"CX","Cathay Pacific"},{"JAL","Japan Air"},
        {"ANA","All Nippon"},{"FIN","Finnair"},{"AY","Finnair"},{"TAP","TAP Portugal"},
        {"LOG","Loganair"},{"EXS","Jet2"},{"LS","Jet2"},{"TOM","TUI Airways"},{"BY","TUI Airways"},{"WZZ","Wizz Air"},{"SVA","Saudia"},{"SV","Saudia"}
    };
    if (strlen(reg) >= 4 && !memcmp(reg + strlen(reg) - 4, "-GND", 4)) return "Ground Station";
    if (flt && flt[0]) {
        for (int i = 0; i < (int)(sizeof al / sizeof al[0]); i++) {
            size_t n = strlen(al[i].c);
            if (!memcmp(flt, al[i].c, n)) return al[i].n;
        }
    }
    if (!memcmp(reg, "HZ-", 3))   return "Saudia";
    if (!memcmp(reg, "G-TUM", 5) || !memcmp(reg, "G-FDZ", 5) || !memcmp(reg, "G-TAW", 5)) return "TUI Airways";
    if (!memcmp(reg, "G-HL", 4) || !memcmp(reg, "G-DRT", 5) || !memcmp(reg, "G-JZ", 4))   return "Jet2";
    if (!memcmp(reg, "EI-I", 4) || !memcmp(reg, "EI-D", 4) || !memcmp(reg, "SP-R", 4))    return "Ryanair";
    if (!memcmp(reg, "9V-SF", 5)) return "Singapore Cargo";
    if (!memcmp(reg, "9V-", 3))   return "Singapore Air";
    if (!memcmp(reg, "G-EU", 4) || !memcmp(reg, "G-XW", 4) || !memcmp(reg, "G-ZB", 4) ||
        !memcmp(reg, "G-ST", 4) || !memcmp(reg, "G-YM", 4) || !memcmp(reg, "G-VI", 4) ||
        !memcmp(reg, "G-TT", 4) || !memcmp(reg, "G-NE", 4) || !memcmp(reg, "G-XL", 4) ||
        !memcmp(reg, "G-RA", 4))  return "British Airways";
    if (!memcmp(reg, "G-EZ", 4) || !memcmp(reg, "G-UZ", 4)) return "easyJet";
    if (!memcmp(reg, "G-V", 3))   return "Virgin Atlantic";
    return "ACARS VHF";
}

/* ============================================================================
 * 1. VHF ACARS (2400 bd AM-MSK) + LIVE GPS RADAR + FLAGS + CLICK HISTORY
 * ============================================================================ */
#define RADAR_W 116
#define RADAR_H 110
#define ACARS_MAX_AC  20
#define ACARS_HIST_N   5
#define ACARS_VIS_ROWS 5

struct acars_ac {
    char reg[10];
    char flt[10];
    char airline[20];
    char cc[4];
    uint32_t fc1, fc2, fc3;
    float lat, lon;
    int valid_pos;
    int interesting;                    /* 1 = RWY/QNH/ATIS/STAND/GATE/FOB/CPDLC/Wx/Pos */
    uint32_t pos_tick;                  /* FreeRTOS tick when position was last heard */
    uint32_t seen;
    char hist[ACARS_HIST_N][180];       /* full multi-line wrapped message history */
    int hist_n;
};

static uint16_t radar_buf[RADAR_W * RADAR_H];
static lv_obj_t *ac_canvas, *ac_hdr, *ac_rng_lbl;
static lv_obj_t *ac_row_box[ACARS_VIS_ROWS], *ac_row_lbl[ACARS_VIS_ROWS];
static lv_obj_t *ac_flag_s1[ACARS_VIS_ROWS], *ac_flag_s2[ACARS_VIS_ROWS], *ac_flag_s3[ACARS_VIS_ROWS];
static lv_obj_t *ac_flag_v[ACARS_VIS_ROWS];
static lv_obj_t *ac_hist_panel, *ac_hist_title, *ac_hist_body;
static volatile int ac_open;
static int ac_range_km = 50;            /* default 50 km Heathrow local radar */
static struct acars_ac ac_list[ACARS_MAX_AC];
static int ac_count, ac_scroll, ac_sel_hist = -1;
static uint32_t ac_msg_cnt;

/* Airline brand logo badge (IATA 2-letter code + authentic brand bg/fg colors) */
struct ac_logo { const char *airline_pfx; const char *code; uint32_t bg; uint32_t fg; };
static const struct ac_logo ac_logos[] = {
    { "British Airways", "BA", 0x075AAA, 0xFFFFFF },
    { "BA ",             "BA", 0x075AAA, 0xFFFFFF },
    { "easyJet",         "U2", 0xFF6600, 0xFFFFFF },
    { "Ryanair",         "FR", 0x073590, 0xF1C933 },
    { "Virgin",          "VS", 0xD90A2C, 0xFFFFFF },
    { "Emirates",        "EK", 0xD71921, 0xFFFFFF },
    { "Jet2",            "LS", 0xD81E05, 0xFFFFFF },
    { "TUI",             "BY", 0x009FE3, 0xFFFFFF },
    { "Lufthansa",       "LH", 0x05164D, 0xFFAD00 },
    { "Air France",      "AF", 0x002157, 0xFFFFFF },
    { "KLM",             "KL", 0x00A1DE, 0xFFFFFF },
    { "United",          "UA", 0x00338D, 0xFFFFFF },
    { "American",        "AA", 0x0078D2, 0xFFFFFF },
    { "Delta",           "DL", 0x003366, 0xE31837 },
    { "Qatar",           "QR", 0x5C0632, 0xFFFFFF },
    { "Singapore",       "SQ", 0x002569, 0xF0AB00 },
    { "Etihad",          "EY", 0xBD8B13, 0x111111 },
    { "Aer Lingus",      "EI", 0x006272, 0xFFFFFF },
    { "Saudia",          "SV", 0x006C35, 0xFFFFFF },
    { "Turkish",         "TK", 0xC70A0C, 0xFFFFFF },
    { "Swiss",           "LX", 0xCC0000, 0xFFFFFF },
    { "Iberia",          "IB", 0xD7192D, 0xFFCC00 },
    { "Air Canada",      "AC", 0xF01428, 0xFFFFFF },
    { "Ground Station",  "TW", 0xFFB840, 0x111111 },
};

static void lookup_logo(const struct acars_ac *a, char *code, uint32_t *bg, uint32_t *fg)
{
    for (int i = 0; i < (int)(sizeof ac_logos / sizeof ac_logos[0]); i++) {
        size_t n = strlen(ac_logos[i].airline_pfx);
        if (!memcmp(a->airline, ac_logos[i].airline_pfx, n)) {
            m_strcopy(code, ac_logos[i].code, 4);
            *bg = ac_logos[i].bg; *fg = ac_logos[i].fg;
            return;
        }
    }
    if (!memcmp(a->reg, "ET-", 3)) { m_strcopy(code, "ET", 4); *bg = 0x078930; *fg = 0xFCDD09; return; }
    if (!memcmp(a->reg, "B-",  2)) { m_strcopy(code, "CN", 4); *bg = 0xDE2910; *fg = 0xFFDE00; return; }
    if (!memcmp(a->reg, "N",   1) && a->reg[1] >= '1' && a->reg[1] <= '9') {
        m_strcopy(code, "US", 4); *bg = 0x284578; *fg = 0xFFFFFF; return;
    }
    if (a->flt[0] >= 'A' && a->flt[0] <= 'Z' && a->flt[1] >= 'A' && a->flt[1] <= 'Z') {
        code[0] = a->flt[0]; code[1] = a->flt[1]; code[2] = 0;
        *bg = 0x2B4865; *fg = 0xFFFFFF; return;
    }
    m_strcopy(code, (a->cc[0] && a->cc[0] != '-') ? a->cc : "AC", 4);
    *bg = 0x2A3B52; *fg = 0xD0E4F8;
}

/* Format flight number with hyphen: "BA0679" -> "BA-0679", "LS22KW" -> "LS-22KW" */
static void fmt_flight(const char *flt, char *out, int out_sz)
{
    if (!flt || !flt[0]) { out[0] = 0; return; }
    if (flt[0] >= 'A' && flt[0] <= 'Z' && flt[1] >= 'A' && flt[1] <= 'Z') {
        int split = (flt[2] >= 'A' && flt[2] <= 'Z' && flt[3] >= '0' && flt[3] <= '9') ? 3 : 2;
        lv_snprintf(out, (size_t)out_sz, "%.*s-%s", split, flt, flt + split);
    } else {
        m_strcopy(out, flt, (size_t)out_sz);
    }
}

static int is_interesting_msg(const char *s, int has_pos)
{
    if (has_pos) return 1;
    static const char *const keys[] = {
        "RWY", "RUNWAY", "QNH", "ATIS", "STAND", "GATE", "FOB", "ETA",
        "CPDLC", "ATC", "Weather", "Dispatch", "Takeoff", "Landed",
        "Delay", "Fault", "Emerg", "MAYDAY", "DIVERT", "CPT", "00ft"
    };
    size_t slen = strlen(s);
    for (int i = 0; i < (int)(sizeof keys / sizeof keys[0]); i++) {
        size_t klen = strlen(keys[i]);
        for (size_t j = 0; j + klen <= slen; j++)
            if (!memcmp(s + j, keys[i], klen)) return 1;
    }
    return 0;
}

/* 2400 bd ARINC 618 MSK demodulator (verified on live Heathrow EGLL recording):
 * 1800 Hz mixer + 2-pole 1100 Hz Butterworth LPF + baseband FM discriminator +
 * 7-sample matched filter + 4 fixed clock phases (0/0.25/0.5/0.75, zero PLL jitter)
 * + exact ARINC 618 differential bit decode + CRC-16-Kermit (0x8408) verification! */
static float ac_ph, ac_ix1, ac_ix2, ac_iy1, ac_iy2, ac_qx1, ac_qx2, ac_qy1, ac_qy2;
static float ac_pi, ac_pq, ac_sig_lvl;
static float ac_d_hist[7];
static int ac_d_idx;
static uint32_t ac_syn_cnt, ac_samp_idx, ac_last_hit;

struct ac_dec {
    uint32_t shift;
    int in_frame, bit_cnt, raw_n, crc_n;
    uint8_t cur_byte;
    uint8_t raw[128];
};
struct ac_lane {
    float ph;
    int cur_bit;
    struct ac_dec d0, d1;
};
static struct ac_lane ac_lanes[4] = {
    { .ph = 0.00f, .cur_bit = 1 },
    { .ph = 0.25f, .cur_bit = 1 },
    { .ph = 0.50f, .cur_bit = 1 },
    { .ph = 0.75f, .cur_bit = 1 },
};

static uint16_t acars_crc16(const uint8_t *data, int len)
{
    uint16_t crc = 0;
    for (int i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408u) : (uint16_t)(crc >> 1);
    }
    return crc;
}

static void acars_handle_frame(const char *buf, int len);

static void acars_feed_bit(struct ac_dec *d, int bit)
{
    if (!d->in_frame) {
        d->shift = ((d->shift >> 1) | ((uint32_t)bit << 31));
        /* Exact ARINC 618 on-air 24-bit SYN(0x16) SYN(0x16) SOH(0x01) */
        if (((d->shift >> 8) & 0xFFFFFFu) == 0x011616u) {
            d->in_frame = 1;
            d->bit_cnt = 0;
            d->raw_n = 0;
            d->crc_n = 0;
            d->cur_byte = 0;
            ac_syn_cnt++;
        }
        return;
    }
    d->cur_byte = (uint8_t)((d->cur_byte >> 1) | (bit << 7));
    if (++d->bit_cnt == 8) {
        uint8_t b = d->cur_byte;
        d->bit_cnt = 0;
        d->cur_byte = 0;
        if (d->crc_n > 0) {
            if (d->raw_n < (int)sizeof(d->raw)) d->raw[d->raw_n++] = b;
            if (++d->crc_n == 3) {
                int plen = d->raw_n - 2;
                if (plen >= 12) {
                    uint16_t got = (uint16_t)(d->raw[plen] | ((uint16_t)d->raw[plen + 1] << 8));
                    if (acars_crc16(d->raw, plen) == got && (ac_samp_idx - ac_last_hit) > 800u) {
                        ac_last_hit = ac_samp_idx;
                        char txt[128];
                        int n = plen - 1;       /* strip ETX/ETB */
                        if (n > 126) n = 126;
                        for (int k = 0; k < n; k++) {
                            uint8_t ch = d->raw[k] & 0x7Fu;
                            txt[k] = (ch >= 0x20 && ch <= 0x7E) ? (char)ch : ' ';
                        }
                        txt[n] = 0;
                        acars_handle_frame(txt, n);
                    }
                }
                d->in_frame = 0;
            }
            return;
        }
        uint8_t ch = b & 0x7Fu;
        if (d->raw_n < (int)sizeof(d->raw) - 3) d->raw[d->raw_n++] = b;
        else { d->in_frame = 0; return; }
        if (ch == 0x03 || ch == 0x17)
            d->crc_n = 1;
    }
}

static float parse_coord(const char *p, int deg_digits)
{
    float d = 0.0f;
    for (int i = 0; i < deg_digits; i++) {
        if (p[i] < '0' || p[i] > '9') return 999.0f;
        d = d * 10.0f + (float)(p[i] - '0');
    }
    if (p[deg_digits] == '.') {
        float sc = 0.1f;
        for (int i = deg_digits + 1; p[i] >= '0' && p[i] <= '9' && i < deg_digits + 5; i++) {
            d += (float)(p[i] - '0') * sc;
            sc *= 0.1f;
        }
        return d;
    }
    if (p[deg_digits] >= '0' && p[deg_digits] <= '9' &&
        p[deg_digits + 1] >= '0' && p[deg_digits + 1] <= '9') {
        float m = (float)((p[deg_digits] - '0') * 10 + (p[deg_digits + 1] - '0'));
        return d + m / 60.0f;
    }
    return 999.0f;
}

static const char *lookup_acars_label(const char *lbl)
{
    static const struct { const char *l; const char *d; } t[] = {
        {"SQ","Airport Beacon"},{"Q0","Link Test"},{"_d","ACK"},
        {"SA","Radio Switch"},{"H1","Avionics/Pos"},{"H2","Weather Obs"},
        {"QA","Left Gate (OUT)"},{"QB","Takeoff (OFF)"},{"QC","Landed (ON)"},
        {"QD","At Gate (IN)"},{"QE","OUT + Fuel"},{"QF","OFF + Fuel"},
        {"QG","Return to Gate"},{"QH","Gate Out"},{"QK","Landed Report"},
        {"QL","Arrival Msg"},{"QM","Arrival Info"},{"QP","Gate/Fuel"},
        {"QQ","Takeoff Info"},{"QR","Landing Info"},{"QS","Gate Arrival"},
        {"Q1","Dep/Arr Msg"},{"Q2","ETA Update"},{"Q3","Clock Update"},
        {"Q4","Voice Call Req"},{"Q5","Delay Info"},{"Q6","Voice-to-Air"},
        {"RA","System Status"},{"RB","Flight Info"},{"B6","ATC CPDLC"},
        {"B9","ATIS Weather"},{"BA","ATC Clearance"},{"5U","Weather Req"},
        {"5Z","Airline Ops"},{"80","Crew Dispatch"},{"81","Crew Dispatch"},
        {"83","Position/Wx"},{"10","Dispatch Msg"},{"15","General Msg"},
        {"16","Weather Msg"},{"20","Crew Ops"},{"21","Position Rpt"},
        {"22","Position/Alt"},{"24","Fuel/Weight"},{"25","Loadsheet"},
        {"44","Position/Wx"},{"4J","Position/ETA"}
    };
    for (int i = 0; i < (int)(sizeof t / sizeof t[0]); i++)
        if (lbl[0] == t[i].l[0] && lbl[1] == t[i].l[1]) return t[i].d;
    return "ACARS";
}

static const char *lookup_airport_name(const char *s, int len)
{
    static const struct { const char *c; const char *n; } ap[] = {
        {"EGLL","Heathrow"},{"EGKK","Gatwick"},{"EGSS","Stansted"},
        {"EGGW","Luton"},{"EGLC","London City"},{"EGCC","Manchester"},
        {"EHAM","Amsterdam"},{"LFPG","Paris CDG"},{"EDDF","Frankfurt"},
        {"EIDW","Dublin"},{"LEMD","Madrid"},{"LIRF","Rome"},
        {"LSZH","Zurich"},{"KJFK","New York JFK"},{"KLAX","Los Angeles"},
        {"WSSS","Singapore"},{"OMDB","Dubai"},{"OTHH","Doha"}
    };
    for (int i = 0; i + 3 < len; i++) {
        for (int k = 0; k < (int)(sizeof ap / sizeof ap[0]); k++)
            if (!memcmp(s + i, ap[k].c, 4)) return ap[k].n;
    }
    return NULL;
}

/* Validate ARINC 618 4-char MSN (buf[13..16]) + 6-char Flight ID (buf[17..22]) */
static int acars_parse_flt(const char *buf, int len, char *flt_out)
{
    if (len < 23 || (buf[9] == 'S' && buf[10] == 'Q'))
        return 0;
    /* MSN: [A-Z0-9][0-9][0-9][A-Z] e.g. F69A, M01A, S04B */
    int msn_ok = (((buf[13] >= 'A' && buf[13] <= 'Z') || (buf[13] >= '0' && buf[13] <= '9')) &&
                  (buf[14] >= '0' && buf[14] <= '9') &&
                  (buf[15] >= '0' && buf[15] <= '9') &&
                  (buf[16] >= 'A' && buf[16] <= 'Z'));
    if (!msn_ok)
        return 0;
    /* Flight ID: 2 letters + 1..4 alnum with at least 1 digit (e.g. SQ7395, BA0123, BAW123) */
    if (!(buf[17] >= 'A' && buf[17] <= 'Z' && buf[18] >= 'A' && buf[18] <= 'Z'))
        return 0;
    char raw[7];
    int n = 0, has_dig = 0;
    for (int i = 17; i < 23; i++) {
        char c = buf[i];
        if (c == ' ') continue;
        if ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')) {
            if (c >= '0' && c <= '9') has_dig = 1;
            raw[n++] = c;
        } else {
            return 0;
        }
    }
    raw[n] = 0;
    if (n < 3 || !has_dig)
        return 0;
    if (flt_out)
        m_strcopy(flt_out, raw, 10);
    return 1;
}

static void acars_human_summary(const char *buf, int len, char *out, int out_sz)
{
    char lbl[3] = { len > 9 ? buf[9] : '?', len > 10 ? buf[10] : '?', 0 };
    const char *desc = lookup_acars_label(lbl);
    const char *pay = (len > 12) ? (buf + 12) : "";
    while (*pay == ' ') pay++;
    /* Skip 4-char MSN + 6-char Flight ID so sub-labels like #M1B/#FB match cleanly */
    if (acars_parse_flt(buf, len, NULL) && len > 23) {
        pay = buf + 23;
        while (*pay == ' ') pay++;
    }
    int plen = (int)strlen(pay);

    if (lbl[0] == 'S' && lbl[1] == 'Q') {
        const char *apn = lookup_airport_name(buf, len);
        char iata[4] = "GND";
        if (len >= 20) { iata[0] = buf[17]; iata[1] = buf[18]; iata[2] = buf[19]; iata[3] = 0; }
        char vdl[14] = "";
        for (int i = 20; i + 6 < len; i++) {
            if (buf[i] == 'V' && buf[i + 1] == '1' && buf[i + 2] >= '0' && buf[i + 2] <= '9') {
                lv_snprintf(vdl, sizeof vdl, " VDL %.3s.%.3s", buf + i + 1, buf + i + 4);
                break;
            }
        }
        lv_snprintf(out, out_sz, "%s%s", apn ? apn : iata, vdl);
        return;
    }
    if (lbl[0] == '_' && lbl[1] == 'd') {
        lv_snprintf(out, out_sz, "ACK (Received OK)");
        return;
    }
    if (lbl[0] == 'Q' && lbl[1] == '0') {
        lv_snprintf(out, out_sz, "Radio Link Check");
        return;
    }
    if (lbl[0] == 'S' && lbl[1] == 'A') {
        /* SA media advisory: e.g. 0EV... -> E=Established, L=Lost; V=VHF, 2=VDL2, S=Satcom */
        const char *act = (plen > 1 && pay[1] == 'L') ? "Lost" : "Active";
        char mc = (plen > 2) ? pay[2] : (plen > 0 ? pay[0] : '?');
        const char *m = (mc == 'V') ? "VHF" : (mc == '2') ? "VDL2" : (mc == 'S') ? "SATCOM" : (mc == 'H') ? "HF" : "Datalink";
        lv_snprintf(out, out_sz, "%s Link %s", m, act);
        return;
    }
    /* Sub-label translation for H1 avionics/FMS/CPDLC messages */
    if (lbl[0] == 'H' && lbl[1] == '1' && plen >= 3) {
        if (!memcmp(pay, "#M1", 3) || !memcmp(pay, "#M2", 3)) desc = "ATC CPDLC";
        else if (!memcmp(pay, "#DF", 3)) desc = "Flight Data";
        else if (!memcmp(pay, "#CF", 3)) desc = "Fault Report";
        else if (!memcmp(pay, "#FB", 3)) desc = "FMS Position";
        else if (!memcmp(pay, "#MD", 3)) desc = "Maintenance";
    }
    /* Extract rich human-readable aviation intel: RWY, QNH, ATIS, STAND/GATE, FOB, FL, ETA, Airport */
    char extra[40] = "";
    const char *apn = lookup_airport_name(pay, plen);
    for (int i = 0; i + 4 < plen && i < 200; i++) {
        if (!memcmp(pay + i, "RWY", 3) || !memcmp(pay + i, "RUNWAY", 6)) {
            lv_snprintf(extra, sizeof extra, " %.12s", pay + i);
            break;
        }
        if (!memcmp(pay + i, "QNH", 3)) {
            lv_snprintf(extra, sizeof extra, " %.8s", pay + i);
            break;
        }
        if (!memcmp(pay + i, "STAND", 5) || !memcmp(pay + i, "GATE", 4)) {
            lv_snprintf(extra, sizeof extra, " %.10s", pay + i);
            break;
        }
        if (!memcmp(pay + i, "FOB", 3) || !memcmp(pay + i, "ETA", 3)) {
            lv_snprintf(extra, sizeof extra, " %.10s", pay + i);
            break;
        }
        if (pay[i] == 'F' && pay[i + 1] == 'L' &&
            pay[i + 2] >= '0' && pay[i + 2] <= '9' &&
            pay[i + 3] >= '0' && pay[i + 3] <= '9' &&
            pay[i + 4] >= '0' && pay[i + 4] <= '9') {
            int fl = (pay[i + 2] - '0') * 100 + (pay[i + 3] - '0') * 10 + (pay[i + 4] - '0');
            lv_snprintf(extra, sizeof extra, " %d00ft", fl);
            break;
        }
    }
    if (apn && !extra[0])
        lv_snprintf(extra, sizeof extra, " (%s)", apn);
    else if (apn && strlen(extra) < 20) {
        char tmp[40];
        lv_snprintf(tmp, sizeof tmp, " %s%s", apn, extra);
        m_strcopy(extra, tmp, sizeof extra);
    }

    if (pay[0])
        lv_snprintf(out, out_sz, "%s%s: %.130s", desc, extra, pay);
    else
        lv_snprintf(out, out_sz, "%s", desc);
}

static void acars_handle_frame(const char *buf, int len)
{
    if (len < 12) return;
    char reg[10] = {0}, flt[10] = {0};
    int j = 0;
    for (int i = 1; i < 8 && i < len && j < 9; i++)
        if (buf[i] > ' ' && buf[i] != '.') reg[j++] = buf[i];
    if (!reg[0]) {
        /* Ground station squitter (e.g. SQ 02XSLHREGLL...) */
        if (len >= 23 && buf[9] == 'S' && buf[10] == 'Q') {
            reg[0] = buf[17]; reg[1] = buf[18]; reg[2] = buf[19];
            reg[3] = '-'; reg[4] = 'G'; reg[5] = 'N'; reg[6] = 'D'; reg[7] = 0;
        } else {
            m_strcopy(reg, "ACFT", sizeof reg);
        }
    }

    /* ARINC 618 downlink flight ID (6 chars after validated 4-char MSN at offset 13..16) */
    acars_parse_flt(buf, len, flt);

    float lat = 999.0f, lon = 999.0f;
    for (int i = 8; i + 10 < len; i++) {
        if ((buf[i] == 'N' || buf[i] == 'S') && buf[i + 1] >= '0' && buf[i + 1] <= '9') {
            float la = parse_coord(buf + i + 1, 2);
            if (la <= 90.0f) {
                if (buf[i] == 'S') la = -la;
                for (int k = i + 5; k + 4 < len && k < i + 14; k++) {
                    if ((buf[k] == 'E' || buf[k] == 'W') && buf[k + 1] >= '0' && buf[k + 1] <= '9') {
                        float lo = parse_coord(buf + k + 1, 3);
                        if (lo <= 180.0f) {
                            if (buf[k] == 'W') lo = -lo;
                            lat = la; lon = lo;
                            break;
                        }
                    }
                }
            }
        }
        if (lat < 900.0f) break;
    }
    /* Also parse ground-squitter trailing N/S E/W coords like 05128N00027W */
    if (lat >= 900.0f) {
        for (int i = 12; i + 11 < len; i++) {
            if ((buf[i + 5] == 'N' || buf[i + 5] == 'S') &&
                (buf[i + 11] == 'E' || buf[i + 11] == 'W') &&
                buf[i] >= '0' && buf[i] <= '9') {
                float la = parse_coord(buf + i + 1, 2);
                float lo = parse_coord(buf + i + 6, 3);
                if (la <= 90.0f && lo <= 180.0f) {
                    lat = (buf[i + 5] == 'S') ? -la : la;
                    lon = (buf[i + 11] == 'W') ? -lo : lo;
                    break;
                }
            }
        }
    }

    int slot = -1;
    for (int i = 0; i < ac_count; i++)
        if (!strcmp(ac_list[i].reg, reg)) { slot = i; break; }
    if (slot < 0) {
        if (ac_count < ACARS_MAX_AC) slot = ac_count++;
        else {
            memmove(&ac_list[0], &ac_list[1], sizeof(ac_list[0]) * (ACARS_MAX_AC - 1));
            slot = ACARS_MAX_AC - 1;
        }
        memset(&ac_list[slot], 0, sizeof ac_list[slot]);
        m_strcopy(ac_list[slot].reg, reg, sizeof ac_list[slot].reg);
        const struct ac_ctry *ct = lookup_ac_ctry(reg);
        if (ct) {
            m_strcopy(ac_list[slot].cc, ct->cc, sizeof ac_list[slot].cc);
            ac_list[slot].fc1 = ct->c1; ac_list[slot].fc2 = ct->c2; ac_list[slot].fc3 = ct->c3;
        } else {
            m_strcopy(ac_list[slot].cc, "--", sizeof ac_list[slot].cc);
            ac_list[slot].fc1 = 0x406080; ac_list[slot].fc2 = 0x6080A0; ac_list[slot].fc3 = 0x406080;
        }
    } else if (slot < ac_count - 1) {
        /* Move active aircraft straight to the top of the list on every new message! */
        struct acars_ac tmp = ac_list[slot];
        memmove(&ac_list[slot], &ac_list[slot + 1], sizeof(ac_list[0]) * (size_t)(ac_count - 1 - slot));
        slot = ac_count - 1;
        ac_list[slot] = tmp;
    }
    if (flt[0])
        m_strcopy(ac_list[slot].flt, flt, sizeof ac_list[slot].flt);
    m_strcopy(ac_list[slot].airline, lookup_airline(ac_list[slot].flt, ac_list[slot].reg), sizeof ac_list[slot].airline);
    if (lat < 900.0f) {
        ac_list[slot].lat = lat;
        ac_list[slot].lon = lon;
        ac_list[slot].valid_pos = 1;
        ac_list[slot].pos_tick = xTaskGetTickCount();
    }
    ac_msg_cnt++;
    ac_list[slot].seen = ac_msg_cnt;

    /* Append human-readable message into this aircraft's personal history */
    int hi = ac_list[slot].hist_n;
    if (hi >= ACARS_HIST_N) {
        memmove(ac_list[slot].hist[0], ac_list[slot].hist[1], sizeof(ac_list[slot].hist[0]) * (ACARS_HIST_N - 1));
        hi = ACARS_HIST_N - 1;
    } else {
        ac_list[slot].hist_n++;
    }
    char hsum[168];
    acars_human_summary(buf, len, hsum, sizeof hsum);
    if (is_interesting_msg(hsum, lat < 900.0f))
        ac_list[slot].interesting = 1;
    lv_snprintf(ac_list[slot].hist[hi], sizeof ac_list[slot].hist[0],
                "%02d:%02d %s", gps.hh, gps.mm, hsum);
}

static void acars_sample(int16_t s)
{
    /* 2-pole Butterworth LPF @ fc = 1100 Hz, fs = 16000 Hz (kills 3600 Hz mixer image!) */
    static const float b0 = 0.035424f, b1 = 0.070848f, b2 = 0.035424f;
    static const float a1 = -1.400898f, a2 = 0.542594f;

    float x = (float)s * (1.0f / 32768.0f);
    ac_sig_lvl = 0.992f * ac_sig_lvl + 0.008f * fabsf(x);

    ac_ph += 2.0f * PI_F * 1800.0f / FS_AUD;
    if (ac_ph > 2.0f * PI_F) ac_ph -= 2.0f * PI_F;

    float ci = x * cosf(ac_ph);
    float cq = -x * sinf(ac_ph);

    float i = b0 * ci + b1 * ac_ix1 + b2 * ac_ix2 - a1 * ac_iy1 - a2 * ac_iy2;
    ac_ix2 = ac_ix1; ac_ix1 = ci; ac_iy2 = ac_iy1; ac_iy1 = i;
    float q = b0 * cq + b1 * ac_qx1 + b2 * ac_qx2 - a1 * ac_qy1 - a2 * ac_qy2;
    ac_qx2 = ac_qx1; ac_qx1 = cq; ac_qy2 = ac_qy1; ac_qy1 = q;

    /* Baseband FM discriminator: + for 2400 Hz (+600 Hz), - for 1200 Hz (-600 Hz) */
    float dphi = q * ac_pi - i * ac_pq;
    ac_pi = i;
    ac_pq = q;

    /* 7-sample (1 bit @ 2400 bd / 16 kHz) matched moving-average filter */
    ac_d_hist[ac_d_idx] = dphi;
    ac_d_idx = (ac_d_idx + 1) % 7;
    float sum = 0.0f;
    for (int k = 0; k < 7; k++) sum += ac_d_hist[k];
    ac_samp_idx++;

    /* 4 fixed clock phases (0.00, 0.25, 0.50, 0.75): zero PLL jitter, guaranteed <= 0.125 bit error */
    for (int ln = 0; ln < 4; ln++) {
        ac_lanes[ln].ph += 2400.0f / FS_AUD;
        if (ac_lanes[ln].ph >= 1.0f) {
            ac_lanes[ln].ph -= 1.0f;
            if (sum <= 0.0f)
                ac_lanes[ln].cur_bit ^= 1;
            acars_feed_bit(&ac_lanes[ln].d0, ac_lanes[ln].cur_bit);
            acars_feed_bit(&ac_lanes[ln].d1, ac_lanes[ln].cur_bit ^ 1);
        }
    }
}

static void radar_px(int x, int y, uint16_t c)
{
    if (x >= 0 && x < RADAR_W && y >= 0 && y < RADAR_H)
        radar_buf[y * RADAR_W + x] = c;
}

static void radar_circle(int cx, int cy, int r, uint16_t c)
{
    int x = r, y = 0, err = 1 - r;
    while (x >= y) {
        radar_px(cx + x, cy + y, c); radar_px(cx + y, cy + x, c);
        radar_px(cx - y, cy + x, c); radar_px(cx - x, cy + y, c);
        radar_px(cx - x, cy - y, c); radar_px(cx - y, cy - x, c);
        radar_px(cx + y, cy - x, c); radar_px(cx + x, cy - y, c);
        y++;
        if (err < 0) err += 2 * y + 1;
        else { x--; err += 2 * (y - x) + 1; }
    }
}

/* Compact 3x5 bitmap font for radar blip flight-number labels */
static void radar_char(int x, int y, char c, uint16_t col)
{
    static const uint16_t g_num[10] = {
        0x7B6F, 0x2497, 0x73E7, 0x72CF, 0x5BC9, 0x79CF, 0x79EF, 0x7249, 0x7BEF, 0x7BCF
    };
    static const uint16_t g_alp[26] = {
        0x2BED, 0x6BEF, 0x7927, 0x6B6E, 0x79E7, 0x79E4, 0x79EF, 0x5BED, 0x7497, 0x249E,
        0x5BAD, 0x4927, 0x5F6D, 0x7B6D, 0x7B6F, 0x7BE4, 0x7B6B, 0x7BAD, 0x79CF, 0x7492,
        0x5B6F, 0x5B6A, 0x5B7F, 0x5AAD, 0x5AA2, 0x72A7
    };
    uint16_t bits = 0;
    if (c >= '0' && c <= '9') bits = g_num[c - '0'];
    else if (c >= 'A' && c <= 'Z') bits = g_alp[c - 'A'];
    else if (c == '-') bits = 0x01C0;
    for (int row = 0; row < 5; row++)
        for (int col_i = 0; col_i < 3; col_i++)
            if (bits & (1u << (14 - (row * 3 + col_i))))
                radar_px(x + col_i, y + row, col);
}

static void radar_text(int x, int y, const char *s, uint16_t col)
{
    for (int i = 0; s[i] && i < 6; i++)
        radar_char(x + i * 4, y, s[i], col);
}

static void radar_redraw(void)
{
    uint16_t bg = rgb565(6, 18, 12), ring = rgb565(20, 105, 55), axis = rgb565(14, 65, 36);
    uint16_t self_c = rgb565(0, 230, 255), blip_c = rgb565(255, 210, 40), ap_c = rgb565(80, 255, 160);
    for (int i = 0; i < RADAR_W * RADAR_H; i++) radar_buf[i] = bg;
    int cx = RADAR_W / 2, cy = RADAR_H / 2, max_r = (RADAR_H / 2) - 6;
    for (int x = cx - max_r; x <= cx + max_r; x++) radar_px(x, cy, axis);
    for (int y = cy - max_r; y <= cy + max_r; y++) radar_px(cx, y, axis);
    /* Smooth solid CRT radar phosphor sweep wedge (0..32 deg behind leading edge) */
    static int sweep_deg = 0;
    sweep_deg = (sweep_deg + 5) % 360;
    float srad = (float)sweep_deg * (PI_F / 180.0f);
    float lx = sinf(srad), ly = -cosf(srad);
    int max_r2 = max_r * max_r;
    for (int dy = -max_r; dy <= max_r; dy++) {
        int dy2 = dy * dy;
        for (int dx = -max_r; dx <= max_r; dx++) {
            int r2 = dx * dx + dy2;
            if (r2 < 9 || r2 > max_r2) continue;
            /* Angle behind leading arm using dot & cross product */
            float cross = lx * (float)dy - ly * (float)dx;
            if (cross > 0.0f) continue; /* ahead of clockwise sweep */
            float dot = lx * (float)dx + ly * (float)dy;
            if (dot <= 0.0f) continue;  /* more than 90 deg behind */
            /* tan(theta) = -cross / dot; 32 deg -> tan(32) ~ 0.625 */
            float t = -cross / (dot + 1e-4f);
            if (t <= 0.625f) {
                float k = 1.0f - (t / 0.625f);
                k = k * k;              /* smooth exponential CRT phosphor decay */
                int gr = 18 + (int)(k * 225.0f);
                int rd = 6  + (int)(k * 60.0f);
                int bl = 12 + (int)(k * 90.0f);
                radar_px(cx + dx, cy + dy, rgb565((uint8_t)rd, (uint8_t)gr, (uint8_t)bl));
            }
        }
    }
    /* Re-draw crisp rings, axes & bright leading needle over the phosphor glow */
    for (int x = cx - max_r; x <= cx + max_r; x++) radar_px(x, cy, axis);
    for (int y = cy - max_r; y <= cy + max_r; y++) radar_px(cx, y, axis);
    radar_circle(cx, cy, max_r / 3, ring);
    radar_circle(cx, cy, (max_r * 2) / 3, ring);
    radar_circle(cx, cy, max_r, ring);
    uint16_t lead_c = rgb565(130, 255, 170);
    for (int r = 3; r <= max_r; r++)
        radar_px(cx + (int)(lx * (float)r), cy + (int)(ly * (float)r), lead_c);

    for (int dy = -2; dy <= 2; dy++)
        for (int dx = -2; dx <= 2; dx++)
            radar_px(cx + dx, cy + dy, self_c);

    float my_lat, my_lon; int is_gps;
    get_my_pos(&my_lat, &my_lon, &is_gps);
    TickType_t now_tk = xTaskGetTickCount();

    for (int i = 0; i < ac_count; i++) {
        if (!ac_list[i].valid_pos) continue;
        /* Auto-expire radar blip after 60 seconds without a fresh position ping */
        if ((now_tk - ac_list[i].pos_tick) > pdMS_TO_TICKS(60000))
            continue;
        float dk, brg;
        dist_bearing_km(my_lat, my_lon, ac_list[i].lat, ac_list[i].lon, &dk, &brg);
        if (dk > (float)ac_range_km) continue;
        float r = (dk / (float)ac_range_km) * (float)max_r;
        float rad = brg * PI_F / 180.0f;
        int px = cx + (int)(r * sinf(rad)), py = cy - (int)(r * cosf(rad));
        int is_gnd = (strlen(ac_list[i].reg) >= 4 && !memcmp(ac_list[i].reg + strlen(ac_list[i].reg) - 4, "-GND", 4));
        if (is_gnd) {
            /* Airport diamond icon on radar */
            for (int d = -2; d <= 2; d++) {
                radar_px(px + d, py, ap_c);
                radar_px(px, py + d, ap_c);
            }
            char tag[4] = { ac_list[i].reg[0], ac_list[i].reg[1], ac_list[i].reg[2], 0 };
            radar_text(px + 4, py - 2, tag, ap_c);
        } else {
            for (int dy = -2; dy <= 2; dy++)
                for (int dx = -2; dx <= 2; dx++)
                    radar_px(px + dx, py + dy, blip_c);
            const char *lbl = ac_list[i].flt[0] ? ac_list[i].flt : ac_list[i].reg;
            int tx = (px > RADAR_W - 28) ? (px - 26) : (px + 4);
            radar_text(tx, py - 2, lbl, blip_c);
        }
    }
    if (ac_canvas) lv_obj_invalidate(ac_canvas);
}

static void on_ac_tune1(lv_event_t *e) { (void)e; vdl2_stop(); radio_want_audio = 1; radio_want_filter = 0; radio_request(131525000u, RADIO_AM); }
static void on_ac_tune2(lv_event_t *e) { (void)e; vdl2_stop(); radio_want_audio = 1; radio_want_filter = 0; radio_request(131725000u, RADIO_AM); }
static int vdl2_freq_idx;
static void on_ac_vdl2(lv_event_t *e)
{
    (void)e;
    static const uint32_t vdl2_hz[5] = { 136725000u, 136775000u, 136825000u, 136875000u, 136975000u };
    static const char *const vdl2_nm[5] = {
        "VDL2 136.725 ARINC", "VDL2 136.775 SITA", "VDL2 136.825 ARINC2",
        "VDL2 136.875 SITA2", "VDL2 136.975 CSC"
    };
    radio_want_audio = 0;           /* free SHARC slot 0 for 24 kHz IQ */
    radio_want_filter = 0;
    radio_request(vdl2_hz[vdl2_freq_idx], RADIO_AM);
    if (!vdl2_is_on()) vdl2_start();
    menu_ui_note(vdl2_nm[vdl2_freq_idx]);
    vdl2_freq_idx = (vdl2_freq_idx + 1) % 5;
}

void vdl2_on_acars(const char *txt, int len, uint32_t src_icao, uint32_t dst_icao)
{
    (void)src_icao; (void)dst_icao;
    acars_handle_frame(txt, len);
}

void vdl2_on_avlc(uint32_t src_icao, uint32_t dst_icao, const char *summary)
{
    /* Keep the aircraft list 100% clean for real ACARS-over-VDL2 aircraft (tail, flight,
     * airline, flag, radar & stacked message history) instead of empty XID/RR housekeeping! */
    (void)src_icao; (void)dst_icao; (void)summary;
}
static void on_ac_rng(lv_event_t *e)
{
    (void)e;
    ac_range_km = (ac_range_km == 50) ? 150 : (ac_range_km == 150) ? 300 : 50;
    radar_redraw();
}

static void on_ac_up(lv_event_t *e) { (void)e; if (ac_scroll > 0) ac_scroll--; }
static void on_ac_dn(lv_event_t *e)
{
    (void)e;
    if (ac_scroll + ACARS_VIS_ROWS < ac_count) ac_scroll++;
}

static void on_ac_row(lv_event_t *e)
{
    int r = (int)(intptr_t)lv_event_get_user_data(e);
    int idx = ac_count - 1 - (ac_scroll + r);
    if (idx < 0 || idx >= ac_count || !ac_hist_panel) return;
    ac_sel_hist = idx;
    const struct acars_ac *a = &ac_list[idx];
    char flt_f[12];
    fmt_flight(a->flt, flt_f, sizeof flt_f);
    char title[64];
    if (flt_f[0])
        lv_snprintf(title, sizeof title, "%s %s (%s)", flt_f, a->reg, a->airline);
    else
        lv_snprintf(title, sizeof title, "%s (%s) - %d msgs", a->reg, a->airline, a->hist_n);
    lv_label_set_text(ac_hist_title, title);
    static char body[ACARS_HIST_N * 184];
    body[0] = 0;
    for (int i = a->hist_n - 1; i >= 0; i--) {
        m_strcat(body, a->hist[i], sizeof body);
        m_strcat(body, "\n", sizeof body);
    }
    lv_label_set_text(ac_hist_body, body[0] ? body : "No messages yet.");
    lv_obj_remove_flag(ac_hist_panel, LV_OBJ_FLAG_HIDDEN);
}

static void on_ac_hist_close(lv_event_t *e)
{
    (void)e;
    ac_sel_hist = -1;
    if (ac_hist_panel) lv_obj_add_flag(ac_hist_panel, LV_OBJ_FLAG_HIDDEN);
}

void acars_ui_open(lv_obj_t *parent)
{
    ac_open = 1;
    ac_sel_hist = -1;
    radio_want_audio = 1;
    ac_hdr = ui_text(parent, &ui_font_semi_12, UI_AMBER, "ACARS | GPS: ...");
    lv_obj_set_pos(ac_hdr, 8, 19);

    ac_canvas = lv_canvas_create(parent);
    lv_canvas_set_buffer(ac_canvas, radar_buf, RADAR_W, RADAR_H, LV_COLOR_FORMAT_RGB565);
    lv_obj_set_pos(ac_canvas, 8, 34);
    radar_redraw();

    ac_rng_lbl = ui_text(parent, &ui_font_semi_12, UI_CYAN, "150km");
    lv_obj_set_pos(ac_rng_lbl, 11, 36);

    /* Right side: 5 compact clickable aircraft rows with Country Flags + scroll */
    ac_scroll = 0;
    for (int r = 0; r < ACARS_VIS_ROWS; r++) {
        ac_row_box[r] = ui_box(parent, 130, 34 + r * 20, 320, 19);
        ui_panel_style(ac_row_box[r], 3, UI_BG1, UI_KEY, UI_EDGE);
        lv_obj_add_flag(ac_row_box[r], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(ac_row_box[r], on_ac_row, LV_EVENT_CLICKED, (void *)(intptr_t)r);

        ac_flag_s1[r] = ui_box(ac_row_box[r], 4,  2, 18, 5);
        ac_flag_s2[r] = ui_box(ac_row_box[r], 4,  7, 18, 5);
        ac_flag_s3[r] = ui_box(ac_row_box[r], 4, 12, 18, 5);
        ac_flag_v[r]  = ui_box(ac_row_box[r], 11, 2,  4, 15);
        lv_obj_set_style_bg_opa(ac_flag_s1[r], LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_opa(ac_flag_s2[r], LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_opa(ac_flag_s3[r], LV_OPA_TRANSP, 0);
        lv_obj_set_style_bg_opa(ac_flag_v[r],  LV_OPA_TRANSP, 0);
        lv_obj_remove_flag(ac_flag_s1[r], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_remove_flag(ac_flag_s2[r], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_remove_flag(ac_flag_s3[r], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_remove_flag(ac_flag_v[r],  LV_OBJ_FLAG_CLICKABLE);

        ac_row_lbl[r] = ui_text(ac_row_box[r], &ui_font_semi_12, UI_FG,
                                r == 0 ? "Listening ACARS / VDL2 (tap plane for msgs)" : "");
        lv_obj_set_pos(ac_row_lbl[r], 26, 2);
        lv_obj_set_width(ac_row_lbl[r], 290);
        lv_label_set_long_mode(ac_row_lbl[r], LV_LABEL_LONG_CLIP);
    }
    mk_small_btn(parent, 453, 34, 21, 48, "^", on_ac_up);
    mk_small_btn(parent, 453, 85, 21, 48, "v", on_ac_dn);

    mk_small_btn(parent,   8, 138, 102, 25, "131.525 AM", on_ac_tune1);
    mk_small_btn(parent, 114, 138, 102, 25, "131.725 AM", on_ac_tune2);
    mk_small_btn(parent, 220, 138, 126, 25, "RNG 50/150/300", on_ac_rng);
    mk_small_btn(parent, 350, 138, 122, 25, "VDL2 FREQ", on_ac_vdl2);

    /* Aircraft message history overlay */
    ac_hist_panel = ui_box(parent, 12, 20, 456, 140);
    ui_panel_style(ac_hist_panel, 6, UI_BG0, UI_BG1, UI_CYAN);
    lv_obj_add_flag(ac_hist_panel, LV_OBJ_FLAG_HIDDEN);
    ac_hist_title = ui_text(ac_hist_panel, &ui_font_bold_16, UI_AMBER, "");
    lv_obj_set_pos(ac_hist_title, 10, 6);
    ac_hist_body = ui_text(ac_hist_panel, &ui_font_semi_12, UI_FG, "");
    lv_obj_set_pos(ac_hist_body, 10, 26);
    lv_obj_set_width(ac_hist_body, 436);
    lv_label_set_long_mode(ac_hist_body, LV_LABEL_LONG_WRAP);
    mk_small_btn(ac_hist_panel, 366, 112, 80, 22, "BACK", on_ac_hist_close);
}

void acars_ui_close(void)
{
    ac_open = 0;
    vdl2_stop();
    ac_canvas = ac_hdr = ac_rng_lbl = ac_hist_panel = ac_hist_title = ac_hist_body = NULL;
    for (int r = 0; r < ACARS_VIS_ROWS; r++)
        ac_row_box[r] = ac_row_lbl[r] = ac_flag_s1[r] = ac_flag_s2[r] = ac_flag_s3[r] = ac_flag_v[r] = NULL;
}

void acars_ui_update(void)
{
    if (!ac_open || !ac_hdr) return;
    float lat, lon; int is_gps;
    get_my_pos(&lat, &lon, &is_gps);
    int sig = (int)(ac_sig_lvl * 300.0f); if (sig > 99) sig = 99;
    char h[72];
    if (vdl2_is_on()) {
        vdl2_poll();
        struct vdl2_stats vs; vdl2_get_stats(&vs);
        lv_snprintf(h, sizeof h, "VDL2 %lu.%03lu | SYN:%lu AVLC:%lu MSG:%lu | AC:%d",
                    (unsigned long)(radio.hz / 1000000), (unsigned long)(radio.hz % 1000000 / 1000),
                    (unsigned long)vs.syncs, (unsigned long)vs.avlc_ok,
                    (unsigned long)vs.acars_ok, ac_count);
    } else {
        lv_snprintf(h, sizeof h, "SIG:%02d%% SYN:%lu | GPS:%s | AC:%d | MSG:%lu",
                    sig, (unsigned long)ac_syn_cnt,
                    is_gps ? "FIX" : "WAIT", ac_count, (unsigned long)ac_msg_cnt);
    }
    lv_label_set_text(ac_hdr, h);
    if (ac_rng_lbl) {
        char r[16]; lv_snprintf(r, sizeof r, "%dkm", ac_range_km);
        lv_label_set_text(ac_rng_lbl, r);
    }
    if (ac_scroll > 0 && ac_scroll + ACARS_VIS_ROWS > ac_count)
        ac_scroll = ac_count > ACARS_VIS_ROWS ? ac_count - ACARS_VIS_ROWS : 0;
    for (int r = 0; r < ACARS_VIS_ROWS; r++) {
        int idx = ac_count - 1 - (ac_scroll + r);
        if (idx >= 0 && idx < ac_count) {
            const struct acars_ac *a = &ac_list[idx];
            int is_gnd = (strlen(a->reg) >= 4 && !memcmp(a->reg + strlen(a->reg) - 4, "-GND", 4));
            lv_obj_set_style_bg_opa(ac_flag_s1[r], LV_OPA_COVER, 0);
            lv_obj_set_style_bg_opa(ac_flag_s2[r], LV_OPA_COVER, 0);
            lv_obj_set_style_bg_opa(ac_flag_s3[r], LV_OPA_COVER, 0);
            if (is_gnd) {
                lv_obj_set_pos(ac_flag_s1[r], 4, 2);   lv_obj_set_size(ac_flag_s1[r], 18, 4);
                lv_obj_set_pos(ac_flag_s2[r], 6, 6);   lv_obj_set_size(ac_flag_s2[r], 14, 3);
                lv_obj_set_pos(ac_flag_s3[r], 4, 14);  lv_obj_set_size(ac_flag_s3[r], 18, 3);
                lv_obj_set_pos(ac_flag_v[r], 10, 9);   lv_obj_set_size(ac_flag_v[r],  6, 5);
                lv_obj_set_style_bg_color(ac_flag_s1[r], ui_c(0x40CEEC), 0);
                lv_obj_set_style_bg_color(ac_flag_s2[r], ui_c(0xFFB840), 0);
                lv_obj_set_style_bg_color(ac_flag_s3[r], ui_c(0x60DC8C), 0);
                lv_obj_set_style_bg_color(ac_flag_v[r],  ui_c(0xDCE8F4), 0);
                lv_obj_set_style_bg_opa(ac_flag_v[r], LV_OPA_COVER, 0);
            } else if (!strcmp(a->cc, "UK")) {
                lv_obj_set_pos(ac_flag_s1[r], 4,  2);  lv_obj_set_size(ac_flag_s1[r], 18, 5);
                lv_obj_set_pos(ac_flag_s2[r], 4,  7);  lv_obj_set_size(ac_flag_s2[r], 18, 5);
                lv_obj_set_pos(ac_flag_s3[r], 4, 12);  lv_obj_set_size(ac_flag_s3[r], 18, 5);
                lv_obj_set_pos(ac_flag_v[r], 11,  2);  lv_obj_set_size(ac_flag_v[r],  4, 15);
                lv_obj_set_style_bg_color(ac_flag_s1[r], ui_c(0xFFFFFF), 0);
                lv_obj_set_style_bg_color(ac_flag_s2[r], ui_c(0xCE1124), 0);
                lv_obj_set_style_bg_color(ac_flag_s3[r], ui_c(0xFFFFFF), 0);
                lv_obj_set_style_bg_color(ac_flag_v[r],  ui_c(0xCE1124), 0);
                lv_obj_set_style_bg_opa(ac_flag_v[r], LV_OPA_COVER, 0);
            } else {
                lv_obj_set_pos(ac_flag_s1[r], 4,  2);  lv_obj_set_size(ac_flag_s1[r], 18, 5);
                lv_obj_set_pos(ac_flag_s2[r], 4,  7);  lv_obj_set_size(ac_flag_s2[r], 18, 5);
                lv_obj_set_pos(ac_flag_s3[r], 4, 12);  lv_obj_set_size(ac_flag_s3[r], 18, 5);
                lv_obj_set_style_bg_color(ac_flag_s1[r], ui_c(a->fc1), 0);
                lv_obj_set_style_bg_color(ac_flag_s2[r], ui_c(a->fc2), 0);
                lv_obj_set_style_bg_color(ac_flag_s3[r], ui_c(a->fc3), 0);
                lv_obj_set_style_bg_opa(ac_flag_v[r], LV_OPA_TRANSP, 0);
            }

            /* Highlight interesting messages (RWY/QNH/ATIS/STAND/FOB/Dispatch/Pos) with gold border! */
            lv_obj_set_style_border_color(ac_row_box[r], ui_c(a->interesting ? 0xFFB840 : UI_EDGE), 0);

            char flt_f[12];
            fmt_flight(a->flt, flt_f, sizeof flt_f);
            const char *last_m = a->hist_n > 0 ? a->hist[a->hist_n - 1] : "";
            if (strlen(last_m) > 6) last_m += 6;
            char txt[96];
            const char *star = a->interesting ? "* " : "";
            if (a->valid_pos) {
                float dk, brg;
                dist_bearing_km(lat, lon, a->lat, a->lon, &dk, &brg);
                if (flt_f[0])
                    lv_snprintf(txt, sizeof txt, "%s%s %s %dkm %.18s", star, flt_f, a->reg, (int)dk, last_m);
                else
                    lv_snprintf(txt, sizeof txt, "%s%s %dkm %.22s", star, a->reg, (int)dk, last_m);
            } else if (flt_f[0]) {
                lv_snprintf(txt, sizeof txt, "%s%s %s | %.22s", star, flt_f, a->reg, last_m);
            } else {
                lv_snprintf(txt, sizeof txt, "%s%s | %.28s", star, a->reg, last_m);
            }
            lv_obj_set_style_text_color(ac_row_lbl[r], ui_c(a->interesting ? 0xFFE699 : UI_FG), 0);
            lv_label_set_text(ac_row_lbl[r], txt);
        } else {
            lv_obj_set_style_bg_opa(ac_flag_s1[r], LV_OPA_TRANSP, 0);
            lv_obj_set_style_bg_opa(ac_flag_s2[r], LV_OPA_TRANSP, 0);
            lv_obj_set_style_bg_opa(ac_flag_s3[r], LV_OPA_TRANSP, 0);
            lv_obj_set_style_bg_opa(ac_flag_v[r],  LV_OPA_TRANSP, 0);
            lv_obj_set_style_border_color(ac_row_box[r], ui_c(UI_EDGE), 0);
            if (ac_count > 0) lv_label_set_text(ac_row_lbl[r], "");
        }
    }
    radar_redraw();
}

/* ============================================================================
 * 2. APRS (1200 bd VHF FM / 300 bd HF USB) RX + LIVE GPS TX BEACON
 * ============================================================================ */
#define APRS_LOG_N 6
static lv_obj_t *ap_hdr, *ap_log_lbl, *ap_st_lbl;
static volatile int ap_open;
static int ap_hf_mode;
static char ap_logs[APRS_LOG_N][56];
static int ap_log_head;
static uint32_t ap_pkt_cnt;

static float ap_pm, ap_ps, ap_im, ap_qm, ap_is, ap_qs, ap_acc, ap_phase;
static int ap_last_tone, ap_ones, ap_in_pkt, ap_bit_i, ap_len;
static uint8_t ap_cur, ap_buf[128];
static uint32_t ap_tx_tones[1600];

static uint16_t ax25_crc16(const uint8_t *data, int len)
{
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
    }
    return (uint16_t)(~crc);
}

static void aprs_push_pkt(const uint8_t *f, int n)
{
    if (n < 16) return;
    uint16_t got = (uint16_t)(f[n - 2] | (f[n - 1] << 8));
    if (ax25_crc16(f, n - 2) != got) return;
    char src[10] = {0}; int j = 0;
    for (int i = 7; i < 13; i++) { char c = (char)(f[i] >> 1); if (c > ' ') src[j++] = c; }
    int ssid = (f[13] >> 1) & 0x0F;
    if (ssid) lv_snprintf(src + j, sizeof src - j, "-%d", ssid);
    int p = 14;
    while (p < n - 2 && !(f[p - 1] & 1)) p += 7;
    if (p + 2 < n - 2) p += 2;
    char line[56];
    int mlen = (n - 2) - p;
    if (mlen > 34) mlen = 34;
    if (mlen < 0) mlen = 0;
    lv_snprintf(line, sizeof line, "%s> %.*s", src, mlen, (const char *)(f + p));
    m_strcopy(ap_logs[ap_log_head], line, sizeof ap_logs[0]);
    ap_log_head = (ap_log_head + 1) % APRS_LOG_N;
    ap_pkt_cnt++;
}

static void aprs_sample(int16_t s)
{
    float x = (float)s * (1.0f / 32768.0f);
    float fm = ap_hf_mode ? 1600.0f : 1200.0f, fs = ap_hf_mode ? 1800.0f : 2200.0f;
    float bd = ap_hf_mode ? 300.0f : 1200.0f, a = ap_hf_mode ? 0.12f : 0.30f;
    ap_pm += 2.0f * PI_F * fm / FS_AUD; ap_ps += 2.0f * PI_F * fs / FS_AUD;
    if (ap_pm > 2.0f * PI_F) ap_pm -= 2.0f * PI_F;
    if (ap_ps > 2.0f * PI_F) ap_ps -= 2.0f * PI_F;
    ap_im = (1.0f - a) * ap_im + a * x * cosf(ap_pm);
    ap_qm = (1.0f - a) * ap_qm + a * x * sinf(ap_pm);
    ap_is = (1.0f - a) * ap_is + a * x * cosf(ap_ps);
    ap_qs = (1.0f - a) * ap_qs + a * x * sinf(ap_ps);
    ap_acc += (ap_im * ap_im + ap_qm * ap_qm) - (ap_is * ap_is + ap_qs * ap_qs);
    ap_phase += bd / FS_AUD;
    if (ap_phase >= 1.0f) {
        ap_phase -= 1.0f;
        int tone = ap_acc > 0.0f ? 1 : 0; ap_acc = 0.0f;
        int bit = (tone == ap_last_tone) ? 1 : 0; ap_last_tone = tone;
        if (bit) {
            if (++ap_ones == 7) { ap_in_pkt = 0; ap_ones = 0; }
            else if (ap_in_pkt) {
                ap_cur = (uint8_t)((ap_cur >> 1) | 0x80);
                if (++ap_bit_i == 8) {
                    if (ap_len < (int)sizeof ap_buf) ap_buf[ap_len++] = ap_cur;
                    ap_bit_i = 0; ap_cur = 0;
                }
            }
        } else {
            if (ap_ones == 6) {
                if (ap_in_pkt && ap_len >= 16) aprs_push_pkt(ap_buf, ap_len);
                ap_in_pkt = 1; ap_len = 0; ap_bit_i = 0; ap_cur = 0;
            } else if (ap_ones != 5 && ap_in_pkt) {
                ap_cur >>= 1;
                if (++ap_bit_i == 8) {
                    if (ap_len < (int)sizeof ap_buf) ap_buf[ap_len++] = ap_cur;
                    ap_bit_i = 0; ap_cur = 0;
                }
            }
            ap_ones = 0;
        }
    }
}

static void ax25_put_call(uint8_t *out, const char *call, int ssid, int last)
{
    for (int i = 0; i < 6; i++) {
        char c = (call[i] && call[i] != '-') ? call[i] : ' ';
        out[i] = (uint8_t)(c << 1);
    }
    out[6] = (uint8_t)(0x60 | ((ssid & 0x0F) << 1) | (last ? 1 : 0));
}

static void on_aprs_tx_beacon(lv_event_t *e)
{
    (void)e;
    if (radio_dig_tx_busy()) { menu_ui_note("TX busy"); return; }
    struct settings s; settings_get(&s);
    const char *call = s.my_call[0] ? s.my_call : "N0CALL";
    float lat, lon; int is_gps;
    get_my_pos(&lat, &lon, &is_gps);
    char ns = lat >= 0 ? 'N' : 'S', ew = lon >= 0 ? 'E' : 'W';
    float alat = fabsf(lat), alon = fabsf(lon);
    int ld = (int)alat, lm = (int)((alat - ld) * 60.0f), lmf = (int)(((alat - ld) * 60.0f - lm) * 100.0f);
    int od = (int)alon, om = (int)((alon - od) * 60.0f), omf = (int)(((alon - od) * 60.0f - om) * 100.0f);

    uint8_t pkt[128]; int p = 0;
    ax25_put_call(pkt + p, "APZ705", 0, 0); p += 7;
    ax25_put_call(pkt + p, call,     7, 0); p += 7;
    ax25_put_call(pkt + p, "WIDE1 ", 1, 0); p += 7;
    ax25_put_call(pkt + p, "WIDE2 ", 1, 1); p += 7;
    pkt[p++] = 0x03; pkt[p++] = 0xF0;
    p += lv_snprintf((char *)(pkt + p), sizeof pkt - p - 2,
                     "!%02d%02d.%02d%c/%03d%02d.%02d%c-Open705 IC-705",
                     ld, lm, lmf, ns, od, om, omf, ew);
    uint16_t fcs = ax25_crc16(pkt, p);
    pkt[p++] = (uint8_t)(fcs & 0xFF); pkt[p++] = (uint8_t)(fcs >> 8);

    uint32_t f_mark = ap_hf_mode ? 1600000u : 1200000u;
    uint32_t f_space = ap_hf_mode ? 1800000u : 2200000u;
    int nt = 0, tone = 0, ones = 0;
    for (int f = 0; f < 30 && nt + 8 < 1600; f++) {
        uint8_t b = 0x7E;
        for (int k = 0; k < 8; k++) {
            if (!((b >> k) & 1)) tone = !tone;
            ap_tx_tones[nt++] = tone ? f_mark : f_space;
        }
    }
    for (int i = 0; i < p && nt + 12 < 1600; i++) {
        for (int k = 0; k < 8; k++) {
            int bit = (pkt[i] >> k) & 1;
            if (bit) {
                ap_tx_tones[nt++] = tone ? f_mark : f_space;
                if (++ones == 5) { tone = !tone; ap_tx_tones[nt++] = tone ? f_mark : f_space; ones = 0; }
            } else { tone = !tone; ap_tx_tones[nt++] = tone ? f_mark : f_space; ones = 0; }
        }
    }
    for (int f = 0; f < 4 && nt + 8 < 1600; f++) {
        uint8_t b = 0x7E;
        for (int k = 0; k < 8; k++) {
            if (!((b >> k) & 1)) tone = !tone;
            ap_tx_tones[nt++] = tone ? f_mark : f_space;
        }
    }
    radio_dig_tx_start(ap_tx_tones, nt, ap_hf_mode ? 3333u : 833u, 0x3800);
    menu_ui_note(is_gps ? "TX APRS GPS Beacon!" : "TX APRS Home Beacon!");
}

static void on_ap_2m(lv_event_t *e)  { (void)e; ap_hf_mode = 0; radio_request(144800000u, RADIO_FM); }
static void on_ap_30m(lv_event_t *e) { (void)e; ap_hf_mode = 1; radio_request(10147600u,  RADIO_USB); }

void aprs_ui_open(lv_obj_t *parent)
{
    ap_open = 1; radio_want_audio = 1;
    ap_hdr = ui_text(parent, &ui_font_semi_12, UI_AMBER, "APRS 1200/300");
    lv_obj_set_pos(ap_hdr, 8, 20);
    lv_obj_t *box = ui_box(parent, 8, 36, 464, 80);
    ui_panel_style(box, 4, UI_BG1, UI_BG1, UI_EDGE);
    ap_log_lbl = ui_text(box, &ui_font_semi_12, UI_FG, "Listening for AX.25 APRS packets (144.800 FM / 10.1476 USB)...");
    lv_obj_set_pos(ap_log_lbl, 6, 4); lv_obj_set_width(ap_log_lbl, 452);
    ap_st_lbl = ui_text(parent, &ui_font_semi_12, UI_CYAN, "");
    lv_obj_set_pos(ap_st_lbl, 10, 120);
    mk_small_btn(parent,   8, 138, 134, 25, "2m 144.800 (1200)", on_ap_2m);
    mk_small_btn(parent, 148, 138, 134, 25, "30m 10.147 (300)", on_ap_30m);
    mk_small_btn(parent, 288, 138, 184, 25, "TX GPS BEACON",    on_aprs_tx_beacon);
}

void aprs_ui_close(void) { ap_open = 0; ap_hdr = ap_log_lbl = ap_st_lbl = NULL; }

void aprs_ui_update(void)
{
    if (!ap_open || !ap_hdr) return;
    float lat, lon; int is_gps;
    get_my_pos(&lat, &lon, &is_gps);
    char h[72];
    lv_snprintf(h, sizeof h, "%lu.%04lu MHz | %s | GPS:%s | PKT:%lu",
                (unsigned long)(radio.hz / 1000000), (unsigned long)(radio.hz % 1000000 / 100),
                ap_hf_mode ? "300bd HF" : "1200bd VHF", is_gps ? "FIX" : "HOME",
                (unsigned long)ap_pkt_cnt);
    lv_label_set_text(ap_hdr, h);
    if (ap_st_lbl) {
        char grid[8]; gps_grid(grid);
        char st[64];
        lv_snprintf(st, sizeof st, "QTH: %s  |  %s",
                    grid[0] ? grid : "WAIT GPS",
                    radio_dig_tx_busy() ? "TRANSMITTING BEACON..." : "RX Ready");
        lv_label_set_text(ap_st_lbl, st);
    }
    if (ap_log_lbl && ap_pkt_cnt > 0) {
        char txt[APRS_LOG_N * 60]; txt[0] = 0;
        for (int i = 0; i < APRS_LOG_N; i++) {
            int idx = (ap_log_head + APRS_LOG_N - 1 - i) % APRS_LOG_N;
            if (ap_logs[idx][0]) { m_strcat(txt, ap_logs[idx], sizeof txt); m_strcat(txt, "\n", sizeof txt); }
        }
        lv_label_set_text(ap_log_lbl, txt);
    }
}

/* ============================================================================
 * 3. CLEAN SNR-GATED CW AUTO-DECODER + NAVTEX / GMDSS DSC
 * ============================================================================ */
static lv_obj_t *cn_hdr, *cn_txt_lbl, *cn_lock_dot;
static volatile int cn_open;
static int cn_mode;                     /* 0: CW, 1: NAVTEX/DSC, 2: PSK31, 3: RTTY 50bd 425Hz + SYNOP */
static int rtty_freq_idx;
static char cn_buf[220];
static int cn_len;
static void cn_append(char c);

/* RTTY 50 baud, 425 Hz shift (1275 / 1700 Hz) ITA2 Baudot + WMO FM-12 SYNOP parser */
static float rt_pm, rt_ps, rt_im, rt_qm, rt_is, rt_qs, rt_acc, rt_ph;
static int rt_state, rt_bit_i, rt_figs, rt_prev_mark = 1;
static uint8_t rt_byte;
static char syn_tok[8];
static int syn_tlen, syn_stage;
static char syn_stn[8];
static char syn_summary[140];

static const char baudot_ltrs[32] = {
    0,'E','\n','A',' ','S','I','U','\r','D','R','J','N','F','C','K',
    'T','Z','L','W','H','Y','P','Q','O','B','G',0,'M','X','V',0
};
static const char baudot_figs[32] = {
    0,'3','\n','-',' ','\'','8','7','\r','$','4','\'',',','!',':','(',
    '5','+',')','2','#','6','0','1','9','?','&',0,'.','/',';',0
};

static const char *synop_wx(int ww)
{
    if (ww < 10) return "Clear/Fair";
    if (ww < 20) return "Mist/Haze";
    if (ww < 30) return "Recent Precip";
    if (ww < 40) return "Dust/Blowing";
    if (ww < 50) return "Fog";
    if (ww < 60) return "Drizzle";
    if (ww < 70) return "Rain";
    if (ww < 80) return "Snow";
    if (ww < 90) return "Showers";
    return "Thunderstorm";
}

static const char *synop_station_name(const char *id)
{
    static const struct { const char *id; const char *name; } st[] = {
        {"03772","Heathrow"},{"03776","Gatwick"},{"03769","Charlwood"},
        {"03808","Camborne"},{"03334","Manchester"},{"03160","Edinburgh"},
        {"10147","Hamburg"},{"10384","Berlin"},{"07149","Paris"},
        {"06240","Amsterdam"},{"06451","Brussels"},{"03953","Valentia"}
    };
    for (int i = 0; i < (int)(sizeof st / sizeof st[0]); i++)
        if (!strcmp(st[i].id, id)) return st[i].name;
    return "";
}

static int parse_int_n(const char *s, int n)
{
    int v = 0;
    for (int i = 0; i < n; i++) {
        if (s[i] < '0' || s[i] > '9') return -1;
        v = v * 10 + (s[i] - '0');
    }
    return v;
}

static void synop_feed_token(const char *tok)
{
    if (!strcmp(tok, "AAXX") || !strcmp(tok, "BBXX")) {
        syn_stage = 1;
        syn_stn[0] = 0;
        return;
    }
    if (strlen(tok) != 5) return;
    int all_dig = 1;
    for (int i = 0; i < 5; i++)
        if ((tok[i] < '0' || tok[i] > '9') && tok[i] != '/') all_dig = 0;
    if (!all_dig) return;

    static int s_cloud, s_wdir, s_wspd, s_temp, s_dew, s_pres, s_wx;
    if (syn_stage == 1) {
        syn_stage = 2;                  /* YYGGi header */
        return;
    }
    if (syn_stage == 2 || (!syn_stage && tok[0] >= '0' && tok[0] <= '1')) {
        m_strcopy(syn_stn, tok, sizeof syn_stn);
        s_cloud = s_wdir = s_wspd = s_pres = s_wx = -1;
        s_temp = s_dew = 9999;
        syn_stage = 3;
        return;
    }
    if (syn_stage == 3) { syn_stage = 4; return; } /* iRiXhVV */
    if (syn_stage == 4) {
        /* Nddff: Cloud cover (octas), wind dir (x10 deg), wind speed (kt) */
        s_cloud = (tok[0] >= '0' && tok[0] <= '9') ? (tok[0] - '0') : -1;
        s_wdir = parse_int_n(tok + 1, 2);
        s_wspd = parse_int_n(tok + 3, 2);
        syn_stage = 5;
    } else if (syn_stage >= 5) {
        if (tok[0] == '1') {            /* 1snTTT Air Temp (0.1 C) */
            int t = parse_int_n(tok + 2, 3);
            if (t >= 0) s_temp = (tok[1] == '1') ? -t : t;
        } else if (tok[0] == '2') {     /* 2snTdTdTd Dew Point (0.1 C) */
            int t = parse_int_n(tok + 2, 3);
            if (t >= 0) s_dew = (tok[1] == '1') ? -t : t;
        } else if (tok[0] == '4') {     /* 4PPPP Sea-Level Pressure (0.1 hPa) */
            int p = parse_int_n(tok + 1, 4);
            if (p >= 0) s_pres = (p < 5000 ? 10000 + p : p);
        } else if (tok[0] == '7') {     /* 7wwW1W2 Present Weather */
            s_wx = parse_int_n(tok + 1, 2);
        }
        /* Format clear plain-English weather report line */
        const char *sname = synop_station_name(syn_stn);
        char t_s[12] = "--", p_s[16] = "--", w_s[20] = "--";
        if (s_temp != 9999) {
            int at = s_temp < 0 ? -s_temp : s_temp;
            lv_snprintf(t_s, sizeof t_s, "%s%d.%dC", s_temp < 0 ? "-" : "+", at / 10, at % 10);
        }
        if (s_pres > 0)
            lv_snprintf(p_s, sizeof p_s, "%d.%dhPa", s_pres / 10, s_pres % 10);
        if (s_wdir >= 0 && s_wspd >= 0)
            lv_snprintf(w_s, sizeof w_s, "%03d*/%dkt", s_wdir * 10, s_wspd);
        lv_snprintf(syn_summary, sizeof syn_summary, "WX %s%s%s: %s %s W:%s %d/8 %s",
                    syn_stn, sname[0] ? " " : "", sname,
                    t_s, p_s, w_s, s_cloud >= 0 ? s_cloud : 0, s_wx >= 0 ? synop_wx(s_wx) : "");
    }
}

static void rtty_char(char c)
{
    if (!c) return;
    cn_append(c);
    if (c == ' ' || c == '\r' || c == '\n') {
        if (syn_tlen > 0) {
            syn_tok[syn_tlen] = 0;
            synop_feed_token(syn_tok);
            syn_tlen = 0;
        }
    } else if (syn_tlen < 7) {
        syn_tok[syn_tlen++] = c;
    }
}

static void rtty_sample(int16_t s)
{
    /* Verified live on DWD Pinneberg 4583 kHz @ 4581.5 kHz USB:
     * 50 baud, 450 Hz shift, Mark = 1275 Hz (LOW), Space = 1725 Hz (HIGH) */
    float x = (float)s * (1.0f / 32768.0f);
    rt_pm += 2.0f * PI_F * 1275.0f / FS_AUD;
    rt_ps += 2.0f * PI_F * 1725.0f / FS_AUD;
    if (rt_pm > 2.0f * PI_F) rt_pm -= 2.0f * PI_F;
    if (rt_ps > 2.0f * PI_F) rt_ps -= 2.0f * PI_F;
    rt_im = 0.95f * rt_im + 0.05f * x * cosf(rt_pm);
    rt_qm = 0.95f * rt_qm + 0.05f * x * sinf(rt_pm);
    rt_is = 0.95f * rt_is + 0.05f * x * cosf(rt_ps);
    rt_qs = 0.95f * rt_qs + 0.05f * x * sinf(rt_ps);
    float d = (rt_im * rt_im + rt_qm * rt_qm) - (rt_is * rt_is + rt_qs * rt_qs);
    int mark = d > 0.0f ? 1 : 0;

    if (rt_state == 0) {
        if (rt_prev_mark && !mark) {    /* True Mark->Space Start bit falling edge */
            rt_state = 1;
            rt_ph = 0.0f;               /* Integrate full bit [0.0..1.0] (zero cross-bit smear!) */
            rt_acc = 0.0f;
            rt_bit_i = 0;
            rt_byte = 0;
        }
        rt_prev_mark = mark;
        return;
    }
    rt_prev_mark = mark;
    rt_acc += d;
    rt_ph += 50.0f / FS_AUD;
    if (rt_ph >= 1.0f) {
        rt_ph -= 1.0f;
        int bit = rt_acc > 0.0f ? 1 : 0;
        rt_acc = 0.0f;
        if (rt_state == 1) {
            rt_state = (!bit) ? 2 : 0;  /* Verify start bit is Space */
        } else if (rt_state == 2) {
            rt_byte |= (uint8_t)(bit << rt_bit_i);
            if (++rt_bit_i == 5) rt_state = 3;
        } else {
            if (bit) {                  /* Valid Stop bit (Mark) */
                if (rt_byte == 0x1F)      rt_figs = 0;
                else if (rt_byte == 0x1B) rt_figs = 1;
                else {
                    if (rt_byte == 0x02 || rt_byte == 0x08) rt_figs = 0; /* reset on CR/LF */
                    rtty_char(rt_figs ? baudot_figs[rt_byte] : baudot_ltrs[rt_byte]);
                }
            }
            rt_state = 0;
        }
    }
}

static void on_cn_rtty_wx(lv_event_t *e)
{
    (void)e;
    /* Exact USB dial freqs (nominal - 1.5 kHz) for DWD Pinneberg 4583 / 7646 / 10100.8 kHz */
    static const uint32_t dwd_hz[3] = { 4581500u, 7644500u, 10099300u };
    cn_mode = 3;
    cn_len = 0; cn_buf[0] = 0;
    rt_figs = 0; rt_state = 0;
    syn_summary[0] = 0; syn_stage = 0; syn_tlen = 0;
    radio_request(dwd_hz[rtty_freq_idx], RADIO_USB);
    rtty_freq_idx = (rtty_freq_idx + 1) % 3;
}

/* BPSK31 (31.25 bd @ 1500 Hz) coherent differential demodulator + Varicode */
static float psk_p, psk_i, psk_q, psk_pi, psk_pq, psk_sym_ph;
static uint32_t psk_bits;
static int psk_zeros;
static uint32_t psk_tx_tones[600];

static const struct { uint16_t v; char c; } varicode[] = {
    {0x01,' '},{0x03,'e'},{0x05,'t'},{0x0B,'o'},{0x0D,'a'},{0x0F,'n'},
    {0x15,'i'},{0x17,'s'},{0x1B,'r'},{0x1D,'h'},{0x1F,'l'},{0x2B,'d'},
    {0x2D,'c'},{0x2F,'u'},{0x35,'m'},{0x37,'f'},{0x3B,'p'},{0x3D,'g'},
    {0x3F,'w'},{0x55,'y'},{0x57,'b'},{0x5B,'v'},{0x5D,'k'},{0x5F,'x'},
    {0x6B,'j'},{0x6D,'q'},{0x6F,'z'},{0x75,'E'},{0x77,'T'},{0x7B,'A'},
    {0x7D,'O'},{0x7F,'I'},{0xAB,'N'},{0xAD,'S'},{0xAF,'R'},{0xB5,'H'},
    {0xB7,'L'},{0xBB,'D'},{0xBD,'C'},{0xBF,'U'},{0xD5,'M'},{0xD7,'F'},
    {0xDB,'P'},{0xDD,'G'},{0xDF,'W'},{0xEB,'Y'},{0xED,'B'},{0xEF,'V'},
    {0xF5,'K'},{0xF7,'X'},{0xFB,'J'},{0xFD,'Q'},{0xFF,'Z'},
    {0x155,'0'},{0x157,'1'},{0x15B,'2'},{0x15D,'3'},{0x15F,'4'},
    {0x16B,'5'},{0x16D,'6'},{0x16F,'7'},{0x175,'8'},{0x177,'9'}
};

static void psk_sample(int16_t s)
{
    float x = (float)s * (1.0f / 32768.0f);
    psk_p += 2.0f * PI_F * 1500.0f / FS_AUD;
    if (psk_p > 2.0f * PI_F) psk_p -= 2.0f * PI_F;
    psk_i = 0.985f * psk_i + 0.015f * x * cosf(psk_p);
    psk_q = 0.985f * psk_q + 0.015f * x * sinf(psk_p);
    psk_sym_ph += 31.25f / FS_AUD;
    if (psk_sym_ph >= 1.0f) {
        psk_sym_ph -= 1.0f;
        float dot = psk_i * psk_pi + psk_q * psk_pq;
        float pwr = psk_i * psk_i + psk_q * psk_q;
        psk_pi = psk_i; psk_pq = psk_q;
        if (pwr < 0.0003f) { psk_bits = 0; psk_zeros = 0; return; }
        int bit = dot > 0.0f ? 1 : 0;   /* DBPSK: same phase = 1, 180 deg flip = 0 */
        if (bit == 0) {
            if (++psk_zeros == 2 && psk_bits > 0) {
                uint16_t code = (uint16_t)(psk_bits >> 1);
                for (int i = 0; i < (int)(sizeof varicode / sizeof varicode[0]); i++)
                    if (varicode[i].v == code) { cn_append(varicode[i].c); break; }
                psk_bits = 0;
            } else {
                psk_bits = (psk_bits << 1);
            }
        } else {
            psk_zeros = 0;
            psk_bits = (psk_bits << 1) | 1u;
        }
    }
}

static void on_cn_psk_tx(lv_event_t *e)
{
    (void)e;
    if (radio_dig_tx_busy()) { radio_dig_tx_abort(); menu_ui_note("PSK TX stopped"); return; }
    struct settings s; settings_get(&s);
    const char *call = s.my_call[0] ? s.my_call : "N0CALL";
    char msg[40];
    lv_snprintf(msg, sizeof msg, "CQ CQ DE %s %s K ", call, call);

    /* Encode Varicode bits into 31.25 bd phase-shift/BPSK tone sequence (sym_us = 32 ms) */
    int n = 0;
    for (int i = 0; i < 16; i++) psk_tx_tones[n++] = 1500000u; /* idle preamble */
    for (int i = 0; msg[i] && n + 16 < 600; i++) {
        uint16_t code = 0x01;
        for (int k = 0; k < (int)(sizeof varicode / sizeof varicode[0]); k++)
            if (varicode[k].c == msg[i]) { code = varicode[k].v; break; }
        int msb = 10;
        while (msb > 0 && !((code >> msb) & 1)) msb--;
        for (int b = msb; b >= 0; b--)
            psk_tx_tones[n++] = ((code >> b) & 1) ? 1500000u : 1515625u;
        psk_tx_tones[n++] = 1515625u;
        psk_tx_tones[n++] = 1515625u;   /* 00 char separator */
    }
    radio_dig_tx_start(psk_tx_tones, n, 32000u, 0x3800);
    menu_ui_note("TX PSK31 CQ!");
}

static void on_cn_psk(lv_event_t *e)  { (void)e; cn_mode = 2; cn_len = 0; cn_buf[0] = 0; radio_request(14070000u, RADIO_USB); }

/* CW Narrowband 700 Hz vs Broadband RMS SNR gate (blocks open-squelch noise!) */
static float cw_p, cw_i, cw_q, cw_tone_p, cw_wide_p, cw_snr;
static int cw_key, cw_dur, cw_dit = 1066; /* ~18 WPM */
static char cw_sym[8];
static int cw_slen;

static const struct { const char *m; char c; } morse_tbl[] = {
    {".-",'A'},{"-...",'B'},{"-.-.",'C'},{"-..",'D'},{".",'E'},{"..-.",'F'},
    {"--.",'G'},{"....",'H'},{"..",'I'},{".---",'J'},{"-.-",'K'},{".-..",'L'},
    {"--",'M'},{"-.",'N'},{"---",'O'},{".--.",'P'},{"--.-",'Q'},{".-.",'R'},
    {"...",'S'},{"-",'T'},{"..-",'U'},{"...-",'V'},{".--",'W'},{"-..-",'X'},
    {"-.--",'Y'},{"--..",'Z'},{"-----",'0'},{".----",'1'},{"..---",'2'},
    {"...--",'3'},{"....-",'4'},{".....",'5'},{"-....",'6'},{"--...",'7'},
    {"---..",'8'},{"----.",'9'},{"-..-.",'/'},{"..--..",'?'}
};

static void cn_append(char c)
{
    if (cn_len >= (int)sizeof(cn_buf) - 2) {
        memmove(cn_buf, cn_buf + 40, cn_len - 40);
        cn_len -= 40;
    }
    cn_buf[cn_len++] = c;
    cn_buf[cn_len] = 0;
}

static void cw_flush_char(void)
{
    if (!cw_slen) return;
    cw_sym[cw_slen] = 0;
    for (int i = 0; i < (int)(sizeof morse_tbl / sizeof morse_tbl[0]); i++) {
        if (!strcmp(morse_tbl[i].m, cw_sym)) {
            cn_append(morse_tbl[i].c);
            cw_slen = 0;
            return;
        }
    }
    /* Ignore invalid noise bursts instead of printing '*' garbage */
    cw_slen = 0;
}

static void cw_sample(int16_t s)
{
    float x = (float)s * (1.0f / 32768.0f);
    cw_p += 2.0f * PI_F * 700.0f / FS_AUD;
    if (cw_p > 2.0f * PI_F) cw_p -= 2.0f * PI_F;

    /* Tight narrowband I/Q (~60 Hz BW) vs broadband energy */
    cw_i = 0.985f * cw_i + 0.015f * x * cosf(cw_p);
    cw_q = 0.985f * cw_q + 0.015f * x * sinf(cw_p);
    float tp = 4.0f * (cw_i * cw_i + cw_q * cw_q);
    cw_tone_p = 0.95f * cw_tone_p + 0.05f * tp;
    cw_wide_p = 0.99f * cw_wide_p + 0.01f * (x * x);

    /* True narrowband-to-wideband SNR ratio + hysteresis: rejects white noise! */
    float ratio = cw_tone_p / (cw_wide_p + 0.0004f);
    cw_snr = 0.90f * cw_snr + 0.10f * ratio;

    int k = cw_key ? (cw_snr > 0.28f && cw_tone_p > 0.0005f)
                   : (cw_snr > 0.42f && cw_tone_p > 0.0012f);
    cw_dur++;
    if (k != cw_key && cw_dur >= 420) { /* >= 26 ms debounce */
        if (cw_key) {
            if (cw_dur < cw_dit * 2) {
                cw_dit = (cw_dit * 7 + cw_dur) / 8;
                if (cw_dit < 480) cw_dit = 480;   /* max ~40 WPM */
                if (cw_dit > 2400) cw_dit = 2400; /* min ~8 WPM */
                if (cw_slen < 7) cw_sym[cw_slen++] = '.';
            } else if (cw_dur < cw_dit * 7) {
                if (cw_slen < 7) cw_sym[cw_slen++] = '-';
            }
        } else {
            if (cw_dur > cw_dit * 2) cw_flush_char();
            if (cw_dur > cw_dit * 5 && cn_len > 0 && cn_buf[cn_len - 1] != ' ')
                cn_append(' ');
        }
        cw_key = k;
        cw_dur = 0;
    }
    if (!cw_key && cw_slen && cw_dur > cw_dit * 3)
        cw_flush_char();
}

/* NAVTEX / SITOR-B 100 baud 170 Hz shift */
static float nv_p1, nv_p2, nv_i1, nv_q1, nv_i2, nv_q2, nv_acc, nv_ph;
static uint8_t nv_shift;
static int nv_figs;

static void navtex_decode_7bit(uint8_t c)
{
    int ones = 0;
    for (int i = 0; i < 7; i++) ones += (c >> i) & 1;
    if (ones != 4) return;
    if (c == 0x5A) { nv_figs = 0; return; }
    if (c == 0x36) { nv_figs = 1; return; }
    if (c == 0x5C) { cn_append(' '); return; }
    if (c == 0x78 || c == 0x6C) { cn_append('\n'); return; }
    static const struct { uint8_t code; char l, f; } tbl[] = {
        {0x47,'A','-'},{0x72,'B','?'},{0x1D,'C',':'},{0x53,'D','$'},{0x56,'E','3'},
        {0x1B,'F','!'},{0x35,'G','&'},{0x69,'H','#'},{0x4D,'I','8'},{0x17,'J','\''},
        {0x1E,'K','('},{0x65,'L',')'},{0x39,'M','.'},{0x59,'N',','},{0x71,'O','9'},
        {0x2D,'P','0'},{0x2E,'Q','1'},{0x55,'R','4'},{0x4B,'S','\''},{0x74,'T','5'},
        {0x4E,'U','7'},{0x3C,'V','='},{0x27,'W','2'},{0x3A,'X','/'},{0x2B,'Y','6'},
        {0x63,'Z','+'}
    };
    for (int i = 0; i < (int)(sizeof tbl / sizeof tbl[0]); i++)
        if (tbl[i].code == c) { cn_append(nv_figs ? tbl[i].f : tbl[i].l); return; }
}

static void navtex_sample(int16_t s)
{
    float x = (float)s * (1.0f / 32768.0f);
    nv_p1 += 2.0f * PI_F * 1615.0f / FS_AUD;
    nv_p2 += 2.0f * PI_F * 1785.0f / FS_AUD;
    if (nv_p1 > 2.0f * PI_F) nv_p1 -= 2.0f * PI_F;
    if (nv_p2 > 2.0f * PI_F) nv_p2 -= 2.0f * PI_F;
    nv_i1 = 0.96f * nv_i1 + 0.04f * x * cosf(nv_p1);
    nv_q1 = 0.96f * nv_q1 + 0.04f * x * sinf(nv_p1);
    nv_i2 = 0.96f * nv_i2 + 0.04f * x * cosf(nv_p2);
    nv_q2 = 0.96f * nv_q2 + 0.04f * x * sinf(nv_p2);
    nv_acc += (nv_i1 * nv_i1 + nv_q1 * nv_q1) - (nv_i2 * nv_i2 + nv_q2 * nv_q2);
    nv_ph += 100.0f / FS_AUD;
    if (nv_ph >= 1.0f) {
        nv_ph -= 1.0f;
        int bit = nv_acc > 0.0f ? 1 : 0; nv_acc = 0.0f;
        nv_shift = (uint8_t)(((nv_shift >> 1) | (bit << 6)) & 0x7F);
        navtex_decode_7bit(nv_shift);
    }
}

static void on_cn_cw(lv_event_t *e)   { (void)e; cn_mode = 0; cn_len = 0; cn_buf[0] = 0; }
static void on_cn_518(lv_event_t *e)  { (void)e; cn_mode = 1; cn_len = 0; cn_buf[0] = 0; radio_request(518000u, RADIO_USB); }

void cwnav_ui_open(lv_obj_t *parent)
{
    cn_open = 1; radio_want_audio = 1;
    cn_lock_dot = ui_box(parent, 8, 5, 10, 10);
    lv_obj_set_style_radius(cn_lock_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(cn_lock_dot, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(cn_lock_dot, ui_c(0x304050), 0);

    cn_hdr = ui_text(parent, &ui_font_semi_12, UI_AMBER, "CW AUTO (Scope above!)");
    lv_obj_set_pos(cn_hdr, 22, 3);

    lv_obj_t *box = ui_box(parent, 6, 19, 468, 28);
    ui_panel_style(box, 3, UI_BG1, UI_BG1, UI_EDGE);
    cn_txt_lbl = ui_text(box, &ui_font_semi_14, UI_FG, "Waiting for 700Hz CW carrier...");
    lv_obj_set_pos(cn_txt_lbl, 6, 4); lv_obj_set_width(cn_txt_lbl, 456);

    mk_small_btn(parent,   6, 50,  86, 22, "CW AUTO",    on_cn_cw);
    mk_small_btn(parent,  96, 50,  86, 22, "PSK31 20m",  on_cn_psk);
    mk_small_btn(parent, 186, 50,  86, 22, "TX PSK31",   on_cn_psk_tx);
    mk_small_btn(parent, 276, 50,  98, 22, "RTTY WX",    on_cn_rtty_wx);
    mk_small_btn(parent, 378, 50,  96, 22, "NAVTEX 518", on_cn_518);
}

void cwnav_ui_close(void) { cn_open = 0; cn_hdr = cn_txt_lbl = cn_lock_dot = NULL; }

void cwnav_ui_update(void)
{
    if (!cn_open || !cn_hdr) return;
    int wpm = (1200 * 16) / (cw_dit > 200 ? cw_dit : 200);
    char h[64];
    if (!cn_mode) {
        lv_snprintf(h, sizeof h, "%lu.%03lu MHz | CW AUTO ~%d WPM | %s",
                    (unsigned long)(radio.hz / 1000000), (unsigned long)(radio.hz % 1000000 / 1000),
                    wpm, cw_key ? "TONE LOCK" : "SQUELCHED");
        if (cn_lock_dot)
            lv_obj_set_style_bg_color(cn_lock_dot, ui_c(cw_key ? 0x60DC8C : 0x304050), 0);
    } else if (cn_mode == 2) {
        lv_snprintf(h, sizeof h, "%lu.%03lu USB | PSK31 31.25bd @ 1500Hz | %s",
                    (unsigned long)(radio.hz / 1000000), (unsigned long)(radio.hz % 1000000 / 1000),
                    radio_dig_tx_busy() ? "TX PSK31!" : "RX Ready");
        if (cn_lock_dot)
            lv_obj_set_style_bg_color(cn_lock_dot, ui_c(radio_dig_tx_busy() ? 0xFF5A5A : 0x40CEEC), 0);
    } else if (cn_mode == 3) {
        lv_snprintf(h, sizeof h, "%lu.%03lu USB | DWD RTTY 50bd 450Hz + SYNOP WX",
                    (unsigned long)(radio.hz / 1000000), (unsigned long)(radio.hz % 1000000 / 1000));
        if (cn_lock_dot)
            lv_obj_set_style_bg_color(cn_lock_dot, ui_c(syn_summary[0] ? 0x60DC8C : 0xFFB840), 0);
    } else {
        lv_snprintf(h, sizeof h, "%lu.%03lu MHz | NAVTEX / GMDSS DSC 100bd",
                    (unsigned long)(radio.hz / 1000000), (unsigned long)(radio.hz % 1000000 / 1000));
    }
    lv_label_set_text(cn_hdr, h);
    if (cn_txt_lbl) {
        if (cn_mode == 3 && syn_summary[0]) {
            lv_label_set_text(cn_txt_lbl, syn_summary);
        } else if (cn_len > 0) {
            /* Show live scrolling tail (last ~46 chars, newlines -> spaces) */
            char tail[52];
            int n = 0, prev_sp = 1;
            int start = cn_len > 64 ? cn_len - 64 : 0;
            char clean[68];
            int cl = 0;
            for (int i = start; i < cn_len && cl < 66; i++) {
                char ch = cn_buf[i];
                if (ch == '\r' || ch == '\n') ch = ' ';
                if (ch < 0x20 || ch > 0x7E) continue;
                if (ch == ' ' && prev_sp) continue;
                prev_sp = (ch == ' ');
                clean[cl++] = ch;
            }
            clean[cl] = 0;
            int off = cl > 46 ? cl - 46 : 0;
            for (int i = off; i < cl && n < 50; i++) tail[n++] = clean[i];
            tail[n] = 0;
            lv_label_set_text(cn_txt_lbl, n ? tail : "Waiting for signal...");
        }
    }
}

void dig_modes_audio(int16_t s)
{
    if (ac_open) acars_sample(s);
    if (ap_open) aprs_sample(s);
    if (cn_open) {
        if (cn_mode == 1)      navtex_sample(s);
        else if (cn_mode == 2) psk_sample(s);
        else if (cn_mode == 3) rtty_sample(s);
        else                   cw_sample(s);
    }
}

/* ============================================================================
 * 4. WEB GUI DIGITAL CHAT HUB (RX JSON FEED + CW / PSK31 / APRS / FT8 TX)
 * ============================================================================ */
extern int ft8_web_tx(const char *arg, char *resp, int resp_sz);
extern int ft8_web_append_json(char *out, int pos, int max);
extern int pocsag_web_append_json(char *out, int pos, int max);

static uint32_t cw_tx_tones[600];

static int dig_tx_cw_text(const char *text, char *resp, int resp_sz)
{
    if (radio_dig_tx_busy()) { lv_snprintf(resp, resp_sz, "TX Busy"); return -1; }
    int n = 0;
    for (int i = 0; text[i] && n + 20 < 600; i++) {
        char c = text[i];
        if (c >= 'a' && c <= 'z') c = (char)(c - 32);
        if (c == ' ') {
            for (int k = 0; k < 4 && n < 600; k++) cw_tx_tones[n++] = 0u;
            continue;
        }
        const char *m = NULL;
        for (int k = 0; k < (int)(sizeof morse_tbl / sizeof morse_tbl[0]); k++)
            if (morse_tbl[k].c == c) { m = morse_tbl[k].m; break; }
        if (!m) continue;
        for (int j = 0; m[j] && n + 5 < 600; j++) {
            int len = (m[j] == '-') ? 3 : 1;
            for (int k = 0; k < len; k++) cw_tx_tones[n++] = 700000u;
            cw_tx_tones[n++] = 0u;      /* 1-dit intra-char gap */
        }
        cw_tx_tones[n++] = 0u;
        cw_tx_tones[n++] = 0u;          /* +2 = 3-dit inter-char gap */
    }
    if (n <= 0) { lv_snprintf(resp, resp_sz, "Empty CW text"); return -1; }
    radio_dig_tx_start(cw_tx_tones, n, 66000u, 0x3800); /* ~18 WPM */
    lv_snprintf(resp, resp_sz, "TX CW (%d units): %.24s", n, text);
    return 0;
}

static int dig_tx_psk_text(const char *text, char *resp, int resp_sz)
{
    if (radio_dig_tx_busy()) { lv_snprintf(resp, resp_sz, "TX Busy"); return -1; }
    int n = 0;
    for (int i = 0; i < 16; i++) psk_tx_tones[n++] = 1500000u;
    for (int i = 0; text[i] && n + 16 < 600; i++) {
        uint16_t code = 0x01;
        for (int k = 0; k < (int)(sizeof varicode / sizeof varicode[0]); k++)
            if (varicode[k].c == text[i]) { code = varicode[k].v; break; }
        int msb = 10;
        while (msb > 0 && !((code >> msb) & 1)) msb--;
        for (int b = msb; b >= 0; b--)
            psk_tx_tones[n++] = ((code >> b) & 1) ? 1500000u : 1515625u;
        psk_tx_tones[n++] = 1515625u;
        psk_tx_tones[n++] = 1515625u;
    }
    if (n <= 16) { lv_snprintf(resp, resp_sz, "Empty PSK text"); return -1; }
    radio_dig_tx_start(psk_tx_tones, n, 32000u, 0x3800);
    lv_snprintf(resp, resp_sz, "TX PSK31: %.28s", text);
    return 0;
}

static int dig_tx_aprs_text(const char *text, char *resp, int resp_sz)
{
    if (radio_dig_tx_busy()) { lv_snprintf(resp, resp_sz, "TX Busy"); return -1; }
    if (!text[0] || !strcmp(text, "BEACON")) {
        on_aprs_tx_beacon(NULL);
        lv_snprintf(resp, resp_sz, "TX APRS GPS Beacon!");
        return 0;
    }
    struct settings s; settings_get(&s);
    const char *call = s.my_call[0] ? s.my_call : "N0CALL";
    uint8_t pkt[128]; int p = 0;
    ax25_put_call(pkt + p, "APZ705", 0, 0); p += 7;
    ax25_put_call(pkt + p, call,     7, 0); p += 7;
    ax25_put_call(pkt + p, "WIDE1 ", 1, 0); p += 7;
    ax25_put_call(pkt + p, "WIDE2 ", 1, 1); p += 7;
    pkt[p++] = 0x03; pkt[p++] = 0xF0;

    /* Format "TOCALL:message" as standard APRS message (:TOCALL   :msg), else status (>text) */
    const char *colon = strchr(text, ':');
    if (colon && colon > text && (colon - text) <= 9) {
        char to[10];
        int tl = (int)(colon - text);
        for (int i = 0; i < 9; i++) {
            char c = (i < tl) ? text[i] : ' ';
            if (c >= 'a' && c <= 'z') c = (char)(c - 32);
            to[i] = c;
        }
        to[9] = 0;
        p += lv_snprintf((char *)(pkt + p), sizeof pkt - p - 2, ":%s:%.45s", to, colon + 1);
    } else {
        p += lv_snprintf((char *)(pkt + p), sizeof pkt - p - 2, ">%.55s", text);
    }
    uint16_t fcs = ax25_crc16(pkt, p);
    pkt[p++] = (uint8_t)(fcs & 0xFF); pkt[p++] = (uint8_t)(fcs >> 8);

    uint32_t f_mark = ap_hf_mode ? 1600000u : 1200000u;
    uint32_t f_space = ap_hf_mode ? 1800000u : 2200000u;
    int nt = 0, tone = 0, ones = 0;
    for (int f = 0; f < 30 && nt + 8 < 1600; f++) {
        uint8_t b = 0x7E;
        for (int k = 0; k < 8; k++) {
            if (!((b >> k) & 1)) tone = !tone;
            ap_tx_tones[nt++] = tone ? f_mark : f_space;
        }
    }
    for (int i = 0; i < p && nt + 12 < 1600; i++) {
        for (int k = 0; k < 8; k++) {
            int bit = (pkt[i] >> k) & 1;
            if (bit) {
                ap_tx_tones[nt++] = tone ? f_mark : f_space;
                if (++ones == 5) { tone = !tone; ap_tx_tones[nt++] = tone ? f_mark : f_space; ones = 0; }
            } else { tone = !tone; ap_tx_tones[nt++] = tone ? f_mark : f_space; ones = 0; }
        }
    }
    for (int f = 0; f < 4 && nt + 8 < 1600; f++) {
        uint8_t b = 0x7E;
        for (int k = 0; k < 8; k++) {
            if (!((b >> k) & 1)) tone = !tone;
            ap_tx_tones[nt++] = tone ? f_mark : f_space;
        }
    }
    radio_dig_tx_start(ap_tx_tones, nt, ap_hf_mode ? 3333u : 833u, 0x3800);
    lv_snprintf(resp, resp_sz, "TX AX.25: %.28s", text);
    return 0;
}

static int j_esc(char *out, int pos, int max, const char *s)
{
    for (; *s && pos + 2 < max; s++) {
        char c = *s;
        if (c == '"' || c == '\\') { out[pos++] = '\\'; out[pos++] = c; }
        else if (c == '\n') { out[pos++] = '\\'; out[pos++] = 'n'; }
        else if (c == '\r') { /* skip */ }
        else if ((unsigned char)c >= 0x20) out[pos++] = c;
    }
    out[pos] = 0;
    return pos;
}

int dig_web_get_json(char *out, int max)
{
    struct settings s; settings_get(&s);
    const char *mycall = s.my_call[0] ? s.my_call : "N0CALL";
    const char *act = ac_open ? "acars" : ap_open ? "aprs" :
                      cn_open ? (cn_mode == 0 ? "cw" : cn_mode == 1 ? "navtex" : cn_mode == 2 ? "psk" : "rtty") : "none";
    int p = lv_snprintf(out, max, "{\"active\":\"%s\",\"call\":\"%s\",\"hz\":%lu,\"tx\":%d,\"cw\":\"",
                        act, mycall, (unsigned long)radio.hz, radio_dig_tx_busy() ? 1 : 0);
    p = j_esc(out, p, max - 64, cn_buf);
    p += lv_snprintf(out + p, max - p, "\",\"synop\":\"");
    p = j_esc(out, p, max - 64, syn_summary);
    p += lv_snprintf(out + p, max - p, "\",\"aprs\":[");
    int first = 1;
    for (int i = 0; i < APRS_LOG_N && p + 80 < max; i++) {
        int idx = (ap_log_head + APRS_LOG_N - 1 - i) % APRS_LOG_N;
        if (!ap_logs[idx][0]) continue;
        if (!first) out[p++] = ',';
        first = 0;
        out[p++] = '"';
        p = j_esc(out, p, max - 64, ap_logs[idx]);
        out[p++] = '"';
    }
    p += lv_snprintf(out + p, max - p, "],\"acars\":[");
    first = 1;
    float my_lat, my_lon; int is_gps;
    get_my_pos(&my_lat, &my_lon, &is_gps);
    for (int i = ac_count - 1; i >= 0 && p + 120 < max; i--) {
        const struct acars_ac *a = &ac_list[i];
        int dk = -1;
        if (a->valid_pos) { float d, b; dist_bearing_km(my_lat, my_lon, a->lat, a->lon, &d, &b); dk = (int)d; }
        const char *lm = a->hist_n > 0 ? a->hist[a->hist_n - 1] : "";
        if (!first) out[p++] = ',';
        first = 0;
        p += lv_snprintf(out + p, max - p, "{\"reg\":\"");
        p = j_esc(out, p, max - 64, a->reg);
        p += lv_snprintf(out + p, max - p, "\",\"flt\":\"");
        p = j_esc(out, p, max - 64, a->flt);
        p += lv_snprintf(out + p, max - p, "\",\"cc\":\"");
        p = j_esc(out, p, max - 64, a->cc);
        p += lv_snprintf(out + p, max - p, "\",\"air\":\"");
        p = j_esc(out, p, max - 64, a->airline);
        p += lv_snprintf(out + p, max - p, "\",\"km\":%d,\"msg\":\"", dk);
        p = j_esc(out, p, max - 64, lm);
        p += lv_snprintf(out + p, max - p, "\"}");
    }
    p += lv_snprintf(out + p, max - p, "],");
    p = ft8_web_append_json(out, p, max - 128);
    if (p + 2 < max) out[p++] = ',';
    p = pocsag_web_append_json(out, p, max - 128);
    {
        struct vdl2_stats vs; vdl2_get_stats(&vs);
        p += lv_snprintf(out + p, (size_t)(max - p),
                         ",\"vdl2\":{\"on\":%d,\"iq\":%lu,\"bursts\":%lu,\"syncs\":%lu,\"avlc\":%lu,\"acars\":%lu}",
                         vdl2_is_on() ? 1 : 0, (unsigned long)vs.iq_pairs, (unsigned long)vs.bursts,
                         (unsigned long)vs.syncs, (unsigned long)vs.avlc_ok, (unsigned long)vs.acars_ok);
    }
    if (p + 2 < max) { out[p++] = '}'; out[p] = 0; }
    return p;
}

int dig_web_handle_tx(const char *req, char *resp, int resp_sz)
{
    if (!strncmp(req, "STOP", 4)) {
        radio_dig_tx_abort();
        lv_snprintf(resp, resp_sz, "TX Aborted");
        return 0;
    }
    if (!strncmp(req, "CW:", 3))
        return dig_tx_cw_text(req + 3, resp, resp_sz);
    if (!strncmp(req, "PSK:", 4))
        return dig_tx_psk_text(req + 4, resp, resp_sz);
    if (!strncmp(req, "APRS:", 5))
        return dig_tx_aprs_text(req + 5, resp, resp_sz);
    if (!strncmp(req, "FT8:", 4))
        return ft8_web_tx(req + 4, resp, resp_sz);
    lv_snprintf(resp, resp_sz, "Unknown TX mode");
    return -1;
}
