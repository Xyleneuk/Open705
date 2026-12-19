/* 128-Channel Programmable Memory & Repeater Bank (MENU -> MEMORY)
 * Persisted in \IC-705\MEMS.BIN on SD (loaded/saved by remote_task).
 * Supports FM TONE/TSQL + CTCSS, TX Offset, D-STAR (RPT1/RPT2/UR), and DMR (TG/CC/TS). */
#include <string.h>
#include "app_math.h"
#include "mem_ui.h"
#include "theme.h"
#include "radio.h"
#include "menu_ui.h"
#include "fat.h"
#include "remote.h"

#define MEM_MAX   1024
#define MEM_MAGIC 0x4D454D33u           /* "MEM3" (1024-ch 512B-aligned) */

enum { TONE_OFF = 0, TONE_TX = 1, TONE_TSQL = 2 };

struct mem_slot {
    char name[16];
    uint32_t hz;
    uint8_t mode;
    uint8_t tone_mode;                  /* TONE_OFF, TONE_TX, TONE_TSQL */
    uint16_t ctcss_dhz;                 /* 0.1 Hz (e.g. 1035 = 103.5 Hz) */
    int32_t offset_hz;                  /* signed TX offset in Hz */
    /* D-STAR repeater fields */
    char rptr1[9];
    char rptr2[9];
    char urcall[9];
    /* DMR repeater fields */
    uint8_t dmr_cc;                     /* Color Code 0..15 */
    uint8_t dmr_ts;                     /* Time Slot 1..2 */
    uint16_t dmr_tg;                    /* Talkgroup (e.g. 235, 9, 91) */
};

struct mem_bank {
    uint32_t magic;
    uint32_t count;
    struct mem_slot slots[MEM_MAX];
    uint8_t _pad[504];                  /* 8 + 1024*60 + 504 = 61952B (exact 121x512B sectors) */
};

struct mem_def {
    const char *name;
    uint32_t hz;
    uint8_t mode;
    int32_t offset_hz;
    uint8_t tone_mode;
    uint16_t ctcss_dhz;
    const char *r1, *r2, *ur;
    uint8_t cc, ts;
    uint16_t tg;
};

static const struct mem_def defaults[] = {
    { "2m Calling",   145500000u, RADIO_FM,         0, TONE_OFF,     0, "",         "",         "",       0, 1,   0 },
    { "70cm Calling", 433500000u, RADIO_FM,         0, TONE_OFF,     0, "",         "",         "",       0, 1,   0 },
    { "2m Repeater",  145600000u, RADIO_FM,   -600000, TONE_TX,    885, "",         "",         "",       0, 1,   0 },
    { "70cm YSF Rpt", 439000000u, RADIO_YSF, -7600000, TONE_OFF,     0, "",         "",         "",       0, 1,   0 },
    { "70cm DMR Rpt", 439500000u, RADIO_DMR, -7600000, TONE_OFF,     0, "",         "",         "",       1, 2,  91 },
    { "70cm D-STAR",  439475000u, RADIO_DV,  -7600000, TONE_OFF,     0, "DIRECT  ", "DIRECT  ", "CQCQCQ", 0, 1,   0 },
    { "DAPNET EU",    439987500u, RADIO_FM,         0, TONE_OFF,     0, "",         "",         "",       0, 1,   0 },
    { "APRS 2m EU",   144800000u, RADIO_FM,         0, TONE_OFF,     0, "",         "",         "",       0, 1,   0 },
    { "APRS 2m US",   144390000u, RADIO_FM,         0, TONE_OFF,     0, "",         "",         "",       0, 1,   0 },
    { "APRS 30m HF",   10147600u, RADIO_USB,        0, TONE_OFF,     0, "",         "",         "",       0, 1,   0 },
    { "ACARS EU 1",   131525000u, RADIO_AM,         0, TONE_OFF,     0, "",         "",         "",       0, 1,   0 },
    { "ACARS EU 2",   131725000u, RADIO_AM,         0, TONE_OFF,     0, "",         "",         "",       0, 1,   0 },
    { "FT8 20m",       14074000u, RADIO_USB,        0, TONE_OFF,     0, "",         "",         "",       0, 1,   0 },
    { "SSTV 20m",      14230000u, RADIO_USB,        0, TONE_OFF,     0, "",         "",         "",       0, 1,   0 },
    { "WEFAX 4610",     4610000u, RADIO_USB,        0, TONE_OFF,     0, "",         "",         "",       0, 1,   0 },
    { "NAVTEX 518",      518000u, RADIO_USB,        0, TONE_OFF,     0, "",         "",         "",       0, 1,   0 },
};

static const int32_t offsets[] = {
    0, -600000, +600000, -1600000, +1600000, -5000000, +5000000, -7600000, +7600000, -9000000, +9000000
};
static const uint16_t ctcss_list[] = {
    0, 670, 719, 770, 825, 885, 948, 1035, 1109, 1188, 1230, 1413, 1567, 1738, 2035
};
static const uint8_t mode_cycle[] = {
    RADIO_FM, RADIO_YSF, RADIO_DMR, RADIO_DV, RADIO_USB, RADIO_LSB, RADIO_AM, RADIO_CW
};
static const uint16_t dmr_tgs[] = { 9, 91, 235, 2350, 2351, 2352, 23520, 9990 };

#define VIS_ROWS 4

static struct mem_bank bank __attribute__((aligned(4)));
static volatile int bank_init, bank_dirty;
static lv_obj_t *row_box[VIS_ROWS], *row_name[VIS_ROWS], *row_info[VIS_ROWS], *page_lbl;
static lv_obj_t *ed_panel, *ed_info;
static int sel, top;

static void seed_defaults(void)
{
    int n = (int)(sizeof defaults / sizeof defaults[0]);
    if (n > MEM_MAX) n = MEM_MAX;
    memset(&bank, 0, sizeof bank);
    bank.magic = MEM_MAGIC;
    bank.count = (uint32_t)n;
    for (int i = 0; i < n; i++) {
        struct mem_slot *s = &bank.slots[i];
        m_strcopy(s->name, defaults[i].name, sizeof s->name);
        s->hz = defaults[i].hz;
        s->mode = defaults[i].mode;
        s->offset_hz = defaults[i].offset_hz;
        s->tone_mode = defaults[i].tone_mode;
        s->ctcss_dhz = defaults[i].ctcss_dhz;
        m_strcopy(s->rptr1, defaults[i].r1, sizeof s->rptr1);
        m_strcopy(s->rptr2, defaults[i].r2, sizeof s->rptr2);
        m_strcopy(s->urcall, defaults[i].ur, sizeof s->urcall);
        s->dmr_cc = defaults[i].cc;
        s->dmr_ts = defaults[i].ts ? defaults[i].ts : 1;
        s->dmr_tg = defaults[i].tg;
    }
    bank_init = 1;
}

void mem_file_load(void)
{
    uint32_t cl, sz;
    if (ic705_dir && !fat_find_in(ic705_dir, "MEMS.BIN", 0, &cl, &sz) &&
        sz == sizeof bank && !fat_load(cl, sz, (uint8_t *)&bank, sizeof bank) &&
        bank.magic == MEM_MAGIC && bank.count > 0 && bank.count <= MEM_MAX) {
        bank_init = 1;
        return;
    }
    seed_defaults();
}

void mem_file_poll(void)
{
    if (!bank_dirty || !ic705_dir)
        return;
    bank_dirty = 0;
    fat_write(ic705_dir, "MEMS.BIN", (const uint8_t *)&bank, sizeof bank, 0x5B87, 0);
}

static const char *mode_tag(int m)
{
    switch (m) {
    case RADIO_FM:  return "FM";
    case RADIO_USB: return "USB";
    case RADIO_LSB: return "LSB";
    case RADIO_AM:  return "AM";
    case RADIO_CW:  return "CW";
    case RADIO_YSF: return "YSF";
    case RADIO_DMR: return "DMR";
    case RADIO_DV:  return "D*";
    case RADIO_P25: return "P25";
    case RADIO_M17: return "M17";
    default:        return "DIG";
    }
}

static const char *tone_tag(int t)
{
    return t == TONE_TSQL ? "TSQL" : t == TONE_TX ? "TONE" : "OFF";
}

static void refresh_edit(void)
{
    if (!ed_info || sel >= (int)bank.count) return;
    const struct mem_slot *m = &bank.slots[sel];
    char s[200], off_s[20];
    if (m->offset_hz) {
        int32_t k = m->offset_hz / 100000;
        lv_snprintf(off_s, sizeof off_s, "%+d.%d MHz", (int)(k / 10), (int)(k < 0 ? (-k % 10) : (k % 10)));
    } else {
        m_strcopy(off_s, "Simplex (0)", sizeof off_s);
    }
    if (m->mode == RADIO_DMR) {
        lv_snprintf(s, sizeof s,
                    "CH %d: %s  |  %lu.%04lu MHz  [%s]\n"
                    "Offset: %s  |  DMR: CC%u  TS%u  TG %u",
                    sel + 1, m->name,
                    (unsigned long)(m->hz / 1000000), (unsigned long)(m->hz % 1000000 / 100),
                    mode_tag(m->mode), off_s, m->dmr_cc, m->dmr_ts, m->dmr_tg);
    } else if (m->mode == RADIO_DV) {
        lv_snprintf(s, sizeof s,
                    "CH %d: %s  |  %lu.%04lu MHz  [D-STAR]\n"
                    "Offset: %s  |  R1:%s R2:%s UR:%s",
                    sel + 1, m->name,
                    (unsigned long)(m->hz / 1000000), (unsigned long)(m->hz % 1000000 / 100),
                    off_s, m->rptr1[0] ? m->rptr1 : "DIRECT",
                    m->rptr2[0] ? m->rptr2 : "DIRECT", m->urcall[0] ? m->urcall : "CQCQCQ");
    } else {
        lv_snprintf(s, sizeof s,
                    "CH %d: %s  |  %lu.%04lu MHz  [%s]\n"
                    "Offset: %s  |  Squ: %s  CTCSS: %u.%u Hz",
                    sel + 1, m->name,
                    (unsigned long)(m->hz / 1000000), (unsigned long)(m->hz % 1000000 / 100),
                    mode_tag(m->mode), off_s, tone_tag(m->tone_mode),
                    m->ctcss_dhz / 10, m->ctcss_dhz % 10);
    }
    lv_label_set_text(ed_info, s);
}

static void refresh(void)
{
    if (!row_box[0]) return;
    int cnt = (int)bank.count;
    if (sel >= cnt) sel = cnt > 0 ? cnt - 1 : 0;
    if (sel < top) top = sel;
    if (sel >= top + VIS_ROWS) top = sel - VIS_ROWS + 1;
    if (top < 0) top = 0;

    for (int r = 0; r < VIS_ROWS; r++) {
        int i = top + r;
        if (i < cnt) {
            char info[64], extra[24];
            const struct mem_slot *m = &bank.slots[i];
            if (m->mode == RADIO_DMR)
                lv_snprintf(extra, sizeof extra, "CC%u TS%u TG%u", m->dmr_cc, m->dmr_ts, m->dmr_tg);
            else if (m->mode == RADIO_DV)
                lv_snprintf(extra, sizeof extra, "%s", m->rptr1[0] ? m->rptr1 : "DIRECT");
            else if (m->tone_mode != TONE_OFF && m->ctcss_dhz)
                lv_snprintf(extra, sizeof extra, "%s %u.%u", tone_tag(m->tone_mode), m->ctcss_dhz / 10, m->ctcss_dhz % 10);
            else if (m->offset_hz) {
                int32_t k = m->offset_hz / 100000;
                lv_snprintf(extra, sizeof extra, "%+d.%dM", (int)(k / 10), (int)(k < 0 ? (-k % 10) : (k % 10)));
            } else
                extra[0] = 0;

            lv_label_set_text(row_name[r], m->name);
            lv_snprintf(info, sizeof info, "%lu.%04lu %s %s",
                        (unsigned long)(m->hz / 1000000), (unsigned long)(m->hz % 1000000 / 100),
                        mode_tag(m->mode), extra);
            lv_label_set_text(row_info[r], info);
            lv_obj_set_style_bg_opa(row_box[r], i == sel ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        } else {
            lv_label_set_text(row_name[r], "");
            lv_label_set_text(row_info[r], "");
            lv_obj_set_style_bg_opa(row_box[r], LV_OPA_TRANSP, 0);
        }
    }
    if (page_lbl) {
        char p[56];
        lv_snprintf(p, sizeof p, "CH %d/%d (max %d) | VFO %lu.%03lu %s",
                    cnt ? sel + 1 : 0, cnt, MEM_MAX,
                    (unsigned long)(radio.hz / 1000000), (unsigned long)(radio.hz % 1000000 / 1000),
                    mode_tag(radio.mode));
        lv_label_set_text(page_lbl, p);
    }
    refresh_edit();
}

static void tune_channel(int idx)
{
    if (idx < 0 || idx >= (int)bank.count) return;
    const struct mem_slot *m = &bank.slots[idx];
    radio_rpt_hz = m->hz;
    radio_tx_offset_hz = m->offset_hz;
    radio_tx_ctcss_dhz = (m->tone_mode != TONE_OFF) ? m->ctcss_dhz : 0;
    radio_tx_tsql = (m->tone_mode == TONE_TSQL) ? 1 : 0;
    radio_want_ctcss_apply = 1;
    radio_request(m->hz, m->mode);
    char msg[40];
    lv_snprintf(msg, sizeof msg, "Tuned: %s", m->name);
    menu_ui_note(msg);
}

static void on_row(lv_event_t *e)
{
    int i = top + (int)(intptr_t)lv_event_get_user_data(e);
    if (i >= (int)bank.count) return;
    sel = i; refresh(); tune_channel(i);
}

static void on_open_edit(lv_event_t *e)
{
    (void)e;
    if (!ed_panel || sel >= (int)bank.count) return;
    refresh_edit();
    lv_obj_remove_flag(ed_panel, LV_OBJ_FLAG_HIDDEN);
}

static void on_close_edit(lv_event_t *e)
{
    (void)e;
    if (ed_panel) lv_obj_add_flag(ed_panel, LV_OBJ_FLAG_HIDDEN);
    tune_channel(sel);
}

static void on_add_new(lv_event_t *e)
{
    (void)e;
    if (bank.count >= MEM_MAX) { menu_ui_note("128 slots full"); return; }
    int i = (int)bank.count++;
    memset(&bank.slots[i], 0, sizeof bank.slots[i]);
    lv_snprintf(bank.slots[i].name, sizeof bank.slots[i].name, "RPT %d", i + 1);
    bank.slots[i].hz = radio.hz;
    bank.slots[i].mode = (uint8_t)radio.mode;
    bank.slots[i].offset_hz = radio_tx_offset_hz;
    bank.slots[i].ctcss_dhz = (uint16_t)(radio_tx_ctcss_dhz > 0 ? radio_tx_ctcss_dhz : 0);
    bank.slots[i].tone_mode = bank.slots[i].ctcss_dhz ? (radio_tx_tsql ? TONE_TSQL : TONE_TX) : TONE_OFF;
    bank.slots[i].dmr_cc = 1; bank.slots[i].dmr_ts = 2; bank.slots[i].dmr_tg = 235;
    m_strcopy(bank.slots[i].urcall, "CQCQCQ", sizeof bank.slots[i].urcall);
    sel = i; bank_dirty = 1; refresh();
    if (ed_panel) lv_obj_remove_flag(ed_panel, LV_OBJ_FLAG_HIDDEN);
}

static void on_save_vfo(lv_event_t *e)
{
    (void)e;
    if (sel >= (int)bank.count) return;
    bank.slots[sel].hz = radio.hz;
    bank.slots[sel].mode = (uint8_t)radio.mode;
    bank_dirty = 1; refresh(); menu_ui_note("VFO saved to slot");
}

static void on_ed_mode(lv_event_t *e)
{
    (void)e;
    if (sel >= (int)bank.count) return;
    int n = (int)(sizeof mode_cycle / sizeof mode_cycle[0]), cur = 0;
    for (int i = 0; i < n; i++) if (mode_cycle[i] == bank.slots[sel].mode) { cur = i; break; }
    bank.slots[sel].mode = mode_cycle[(cur + 1) % n];
    bank_dirty = 1; refresh();
}

static void on_ed_offset(lv_event_t *e)
{
    (void)e;
    if (sel >= (int)bank.count) return;
    int n = (int)(sizeof offsets / sizeof offsets[0]), cur = 0;
    for (int i = 0; i < n; i++) if (offsets[i] == bank.slots[sel].offset_hz) { cur = i; break; }
    bank.slots[sel].offset_hz = offsets[(cur + 1) % n];
    bank_dirty = 1; refresh();
}

static void on_ed_tone(lv_event_t *e)
{
    (void)e;
    if (sel >= (int)bank.count) return;
    bank.slots[sel].tone_mode = (uint8_t)((bank.slots[sel].tone_mode + 1) % 3);
    if (bank.slots[sel].tone_mode != TONE_OFF && bank.slots[sel].ctcss_dhz == 0)
        bank.slots[sel].ctcss_dhz = 1035;
    bank_dirty = 1; refresh();
}

static void on_ed_ctcss(lv_event_t *e)
{
    (void)e;
    if (sel >= (int)bank.count) return;
    int n = (int)(sizeof ctcss_list / sizeof ctcss_list[0]), cur = 0;
    for (int i = 0; i < n; i++) if (ctcss_list[i] == bank.slots[sel].ctcss_dhz) { cur = i; break; }
    bank.slots[sel].ctcss_dhz = ctcss_list[(cur + 1) % n];
    if (bank.slots[sel].ctcss_dhz && bank.slots[sel].tone_mode == TONE_OFF)
        bank.slots[sel].tone_mode = TONE_TX;
    bank_dirty = 1; refresh();
}

static void on_ed_dig(lv_event_t *e)
{
    (void)e;
    if (sel >= (int)bank.count) return;
    struct mem_slot *m = &bank.slots[sel];
    if (m->mode == RADIO_DMR) {
        int n = (int)(sizeof dmr_tgs / sizeof dmr_tgs[0]), cur = 0;
        for (int i = 0; i < n; i++) if (dmr_tgs[i] == m->dmr_tg) { cur = i; break; }
        m->dmr_tg = dmr_tgs[(cur + 1) % n];
        m->dmr_ts = (m->dmr_ts == 1) ? 2 : 1;
    } else if (m->mode == RADIO_DV) {
        if (!strcmp(m->urcall, "CQCQCQ")) m_strcopy(m->urcall, "REF001CL", sizeof m->urcall);
        else m_strcopy(m->urcall, "CQCQCQ", sizeof m->urcall);
    } else {
        m->offset_hz += 100000;         /* fine +0.1 MHz offset tweak */
    }
    bank_dirty = 1; refresh();
}

static void on_del(lv_event_t *e)
{
    (void)e;
    if (bank.count <= 1 || sel >= (int)bank.count) return;
    for (int i = sel; i + 1 < (int)bank.count; i++) bank.slots[i] = bank.slots[i + 1];
    bank.count--;
    if (sel >= (int)bank.count) sel = (int)bank.count - 1;
    bank_dirty = 1; refresh(); menu_ui_note("Channel deleted");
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

static void on_pg_up(lv_event_t *e) { (void)e; mem_ui_dial(-25); }
static void on_pg_dn(lv_event_t *e) { (void)e; mem_ui_dial(+25); }

void mem_ui_open(lv_obj_t *parent)
{
    if (!bank_init) seed_defaults();
    page_lbl = ui_text(parent, &ui_font_semi_12, UI_AMBER, "");
    lv_obj_set_pos(page_lbl, 12, 28);

    for (int r = 0; r < VIS_ROWS; r++) {
        row_box[r] = ui_box(parent, 12, 46 + r * 40, 456, 36);
        ui_panel_style(row_box[r], 5, UI_KEY, UI_KEY_HI, UI_CYAN);
        lv_obj_add_flag(row_box[r], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(row_box[r], on_row, LV_EVENT_CLICKED, (void *)(intptr_t)r);
        row_name[r] = ui_text(row_box[r], &ui_font_bold_16, UI_FG, "");
        lv_obj_set_pos(row_name[r], 10, 8);
        row_info[r] = ui_text(row_box[r], &ui_font_semi_14, UI_CYAN, "");
        lv_obj_align(row_info[r], LV_ALIGN_RIGHT_MID, -10, 0);
    }

    mk_btn(parent,  12, 212,  74, 30, "<< -25",  on_pg_up);
    mk_btn(parent,  90, 212,  74, 30, "+25 >>",  on_pg_dn);
    mk_btn(parent, 168, 212,  96, 30, "EDIT CH", on_open_edit);
    mk_btn(parent, 268, 212,  96, 30, "ADD NEW", on_add_new);
    mk_btn(parent, 368, 212, 100, 30, "DELETE",  on_del);

    /* Full Channel Edit Overlay (Offset, Mode, TONE/TSQL, CTCSS, D-STAR/DMR) */
    ed_panel = ui_box(parent, 14, 34, 452, 206);
    ui_panel_style(ed_panel, 6, UI_BG0, UI_BG1, UI_CYAN);
    lv_obj_add_flag(ed_panel, LV_OBJ_FLAG_HIDDEN);

    ed_info = ui_text(ed_panel, &ui_font_semi_14, UI_FG, "");
    lv_obj_set_pos(ed_info, 12, 12); lv_obj_set_width(ed_info, 428);

    mk_btn(ed_panel,  12,  76, 134, 36, "MODE",         on_ed_mode);
    mk_btn(ed_panel, 158,  76, 134, 36, "OFFSET",       on_ed_offset);
    mk_btn(ed_panel, 304,  76, 134, 36, "TONE / TSQL",  on_ed_tone);
    mk_btn(ed_panel,  12, 122, 134, 36, "CTCSS Hz",     on_ed_ctcss);
    mk_btn(ed_panel, 158, 122, 134, 36, "DMR TG / D*",  on_ed_dig);
    mk_btn(ed_panel, 304, 122, 134, 36, "GRAB VFO",     on_save_vfo);
    mk_btn(ed_panel, 158, 166, 134, 32, "SAVE & TUNE",  on_close_edit);

    refresh();
}

void mem_ui_close(void)
{
    for (int r = 0; r < VIS_ROWS; r++) row_box[r] = row_name[r] = row_info[r] = NULL;
    page_lbl = ed_panel = ed_info = NULL;
}

void mem_ui_dial(int steps)
{
    if (!bank.count) return;
    sel += steps;
    if (sel < 0) sel = 0;
    if (sel >= (int)bank.count) sel = (int)bank.count - 1;
    refresh();
}

void mem_ui_select(void) { tune_channel(sel); }
