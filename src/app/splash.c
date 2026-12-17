/* Community Fork boot splash crediting VA3BPF's Open705 */
#include "splash.h"
#include "theme.h"
#include "radio_ui.h"

#define SPLASH_TICKS 36                 /* ~3.6 s at 100 ms per tick */

static lv_obj_t *splash_scr;
static lv_obj_t *scan_bar;
static lv_obj_t *led_dot;
static int splash_ticks;
static int splash_on;
static unsigned step;

static lv_obj_t *box(lv_obj_t *parent, int x, int y, int w, int h, int r, uint32_t rgb, lv_opa_t opa)
{
    lv_obj_t *o = ui_box(parent, x, y, w, h);
    lv_obj_set_style_bg_color(o, ui_c(rgb), 0);
    lv_obj_set_style_bg_opa(o, opa, 0);
    lv_obj_set_style_radius(o, r, 0);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
    return o;
}

static void on_tap(lv_event_t *e) { (void)e; splash_dismiss(); }

void splash_show(void)
{
    if (splash_scr)
        return;
    splash_scr = lv_obj_create(0);
    lv_obj_remove_style_all(splash_scr);
    lv_obj_set_size(splash_scr, 480, 272);
    lv_obj_set_style_bg_color(splash_scr, ui_c(0x040B16), 0);
    lv_obj_set_style_bg_grad_color(splash_scr, ui_c(0x0D1F36), 0);
    lv_obj_set_style_bg_grad_dir(splash_scr, LV_GRAD_DIR_VER, 0);
    lv_obj_set_style_bg_opa(splash_scr, LV_OPA_COVER, 0);
    lv_obj_add_flag(splash_scr, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(splash_scr, on_tap, LV_EVENT_PRESSED, 0);

    /* Top accent line */
    box(splash_scr, 0, 0, 480, 3, 0, 0x40CEEC, LV_OPA_COVER);

    /* Left card: Digital + Radar */
    lv_obj_t *c1 = ui_box(splash_scr, 28, 122, 196, 98);
    ui_panel_style(c1, 6, 0x0A1524, 0x12243B, 0x2A4B6C);
    lv_obj_remove_flag(c1, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t *w1 = ui_text(c1, &ui_font_bold_16, 0x40CEEC, "DIGITAL + RADAR");
    lv_obj_set_pos(w1, 10, 8);
    lv_obj_t *w2 = ui_text(c1, &ui_font_semi_12, 0x8CA6C0, "ACARS | APRS | FT8/4 | JS8");
    lv_obj_set_pos(w2, 10, 28);
    /* Mini scrolling chart bars */
    for (int i = 0; i < 8; i++)
        box(c1, 12, 50 + i * 5, 172 - ((i * 23) % 58), 3, 1, (i & 1) ? 0x356488 : 0x6BA4C8, LV_OPA_80);
    scan_bar = box(c1, 12, 50, 172, 2, 0, 0xFFB840, LV_OPA_COVER);

    /* Right card: Image + Pager */
    lv_obj_t *c2 = ui_box(splash_scr, 256, 122, 196, 98);
    ui_panel_style(c2, 6, 0x0A1524, 0x12243B, 0x2A4B6C);
    lv_obj_remove_flag(c2, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t *p1 = ui_text(c2, &ui_font_bold_16, 0x60DC8C, "IMAGE + PAGER");
    lv_obj_set_pos(p1, 10, 8);
    led_dot = box(c2, 174, 12, 8, 8, LV_RADIUS_CIRCLE, 0x60DC8C, LV_OPA_COVER);
    lv_obj_t *p2 = ui_text(c2, &ui_font_semi_12, 0x8CA6C0, "WEFAX | SSTV | SSDV | CW");
    lv_obj_set_pos(p2, 10, 28);
    /* Mini LCD window */
    lv_obj_t *lcd = box(c2, 12, 48, 172, 40, 4, 0x0C2618, LV_OPA_COVER);
    lv_obj_t *pt1 = ui_text(lcd, &ui_font_semi_12, 0x60DC8C, "Chertsey Radio Club");
    lv_obj_set_pos(pt1, 8, 5);
    lv_obj_t *pt2 = ui_text(lcd, &ui_font_semi_12, 0xECF0F5, "SET > My Station to ID");
    lv_obj_set_pos(pt2, 8, 21);

    /* Main header */
    lv_obj_t *t1 = ui_text(splash_scr, &ui_font_bold_28, 0xECF0F5, "Open705 - Community");
    lv_obj_align(t1, LV_ALIGN_TOP_MID, 0, 20);

    lv_obj_t *t2 = ui_text(splash_scr, &ui_font_bold_16, 0xFFB840, "Built on VA3BPF's Open705 v0.4.0");
    lv_obj_align(t2, LV_ALIGN_TOP_MID, 0, 60);

    lv_obj_t *t3 = ui_text(splash_scr, &ui_font_semi_14, 0x40CEEC, "Chertsey Radio Club Community Fork  |  IC-705");
    lv_obj_align(t3, LV_ALIGN_TOP_MID, 0, 88);

    lv_obj_t *t4 = ui_text(splash_scr, &ui_font_semi_12, 0x8CA6C0, "Experimental community build - NO WARRANTY OR LIABILITY");
    lv_obj_align(t4, LV_ALIGN_BOTTOM_MID, 0, -24);

    lv_obj_t *t5 = ui_text(splash_scr, &ui_font_semi_12, 0x6C849C, "MENU (Pg 1/2) -> MEMORY / Modes  |  Tap to skip");
    lv_obj_align(t5, LV_ALIGN_BOTTOM_MID, 0, -8);

    splash_ticks = SPLASH_TICKS;
    splash_on = 1;
    lv_screen_load(splash_scr);
}

int splash_active(void) { return splash_on; }

void splash_dismiss(void)
{
    if (!splash_on)
        return;
    splash_on = 0;
    radio_ui_show();
}

void splash_tick(void)
{
    if (!splash_on)
        return;
    step++;
    if (scan_bar)
        lv_obj_set_y(scan_bar, 50 + (int)((step * 3) % 38));
    if (led_dot)
        lv_obj_set_style_bg_opa(led_dot, (step & 4) ? LV_OPA_COVER : LV_OPA_30, 0);
    if (--splash_ticks <= 0)
        splash_dismiss();
}
