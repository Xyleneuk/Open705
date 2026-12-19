/* POCSAG (DAPNET) and HF WEFAX (120 LPM) decoders + LVGL UI pages for Open705 */
#ifndef POCSAG_WEFAX_H
#define POCSAG_WEFAX_H

#include "lvgl.h"

/* Audio hook called at 16 kHz from scope_rx.c's scope_audio_sample. */
void pocsag_wefax_audio(int16_t s);

/* Open/close/update the POCSAG pager page (parent = menu_ui root). */
void pocsag_ui_open(lv_obj_t *parent);
void pocsag_ui_close(void);
void pocsag_ui_update(void);

/* Open/close/update the HF WEFAX chart page (parent = menu_ui root). */
void wefax_ui_open(lv_obj_t *parent);
void wefax_ui_close(void);
void wefax_ui_update(void);

/* Open/close/update the SD Card File Manager (SET -> SD Card). */
void sd_ui_open(lv_obj_t *parent);
void sd_ui_close(void);
void sd_ui_update(void);

/* SD save poll (remote_task) and live full-chart BMP for /wefax.bmp */
void wefax_file_poll(void);
const uint8_t *wefax_get_bmp(uint32_t *out_len);
int pocsag_web_append_json(char *out, int pos, int max);

#endif
