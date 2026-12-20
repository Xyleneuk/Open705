/* Phase 3 Image & Weak-Signal Modes (Docked Pro UI, 480x166 under big VFO):
 * - SSTV: Side-by-side RX Canvas + TX Test Card Preview + 6 Modes
 * - D-STAR Picture / SSDV Slow-Data Sender
 * - FT8 / FT4 / JS8Call: Slot A/B, Country Flag RX Rows, Tap-to-QSO, ADIF Auto-Log */
#ifndef IMG_WS_MODES_H
#define IMG_WS_MODES_H

#include <stdint.h>
#include "lvgl.h"

void img_ws_init(void);
void img_ws_audio(int16_t s);

/* SD card hooks (called on remote_task in main.c) */
void pic_file_load(void);
void qso_log_poll(void);

/* SSTV RX + TX Preview */
void sstv_ui_open(lv_obj_t *parent);
void sstv_ui_close(void);
void sstv_ui_update(void);

/* D-STAR Picture / SSDV Sender */
void pic_ui_open(lv_obj_t *parent);
void pic_ui_close(void);
void pic_ui_update(void);
int  dstar_pic_slow_data(uint8_t out[3], uint32_t frame);

/* FT8 / FT4 / JS8Call Pro UI */
void ft8_ui_open(lv_obj_t *parent);
void ft8_ui_close(void);
void ft8_ui_update(void);

/* NBTV (Narrowband 32-line Colour TV: SSB + Wide FM) */
void nbtv_ui_open(lv_obj_t *parent);
void nbtv_ui_close(void);
void nbtv_ui_update(void);

#endif
