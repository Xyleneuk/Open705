/* Phase 2 Digital Modes for Open705:
 * - VHF ACARS (2400 bd AM-MSK) + Live GPS-Centered Radar
 * - APRS (1200 bd VHF FM / 300 bd HF USB) RX + Live GPS TX Beacon
 * - CW Decoder (adaptive WPM) + NAVTEX / GMDSS DSC (100 bd SITOR-B) */
#ifndef DIG_MODES_H
#define DIG_MODES_H

#include <stdint.h>
#include "lvgl.h"

/* 16 kHz audio sample hook (called from audio_dispatch in main.c) */
void dig_modes_audio(int16_t s);

/* ACARS + Live GPS Radar */
void acars_ui_open(lv_obj_t *parent);
void acars_ui_close(void);
void acars_ui_update(void);

/* APRS 1200/300 RX + GPS TX Beacon */
void aprs_ui_open(lv_obj_t *parent);
void aprs_ui_close(void);
void aprs_ui_update(void);

/* CW + NAVTEX / GMDSS DSC */
void cwnav_ui_open(lv_obj_t *parent);
void cwnav_ui_close(void);
void cwnav_ui_update(void);

#endif
