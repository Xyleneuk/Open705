/* Programmable Memory Bank (MENU -> MEMORY) persisted in \IC-705\MEMS.BIN */
#ifndef MEM_UI_H
#define MEM_UI_H

#include "lvgl.h"

void mem_file_load(void);               /* called from card_ready() on remote_task */
void mem_file_poll(void);               /* called from card_poll() on remote_task */

void mem_ui_open(lv_obj_t *parent);
void mem_ui_close(void);
void mem_ui_dial(int steps);
void mem_ui_select(void);

#endif
