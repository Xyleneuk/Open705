/* Real FT8 / FT4 multi-signal LDPC-174 RX & TX engine powered by kgoba/ft8_lib
 * Runs on a dedicated low-priority FreeRTOS task with NEON hardware FPU. */
#ifndef FT8_ENGINE_H
#define FT8_ENGINE_H

#include <stdint.h>

typedef void (*ft8_rx_cb_t)(const char *call, const char *msg, int snr_db, int freq_hz, int is_cq);

void ft8_engine_start(ft8_rx_cb_t cb);
void ft8_engine_set_active(int active, int is_ft4);
void ft8_engine_sample(int16_t s);
void ft8_engine_trigger_decode(void);

/* Authentic WSJT-X-compatible 174-bit LDPC encoder:
 * Returns number of tones (79 for FT8, 105 for FT4) or 0 on error. */
int ft8_engine_encode(int is_ft4, const char *text, uint8_t *tones_out);

#endif
