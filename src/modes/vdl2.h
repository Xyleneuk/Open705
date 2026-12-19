/* VDL Mode 2 (136.975 MHz, 10,500 sym/s D8PSK) decoder for Open705.
 * Fed by SHARC DSP 24 kHz complex I/Q stream (radio_want_fcal = 3). */
#ifndef VDL2_H
#define VDL2_H

#include <stdint.h>

void vdl2_start(void);
void vdl2_stop(void);
void vdl2_poll(void);
int  vdl2_is_on(void);

/* Live telemetry counters for UI / /dig_rx */
struct vdl2_stats {
    uint32_t iq_pairs;
    uint32_t bursts;
    uint32_t syncs;
    uint32_t avlc_ok;
    uint32_t acars_ok;
};
void vdl2_get_stats(struct vdl2_stats *out);

/* Raw 24 kHz I/Q snapshot (for /vdl2_iq offline DSP verification) */
const uint8_t *vdl2_get_iq_snap(uint32_t *out_len);

/* Callback implemented in dig_modes.c to feed decoded VDL2/ACARS frames into ACARS UI */
extern void vdl2_on_acars(const char *txt, int len, uint32_t src_icao, uint32_t dst_icao);
extern void vdl2_on_avlc(uint32_t src_icao, uint32_t dst_icao, const char *summary);

#endif
