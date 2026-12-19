/* Real FT8 / FT4 multi-signal LDPC-174 RX & TX engine powered by kgoba/ft8_lib.
 * Uses a static 224 KB arena (never touches FreeRTOS heap) and runs FFT + LDPC
 * decoding on a low-priority FreeRTOS task so GUI and radio_poll never stutter. */
#define LOG_TAG "ft8"
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "log.h"
#include "vmath.h"
#include "ft8_engine.h"
#include "ft8/constants.h"
#include "ft8/encode.h"
#include "ft8/decode.h"
#include "ft8/message.h"
#include "common/monitor.h"

/* ---- Freestanding shims for ft8_lib + kiss_fft (no libc/libm) ---- */
static uint8_t ft8_arena[224 * 1024] __attribute__((aligned(16)));
static size_t ft8_arena_top;

void *malloc(size_t sz)
{
    sz = (sz + 15u) & ~15u;
    if (ft8_arena_top + sz > sizeof ft8_arena)
        return NULL;
    void *p = ft8_arena + ft8_arena_top;
    ft8_arena_top += sz;
    return p;
}

void *calloc(size_t n, size_t sz)
{
    size_t tot = n * sz;
    void *p = malloc(tot);
    if (p) memset(p, 0, tot);
    return p;
}

void free(void *p) { (void)p; }

int printf(const char *fmt, ...) { (void)fmt; return 0; }
int fprintf(FILE *f, const char *fmt, ...) { (void)f; (void)fmt; return 0; }
static struct _reent dummy_impure;
struct _reent *_impure_ptr = &dummy_impure;
void exit(int code) { (void)code; for (;;) vTaskDelay(pdMS_TO_TICKS(1000)); }

int atoi(const char *s)
{
    int v = 0, neg = 0;
    while (*s == ' ') s++;
    if (*s == '-') { neg = 1; s++; }
    else if (*s == '+') s++;
    while (*s >= '0' && *s <= '9') { v = v * 10 + (*s - '0'); s++; }
    return neg ? -v : v;
}

char *strcat(char *dst, const char *src)
{
    char *p = dst;
    while (*p) p++;
    while ((*p++ = *src++)) {}
    return dst;
}

char *stpcpy(char *dst, const char *src)
{
    while ((*dst = *src)) { dst++; src++; }
    return dst;
}

char *strncpy(char *dst, const char *src, size_t n)
{
    size_t i = 0;
    for (; i < n && src[i]; i++) dst[i] = src[i];
    for (; i < n; i++) dst[i] = 0;
    return dst;
}

float sinf(float x)   { return vm_sin(x); }
float cosf(float x)   { return vm_cos(x); }
float sqrtf(float x)  { return vm_sqrt(x); }
float fabsf(float x)  { return x < 0.0f ? -x : x; }
float log10f(float x) { return vm_log2(x) * 0.3010299957f; }
double sin(double x)  { return (double)vm_sin((float)x); }
double cos(double x)  { return (double)vm_cos((float)x); }
double sqrt(double x) { return (double)vm_sqrt((float)x); }
double floor(double x){ return (double)vm_floor((float)x); }

/* ---- Audio ring buffer (16 kHz -> ft8_task) ---- */
#define AUD_RING_N 8192                 /* power of 2 (~0.5 s buffer) */
static int16_t aud_ring[AUD_RING_N];
static volatile uint32_t aud_wr, aud_rd;

static volatile int eng_active, eng_want_ft4, eng_cur_ft4 = -1;
static volatile int eng_decode_req;
static ft8_rx_cb_t rx_cb;
static monitor_t mon;
static int mon_ready;
static float blk_buf[2560];
static ftx_candidate_t cand_heap[24];
static uint16_t seen_hashes[24];

static void init_monitor(int is_ft4)
{
    ft8_arena_top = 0;
    monitor_config_t cfg;
    cfg.f_min = 200.0f;
    cfg.f_max = 2800.0f;
    cfg.sample_rate = 16000;
    cfg.time_osr = 2;
    cfg.freq_osr = 1;
    cfg.protocol = is_ft4 ? FTX_PROTOCOL_FT4 : FTX_PROTOCOL_FT8;
    monitor_init(&mon, &cfg);
    eng_cur_ft4 = is_ft4;
    mon_ready = 1;
}

static void extract_call_and_cq(const char *msg, char *call_out, int *is_cq)
{
    *is_cq = (!memcmp(msg, "CQ ", 3)) ? 1 : 0;
    const char *p = msg;
    if (*is_cq) {
        p += 3;
        while (*p == ' ') p++;
        /* Skip optional directed CQ token (e.g. CQ DX G4ABC) */
        const char *sp = p;
        while (*sp && *sp != ' ') sp++;
        if (sp - p <= 4 && *sp == ' ') {
            const char *next = sp + 1;
            while (*next == ' ') next++;
            /* If first token has no digit (e.g. DX, EU, POTA), callsign is second token */
            int has_dig = 0;
            for (const char *q = p; q < sp; q++)
                if (*q >= '0' && *q <= '9') has_dig = 1;
            if (!has_dig) p = next;
        }
    } else {
        /* Standard msg: "DXCALL MYCALL RPT" -> sender is second token */
        while (*p && *p != ' ') p++;
        while (*p == ' ') p++;
    }
    int i = 0;
    while (p[i] && p[i] != ' ' && i < 11) {
        call_out[i] = p[i];
        i++;
    }
    call_out[i] = 0;
    if (!call_out[0]) memcpy(call_out, "FT8", 4);
}

static void run_decode_pass(void)
{
    if (!mon_ready || mon.wf.num_blocks < 40) {
        LOGI("skip blocks=%d ready=%d mag=%d arena=%u", mon.wf.num_blocks, mon_ready, mon.wf.mag != NULL, (unsigned)ft8_arena_top);
        return;
    }
    int n_cand = ftx_find_candidates(&mon.wf, 20, cand_heap, 10);
    int n_seen = 0, n_ldpc = 0;
    for (int i = 0; i < n_cand; i++) {
        ftx_message_t msg;
        ftx_decode_status_t st;
        if (!ftx_decode_candidate(&mon.wf, &cand_heap[i], 20, &msg, &st))
            continue;
        n_ldpc++;
        int dup = 0;
        for (int k = 0; k < n_seen; k++)
            if (seen_hashes[k] == msg.hash) { dup = 1; break; }
        if (dup) continue;
        if (n_seen < 24) seen_hashes[n_seen++] = msg.hash;

        char text[FTX_MAX_MESSAGE_LENGTH + 4];
        ftx_message_offsets_t ofs;
        memset(text, 0, sizeof text);
        memset(&ofs, 0, sizeof ofs);
        if (ftx_message_decode(&msg, NULL, text, &ofs) != FTX_MESSAGE_RC_OK)
            continue;
        char call[12];
        int is_cq = 0;
        extract_call_and_cq(text, call, &is_cq);
        int snr = (int)(cand_heap[i].score / 2) - 24;
        if (snr < -24) snr = -24;
        if (snr > +15) snr = +15;
        int hz = (int)(((float)(mon.min_bin + cand_heap[i].freq_offset) +
                        (float)cand_heap[i].freq_sub / (float)mon.wf.freq_osr) / mon.symbol_period);
        if (rx_cb)
            rx_cb(call, text, snr, hz, is_cq);
    }
    LOGI("pass blocks=%d max=%d cand=%d top=%d ldpc=%d dec=%d",
         mon.wf.num_blocks, (int)mon.max_mag, n_cand, n_cand ? cand_heap[0].score : 0, n_ldpc, n_seen);
    monitor_reset(&mon);
}

static void ft8_task(void *arg)
{
    (void)arg;
    portTASK_USES_FLOATING_POINT();
    for (;;) {
        if (!eng_active) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (!mon_ready || eng_cur_ft4 != eng_want_ft4) {
            init_monitor(eng_want_ft4);
            aud_rd = aud_wr;
        }
        uint32_t avail = aud_wr - aud_rd;
        if ((int)avail >= mon.block_size) {
            int n = mon.block_size;
            if (n > 2560) n = 2560;
            for (int i = 0; i < n; i++) {
                blk_buf[i] = (float)aud_ring[aud_rd & (AUD_RING_N - 1)] * (1.0f / 32768.0f);
                aud_rd++;
            }
            monitor_process(&mon, blk_buf);
            if (mon.wf.num_blocks >= mon.wf.max_blocks - 1)
                eng_decode_req = 1;
        } else {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (eng_decode_req) {
            eng_decode_req = 0;
            run_decode_pass();
        }
    }
}

void ft8_engine_start(ft8_rx_cb_t cb)
{
    rx_cb = cb;
    xTaskCreate(ft8_task, "ft8", 4096, 0, 1, 0);
}

void ft8_engine_set_active(int active, int is_ft4)
{
    eng_want_ft4 = is_ft4 ? 1 : 0;
    eng_active = active ? 1 : 0;
}

void ft8_engine_sample(int16_t s)
{
    if (!eng_active) return;
    aud_ring[aud_wr & (AUD_RING_N - 1)] = s;
    aud_wr++;
}

void ft8_engine_trigger_decode(void)
{
    if (eng_active && mon_ready)
        eng_decode_req = 1;
}

int ft8_engine_encode(int is_ft4, const char *text, uint8_t *tones_out)
{
    ftx_message_t msg;
    memset(&msg, 0, sizeof msg);
    if (ftx_message_encode(&msg, NULL, text) != FTX_MESSAGE_RC_OK)
        return 0;
    if (is_ft4) {
        ft4_encode(msg.payload, tones_out);
        return FT4_NN;
    }
    ft8_encode(msg.payload, tones_out);
    return FT8_NN;
}
