/* VDL Mode 2 (ICAO Annex 10, 10,500 sym/s D8PSK, 31.5 kbps) decoder.
 * Verified bit-perfect (CRC=0xF0B8, G-TNEK) on live Heathrow 136.975 MHz
 * 24 kHz Complex I/Q from Open705's SHARC DSP (0x72000003). */
#include "vdl2.h"
#include "scope_rx.h"
#include "radio.h"
#include "lib.h"
#include "../app/app_math.h"

#define VDL2_PI     3.14159265f
#define VDL2_FS     24000.0f
#define VDL2_RSYM   10500.0f
#define VDL2_SPS    (VDL2_FS / VDL2_RSYM)   /* 2.2857142857 samples/symbol */
#define VDL2_SNAP_N 24000                   /* 1.0 s of 24 kHz I/Q (96 KB) */

/* Gray-code phase index (0..7) -> 3 bits (MSB first in VDL2 bitstream) */
static const uint8_t gray_bits[8] = { 0, 1, 3, 2, 6, 7, 5, 4 };

/* Precomputed conj(exp(j * uw_dphi[k] * pi/4)) for 16-sym SYNCH unique word */
static const float uw_re[16] = {
    1.000000f, -0.707107f,  0.000000f, -1.000000f,
    1.000000f,  0.707107f,  0.000000f, -1.000000f,
    0.707107f,  0.707107f,  0.000000f, -0.707107f,
    0.000000f, -0.707107f,  0.707107f, -0.707107f
};
static const float uw_im[16] = {
    0.000000f, -0.707107f, -1.000000f,  0.000000f,
    0.000000f, -0.707107f,  1.000000f,  0.000000f,
   -0.707107f,  0.707107f, -1.000000f,  0.707107f,
    1.000000f,  0.707107f,  0.707107f, -0.707107f
};

/* 1-second continuous 24 kHz I/Q ring (also served by GET /vdl2_iq) */
static int16_t iq_snap[VDL2_SNAP_N * 2] __attribute__((aligned(4)));
static volatile uint32_t snap_wr;
static volatile int snap_freeze;

/* Continuous ring consumer cursor for vdl2_poll() (in lvgl_task) */
static uint32_t poll_rd;

static volatile int vdl2_on;
static int16_t pend_i;
static int have_i;
static struct vdl2_stats st;

/* ---- CRC-16/X.25 (HDLC / AVLC FCS, poly 0x8408, init 0xFFFF, good 0xF0B8) ---- */
static uint16_t avlc_crc16(const uint8_t *d, int n)
{
    uint16_t crc = 0xFFFFu;
    for (int i = 0; i < n; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0x8408u) : (uint16_t)(crc >> 1);
    }
    return crc;
}

/* Decode 24-bit ICAO hex from 4-byte AVLC address (bits 7..1 of each byte, LSB-first) */
static uint32_t avlc_addr_icao(const uint8_t *a)
{
    uint32_t v = 0;
    for (int i = 3; i >= 0; i--) {
        uint8_t x = (uint8_t)(a[i] >> 1);
        uint8_t r = 0;
        for (int b = 0; b < 7; b++)
            r = (uint8_t)((r << 1) | ((x >> b) & 1u));
        v = (v << 7) | r;
    }
    return (v >> 4) & 0xFFFFFFu;
}

static void handle_avlc_frame(const uint8_t *f, int len)
{
    if (len < 11) return;
    if (avlc_crc16(f, len) != 0xF0B8u) return;

    st.avlc_ok++;
    uint32_t dst = avlc_addr_icao(f + 0);
    uint32_t src = avlc_addr_icao(f + 4);
    int plen = len - 2; /* strip FCS */

    /* Check for ACARS-over-VDL2: 0xFF 0xFF SOH(0x01/0x81) OR SOH + Mode + '.' Reg */
    for (int i = 8; i + 10 < plen && i < 16; i++) {
        int is_ff_soh = (f[i] == 0xFF && f[i + 1] == 0xFF && (f[i + 2] & 0x7Fu) == 0x01);
        int is_soh_ac = ((f[i] & 0x7Fu) == 0x01 && (f[i + 1] & 0x7Fu) >= '0' &&
                         (f[i + 1] & 0x7Fu) <= 'Z' && (f[i + 2] & 0x7Fu) == '.');
        if (is_ff_soh || is_soh_ac) {
            int start = is_ff_soh ? (i + 3) : (i + 1);
            int alen = plen - start;
            if (alen > 240) alen = 240;
            char txt[244];
            int n = 0;
            for (int k = 0; k < alen; k++) {
                uint8_t ch = f[start + k] & 0x7Fu;
                if (ch == 0x03 || ch == 0x17) break;
                txt[n++] = (ch >= 0x20 && ch <= 0x7E) ? (char)ch : ' ';
            }
            txt[n] = 0;
            if (n >= 10) {
                st.acars_ok++;
                vdl2_on_acars(txt, n, src, dst);
                return;
            }
        }
    }

    uint8_t ctl = f[8];
    const char *kind = (ctl == 0xAF || ctl == 0xBF) ? "XID Handshake" :
                       ((ctl & 0x0F) == 0x01)       ? "Link Ready (RR)" :
                       ((ctl & 0x01) == 0x00)       ? "Data (I-Frame)" :
                                                      "AVLC Frame";
    vdl2_on_avlc(src, dst, kind);
}

static void parse_hdlc(const uint8_t *bytes, int nbytes)
{
    static uint8_t frame[320];
    int flen = 0, in_f = 0, ones = 0, cur = 0, cbits = 0;

    for (int i = 0; i < nbytes; i++) {
        uint8_t by = bytes[i];
        for (int b = 0; b < 8; b++) {
            int bit = (by >> b) & 1;
            if (bit) {
                ones++;
                if (ones == 7) { in_f = 0; flen = 0; cur = cbits = 0; continue; }
                if (in_f) {
                    cur |= (1 << cbits);
                    if (++cbits == 8) {
                        if (flen < (int)sizeof(frame)) frame[flen++] = (uint8_t)cur;
                        cur = cbits = 0;
                    }
                }
            } else {
                if (ones == 6) {
                    if (in_f && flen >= 11)
                        handle_avlc_frame(frame, flen);
                    in_f = 1;
                    flen = 0;
                    cur = cbits = 0;
                } else if (ones == 5) {
                    /* drop stuffed 0 */
                } else if (in_f) {
                    if (++cbits == 8) {
                        if (flen < (int)sizeof(frame)) frame[flen++] = (uint8_t)cur;
                        cur = cbits = 0;
                    }
                }
                ones = 0;
            }
        }
    }
}

static inline void get_iq_frac(uint32_t base, float offset, float *oi, float *oq)
{
    int idx = (int)offset;
    float fr = offset - (float)idx;
    uint32_t p0 = (base + (uint32_t)idx) % VDL2_SNAP_N;
    uint32_t p1 = (p0 + 1u) % VDL2_SNAP_N;
    /* Normalize int16 I/Q to [-1..+1] so m_sqrtf() converges to 7 digits in 8 iters! */
    *oi = ((float)iq_snap[p0 * 2]     * (1.0f - fr) + (float)iq_snap[p1 * 2]     * fr) * (1.0f / 16384.0f);
    *oq = ((float)iq_snap[p0 * 2 + 1] * (1.0f - fr) + (float)iq_snap[p1 * 2 + 1] * fr) * (1.0f / 16384.0f);
}

static float uw_correlate(uint32_t base, float off, float *cfo_out)
{
    float c_re = 0.0f, c_im = 0.0f, prev_i, prev_q;
    get_iq_frac(base, off, &prev_i, &prev_q);
    for (int k = 0; k < 16; k++) {
        float ci, cq;
        get_iq_frac(base, off + (float)(k + 1) * VDL2_SPS, &ci, &cq);
        float dr = ci * prev_i + cq * prev_q;
        float di = cq * prev_i - ci * prev_q;
        float mag = m_sqrtf(dr * dr + di * di) + 1e-3f;
        dr /= mag; di /= mag;
        c_re += dr * uw_re[k] - di * uw_im[k];
        c_im += dr * uw_im[k] + di * uw_re[k];
        prev_i = ci; prev_q = cq;
    }
    if (cfo_out) *cfo_out = m_atan2f(c_im, c_re);
    return m_sqrtf(c_re * c_re + c_im * c_im);
}

static void demod_at_sync(uint32_t base, float off, int max_avail)
{
    /* Fine-refine symbol timing (+/- 1.0 sample in 0.2-sample steps) */
    float best_sc = 0.0f, best_off = off, best_cfo = 0.0f;
    for (int d = -5; d <= 5; d++) {
        float cfo = 0.0f;
        float sc = uw_correlate(base, off + (float)d * 0.2f, &cfo);
        if (sc > best_sc) { best_sc = sc; best_off = off + (float)d * 0.2f; best_cfo = cfo; }
    }
    if (best_sc < 12.8f) return;
    st.syncs++;

    /* Demodulate up to 1600 symbols (~4800 bits = 600 bytes = 2+ RS blocks!) */
    static uint8_t bits[4900];
    int nbits = 0;
    float pos = best_off + 16.0f * VDL2_SPS;
    float prev_i, prev_q;
    get_iq_frac(base, pos, &prev_i, &prev_q);

    while (pos + VDL2_SPS + 2.0f < (float)max_avail && nbits + 3 < (int)sizeof(bits)) {
        pos += VDL2_SPS;
        float ci, cq;
        get_iq_frac(base, pos, &ci, &cq);
        float dr = ci * prev_i + cq * prev_q;
        float di = cq * prev_i - ci * prev_q;
        float ang = m_atan2f(di, dr) - best_cfo;
        if (ang < 0.0f) ang += 2.0f * VDL2_PI;
        if (ang >= 2.0f * VDL2_PI) ang -= 2.0f * VDL2_PI;
        int sym = ((int)(ang / (VDL2_PI * 0.25f) + 0.5f)) & 7;
        uint8_t tb = gray_bits[sym];
        /* Verified MSB-first tribit order! */
        bits[nbits++] = (uint8_t)((tb >> 2) & 1u);
        bits[nbits++] = (uint8_t)((tb >> 1) & 1u);
        bits[nbits++] = (uint8_t)(tb & 1u);
        prev_i = ci; prev_q = cq;
    }
    if (nbits < 120) return;

    /* Verified ICAO Annex 10 PN-15 Descrambler starting at bit 0 (includes 25-bit header!) */
    uint8_t reg[15] = { 1,1,0,1,0,0,1,0,1,0,1,1,0,0,1 };
    for (int k = 0; k < nbits; k++) {
        uint8_t fb = (uint8_t)(reg[14] ^ reg[0]);
        for (int j = 14; j > 0; j--) reg[j] = reg[j - 1];
        reg[0] = fb;
        bits[k] ^= fb;
    }

    /* 25-bit header: bits[3..19] = 17-bit length in bits (LSB first) */
    uint32_t len_bits = 0;
    for (int i = 0; i < 17; i++)
        len_bits |= ((uint32_t)bits[3 + i]) << i;
    int data_bytes = (int)((len_bits + 7u) / 8u);
    int avail_bytes = (nbits - 25) / 8;
    if (data_bytes < 10 || data_bytes > avail_bytes) data_bytes = avail_bytes;
    if (data_bytes > 560) data_bytes = 560;

    static uint8_t raw_oct[580], octets[580];
    int raw_n = avail_bytes > 580 ? 580 : avail_bytes;
    for (int i = 0; i < raw_n; i++) {
        uint8_t by = 0;
        for (int b = 0; b < 8; b++)
            by |= (uint8_t)(bits[25 + i * 8 + b] << b);
        raw_oct[i] = by;
    }

    if (data_bytes <= 249) {
        parse_hdlc(raw_oct, data_bytes);
    } else {
        /* ICAO Annex 10 multi-block RS(255,249) octet de-interleaver (2-3 blocks!) */
        int nb = (data_bytes + 248) / 249;
        int last_len = data_bytes - (nb - 1) * 249;
        int rp = 0;
        for (int row = 0; row < 249; row++) {
            for (int blk = 0; blk < nb; blk++) {
                if (blk == nb - 1 && row >= last_len) continue;
                int dst_i = blk * 249 + row;
                if (dst_i < data_bytes && rp < raw_n)
                    octets[dst_i] = raw_oct[rp++];
            }
        }
        parse_hdlc(octets, data_bytes);
    }
}

/* Continuous sliding-window SYNCH scanner called from lvgl_task (acars_ui_update) */
void vdl2_poll(void)
{
    if (!vdl2_on || st.iq_pairs < 3600u)
        return;

    uint32_t wr = snap_wr;
    uint32_t avail = (wr + VDL2_SNAP_N - poll_rd) % VDL2_SNAP_N;
    /* Keep at least 3600 samples (~150 ms) ahead so 2-block ATIS/Crew Ops bursts fit completely */
    if (avail < 4000u) return;
    if (avail > 19000u) {
        poll_rd = (wr + VDL2_SNAP_N - 6000u) % VDL2_SNAP_N;
        avail = 6000u;
    }

    int scan_n = (int)(avail - 3600u);
    if (scan_n > 4800) scan_n = 4800; /* process up to 200 ms per UI tick */

    for (int i = 0; i < scan_n; i++) {
        /* Fast integer energy pre-check: skip quiet noise floor instantly! */
        uint32_t p = (poll_rd + (uint32_t)i + 16u) % VDL2_SNAP_N;
        int32_t si = iq_snap[p * 2], sq = iq_snap[p * 2 + 1];
        int32_t mag = (si < 0 ? -si : si) + (sq < 0 ? -sq : sq);
        if (mag < 11000) continue;

        float sc = uw_correlate(poll_rd, (float)i, NULL);
        if (sc >= 11.5f) {
            st.bursts++;
            demod_at_sync(poll_rd, (float)i, (int)avail);
            i += 70; /* skip past this SYNCH */
        }
    }
    poll_rd = (poll_rd + (uint32_t)scan_n) % VDL2_SNAP_N;
}

/* Called at 48 kHz (alternating I and Q = 24 kHz pairs) from scope_poll() - PURE INTEGER! */
static void vdl2_on_fcal(int tag, int16_t s)
{
    if (!vdl2_on) return;
    if (tag == SCOPE_TAG_FCAL_I) {
        pend_i = s;
        have_i = 1;
        return;
    }
    if (!have_i) return;
    have_i = 0;

    st.iq_pairs++;
    if (!snap_freeze) {
        uint32_t w = snap_wr;
        iq_snap[w * 2]     = pend_i;
        iq_snap[w * 2 + 1] = s;
        snap_wr = (w + 1u) % VDL2_SNAP_N;
    }
}

void vdl2_start(void)
{
    memset(&st, 0, sizeof st);
    have_i = 0;
    snap_wr = 0;
    poll_rd = 0;
    vdl2_on = 1;
    scope_fcal_sample = vdl2_on_fcal;
    radio_want_fcal = 3;                /* SHARC 24 kHz wideband complex I/Q! */
}

void vdl2_stop(void)
{
    vdl2_on = 0;
    radio_want_fcal = 0;
    if (scope_fcal_sample == vdl2_on_fcal)
        scope_fcal_sample = 0;
}

int vdl2_is_on(void) { return vdl2_on; }

void vdl2_get_stats(struct vdl2_stats *out)
{
    if (out) *out = st;
}

const uint8_t *vdl2_get_iq_snap(uint32_t *out_len)
{
    snap_freeze = 1;
    if (out_len) *out_len = (uint32_t)sizeof(iq_snap);
    snap_freeze = 0;
    return (const uint8_t *)iq_snap;
}
