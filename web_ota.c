/*
 * WEB.APP (WEBOTA) - Real HTTP OTA App Pull Updater for ICAP ABI v3
 * Works on stock Icom IC-705 (E/J 1.40/1.41) & IC-9700 (E 1.50) via SQ6EMM ICAP.
 *
 * Place an optional WEBOTA.CFG in the Apps folder:
 *   host=192.168.1.100
 *   port=8080
 *   path=/apps/
 *   files=RTTW.APP,NAVT.APP,POCS.APP,CWDC.APP,PSK3.APP,WFAX.APP,WEB.APP
 *
 * Downloads each listed .APP over HTTP/1.0, strips headers, and writes it
 * straight into the radio's Apps folder (restart the app/radio to use).
 *
 * Credits: Dawid SQ6EMM (ICAP SDK), VA3BPF (Open705), Chertsey Radio Club.
 * SPDX-License-Identifier: MIT
 */
#include "icap.h"

void *memset(void *d, int c, size_t n) { unsigned char *p = d; while (n--) *p++ = (unsigned char)c; return d; }

static int slen(const char *s) { int n = 0; while (s[n]) n++; return n; }

static void scopy(char *dst, const char *src, int max)
{
    int i = 0;
    while (i < max - 1 && src[i]) { dst[i] = src[i]; i++; }
    dst[i] = 0;
}

static void sappend(char *dst, const char *src, int max)
{
    int i = slen(dst), j = 0;
    while (i < max - 1 && src[j]) dst[i++] = src[j++];
    dst[i] = 0;
}

static int starts_with(const char *s, const char *pfx)
{
    while (*pfx) { if (*s++ != *pfx++) return 0; }
    return 1;
}

static int parse_u32(const char *s)
{
    int v = 0;
    while (*s >= '0' && *s <= '9') { v = v * 10 + (*s - '0'); s++; }
    return v;
}

static void fmt_u32(char *dst, int *p, int max, uint32_t v)
{
    char tmp[12]; int n = 0;
    if (!v) tmp[n++] = '0';
    while (v && n < 11) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n > 0 && *p < max - 1) dst[(*p)++] = tmp[--n];
    dst[*p] = 0;
}

/* Returns byte offset after \r\n\r\n, or -1 if not found yet. */
static int find_hdr_end(const uint8_t *buf, int len)
{
    for (int i = 0; i + 3 < len; i++) {
        if (buf[i] == '\r' && buf[i + 1] == '\n' && buf[i + 2] == '\r' && buf[i + 3] == '\n')
            return i + 4;
    }
    return -1;
}

static int check_http_200(const uint8_t *buf, int len)
{
    for (int i = 0; i + 3 < len && i < 32; i++) {
        if (buf[i] == ' ' && buf[i + 1] == '2' && buf[i + 2] == '0' && buf[i + 3] == '0')
            return 1;
    }
    return 0;
}

static int ota_fetch_one(const char *host, uint32_t port, const char *path, const char *fname)
{
    int h = icap_net_open(host, port, 0, 6000);
    if (h < 0) return h;

    char req[256];
    req[0] = 0;
    sappend(req, "GET ", sizeof req);
    sappend(req, path, sizeof req);
    sappend(req, fname, sizeof req);
    sappend(req, " HTTP/1.0\r\nHost: ", sizeof req);
    sappend(req, host, sizeof req);
    sappend(req, "\r\nConnection: close\r\n\r\n", sizeof req);

    if (icap_net_send(h, req, (uint32_t)slen(req), 4000) < 0) {
        icap_net_close(h);
        return ICAP_E_CONN;
    }

    uint8_t buf[1024];
    int hdr_done = 0, total = 0, fd = -1, hdr_len = 0;
    uint8_t hdr_buf[512];

    for (;;) {
        if (icap_should_stop()) break;
        int nr = icap_net_recv(h, buf, sizeof buf, 5000);
        if (nr <= 0) break;
        if (!hdr_done) {
            int copy = nr;
            if (hdr_len + copy > (int)sizeof hdr_buf) copy = (int)sizeof hdr_buf - hdr_len;
            for (int i = 0; i < copy; i++) hdr_buf[hdr_len + i] = buf[i];
            hdr_len += copy;
            int off = find_hdr_end(hdr_buf, hdr_len);
            if (off >= 0) {
                if (!check_http_200(hdr_buf, off)) {
                    icap_net_close(h);
                    return -100; /* HTTP not 200 */
                }
                fd = icap_open(fname, ICAP_O_WRITE);
                if (fd < 0) { icap_net_close(h); return fd; }
                hdr_done = 1;
                if (hdr_len > off) {
                    icap_write(fd, hdr_buf + off, (uint32_t)(hdr_len - off));
                    total += (hdr_len - off);
                }
            }
        } else if (fd >= 0) {
            icap_write(fd, buf, (uint32_t)nr);
            total += nr;
        }
        icap_yield();
    }
    if (fd >= 0) icap_close(fd);
    icap_net_close(h);
    return total;
}

static void parse_cfg(char *host, uint32_t *port, char *path, char *files)
{
    int fd = icap_open("WEBOTA.CFG", ICAP_O_READ);
    if (fd < 0) return;
    char cfg[512];
    int nr = icap_read(fd, cfg, sizeof(cfg) - 1);
    icap_close(fd);
    if (nr <= 0) return;
    cfg[nr] = 0;

    int i = 0;
    while (i < nr) {
        char line[160]; int li = 0;
        while (i < nr && cfg[i] != '\n' && cfg[i] != '\r' && li < 159) line[li++] = cfg[i++];
        line[li] = 0;
        while (i < nr && (cfg[i] == '\n' || cfg[i] == '\r')) i++;
        if (starts_with(line, "host=")) scopy(host, line + 5, 64);
        else if (starts_with(line, "port=")) *port = (uint32_t)parse_u32(line + 5);
        else if (starts_with(line, "path=")) scopy(path, line + 5, 64);
        else if (starts_with(line, "files=")) scopy(files, line + 6, 160);
    }
}

int app_main(const struct icap_svc *svc)
{
    icap_use(svc);
    icap_clear();
    icap_set_line(0, "WEBOTA - ICAP Wi-Fi Updater");
    icap_set_line(1, icap_is_ic705() ? "IC-705 / Apps OTA Pull" : "IC-9700 / Apps OTA Pull");

    char host[64] = "192.168.1.100";
    char path[64] = "/apps/";
    char files[160] = "RTTW.APP,NAVT.APP,POCS.APP,CWDC.APP,PSK3.APP,WFAX.APP,WEB.APP";
    uint32_t port = 8080;
    parse_cfg(host, &port, path, files);

    char l2[64]; l2[0] = 0;
    sappend(l2, "Srv: ", sizeof l2); sappend(l2, host, sizeof l2);
    sappend(l2, ":", sizeof l2);
    int lp = slen(l2); fmt_u32(l2, &lp, sizeof l2, port);
    icap_set_line(2, l2);

    if (icap_net_status() != 0) {
        icap_set_line(4, "WLAN: OFFLINE - connect first");
        icap_set_line(6, "Edit Apps\\WEBOTA.CFG for host");
        while (!icap_should_stop()) icap_sleep_ms(200);
        return 0;
    }

    icap_set_line(3, "WLAN: OK - updating apps...");
    int ok_cnt = 0, fail_cnt = 0, idx = 0;
    while (!icap_should_stop() && files[idx]) {
        char fname[48]; int fi = 0;
        while (files[idx] && files[idx] != ',' && fi < 47) fname[fi++] = files[idx++];
        fname[fi] = 0;
        if (files[idx] == ',') idx++;
        if (!fname[0]) continue;

        char st[48]; st[0] = 0;
        sappend(st, "GET ", sizeof st); sappend(st, fname, sizeof st);
        icap_set_line(4, st);

        int r = ota_fetch_one(host, port, path, fname);
        if (r > 0) {
            ok_cnt++;
            char msg[48]; msg[0] = 0;
            sappend(msg, "OK: ", sizeof msg); sappend(msg, fname, sizeof msg);
            sappend(msg, " (", sizeof msg);
            int mp = slen(msg); fmt_u32(msg, &mp, sizeof msg, (uint32_t)r);
            sappend(msg, "B)", sizeof msg);
            icap_set_line(5, msg);
        } else {
            fail_cnt++;
            char msg[48]; msg[0] = 0;
            sappend(msg, "SKIP: ", sizeof msg); sappend(msg, fname, sizeof msg);
            icap_set_line(5, msg);
        }
        icap_sleep_ms(100);
    }

    char done[48]; done[0] = 0;
    sappend(done, "Done! OK:", sizeof done);
    int dp = slen(done); fmt_u32(done, &dp, sizeof done, (uint32_t)ok_cnt);
    sappend(done, " ERR:", sizeof done);
    dp = slen(done); fmt_u32(done, &dp, sizeof done, (uint32_t)fail_cnt);
    icap_set_line(6, done);
    icap_set_line(7, "Hold EXIT to close");

    while (!icap_should_stop()) icap_sleep_ms(200);
    return 0;
}
