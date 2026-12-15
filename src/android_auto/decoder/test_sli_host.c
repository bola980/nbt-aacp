/* SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0 */
/* Host test for nbt_sli.h: synthetic YUV420 frames, no car, no decoder.
 * Build: gcc -O1 -Wall -Wextra -fsanitize=address,undefined -o /tmp/test_sli test_sli_host.c -lpthread -lm
 * The detector is included unmodified; this file provides the same inert surface nbt_decoder.c
 * provides in the car (FFmpeg types, RT_DIR, g_opt, g_quit, now_ms, shown_rows, say). The H.264
 * worker thread never starts; only sli_analyze_yuv2() runs, on synthetic frames. Alert class
 * classification is colour evidence on synthetic badges: experimental until real captures confirm it.
 */
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#include <fcntl.h>
#include <stdio.h>
#include <math.h>

#define RT_DIR "/tmp"
static struct { int bench; } g_opt = { 0 };
static volatile int g_quit = 0;
static void say(const char *fmt, ...) { (void)fmt; }
static long long g_fake_ms = 0;   /* nonzero: the AU-stream test drives a fake clock */
static long long now_ms(void) {
    if (g_fake_ms)
        return g_fake_ms;
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (long long)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}
static int shown_rows(int h) { return h; }
typedef struct AVCodec { int id; } AVCodec;
typedef struct { int flags, skip_frame, skip_loop_filter, thread_count; } AVCodecContext;
typedef struct { uint8_t *data[8]; int linesize[8]; int width, height, format; } AVFrame;
typedef struct { uint8_t *data; int size; } AVPacket;
#define AV_INPUT_BUFFER_PADDING_SIZE 64
#define AV_CODEC_ID_H264 27
#define AV_CODEC_FLAG_LOW_DELAY 1
#define AVDISCARD_ALL 48
#define AVDISCARD_NONREF 16
#define AV_PIX_FMT_YUV420P 0
#define AV_PIX_FMT_YUVJ420P 12
/* Counting decoder stub: the AU-stream test asserts how many frames the worker actually decodes. */
static AVCodec g_stub_codec;
static AVCodecContext g_stub_ctx;
static AVFrame g_stub_frame;
static uint8_t g_stub_y[640 * 360], g_stub_u[320 * 180], g_stub_v[320 * 180];
static volatile int g_decode_count = 0;
static AVCodec *avcodec_find_decoder(int id) { (void)id; return &g_stub_codec; }
static AVCodecContext *avcodec_alloc_context3(AVCodec *c) { (void)c; return &g_stub_ctx; }
static int avcodec_open2(AVCodecContext *c, AVCodec *co, void *o) { (void)c; (void)co; (void)o; return 0; }
static void avcodec_free_context(AVCodecContext **c) { (void)c; }
static void avcodec_flush_buffers(AVCodecContext *c) { (void)c; }
static int avcodec_decode_video2(AVCodecContext *c, AVFrame *f, int *g, AVPacket *p) {
    (void)c; (void)p;
    ++g_decode_count;
    memset(g_stub_y, 90, sizeof(g_stub_y));
    memset(g_stub_u, 128, sizeof(g_stub_u));
    memset(g_stub_v, 128, sizeof(g_stub_v));
    f->data[0] = g_stub_y; f->data[1] = g_stub_u; f->data[2] = g_stub_v;
    f->linesize[0] = 640; f->linesize[1] = 320; f->linesize[2] = 320;
    f->width = 640; f->height = 360; f->format = AV_PIX_FMT_YUV420P;
    *g = 1;
    return p->size;
}
static AVFrame *av_frame_alloc(void) { return &g_stub_frame; }
static void av_frame_free(AVFrame **f) { (void)f; }
static void av_init_packet(AVPacket *p) { (void)p; }

#include "nbt_sli.h"

/* ---- synthetic frame painter (limited-range YUV420, as a decoder delivers) ---- */
#define W 1280
#define H 480
static uint8_t Y[W * H], U[(W / 2) * (H / 2)], V[(W / 2) * (H / 2)];

static void px(int x, int y, int r, int g, int b) {
    if (x < 0 || x >= W || y < 0 || y >= H) return;
    Y[y * W + x] = (uint8_t)(16 + (65.481 * r + 128.553 * g + 24.966 * b) / 255.0);
    U[(y / 2) * (W / 2) + x / 2] = (uint8_t)(128 + (-37.797 * r - 74.203 * g + 112.0 * b) / 255.0);
    V[(y / 2) * (W / 2) + x / 2] = (uint8_t)(128 + (112.0 * r - 93.786 * g - 18.214 * b) / 255.0);
}
static void rect(int x0, int y0, int x1, int y1, int r, int g, int b) {
    for (int y = y0; y <= y1; ++y) for (int x = x0; x <= x1; ++x) px(x, y, r, g, b);
}
static void disc(int cx, int cy, int rad, int r, int g, int b) {
    for (int y = cy - rad; y <= cy + rad; ++y)
        for (int x = cx - rad; x <= cx + rad; ++x)
            if ((x - cx) * (x - cx) + (y - cy) * (y - cy) <= rad * rad) px(x, y, r, g, b);
}
static const char *kFont[10] = {
    "01110 10001 10011 10101 11001 10001 01110", "00100 01100 00100 00100 00100 00100 01110",
    "01110 10001 00001 00010 00100 01000 11111", "01110 10001 00001 00110 00001 10001 01110",
    "00010 00110 01010 11010 11111 00010 00010", "11111 10000 11110 00001 00001 10001 01110",
    "00110 01000 10000 11110 10001 10001 01110", "11111 00001 00010 00100 01000 01000 01000",
    "01110 10001 10001 01110 10001 10001 01110", "01110 10001 10001 01111 00001 00010 01100"
};
static void digit(int d, int x0, int y0, int scale) {
    for (int r = 0; r < 7; ++r)
        for (int c = 0; c < 5; ++c)
            if (kFont[d][r * 6 + c] == '1')
                rect(x0 + c * scale, y0 + r * scale, x0 + (c + 1) * scale - 1, y0 + (r + 1) * scale - 1, 10, 10, 10);
}
static void number(int v, int cx, int cy, int scale) {
    char s[8]; snprintf(s, sizeof(s), "%d", v);
    int n = (int)strlen(s), w = n * 5 * scale + (n - 1) * 2 * scale;
    for (int i = 0; i < n; ++i) digit(s[i] - '0', cx - w / 2 + i * 7 * scale, cy - 7 * scale / 2, scale);
}
static void blank(void) { rect(0, 0, W - 1, H - 1, 96, 110, 96); }   /* map green-grey */
static void eu_sign(int v, int cx, int cy, int rad) {
    disc(cx, cy, rad, 210, 30, 30);
    disc(cx, cy, rad * 78 / 100, 245, 245, 245);
    number(v, cx, cy, rad / 9 > 2 ? rad / 9 : 2);
}
static void us_sign(int v, int x0, int y0, int w, int h) {
    rect(x0, y0, x0 + w, y0 + h, 15, 15, 15);
    rect(x0 + 3, y0 + 3, x0 + w - 3, y0 + h - 3, 248, 248, 248);
    /* SPEED LIMIT band: two rows of letter blocks */
    for (int row = 0; row < 2; ++row)
        for (int i = 0; i < 5; ++i)
            rect(x0 + 10 + i * (w - 16) / 5, y0 + 8 + row * h / 6,
                 x0 + 10 + i * (w - 16) / 5 + (w - 16) / 8, y0 + 8 + row * h / 6 + h / 10, 15, 15, 15);
    number(v, x0 + w / 2, y0 + h * 72 / 100, h / 16 > 2 ? h / 16 : 2);
}
/* Waze numeral-only US plaque: white outer ring, dark frame inset inside it, numerals only. */
static void us_plaque(int v, int x0, int y0, int size, int scale) {
    rect(x0, y0, x0 + size, y0 + size, 248, 248, 248);
    rect(x0 + 2, y0 + 2, x0 + size - 2, y0 + size - 2, 15, 15, 15);
    rect(x0 + 5, y0 + 5, x0 + size - 5, y0 + size - 5, 248, 248, 248);
    number(v, x0 + size / 2, y0 + size / 2, scale);
}
/* Waze alert artwork: police is a blue disc with a face, radar a blue disc with a yellow
 * camera, construction a yellow hard hat. A solid disc alone is not an alert. */
static void police_disc(int cx, int cy, int rad) {
    disc(cx, cy, rad, 245, 245, 245);
    disc(cx, cy, rad * 90 / 100, 40, 170, 240);
    disc(cx, cy + rad / 4, rad * 38 / 100, 245, 190, 150);       /* face */
    rect(cx - rad * 62 / 100, cy - rad * 62 / 100, cx + rad * 62 / 100,
         cy - rad * 20 / 100, 20, 40, 120);                       /* cap */
}
static void radar_disc(int cx, int cy, int rad) {
    disc(cx, cy, rad, 245, 245, 245);
    disc(cx, cy, rad * 90 / 100, 40, 170, 240);
    rect(cx - rad / 2, cy - rad / 2, cx + rad / 2, cy + rad * 2 / 5, 250, 200, 30);
    disc(cx, cy, rad / 4, 20, 20, 20);                            /* camera lens */
}
static int analyze(int *alert, int *us) {
    return sli_analyze_yuv2(Y, W, U, V, W / 2, W, H, alert, us);
}

static int checks = 0, failed = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failed; printf("FAIL %d %s\n", __LINE__, #cond); } } while (0)

int main(void) {
    int alert = -1, us = -1, v;

    blank();
    v = analyze(&alert, &us);
    CHECK(v == 0 && alert == 0);

    blank(); eu_sign(50, 1100, 90, 34);
    v = analyze(&alert, &us);
    printf("EU 50: v=%d us=%d alert=%d\n", v, us, alert);
    CHECK(v == 50 && us == 0);

    blank(); eu_sign(30, 1100, 90, 26);
    v = analyze(&alert, &us);
    printf("EU 30 small: v=%d us=%d\n", v, us);
    CHECK(v == 30 && us == 0);

    blank(); us_sign(35, 1060, 40, 74, 92);
    v = analyze(&alert, &us);
    printf("US 35: v=%d us=%d alert=%d\n", v, us, alert);
    CHECK(v == 35 && us == 1);

    blank(); us_sign(65, 1060, 40, 88, 110);
    v = analyze(&alert, &us);
    printf("US 65: v=%d us=%d\n", v, us);
    CHECK(v == 65 && us == 1);

    blank(); us_sign(25, 1060, 40, 58, 74);
    v = analyze(&alert, &us);
    printf("US 25 small: v=%d us=%d\n", v, us);
    CHECK(v == 25 && us == 1);

    /* white card without SPEED LIMIT band must not read as a sign */
    blank(); rect(1060, 40, 1134, 132, 15, 15, 15); rect(1063, 43, 1131, 129, 248, 248, 248);
    number(35, 1097, 105, 5);
    v = analyze(&alert, &us);
    printf("white card: v=%d us=%d\n", v, us);
    CHECK(v == 0);

    /* alert classes by icon artwork (experimental, synthetic evidence) */
    blank(); police_disc(90, 80, 34);
    v = analyze(&alert, &us);
    printf("police badge: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_POLICE);

    blank(); radar_disc(90, 80, 34);
    v = analyze(&alert, &us);
    printf("radar badge: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_RADAR);

    /* solid discs alone are app icons / pins, not alerts */
    blank(); disc(90, 80, 34, 30, 80, 210);
    v = analyze(&alert, &us);
    printf("solid blue disc: alert=%d\n", alert);
    CHECK(alert == 0);

    blank(); disc(90, 80, 34, 245, 150, 20);
    v = analyze(&alert, &us);
    printf("solid amber disc: alert=%d\n", alert);
    CHECK(alert == 0);

    blank(); disc(90, 80, 34, 210, 30, 30); rect(62, 74, 118, 86, 245, 245, 245);  /* red disc, white bar */
    v = analyze(&alert, &us);
    printf("closed badge: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_CLOSED_LANE);

    /* Radar disc on a dark map/banner: dark pixels outside the disc are not stripes. */
    blank(); rect(0, 0, 560, 64, 10, 40, 35); rect(180, 70, 520, 150, 15, 15, 15);
    radar_disc(90, 105, 28);
    v = analyze(&alert, &us);
    printf("radar badge on dark map: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_RADAR);

    blank(); disc(90, 80, 38, 245, 150, 20);                /* amber with dark stripes: construction */
    for (int i = 0; i < 4; ++i) rect(58 + i * 18, 52, 66 + i * 18, 108, 20, 20, 20);
    v = analyze(&alert, &us);
    printf("construction badge: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_CONSTRUCTION);

    /* DPI scaling: badge and sign geometry at 100/150/200, day and night maps.
       Synthetic frames only; this pins classifier thresholds to badge size. */
    {
        static const int rad[3] = { 23, 34, 46 };
        static const int sw[3] = { 58, 88, 116 };
        static const int sh[3] = { 74, 110, 146 };
        for (int i = 0; i < 3; ++i) {
            blank(); police_disc(90, 80, rad[i]);
            v = analyze(&alert, &us);
            printf("police dpi%d: alert=%d\n", 100 + i * 50, alert);
            CHECK(alert == SLI_ALERT_POLICE);
            blank(); rect(0, 0, W - 1, H - 1, 18, 22, 26);   /* night map */
            radar_disc(90, 80, rad[i]);
            v = analyze(&alert, &us);
            printf("radar night dpi%d: alert=%d\n", 100 + i * 50, alert);
            CHECK(alert == SLI_ALERT_RADAR);
            blank(); us_sign(65, 1060, 30, sw[i], sh[i]);
            v = analyze(&alert, &us);
            printf("US 65 dpi%d: v=%d us=%d\n", 100 + i * 50, v, us);
            CHECK(v == 65 && us == 1);
        }
    }

    /* ---- real Waze geometry (synthetic painters, measured against real frames) ---- */
    blank(); disc(120, 420, 58, 12, 12, 12);                /* speedometer disc */
    us_plaque(45, 150, 340, 64, 4);                         /* plaque overlapping it, bottom corner */
    v = analyze(&alert, &us);
    printf("US plaque 45 over speedo: v=%d us=%d\n", v, us);
    CHECK(v == 45 && us == 1);

    blank(); us_plaque(65, 1150, 36, 40, 2);                /* small plaque, top corner */
    v = analyze(&alert, &us);
    printf("US plaque 65 small: v=%d us=%d\n", v, us);
    CHECK(v == 65 && us == 1);

    blank(); us_plaque(35, 1080, 380, 64, 4);
    v = analyze(&alert, &us);
    printf("US plaque 35 large: v=%d us=%d\n", v, us);
    CHECK(v == 35 && us == 1);

    blank(); us_plaque(7, 1080, 380, 52, 3);                /* not a valid MPH limit */
    v = analyze(&alert, &us);
    printf("plaque 7 invalid: v=%d\n", v);
    CHECK(v == 0);

    blank(); eu_sign(80, 1100, 32, 24);                     /* small EU sign at the top edge */
    v = analyze(&alert, &us);
    printf("EU 80 top edge small: v=%d us=%d\n", v, us);
    CHECK(v == 80 && us == 0);

    blank(); eu_sign(50, 1100, 400, 24);
    v = analyze(&alert, &us);
    printf("EU 50 small: v=%d us=%d\n", v, us);
    CHECK(v == 50 && us == 0);

    /* police: blue disc, white ring, face and cap; also as a small map pin */
    blank(); police_disc(300, 200, 29);
    v = analyze(&alert, &us);
    printf("police disc face: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_POLICE);

    blank(); police_disc(640, 240, 15);
    v = analyze(&alert, &us);
    printf("police pin small: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_POLICE);

    /* radar: blue disc with a yellow camera */
    blank(); radar_disc(300, 200, 33);
    v = analyze(&alert, &us);
    printf("radar blue/yellow: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_RADAR);

    /* construction: yellow disc with a dark hard-hat outline */
    blank(); disc(300, 200, 31, 245, 245, 245); disc(300, 200, 28, 250, 205, 40);
    disc(300, 198, 14, 250, 205, 40);
    for (int i = 0; i < 3; ++i) rect(284 + i * 2, 190 + i * 2, 316 - i * 2, 192 + i * 2, 30, 30, 30);
    rect(282, 206, 318, 210, 30, 30, 30); disc(300, 216, 8, 245, 190, 150);
    v = analyze(&alert, &us);
    printf("construction hard hat: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_CONSTRUCTION);

    /* closed lane: red/white barricade stripes reaching the edges */
    blank();
    for (int i = 0; i < 4; ++i)
        rect(282, 182 + i * 9, 318, 190 + i * 9, i & 1 ? 245 : 210, i & 1 ? 245 : 40, i & 1 ? 245 : 40);
    rect(282, 182, 286, 217, 210, 40, 40); rect(314, 182, 318, 217, 210, 40, 40);
    v = analyze(&alert, &us);
    printf("closed barricade: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_CLOSED_LANE);

    /* rejections: orange report button, blue app icon, hazard triangle, blue route line */
    blank(); disc(1180, 400, 28, 250, 120, 20); disc(1180, 394, 10, 245, 245, 245);
    rect(1176, 400, 1184, 416, 245, 245, 245);
    v = analyze(&alert, &us);
    printf("report button: alert=%d\n", alert);
    CHECK(alert == 0);

    blank(); rect(60, 140, 118, 198, 40, 140, 240); rect(78, 156, 100, 182, 245, 245, 245);
    v = analyze(&alert, &us);
    printf("app icon: alert=%d\n", alert);
    CHECK(alert == 0);

    blank();
    for (int i = 0; i < 30; ++i) rect(300 - i / 2, 180 + i, 300 + i / 2, 180 + i, 250, 205, 40);
    v = analyze(&alert, &us);
    printf("hazard triangle: alert=%d\n", alert);
    CHECK(alert == 0);

    blank(); rect(620, 0, 642, 479, 40, 190, 240);
    v = analyze(&alert, &us);
    printf("route line: alert=%d\n", alert);
    CHECK(alert == 0);
    /* ---- hardware-mode AU stream: only IDR access units may reach the decoder ---- */
    CHECK(sli_should_queue(1, 100000, 0) == 1);
    CHECK(sli_should_queue(0, 100000, 0) == 0);
    CHECK(sli_should_queue(1, 100500, 100000) == 0);          /* inside the 900 ms cap */
    CHECK(sli_should_queue(1, 100900, 100000) == 1);
    CHECK(sli_required_hits(400) == 2 && sli_required_hits(5000) == 1);
    CHECK(sli_expiry_ms(400) == 9000 && sli_expiry_ms(5000) == 15000 && sli_expiry_ms(60000) == 45000);

    {
        static const uint8_t sps[] = { 0, 0, 0, 1, 0x67, 0x64, 0x00, 0x28, 0xac };
        static const uint8_t pps[] = { 0, 0, 0, 1, 0x68, 0xee, 0x3c, 0x80 };
        static const uint8_t idr[] = { 0, 0, 0, 1, 0x65, 0x88, 0x84, 0x21, 0xa0 };
        static const uint8_t pfr[] = { 0, 0, 0, 1, 0x41, 0x9a, 0x22, 0x11 };
        g_fake_ms = 1000000;
        sli_on_nal(sps, sizeof(sps));
        sli_on_nal(pps, sizeof(pps));
        /* two GOPs of IDR + 29 P at 33 ms steps: IDRs land 990 ms apart, both queue, no P decodes */
        for (int gop = 0; gop < 2; ++gop) {
            sli_on_nal(idr, sizeof(idr));
            sli_before_decode(idr, sizeof(idr), 1);
            for (int i = 0; i < 29; ++i) {
                g_fake_ms += 33;
                sli_on_nal(pfr, sizeof(pfr));
                sli_before_decode(pfr, sizeof(pfr), 1);
            }
            g_fake_ms += 33;
        }
        for (int w = 0; w < 200 && g_decode_count < 2; ++w)
            usleep(10000);
        printf("AU stream: decoded=%d (want 2 IDR, 0 of 58 P)\n", g_decode_count);
        CHECK(g_decode_count == 2);
        /* two IDRs 200 ms apart: the cap queues only the first */
        g_fake_ms += 5000;
        sli_on_nal(idr, sizeof(idr));
        sli_before_decode(idr, sizeof(idr), 1);
        g_fake_ms += 200;
        sli_on_nal(idr, sizeof(idr));
        sli_before_decode(idr, sizeof(idr), 1);
        for (int w = 0; w < 200 && g_decode_count < 3; ++w)
            usleep(10000);
        usleep(100000);
        printf("AU stream after cap test: decoded=%d (want 3)\n", g_decode_count);
        CHECK(g_decode_count == 3);
        /* P-only stream queues nothing */
        for (int i = 0; i < 30; ++i) {
            g_fake_ms += 33;
            sli_on_nal(pfr, sizeof(pfr));
            sli_before_decode(pfr, sizeof(pfr), 1);
        }
        usleep(100000);
        CHECK(g_decode_count == 3);
        g_quit = 1;
        pthread_mutex_lock(&g_sli.lock);
        pthread_cond_broadcast(&g_sli.cond);
        pthread_mutex_unlock(&g_sli.lock);
        usleep(50000);
    }

    /* genuine-AA geometry: tiny plaque/sign digits, split-pane corner, hard-hat card icon */
    blank(); us_plaque(30, 1150, 36, 40, 2);                /* small AA plaque */
    v = analyze(&alert, &us);
    printf("US plaque 30 tiny: v=%d us=%d\n", v, us);
    CHECK(v == 30 && us == 1);

    blank(); eu_sign(60, 1100, 90, 17);                     /* AA old-AA ring over speedometer */
    v = analyze(&alert, &us);
    printf("EU 60 tiny: v=%d us=%d\n", v, us);
    CHECK(v == 60 && us == 0);

    blank(); us_plaque(45, 600, 200, 64, 4);                /* split-pane corner is mid-frame */
    v = analyze(&alert, &us);
    printf("US plaque 45 mid-frame: v=%d us=%d\n", v, us);
    CHECK(v == 45 && us == 1);

    blank(); us_sign(35, 600, 180, 74, 92);                 /* banded sign, layout exempt */
    v = analyze(&alert, &us);
    printf("US banded 35 mid-frame: v=%d us=%d\n", v, us);
    CHECK(v == 35 && us == 1);

    blank(); rect(200, 160, 520, 320, 8, 38, 66);           /* alert card */
    disc(260, 202, 13, 250, 205, 40);                       /* hard-hat dome */
    rect(236, 202, 284, 210, 250, 205, 40);                 /* brim */
    rect(236, 208, 284, 210, 30, 30, 30);                   /* outline */
    disc(260, 222, 9, 245, 190, 150);                       /* face */
    v = analyze(&alert, &us);
    printf("construction hard-hat card: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_CONSTRUCTION);

    /* ---- expanded AA card geometry (synthetic painters, measured against real AA crops) ---- */
    blank(); rect(200, 140, 520, 320, 0, 205, 160);          /* green speed-camera card */
    rect(225, 165, 260, 195, 40, 40, 40); disc(242, 180, 8, 245, 245, 245);
    for (int i = 0; i < 9; ++i) rect(280 + i * 20, 170, 292 + i * 20, 182, 20, 60, 50);
    for (int i = 0; i < 7; ++i) rect(280 + i * 20, 192, 292 + i * 20, 204, 20, 60, 50);
    rect(225, 270, 350, 305, 245, 245, 245);                  /* dismiss button */
    v = analyze(&alert, &us);
    printf("green speedcam card: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_RADAR);

    blank(); disc(400, 240, 120, 0, 205, 160);                /* green park blob, not a card */
    disc(520, 180, 70, 0, 205, 160);
    v = analyze(&alert, &us);
    printf("green park blob: alert=%d\n", alert);
    CHECK(alert == 0);

    blank(); rect(100, 100, 145, 145, 30, 215, 96);          /* green app icon */
    v = analyze(&alert, &us);
    printf("green app icon: alert=%d\n", alert);
    CHECK(alert == 0);

    blank(); rect(200, 140, 560, 360, 42, 140, 190);         /* cyan police card */
    disc(260, 210, 32, 15, 15, 15);                           /* cap outline */
    rect(214, 200, 306, 218, 15, 15, 15);
    disc(260, 210, 22, 20, 60, 140);                          /* cap dome */
    rect(214, 215, 306, 226, 15, 15, 15);                     /* outline band under brim */
    disc(260, 244, 18, 235, 220, 205);                        /* glare-washed face */
    rect(247, 248, 273, 254, 30, 30, 30);                     /* moustache */
    rect(225, 300, 380, 340, 245, 245, 245);                  /* dismiss button */
    disc(500, 320, 26, 245, 245, 245);                        /* thumbs-up button */
    rect(492, 305, 508, 335, 30, 30, 30);
    v = analyze(&alert, &us);
    printf("police cyan card washed face: v=%d alert=%d\n", v, alert);
    CHECK(v == 0 && alert == SLI_ALERT_POLICE);

    blank(); rect(0, 0, W - 1, H - 1, 240, 240, 240);        /* report menu, white ground */
    disc(260, 210, 32, 15, 15, 15);
    rect(214, 200, 306, 218, 15, 15, 15);
    disc(260, 210, 22, 20, 60, 140);
    rect(214, 215, 306, 226, 15, 15, 15);
    disc(260, 244, 18, 235, 220, 205);
    rect(230, 270, 290, 280, 30, 30, 30);                     /* menu label */
    v = analyze(&alert, &us);
    printf("police menu icon washed face: alert=%d\n", alert);
    CHECK(alert == 0);

    blank(); us_plaque(45, 1150, 36, 24, 1);                  /* sub-plaque glyph box */
    v = analyze(&alert, &us);
    printf("tiny plaque 24px: v=%d\n", v);
    CHECK(v == 0);

    blank(); disc(400, 240, 24, 210, 40, 40);                 /* red map pin, white glyph */
    disc(400, 240, 11, 245, 245, 245); rect(396, 232, 404, 248, 30, 30, 30);
    v = analyze(&alert, &us);
    printf("red map pin: v=%d alert=%d\n", v, alert);
    CHECK(v == 0 && alert == 0);

    blank(); disc(900, 350, 34, 250, 190, 40);                /* report button, photo shading */
    disc(878, 372, 12, 210, 40, 40);
    disc(900, 342, 11, 245, 245, 245); rect(896, 350, 904, 368, 245, 245, 245);
    v = analyze(&alert, &us);
    printf("yellow report button red shade: alert=%d\n", alert);
    CHECK(alert == 0);

    blank(); rect(820, 300, 864, 334, 40, 150, 230);         /* blue route segment */
    disc(822, 317, 24, 250, 120, 20);                         /* orange button at its edge */
    v = analyze(&alert, &us);
    printf("route segment plus button: alert=%d\n", alert);
    CHECK(alert == 0);

    blank();                                                  /* stripes flush with frame edge */
    for (int i = 0; i < 5; ++i)
        rect(200, 430 + i * 10, 260, 439 + i * 10, i & 1 ? 245 : 210, i & 1 ? 245 : 40, i & 1 ? 245 : 40);
    v = analyze(&alert, &us);
    printf("edge stripes: alert=%d\n", alert);
    CHECK(alert == 0);

    /* truncated component labelling: no alert verdict from a partial component set */
    blank();
    for (int y = 0; y < H; y += 4)
        for (int x = 0; x < W; x += 4)
            rect(x, y, x + 1, y + 1, ((x + y) / 4) & 1 ? 210 : 40,
                 ((x + y) / 4) & 1 ? 40 : 140, ((x + y) / 4) & 1 ? 40 : 240);
    v = analyze(&alert, &us);
    printf("checkerboard noise: v=%d alert=%d trunc=%d\n", v, alert, g_sli_comp_truncated);
    CHECK(alert == 0);

    printf("%d/%d checks passed\n", checks - failed, checks);
    return failed ? 1 : 0;
}
