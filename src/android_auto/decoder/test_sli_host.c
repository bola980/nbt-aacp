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
    "00010 00110 01010 10010 11111 00010 00010", "11111 10000 11110 00001 00001 10001 01110",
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

    /* alert classes by badge colour (experimental, synthetic evidence) */
    blank(); disc(90, 80, 34, 30, 80, 210);                 /* blue police badge */
    v = analyze(&alert, &us);
    printf("police badge: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_POLICE);

    blank(); disc(90, 80, 34, 245, 150, 20);                /* amber camera badge */
    v = analyze(&alert, &us);
    printf("radar badge: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_RADAR);

    blank(); disc(90, 80, 34, 210, 30, 30); rect(62, 74, 118, 86, 245, 245, 245);  /* red disc, white bar */
    v = analyze(&alert, &us);
    printf("closed badge: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_CLOSED_LANE);

    /* Amber camera badge on a dark map/banner: dark pixels outside the badge are not stripes. */
    blank(); rect(0, 0, 560, 64, 10, 40, 35); rect(180, 70, 520, 150, 15, 15, 15);
    disc(90, 105, 28, 245, 150, 20); rect(86, 88, 94, 112, 20, 20, 20); rect(86, 118, 94, 126, 20, 20, 20);
    v = analyze(&alert, &us);
    printf("radar badge on dark map: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_RADAR);

    blank(); disc(90, 80, 38, 245, 150, 20);                /* amber with dark stripes: construction */
    for (int i = 0; i < 4; ++i) rect(58 + i * 18, 52, 66 + i * 18, 108, 20, 20, 20);
    v = analyze(&alert, &us);
    printf("construction badge: alert=%d\n", alert);
    CHECK(alert == SLI_ALERT_CONSTRUCTION);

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

    printf("%d/%d checks passed\n", checks - failed, checks);
    return failed ? 1 : 0;
}
