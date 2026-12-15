/* SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0 */
/* nbt_sli.h: background Waze / Google Maps Speed Limit & Alert detector for BMW HUD / cluster.
 *
 * Runs in a detached background thread. The main H.264 decode and display path only hand it work:
 * - In hardware decode mode (--hw, VDPAU) there are no CPU pixels, so the detector software-decodes in
 *   its own FFmpeg context, but only IDR access units, at most one per SLI_IDR_MIN_INTERVAL_MS. An IDR
 *   is intra-only and decodable alone with the cached SPS/PPS; decoding the reference chain between
 *   IDRs would be a second full-rate H.264 decode, which is what --hw exists to avoid. The analysis
 *   cadence is therefore the phone's IDR cadence, capped near 1 Hz: if the phone sends IDRs rarely,
 *   sign updates are rare too. There is no safe way to request an IDR from here (the only lever is a
 *   video-focus toggle in the capture process, which visibly pauses the picture), so the worker logs
 *   the observed IDR interval for car measurement, confirms a reading on a single IDR frame when the
 *   cadence is slow, and scales its expiry with the cadence instead of fighting it.
 * - In software decode mode (--sw), copies the YUV420 planes of the main decode at most every 400 ms.
 * Detects European red-ring + white-disc speed limit signs (5..130 km/h), US MPH signs (banded MUTCD
 * and Waze's numeral-only plaque), and Waze alert icons classified by connected-component shape and
 * colour (police/radar/construction/closed lane, experimental),
 * writing /fs/ram3/nbt-aa-speedlimit atomically for nbt_cluster.
 */
#ifndef NBT_SLI_H
#define NBT_SLI_H

#define SLI_OUT_FILE "/fs/ram3/nbt-aa-speedlimit"
#define SLI_TMP_FILE "/fs/ram3/nbt-aa-speedlimit.new"
#define SLI_OFF_FLAG RT_DIR "/hud-speed-off"
#define SLI_MAX_PKT (256 * 1024)
#define SLI_RING_SLOTS 96
#define SLI_RING_BYTES (1536 * 1024)
#define SLI_MAX_W 1280
#define SLI_MAX_H 544
#define SLI_IDR_MIN_INTERVAL_MS 900   /* hardware mode: at most one IDR decode per interval, near 1 Hz */

static struct {
    pthread_mutex_t lock;
    pthread_cond_t cond;
    int thread_up;
    int au_has_idr;
    long long last_submit_ms;
    uint8_t sps[512];
    size_t sps_len;
    uint8_t pps[512];
    size_t pps_len;

    /* fast non-blocking H.264 stream ring for --hw mode + YUV mailbox for --sw mode */
    int ring_head, ring_tail, ring_count, ring_need_idr, flush_dec;
    unsigned generation;
    size_t ring_write_off;
    size_t slot_off[SLI_RING_SLOTS];
    size_t slot_len[SLI_RING_SLOTS];
    uint8_t ring_buf[SLI_RING_BYTES];

    int job_type;   /* 2 = YUV420 frame ready */
    int yuv_w, yuv_h;
    uint8_t y_buf[SLI_MAX_W * SLI_MAX_H];
    uint8_t u_buf[(SLI_MAX_W / 2) * (SLI_MAX_H / 2)];
    uint8_t v_buf[(SLI_MAX_W / 2) * (SLI_MAX_H / 2)];

    /* hardware-mode IDR cadence: queue cap plus observed-interval logging for car measurement */
    long long last_idr_queue_ms, last_idr_ms, last_idr_log_ms;
    unsigned idr_count;
} g_sli = {
    PTHREAD_MUTEX_INITIALIZER, PTHREAD_COND_INITIALIZER, 0, 0, 0,
    {0}, 0, {0}, 0,
    0, 0, 0, 1, 0, 0, 0, {0}, {0}, {0},
    0, 0, 0, {0}, {0}, {0},
    0, 0, 0, 0
};

/* Queue decision for hardware mode: only IDR access units, at most one per interval. A non-IDR AU is
 * never queued, because decoding it correctly would require decoding every reference frame before it. */
static int sli_should_queue(int is_idr, long long now, long long last_queued_ms)
{
    if (!is_idr)
        return 0;
    if (last_queued_ms && now - last_queued_ms < SLI_IDR_MIN_INTERVAL_MS)
        return 0;
    return 1;
}

/* Confirmation and expiry follow the analysis cadence. At a fast cadence two agreeing frames are
 * cheap insurance against a misread; at IDR cadence a second frame can be many seconds away, and an
 * IDR frame is exact (no reference drift), so one reading confirms. Expiry scales the same way so a
 * long GOP does not blank a limit between IDRs, capped so a stale limit cannot live indefinitely. */
static int sli_required_hits(long long analyze_gap_ms)
{
    return analyze_gap_ms > 2500 ? 1 : 2;
}
static long long sli_expiry_ms(long long analyze_gap_ms)
{
    long long e = 3 * analyze_gap_ms;
    if (e < 9000)
        e = 9000;
    if (e > 45000)
        e = 45000;
    return e;
}

/* 16-angle unit circle scaled by 1024 */
static const int kSliCos16[16] = {
    1024, 946, 724, 392, 0, -392, -724, -946, -1024, -946, -724, -392, 0, 392, 724, 946
};
static const int kSliSin16[16] = {
    0, 392, 724, 946, 1024, 946, 724, 392, 0, -392, -724, -946, -1024, -946, -724, -392
};

/* Normalized 8x12 anti-aliased ink templates (mean=85) for DIN road-sign [0], modern bold
 * sans-serif [1] and condensed bold [2] digits 0..9. Waze numerals are condensed bold;
 * at plaque sizes the wider fonts misread 6 as 1 and 5 as 8. */
static const uint8_t kSliTpl[3][10][96] = {
    {
        { 0,0,156,156,156,156,0,0,0,156,156,156,156,156,156,0,156,156,0,0,0,0,156,156,156,156,0,0,0,0,156,156,156,156,0,0,0,0,156,156,156,156,0,0,0,0,156,156,156,156,0,0,0,0,156,156,156,156,0,0,0,0,156,156,156,156,0,0,0,0,156,156,156,156,0,0,0,0,156,156,0,156,156,156,156,156,156,0,0,0,156,156,156,156,0,0 },
        { 0,0,0,0,0,49,199,0,0,0,0,111,199,199,199,199,0,162,199,199,199,199,199,199,199,199,199,0,0,199,199,199,0,0,0,0,0,199,199,199,0,0,0,0,0,199,199,199,0,0,0,0,0,199,199,199,0,0,0,0,0,199,199,199,0,0,0,0,0,199,199,199,0,0,0,0,0,199,199,199,0,0,0,0,0,199,199,199,0,0,0,0,0,49,199,0 },
        { 0,0,224,224,224,224,0,0,0,224,224,224,224,224,224,0,0,224,0,0,0,0,224,0,0,97,0,0,0,0,224,0,0,0,0,0,0,0,224,0,0,0,0,0,0,224,224,0,0,0,0,0,224,224,0,0,0,0,0,224,224,0,0,0,0,0,224,224,0,0,0,0,0,126,224,69,0,0,0,0,0,224,224,224,224,224,224,0,0,224,224,224,224,224,224,0 },
        { 0,0,185,185,185,185,0,0,0,185,185,185,185,185,185,0,185,185,0,0,0,0,185,185,0,0,0,0,0,0,185,185,0,0,0,0,0,0,185,185,0,0,0,185,185,185,185,0,0,0,0,185,185,185,185,0,0,0,0,0,0,0,185,185,0,0,0,0,0,0,185,185,185,185,0,0,0,0,185,185,0,185,185,185,185,185,185,0,0,0,185,185,185,185,0,0 },
        { 0,0,0,0,0,255,0,0,0,0,0,0,255,255,0,0,0,0,0,32,255,255,0,0,0,0,0,255,255,255,0,0,0,0,99,255,0,255,0,0,0,0,255,0,0,255,0,0,0,255,255,0,0,255,0,0,0,255,255,255,255,255,255,0,0,255,255,255,255,255,255,0,0,0,0,0,0,255,0,0,0,0,0,0,0,255,0,0,0,0,0,0,0,255,0,0 },
        { 0,69,186,186,186,186,186,0,0,186,186,186,186,186,186,0,0,186,34,0,0,0,0,0,0,186,34,0,0,0,0,0,0,186,34,186,186,162,0,0,0,186,186,186,186,186,186,0,0,0,0,0,0,0,186,186,0,0,0,0,0,0,186,186,0,0,0,0,0,0,186,186,186,186,0,0,0,0,186,186,0,186,186,186,186,186,186,0,0,0,186,186,186,186,0,0 },
        { 0,0,0,166,166,166,0,0,0,0,166,166,166,166,166,0,0,166,166,0,0,0,0,0,166,166,0,0,0,0,0,0,166,166,0,0,0,0,0,0,166,166,166,166,166,166,0,0,166,166,166,166,166,166,166,0,166,166,0,0,0,0,166,166,166,166,0,0,0,0,166,166,166,166,0,0,0,0,166,166,0,166,166,166,166,166,166,0,0,0,166,166,166,166,0,0 },
        { 0,255,255,255,255,255,255,0,0,255,255,255,255,255,255,0,0,0,0,0,0,247,255,0,0,0,0,0,0,255,189,0,0,0,0,0,0,255,0,0,0,0,0,0,255,255,0,0,0,0,0,0,255,56,0,0,0,0,0,209,255,0,0,0,0,0,0,255,255,0,0,0,0,0,0,255,0,0,0,0,0,0,255,255,0,0,0,0,0,0,37,94,0,0,0,0 },
        { 0,0,145,145,145,145,0,0,0,145,145,145,145,145,145,0,145,145,0,0,0,0,145,145,145,145,0,0,0,0,145,145,145,145,0,0,0,0,145,145,0,145,145,145,145,145,145,0,0,145,145,145,145,145,145,0,145,145,0,0,0,0,145,145,145,145,0,0,0,0,145,145,145,145,0,0,0,0,145,145,0,145,145,145,145,145,145,0,0,0,145,145,145,145,0,0 },
        { 0,0,166,166,166,166,0,0,0,166,166,166,166,166,166,0,166,166,0,0,0,0,166,166,166,166,0,0,0,0,166,166,166,166,0,0,0,0,166,166,0,166,166,166,166,166,166,166,0,0,166,166,166,166,166,166,0,0,0,0,0,0,166,166,0,0,0,0,0,0,166,166,0,0,0,0,0,166,166,0,0,166,166,166,166,166,0,0,0,0,166,166,166,0,0,0 }
    },
    {
        { 0,0,39,155,155,84,0,0,0,102,155,155,155,155,148,0,4,155,155,29,6,148,155,50,52,155,125,0,0,66,155,138,101,155,88,0,0,28,155,155,130,155,68,0,0,15,155,155,130,155,68,0,0,15,155,155,110,155,88,0,0,26,155,155,63,155,120,0,0,58,155,129,13,155,155,27,5,147,155,36,0,113,155,155,155,155,148,0,0,0,57,144,155,69,0,0 },
        { 0,0,3,85,108,116,88,60,0,48,99,109,172,120,88,60,36,104,107,182,191,120,88,60,63,122,89,177,191,120,88,60,37,88,61,95,144,120,88,60,0,0,0,89,144,120,88,60,0,0,0,89,144,120,88,60,0,0,0,89,144,120,88,60,0,0,0,89,144,120,88,60,0,0,0,89,144,120,88,60,23,103,103,103,144,191,191,118,20,103,103,103,144,191,191,116 },
        { 0,0,59,177,177,95,0,0,0,168,177,177,177,177,165,3,12,139,92,16,59,177,177,84,35,57,64,0,18,109,177,84,0,0,0,0,25,123,177,84,0,0,0,0,96,177,173,16,0,0,0,37,177,177,68,0,0,0,23,177,177,77,0,0,0,10,177,177,78,0,0,0,1,177,177,89,0,0,0,0,74,177,177,177,177,177,177,151,107,177,177,177,177,177,177,147 },
        { 0,0,72,185,185,83,0,0,0,148,185,185,185,185,173,0,0,147,100,18,47,185,185,13,4,50,92,0,0,185,185,18,0,0,0,3,76,185,177,0,0,33,93,155,185,183,8,0,0,34,93,106,97,182,174,18,0,0,0,1,19,111,185,129,28,62,70,0,0,111,185,155,24,105,93,23,19,185,185,104,37,185,185,185,185,185,177,0,0,39,107,185,171,72,0,0 },
        { 0,0,0,33,111,194,55,0,0,0,3,89,194,194,62,0,0,0,32,149,169,194,62,0,0,1,97,167,160,194,62,0,0,23,171,118,91,194,62,0,0,119,177,30,91,194,62,0,8,194,112,0,91,194,62,0,127,187,99,99,160,194,116,99,136,194,194,194,194,194,194,135,65,65,65,65,114,194,115,23,0,0,0,0,91,194,62,0,0,0,0,0,89,194,59,0 },
        { 21,97,172,172,172,172,163,0,36,120,172,172,172,172,163,0,36,148,124,13,0,0,0,0,36,172,124,0,0,0,0,0,36,172,136,107,106,95,19,0,36,172,172,172,172,172,140,0,11,76,60,17,59,151,172,45,0,0,0,0,4,127,172,110,26,60,54,0,0,145,172,83,31,92,85,18,46,172,171,12,87,172,172,172,172,171,123,0,8,54,115,172,136,33,0,0 },
        { 0,0,5,108,162,116,50,0,0,26,157,162,162,162,141,0,0,152,162,79,17,79,90,0,9,162,151,0,0,60,49,7,57,162,122,11,20,20,4,0,88,162,153,162,162,162,113,1,88,162,162,108,89,162,162,65,67,162,124,0,0,66,162,120,37,162,141,0,0,43,162,136,2,162,162,39,5,119,162,70,0,106,162,162,162,162,156,0,0,0,45,150,162,73,0,0 },
        { 116,222,222,222,222,222,222,179,117,222,222,222,222,222,222,187,0,0,0,0,0,222,222,25,0,0,0,0,70,222,178,0,0,0,0,0,222,222,64,0,0,0,0,78,222,156,0,0,0,0,0,181,222,109,0,0,0,0,28,222,222,30,0,0,0,0,121,222,156,0,0,0,0,0,222,222,89,0,0,0,0,3,222,222,9,0,0,0,0,33,222,206,0,0,0,0 },
        { 0,0,61,146,146,85,3,0,0,139,146,146,146,146,146,2,10,146,146,2,1,136,146,45,29,146,137,0,0,86,146,54,0,146,146,29,18,146,142,7,0,36,146,146,146,146,49,0,0,76,146,146,146,146,139,0,29,146,146,6,9,113,146,112,114,146,68,0,0,32,146,146,90,146,117,1,1,78,146,139,12,146,146,146,146,146,145,12,0,3,76,146,146,90,3,0 },
        { 0,0,73,153,153,66,0,0,0,143,153,153,153,153,126,0,66,153,141,5,18,153,153,23,127,153,64,0,0,97,153,101,117,153,85,0,0,95,153,139,51,153,153,80,84,153,153,153,0,115,153,153,153,120,153,136,0,2,19,25,15,61,153,120,14,49,72,0,0,133,153,63,3,84,72,8,36,153,153,7,0,153,153,153,153,152,72,0,0,44,120,153,111,14,0,0 }
    },
    {
        { 0,0,0,101,110,0,0,0,0,6,173,173,173,173,9,0,0,173,173,52,5,173,173,0,0,173,173,0,0,173,173,0,0,173,173,0,0,173,173,80,86,173,173,0,0,173,173,173,86,173,173,0,0,173,173,173,0,173,173,0,0,173,173,85,0,173,173,0,0,173,173,0,0,173,173,37,3,173,173,0,0,1,173,173,173,173,45,0,0,0,0,97,114,0,0,0 },
        { 0,0,0,0,0,163,163,163,0,0,0,152,163,163,163,163,0,0,163,163,163,163,163,163,85,163,163,163,48,163,163,163,0,0,145,0,86,163,163,163,0,0,0,0,93,163,163,163,0,0,0,0,93,163,163,163,0,0,0,0,93,163,163,163,0,0,0,0,93,163,163,163,0,0,0,0,93,163,163,163,0,0,0,0,93,163,163,163,0,0,0,0,93,163,163,163 },
        { 0,0,0,150,116,0,0,0,0,194,194,194,194,194,194,0,0,194,194,0,121,194,194,0,0,0,0,0,0,194,194,0,0,0,0,0,0,194,194,0,0,0,0,0,194,194,194,0,0,0,0,53,194,194,0,0,0,0,0,194,194,0,0,0,0,0,194,194,0,0,0,0,0,194,194,10,0,0,0,0,116,194,194,194,194,194,194,155,116,194,194,194,194,194,194,155 },
        { 0,0,0,157,113,0,0,0,112,188,188,188,188,188,188,0,0,188,34,0,82,188,188,0,0,0,0,0,0,188,188,0,0,0,0,0,86,188,188,0,0,0,188,188,188,171,0,0,0,0,188,188,188,188,188,0,0,0,0,0,0,188,188,37,0,0,0,0,0,188,188,188,188,147,0,0,174,188,188,0,188,188,188,188,188,188,188,0,0,0,81,185,12,0,0,0 },
        { 0,0,0,0,217,217,0,0,0,0,0,0,217,217,0,0,0,0,0,217,217,217,0,0,0,0,0,217,217,217,0,0,0,0,217,217,217,217,0,0,0,0,217,0,217,217,0,0,0,217,217,0,217,217,0,0,0,217,0,0,217,217,0,0,129,217,217,217,217,217,217,217,0,0,0,0,217,217,0,0,0,0,0,0,217,217,0,0,0,0,0,0,217,217,0,0 },
        { 0,173,173,173,173,173,173,0,0,173,173,173,173,173,173,0,0,173,173,0,0,0,0,0,0,173,173,0,0,0,0,0,0,173,173,173,173,15,0,0,0,173,173,173,173,173,173,0,0,6,0,0,147,173,173,0,0,0,0,0,0,173,173,157,0,0,0,0,0,173,173,64,173,153,0,0,173,173,173,0,173,173,173,173,173,173,88,0,0,0,104,157,0,0,0,0 },
        { 0,0,0,0,50,169,7,0,0,0,175,175,175,175,175,0,0,175,175,175,0,0,0,0,0,175,175,0,0,0,0,0,0,175,175,0,175,175,0,0,6,175,175,175,175,175,175,0,125,175,175,0,0,175,175,0,81,175,175,0,0,175,175,175,0,175,175,0,0,175,175,110,0,175,175,67,0,175,175,0,0,1,175,175,175,175,175,0,0,0,0,53,139,0,0,0 },
        { 129,216,216,216,216,216,216,216,129,216,216,216,216,216,216,216,0,0,0,0,0,216,216,0,0,0,0,0,0,216,216,0,0,0,0,0,216,216,200,0,0,0,0,0,216,216,0,0,0,0,0,78,216,216,0,0,0,0,0,216,216,3,0,0,0,0,0,216,216,0,0,0,0,0,216,216,216,0,0,0,0,0,216,216,0,0,0,0,0,67,216,216,0,0,0,0 },
        { 0,0,0,97,117,0,0,0,0,160,160,160,160,160,160,0,0,160,160,0,0,160,160,0,0,160,160,0,0,160,160,0,0,160,160,152,107,160,160,0,0,0,160,160,160,160,0,0,0,126,160,160,160,160,61,0,0,160,160,0,0,160,160,0,84,160,160,0,0,160,160,160,0,160,160,0,0,160,160,3,0,160,160,160,160,160,160,0,0,0,0,110,121,0,0,0 },
        { 0,0,0,141,53,0,0,0,0,177,177,177,177,177,2,0,0,177,177,0,68,177,177,0,161,177,177,0,0,177,177,0,177,177,177,0,0,177,177,53,0,177,177,0,0,177,177,87,0,177,177,177,177,177,177,0,0,0,120,169,0,177,177,0,0,0,0,0,0,177,177,0,0,0,0,0,177,177,164,0,0,177,177,177,177,177,0,0,0,21,173,42,0,0,0,0 }
    }
};

static int sli_is_valid_speed(int v)
{
    static const int kValid[] = { 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 60, 70, 80, 90, 100, 110, 120, 130 };
    for (size_t i = 0; i < sizeof(kValid) / sizeof(kValid[0]); ++i)
        if (kValid[i] == v)
            return 1;
    return 0;
}

static int sli_is_red(int y, int u, int v)
{
    /* Google Maps thin 2-px red rings get 4:2:0 chroma-blended with the white pill background (v ~ 145..160) */
    return y >= 28 && y <= 222 && v >= 144 && u <= 130 && (v - u) >= 26;
}

static int sli_is_white(int y, int u, int v)
{
    const int du = u - 128, dv = v - 128;
    return y >= 116 && du >= -30 && du <= 30 && dv >= -30 && dv <= 30;
}

/* Bilinear sample of Y plane at 1/16th pixel precision */
static int sli_sample_y(const uint8_t* yp, int ystride, int qx, int qy)
{
    const int ix = qx >> 4, iy = qy >> 4;
    const int fx = qx & 15, fy = qy & 15;
    const int jx = ix + 1 < ystride ? ix + 1 : ix;   // clamp: digit boxes may touch the frame edge
    const int p00 = yp[iy * ystride + ix];
    const int p10 = yp[iy * ystride + jx];
    const int p01 = yp[(iy + 1) * ystride + ix];
    const int p11 = yp[(iy + 1) * ystride + jx];
    const int top = p00 * (16 - fx) + p10 * fx;
    const int bot = p01 * (16 - fx) + p11 * fx;
    return (top * (16 - fy) + bot * fy + 128) >> 8;
}

static void sli_extract_grid(const uint8_t* yp, int ystride, int x0, int y0, int x1, int y1, uint8_t out96[96])
{
    const int bw = x1 - x0 + 1, bh = y1 - y0 + 1;
    int min_v = 255, max_v = 0;
    int raw[96];
    for (int r = 0; r < 12; ++r) {
        const int qy = (y0 << 4) + (r * (bh - 1) * 16) / 11;
        for (int c = 0; c < 8; ++c) {
            const int qx = (x0 << 4) + (c * (bw - 1) * 16) / 7;
            const int yv = sli_sample_y(yp, ystride, qx, qy);
            raw[r * 8 + c] = yv;
            if (yv < min_v) min_v = yv;
            if (yv > max_v) max_v = yv;
        }
    }
    const int span = (max_v - min_v > 0) ? (max_v - min_v) : 1;
    long sum = 0;
    for (int i = 0; i < 96; ++i) {
        int ink = ((max_v - raw[i]) * 255) / span;
        if (ink < 0) ink = 0;
        if (ink > 255) ink = 255;
        out96[i] = (uint8_t)ink;
        sum += ink;
    }
    if (sum > 0) {
        for (int i = 0; i < 96; ++i) {
            long v = ((long)out96[i] * 96L * 85L) / sum;
            if (v > 255) v = 255;
            out96[i] = (uint8_t)v;
        }
    }
}

static int sli_zone_mean(const uint8_t g[96], int r0, int r1, int c0, int c1)
{
    int s = 0, n = 0;
    for (int r = r0; r <= r1; ++r)
        for (int c = c0; c <= c1; ++c) {
            s += g[r * 8 + c];
            ++n;
        }
    return n > 0 ? s / n : 0;
}

/* Classify a tight digit box (x0..x1, y0..y1) into '0'..'9', returning confidence score (0 = rejected) */
static int sli_classify_digit(const uint8_t* yp, int ystride, int w, int h, int x0, int y0, int x1, int y1,
                              int x_aspect_q8, int pos, int nchars, int prev_digit, int* out_digit, int us_mode)
{
    /* Ink-threshold boxes at AA plaque sizes are 5-7 px wide: the anti-aliased edge columns
     * fall under the threshold, and stretching the truncated box over the 8-column template
     * fattens every stroke until 3 and 6 read as 8. One column of margin each side restores
     * the true digit aspect (measured on genuine AA US30/EU60 frames). */
    if (x1 - x0 + 1 <= 7) {
        if (x0 > 0) --x0;
        if (x1 + 2 < w) ++x1;
    }
    const int bw = x1 - x0 + 1, bh = y1 - y0 + 1;
    if (bw < 1 || bh < 5 || x0 < 0 || y0 < 0 || x1 + 1 >= w || y1 + 1 >= h)
        return 0;
    const int vis_aspect_q8 = (bw * x_aspect_q8) / bh;

    uint8_t g[96];
    sli_extract_grid(yp, ystride, x0, y0, x1, y1, g);

    const int up_l = sli_zone_mean(g, 3, 4, 0, 1);
    const int up_r = sli_zone_mean(g, 2, 4, 6, 7);
    const int lo_l = sli_zone_mean(g, 7, 8, 0, 1);
    const int mid = sli_zone_mean(g, 5, 6, 3, 4);
    const int spine1 = sli_zone_mean(g, 3, 8, 3, 5);

    /* 3-digit EU speed limits are 100..140: pos 0 is '1', pos 1 is 0..4, pos 2 is '0' */
    if (nchars == 3 && pos == 0) {
        if (vis_aspect_q8 <= 185) {
            *out_digit = 1;
            return 200;
        }
        return 0;
    }
    if (pos < nchars - 1 && vis_aspect_q8 <= 78 && mid >= 85) {
        *out_digit = 1;
        return 200;
    }

    int best_d = -1, best_dist = 999999;
    for (int d = 0; d <= 9; ++d) {
        if (pos == 0 && d == 0)
            continue;
        if (nchars == 3 && pos == 1 && d > 4)
            continue;
        if (nchars == 3 && pos == 2 && d != 0)
            continue;
        if (nchars == 2 && pos == 1) {
            if (!us_mode && prev_digit >= 5) {
                if (d != 0) continue;   /* EU 50, 60, 70, 80, 90 always end in 0; US 55/65/75 end in 5 */
            } else {
                if (d != 0 && d != 5) continue;   /* 10..45 and US limits end in 0 or 5 */
            }
        }
        if (d == 1 && vis_aspect_q8 > 168)
            continue;
        int pen = 0;
        if (d == 0)
            pen += mid * 16;
        if (d == 1)
            pen += (spine1 < 110 ? (110 - spine1) * 22 : 0) + (vis_aspect_q8 > 120 ? (vis_aspect_q8 - 120) * 18 : 0)
                 + (up_l > 45 ? (up_l - 45) * 14 : 0);   /* a 4's diagonal puts ink upper-left */
        if (d == 3)
            pen += (up_l + lo_l) * 6;   /* small '3' bowls blur ink into the left zones */
        if (d == 5)
            pen += up_r * 12 + lo_l * 6;
        if (d == 6)
            pen += up_r * 14 + (lo_l < 60 ? (60 - lo_l) * 10 : 0);
        if (d == 8)
            pen += (mid < 55 ? (55 - mid) * 14 : 0) + (up_l < 55 ? (55 - up_l) * 14 : 0) + (lo_l < 55 ? (55 - lo_l) * 14 : 0);
        if (d == 9)
            pen += lo_l * 14 + (up_l < 60 ? (60 - up_l) * 10 : 0);

        for (int f = 0; f < 3; ++f) {
            int dist = pen;
            for (int i = 0; i < 96; ++i) {
                const int diff = (int)g[i] - (int)kSliTpl[f][d][i];
                dist += diff < 0 ? -diff : diff;
            }
            if (dist < best_dist) {
                best_dist = dist;
                best_d = d;
            }
        }
    }
    if (best_d < 0 || best_dist > 9400)
        return 0;
    *out_digit = best_d;
    return (9600 - best_dist) / 32;
}

/* Verify a candidate sign centered at (cx, cy) with radii (rx, ry) and read its 2-3 digit speed limit */
static int sli_read_circle(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp, int uvstride,
                           int w, int h, int cx, int cy, int rx, int ry, int x_aspect_q8, int* out_conf)
{
    if (cx - rx < 2 || cx + rx >= w - 2 || cy - ry < 2 || cy + ry >= h - 1 || rx > 64 || ry > 64)
        return 0;

    /* 1. Verify concentric red ring across 16 angles (check r * 0.82..1.00 for thin Maps rings) and non-red outer surround (r * 1.24) */
    int red_hits = 0, outer_red = 0;
    for (int a = 0; a < 16; ++a) {
        int hit = 0;
        for (int rf = 82; rf <= 100 && !hit; rf += 4) {
            const int px = cx + (kSliCos16[a] * rx * rf) / (1024 * 100);
            const int py = cy + (kSliSin16[a] * ry * rf) / (1024 * 100);
            const int yv = yp[py * ystride + px];
            const int uv = up[(py >> 1) * uvstride + (px >> 1)];
            const int vv = vp[(py >> 1) * uvstride + (px >> 1)];
            if (sli_is_red(yv, uv, vv))
                hit = 1;
        }
        red_hits += hit;
        const int ox = cx + (kSliCos16[a] * rx * 124) / (1024 * 100);
        const int oy = cy + (kSliSin16[a] * ry * 124) / (1024 * 100);
        if (ox >= 0 && ox < w && oy >= 0 && oy < h) {
            const int yv = yp[oy * ystride + ox];
            const int uv = up[(oy >> 1) * uvstride + (ox >> 1)];
            const int vv = vp[(oy >> 1) * uvstride + (ox >> 1)];
            if (sli_is_red(yv, uv, vv))
                ++outer_red;
        }
    }
    if (red_hits < 11 || outer_red > 5)
        return 0;

    /* 2. Inspect interior disc (|dx|/rx <= 0.68, |dy|/ry <= 0.68): must be white background + dark ink only */
    const int check_x0 = cx - (rx * 68) / 100, check_x1 = cx + (rx * 68) / 100;
    const int check_y0 = cy - (ry * 68) / 100, check_y1 = cy + (ry * 68) / 100;
    int total_px = 0, white_px = 0, white_sum = 0, red_in = 0, min_y = 255;
    for (int y = check_y0; y <= check_y1; ++y) {
        const int dy_n = ((y - cy) * 100) / ry;
        for (int x = check_x0; x <= check_x1; ++x) {
            const int dx_n = ((x - cx) * 100) / rx;
            if (dx_n * dx_n + dy_n * dy_n > 4624)
                continue;
            ++total_px;
            const int yv = yp[y * ystride + x];
            const int uv = up[(y >> 1) * uvstride + (x >> 1)];
            const int vv = vp[(y >> 1) * uvstride + (x >> 1)];
            if (yv < min_y)
                min_y = yv;
            if (sli_is_white(yv, uv, vv)) {
                ++white_px;
                white_sum += yv;
            } else if (sli_is_red(yv, uv, vv))
                ++red_in;
        }
    }
    /* Interior disc is white with dark digits: genuine signs measure 84-85% white
     * inside 0.68r. A red map pin with a white glyph measures ~60% (the glyph is
     * not a white disc) and read as a false limit at AA stream scale. */
    if (total_px < 40 || white_px * 100 < total_px * 62 || red_in * 100 > total_px * 6)
        return 0;
    const int white_mean = white_sum / (white_px > 0 ? white_px : 1);
    if (white_mean - min_y < 50)
        return 0;
    /* Below the midpoint: at small sign sizes the anti-aliased halo between two digits is
     * mid-grey, and a midpoint threshold bridges the digits into one ink cluster. */
    const int thresh = min_y + ((white_mean - min_y) * 40) / 100;
    const int white_floor = white_mean - 28 > 108 ? white_mean - 28 : 108;

    /* 3. Row-by-row inward white-disc scan across the digit band [cy - 0.54*ry .. cy + 0.54*ry] */
    const int ix0 = cx - rx, ix1 = cx + rx;
    const int dy0 = cy - (ry * 54) / 100, dy1 = cy + (ry * 54) / 100;
    const int span_w = ix1 - ix0 + 1, band_h = dy1 - dy0 + 1;
    if (span_w > 128 || band_h > 80 || band_h < 6)
        return 0;

    uint8_t mask[80][130];
    int col_hits[130];
    memset(mask, 0, sizeof(mask));
    memset(col_hits, 0, sizeof(col_hits));

    for (int y = dy0; y <= dy1; ++y) {
        int wl = ix0;
        while (wl < cx && yp[y * ystride + wl] < white_floor)
            ++wl;
        int wr = ix1;
        while (wr > cx && yp[y * ystride + wr] < white_floor)
            --wr;
        /* Step 1 px inside the white disc to clear any anti-aliased inner red rim, and never
         * reach the ring itself: on a white-map side the row scan otherwise runs through the
         * ring and its columns segment as a tall false digit. Digits live inside 0.70 rx. */
        wl += 1;
        wr -= 1;
        if (wl < cx - (rx * 70) / 100) wl = cx - (rx * 70) / 100;
        if (wr > cx + (rx * 70) / 100) wr = cx + (rx * 70) / 100;
        if (wl >= wr)
            continue;
        for (int x = wl; x <= wr; ++x) {
            if (yp[y * ystride + x] < thresh) {
                mask[y - dy0][x - ix0] = 1;
                ++col_hits[x - ix0];
            }
        }
    }

    /* 4. Segment horizontal columns into digit boxes, merge '1' serif beak, and split touching pairs */
    int bx0[8], bx1[8], by0[8], by1[8], nbox = 0;
    int in_box = 0;
    for (int i = 0; i <= span_w; ++i) {
        if (col_hits[i] > 0 && !in_box) {
            if (nbox < 8)
                bx0[nbox] = ix0 + i;
            in_box = 1;
        } else if (col_hits[i] == 0 && in_box) {
            in_box = 0;
            if (nbox >= 8)
                break;
            bx1[nbox] = ix0 + i - 1;
            int t0 = dy1, t1 = dy0;
            for (int y = dy0; y <= dy1; ++y)
                for (int xx = bx0[nbox]; xx <= bx1[nbox]; ++xx)
                    if (mask[y - dy0][xx - ix0]) {
                        if (y < t0) t0 = y;
                        if (y > t1) t1 = y;
                    }
            if (t1 >= t0) {
                by0[nbox] = t0;
                by1[nbox] = t1;
                ++nbox;
            }
        }
    }

    int mbox = 0;
    for (int i = 0; i < nbox; ++i) {
        const int hi = by1[i] - by0[i] + 1;
        if (i + 1 < nbox && bx0[i + 1] - bx1[i] <= 2) {
            const int comb_w = bx1[i + 1] - bx0[i] + 1;
            const int hnext = by1[i + 1] - by0[i + 1] + 1;
            const int max_h = hi > hnext ? hi : hnext;
            if (max_h >= 5 && (comb_w * x_aspect_q8) / max_h <= 122) {
                bx0[i + 1] = bx0[i];
                if (by0[i] < by0[i + 1]) by0[i + 1] = by0[i];
                if (by1[i] > by1[i + 1]) by1[i + 1] = by1[i];
                continue;
            }
        }
        if (hi < (band_h * 38) / 100)
            continue;
        bx0[mbox] = bx0[i];
        bx1[mbox] = bx1[i];
        by0[mbox] = by0[i];
        by1[mbox] = by1[i];
        ++mbox;
    }
    nbox = mbox;

    for (int i = 0; i < nbox && nbox < 3; ++i) {
        const int bwi = bx1[i] - bx0[i] + 1, bhi = by1[i] - by0[i] + 1;
        const int thresh_asp = (nbox == 1) ? 225 : 205;
        if (bhi >= 5 && bwi >= 5 && (bwi * x_aspect_q8) / bhi >= thresh_asp) {
            /* Two touching digits have similar widths; the thinnest column of the pair is a
             * digit stroke, not the boundary, so search only the middle of the box. */
            int s0 = bx0[i] + (bwi * 36) / 100;
            int s1 = bx0[i] + (bwi * 64) / 100;
            if (s0 <= bx0[i]) s0 = bx0[i] + 1;
            if (s1 >= bx1[i]) s1 = bx1[i] - 1;
            /* Equal-width prior dominates: the emptiest column of a touching pair at small
             * sizes is inside the second digit (between its strokes), not between digits. */
            const int mid_x = (bx0[i] + bx1[i]) / 2;
            int best_x = mid_x, best_score = 999999;
            for (int xx = s0; xx <= s1; ++xx) {
                const int score = col_hits[xx - ix0] * 2 + abs(xx - mid_x) * 6;
                if (score < best_score) {
                    best_score = score;
                    best_x = xx;
                }
            }
            for (int k = nbox; k > i + 1; --k) {
                bx0[k] = bx0[k - 1];
                bx1[k] = bx1[k - 1];
                by0[k] = by0[k - 1];
                by1[k] = by1[k - 1];
            }
            bx0[i + 1] = best_x + 1;
            bx1[i + 1] = bx1[i];
            by0[i + 1] = by0[i];
            by1[i + 1] = by1[i];
            bx1[i] = best_x;
            ++nbox;
        }
    }

    if (nbox != 2 && nbox != 3)
        return 0;

    for (int i = 0; i < nbox; ++i) {
        int t0 = dy1, t1 = dy0;
        for (int y = dy0; y <= dy1; ++y)
            for (int xx = bx0[i]; xx <= bx1[i]; ++xx)
                if (mask[y - dy0][xx - ix0]) {
                    if (y < t0) t0 = y;
                    if (y > t1) t1 = y;
                }
        if (t1 >= t0) {
            by0[i] = t0;
            by1[i] = t1;
        }
    }
    /* Reject a stray left-rim speck masquerading as a leading '1' (which turned 40/60/70 into 140) */
    if (nbox == 3) {
        const int h0 = by1[0] - by0[0] + 1;
        const int h1 = by1[1] - by0[1] + 1;
        const int h2 = by1[2] - by0[2] + 1;
        const int hmax = h1 > h2 ? h1 : h2;
        if ((bx1[0] - bx0[0] + 1) * x_aspect_q8 <= h0 * 140 &&
            (h0 * 100 < hmax * 72 || bx0[0] <= ix0 + 2)) {
            bx0[0] = bx0[1]; bx1[0] = bx1[1]; by0[0] = by0[1]; by1[0] = by1[1];
            bx0[1] = bx0[2]; bx1[1] = bx1[2]; by0[1] = by0[2]; by1[1] = by1[2];
            nbox = 2;
        }
    }

    /* Digits on one sign share a height and sit centred in the disc. A tall ring/speedo edge
     * column beside a short digit fragment read a real 50 as 10; reject that geometry outright
     * instead of publishing the misread. */
    {
        int hmin = band_h, hmax = 0;
        for (int i = 0; i < nbox; ++i) {
            const int bh_i = by1[i] - by0[i] + 1;
            if (bh_i < hmin) hmin = bh_i;
            if (bh_i > hmax) hmax = bh_i;
        }
        if (hmax < (ry * 34) / 100 || hmin * 100 < hmax * 62)
            return 0;
        const int cluster_cx = (bx0[0] + bx1[nbox - 1]) / 2;
        if (abs(cluster_cx - cx) > (rx * 38) / 100 + 2)
            return 0;
    }
    /* Touching digits have no ink-free boundary column at small sizes, so the split point is
     * uncertain by a few pixels and one pixel of the neighbour's stroke flips 5 to 9. Try the
     * boundary shifts and keep the reading the digit classifier itself scores best. */
    int best_value = 0, best_score = -1;
    const int shift_max = (nbox == 2 && bx0[1] - bx1[0] <= 3) ? 3 : 0;
    for (int shift = -shift_max; shift <= shift_max; ++shift) {
        int value = 0, score_sum = 0, prev_d = 0, ok = 1;
        for (int i = 0; i < nbox; ++i) {
            int d = 0;
            const int x0_i = bx0[i] + (i == 1 ? shift : 0);
            const int x1_i = bx1[i] + (i == 0 && nbox == 2 ? shift : 0);
            if (x1_i - x0_i < 2) { ok = 0; break; }
            const int sc = sli_classify_digit(yp, ystride, w, h, x0_i, by0[i], x1_i, by1[i],
                                              x_aspect_q8, i, nbox, prev_d, &d, 0);
            if (sc <= 0) { ok = 0; break; }
            value = value * 10 + d;
            prev_d = d;
            score_sum += sc;
        }
        if (ok && sli_is_valid_speed(value) && score_sum - abs(shift) * 4 > best_score) {
            best_score = score_sum - abs(shift) * 4;
            best_value = value;
        }
    }
    if (!best_value)
        return 0;
    *out_conf = (best_score / nbox) + red_hits * 2 + ry / 2;
    return best_value;
}

/* Alert classes written to the state file (alert=N), shared with hud_settings.hpp in nbt_cluster. */
enum { SLI_ALERT_NONE = 0, SLI_ALERT_POLICE = 1, SLI_ALERT_RADAR = 2,
       SLI_ALERT_CONSTRUCTION = 3, SLI_ALERT_CLOSED_LANE = 4 };

static int sli_is_valid_mph(int v)
{
    static const int kValid[] = { 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85 };
    for (size_t i = 0; i < sizeof(kValid) / sizeof(kValid[0]); ++i)
        if (kValid[i] == v)
            return 1;
    return 0;
}

/* ---- connected components over colour classes ----
 * Real Waze alert artwork is not a top-left amber badge: police is a blue disc with a face,
 * radar a blue disc with a yellow camera, construction a yellow hard-hat disc, closed lane a
 * red/white barricade, and they appear as map pins and card icons anywhere in the frame. Colour
 * counts over a fixed banner cannot separate those from the blue route line, app-rail icons, or
 * the orange report button, so classification runs on compact connected components with shape
 * gates (fill, corners, row profile) plus interior evidence (face, camera, stripes, dark outline).
 * One run-length labelling pass over mutually exclusive colour classes feeds alert classification,
 * US plaque candidates (white interiors) and EU ring candidates (red annuli). */
enum { SLI_CLS_NONE = 0, SLI_CLS_BLUE = 1, SLI_CLS_YELLOW = 2, SLI_CLS_ORANGE = 3,
       SLI_CLS_RED = 4, SLI_CLS_WHITE = 5, SLI_CLS_GREEN = 6 };

static int sli_pixel_class(int y, int u, int v)
{
    if (u >= 152 && v <= 118 && (u - v) >= 48 && y >= 36 && y <= 218)
        return SLI_CLS_BLUE;
    /* Waze speed-camera alert card green (old AA card measures Y~142 U~139 V~39).
     * Very low V separates it from map park green and the cyan route line (V~85+);
     * only a large filled rectangle of it classifies, so a green app icon cannot. */
    if (y >= 82 && v <= 80 && u >= 102 && u <= 178 && (u - v) >= 42)
        return SLI_CLS_GREEN;
    /* Bright yellow, plus dim photo yellow (AA hard hat measures Y~110 U~85 V~150).
     * The dim regime is capped in Y and V so skin faces and orange-red pins, which the
     * wider gate reclassified out of the red class, stay red. */
    if ((y >= 142 && v >= 136 && v <= 186 && u <= 80 && (v - u) >= 62) ||
        (y >= 100 && y <= 145 && v >= 132 && v <= 175 && u <= 98 && (v - u) >= 44))
        return SLI_CLS_YELLOW;
    if (y >= 96 && y <= 228 && v > 186 && u <= 102 && (v - u) >= 78)
        return SLI_CLS_ORANGE;
    if (sli_is_red(y, u, v))
        return SLI_CLS_RED;
    if (sli_is_white(y, u, v))
        return SLI_CLS_WHITE;
    return SLI_CLS_NONE;
}

/* Absolute pixel caps assumed a 480-row frame; express them against the analysed height so
 * a shorter AA frame (or a taller one, capped at 480 rows) keeps the same relative gates. */
static int sli_cap(int h, int pct, int floor_)
{
    const int c = h * pct / 100;
    return c > floor_ ? c : floor_;
}

#define SLI_MAX_RUNS 16000
#define SLI_MAX_COMPS 2048
typedef struct { int16_t x0, x1, y; uint8_t cls; int parent; } SliRun;
typedef struct { uint8_t cls; int16_t x0, y0, x1, y1; int area; } SliComp;
static SliRun g_sli_runs[SLI_MAX_RUNS];
static int g_sli_run_comp[SLI_MAX_RUNS];
static SliComp g_sli_comps[SLI_MAX_COMPS];
static int g_sli_comp_truncated;   /* labelling hit a cap: components are incomplete */

static int sli_run_find(int i)
{
    int root = i;
    while (g_sli_runs[root].parent != root)
        root = g_sli_runs[root].parent;
    while (g_sli_runs[i].parent != root) {
        const int next = g_sli_runs[i].parent;
        g_sli_runs[i].parent = root;
        i = next;
    }
    return root;
}

static int sli_components(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp,
                          int uvstride, int w, int h)
{
    int nruns = 0, prev_start = 0, prev_count = 0;
    g_sli_comp_truncated = 0;
    for (int y = 0; y < h; ++y) {
        const int row_start = nruns;
        int x = 0;
        while (x < w) {
            const int cls = sli_pixel_class(yp[y * ystride + x],
                                            up[(y >> 1) * uvstride + (x >> 1)],
                                            vp[(y >> 1) * uvstride + (x >> 1)]);
            if (cls == SLI_CLS_NONE) { ++x; continue; }
            const int x0 = x;
            while (x < w && sli_pixel_class(yp[y * ystride + x],
                                            up[(y >> 1) * uvstride + (x >> 1)],
                                            vp[(y >> 1) * uvstride + (x >> 1)]) == cls)
                ++x;
            if (nruns >= SLI_MAX_RUNS) {
                g_sli_comp_truncated = 1;
                break;
            }
            SliRun* r = &g_sli_runs[nruns];
            r->x0 = (int16_t)x0;
            r->x1 = (int16_t)(x - 1);
            r->y = (int16_t)y;
            r->cls = (uint8_t)cls;
            r->parent = nruns;
            /* union with overlapping previous-row runs of the same class (8-connectivity) */
            for (int j = prev_start; j < prev_start + prev_count; ++j) {
                SliRun* q = &g_sli_runs[j];
                if (q->cls != cls || q->x1 < x0 - 1 || q->x0 > x)
                    continue;
                const int ra = sli_run_find(nruns), rb = sli_run_find(j);
                if (ra != rb)
                    g_sli_runs[rb].parent = ra;
            }
            ++nruns;
        }
        prev_start = row_start;
        prev_count = nruns - row_start;
        if (nruns >= SLI_MAX_RUNS) {
            g_sli_comp_truncated = 1;
            break;   /* pathological noise: never overrun; alert classification is suppressed
                      * on a truncated labelling (measured real AA frames peak at ~7.5k runs
                      * and ~0.9k raw components, under half of either cap) */
        }
    }
    for (int i = 0; i < nruns; ++i)
        g_sli_run_comp[i] = -1;
    int ncomp = 0;
    for (int i = 0; i < nruns; ++i) {
        const int root = sli_run_find(i);
        int ci = g_sli_run_comp[root];
        if (ci < 0) {
            if (ncomp >= SLI_MAX_COMPS) {
                g_sli_comp_truncated = 1;
                continue;
            }
            ci = ncomp++;
            g_sli_run_comp[root] = ci;
            g_sli_comps[ci].cls = g_sli_runs[i].cls;
            g_sli_comps[ci].x0 = g_sli_runs[i].x0;
            g_sli_comps[ci].x1 = g_sli_runs[i].x1;
            g_sli_comps[ci].y0 = g_sli_runs[i].y;
            g_sli_comps[ci].y1 = g_sli_runs[i].y;
            g_sli_comps[ci].area = 0;
        }
        SliComp* c = &g_sli_comps[ci];
        if (g_sli_runs[i].x0 < c->x0) c->x0 = g_sli_runs[i].x0;
        if (g_sli_runs[i].x1 > c->x1) c->x1 = g_sli_runs[i].x1;
        if (g_sli_runs[i].y > c->y1) c->y1 = g_sli_runs[i].y;
        c->area += g_sli_runs[i].x1 - g_sli_runs[i].x0 + 1;
    }
    /* keep only components that can be a sign interior or an alert icon */
    int kept = 0;
    for (int i = 0; i < ncomp; ++i) {
        const SliComp c = g_sli_comps[i];
        const int bw = c.x1 - c.x0 + 1, bh = c.y1 - c.y0 + 1;
        int keep;
        if (c.cls == SLI_CLS_WHITE)
            keep = bw >= 13 && bw <= sli_cap(h, 34, 90) && bh >= 13 &&
                   bh <= sli_cap(h, 36, 96) && c.area >= 100;
        else if (c.cls == SLI_CLS_GREEN || c.cls == SLI_CLS_BLUE)
            /* alert cards are large rectangles (green speed-camera card, cyan police
             * card), far bigger than an icon; keep them alongside icon-sized comps */
            keep = (bw >= 7 && bw <= sli_cap(h, 34, 90) && bh >= 7 &&
                    bh <= sli_cap(h, 34, 90) && c.area >= 28) ||
                   (bw >= 90 && bw <= 760 && bh >= 50 && bh <= 320 && c.area >= 2500);
        else
            keep = bw >= 7 && bw <= sli_cap(h, 34, 90) && bh >= 7 &&
                   bh <= sli_cap(h, 34, 90) && c.area >= 28;
        if (keep)
            g_sli_comps[kept++] = c;
    }
    return kept;
}

/* Interior/shape evidence for one component, all as percentages of its bounding box. */
typedef struct {
    int fill, corner, white_in, dark_in, red_in, white_edge, rows_white_majority, white_box;
    int profile20, profile80, below_red, stripe_rows;
    int red_rows, red_cx, red_cy;
} SliCompStats;

static void sli_comp_stats(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp,
                           int uvstride, int w, int h, const SliComp* c, SliCompStats* st)
{
    const int bw = c->x1 - c->x0 + 1, bh = c->y1 - c->y0 + 1;
    const int chw = bw * 22 / 100 > 2 ? bw * 22 / 100 : 2;
    const int chh = bh * 22 / 100 > 2 ? bh * 22 / 100 : 2;
    const int ew = bw * 18 / 100 > 2 ? bw * 18 / 100 : 2;
    int corner_hit = 0, corner_tot = 0, white = 0, dark = 0, red = 0, ellipse_tot = 0;
    int white_box_count = 0;
    int edge_white = 0, edge_tot = 0, rows_majority = 0, stripe_rows = 0;
    int red_rows = 0, red_n = 0;
    long red_sx = 0, red_sy = 0;
    int prof[3] = { 0, 0, 0 };
    for (int y = c->y0; y <= c->y1; ++y) {
        int row_white = 0, row_red = 0;
        for (int x = c->x0; x <= c->x1; ++x) {
            const int yv = yp[y * ystride + x];
            const int cls = sli_pixel_class(yv, up[(y >> 1) * uvstride + (x >> 1)],
                                            vp[(y >> 1) * uvstride + (x >> 1)]);
            if (cls == SLI_CLS_WHITE) { ++row_white; ++white_box_count; }
            if (cls == SLI_CLS_RED) {
                ++row_red;
                ++red_n;
                red_sx += x - c->x0;
                red_sy += y - c->y0;
            }
            {
                const int dxn = (2 * x - c->x0 - c->x1) * 100 / bw;
                const int dyn = (2 * y - c->y0 - c->y1) * 100 / bh;
                if (dxn * dxn + dyn * dyn <= 8500) {
                    ++ellipse_tot;
                    if (cls == SLI_CLS_WHITE) ++white;
                    if (cls == SLI_CLS_RED) ++red;
                    if (yv < 72) ++dark;
                }
            }
            const int in_corner = (x - c->x0 < chw || c->x1 - x < chw) &&
                                  (y - c->y0 < chh || c->y1 - y < chh);
            if (in_corner) {
                ++corner_tot;
                if (cls == c->cls) ++corner_hit;
            }
            if (x - c->x0 < ew || c->x1 - x < ew) {
                ++edge_tot;
                if (cls == SLI_CLS_WHITE) ++edge_white;
            }
            if (cls == c->cls) {
                if (abs(y - (c->y0 + bh / 5)) <= 1) ++prof[0];
                if (abs(y - (c->y1 - bh / 5)) <= 1) ++prof[2];
            }
        }
        if (row_white * 2 >= bw)
            ++rows_majority;
        /* a barricade stripe row is mostly white with red posts/stripes in the same row;
         * white background above a red car or between map pins has no red in the row */
        if (row_white * 100 >= bw * 55 && row_red * 100 >= bw * 8)
            ++stripe_rows;
        /* a barricade's red stripes span the full width; a round map pin's red
         * rows are chords, and its white glyph breaks the middle rows */
        if (row_red * 100 >= bw * 65)
            ++red_rows;
    }
    const int box = bw * bh;
    st->fill = c->area * 100 / box;
    st->corner = corner_tot ? corner_hit * 100 / corner_tot : 100;
    st->white_in = ellipse_tot ? white * 100 / ellipse_tot : 0;
    st->white_box = white_box_count * 100 / box;
    st->dark_in = ellipse_tot ? dark * 100 / ellipse_tot : 0;
    st->red_in = ellipse_tot ? red * 100 / ellipse_tot : 0;
    st->white_edge = edge_tot ? edge_white * 100 / edge_tot : 0;
    st->rows_white_majority = rows_majority * 100 / bh;
    st->stripe_rows = stripe_rows * 100 / bh;
    st->profile20 = prof[0] * 100 / (bw * 3);
    st->profile80 = prof[2] * 100 / (bw * 3);
    st->red_rows = red_rows * 100 / bh;
    st->red_cx = red_n ? (int)(red_sx * 100 / ((long)red_n * bw)) : -1;
    st->red_cy = red_n ? (int)(red_sy * 100 / ((long)red_n * bh)) : -1;
    /* strip below the component: a police cap has the officer's face under it */
    int below_red = 0, below_tot = 0;
    const int by1 = c->y1 + (bh / 2 > 3 ? bh / 2 : 3);
    for (int y = c->y1 + 1; y <= by1 && y < h; ++y)
        for (int x = c->x0 + bw / 5; x <= c->x1 - bw / 5 && x < w; ++x) {
            ++below_tot;
            if (sli_pixel_class(yp[y * ystride + x], up[(y >> 1) * uvstride + (x >> 1)],
                                vp[(y >> 1) * uvstride + (x >> 1)]) == SLI_CLS_RED)
                ++below_red;
        }
    st->below_red = below_tot ? below_red * 100 / below_tot : 0;
}

/* Classify the strongest alert icon in the frame. Scores favour large, well-shaped icons, so a
 * card icon beats a map pin and a police/radar pin beats a construction pin of the same size.
 * The sign box is excluded so a red ring or plaque border cannot classify as an alert. */
static int sli_classify_alert(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp,
                              int uvstride, int w, int h, int x_aspect_q8, int ncomp,
                              int sign_x0, int sign_y0, int sign_x1, int sign_y1, int* out_score)
{
    int best = SLI_ALERT_NONE, best_score = 0;
    for (int i = 0; i < ncomp; ++i) {
        const SliComp* c = &g_sli_comps[i];
        const int bw = c->x1 - c->x0 + 1, bh = c->y1 - c->y0 + 1;
        const int cx = (c->x0 + c->x1) / 2, cy = (c->y0 + c->y1) / 2;
        if (sign_x1 >= sign_x0 && cx >= sign_x0 - 4 && cx <= sign_x1 + 4 &&
            cy >= sign_y0 - 4 && cy <= sign_y1 + 4)
            continue;
        /* An icon-sized component flush with the frame edge is a clipped pin, a
         * bezel button or glare, not a whole alert icon; a clipped pin re-enters
         * the frame on a later pass. Alert cards are exempt (split-pane layout). */
        if (bw <= 160 && bh <= 160 &&
            (c->x0 <= 2 || c->y0 <= 2 || c->x1 >= w - 3 || c->y1 >= h - 3))
            continue;
        const int vasp = (bw * x_aspect_q8) / bh;   /* 256 = visually square */
        SliCompStats st;
        int cls = SLI_ALERT_NONE, score = 0;
        const int disc = bw >= 13 && bw <= sli_cap(h, 26, 72) && bh >= 13 &&
                         bh <= sli_cap(h, 26, 72) &&
                         vasp >= 185 && vasp <= 355;
        if (c->cls == SLI_CLS_GREEN && bw >= sli_cap(h, 28, 80) && bw <= w * 58 / 100 &&
            bh >= sli_cap(h, 15, 44) && bh <= h * 58 / 100 && vasp >= 300 && vasp <= 900) {
            /* Speed-camera alert card (old AA): a large filled green rectangle with
             * the camera icon and text as holes. Park green on the map is an irregular
             * blob (corners empty, rows uneven); a green app icon is far smaller.
             * The card is the current alert, so it outscores map pins. */
            sli_comp_stats(yp, ystride, up, vp, uvstride, w, h, c, &st);
            /* profiles are lower than a solid rectangle: icon/text holes cross the
             * 20% row and the white dismiss button plus card perspective narrow the
             * 80% row (real card measured 86/51, synthetic text row 51/60) */
            if (st.fill >= 52 && st.corner >= 42 &&
                st.profile20 >= 48 && st.profile80 >= 45) {
                cls = SLI_ALERT_RADAR;
                score = 122 + (c->area > 6000 ? 6000 : c->area) / 60;
            }
        } else if (c->cls == SLI_CLS_BLUE && disc) {
            sli_comp_stats(yp, ystride, up, vp, uvstride, w, h, c, &st);
            if (st.fill < 34 || st.fill > 84 || st.corner > 40 ||
                st.profile20 < 30 || st.profile80 < 30 || st.white_in > 26)
                continue;
            /* yellow camera centred inside the blue disc: radar, not police */
            int camera = 0;
            for (int j = 0; j < ncomp; ++j) {
                const SliComp* yc = &g_sli_comps[j];
                if (yc->cls != SLI_CLS_YELLOW && yc->cls != SLI_CLS_ORANGE)
                    continue;
                const int ycx = (yc->x0 + yc->x1) / 2, ycy = (yc->y0 + yc->y1) / 2;
                if (ycx > c->x0 + bw / 6 && ycx < c->x1 - bw / 6 &&
                    ycy > c->y0 + bh / 6 && ycy < c->y1 - bh / 6 &&
                    yc->area * 100 >= c->area * 5)
                    camera = 1;
            }
            if (camera) {
                cls = SLI_ALERT_RADAR;
                score = 112 + (c->area > 2500 ? 2500 : c->area) / 25;
            } else if (st.red_in >= 3 && st.red_cx >= 28 && st.red_cx <= 72 &&
                       st.red_cy >= 30 && st.red_cy <= 82) {
                /* face centred inside the disc. A solid blue disc alone is an app-rail
                 * icon, a chat or thumbs-up button, or the location dot: no solid-disc
                 * fallback. Red at the disc edge is the orange report button or a
                 * traffic pin overlapping a blue route segment, not a face. */
                cls = SLI_ALERT_POLICE;
                score = 106 + (c->area > 2500 ? 2500 : c->area) / 25;
            }
        } else if (c->cls == SLI_CLS_BLUE && bw >= 18 && bw <= sli_cap(h, 20, 56) &&
                   bh >= 11 && bh <= sli_cap(h, 11, 30) &&
                   vasp >= 360 && vasp <= 780) {
            /* police cap on an alert card: wide blue cap, officer's face below it. Road-name
             * pills have white text inside and no face below. Face evidence is skin-red
             * below the cap, or the cap sitting inside the large cyan police card itself
             * when glare washes the skin out (a report-menu police icon sits on a white
             * menu, a road pill on the map: neither is inside a filled blue rectangle).
             * Dark pixels below alone are not evidence: menu labels and button text
             * measure darker below than a washed-out face. */
            sli_comp_stats(yp, ystride, up, vp, uvstride, w, h, c, &st);
            int in_blue_card = 0;
            for (int j = 0; j < ncomp && !in_blue_card; ++j) {
                const SliComp* bc = &g_sli_comps[j];
                if (bc->cls != SLI_CLS_BLUE || j == i)
                    continue;
                if (bc->x1 - bc->x0 + 1 < 130 || bc->y1 - bc->y0 + 1 < 70 ||
                    cx <= bc->x0 || cx >= bc->x1 || cy <= bc->y0 || cy >= bc->y1)
                    continue;
                SliCompStats bst;
                sli_comp_stats(yp, ystride, up, vp, uvstride, w, h, bc, &bst);
                /* filled rectangle card (measured fill 63, corner 39, profile
                 * 90/29: the white button and slanted bottom narrow the 80% row);
                 * blue map areas measure fill ~45, corner ~34, profile ~41 */
                if (bst.fill >= 52 && bst.corner >= 35 &&
                    bst.profile20 >= 60 && bst.profile80 >= 25)
                    in_blue_card = 1;
            }
            if (st.fill >= 56 && st.white_in <= 13 && st.corner <= 62 &&
                (st.below_red >= 4 || in_blue_card)) {
                cls = SLI_ALERT_POLICE;
                score = 96 + (c->area > 1500 ? 1500 : c->area) / 30;
            }
        } else if ((c->cls == SLI_CLS_YELLOW || c->cls == SLI_CLS_ORANGE) && disc) {
            /* a yellow camera inside a blue disc was handled as radar; do not also call it
             * construction */
            int inside_blue = 0;
            for (int j = 0; j < ncomp; ++j) {
                const SliComp* bc = &g_sli_comps[j];
                if (bc->cls != SLI_CLS_BLUE)
                    continue;
                if (cx > bc->x0 && cx < bc->x1 && cy > bc->y0 && cy < bc->y1 &&
                    bc->x1 - bc->x0 > bw && bc->y1 - bc->y0 > bh)
                    inside_blue = 1;
            }
            if (inside_blue)
                continue;
            sli_comp_stats(yp, ystride, up, vp, uvstride, w, h, c, &st);
            /* disc row profile rejects the yellow hazard triangle (narrow top, wide base) */
            if (st.fill < 34 || st.fill > 84 || st.corner > 42 ||
                st.profile20 < 40 || st.profile80 < 36)
                continue;
            /* No solid-amber radar fallback: radar requires a camera (yellow camera inside
             * a blue disc, above). A plain amber disc is a hazard pin or report button. */
            if (((st.dark_in >= 4 && bh >= 14) ||
                 (c->cls == SLI_CLS_YELLOW && st.red_in >= 8 && bh >= 18 &&
                  st.white_in <= 6)) &&
                st.fill <= 68) {
                /* hard-hat outline / construction stripes. The orange report button has a
                 * white pin inside and almost no dark, so it stays unclassified; in a
                 * photo it can shade yellow/red, but the white pin still gives it away. */
                cls = SLI_ALERT_CONSTRUCTION;
                score = 100 + (c->area > 2500 ? 2500 : c->area) / 25;
            }
        } else if ((c->cls == SLI_CLS_YELLOW || c->cls == SLI_CLS_ORANGE) &&
                   bw >= 18 && bw <= sli_cap(h, 20, 56) && bh >= 9 &&
                   bh <= sli_cap(h, 11, 30) && vasp >= 380 && vasp <= 780) {
            /* Hard hat on an alert card: wide yellow dome and brim over the face, not a disc
             * (AA card icon measures 20x10, fill 59, profile 36/96, dark outline inside).
             * A yellow road segment is a rectangle (corners full); a hazard triangle is
             * near-square at card size and has no dark outline band. */
            int inside_blue = 0;
            for (int j = 0; j < ncomp; ++j) {
                const SliComp* bc = &g_sli_comps[j];
                if (bc->cls == SLI_CLS_BLUE && cx > bc->x0 && cx < bc->x1 &&
                    cy > bc->y0 && cy < bc->y1 && bc->x1 - bc->x0 > bw &&
                    bc->y1 - bc->y0 > bh)
                    inside_blue = 1;
            }
            if (!inside_blue) {
                sli_comp_stats(yp, ystride, up, vp, uvstride, w, h, c, &st);
                if (st.fill >= 45 && st.fill <= 75 && st.corner <= 58 &&
                    st.profile80 >= 65 && st.profile20 >= 20 && st.profile20 <= 70 &&
                    st.dark_in >= 4 && st.white_box <= 12) {
                    cls = SLI_ALERT_CONSTRUCTION;
                    score = 96 + (c->area > 1500 ? 1500 : c->area) / 25;
                }
            }
        } else if (c->cls == SLI_CLS_RED && bw >= 13 && bw <= sli_cap(h, 22, 62) &&
                   bh >= 13 && bh <= sli_cap(h, 22, 62) &&
                   vasp >= 185 && vasp <= 355) {
            sli_comp_stats(yp, ystride, up, vp, uvstride, w, h, c, &st);
            /* Barricade stripes reach the box edges and span whole rows. Red map pins carry
             * white digits in the middle only, and the report button a white pin. A large
             * red disc with a white bar (synthetic / card icon) is the second shape. */
            /* Dark ink inside the box is a car body, pin outline or shield, not red/white
             * stripes (AA false positives measured dark 14-39, true barricades 0), and the
             * white must sit in stripe rows with red, not in background rows. */
            /* red_rows: full-width red stripe rows. A round traffic/police map pin
             * measures ~9 (chords plus a white glyph); true stripes measure 25+. */
            const int barricade = bw <= sli_cap(h, 12, 36) && bh <= sli_cap(h, 12, 36) &&
                                  st.fill >= 30 && st.fill <= 68 && st.dark_in <= 10 &&
                                  st.white_in >= 12 && st.rows_white_majority >= 16 &&
                                  st.stripe_rows >= 16 && st.red_rows >= 16 &&
                                  (st.white_edge >= 36 ||
                                   (st.fill >= 55 && st.rows_white_majority >= 25 && st.white_in >= 18));
            const int disc_bar = bw >= 40 && st.fill >= 52 && st.fill <= 70 && st.dark_in <= 10 &&
                                 st.white_in >= 10 && st.rows_white_majority >= 14 &&
                                 st.white_edge >= 8 && st.corner <= 34 && st.red_rows >= 16;
            if (barricade || disc_bar) {
                cls = SLI_ALERT_CLOSED_LANE;
                score = 92 + (c->area > 2000 ? 2000 : c->area) / 30;
            }
        }
        if (cls != SLI_ALERT_NONE && score > best_score) {
            best = cls;
            best_score = score;
        }
    }
    /* Striped construction badge: dark stripes split the amber disc into vertical segments,
     * none of which is disc-shaped alone. Group same-class segments separated by stripe-width
     * gaps and classify the combined disc. */
    for (int i = 0; i < ncomp; ++i) {
        const SliComp* c = &g_sli_comps[i];
        if ((c->cls != SLI_CLS_YELLOW && c->cls != SLI_CLS_ORANGE) || c->area < 120)
            continue;
        SliComp merged = *c;
        int members = 1;
        for (int j = 0; j < ncomp; ++j) {
            if (j == i)
                continue;
            const SliComp* o = &g_sli_comps[j];
            if (o->cls != c->cls)
                continue;
            const int overlap_y = (o->y1 < c->y1 ? o->y1 : c->y1) -
                                  (o->y0 > c->y0 ? o->y0 : c->y0) + 1;
            const int gap_x = o->x0 > merged.x1 ? o->x0 - merged.x1 - 1
                                                : merged.x0 - o->x1 - 1;
            if (overlap_y * 100 < (c->y1 - c->y0 + 1) * 60 || gap_x < 0 || gap_x > 16)
                continue;
            if (o->x0 < merged.x0) merged.x0 = o->x0;
            if (o->x1 > merged.x1) merged.x1 = o->x1;
            if (o->y0 < merged.y0) merged.y0 = o->y0;
            if (o->y1 > merged.y1) merged.y1 = o->y1;
            merged.area += o->area;
            ++members;
        }
        if (members < 2)
            continue;
        const int bw = merged.x1 - merged.x0 + 1, bh = merged.y1 - merged.y0 + 1;
        const int vasp = (bw * x_aspect_q8) / bh;
        if (bw < 24 || bw > sli_cap(h, 27, 76) || bh < 24 || bh > sli_cap(h, 27, 76) ||
            vasp < 185 || vasp > 355)
            continue;
        SliCompStats st;
        sli_comp_stats(yp, ystride, up, vp, uvstride, w, h, &merged, &st);
        if (st.fill >= 34 && st.fill <= 68 && st.dark_in >= 18 && st.corner <= 46) {
            const int score = 100 + (merged.area > 2500 ? 2500 : merged.area) / 25;
            if (score > best_score) {
                best = SLI_ALERT_CONSTRUCTION;
                best_score = score;
            }
        }
    }
    if (out_score)
        *out_score = best_score;
    return best;
}

/* Read a US speed-limit sign inside a candidate box. Two real shapes:
 * - MUTCD plaque: white interior, dark border, ink band at the top ("SPEED LIMIT"), digits below.
 * - Waze numeral plaque: small white rounded rectangle, dark border, numerals only filling the
 *   box. Without the band the geometry gates carry the rejection: digits must fill the plaque
 *   vertically and horizontally, so a white card with digits in its lower half does not read. */
static int sli_read_us_mode(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp, int uvstride,
                            int w, int h, int x0, int y0, int x1, int y1, int x_aspect_q8,
                            int banded, int* out_conf)
{
    const int bw = x1 - x0 + 1, bh = y1 - y0 + 1;
    if (bw < 20 || bh < 20 || bw > sli_cap(h, 32, 88) || bh > sli_cap(h, 36, 100) ||
        x0 < 2 || y0 < 2 || x1 >= w - 2 || y1 >= h - 2)
        return 0;
    const int aspect = (bw * x_aspect_q8) / bh;
    if (aspect < 140 || aspect > 360)
        return 0;
    /* Nav apps pin the limit sign to a corner over the speedometer, but in a split-screen
     * AA layout that corner is the map pane's corner, which can sit mid-frame. Layout is
     * therefore a confidence penalty on the numeral plaque, not a hard reject; the banded
     * MUTCD sign carries its SPEED LIMIT band as evidence and is exempt. */
    int corner_penalty = 0;
    if (!banded) {
        const int ccx = (x0 + x1) / 2, ccy = (y0 + y1) / 2;
        if (ccx > (w * 32) / 100 && ccx < (w * 68) / 100 &&
            ccy > (h * 28) / 100 && ccy < (h * 72) / 100)
            corner_penalty = 55;   /* central glyph clusters score ~110/digit, true plaques 160+ */
    }
    int white = 0, total = 0, border_dark = 0, border_total = 0, top_ink = 0;
    int white_sum = 0, min_y = 255, colored = 0;
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            const int yv = yp[y * ystride + x];
            const int edge = (x - x0 < 3 || x1 - x < 3 || y - y0 < 3 || y1 - y < 3);
            if (edge) {
                if ((x + y) & 1)
                    continue;
                ++border_total;
                if (yv < 128) ++border_dark;
            } else {
                if ((x + y) & 1)
                    continue;
                ++total;
                if (yv < min_y) min_y = yv;
                {
                    const int pc = sli_pixel_class(yv, up[(y >> 1) * uvstride + (x >> 1)],
                                                   vp[(y >> 1) * uvstride + (x >> 1)]);
                    if (pc == SLI_CLS_BLUE || pc == SLI_CLS_YELLOW ||
                        pc == SLI_CLS_ORANGE || pc == SLI_CLS_RED)
                        ++colored;
                }
                if (sli_is_white(yv, up[(y >> 1) * uvstride + (x >> 1)],
                                 vp[(y >> 1) * uvstride + (x >> 1)])) {
                    ++white;
                    white_sum += yv;
                } else if (yv < 110 && y < y0 + (bh * 38) / 100) {
                    ++top_ink;
                }
            }
        }
    }
    if (total < 60 || border_total == 0 || border_dark * 100 < border_total * 34)
        return 0;
    /* The plaque frame is a thin grey line inset in a white ring, so frame evidence is a dark
     * line on each side of the box, not a thick dark border. Interior is white + black ink
     * only: app icons and map icon clusters carry colour inside the candidate box. */
    for (int side = 0; side < 4; ++side) {
        int best_line = 0, best_dark_line = 0;
        for (int off = 0; off < 4; ++off) {
            int dark = 0, very_dark = 0, n = 0;
            if (side < 2) {
                const int yy = side == 0 ? y0 + off : y1 - off;
                for (int x = x0; x <= x1; ++x) {
                    ++n;
                    if (yp[yy * ystride + x] < 140) ++dark;
                    if (yp[yy * ystride + x] < 95) ++very_dark;
                }
            } else {
                const int xx = side == 2 ? x0 + off : x1 - off;
                for (int y = y0; y <= y1; ++y) {
                    ++n;
                    if (yp[y * ystride + xx] < 140) ++dark;
                    if (yp[y * ystride + xx] < 95) ++very_dark;
                }
            }
            if (n && dark * 100 / n > best_line)
                best_line = dark * 100 / n;
            if (n && very_dark * 100 / n > best_dark_line)
                best_dark_line = very_dark * 100 / n;
        }
        /* The frame line itself is black. A white round button on a coloured card
         * (thumbs-up on the police card) has card colour at its box sides: Y~106
         * cyan passes a <140 line test but has no <95 line on any side, while a
         * genuine plaque frame measures 41-100% very-dark per side. */
        if (best_line < 52 || best_dark_line < 22)
            return 0;
    }
    if (colored * 100 > total * 7)
        return 0;
    const int white_mean = white ? white_sum / white : 0;
    /* A plaque interior is white, not dark-map grey: road bands on a night map measure
     * white_mean ~122 and read as digits, genuine AA plaques measure 160+. */
    if (white_mean < 140 || white_mean - min_y < 45)
        return 0;
    const int ink_thresh = min_y + ((white_mean - min_y) * 45) / 100;
    if (banded) {
        if (top_ink < 8 || aspect > 275 || bh < 50 || bw < 38 || white * 100 < total * 56)
            return 0;
        /* the SPEED LIMIT band is separated from the digits by a white gap row */
        int gap = 0;
        for (int y = y0 + (bh * 30) / 100; y < y0 + (bh * 46) / 100 && !gap; ++y) {
            int ink = 0;
            for (int x = x0 + 4; x < x1 - 2; ++x)
                if (yp[y * ystride + x] < ink_thresh) ++ink;
            if (ink * 100 < bw * 12)
                gap = 1;
        }
        if (!gap)
            return 0;
    } else {
        /* numeral plaque: near-square, mostly white, no band required. Text glyphs on a dark
         * card invert this (white strokes, dark interior) and fail the white fraction.
         * Minimum size: at 480 rows a Waze plaque is 34px+ (split-pane smaller, but
         * never ~22px); 21-26px boxes are app icons, shields and card glyphs, which
         * read as false limits at stream scale. Scaled with frame height. */
        const int min_plaque = h * 58 / 1000 > 16 ? h * 58 / 1000 : 16;
        if (aspect < 200 || aspect > 318 || bh < min_plaque || bw < min_plaque ||
            white * 100 < total * 58)
            return 0;
    }
    /* White must reach the inside of the frame: on a plaque the strip just inside the border
     * is white around the digits; around cropped text glyphs it is card background. */
    {
        int strip_white = 0, strip_total = 0;
        for (int y = y0 + 3; y <= y1 - 3; ++y)
            for (int x = x0 + 3; x <= x1 - 3; ++x) {
                if (x - x0 > 5 && x1 - x > 5 && y - y0 > 5 && y1 - y > 5)
                    continue;
                ++strip_total;
                if (sli_is_white(yp[y * ystride + x], up[(y >> 1) * uvstride + (x >> 1)],
                                 vp[(y >> 1) * uvstride + (x >> 1)]))
                    ++strip_white;
            }
        if (!strip_total || strip_white * 100 < strip_total * (banded ? 42 : 54))
            return 0;
    }
    /* Locate the frame lines and segment digits strictly inside them: including the frame
     * rows/columns in the digit boxes destroys template matching at small sizes. */
    int frame_top = y0 + 2, frame_bot = y1 - 2, frame_left = x0 + 2, frame_right = x1 - 2;
    {
        int best = 52;
        for (int yy = y0; yy <= y0 + 5 && yy < y1; ++yy) {
            int dark = 0;
            for (int x = x0; x <= x1; ++x) if (yp[yy * ystride + x] < 118) ++dark;
            if (dark * 100 / bw > best) { best = dark * 100 / bw; frame_top = yy; }
        }
        best = 52;
        for (int yy = y1; yy >= y1 - 5 && yy > y0; --yy) {
            int dark = 0;
            for (int x = x0; x <= x1; ++x) if (yp[yy * ystride + x] < 118) ++dark;
            if (dark * 100 / bw > best) { best = dark * 100 / bw; frame_bot = yy; }
        }
        best = 52;
        for (int xx = x0; xx <= x0 + 5 && xx < x1; ++xx) {
            int dark = 0;
            for (int y = y0; y <= y1; ++y) if (yp[y * ystride + xx] < 118) ++dark;
            if (dark * 100 / bh > best) { best = dark * 100 / bh; frame_left = xx; }
        }
        best = 52;
        for (int xx = x1; xx >= x1 - 5 && xx > x0; --xx) {
            int dark = 0;
            for (int y = y0; y <= y1; ++y) if (yp[y * ystride + xx] < 118) ++dark;
            if (dark * 100 / bh > best) { best = dark * 100 / bh; frame_right = xx; }
        }
    }
    const int dy0 = banded ? y0 + (bh * 42) / 100 : frame_top + 1;
    const int dy1 = frame_bot - 1;
    const int ix0 = frame_left + 1, ix1 = frame_right - 1;
    const int span_w = ix1 - ix0 + 1, band_h = dy1 - dy0 + 1;
    if (span_w > 128 || band_h < 9 || band_h > 100)
        return 0;
    int col_hits[130];
    memset(col_hits, 0, sizeof(col_hits));
    for (int y = dy0; y <= dy1; ++y)
        for (int x = ix0; x <= ix1; ++x)
            if (yp[y * ystride + x] < ink_thresh)
                ++col_hits[x - ix0];
    int bx0[6], bx1[6], by0[6], by1[6], nbox = 0, in_box = 0;
    const int col_min = band_h / 10 > 1 ? band_h / 10 : 1;
    for (int i = 0; i <= span_w; ++i) {
        const int hit = i < span_w && col_hits[i] > col_min;
        if (hit && !in_box) {
            if (nbox < 6) bx0[nbox] = ix0 + i;
            in_box = 1;
        } else if (!hit && in_box) {
            in_box = 0;
            if (nbox >= 6) break;
            bx1[nbox] = ix0 + i - 1;
            int t0 = dy1, t1 = dy0;
            for (int y = dy0; y <= dy1; ++y)
                for (int xx = bx0[nbox]; xx <= bx1[nbox]; ++xx)
                    if (yp[y * ystride + xx] < ink_thresh) {
                        if (y < t0) t0 = y;
                        if (y > t1) t1 = y;
                    }
            if (t1 >= t0 && t1 - t0 + 1 >= (band_h * 42) / 100) {
                by0[nbox] = t0; by1[nbox] = t1; ++nbox;
            }
        }
    }
    /* A 4's crossbar tip columns carry only ~1/7 of digit height in ink and fall under
     * col_min; grow each box over contiguous low-ink columns so the digit is whole. */
    for (int i = 0; i < nbox; ++i) {
        int grow = 0;
        while (bx1[i] + 1 <= ix1 && col_hits[bx1[i] + 1 - ix0] > 1 && grow < 6) { ++bx1[i]; ++grow; }
        grow = 0;
        while (bx0[i] - 1 >= ix0 && col_hits[bx0[i] - 1 - ix0] > 1 && grow < 6) { --bx0[i]; ++grow; }
    }
    /* Thin ink columns at the span edges are the plaque border itself when the candidate box
     * is a few pixels too large; they are not digits. */
    {
        int kept = 0;
        for (int i = 0; i < nbox; ++i) {
            const int bwi = bx1[i] - bx0[i] + 1;
            if (bwi <= 3 && (bx0[i] <= ix0 + 1 || bx1[i] >= ix1 - 1))
                continue;
            bx0[kept] = bx0[i]; bx1[kept] = bx1[i];
            by0[kept] = by0[i]; by1[kept] = by1[i];
            ++kept;
        }
        nbox = kept;
    }
    /* split a touching pair at the equal-width boundary, as in the EU reader */
    for (int i = 0; i < nbox && nbox < 3; ++i) {
        const int bwi = bx1[i] - bx0[i] + 1, bhi = by1[i] - by0[i] + 1;
        if (bhi >= 6 && bwi >= 6 && (bwi * x_aspect_q8) / bhi >= 215) {
            int s0 = bx0[i] + (bwi * 36) / 100;
            int s1 = bx0[i] + (bwi * 64) / 100;
            if (s0 <= bx0[i]) s0 = bx0[i] + 1;
            if (s1 >= bx1[i]) s1 = bx1[i] - 1;
            const int mid_x = (bx0[i] + bx1[i]) / 2;
            int best_x = mid_x, best_score = 999999;
            for (int xx = s0; xx <= s1; ++xx) {
                const int score = col_hits[xx - ix0] * 2 + abs(xx - mid_x) * 6;
                if (score < best_score) {
                    best_score = score;
                    best_x = xx;
                }
            }
            for (int k = nbox; k > i + 1; --k) {
                bx0[k] = bx0[k - 1]; bx1[k] = bx1[k - 1];
                by0[k] = by0[k - 1]; by1[k] = by1[k - 1];
            }
            bx0[i + 1] = best_x + 1;
            bx1[i + 1] = bx1[i];
            by0[i + 1] = by0[i];
            by1[i + 1] = by1[i];
            bx1[i] = best_x;
            ++nbox;
        }
    }
    if (nbox != 2 && nbox != 3)
        return 0;
    int hmin = band_h, hmax = 0, top_min = dy1, bot_max = dy0;
    for (int i = 0; i < nbox; ++i) {
        const int bh_i = by1[i] - by0[i] + 1;
        if (bh_i < hmin) hmin = bh_i;
        if (bh_i > hmax) hmax = bh_i;
        if (by0[i] < top_min) top_min = by0[i];
        if (by1[i] > bot_max) bot_max = by1[i];
    }
    if (hmin * 100 < hmax * 62)
        return 0;
    if (banded && (bx0[0] < ix0 + 2 || bx1[nbox - 1] > ix1 - 2 || bot_max > dy1 - 1))
        return 0;   /* MUTCD digits are inset; frame sides/bottom are not digits */
    if (!banded) {
        /* digits fill the plaque but keep margins: tall, centred, wide as a cluster, and not
         * cropped by the candidate box the way text glyphs are */
        if (hmax * 100 < bh * 34 || hmax * 100 > bh * 70)
            return 0;
        if (top_min - y0 > (bh * 40) / 100 || y1 - bot_max > (bh * 40) / 100)
            return 0;
        if (top_min - y0 < (bh * 6) / 100 || y1 - bot_max < (bh * 6) / 100)
            return 0;
        const int cluster_w = bx1[nbox - 1] - bx0[0] + 1;
        if (cluster_w * 100 < bw * 42 || cluster_w * 100 > bw * 84)
            return 0;
        if (bx0[0] - x0 < (bw * 6) / 100 || x1 - bx1[nbox - 1] < (bw * 6) / 100)
            return 0;
    }
    int best_value = 0, best_score = -1;
    const int shift_max = (nbox == 2 && bx0[1] - bx1[0] <= 3) ? 3 : 0;
    for (int shift = -shift_max; shift <= shift_max; ++shift) {
        int value = 0, score_sum = 0, prev_d = 0, ok = 1;
        for (int i = 0; i < nbox; ++i) {
            int d = 0;
            const int x0_i = bx0[i] + (i == 1 ? shift : 0);
            const int x1_i = bx1[i] + (i == 0 && nbox == 2 ? shift : 0);
            if (x1_i - x0_i < 2) { ok = 0; break; }
            const int sc = sli_classify_digit(yp, ystride, w, h, x0_i, by0[i], x1_i, by1[i],
                                              x_aspect_q8, i, nbox, prev_d, &d, 1);
            if (sc <= 0) { ok = 0; break; }
            value = value * 10 + d;
            prev_d = d;
            score_sum += sc;
        }
        if (ok && sli_is_valid_mph(value) && score_sum - abs(shift) * 4 > best_score) {
            best_score = score_sum - abs(shift) * 4;
            best_value = value;
        }
    }
    if (!best_value)
        return 0;
    if (best_score / nbox < (banded ? 52 : 58 + corner_penalty))
        return 0;   /* digit evidence, not just plaque geometry */
    *out_conf = best_score / nbox + bh / 3 - corner_penalty;
    return best_value;
}

static int sli_read_us_rect(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp, int uvstride,
                            int w, int h, int x0, int y0, int x1, int y1, int x_aspect_q8, int* out_conf)
{
    /* Numeral plaque first: its digits reach into the top of the box, so a band-first reader
     * slices them and reads the lower halves. A true MUTCD plaque fails the numeral digit-fill
     * gates and falls through to the banded reader. The Waze plaque frame is inset inside a
     * white outer ring, so candidate boxes a few pixels too large are retried shrunk to the
     * frame; every inset still has to pass the full reader gates. */
    int best = 0, best_conf = 0;
    for (int banded = 0; banded <= 1; ++banded) {
        int conf = 0;
        const int v = sli_read_us_mode(yp, ystride, up, vp, uvstride, w, h,
                                       x0, y0, x1, y1, x_aspect_q8, banded, &conf);
        if (v > 0 && conf > best_conf) {
            best = v;
            best_conf = conf;
        }
    }
    *out_conf = best_conf;
    return best;
}

/* Scan for a US sign. Candidates come from white-interior components (the plaque interior is one
 * component, digits are holes in it) expanded by the border thickness, and from dark top-border
 * runs with white below. Every candidate is verified by sli_read_us_rect, so false candidates
 * cost time, not false signs. The plaque may overlap the black speedometer disc, so no gate
 * assumes a light background around it. */
static int sli_find_us_sign(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp, int uvstride,
                            int w, int h, int x_aspect_q8, int ncomp,
                            int* out_x0, int* out_y0, int* out_x1, int* out_y1)
{
    int best = 0, best_conf = 0;
    for (int i = 0; i < ncomp; ++i) {
        const SliComp* c = &g_sli_comps[i];
        if (c->cls != SLI_CLS_WHITE)
            continue;
        {
            const int cbw = c->x1 - c->x0 + 1, cbh = c->y1 - c->y0 + 1;
            if (cbw > sli_cap(h, 30, 84) || cbh > sli_cap(h, 34, 96) ||
                cbw * 100 < cbh * 58 || cbw * 100 > cbh * 165)
                continue;   /* plaque interiors only; text/map white components are not signs */
        }
        /* The frame is inset inside a white outer ring and white margins differ per side, so
         * horizontal and vertical pads vary independently to land on the frame. */
        for (int padx = -6; padx <= 3; ++padx) {
            for (int pady = -6; pady <= 3; ++pady) {
                int conf = 0;
                const int v = sli_read_us_rect(yp, ystride, up, vp, uvstride, w, h,
                                               c->x0 - padx, c->y0 - pady,
                                               c->x1 + padx, c->y1 + pady,
                                               x_aspect_q8, &conf);
                if (v > 0 && conf > best_conf) {
                    best = v;
                    best_conf = conf;
                    *out_x0 = c->x0 - padx; *out_y0 = c->y0 - pady;
                    *out_x1 = c->x1 + padx; *out_y1 = c->y1 + pady;
                }
            }
        }
    }
    for (int y = 8; y < h - 24; ++y) {
        int x = 4;
        while (x < w - 24) {
            if (yp[y * ystride + x] >= 118) { ++x; continue; }
            const int x0 = x;
            while (x < w - 4 && yp[y * ystride + x] < 118)
                ++x;
            const int xr = x - 1, bw = xr - x0 + 1;
            if (bw < 16 || bw > sli_cap(h, 30, 84) || y + 7 >= h)
                continue;
            int white_below = 0, sampled = 0;
            for (int yy = y + 4; yy <= y + 7; ++yy)
                for (int xx = x0 + 4; xx < xr - 2; xx += 2) {
                    ++sampled;
                    if (sli_is_white(yp[yy * ystride + xx],
                                     up[(yy >> 1) * uvstride + (xx >> 1)],
                                     vp[(yy >> 1) * uvstride + (xx >> 1)]))
                        ++white_below;
                }
            if (!sampled || white_below * 100 < sampled * 42)
                continue;
            for (int yy = y + 18; yy < h - 2 && yy - y <= sli_cap(h, 36, 100); ++yy) {
                int dark = 0, n = 0;
                for (int xx = x0 + 3; xx < xr - 1; xx += 2) {
                    ++n;
                    if (yp[yy * ystride + xx] < 128) ++dark;
                }
                if (!n || dark * 100 < n * 78)
                    continue;
                for (int extra = 0; extra <= 2; ++extra) {
                    for (int expand = 0; expand <= 3; expand += 3) {
                        int conf = 0;
                        const int v = sli_read_us_rect(yp, ystride, up, vp, uvstride, w, h,
                                                       x0 - expand, y - expand / 3, xr + expand,
                                                       yy + extra + expand / 3, x_aspect_q8, &conf);
                        if (v > 0 && conf > best_conf) {
                            best = v;
                            best_conf = conf;
                            *out_x0 = x0 - expand; *out_y0 = y;
                            *out_x1 = xr + expand; *out_y1 = yy + extra;
                        }
                    }
                }
                break;   /* first full-width dark row is the bottom border */
            }
        }
    }
    return best;
}

static int sli_analyze_eu(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp, int uvstride,
                          int w, int act_h, int x_aspect_q8, int ncomp,
                          int* out_sign_cx, int* out_sign_cy, int* out_sign_ry, int* out_conf)
{

    int best_speed = 0, best_conf = 0, best_cx = 0, best_cy = 0, best_ry = 0;
    const int y_min = 6, y_max = act_h - 8;
    const int x_min = 8, x_max = w - 8;

    for (int y = y_min; y < y_max; y += 2) {
        for (int x = x_min; x < x_max; x += 3) {
            if (best_ry > 0 && abs(x - best_cx) < best_ry && abs(y - best_cy) < best_ry)
                continue;
            const int yv = yp[y * ystride + x];
            const int uv = up[(y >> 1) * uvstride + (x >> 1)];
            const int vv = vp[(y >> 1) * uvstride + (x >> 1)];
            if (!sli_is_red(yv, uv, vv))
                continue;
            if (y >= 6) {
                const int ya = y - 5;
                if (sli_is_red(yp[ya * ystride + x], up[(ya >> 1) * uvstride + (x >> 1)], vp[(ya >> 1) * uvstride + (x >> 1)]))
                    continue;
            }
            int y_top = y;
            while (y_top > 4 && sli_is_red(yp[(y_top - 1) * ystride + x],
                                           up[((y_top - 1) >> 1) * uvstride + (x >> 1)],
                                           vp[((y_top - 1) >> 1) * uvstride + (x >> 1)]))
                --y_top;
            int y_in = y_top;
            while (y_in < act_h - 10 && y_in - y_top <= 13 &&
                   sli_is_red(yp[y_in * ystride + x], up[(y_in >> 1) * uvstride + (x >> 1)], vp[(y_in >> 1) * uvstride + (x >> 1)]))
                ++y_in;
            const int rim = y_in - y_top;
            if (rim < 1 || rim > 12)
                continue;
            if (y_in + 3 >= act_h || !sli_is_white(yp[(y_in + 2) * ystride + x],
                                                   up[((y_in + 2) >> 1) * uvstride + (x >> 1)],
                                                   vp[((y_in + 2) >> 1) * uvstride + (x >> 1)]))
                continue;
            int y_bot_in = -1;
            for (int yy = y_in + 16; yy < act_h - 1 && yy - y_top <= 92; ++yy) {
                if (sli_is_red(yp[yy * ystride + x], up[(yy >> 1) * uvstride + (x >> 1)], vp[(yy >> 1) * uvstride + (x >> 1)])) {
                    y_bot_in = yy;
                    break;
                }
            }
            if (y_bot_in < 0)
                continue;
            int y_bot = y_bot_in;
            while (y_bot + 1 < act_h && y_bot - y_bot_in <= 13 &&
                   sli_is_red(yp[(y_bot + 1) * ystride + x],
                              up[((y_bot + 1) >> 1) * uvstride + (x >> 1)],
                              vp[((y_bot + 1) >> 1) * uvstride + (x >> 1)]))
                ++y_bot;
            const int ry = (y_bot - y_top) / 2;
            if (ry < 11 || ry > sli_cap(act_h, 11, 32))
                continue;
            const int cy = y_top + ry;
            int xl = x, xr = x;
            const int max_rx = (ry * 256) / x_aspect_q8 + 10;
            while (xl > 4 && x - xl <= max_rx &&
                   !sli_is_red(yp[cy * ystride + xl], up[(cy >> 1) * uvstride + (xl >> 1)], vp[(cy >> 1) * uvstride + (xl >> 1)]))
                --xl;
            while (xr + 1 < w - 4 && xr - x <= max_rx &&
                   !sli_is_red(yp[cy * ystride + xr], up[(cy >> 1) * uvstride + (xr >> 1)], vp[(cy >> 1) * uvstride + (xr >> 1)]))
                ++xr;
            if (!sli_is_red(yp[cy * ystride + xl], up[(cy >> 1) * uvstride + (xl >> 1)], vp[(cy >> 1) * uvstride + (xl >> 1)]) ||
                !sli_is_red(yp[cy * ystride + xr], up[(cy >> 1) * uvstride + (xr >> 1)], vp[(cy >> 1) * uvstride + (xr >> 1)]))
                continue;
            while (xl > 4 && x - xl <= max_rx + 12 &&
                   sli_is_red(yp[cy * ystride + (xl - 1)], up[(cy >> 1) * uvstride + ((xl - 1) >> 1)], vp[(cy >> 1) * uvstride + ((xl - 1) >> 1)]))
                --xl;
            while (xr + 1 < w - 4 && xr - x <= max_rx + 12 &&
                   sli_is_red(yp[cy * ystride + (xr + 1)], up[(cy >> 1) * uvstride + ((xr + 1) >> 1)], vp[(cy >> 1) * uvstride + ((xr + 1) >> 1)]))
                ++xr;
            const int cx = (xl + xr) / 2;
            const int rx = (xr - xl) / 2;
            const int exp_rx = (ry * 256) / x_aspect_q8;
            if (rx < 9 || abs(rx - exp_rx) > (exp_rx * 25) / 100 + 3)
                continue;

            int conf = 0;
            const int sp = sli_read_circle(yp, ystride, up, vp, uvstride, w, act_h, cx, cy, rx, ry, x_aspect_q8, &conf);
            if (sp > 0 && conf > best_conf) {
                best_speed = sp;
                best_conf = conf;
                best_cx = cx;
                best_cy = cy;
                best_ry = ry;
            }
        }
    }
    /* Red-annulus components are sign candidates the top-edge scan can miss when the ring
     * touches the speedometer disc or the frame edge. Same reader, same gates. */
    for (int i = 0; i < ncomp; ++i) {
        const SliComp* c = &g_sli_comps[i];
        if (c->cls != SLI_CLS_RED)
            continue;
        const int bw = c->x1 - c->x0 + 1, bh = c->y1 - c->y0 + 1;
        if (bw < 24 || bw > sli_cap(act_h, 26, 72) || bh < 24 || bh > sli_cap(act_h, 26, 72))
            continue;
        const int fill = c->area * 100 / (bw * bh);
        if (fill < 16 || fill > 48)
            continue;
        const int cx = (c->x0 + c->x1) / 2, cy = (c->y0 + c->y1) / 2;
        const int rx = bw / 2, ry = bh / 2;
        const int exp_rx = (ry * 256) / x_aspect_q8;
        if (abs(rx - exp_rx) > (exp_rx * 28) / 100 + 3)
            continue;
        int conf = 0;
        const int sp = sli_read_circle(yp, ystride, up, vp, uvstride, w, act_h,
                                       cx, cy, rx, ry, x_aspect_q8, &conf);
        if (sp > 0 && conf > best_conf) {
            best_speed = sp;
            best_conf = conf;
            best_cx = cx;
            best_cy = cy;
            best_ry = ry;
        }
    }
    if (out_sign_cx) *out_sign_cx = best_cx;
    if (out_sign_cy) *out_sign_cy = best_cy;
    if (out_sign_ry) *out_sign_ry = best_ry;
    if (out_conf) *out_conf = best_conf;
    return best_speed;
}

/* Full analysis: EU red-ring sign first, US sign when no EU sign reads, alert icon classified
 * anywhere in the frame. out_us_rect reports which family the limit came from (unit=mph).
 * 800x480 Android Auto uses 1.6x wide anamorphic pixels (PAR 16000); other sizes are square.
 * An 800-wide frame is tried under both pixel aspects and the better-scoring reading wins, so a
 * square-pixel 800x480 source does not silently lose every sign. */
static int sli_analyze_yuv2(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp, int uvstride,
                            int w, int h, int* out_alert, int* out_us_rect)
{
    *out_alert = 0;
    *out_us_rect = 0;
    if (w < 400 || h < 240)
        return 0;
    const int act_h = h > 480 ? 480 : h;
    const int ncomp = sli_components(yp, ystride, up, vp, uvstride, w, act_h);
    const int aspects[2] = { (w >= 760 && w <= 840 && act_h >= 440) ? 410 : 256,
                             (w >= 760 && w <= 840 && act_h >= 440) ? 256 : 0 };
    int best_speed = 0, best_us = 0, best_alert = 0, best_total = -1;
    for (int a = 0; a < 2 && aspects[a]; ++a) {
        const int x_aspect_q8 = aspects[a];
        int cx = 0, cy = 0, ry = 0, conf = 0;
        int speed = sli_analyze_eu(yp, ystride, up, vp, uvstride, w, act_h, x_aspect_q8, ncomp,
                                   &cx, &cy, &ry, &conf);
        int us = 0, sx0 = 0, sy0 = 0, sx1 = -1, sy1 = -1;
        if (speed > 0) {
            sx0 = cx - ry; sy0 = cy - ry; sx1 = cx + ry; sy1 = cy + ry;
        } else {
            speed = sli_find_us_sign(yp, ystride, up, vp, uvstride, w, act_h, x_aspect_q8, ncomp,
                                     &sx0, &sy0, &sx1, &sy1);
            if (speed > 0) {
                us = 1;
                conf = 120;
            }
        }
        int alert_score = 0;
        /* On a truncated labelling the component set is incomplete, so an alert verdict
         * could come from a partial icon; sign scans do not depend on it and still run. */
        const int alert = g_sli_comp_truncated ? SLI_ALERT_NONE
            : sli_classify_alert(yp, ystride, up, vp, uvstride, w, act_h,
                                 x_aspect_q8, ncomp, sx0, sy0, sx1, sy1, &alert_score);
        const int total = (speed > 0 ? 1000 + conf : 0) + alert_score;
        if (total > best_total) {
            best_total = total;
            best_speed = speed;
            best_us = us;
            best_alert = alert;
        }
        if (a == 0 && speed > 0 && alert != SLI_ALERT_NONE)
            break;   /* primary aspect read both: no need for the second hypothesis */
    }
    *out_alert = best_alert;
    *out_us_rect = best_us;
    return best_speed;
}

static int sli_analyze_yuv(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp, int uvstride,
                           int w, int h, int* out_alert)
{
    int us = 0;
    return sli_analyze_yuv2(yp, ystride, up, vp, uvstride, w, h, out_alert, &us);
}

static void sli_write_state(int limit, int alert, int us_rect)
{
    if (limit <= 0 && alert <= 0) {
        unlink(SLI_OUT_FILE);
        return;
    }
    char buf[96];
    const int n = snprintf(buf, sizeof(buf), "limit=%d\nalert=%d\nunit=%s\n",
                           limit, alert, us_rect ? "mph" : "kmh");
    if (n <= 0)
        return;
    const int fd = open(SLI_TMP_FILE, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) {
        if (write(fd, buf, (size_t)n) == n) {
            close(fd);
            rename(SLI_TMP_FILE, SLI_OUT_FILE);
        } else {
            close(fd);
            unlink(SLI_TMP_FILE);
        }
    }
}

static void* sli_worker(void* arg)
{
    (void)arg;
    /* Run below normal decoder/iDrive priority so background software decode never starves NBT */
    {
        struct sched_param sp;
        int pol = 0;
        if (pthread_getschedparam(pthread_self(), &pol, &sp) == 0 && sp.sched_priority > 2) {
            sp.sched_priority -= 2;
            pthread_setschedparam(pthread_self(), pol, &sp);
        }
    }
    AVCodecContext* dec = 0;
    AVFrame* frame = 0;
    uint8_t* local_pkt = (uint8_t*)malloc(SLI_MAX_PKT + AV_INPUT_BUFFER_PADDING_SIZE);
    if (!local_pkt)
        return 0;

    int cur_limit = 0, cur_alert = 0, cur_us = 0, cand_limit = 0, cand_hits = 0, cand_us = 0;
    int cand_alert = 0, cand_alert_hits = 0;
    int logged_limit = -1, logged_alert = -1;
    long long last_seen_ms = 0, last_analyze_ms = 0, analyze_gap_ms = 0;

    for (;;) {
        int job = 0, do_flush = 0;
        unsigned gen = 0;
        size_t plen = 0;
        int yw = 0, yh = 0;

        pthread_mutex_lock(&g_sli.lock);
        while (!g_sli.ring_count && !g_sli.job_type && !g_sli.flush_dec && !g_quit)
            pthread_cond_wait(&g_sli.cond, &g_sli.lock);
        if (g_quit) {
            pthread_mutex_unlock(&g_sli.lock);
            break;
        }
        gen = g_sli.generation;
        if (g_sli.flush_dec) {
            do_flush = 1;
            g_sli.flush_dec = 0;
        }
        if (g_sli.ring_count > 0) {
            const int idx = g_sli.ring_head;
            plen = g_sli.slot_len[idx];
            memcpy(local_pkt, g_sli.ring_buf + g_sli.slot_off[idx], plen);
            memset(local_pkt + plen, 0, AV_INPUT_BUFFER_PADDING_SIZE);
            g_sli.ring_head = (idx + 1) % SLI_RING_SLOTS;
            --g_sli.ring_count;
            job = 1;
            pthread_mutex_unlock(&g_sli.lock);
        } else if (g_sli.job_type) {
            job = g_sli.job_type;
            yw = g_sli.yuv_w;
            yh = g_sli.yuv_h;
            pthread_mutex_unlock(&g_sli.lock);
        } else {
            pthread_mutex_unlock(&g_sli.lock);
        }

        if (do_flush) {
            if (dec) {
                avcodec_free_context(&dec);
                dec = 0;
            }
            if (frame) {
                av_frame_free(&frame);
                frame = 0;
            }
            cur_limit = cur_alert = cur_us = cand_limit = cand_hits = 0;
            unlink(SLI_OUT_FILE);
            if (!job)
                continue;
        }

        if (access(SLI_OFF_FLAG, F_OK) == 0) {
            if (cur_limit || cur_alert) {
                cur_limit = cur_alert = cur_us = cand_limit = cand_hits = 0;
                unlink(SLI_OUT_FILE);
            }
            if (job == 2) {
                pthread_mutex_lock(&g_sli.lock);
                g_sli.job_type = 0;
                pthread_mutex_unlock(&g_sli.lock);
            }
            continue;
        }

        int analyzed = 0, det_speed = 0, det_alert = 0, det_us = 0;
        if (job == 1) {
            if (!dec) {
                AVCodec* codec = avcodec_find_decoder(AV_CODEC_ID_H264);
                dec = codec ? avcodec_alloc_context3(codec) : 0;
                frame = av_frame_alloc();
                if (!dec || !frame) {
                    if (dec) avcodec_free_context(&dec);
                    if (frame) av_frame_free(&frame);
                    dec = 0; frame = 0;
                    continue;
                }
                dec->thread_count = 1;
                dec->flags |= AV_CODEC_FLAG_LOW_DELAY;
                dec->skip_loop_filter = AVDISCARD_ALL;
                dec->skip_frame = AVDISCARD_NONREF;
                if (avcodec_open2(dec, codec, 0) < 0) {
                    avcodec_free_context(&dec);
                    av_frame_free(&frame);
                    dec = 0; frame = 0;
                    continue;
                }
            }
            /* Every queued AU is an IDR (sli_should_queue), so every decode is an analysis frame;
             * the rate is bounded at queue time, not by decoding and then discarding. Flush first:
             * an IDR needs no references, and stale DPB state from a previous GOP must not leak in. */
            avcodec_flush_buffers(dec);
            AVPacket pkt;
            av_init_packet(&pkt);
            pkt.data = local_pkt;
            pkt.size = (int)plen;
            int got = 0;
            avcodec_decode_video2(dec, frame, &got, &pkt);
            if (got && (frame->format == AV_PIX_FMT_YUV420P || frame->format == AV_PIX_FMT_YUVJ420P)) {
                det_speed = sli_analyze_yuv2(frame->data[0], frame->linesize[0],
                                             frame->data[1], frame->data[2], frame->linesize[1],
                                             frame->width, shown_rows(frame->height), &det_alert, &det_us);
                analyzed = 1;
            }
        } else if (job == 2) {
            det_speed = sli_analyze_yuv2(g_sli.y_buf, yw, g_sli.u_buf, g_sli.v_buf, yw / 2, yw, yh, &det_alert, &det_us);
            analyzed = 1;
            pthread_mutex_lock(&g_sli.lock);
            g_sli.job_type = 0;
            pthread_mutex_unlock(&g_sli.lock);
        }
        if (!analyzed)
            continue;

        const long long now = now_ms();
        if (last_analyze_ms)
            analyze_gap_ms = now - last_analyze_ms;
        last_analyze_ms = now;
        const int required_hits = sli_required_hits(analyze_gap_ms);
        /* Session ended while this job was in flight: never resurrect its state. */
        pthread_mutex_lock(&g_sli.lock);
        const int stale = (gen != g_sli.generation);
        pthread_mutex_unlock(&g_sli.lock);
        if (stale) {
            cur_limit = cur_alert = cur_us = cand_limit = cand_hits = cand_alert = cand_alert_hits = 0;
            unlink(SLI_OUT_FILE);
            continue;
        }
        if (det_speed > 0) {
            if (det_speed == cur_limit && det_us == cur_us) {
                last_seen_ms = now;
                cand_limit = det_speed;
                cand_us = det_us;
                cand_hits = required_hits;
            } else {
                cand_hits = (det_speed == cand_limit && det_us == cand_us) ? cand_hits + 1 : 1;
                cand_limit = det_speed;
                cand_us = det_us;
                if (cand_hits >= required_hits) {
                    cur_limit = det_speed;
                    cur_us = det_us;
                    last_seen_ms = now;
                }
            }
        } else if (cur_limit > 0 && now - last_seen_ms > sli_expiry_ms(analyze_gap_ms)) {
            cur_limit = 0;
            cand_limit = 0;
            cand_hits = 0;
        }
        if (det_alert == cur_alert) {
            cand_alert = det_alert;
            cand_alert_hits = required_hits;
        } else {
            cand_alert_hits = (det_alert == cand_alert) ? cand_alert_hits + 1 : 1;
            cand_alert = det_alert;
            if (cand_alert_hits >= required_hits)
                cur_alert = det_alert;
        }

        if (cur_limit > 0 || cur_alert > 0)
            sli_write_state(cur_limit, cur_alert, cur_us);
        else
            unlink(SLI_OUT_FILE);

        if (cur_limit != logged_limit || cur_alert != logged_alert) {
            say("sli: speed=%d %s alert=%d", cur_limit, cur_us ? "mph" : "km/h", cur_alert);
            logged_limit = cur_limit;
            logged_alert = cur_alert;
        }
    }

    if (dec)
        avcodec_free_context(&dec);
    if (frame)
        av_frame_free(&frame);
    free(local_pkt);
    return 0;
}

static void sli_ensure_thread(void)
{
    if (g_sli.thread_up)
        return;
    pthread_t th;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&th, &attr, sli_worker, 0) == 0)
        g_sli.thread_up = 1;
    pthread_attr_destroy(&attr);
}

static void sli_on_nal(const uint8_t* nal, size_t len)
{
    if (!nal || len < 4)
        return;
    const size_t head = nal[2] == 1 ? 3 : 4;
    if (len <= head)
        return;
    const int type = nal[head] & 0x1f;
    if (type == 7 && len <= sizeof(g_sli.sps)) {
        memcpy(g_sli.sps, nal, len);
        g_sli.sps_len = len;
    } else if (type == 8 && len <= sizeof(g_sli.pps)) {
        memcpy(g_sli.pps, nal, len);
        g_sli.pps_len = len;
    } else if (type == 5) {
        g_sli.au_has_idr = 1;
    }
}

static void sli_before_decode(const uint8_t* au, size_t len, int hw_active)
{
    const int is_idr = g_sli.au_has_idr;
    g_sli.au_has_idr = 0;
    if (g_opt.bench || !hw_active || !g_sli.sps_len || !g_sli.pps_len || !len)
        return;
    /* IDR-only: a non-IDR AU returns before any syscall or copy on the main decode thread. Decoding
     * it would require the whole reference chain, a second full-rate decode (see the header). */
    const long long now = now_ms();
    if (is_idr) {
        ++g_sli.idr_count;
        if (g_sli.last_idr_ms && now - g_sli.last_idr_log_ms >= 30000) {
            g_sli.last_idr_log_ms = now;
            say("sli: idr #%u, interval %lld ms (analysis cadence in hw mode)",
                g_sli.idr_count, now - g_sli.last_idr_ms);
        }
        g_sli.last_idr_ms = now;
    }
    if (!sli_should_queue(is_idr, now, g_sli.last_idr_queue_ms))
        return;
    if (access(SLI_OFF_FLAG, F_OK) == 0)
        return;
    g_sli.last_idr_queue_ms = now;
    const size_t extra = is_idr ? (g_sli.sps_len + g_sli.pps_len) : 0;
    const size_t total = extra + len;
    if (total > SLI_MAX_PKT) {
        pthread_mutex_lock(&g_sli.lock);
        g_sli.ring_need_idr = 1;
        g_sli.flush_dec = 1;
        pthread_mutex_unlock(&g_sli.lock);
        return;
    }
    sli_ensure_thread();
    if (!g_sli.thread_up)
        return;
    pthread_mutex_lock(&g_sli.lock);
    if (g_sli.ring_need_idr && !is_idr) {
        pthread_mutex_unlock(&g_sli.lock);
        return;
    }
    size_t woff = g_sli.ring_write_off;
    if (woff + total > SLI_RING_BYTES)
        woff = 0;
    int room = (g_sli.ring_count < SLI_RING_SLOTS);
    if (room && g_sli.ring_count > 0) {
        const size_t h_off = g_sli.slot_off[g_sli.ring_head];
        const int t_prev = (g_sli.ring_tail + SLI_RING_SLOTS - 1) % SLI_RING_SLOTS;
        const size_t t_end = g_sli.slot_off[t_prev] + g_sli.slot_len[t_prev];
        if (woff == 0 && g_sli.ring_write_off > 0) {
            if (woff + total > h_off) room = 0;
        } else if (t_end <= h_off) {
            if (woff + total > h_off) room = 0;
        }
    }
    if (!room) {
        if (is_idr) {
            g_sli.ring_head = g_sli.ring_tail = g_sli.ring_count = 0;
            woff = 0;
            room = 1;
        } else {
            g_sli.ring_need_idr = 1;
            g_sli.flush_dec = 1;
            pthread_mutex_unlock(&g_sli.lock);
            return;
        }
    }
    const size_t ah = (len > 4 && au[0] == 0 && au[1] == 0 && au[2] == 1) ? 3 : 4;
    const int starts_sps = (len > ah && (au[ah] & 0x1f) == 7);
    size_t o = woff;
    if (is_idr && !starts_sps) {
        memcpy(g_sli.ring_buf + o, g_sli.sps, g_sli.sps_len);
        o += g_sli.sps_len;
        memcpy(g_sli.ring_buf + o, g_sli.pps, g_sli.pps_len);
        o += g_sli.pps_len;
    }
    memcpy(g_sli.ring_buf + o, au, len);
    o += len;
    g_sli.slot_off[g_sli.ring_tail] = woff;
    g_sli.slot_len[g_sli.ring_tail] = o - woff;
    g_sli.ring_tail = (g_sli.ring_tail + 1) % SLI_RING_SLOTS;
    ++g_sli.ring_count;
    g_sli.ring_write_off = o;
    g_sli.ring_need_idr = 0;
    pthread_cond_signal(&g_sli.cond);
    pthread_mutex_unlock(&g_sli.lock);
}

static void sli_on_sw_frame(const AVFrame* f)
{
    if (g_opt.bench || !f || !f->data[0] || !f->data[1] || !f->data[2])
        return;
    const long long now = now_ms();
    if (now - g_sli.last_submit_ms < 400)
        return;
    if (access(SLI_OFF_FLAG, F_OK) == 0) {
        g_sli.last_submit_ms = now;
        unlink(SLI_OUT_FILE);
        return;
    }
    const int w = f->width & ~1;
    const int h = shown_rows(f->height) & ~1;
    if (w < 400 || w > SLI_MAX_W || h < 240 || h > SLI_MAX_H ||
        f->linesize[0] < w || f->linesize[1] < w / 2 || f->linesize[2] < w / 2)
        return;
    sli_ensure_thread();
    if (!g_sli.thread_up || pthread_mutex_trylock(&g_sli.lock) != 0)
        return;
    if (g_sli.job_type == 0) {
        for (int r = 0; r < h; ++r)
            memcpy(g_sli.y_buf + (size_t)r * (size_t)w, f->data[0] + (size_t)r * (size_t)f->linesize[0], (size_t)w);
        for (int r = 0; r < h / 2; ++r) {
            memcpy(g_sli.u_buf + (size_t)r * (size_t)(w / 2), f->data[1] + (size_t)r * (size_t)f->linesize[1], (size_t)(w / 2));
            memcpy(g_sli.v_buf + (size_t)r * (size_t)(w / 2), f->data[2] + (size_t)r * (size_t)f->linesize[2], (size_t)(w / 2));
        }
        g_sli.yuv_w = w;
        g_sli.yuv_h = h;
        g_sli.job_type = 2;
        g_sli.last_submit_ms = now;
        pthread_cond_signal(&g_sli.cond);
    }
    pthread_mutex_unlock(&g_sli.lock);
}

static void sli_session_end(void)
{
    pthread_mutex_lock(&g_sli.lock);
    g_sli.ring_head = g_sli.ring_tail = g_sli.ring_count = 0;
    g_sli.ring_write_off = 0;
    g_sli.ring_need_idr = 1;
    g_sli.flush_dec = 1;
    g_sli.job_type = 0;
    ++g_sli.generation;
    pthread_cond_signal(&g_sli.cond);
    pthread_mutex_unlock(&g_sli.lock);
    unlink(SLI_OUT_FILE);
    g_sli.sps_len = 0;
    g_sli.pps_len = 0;
    g_sli.au_has_idr = 0;
    g_sli.last_idr_queue_ms = 0;   /* first IDR of the next session queues at once */
    g_sli.last_idr_ms = 0;
    unlink(SLI_OUT_FILE);
}

#endif
