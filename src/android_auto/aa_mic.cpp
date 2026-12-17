// aa_mic: the car's microphone to the phone, see aa_mic.hpp.
#include "aa_mic.hpp"
#include "aa_session.hpp"
#include "aa_mic_dsp.hpp"
#include <time.h>
#include <dlfcn.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

namespace nbt {
namespace mic {
namespace {

// A2I client configuration: the layout aa_media_out uses for playback; direction 1 = capture.
#pragma pack(push, 4)
struct A2ICfg {
    uint32_t magic, direction, field_08, mode, buffer_size, channels, bytes_per_sample, sample_rate, field_20;
    const char* endpoint_name;
    uint32_t channel_type, field_2c, sample_bits, field_34, timeout_ms, reserved[4];
};
#pragma pack(pop)
typedef int (*open_t)(void**, const A2ICfg*);
typedef int (*handle_t)(void*);
typedef int (*close_t)(void**);
typedef int (*getbuf_t)(void*, void**, size_t*);
typedef const char* (*err_t)(int);

const uint32_t kCookieFactory = 0x0ABABABAu;   // the factory capture setting: no automatic start, Start is called
const unsigned kOutRate = 16000;               // what the phone expects: 16 kHz mono 16-bit
const unsigned kChunk = 256;                   // samples per message to the phone (16 ms)

void* g_lib = 0;
open_t a_open = 0;
handle_t a_start = 0, a_stop = 0, a_notify = 0;
close_t a_close = 0;
getbuf_t a_getbuf = 0;
err_t a_err = 0;

AASession* g_session = 0;
pthread_t g_thread;
bool g_threadOn = false;
pthread_mutex_t g_m = PTHREAD_MUTEX_INITIALIZER;
pthread_cond_t g_c = PTHREAD_COND_INITIALIZER;
bool g_want = false, g_quit = false;   // guarded by g_m

const char* g_endpoint = "/output_multich_0";
unsigned g_rate = 22050, g_channels = 4;
double g_gain = 4.0;
bool g_prepro = false;         // build2 opt-in: natp MIC_Prepro only when enabled (see start()), raw default
double g_preproGain = 1.0;
int g_channel = -1, g_gate = 0;
bool g_debug = false;
bool g_stock = true;           // strict bypass: no mic feature/override -> upstream test/next capture verbatim
unsigned g_diagSeconds = 0;    // parked diagnostic: record this many seconds to kDiagWav (0 = off)
const char* const kDiagWav = "/fs/ram3/nbt-aa-mic-diag.wav";
const char* const kPreproWant = "/fs/ram3/nbt-cp-siri-mic-want";   // shared with nbt_knob's scenario handshake
const char* const kPreproOk = "/fs/ram3/nbt-cp-siri-mic-ok";
const char* const kPkg = "/var/opt/hmi/data/rw/NbtAndroidAutoRT/";

bool wanted() {
    pthread_mutex_lock(&g_m);
    const bool w = g_want && !g_quit;
    pthread_mutex_unlock(&g_m);
    return w;
}

// session thread: never blocks
// nbt_knob: while this file exists and another source plays, connection b8 mutes it (as for a prompt)
const char* const kMicOpen = "/fs/ram3/nbt-aa-mic";

void onRequest(bool open, void*) {
    if (open) { if (FILE* f = fopen(kMicOpen, "w")) fclose(f); }
    else unlink(kMicOpen);
    pthread_mutex_lock(&g_m);
    g_want = open;
    pthread_cond_broadcast(&g_c);
    pthread_mutex_unlock(&g_m);
    printf("AA_MIC phone %s the microphone\n", open ? "opened" : "closed");
}

long long nowMs() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

// Parked diagnostic (NBT_MIC_DIAG / package file mic-diag, seconds, capped 60): the conditioned 16 kHz mono
// exactly as sent to the phone, to /fs/ram3 (RAM only, gone at reboot). Off by default.
struct Diag {
    FILE* f;
    unsigned left;   // samples still to record
    Diag() : f(0), left(0) {}
    void open(unsigned seconds) {
        if (!seconds) return;
        if (seconds > 60) seconds = 60;
        f = fopen(kDiagWav, "wb");
        if (!f) { printf("AA_MIC diag: cannot write %s\n", kDiagWav); return; }
        left = seconds * kOutRate;
        const unsigned data = left * 2;
        uint8_t h[44] = {0};
        memcpy(h, "RIFF", 4); memcpy(h + 8, "WAVEfmt ", 8); memcpy(h + 36, "data", 4);
        const unsigned riff = 36 + data, fmt = 16, rate = kOutRate, byteRate = kOutRate * 2;
        memcpy(h + 4, &riff, 4); memcpy(h + 16, &fmt, 4);
        h[20] = 1; h[22] = 1;                       // PCM, mono
        memcpy(h + 24, &rate, 4); memcpy(h + 28, &byteRate, 4);
        h[32] = 2; h[34] = 16;                      // block align, bits
        memcpy(h + 40, &data, 4);
        fwrite(h, 1, 44, f);
        printf("AA_MIC diag: recording %u s to %s\n", seconds, kDiagWav);
    }
    void put(const int16_t* s, unsigned n) {
        if (!f || !left) return;
        if (n > left) n = left;
        fwrite(s, 2, n, f);
        left -= n;
        if (!left) close();
    }
    void close() {
        if (!f) return;
        fclose(f); f = 0;
        printf("AA_MIC diag: %s complete\n", kDiagWav);
    }
};

// Strict bypass (car-test-aio guard): mic feature OFF and no diag/debug/gain/channel/gate override means
// this upstream test/next capture runs verbatim: (s[0]+s[1])/2 downmix, gain x4 after interpolation, hard
// clip, original peak/rms. No DSP object, no DC blocker/limiter, no prepro scenario, no extra thread.
// Only deviation: empty/failed getbuf sleeps 1 ms instead of spinning (bug fix, no audio alteration).
void captureStock() {
    A2ICfg cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.magic = 0x02000000; cfg.direction = 1; cfg.field_08 = 1; cfg.mode = 8; cfg.buffer_size = 2048;
    cfg.channels = g_channels; cfg.bytes_per_sample = 2; cfg.sample_rate = g_rate; cfg.endpoint_name = g_endpoint;
    cfg.channel_type = g_channels == 1 ? 0 : 1; cfg.sample_bits = 0; cfg.field_34 = kCookieFactory; cfg.timeout_ms = 2000;
    void* h = 0;
    int rc = a_open(&h, &cfg);
    if (rc || !h) {
        printf("AA_MIC A2I_Client_Open(%s) rc=%d %s: no car microphone this time\n", g_endpoint, rc,
               rc && a_err ? a_err(rc) : "");
        return;
    }
    rc = a_start(h);
    if (rc) {
        printf("AA_MIC A2I_Client_Start rc=%d %s\n", rc, a_err ? a_err(rc) : "");
        a_close(&h);
        return;
    }
    printf("AA_MIC car microphone open (%s, %u Hz %u ch -> 16 kHz mono, gain x%u)\n", g_endpoint, g_rate, g_channels,
           (unsigned)g_gain);
    int16_t out[kChunk];
    unsigned n = 0, pos = 0, peak = 0;
    int prev = 0;
    unsigned long frames = 0, chunks = 0, failures = 0;
    double energy = 0;
    unsigned long samples = 0;
    while (wanted()) {
        if (a_notify(h)) {
            ++failures;
            usleep(1000);
            continue;
        }
        void* buf = 0;
        size_t size = 0;
        if (a_getbuf(h, &buf, &size) || !buf || !size) { usleep(1000); continue; }   // empty-read spin fix only
        const int16_t* s = (const int16_t*)buf;
        const size_t count = size / (2 * g_channels);
        frames += count;
        for (size_t f = 0; f < count; ++f, s += g_channels) {
            const int cur = g_channels > 1 ? (s[0] + s[1]) / 2 : s[0];
            while (pos < kOutRate) {
                int v = (prev + (int)(((long long)(cur - prev) * (long long)pos) / (long long)kOutRate)) * (int)g_gain;
                if (v > 32767) v = 32767;
                if (v < -32768) v = -32768;
                const unsigned a = v < 0 ? -v : v;
                if (a > peak) peak = a;
                energy += (double)v * v;
                ++samples;
                out[n++] = (int16_t)v;
                if (n == kChunk) {
                    g_session->postMicData((const uint8_t*)out, sizeof(out));
                    ++chunks;
                    n = 0;
                }
                pos += g_rate;
            }
            pos -= kOutRate;
            prev = cur;
        }
    }
    const int stop = a_stop(h);
    const int closed = a_close(&h);
    double rms = 0;
    if (samples) {
        const double m = energy / samples;
        double x = m > 1 ? m : 1;
        for (int k = 0; k < 30; ++k) x = 0.5 * (x + m / x);
        rms = m > 0 ? x : 0;
    }
    printf("AA_MIC car microphone closed: %lu frames in, %lu chunks to the phone, level peak %u rms %d (of 32767), "
           "%lu notification failures, stop rc=%d, close rc=%d\n", frames, chunks, peak, (int)rms, failures, stop,
           closed);
}

// One capture while the phone keeps the microphone open. natp's noise-reduced MIC_Prepro first when nbt_knob's
// AmxServerRecognition scenario answers (the CarPlay Siri path; raw bus has no noise reduction and no echo
// cancellation, which is heard as static and far-end echo on calls), raw /output_multich_0 as fallback and
// whenever a BMW telephone connection takes the bus (knob removes the scenario; capture then fails over on the
// next phone request, never mid-call switching under the phone).
void capture() {
    if (g_stock) { captureStock(); return; }   // OFF = completely bypassed, see captureStock
    const char* endpoint = g_endpoint;
    unsigned rate = g_rate, channels = g_channels;
    double gain = g_gain;
    bool prepro = false;
    if (g_prepro && !getenv("NBT_MIC_ENDPOINT")) {
        if (FILE* f = fopen(kPreproWant, "w")) fclose(f);
        const long long t0 = nowMs();
        while (wanted() && nowMs() - t0 < 800 && access(kPreproOk, F_OK)) usleep(20000);
        if (access(kPreproOk, F_OK) == 0) {
            prepro = true;
            endpoint = "/output_mono_MIC_Prepro";
            rate = 44100; channels = 1; gain = g_preproGain;
        }
        printf("AA_MIC %s after %lld ms\n", prepro ? "natp noise-reduced microphone" : "raw microphones (no prepro)",
               nowMs() - t0);
    }
    void* h = 0;
    for (int attempt = 0; attempt < 2; ++attempt) {
        A2ICfg cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.magic = 0x02000000; cfg.direction = 1; cfg.field_08 = 1; cfg.mode = 8; cfg.buffer_size = 2048;
        cfg.channels = channels; cfg.bytes_per_sample = 2; cfg.sample_rate = rate; cfg.endpoint_name = endpoint;
        cfg.channel_type = channels == 1 ? 0 : 1; cfg.sample_bits = 0; cfg.field_34 = kCookieFactory;
        cfg.timeout_ms = 2000;
        int rc = a_open(&h, &cfg);
        if (!rc && h) rc = a_start(h);
        if (!rc && h) break;
        printf("AA_MIC A2I open/start(%s) rc=%d %s\n", endpoint, rc, rc && a_err ? a_err(rc) : "");
        if (h) { a_close(&h); h = 0; }
        if (!prepro) break;
        prepro = false; endpoint = g_endpoint; rate = g_rate; channels = g_channels; gain = g_gain;
        printf("AA_MIC prepro failed, raw microphones\n");
    }
    if (!h) {
        if (g_prepro) unlink(kPreproWant);
        printf("AA_MIC no car microphone this time\n");
        return;
    }
    printf("AA_MIC car microphone open (%s, %u Hz %u ch -> 16 kHz mono, gain x%.2f%s%s)\n", endpoint, rate, channels,
           gain, g_debug ? ", debug" : "", g_diagSeconds ? ", diag" : "");
    micdsp::Config dc;
    dc.gain = gain; dc.channel = g_channel; dc.gate = g_gate;
    micdsp::Processor dsp(dc);
    Diag diag;
    diag.open(g_diagSeconds);
    int16_t out[kChunk];
    unsigned n = 0, pos = 0;
    int prev = 0;
    unsigned long frames = 0, chunks = 0, failures = 0, empty = 0;
    long long nextDebug = nowMs() + 1000;
    micdsp::Stats lastStats;
    while (wanted()) {
        if (a_notify(h)) {
            ++failures;
            usleep(1000);
            continue;
        }
        void* buf = 0;
        size_t size = 0;
        if (a_getbuf(h, &buf, &size) || !buf || !size) { ++empty; usleep(1000); continue; }   // build2: no empty-read spin
        const int16_t* s = (const int16_t*)buf;
        const size_t count = size / (2 * channels);
        frames += count;
        for (size_t f = 0; f < count; ++f, s += channels) {
            const int cur = dsp.frame(s, channels);
            while (pos < kOutRate) {                // outputs falling between prev and cur
                int v = prev + (int)(((long long)(cur - prev) * (long long)pos) / (long long)kOutRate);
                out[n++] = (int16_t)v;
                if (n == kChunk) {
                    g_session->postMicData((const uint8_t*)out, sizeof(out));
                    diag.put(out, kChunk);
                    ++chunks;
                    n = 0;
                }
                pos += rate;                        // one output = rate / 16000 input samples
            }
            pos -= kOutRate;                        // one input sample = 16000 units
            prev = cur;
        }
        if (g_debug && nowMs() >= nextDebug) {
            nextDebug = nowMs() + 1000;
            printf("AA_MIC level: peak %u rms %d clipped %lu gated %lu failures %lu empty %lu (1 s)\n",
                   dsp.stats.peak, (int)dsp.stats.rms(), (unsigned long)(dsp.stats.clipped - lastStats.clipped),
                   (unsigned long)(dsp.stats.gated - lastStats.gated), failures, empty);
            lastStats = dsp.stats;
            dsp.stats.peak = 0; dsp.stats.energy = 0; dsp.stats.samples = 0;
        }
    }
    diag.close();
    if (g_prepro) unlink(kPreproWant);
    const int stop = a_stop(h);
    const int closed = a_close(&h);
    printf("AA_MIC car microphone closed: %lu frames in, %lu chunks to the phone, level peak %u rms %d (of 32767), "
           "clipped %lu, gated %lu, %lu notification failures, %lu empty buffers, stop rc=%d, close rc=%d\n",
           frames, chunks, dsp.stats.peak, (int)dsp.stats.rms(), (unsigned long)dsp.stats.clipped, (unsigned long)dsp.stats.gated, failures,
           empty, stop, closed);
}

void* thread(void*) {
    for (;;) {
        pthread_mutex_lock(&g_m);
        while (!g_want && !g_quit) pthread_cond_wait(&g_c, &g_m);
        const bool quit = g_quit;
        pthread_mutex_unlock(&g_m);
        if (quit) break;
        capture();
        // the phone closed it (or opening failed): wait for the next request, not for the same one again
        pthread_mutex_lock(&g_m);
        while (g_want && !g_quit) pthread_cond_wait(&g_c, &g_m);
        pthread_mutex_unlock(&g_m);
    }
    return 0;
}


double envDouble(const char* name, double def, double lo, double hi) {
    const char* e = getenv(name);
    if (!e || !*e) return def;
    const double v = strtod(e, 0);
    return v >= lo && v <= hi ? v : def;
}
double pkgDouble(const char* name, double def, double lo, double hi) {
    char path[128];
    snprintf(path, sizeof(path), "%s%s", kPkg, name);
    FILE* f = fopen(path, "r");
    if (!f) return def;
    char b[32] = {0};
    const bool ok = fgets(b, sizeof(b), f) != 0;
    fclose(f);
    if (!ok) return def;
    const double v = strtod(b, 0);
    return v >= lo && v <= hi ? v : def;
}
unsigned pkgUnsigned(const char* name, unsigned def, unsigned hi) {
    return (unsigned)pkgDouble(name, def, 0, hi);
}
unsigned envUnsigned(const char* name, unsigned def, unsigned lo, unsigned hi) {
    const char* e = getenv(name);
    if (!e || !*e) return def;
    const unsigned v = (unsigned)strtoul(e, 0, 10);
    return v >= lo && v <= hi ? v : def;
}

} // namespace

bool start(AASession& session) {
    const char* e = getenv("NBT_MIC");
    if (e && !strcmp(e, "0")) {
        printf("AA_MIC off (NBT_MIC=0)\n");
        return false;
    }
    if (!g_lib) {
        g_lib = dlopen("/opt/sys/lib/liba2i_client.so", RTLD_NOW);
        if (!g_lib) {
            printf("AA_MIC liba2i_client not loaded: %s\n", dlerror());
            return false;
        }
        a_open = (open_t)dlsym(g_lib, "A2I_Client_Open");
        a_start = (handle_t)dlsym(g_lib, "A2I_Client_Start");
        a_stop = (handle_t)dlsym(g_lib, "A2I_Client_Stop");
        a_notify = (handle_t)dlsym(g_lib, "A2I_Client_GetNotification");
        a_close = (close_t)dlsym(g_lib, "A2I_Client_Close");
        a_getbuf = (getbuf_t)dlsym(g_lib, "A2I_Client_GetBuffer");
        a_err = (err_t)dlsym(g_lib, "A2I_Client_GetErrorDescription");
        if (!a_open || !a_start || !a_stop || !a_notify || !a_close || !a_getbuf) {
            printf("AA_MIC liba2i_client symbols missing\n");
            g_lib = 0;
            return false;
        }
    }
    const char* ep = getenv("NBT_MIC_ENDPOINT");
    if (ep && *ep) g_endpoint = ep;
    g_rate = envUnsigned("NBT_MIC_RATE", 22050, 8000, 96000);
    g_channels = envUnsigned("NBT_MIC_CHANNELS", 4, 1, 8);
    g_gain = envDouble("NBT_MIC_GAIN", 0, 0.25, 16);
    if (!g_gain) g_gain = pkgDouble("mic-gain", 4.0, 0.25, 16);
    g_preproGain = envDouble("NBT_MIC_PREPRO_GAIN", 1.0, 0.25, 16);
    // build2: prepro is OPT-IN (ghreyy59: default path unchanged until multi-phone car results):
    // NBT_MIC_PREPRO=1 or package flag mic-prepro-on; mic-prepro-off still forces raw.
    g_prepro = (envUnsigned("NBT_MIC_PREPRO", 0, 0, 1) ||
                access("/var/opt/hmi/data/rw/NbtAndroidAutoRT/mic-prepro-on", F_OK) == 0) &&
               access("/var/opt/hmi/data/rw/NbtAndroidAutoRT/mic-prepro-off", F_OK);
    g_channel = (int)envUnsigned("NBT_MIC_CHANNEL", 99, 0, 99); if (g_channel == 99) g_channel = -1;
    g_gate = (int)envUnsigned("NBT_MIC_GATE", 0, 0, 16000);
    g_debug = envUnsigned("NBT_MIC_DEBUG", 0, 0, 1) || !access("/var/opt/hmi/data/rw/NbtAndroidAutoRT/mic-debug", F_OK);
    g_diagSeconds = envUnsigned("NBT_MIC_DIAG", 0, 0, 60);
    if (!g_diagSeconds) g_diagSeconds = pkgUnsigned("mic-diag", 0, 60);
    // Strict bypass gate: any mic feature or override opts into the DSP path; otherwise stock upstream.
    const bool gainOverride = (getenv("NBT_MIC_GAIN") && *getenv("NBT_MIC_GAIN")) ||
                              access("/var/opt/hmi/data/rw/NbtAndroidAutoRT/mic-gain", F_OK) == 0;
    g_stock = !g_prepro && !g_debug && !g_diagSeconds && g_channel == -1 && g_gate == 0 && !gainOverride;
    g_session = &session;
    g_want = g_quit = false;
    if (pthread_create(&g_thread, 0, thread, 0)) {
        printf("AA_MIC thread not started\n");
        return false;
    }
    g_threadOn = true;
    session.setMicRequestCallback(onRequest, 0);
    printf("AA_MIC ready: car microphone on the phone's request (%s, gain x%.2f, prepro %s)\n", g_endpoint, g_gain, g_prepro ? "on" : "off");
    return true;
}

void stop() {
    if (!g_threadOn) return;
    pthread_mutex_lock(&g_m);
    g_quit = true;
    pthread_cond_broadcast(&g_c);
    pthread_mutex_unlock(&g_m);
    pthread_join(g_thread, 0);
    g_threadOn = false;
    unlink(kMicOpen);
}

} // namespace mic
} // namespace nbt
