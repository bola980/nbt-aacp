// Host test: aa_mic_dsp conditioning (experimental rotary/call-audio work).
// SPDX-License-Identifier: GPL-3.0-only
//   g++ -std=gnu++0x -O1 -Wall -fsanitize=address,undefined src/android_auto/test_aa_mic_dsp_host.cpp -lm -o /tmp/test_mic
#include "aa_mic_dsp.hpp"
#include <math.h>
#include <stdio.h>
#include <string.h>
using namespace nbt::micdsp;
static int g_failed, g_checks;
static void check(bool ok, const char* what) { ++g_checks; if (!ok) ++g_failed; printf("%s  %s\n", ok ? "ok  " : "FAIL", what); }
int main() {
    // historical average + gain, below knee identity
    { Config c; c.gain = 4; c.dcBlock = false; Processor p(c);
      int16_t f[4] = {1000, 2000, 30000, -30000};
      check(p.frame(f, 4) == 6000, "average ch0+1 x4, other channels ignored"); }
    // single channel select
    { Config c; c.gain = 1; c.channel = 2; c.dcBlock = false; Processor p(c);
      int16_t f[4] = {100, 200, 300, 400};
      check(p.frame(f, 4) == 300, "channel select"); }
    // soft limiter: monotonic, bounded, identity below knee, bends above
    { bool bent = false;
      check(softLimit(20000, &bent) == 20000 && !bent, "limiter identity below knee");
      int prev = 0; bool mono = true, bounded = true;
      for (int v = 0; v <= 200000; v += 1000) { int y = softLimit(v, 0); if (y < prev) mono = false; if (y > 32767) bounded = false; prev = y; }
      check(mono && bounded, "limiter monotonic and bounded");
      check(softLimit(-100000, &bent) == -softLimit(100000, 0) && bent, "limiter odd-symmetric, bent flag"); }
    // loud sine at gain 4: no hard-clip plateau at 32767
    { Config c; c.gain = 4; c.dcBlock = false; Processor p(c);
      int plateau = 0;
      for (int i = 0; i < 16000; ++i) { int16_t f[1] = {(int16_t)(12000 * sin(2 * M_PI * 440 * i / 16000.0))};
          if (p.frame(f, 1) >= 32767) ++plateau; }
      check(plateau == 0 && p.stats.clipped > 0, "loud sine soft-limited, no hard plateau");
      check(p.stats.peak > 28000 && p.stats.rms() > 10000, "loud sine level sane"); }
    // DC offset removed
    { Config c; c.gain = 1; Processor p(c); int last = 0;
      for (int i = 0; i < 22050; ++i) { int16_t f[1] = {5000}; last = p.frame(f, 1); }
      check(last > -50 && last < 50, "DC blocker settles to ~0"); }
    // silence stays silence, gate silences low noise but passes speech
    { Config c; c.gain = 4; c.gate = 800; Processor p(c);
      int16_t quiet[1] = {50}; int q = 0;
      for (int i = 0; i < 1000; ++i) q = p.frame(quiet, 1);
      check(q == 0 && p.stats.gated > 0, "gate silences noise floor");
      int16_t loud[1] = {4000};
      check(p.frame(loud, 1) > 8000, "gate passes speech"); }
    // fractional gain
    { Config c; c.gain = 1.5; c.dcBlock = false; Processor p(c);
      int16_t f[1] = {1000}; check(p.frame(f, 1) == 1500, "fractional gain"); }
    printf("%d/%d checks passed\n", g_checks - g_failed, g_checks);
    return g_failed ? 1 : 0;
}
