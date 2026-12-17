// aa_mic_dsp: host-testable microphone conditioning for aa_mic (experimental).
// SPDX-License-Identifier: GPL-3.0-only
//
// One input frame (interleaved s16) -> mono sample: channel select or the historical average of channels 0 and 1,
// a one-pole DC blocker (the raw microphone bus can sit on an offset that wastes headroom and thumps on open),
// fractional gain, an optional noise gate (off by default), and a soft limiter instead of the old hard clip at
// gain x4 (hard clipping is heard as harsh static on loud speech). Below the knee the limiter is exact identity,
// so normal speech is bit-identical to plain gain.
#ifndef AA_MIC_DSP_HPP
#define AA_MIC_DSP_HPP

#include <math.h>
#include <stdint.h>

namespace nbt {
namespace micdsp {

struct Config {
    double gain;        // 0.25 .. 16 (default 4 raw, 1 prepro)
    int channel;        // -1 = average ch 0+1 (historical), else 0..7 single channel
    int gate;           // noise-gate threshold on |sample| after gain, 0 = off
    bool dcBlock;       // one-pole high-pass ~20 Hz at 16 kHz equivalent, applied at input rate
    Config() : gain(4.0), channel(-1), gate(0), dcBlock(true) {}
};

struct Stats {
    unsigned long samples;
    unsigned peak;          // after conditioning
    unsigned clipped;       // samples the limiter had to bend (would have hard-clipped)
    unsigned gated;         // samples silenced by the gate
    double energy;          // sum of squares after conditioning
    Stats() : samples(0), peak(0), clipped(0), gated(0), energy(0) {}
    double rms() const {
        if (!samples) return 0;
        const double m = energy / (double)samples;
        double x = m > 1 ? m : 1;
        for (int k = 0; k < 30; ++k) x = 0.5 * (x + m / x);
        return m > 0 ? x : 0;
    }
};

// Soft limiter: identity below 24000, smooth approach to 32767 above. Monotonic, odd-symmetric.
inline int softLimit(int v, bool* bent) {
    const int knee = 24000, ceil = 32767;
    const int a = v < 0 ? -v : v;
    if (bent) *bent = a > knee;
    if (a <= knee) return v;
    const double u = (double)(a - knee) / (double)(ceil - knee);
    const double y = knee + (ceil - knee) * tanh(u);   // slope 1 at the knee, asymptote at the ceiling
    int out = (int)(y + 0.5);
    if (out > ceil) out = ceil;
    return v < 0 ? -out : out;
}

struct Processor {
    Config cfg;
    double dcX, dcY;        // DC blocker state (input-rate)
    double gateEnv;         // gate envelope
    Stats stats;
    explicit Processor(const Config& c) : cfg(c), dcX(0), dcY(0), gateEnv(0) {}

    // one interleaved frame -> conditioned mono sample (before resampling)
    int frame(const int16_t* s, unsigned channels) {
        int cur;
        if (cfg.channel >= 0 && (unsigned)cfg.channel < channels) cur = s[cfg.channel];
        else if (channels > 1) cur = (s[0] + s[1]) / 2;
        else cur = s[0];
        double x = cur;
        if (cfg.dcBlock) {           // y = x - x1 + 0.995*y1
            const double y = x - dcX + 0.995 * dcY;
            dcX = x; dcY = y; x = y;
        }
        int v = (int)(x * cfg.gain + (x >= 0 ? 0.5 : -0.5));
        if (cfg.gate > 0) {
            const double a = v < 0 ? -v : v;
            gateEnv = a > gateEnv ? a : gateEnv * 0.999;   // fast attack, slow release
            if (gateEnv < cfg.gate) { ++stats.gated; v = 0; }
        }
        bool bent = false;
        v = softLimit(v, &bent);
        if (bent) ++stats.clipped;
        const unsigned a = v < 0 ? (unsigned)-v : (unsigned)v;
        if (a > stats.peak) stats.peak = a;
        stats.energy += (double)v * v;
        ++stats.samples;
        return v;
    }
};

} // namespace micdsp
} // namespace nbt

#endif // AA_MIC_DSP_HPP
