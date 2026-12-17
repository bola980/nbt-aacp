// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Rotary-only Android Auto input descriptor (experimental, car-unvalidated).
//
// The ServiceDiscoveryResponse is Google's canned DHU protobuf blob, patched
// byte-wise at runtime (patches/nbt-aad-zz-sensor-gps.patch). Its input
// channel 7 declares a TouchScreen (input source field 2, 1280x480 in the
// blob, height rewritten by patchTouchConfig) and a TouchPad (field 3)
// that a non-touch NBT screen does not have, so apps that trust the
// descriptor (Spotify search) strand rotary focus on touch-only targets.
// patchInputConfig rebuilds channel 7 omitting only the TouchScreen and
// TouchPad submessages: the packed keycodes (input source field 1:
// HOME/BACK/CALL, DPAD, SEARCH, steering 87/88, rotary 65536..65543) and
// every other channel are copied byte for byte. Disabled, or on any parse
// error, the blob is untouched.
//
// This header is the host-testable copy of the logic; the runtime copy lives
// in patches/nbt-aad-sdr_builder-rotary-only.patch (sdr_builder.cpp in the
// external NBT-AAD core), gated by NBT_INPUT_ROTARY_ONLY=1. Keep them in sync.
#ifndef SDR_INPUT_CONFIG_HPP
#define SDR_INPUT_CONFIG_HPP

#include <stddef.h>
#include <stdint.h>
#include <vector>

namespace sdrcfg {

inline bool getVarint(const uint8_t* p, size_t n, size_t& pos, uint64_t& v) {
    v = 0;
    int sh = 0;
    while (pos < n && sh < 64) {
        const uint8_t b = p[pos++];
        v |= (uint64_t)(b & 0x7f) << sh;
        if (!(b & 0x80)) return true;
        sh += 7;
    }
    return false;
}

inline void putVarint(std::vector<uint8_t>& o, uint64_t v) {
    while (v >= 0x80) { o.push_back((uint8_t)(v | 0x80)); v >>= 7; }
    o.push_back((uint8_t)v);
}

inline void putLen(std::vector<uint8_t>& o, int field, const uint8_t* d, size_t n) {
    putVarint(o, ((uint64_t)field << 3) | 2);
    putVarint(o, n);
    if (n) o.insert(o.end(), d, d + n);
}

// Skips one field value at p[pos] (wire type wt); false on a parse error.
inline bool skipValue(const uint8_t* p, size_t n, size_t& pos, int wt) {
    if (wt == 0) { uint64_t x; return getVarint(p, n, pos, x); }
    if (wt == 2) { uint64_t l; if (!getVarint(p, n, pos, l) || l > n - pos) return false; pos += (size_t)l; return true; }
    if (wt == 5) { if (n - pos < 4) return false; pos += 4; return true; }
    if (wt == 1) { if (n - pos < 8) return false; pos += 8; return true; }
    return false;
}

// Copies an InputSource message dropping fields 2 (TouchScreen) and 3
// (TouchPad). Sets *dropped when either was present; false on parse error.
inline bool stripTouchFields(const uint8_t* p, size_t n, std::vector<uint8_t>& out, bool& dropped) {
    dropped = false;
    size_t pos = 0;
    while (pos < n) {
        const size_t start = pos;
        uint64_t key;
        if (!getVarint(p, n, pos, key)) return false;
        const int f = (int)(key >> 3), wt = (int)(key & 7);
        if (!skipValue(p, n, pos, wt)) return false;
        if ((f == 2 || f == 3) && wt == 2) { dropped = true; continue; }
        out.insert(out.end(), p + start, p + pos);
    }
    return true;
}

// Copies a ChannelDescriptor; when it is channel 7, its input source
// (field 4) goes through stripTouchFields. *changed is set only when a
// TouchScreen or TouchPad was actually removed. False on a parse error.
inline bool rebuildChannel(const uint8_t* p, size_t n, std::vector<uint8_t>& out, bool& changed) {
    changed = false;
    uint64_t cid = 0;
    bool haveId = false;
    size_t pos = 0;
    while (pos < n) {
        uint64_t key;
        if (!getVarint(p, n, pos, key)) return false;
        const int f = (int)(key >> 3), wt = (int)(key & 7);
        if (f == 1 && wt == 0) { if (!getVarint(p, n, pos, cid)) return false; haveId = true; }
        else if (!skipValue(p, n, pos, wt)) return false;
    }
    pos = 0;
    while (pos < n) {
        const size_t start = pos;
        uint64_t key;
        if (!getVarint(p, n, pos, key)) return false;
        const int f = (int)(key >> 3), wt = (int)(key & 7);
        const size_t valStart = pos;
        if (!skipValue(p, n, pos, wt)) return false;
        if (haveId && cid == 7 && f == 4 && wt == 2) {
            size_t q = valStart;
            uint64_t l = 0;
            if (!getVarint(p, n, q, l) || q + l != pos) return false;
            std::vector<uint8_t> sub;
            bool dropped = false;
            if (!stripTouchFields(p + q, (size_t)l, sub, dropped)) return false;
            if (dropped) {
                putLen(out, 4, sub.empty() ? (const uint8_t*)NULL : &sub[0], sub.size());
                changed = true;
                continue;
            }
        }
        out.insert(out.end(), p + start, p + pos);
    }
    return true;
}

// Rotary-only input: rebuild channel 7 without the TouchScreen and
// TouchPad submessages. Returns true when the descriptor changed.
// Disabled, empty, malformed or already touch-free input leaves sdr
// byte-identical.
inline bool patchInputConfig(std::vector<uint8_t>& sdr, bool rotaryOnly) {
    if (!rotaryOnly || sdr.empty()) return false;
    std::vector<uint8_t> out;
    const size_t n = sdr.size();
    size_t pos = 0;
    bool changed = false;
    while (pos < n) {
        const size_t start = pos;
        uint64_t key;
        if (!getVarint(&sdr[0], n, pos, key)) return false;
        const int f = (int)(key >> 3), wt = (int)(key & 7);
        const size_t valStart = pos;
        if (!skipValue(&sdr[0], n, pos, wt)) return false;
        if (f == 1 && wt == 2) {
            size_t q = valStart;
            uint64_t l = 0;
            if (!getVarint(&sdr[0], n, q, l) || q + l != pos) return false;
            std::vector<uint8_t> sub;
            bool chChanged = false;
            if (!rebuildChannel(&sdr[0] + q, (size_t)l, sub, chChanged)) return false;
            if (chChanged) {
                putLen(out, 1, sub.empty() ? (const uint8_t*)NULL : &sub[0], sub.size());
                changed = true;
                continue;
            }
        }
        out.insert(out.end(), &sdr[0] + start, &sdr[0] + pos);
    }
    if (changed) sdr.swap(out);
    return changed;
}

} // namespace sdrcfg

#endif
