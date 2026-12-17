// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Host test for sdr_input_config.hpp: rotary-only input descriptor.
// Build: g++ -std=gnu++0x -O1 -Wall -Wextra -fsanitize=address,undefined -o /tmp/test_sdr_input test_sdr_input_config_host.cpp
#include "sdr_input_config.hpp"
#include <cstdio>
#include <cstring>

static int checks = 0, failed = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failed; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); } } while (0)

using sdrcfg::getVarint;
using sdrcfg::putLen;
using sdrcfg::putVarint;
using sdrcfg::skipValue;

static void putFieldVarint(std::vector<uint8_t>& o, int field, uint64_t v) {
    putVarint(o, ((uint64_t)field << 3) | 0);
    putVarint(o, v);
}

// The DHU blob's channel 7 shape: descriptor{id=7, input_source=4{
//   keycodes=1 (packed), touchscreen=2{1280,480,2,0}, touchpad=3{240,240,...}, 5=0}}
static std::vector<uint8_t> makeSdr(bool withTouch = true, bool withPad = true) {
    static const int kKeys[] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,
                                81,84,85,87,88,126,127,268,269,270,271,
                                65536,65537,65538,65539,65540,65541,65542,65543};
    std::vector<uint8_t> keys;
    for (size_t i = 0; i < sizeof(kKeys) / sizeof(kKeys[0]); ++i) putVarint(keys, (uint64_t)kKeys[i]);
    std::vector<uint8_t> touch;
    putFieldVarint(touch, 1, 1280);
    putFieldVarint(touch, 2, 480);
    putFieldVarint(touch, 3, 2);
    putFieldVarint(touch, 4, 0);
    std::vector<uint8_t> pad;
    putFieldVarint(pad, 1, 240);
    putFieldVarint(pad, 2, 240);
    putFieldVarint(pad, 3, 1);
    std::vector<uint8_t> input;
    putLen(input, 1, &keys[0], keys.size());
    if (withTouch) putLen(input, 2, &touch[0], touch.size());
    if (withPad) putLen(input, 3, &pad[0], pad.size());
    putFieldVarint(input, 5, 0);
    std::vector<uint8_t> ch7;
    putFieldVarint(ch7, 1, 7);
    putLen(ch7, 4, &input[0], input.size());
    std::vector<uint8_t> ch1;
    putFieldVarint(ch1, 1, 1);
    std::vector<uint8_t> sensors;
    putLen(sensors, 1, (const uint8_t*)"\x08\x0a", 2);
    putLen(ch1, 2, &sensors[0], sensors.size());
    std::vector<uint8_t> sdr;
    putLen(sdr, 1, &ch1[0], ch1.size());
    putLen(sdr, 1, &ch7[0], ch7.size());
    putLen(sdr, 2, (const uint8_t*)"Google", 6);   // identity string field
    putFieldVarint(sdr, 6, 0);
    return sdr;
}

// Walks sdr -> channel 7 -> input source; reports touchscreen presence and
// the packed keycodes. Returns false on a parse error.
static bool inspect(const std::vector<uint8_t>& sdr, bool& hasTouch, bool& hasPad,
                    std::vector<uint64_t>& keycodes) {
    hasTouch = hasPad = false;
    keycodes.clear();
    size_t pos = 0;
    const size_t n = sdr.size();
    while (pos < n) {
        uint64_t key;
        if (!getVarint(&sdr[0], n, pos, key)) return false;
        const int f = (int)(key >> 3), wt = (int)(key & 7);
        const size_t valStart = pos;
        if (!skipValue(&sdr[0], n, pos, wt)) return false;
        if (f != 1 || wt != 2) continue;
        size_t q = valStart;
        uint64_t l = 0;
        if (!getVarint(&sdr[0], n, q, l)) return false;
        const uint8_t* ch = &sdr[0] + q;
        const size_t chn = (size_t)l;
        size_t p2 = 0;
        uint64_t cid = 0;
        const uint8_t* input = NULL;
        size_t inputn = 0;
        while (p2 < chn) {
            uint64_t k2;
            if (!getVarint(ch, chn, p2, k2)) return false;
            const int f2 = (int)(k2 >> 3), wt2 = (int)(k2 & 7);
            const size_t v2 = p2;
            if (!skipValue(ch, chn, p2, wt2)) return false;
            if (f2 == 1 && wt2 == 0) {
                size_t t = v2;
                if (!getVarint(ch, chn, t, cid)) return false;
            } else if (f2 == 4 && wt2 == 2) {
                size_t t = v2;
                uint64_t l2 = 0;
                if (!getVarint(ch, chn, t, l2)) return false;
                input = ch + t;
                inputn = (size_t)l2;
            }
        }
        if (cid != 7 || !input) continue;
        size_t p3 = 0;
        while (p3 < inputn) {
            uint64_t k3;
            if (!getVarint(input, inputn, p3, k3)) return false;
            const int f3 = (int)(k3 >> 3), wt3 = (int)(k3 & 7);
            const size_t v3 = p3;
            if (!skipValue(input, inputn, p3, wt3)) return false;
            if (f3 == 2 && wt3 == 2) hasTouch = true;
            if (f3 == 3 && wt3 == 2) hasPad = true;
            if (f3 == 1 && wt3 == 2) {
                size_t t = v3;
                uint64_t l3 = 0;
                if (!getVarint(input, inputn, t, l3)) return false;
                const size_t end = t + (size_t)l3;
                while (t < end) {
                    uint64_t code;
                    if (!getVarint(input, end, t, code)) return false;
                    keycodes.push_back(code);
                }
            }
        }
    }
    return true;
}

static bool has(const std::vector<uint64_t>& v, uint64_t x) {
    for (size_t i = 0; i < v.size(); ++i) if (v[i] == x) return true;
    return false;
}

int main() {
    const std::vector<uint8_t> orig = makeSdr();
    bool touch = false, pad = false;
    std::vector<uint64_t> keys;
    CHECK(inspect(orig, touch, pad, keys));
    CHECK(touch && pad);
    CHECK(keys.size() == 42);

    // Disabled: byte-identical, reports no change.
    std::vector<uint8_t> off = orig;
    CHECK(!sdrcfg::patchInputConfig(off, false));
    CHECK(off == orig);

    // Enabled: TouchScreen and TouchPad stripped, keycodes preserved,
    // blob shrinks by exactly both fields (12 + 10 bytes incl. key+len).
    std::vector<uint8_t> on = orig;
    CHECK(sdrcfg::patchInputConfig(on, true));
    CHECK(on.size() == orig.size() - 22);
    CHECK(inspect(on, touch, pad, keys));
    CHECK(!touch);
    CHECK(!pad);
    CHECK(keys.size() == 42);
    const int kMust[] = {3,4,5,19,20,21,22,23,84,87,88,
                         65536,65537,65538,65539,65540,65541,65542,65543};
    for (size_t i = 0; i < sizeof(kMust) / sizeof(kMust[0]); ++i)
        CHECK(has(keys, (uint64_t)kMust[i]));

    // TouchPad alone (no TouchScreen) is still stripped and reported.
    const std::vector<uint8_t> padOnlyOrig = makeSdr(false, true);
    std::vector<uint8_t> padOnly = padOnlyOrig;
    CHECK(sdrcfg::patchInputConfig(padOnly, true));
    CHECK(padOnly.size() == padOnlyOrig.size() - 10);
    CHECK(inspect(padOnly, touch, pad, keys));
    CHECK(!touch && !pad);
    CHECK(keys.size() == 42);

    // TouchScreen alone (no TouchPad) is still stripped and reported.
    const std::vector<uint8_t> touchOnlyOrig = makeSdr(true, false);
    std::vector<uint8_t> touchOnly = touchOnlyOrig;
    CHECK(sdrcfg::patchInputConfig(touchOnly, true));
    CHECK(touchOnly.size() == touchOnlyOrig.size() - 12);
    CHECK(inspect(touchOnly, touch, pad, keys));
    CHECK(!touch && !pad);
    CHECK(keys.size() == 42);

    // Neither field present: enabled pass is a byte-identical no-op.
    const std::vector<uint8_t> neitherOrig = makeSdr(false, false);
    std::vector<uint8_t> neither = neitherOrig;
    CHECK(!sdrcfg::patchInputConfig(neither, true));
    CHECK(neither == neitherOrig);

    // Another channel carrying fields 2/3 in its input source is copied
    // byte for byte; only channel 7 loses its TouchScreen/TouchPad.
    std::vector<uint8_t> otherTouch, otherPad, otherInput, otherCh, otherField;
    putFieldVarint(otherTouch, 1, 800);
    putFieldVarint(otherPad, 1, 100);
    putLen(otherInput, 2, &otherTouch[0], otherTouch.size());
    putLen(otherInput, 3, &otherPad[0], otherPad.size());
    putFieldVarint(otherCh, 1, 8);
    putLen(otherCh, 4, &otherInput[0], otherInput.size());
    putLen(otherField, 1, &otherCh[0], otherCh.size());
    std::vector<uint8_t> withOther = otherField;
    withOther.insert(withOther.end(), orig.begin(), orig.end());
    const size_t withOtherSize = withOther.size();
    CHECK(sdrcfg::patchInputConfig(withOther, true));
    CHECK(withOther.size() == withOtherSize - 22);
    CHECK(memcmp(&withOther[0], &otherField[0], otherField.size()) == 0);
    CHECK(inspect(withOther, touch, pad, keys));
    CHECK(!touch && !pad);
    CHECK(keys.size() == 42);

    // Idempotent: a second pass changes nothing.
    std::vector<uint8_t> again = on;
    CHECK(!sdrcfg::patchInputConfig(again, true));
    CHECK(again == on);

    // Other channels and identity fields survive byte for byte: everything
    // before channel 7 and after it is unchanged.
    CHECK(on.size() > 20 && memcmp(&on[0], &orig[0], 10) == 0);
    CHECK(memcmp(&on[on.size() - 10], &orig[orig.size() - 10], 10) == 0);

    // Malformed input is left untouched.
    std::vector<uint8_t> bad = orig;
    bad[3] = 0xFF;
    const std::vector<uint8_t> badCopy = bad;
    CHECK(!sdrcfg::patchInputConfig(bad, true));
    CHECK(bad == badCopy);
    std::vector<uint8_t> trunc(orig.begin(), orig.begin() + 20);
    const std::vector<uint8_t> truncCopy = trunc;
    CHECK(!sdrcfg::patchInputConfig(trunc, true));
    CHECK(trunc == truncCopy);
    std::vector<uint8_t> empty;
    CHECK(!sdrcfg::patchInputConfig(empty, true));
    CHECK(empty.empty());

    printf("sdr_input_config: %d/%d checks passed\n", checks - failed, checks);
    return failed ? 1 : 0;
}
