/* SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0 */
// Host test for hud_icon_geometry.hpp: warning-triangle orientation and US
// sign padding. Build: g++ -std=gnu++0x -O1 -Wall -Wextra -o /tmp/test_hud_icon_geometry test_hud_icon_geometry_host.cpp
#include "hud_icon_geometry.hpp"
#include "hud_rgb_renderer.hpp"
#include <cstdio>
#include <cmath>

static int checks = 0, failed = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failed; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); } } while (0)

int main() {
    using namespace hudicon;
    // Upright triangle: apex above base in screen coordinates (y down),
    // inner triangle nested with margin on every side.
    CHECK(kTriApexY < 0 && kTriBaseY > 0);
    CHECK(kTriApexY < kTriInnerApexY && kTriInnerBaseY < kTriBaseY);
    CHECK(kTriInnerHalfW < kTriHalfW);
    CHECK(kTriBaseY - kTriApexY > 1.6);          // tall, unmistakably a warning triangle
    // US sign: header bars inside the inner frame, clear of the numerals.
    CHECK(kUsBarHalfW < kUsInnerHalfW);
    CHECK(kUsBar1Top > -kUsInnerHalfH);
    CHECK(kUsBar2Top + kUsBarH < usDigitTop(2));
    CHECK(kUsBar2Top + kUsBarH < usDigitTop(3));
    // Numerals padded top and bottom for 2- and 3-digit limits (25..100).
    for (int digits = 2; digits <= 3; ++digits) {
        CHECK(kUsDigitBottom < kUsInnerHalfH - 0.15);        // bottom breathing room
        CHECK(usDigitTop(digits) > kUsBar2Top + kUsBarH + 0.05);
        // width: digit cell 4/8 of height, gap 1.4/8, inside inner width
        const double h = usDigitHeight(digits);
        const double total = digits * 0.5 * h + (digits - 1) * 0.175 * h;
        CHECK(total < 2.0 * kUsHalfW * kUsInnerHalfW - 0.08);
    }

    // Curve smoothness: arc-sampled digits and rings. Curved digits carry a
    // minimum centreline point count, and at most two intentional sharp
    // junctions (waist bars, stem corners, the 2 diagonal) may turn sharper
    // than 45 degrees; every rounded corner stays below that.
    CHECK(kFilledRingSegments >= 32 && kDiscSegments >= 36);
    CHECK(kRoundaboutSegments >= 24 && kOvalRingSegments >= 32);
    CHECK(360.0 / kDiscSegments <= 10.0 && 360.0 / kFilledRingSegments <= 11.25);
    static const int kMinPts[10] = { 26, 4, 11, 19, 5, 14, 19, 4, 23, 19 };
    for (char c = '0'; c <= '9'; ++c) {
        int n = 0; const double* p = strokes(c, n);
        CHECK(p != 0);
        int pts = 0, sharp = 0;
        for (int i = 0; i < n; ++i) {
            if (p[2 * i] < 0) continue;
            ++pts;
            CHECK(p[2 * i] >= -0.01 && p[2 * i] <= 4.31);      // stays in the 4 x 8 box
            CHECK(p[2 * i + 1] >= -0.01 && p[2 * i + 1] <= 8.01);
            if (i > 0 && i + 1 < n && p[2 * (i - 1)] >= 0 && p[2 * (i + 1)] >= 0) {
                const double ax = p[2 * i] - p[2 * (i - 1)], ay = p[2 * i + 1] - p[2 * (i - 1) + 1];
                const double bx = p[2 * (i + 1)] - p[2 * i], by = p[2 * (i + 1) + 1] - p[2 * i + 1];
                const double la = std::sqrt(ax * ax + ay * ay), lb = std::sqrt(bx * bx + by * by);
                if (la > 0 && lb > 0) {
                    double d = (ax * bx + ay * by) / (la * lb);
                    if (d > 1) d = 1;
                    if (d < -1) d = -1;
                    if (std::acos(d) * 180.0 / 3.14159265358979 > 45.0) ++sharp;
                }
            }
        }
        CHECK(pts >= kMinPts[c - '0']);
        CHECK(sharp <= 2);
    }
    // Alert colour coding: each class owns a distinct accent on vector
    // surfaces in both palettes, fills drop at night, and the bitmap
    // palette carries the exact blue/orange/cyan the indices cannot.
    {
        const hudvec::Theme day = hudvec::modernDay(), night = hudvec::amberNight();
        const hudvec::Theme* themes[2] = { &day, &night };
        for (int i = 0; i < 2; ++i) {
            const hudvec::Theme& t = *themes[i];
            CHECK(t.policeAccent != t.constructionFill);
            CHECK(t.policeAccent != t.alertRing);
            CHECK(t.constructionFill != t.alertRing);
            CHECK(t.closedAccent == t.alertRing);       // both red, shape differs
            CHECK(t.policeAccent != t.policeFill && t.policeInk != t.policeFill);
            CHECK(t.constructionBorder != t.constructionFill);
            CHECK(t.constructionInk != t.constructionFill);
            CHECK(t.radarLens != t.alertInk && t.radarLens != t.alertRing);
            CHECK(t.closedAccent != t.closedFill);
        }
        CHECK(day.policeFill != night.policeFill);      // night luminance drop
        CHECK(day.alertFill != night.alertFill);
        CHECK(day.closedFill != night.closedFill);
        CHECK(day.policeAccent == night.policeAccent);  // hue identity kept
        CHECK(day.constructionFill == night.constructionFill);
        // themeKey must see every field, or a theme edit would not redraw.
        const int base = hudvec::themeKey(day);
        hudvec::Theme m = day; m.policeAccent ^= 1; CHECK(hudvec::themeKey(m) != base);
        m = day; m.constructionFill ^= 1; CHECK(hudvec::themeKey(m) != base);
        m = day; m.radarLens ^= 1; CHECK(hudvec::themeKey(m) != base);
        m = day; m.closedAccent ^= 1; CHECK(hudvec::themeKey(m) != base);
        m = day; m.alertInk ^= 1; CHECK(hudvec::themeKey(m) != base);
        m = day; m.speedInkCore ^= 1; CHECK(hudvec::themeKey(m) != base);
        // Bitmap palette: blue is bright (not navy), orange and cyan exact.
        CHECK(((kBmpPoliceBlue >> 16) & 0xff) < 0x40);          // low red channel
        CHECK(((kBmpPoliceBlue >> 8) & 0xff) > 0x70);           // bright, daylight-visible
        CHECK((kBmpPoliceBlue & 0xff) == 0xff);
        CHECK(((kBmpConstruction >> 16) & 0xff) == 0xff);
        CHECK(((kBmpConstruction >> 8) & 0xff) > 0x50 && ((kBmpConstruction >> 8) & 0xff) < 0xa0);
        CHECK((kBmpConstruction & 0xff) == 0);
        CHECK(((kBmpLensCyan >> 8) & 0xff) > 0xc0 && (kBmpLensCyan & 0xff) == 0xff);
        CHECK(kBmpPoliceBlue != kBmpConstruction && kBmpConstruction != kBmpRadarRed);
        CHECK(kLensDotSegments >= 10 && kLensDotSegments <= 16);
    }

    // Car-confirmed 0x04/0x05 bounds: every badge placement, lane row and
    // arrow column stays inside x=24..144, y=0..120. Centre +/- r is the
    // conservative extent (US sign 0.82 r wide, triangle 0.98 r wide,
    // apex -0.96 r), so passing here proves no windscreen clipping.
    {
        const BadgePlace places[] = { kNavBothSign, kNavBothAlert, kNavSingleSign, kNavSingleAlert,
                                      kCruiseBothSign, kCruiseBothAlert, kCruiseSingleSign, kCruiseSingleAlert };
        for (size_t i = 0; i < sizeof(places) / sizeof(places[0]); ++i) {
            CHECK(places[i].cx - places[i].r >= kHudXMin);
            CHECK(places[i].cx + places[i].r <= kHudXMax);
            CHECK(places[i].cy - places[i].r >= kHudYMin);
            CHECK(places[i].cy + places[i].r <= kHudYMax);
            // US sign and alert triangle are narrower than the disc bound.
            CHECK(places[i].cx + places[i].r * kUsHalfW <= kHudXMax);
            CHECK(places[i].cx + places[i].r * kTriHalfW <= kHudXMax);
            CHECK(places[i].cy + places[i].r * kTriApexY >= kHudYMin);
        }
        CHECK(kLaneLeft >= kHudXMin && kLaneRightPlain <= kHudXMax);
        CHECK(kLaneRightBadges <= kHudXMax && kLaneRightMany <= kHudXMax);
        CHECK(kLaneTop >= kHudYMin && kLaneBot <= kHudYMax && kLaneBotDist <= kHudYMax);
        CHECK(kArrowCxBadges >= kHudXMin && kArrowCxPlain <= kHudXMax);
        CHECK(kArrowTop >= kHudYMin && kArrowBot <= kHudYMax && kArrowBotDist <= kHudYMax);
        // Palette: only car-verified indices 0x00..0x0F, never 0x10..0x17,
        // in either theme; a theme-file override past 0x0F is rejected.
        const hudvec::Theme day2 = hudvec::modernDay(), night2 = hudvec::amberNight();
        const hudvec::Theme* both[2] = { &day2, &night2 };
        for (int i = 0; i < 2; ++i) {
            const hudvec::Theme& t = *both[i];
            const unsigned char f[] = { t.arrowMain, t.arrowBevel, t.crossRoad, t.laneActive, t.laneInactive,
                t.laneDivider, t.speedRing, t.speedDisc, t.speedInkOuter, t.speedInkCore, t.alertRing,
                t.alertFill, t.alertInk, t.policeAccent, t.policeFill, t.policeInk, t.constructionBorder,
                t.constructionFill, t.constructionInk, t.radarLens, t.closedAccent, t.closedFill };
            for (size_t k = 0; k < sizeof(f); ++k) CHECK(f[k] <= 0x0F);
        }
        CHECK(hudvec::parseCol("16", 0x04) == 0x04);
        CHECK(hudvec::parseCol("0x10", 0x04) == 0x04);
        CHECK(hudvec::parseCol("0x17", 0x04) == 0x04);
        CHECK(hudvec::parseCol("15", 0x04) == 0x0F);
    }
    printf("hud_icon_geometry: %d/%d checks passed\n", checks - failed, checks);
    return failed ? 1 : 0;
}
