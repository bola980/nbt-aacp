// Host test of hud_icon_geometry.hpp: the ported US sign, classified
// alert icons and 3D arrows stay inside their boxes, keep their shapes
// distinct, and never name a vector palette index above 0x0F (0x10..0x17
// clamp to white on the car; there is no blue/cyan/yellow index).
//   g++ -std=gnu++0x -Wall -Wextra -Isrc/android_auto/knob src/android_auto/knob/test_hud_icon_geometry_host.cpp -o /tmp/thig && /tmp/thig
#include "hud_icon_geometry.hpp"
#include <stdio.h>
#include <string>

static int g_fail = 0, g_n = 0;
static void check(const char* what, bool ok) { ++g_n; if (!ok) { ++g_fail; if (g_fail < 40) printf("FAIL %s\n", what); } }

static bool inBox(const hudicon::Shapes& v, double x0, double y0, double x1, double y1) {
    for (size_t i = 0; i < v.size(); ++i) {
        if (v[i].p.size() < 3 || v[i].p.size() > 60) return false;   // one 21D polygon, sane count
        for (size_t k = 0; k < v[i].p.size(); ++k)
            if (v[i].p[k].x < x0 - 0.01 || v[i].p[k].x > x1 + 0.01 ||
                v[i].p[k].y < y0 - 0.01 || v[i].p[k].y > y1 + 0.01) return false;
    }
    return true;
}
static bool hasRole(const hudicon::Shapes& v, int role) {
    for (size_t i = 0; i < v.size(); ++i) if (v[i].role == role) return true;
    return false;
}

int main() {
    using namespace hudicon;
    // alert_kind parsing: the classified words, everything else generic
    check("police", parseAlertKind("police") == kAlertPolice);
    check("radar", parseAlertKind("radar") == kAlertRadar);
    check("camera", parseAlertKind("camera") == kAlertRadar);
    check("construction", parseAlertKind("construction") == kAlertConstruction);
    check("closed", parseAlertKind("closed") == kAlertClosedLane);
    check("closed_lane", parseAlertKind("closed_lane") == kAlertClosedLane);
    check("unknown generic", parseAlertKind("hazard") == kAlertGeneric);
    check("null generic", parseAlertKind(0) == kAlertGeneric);
    check("generic no shapes", alertShapes(kAlertGeneric, 50, 50, 20, true).empty());
    check("bad kind no shapes", alertShapes(9, 50, 50, 20, true).empty());

    // upright triangle, inner nested; US bars clear of the numerals
    check("apex above base", kTriApexY < 0 && kTriBaseY > 0 && kTriBaseY - kTriApexY > 1.6);
    check("inner nested", kTriApexY < kTriInnerApexY && kTriInnerBaseY < kTriBaseY && kTriInnerHalfW < kTriHalfW);
    for (int digits = 1; digits <= 3; ++digits) {
        check("bars above digits", kUsBar2Top + kUsBarH < usDigitTop(digits));
        check("digits inside frame", kUsDigitBottom < kUsInnerHalfH - 0.15);
        const double h = usDigitHeight(digits);
        const double total = digits * 0.5 * h + (digits - 1) * 0.175 * h;
        check("digits inside width", total < 2.0 * kUsHalfW * kUsInnerHalfW - 0.05);
    }

    // every icon and the US sign at the upstream badge placements
    // (6WA r26, colour HUD r14/r18, mirror r16) in both variants
    const double places[][3] = { {119, 36, 26}, {119, 77, 13}, {40.5, 103, 14},
                                 {44, 100, 18}, {18, 49, 16}, {102, 49, 12} };
    for (size_t i = 0; i < sizeof(places) / sizeof(places[0]); ++i) {
        const double cx = places[i][0], cy = places[i][1], r = places[i][2];
        for (int filled = 0; filled <= 1; ++filled) {
            check("us sign in box", inBox(usSignShapes(cx, cy, r, filled != 0),
                                          cx - r, cy - r - 1, cx + r, cy + r + 1));
            for (int kind = kAlertPolice; kind <= kAlertClosedLane; ++kind) {
                const Shapes v = alertShapes(kind, cx, cy, r, filled != 0);
                check("alert in box", !v.empty() && inBox(v, cx - r - 1, cy - r - 1, cx + r + 1, cy + r + 1));
                check("alert has accent", hasRole(v, kRoleAccent) || kind == kAlertConstruction);
            }
        }
    }
    // colour HUD bounds x 24..144, y 0..120 at its badge placements
    check("colour hud sign bounds", inBox(usSignShapes(40.5, 103, 14, true), 24, 0, 144, 120));
    for (int kind = kAlertPolice; kind <= kAlertClosedLane; ++kind)
        check("colour hud alert bounds", inBox(alertShapes(kind, 40.5, 74, 12.2, true), 24, 0, 144, 120));
    // glyphs differ by class (shape carries the meaning)
    check("police star", alertShapes(kAlertPolice, 50, 50, 20, true).size() == 3);
    check("radar lens role", hasRole(alertShapes(kAlertRadar, 50, 50, 20, true), kRoleLens));
    check("construction stripes", alertShapes(kAlertConstruction, 50, 50, 20, true).size() >= 7);
    check("closed disc+x", alertShapes(kAlertClosedLane, 50, 50, 20, true).size() == 4);

    // palette: indices <= 0x0F only; bitmap colours exact and distinct
    for (int kind = kAlertPolice; kind <= kAlertClosedLane; ++kind) {
        check("accent index", alertAccentIndex(kind) >= 0 && alertAccentIndex(kind) <= 0x0F);
        check("fill index", alertFillIndex(kind) >= 0 && alertFillIndex(kind) <= 0x0F);
    }
    check("ink/fill/lens indices", kIndexInk <= 0x0F && kIndexFill <= 0x0F && kIndexLens <= 0x0F);
    check("arrow indices", kIndexArrowTop <= 0x0F && kIndexArrowBevel <= 0x0F && kIndexRoad <= 0x0F);
    check("police blue bright", ((kBmpPoliceBlue >> 16) & 0xff) < 0x40 && (kBmpPoliceBlue & 0xff) == 0xff);
    check("construction orange", ((kBmpConstruction >> 16) & 0xff) == 0xff && (kBmpConstruction & 0xff) == 0);
    check("lens cyan", ((kBmpLensCyan >> 8) & 0xff) > 0xc0 && (kBmpLensCyan & 0xff) == 0xff);
    check("bitmap colours distinct", kBmpPoliceBlue != kBmpConstruction &&
          kBmpConstruction != kBmpRadarRed && kBmpPoliceBlue != kBmpRadarRed);

    // 3D arrows: every maneuver type, roundabout angles and exits, in
    // the colour HUD box, the 6WB box and a badge-shrunk box
    const double boxes[][4] = { {48, 37, 124, 107}, {50, 8, 182, 148},
                                {48, 37, 90, 107}, {58, 37, 124, 79} };
    for (size_t b = 0; b < sizeof(boxes) / sizeof(boxes[0]); ++b) {
        for (int type = 1; type <= 46; ++type) {
            const Shapes v = maneuver3d(type, true, 90, "90,180,270",
                                        boxes[b][0], boxes[b][1], boxes[b][2], boxes[b][3]);
            check("3d in box", !v.empty() && inBox(v, boxes[b][0], boxes[b][1], boxes[b][2], boxes[b][3]));
            check("3d has top", hasRole(v, kRoleTop));
        }
        for (long long ang = 0; ang < 360; ang += 15) {
            const Shapes v = maneuver3d(34, true, ang, "45,135,225,315",
                                        boxes[b][0], boxes[b][1], boxes[b][2], boxes[b][3]);
            check("3d roundabout in box", inBox(v, boxes[b][0], boxes[b][1], boxes[b][2], boxes[b][3]));
        }
        check("3d no angle", inBox(maneuver3d(34, false, 0, "", boxes[b][0], boxes[b][1], boxes[b][2], boxes[b][3]),
                                   boxes[b][0], boxes[b][1], boxes[b][2], boxes[b][3]));
        check("3d tiny box empty", maneuver3d(8, false, 0, "", 0, 0, 10, 10).empty());
    }
    // left and right turns are mirror images; straight stays centred
    {
        const Shapes l = maneuver3d(7, false, 0, "", 48, 37, 124, 107);
        const Shapes r = maneuver3d(8, false, 0, "", 48, 37, 124, 107);
        double lMin = 1e9, rMax = -1e9;
        for (size_t i = 0; i < l.size(); ++i)
            for (size_t k = 0; k < l[i].p.size(); ++k) if (l[i].p[k].x < lMin) lMin = l[i].p[k].x;
        for (size_t i = 0; i < r.size(); ++i)
            for (size_t k = 0; k < r[i].p.size(); ++k) if (r[i].p[k].x > rMax) rMax = r[i].p[k].x;
        check("turns mirror", fabs((86 - lMin) - (rMax - 86)) < 3.0);
        check("turn reaches side", lMin < 70 && rMax > 102);
    }
    printf("hud_icon_geometry: %d/%d checks passed\n", g_n - g_fail, g_n);
    return g_fail ? 1 : 0;
}
