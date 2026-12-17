/* SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0 */
// hud_icon_geometry.hpp - the surviving HUD assets from hud-cluster-clean
// (a6f509b), ported as pure geometry onto the upstream Waze readback:
// the US MUTCD speed-limit rectangle, the four classified alert icons
// (police / radar / construction / closed lane) and the 3D perspective
// maneuver arrow. No MOST, no files, no picture scanning: nbt_cluster
// feeds these shapes the limit and alert the upstream reader already
// produced and maps each shape's role to the surface's palette.
//
// Palette truth (car-verified, docs/CLUSTER-HUDTERMINAL.md): the vector
// palette has no blue, cyan or yellow index and indices 0x10..0x17 clamp
// to white, so nothing here names an index above 0x0F and shape, not
// colour, carries the meaning. The 6WB top-line bitmap is full ARGB and
// carries the exact blue / orange / cyan coding below. The colour HUD's
// visible bounds are x 24..144, y 0..120; every generator here stays
// inside the box its caller hands it, which the host test pins.
#pragma once
#include "cluster_arrows.hpp"
#include <string.h>
#include <vector>

namespace hudicon {

// Alert classes. kAlertGeneric is what the upstream reader writes today
// (alert=1, unclassified: camera, police or hazard); a classified alert
// arrives only when the state file also carries alert_kind=<word>, which
// no current writer emits. The heavy SLI scanner that classified alerts
// on hud-cluster-clean deliberately does not return with these assets.
enum AlertKind { kAlertGeneric = 0, kAlertPolice = 1, kAlertRadar = 2,
                 kAlertConstruction = 3, kAlertClosedLane = 4 };
inline int parseAlertKind(const char* w) {
    if (!w) return kAlertGeneric;
    if (!strcmp(w, "police")) return kAlertPolice;
    if (!strcmp(w, "radar") || !strcmp(w, "camera")) return kAlertRadar;
    if (!strcmp(w, "construction")) return kAlertConstruction;
    if (!strcmp(w, "closed") || !strcmp(w, "closed_lane")) return kAlertClosedLane;
    return kAlertGeneric;
}
inline const char* alertKindName(int kind) {
    switch (kind) {
        case kAlertPolice: return "police";
        case kAlertRadar: return "radar";
        case kAlertConstruction: return "construction";
        case kAlertClosedLane: return "closed";
        default: return "generic";
    }
}

// Shape roles; the caller maps each to its surface's colour. Filled
// polygons only (type 3), which every surface here shows.
enum Role { kRoleAccent = 0, kRoleFill, kRoleInk, kRoleLens,
            kRoleRoad, kRoleBevel, kRoleTop };
struct Shape { int role; std::vector<carrow::V> p; };
typedef std::vector<Shape> Shapes;

inline Shape rect(int role, double x0, double y0, double x1, double y1) {
    Shape s; s.role = role;
    s.p.push_back(carrow::mk(x0, y0)); s.p.push_back(carrow::mk(x1, y0));
    s.p.push_back(carrow::mk(x1, y1)); s.p.push_back(carrow::mk(x0, y1));
    return s;
}
inline Shape disc(int role, double cx, double cy, double r, int seg) {
    Shape s; s.role = role;
    for (int i = 0; i < seg; ++i)
        s.p.push_back(carrow::at(carrow::mk(cx, cy), i * 360.0 / seg, r));
    return s;
}
// A thick open path as one filled ribbon (carrow::ribbon), with a role.
inline Shape ribbon(int role, const std::vector<carrow::V>& path, double half) {
    Shape s; s.role = role; s.p = carrow::ribbon(path, half).p; return s;
}
inline std::vector<carrow::V> path2(double ax, double ay, double bx, double by) {
    std::vector<carrow::V> p; p.push_back(carrow::mk(ax, ay)); p.push_back(carrow::mk(bx, by)); return p;
}

// Upright warning triangle, fractions of the icon radius r around (cx, cy),
// y down: apex at the top, flat base at the bottom.
static const double kTriApexY = -0.96, kTriBaseY = 0.80, kTriHalfW = 0.98;
static const double kTriInnerApexY = -0.46, kTriInnerBaseY = 0.58, kTriInnerHalfW = 0.62;
static const int kDiscSegments = 36;         // filled disc (closed lane)
static const int kLensDotSegments = 12;      // radar lens dot
static const int kOvalRingSegments = 32;     // 3D roundabout oval ring

// US MUTCD sign, fractions of half-height r (half-width 0.82 r). The two
// header bars stand in for the SPEED / LIMIT lines; the numerals sit
// below them with breathing room inside the inner frame.
static const double kUsHalfW = 0.82, kUsInnerHalfW = 0.88, kUsInnerHalfH = 0.92;
static const double kUsBarHalfW = 0.62, kUsBar1Top = -0.76, kUsBar2Top = -0.52, kUsBarH = 0.12;
static const double kUsDigitBottom = 0.72;
inline double usDigitHeight(int digits) { return digits >= 3 ? 0.66 : 0.80; }
inline double usDigitTop(int digits) { return kUsDigitBottom - usDigitHeight(digits); }

// The US sign's frame and header bars (the caller draws the numerals with
// its own digit strokes, as each surface already does). filled: the
// white interior is a shape of its own (colour surfaces, bitmap); not
// filled: the border is a ribbon and the interior stays the background,
// so a monochrome surface does not get a solid block.
inline Shapes usSignShapes(double cx, double cy, double r, bool filled) {
    Shapes o;
    const double w = r * kUsHalfW;
    if (filled) {
        o.push_back(rect(kRoleInk, cx - w, cy - r, cx + w, cy + r));
        o.push_back(rect(kRoleFill, cx - w * kUsInnerHalfW, cy - r * kUsInnerHalfH,
                         cx + w * kUsInnerHalfW, cy + r * kUsInnerHalfH));
    } else {
        const double hw = r * 0.07 > 0.8 ? r * 0.07 : 0.8;
        std::vector<carrow::V> border;
        border.push_back(carrow::mk(cx - w + hw, cy - r + hw)); border.push_back(carrow::mk(cx + w - hw, cy - r + hw));
        border.push_back(carrow::mk(cx + w - hw, cy + r - hw)); border.push_back(carrow::mk(cx - w + hw, cy + r - hw));
        border.push_back(carrow::mk(cx - w + hw, cy - r + hw));
        o.push_back(ribbon(kRoleInk, border, hw));
    }
    for (int row = 0; row < 2; ++row) {
        const double y = cy + r * (row ? kUsBar2Top : kUsBar1Top);
        o.push_back(rect(kRoleInk, cx - w * kUsBarHalfW, y, cx + w * kUsBarHalfW, y + r * kUsBarH));
    }
    return o;
}

inline Shape triangle(int role, double cx, double cy, double r, bool inner) {
    Shape s; s.role = role;
    const double apex = inner ? kTriInnerApexY : kTriApexY;
    const double base = inner ? kTriInnerBaseY : kTriBaseY;
    const double half = inner ? kTriInnerHalfW : kTriHalfW;
    s.p.push_back(carrow::mk(cx, cy + r * apex));
    s.p.push_back(carrow::mk(cx + r * half, cy + r * base));
    s.p.push_back(carrow::mk(cx - r * half, cy + r * base));
    return s;
}
inline Shape star(int role, double cx, double cy, double r) {
    Shape s; s.role = role;
    for (int i = 0; i < 10; ++i) {
        const double a = (-90.0 + i * 36.0) * carrow::kPi / 180.0;
        const double rr = (i % 2 == 0) ? r * 0.34 : r * 0.15;
        s.p.push_back(carrow::mk(cx + cos(a) * rr, cy + r * 0.18 + sin(a) * rr));
    }
    return s;
}
// The glyph inside the triangle / disc, per class. Shape carries it:
// police a star, radar a camera, construction a striped barrier,
// closed lane an X. Construction's stripes are Fill on an Ink board;
// radar's lens dot is its own role so a bitmap can make it cyan.
inline void alertGlyph(Shapes& o, int kind, double cx, double cy, double r) {
    if (kind == kAlertPolice) {
        o.push_back(star(kRoleInk, cx, cy, r));
    } else if (kind == kAlertConstruction) {
        o.push_back(rect(kRoleInk, cx - r * 0.44, cy + r * 0.02, cx + r * 0.44, cy + r * 0.28));
        for (int i = 0; i < 3; ++i) {
            const double x = cx - r * 0.40 + i * r * 0.28;
            Shape q; q.role = kRoleFill;
            q.p.push_back(carrow::mk(x, cy + r * 0.28)); q.p.push_back(carrow::mk(x + r * 0.13, cy + r * 0.02));
            q.p.push_back(carrow::mk(x + r * 0.24, cy + r * 0.02)); q.p.push_back(carrow::mk(x + r * 0.11, cy + r * 0.28));
            o.push_back(q);
        }
        o.push_back(rect(kRoleInk, cx - r * 0.38, cy + r * 0.28, cx - r * 0.26, cy + r * 0.54));
        o.push_back(rect(kRoleInk, cx + r * 0.26, cy + r * 0.28, cx + r * 0.38, cy + r * 0.54));
    } else if (kind == kAlertClosedLane) {
        const double hw = r * 0.13 > 0.9 ? r * 0.13 : 0.9;
        o.push_back(ribbon(kRoleAccent, path2(cx - r * 0.45, cy - r * 0.45, cx + r * 0.45, cy + r * 0.45), hw));
        o.push_back(ribbon(kRoleAccent, path2(cx + r * 0.45, cy - r * 0.45, cx - r * 0.45, cy + r * 0.45), hw));
    } else {   // radar / camera
        o.push_back(rect(kRoleInk, cx - r * 0.34, cy - r * 0.02, cx + r * 0.34, cy + r * 0.34));
        o.push_back(rect(kRoleInk, cx - r * 0.14, cy - r * 0.16, cx + r * 0.14, cy - r * 0.02));
        o.push_back(rect(kRoleInk, cx - r * 0.05, cy + r * 0.34, cx + r * 0.05, cy + r * 0.52));
        o.push_back(rect(kRoleFill, cx - r * 0.11, cy + r * 0.05, cx + r * 0.11, cy + r * 0.27));
        o.push_back(disc(kRoleLens, cx, cy + r * 0.16, r * 0.055 > 0.8 ? r * 0.055 : 0.8, kLensDotSegments));
    }
}
// One classified alert icon, centre (cx, cy), radius r. filled: outer
// shape in Accent, interior in Fill, glyph on top (colour surfaces).
// Not filled: the outline as ribbons and the glyph, no interior, for
// monochrome surfaces. kAlertGeneric returns nothing: the caller keeps
// the upstream yellow warning triangle for an unclassified alert.
inline Shapes alertShapes(int kind, double cx, double cy, double r, bool filled) {
    Shapes o;
    if (kind < kAlertPolice || kind > kAlertClosedLane || r <= 0) return o;
    if (kind == kAlertClosedLane) {
        if (filled) {
            o.push_back(disc(kRoleAccent, cx, cy, r, kDiscSegments));
            o.push_back(disc(kRoleFill, cx, cy, r * 0.80, kDiscSegments));
        } else {
            const int seg = 16;
            for (int half = 0; half < 2; ++half) {
                Shape band; band.role = kRoleAccent;
                for (int i = 0; i <= seg; ++i)
                    band.p.push_back(carrow::at(carrow::mk(cx, cy), (half * seg + i) * 180.0 / seg, r));
                for (int i = seg; i >= 0; --i)
                    band.p.push_back(carrow::at(carrow::mk(cx, cy), (half * seg + i) * 180.0 / seg, r * 0.78));
                o.push_back(band);
            }
        }
    } else if (filled) {
        o.push_back(triangle(kRoleAccent, cx, cy, r, false));
        o.push_back(triangle(kRoleFill, cx, cy, r, true));
    } else {
        const double hw = r * 0.10 > 0.95 ? r * 0.10 : 0.95;
        const double rr = r - hw;   // the ribbon stays inside the radius
        std::vector<carrow::V> legs;
        legs.push_back(carrow::mk(cx + rr * kTriHalfW, cy + rr * kTriBaseY));
        legs.push_back(carrow::mk(cx, cy + rr * kTriApexY));
        legs.push_back(carrow::mk(cx - rr * kTriHalfW, cy + rr * kTriBaseY));
        o.push_back(ribbon(kRoleAccent, legs, hw));
        o.push_back(ribbon(kRoleAccent,
                           path2(cx - rr * kTriHalfW, cy + rr * kTriBaseY,
                                 cx + rr * kTriHalfW, cy + rr * kTriBaseY), hw));
    }
    alertGlyph(o, kind, cx, cy, r);
    return o;
}

// Vector palette indices for the colour HUD (car-verified 0x00..0x0F;
// no blue/cyan/yellow exists there, so police takes the only cool tone,
// slate 0x0D, construction amber-orange 0x02, radar and closed lane red
// 0x05, fills white 0x04, ink black 0x09, the lens dot silver 0x07).
inline int alertAccentIndex(int kind) {
    switch (kind) {
        case kAlertPolice: return 0x0D;
        case kAlertConstruction: return 0x09;   // black border, orange field
        default: return 0x05;
    }
}
inline int alertFillIndex(int kind) { return kind == kAlertConstruction ? 0x02 : 0x04; }
static const int kIndexInk = 0x09, kIndexFill = 0x04, kIndexLens = 0x07;
static const int kIndexArrowTop = 0x04, kIndexArrowBevel = 0x0D, kIndexRoad = 0x0D;

// 6WB top-line bitmap palette (full ARGB): the exact colour coding the
// vector indices cannot carry.
static const unsigned kBmpPoliceBlue = 0xFF0091FFu;
static const unsigned kBmpPoliceStar = 0xFF003A8Cu;
static const unsigned kBmpConstruction = 0xFFFF7A00u;
static const unsigned kBmpRadarRed = 0xFFE01010u;
static const unsigned kBmpLensCyan = 0xFF35D6FFu;
static const unsigned kBmpClosedRed = 0xFFE01010u;

// ---- 3D perspective maneuver arrow -------------------------------------------------
// Ground plane: u lateral (-55..55), v forward (0 at the car, 1 at the
// horizon), projected with the clean branch's camera (dCam 0.72) and the
// arrow extruded as a slab: underside and side walls in kRoleBevel, top
// face in kRoleTop, converging road edges in kRoleRoad. Fitted into the
// caller's box (x0..x1, y0..y1) and clamped to it, so it can replace
// carrow::maneuver wherever upstream draws its own arrow. Maneuver
// numbers are Android Auto's, as nav.state carries them.
struct Proj3d {
    double cx, yTop, yBot, uScale;
    carrow::V at(double u, double v) const {
        const double dCam = 0.72;
        const double p = dCam / (dCam + v), p1 = dCam / (dCam + 1.0);
        return carrow::mk(cx + u * p * uScale,
                          yBot - (yBot - yTop) * ((1.0 - p) / (1.0 - p1)));
    }
};
inline void extrude(Shapes& o, const std::vector<carrow::V>& top, double dx, double dz) {
    if (top.size() < 3) return;
    Shape under; under.role = kRoleBevel;
    for (size_t i = 0; i < top.size(); ++i)
        under.p.push_back(carrow::mk(top[i].x + dx, top[i].y + dz));
    o.push_back(under);
    for (size_t i = 0; i < top.size(); ++i) {
        const carrow::V a = top[i], b = top[(i + 1) % top.size()];
        const double ex = b.x - a.x, ey = b.y - a.y;
        if (ey * dx - ex * dz > 1.5) {   // front/downward/right-facing edge
            Shape wall; wall.role = kRoleBevel;
            wall.p.push_back(a); wall.p.push_back(b);
            wall.p.push_back(carrow::mk(b.x + dx, b.y + dz));
            wall.p.push_back(carrow::mk(a.x + dx, a.y + dz));
            o.push_back(wall);
        }
    }
    Shape face; face.role = kRoleTop; face.p = top; o.push_back(face);
}
// A ground-plane path (u, v) as a screen-space arrow polygon: thick path
// plus head, in ground units (v scaled by 72 lateral units), projected.
inline std::vector<carrow::V> arrowPoly3d(const Proj3d& pr, const std::vector<carrow::V>& wpath,
                                          double halfW, double headLen, double headHalf) {
    const double vToU = 72.0;
    std::vector<carrow::V> clean;
    for (size_t i = 0; i < wpath.size(); ++i)
        if (clean.empty() || fabs(wpath[i].x - clean.back().x) > 0.02 ||
            fabs((wpath[i].y - clean.back().y) * vToU) > 0.05)
            clean.push_back(wpath[i]);
    std::vector<carrow::V> out;
    const size_t n = clean.size();
    if (n < 2) return out;
    std::vector<carrow::V> sideL, sideR;
    for (size_t i = 0; i < n; ++i) {
        const carrow::V d1 = i > 0 ? carrow::norm(carrow::mk(clean[i].x - clean[i - 1].x,
                                                             (clean[i].y - clean[i - 1].y) * vToU))
                                   : carrow::norm(carrow::mk(clean[1].x - clean[0].x,
                                                             (clean[1].y - clean[0].y) * vToU));
        const carrow::V d2 = i + 1 < n ? carrow::norm(carrow::mk(clean[i + 1].x - clean[i].x,
                                                                 (clean[i + 1].y - clean[i].y) * vToU)) : d1;
        const carrow::V l1 = carrow::mk(-d1.y, d1.x), l2 = carrow::mk(-d2.y, d2.x);
        const carrow::V ml = carrow::norm(carrow::mk(l1.x + l2.x, l1.y + l2.y));
        double c = ml.x * l1.x + ml.y * l1.y; if (c < 0.45) c = 0.45;
        const double k = halfW / c;
        sideL.push_back(carrow::mk(clean[i].x + ml.x * k, clean[i].y + ml.y * k / vToU));
        sideR.push_back(carrow::mk(clean[i].x - ml.x * k, clean[i].y - ml.y * k / vToU));
    }
    const carrow::V dEnd = carrow::norm(carrow::mk(clean[n - 1].x - clean[n - 2].x,
                                                   (clean[n - 1].y - clean[n - 2].y) * vToU));
    const carrow::V lEnd = carrow::mk(-dEnd.y, dEnd.x);
    std::vector<carrow::V> wpoly;
    for (size_t i = 0; i < sideL.size(); ++i) wpoly.push_back(sideL[i]);
    wpoly.push_back(carrow::mk(clean[n - 1].x + lEnd.x * headHalf,
                               clean[n - 1].y + lEnd.y * headHalf / vToU));
    wpoly.push_back(carrow::mk(clean[n - 1].x + dEnd.x * headLen,
                               clean[n - 1].y + dEnd.y * headLen / vToU));
    wpoly.push_back(carrow::mk(clean[n - 1].x - lEnd.x * headHalf,
                               clean[n - 1].y - lEnd.y * headHalf / vToU));
    for (size_t i = sideR.size(); i-- > 0;) wpoly.push_back(sideR[i]);
    for (size_t i = 0; i < wpoly.size(); ++i) out.push_back(pr.at(wpoly[i].x, wpoly[i].y));
    return out;
}
inline void roadEdges(Shapes& o, const Proj3d& pr, bool cross, double vCross) {
    const double quads[2][2] = { {-19.5, -16.2}, {16.2, 19.5} };
    for (int i = 0; i < 2; ++i) {
        Shape q; q.role = kRoleRoad;
        q.p.push_back(pr.at(quads[i][0], 0.02)); q.p.push_back(pr.at(quads[i][1], 0.02));
        q.p.push_back(pr.at(quads[i][1], 0.96)); q.p.push_back(pr.at(quads[i][0], 0.96));
        o.push_back(q);
    }
    if (cross) {
        const double bands[2][2] = { {-50.0, -19.5}, {19.5, 50.0} };
        for (int i = 0; i < 2; ++i) {
            Shape q; q.role = kRoleRoad;
            q.p.push_back(pr.at(bands[i][0], vCross - 0.055));
            q.p.push_back(pr.at(bands[i][1], vCross - 0.055));
            q.p.push_back(pr.at(bands[i][1], vCross + 0.055));
            q.p.push_back(pr.at(bands[i][0], vCross + 0.055));
            o.push_back(q);
        }
    }
}
inline Shapes maneuver3d(int type, bool hasAngle, long long angle, const std::string& exits,
                         double x0, double y0, double x1, double y1) {
    Shapes o;
    if (x1 - x0 < 20 || y1 - y0 < 20) return o;
    Proj3d pr; pr.cx = (x0 + x1) / 2; pr.yTop = y0; pr.yBot = y1;
    pr.uScale = (x1 - x0) / 110.0;   // the clean HUD column was ~110 wide
    const double dxW = 1.1 * pr.uScale, dzW = (y1 - y0) >= 70 ? 4.0 : 3.0;
    if ((type >= 32 && type <= 35) || (type >= 43 && type <= 46)) {
        const bool cw = type == 32 || type == 33 || type == 43 || type == 44;
        double exitDeg = !hasAngle ? (cw ? -90.0 : 90.0)
                                   : cw ? (double)angle - 180.0 : 180.0 - (double)angle;
        while (exitDeg > 180) exitDeg -= 360;
        while (exitDeg <= -180) exitDeg += 360;
        if (exitDeg > 120) exitDeg = 120;
        if (exitDeg < -120) exitDeg = -120;
        const double vc = 0.50, rInW = 13.5, rOutW = 21.5;
        for (size_t i = 0; i < exits.size();) {   // the other exits, dim stubs
            const double d = (180.0 - atof(exits.c_str() + i)) * carrow::kPi / 180.0;
            const carrow::V p0 = pr.at(sin(d) * (rOutW + 0.5), vc + cos(d) * 0.24);
            const carrow::V p1 = pr.at(sin(d) * (rOutW + 14.0), vc + cos(d) * 0.40);
            o.push_back(ribbon(kRoleRoad, path2(p0.x, p0.y, p1.x, p1.y), 2.2 * pr.uScale));
            const size_t e = exits.find(',', i);
            if (e == std::string::npos) break;
            i = e + 1;
        }
        for (int pass = 0; pass < 2; ++pass) {   // foreshortened oval ring, extruded
            const double ox = pass == 0 ? dxW : 0.0, oy = pass == 0 ? dzW : 0.0;
            const int seg = kOvalRingSegments / 2;
            for (int half = 0; half < 2; ++half) {
                Shape band; band.role = pass == 0 ? kRoleBevel : kRoleTop;
                for (int i = 0; i <= seg; ++i) {
                    const double a = (half * seg + i) * carrow::kPi / seg;
                    const carrow::V p = pr.at(sin(a) * rOutW, vc + cos(a) * 0.27);
                    band.p.push_back(carrow::mk(p.x + ox, p.y + oy));
                }
                for (int i = seg; i >= 0; --i) {
                    const double a = (half * seg + i) * carrow::kPi / seg;
                    const carrow::V p = pr.at(sin(a) * rInW, vc + cos(a) * 0.17);
                    band.p.push_back(carrow::mk(p.x + ox, p.y + oy));
                }
                o.push_back(band);
            }
        }
        std::vector<carrow::V> stem;
        stem.push_back(carrow::mk(0, 0)); stem.push_back(carrow::mk(0, vc - 0.22));
        extrude(o, arrowPoly3d(pr, stem, 5.2, 0.01, 5.2), dxW, dzW);
        const double er = exitDeg * carrow::kPi / 180.0;
        std::vector<carrow::V> ex;
        ex.push_back(carrow::mk(sin(er) * (rOutW - 1.0), vc + cos(er) * 0.24));
        ex.push_back(carrow::mk(sin(er) * (rOutW + 14.0), vc + cos(er) * 0.42));
        extrude(o, arrowPoly3d(pr, ex, 5.4, 15.0, 13.5), dxW, dzW);
    } else if (type >= 39 && type <= 42) {   // destination flag over the road
        roadEdges(o, pr, false, 0.5);
        for (int pass = 0; pass < 2; ++pass) {
            const double ox = pass == 0 ? dxW : 0.0, oy = pass == 0 ? dzW : 0.0;
            const int role = pass == 0 ? kRoleBevel : kRoleTop;
            const double fx = pr.cx - 10.0 * pr.uScale + ox;
            o.push_back(rect(role, fx, y0 + 6.0 + oy, pr.cx - 5.5 * pr.uScale + ox, y1 - 4.0 + oy));
            Shape flag; flag.role = role;
            flag.p.push_back(carrow::mk(pr.cx - 5.5 * pr.uScale + ox, y0 + 6.0 + oy));
            flag.p.push_back(carrow::mk(pr.cx + 23.0 * pr.uScale + ox, y0 + 16.5 + oy));
            flag.p.push_back(carrow::mk(pr.cx - 5.5 * pr.uScale + ox, y0 + 27.0 + oy));
            o.push_back(flag);
        }
    } else if (type == 11 || type == 12) {   // U-turn on the road plane
        roadEdges(o, pr, false, 0.5);
        const double s = type == 11 ? -1.0 : 1.0, rU = 17.5, vArch = 0.58;
        std::vector<carrow::V> wpath;
        wpath.push_back(carrow::mk(-s * rU, 0)); wpath.push_back(carrow::mk(-s * rU, vArch));
        for (int k = 1; k <= 8; ++k) {
            const double a = k * carrow::kPi / 8.0;
            wpath.push_back(carrow::mk(-s * cos(a) * rU, vArch + sin(a) * 0.24));
        }
        wpath.push_back(carrow::mk(s * rU, 0.26));
        extrude(o, arrowPoly3d(pr, wpath, 6.2, 16.0, 14.0), dxW, dzW);
    } else {
        double angDeg = 0;
        switch (type) {
            case 3: case 5: angDeg = -45; break;
            case 4: case 6: angDeg = 45; break;
            case 7: angDeg = -90; break;
            case 8: angDeg = 90; break;
            case 9: angDeg = -135; break;
            case 10: angDeg = 135; break;
            case 13: case 15: case 17: case 19: case 21: case 23: case 25: case 27: angDeg = -35; break;
            case 14: case 16: case 18: case 20: case 22: case 24: case 26: case 28: angDeg = 35; break;
            default: angDeg = 0; break;
        }
        const bool cross = fabs(angDeg) >= 75 && fabs(angDeg) <= 105;
        const double vTurn = 0.55;
        roadEdges(o, pr, cross, vTurn);
        std::vector<carrow::V> wpath;
        if (fabs(angDeg) < 5) {
            wpath.push_back(carrow::mk(0, 0)); wpath.push_back(carrow::mk(0, 0.62));
            extrude(o, arrowPoly3d(pr, wpath, 8.4, 24.0, 22.0), dxW, dzW);
        } else {
            const double s = angDeg >= 0 ? 1.0 : -1.0, absA = fabs(angDeg);
            const double rU = absA >= 75 ? 15.0 : 11.0, rV = absA >= 75 ? 0.20 : 0.16;
            const double vStart = vTurn - rV;
            wpath.push_back(carrow::mk(0, 0)); wpath.push_back(carrow::mk(0, vStart));
            for (int step = 1; step <= 4; ++step) {
                const double t = absA * carrow::kPi / 180.0 * step / 4.0;
                wpath.push_back(carrow::mk(s * rU * (1.0 - cos(t)), vStart + sin(t) * rV));
            }
            const carrow::V last = wpath.back();
            wpath.push_back(carrow::mk(last.x + sin(angDeg * carrow::kPi / 180.0) * (absA >= 75 ? 19.0 : 16.0),
                                       last.y + cos(angDeg * carrow::kPi / 180.0) * 0.22));
            extrude(o, arrowPoly3d(pr, wpath, 8.4, 22.0, absA >= 75 ? 21.0 : 19.0), dxW, dzW);
        }
    }
    for (size_t i = 0; i < o.size(); ++i)   // nothing leaves the caller's box
        for (size_t k = 0; k < o[i].p.size(); ++k) {
            if (o[i].p[k].x < x0) o[i].p[k].x = x0;
            if (o[i].p[k].x > x1) o[i].p[k].x = x1;
            if (o[i].p[k].y < y0) o[i].p[k].y = y0;
            if (o[i].p[k].y > y1) o[i].p[k].y = y1;
        }
    return o;
}

}  // namespace hudicon
