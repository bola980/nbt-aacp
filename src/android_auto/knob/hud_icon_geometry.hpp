/* SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0 */
// hud_icon_geometry.hpp - shared alert-icon, US sign, digit and ring proportions.
// Screen coordinates: y grows downward. A warning triangle therefore has its
// apex at the smallest y and its flat base at the largest y. Keeping these
// numbers in one header lets a host test pin the orientation, padding and
// curve smoothness so a shield-shaped police icon can never again read as a
// downward yield triangle, and numerals never regress to hexagonal corners.
#ifndef HUD_ICON_GEOMETRY_HPP
#define HUD_ICON_GEOMETRY_HPP

namespace hudicon {

// Upright warning triangle, fractions of the icon radius r around (cx, cy).
static const double kTriApexY = -0.96;   // apex at top
static const double kTriBaseY = 0.80;    // flat base at bottom
static const double kTriHalfW = 0.98;
static const double kTriInnerApexY = -0.46;
static const double kTriInnerBaseY = 0.58;
static const double kTriInnerHalfW = 0.62;

// US MUTCD sign, fractions of half-height r (half-width is 0.82 r).
// Header: two horizontal bars standing in for the SPEED / LIMIT lines.
// Numerals: height and bottom edge, leaving breathing room inside the
// inner frame (which ends at 0.92 r) on both sides.
static const double kUsHalfW = 0.82;
static const double kUsInnerHalfW = 0.88;    // of half-width
static const double kUsInnerHalfH = 0.92;    // of r
static const double kUsBarHalfW = 0.62;      // of half-width
static const double kUsBar1Top = -0.76;      // of r
static const double kUsBar2Top = -0.52;
static const double kUsBarH = 0.12;
static const double kUsDigitBottom = 0.72;   // of r, 0.20 r above inner frame
inline double usDigitHeight(int digits) { return digits >= 3 ? 0.66 : 0.80; }
inline double usDigitTop(int digits) { return kUsDigitBottom - usDigitHeight(digits); }

// Ring tessellation. Flat vector shading only; smoothness comes from a few
// intermediate vertices, each costing 4 bytes in a 0x21D polygon, so counts
// stay well inside the MOST budget while corners stop reading as hexagons.
static const int kFilledRingSegments = 32;   // annular ring, two C-polygons
static const int kDiscSegments = 36;         // filled disc (EU sign, closed lane)
static const int kRoundaboutSegments = 24;   // roundabout ring outline
static const int kOvalRingSegments = 32;     // 3D foreshortened oval ring

// Stroke digits and distance-unit letters in a 4 x 8 box (polylines, -1
// separates strokes), modelled on DIN figures with arc-sampled rounded
// corners so curved digits (0, 2, 3, 5, 6, 8, 9) read closer to the BMW
// rounded HUD typeface. One table feeds every surface: dedicated HUD and
// 6WA filled glyphs, distance text, and the 6WB top-line bitmap.
inline const double* strokes(char c, int& n) {
    static const double d0[] = { 1.03,0.17, 2,0, 2.97,0.17, 3.44,0.68, 3.75,1.49, 3.94,2.58, 4,4, 3.94,5.42, 3.75,6.51, 3.44,7.32, 2.97,7.83, 2,8, 1.03,7.83, -1,-1, 2.97,0.17, 2,0, 1.03,0.17, 0.56,0.68, 0.25,1.49, 0.06,2.58, 0,4, 0.06,5.42, 0.25,6.51, 0.56,7.32, 1.03,7.83, 2,8, 2.97,7.83 };
    static const double d1[] = { 0.7,1.9, 1.6,0.6, 2.6,0, 2.6,8 };
    static const double d2[] = { 0.04,1.62, 0.4,0.82, 1.06,0.24, 1.9,0, 2.75,0.15, 3.46,0.65, 3.9,1.42, 3.99,2.3, 3.7,3.14, 0.1,7.95, 4.2,8 };
    static const double d3[] = { 0.26,1.19, 0.88,0.39, 1.83,0.01, 2.84,0.17, 3.63,0.81, 3.99,1.76, 3.82,2.77, 3.17,3.55, 2.95,3.9, 1.55,3.9, -1,-1, 2.95,3.9, 3.15,4.27, 3.81,5.07, 3.99,6.1, 3.66,7.09, 2.9,7.78, 1.9,8, 0.93,7.68, 0.23,6.91 };
    static const double d4[] = { 3.2,0, 0,5.6, 4.3,5.6, -1,-1, 3.2,0, 3.2,8 };
    static const double d5[] = { 4,0, 0.65,0, 0.4,1.8, 0.36,3.5, 1.48,3.38, 2.46,3.36, 3.33,3.89, 3.88,4.85, 3.98,5.99, 3.6,7.05, 2.85,7.78, 1.88,8, 0.95,7.65, 0.27,6.83 };
    static const double d6[] = { 3.45,0.64, 2.68,0.11, 1.77,0.02, 0.91,0.39, 0.32,1.14, 0.1,2.1, 0,4.2, 0,5.95, 0.18,6.79, 0.67,7.48, 1.4,7.91, 2.24,7.99, 3.03,7.71, 3.64,7.12, 3.97,6.32, 3.94,5.46, 3.58,4.69, 3.05,4.05, 0.85,4 };
    static const double d7[] = { 0,0, 4.1,0, 2.85,3.6, 1.4,8 };
    static const double d8[] = { 2,0, 1.1,0.23, 0.41,0.88, 0.11,1.79, 0.26,2.73, 0.83,3.49, 2.9,3.9, -1,-1, 2,0, 2.92,0.24, 3.61,0.92, 3.9,1.85, 3.71,2.8, 3.09,3.55, 3.23,4.33, 3.91,5.35, 3.9,6.58, 3.2,7.59, 2.07,8, 0.91,7.67, 0.15,6.72, 0.05,5.49, 0.66,4.43, 1.15,3.95 };
    static const double d9[] = { 3.15,4, 0.95,3.95, 0.42,3.31, 0.06,2.54, 0.03,1.68, 0.36,0.88, 0.97,0.29, 1.76,0.01, 2.6,0.09, 3.33,0.52, 3.82,1.21, 4,2.05, 4,3.8, 3.9,5.9, 3.68,6.86, 3.09,7.61, 2.23,7.98, 1.32,7.89, 0.55,7.36 };
    static const double dDot[] = { 0.3,7.0, 1.2,7.0, 1.2,8.0, 0.3,8.0, 0.3,7.0 };
    static const double dM[] = { 0,8, 0,2.6, 0.5,2.25, 1.3,2.2, 2.0,2.35, 2.6,2.9, 2.6,8, -1,-1, 2.6,2.9, 3.1,2.3, 3.9,2.2, 4.7,2.35, 5.2,2.9, 5.2,8 };
    static const double dK[] = { 0.3,0, 0.3,8, -1,-1, 3.7,2.4, 0.7,5.3, 3.9,8 };
    static const double dI[] = { 0.9,2.6, 0.9,8, -1,-1, 0.9,0.4, 0.9,1.3 };
    static const double dF[] = { 3.0,0.2, 2.0,0, 1.3,0.7, 1.3,8, -1,-1, 0.2,3.1, 2.8,3.1 };
    static const double dT[] = { 1.4,0.8, 1.4,7.3, 2.1,8, 2.9,8, -1,-1, 0.3,3.0, 2.7,3.0 };
    static const double dY[] = { 0.2,2.4, 2.0,5.8, -1,-1, 3.8,2.4, 1.0,8 };
    static const double dD[] = { 3.8,0, 3.8,8, -1,-1, 3.6,3.0, 2.2,2.95, 1.2,3.1, 0.45,3.8, 0.2,4.8, 0.2,6.6, 0.5,7.5, 1.3,7.95, 3.6,8 };
    static const double* t[10] = { d0, d1, d2, d3, d4, d5, d6, d7, d8, d9 };
    static const int s[10] = { sizeof(d0), sizeof(d1), sizeof(d2), sizeof(d3), sizeof(d4), sizeof(d5), sizeof(d6), sizeof(d7),
                               sizeof(d8), sizeof(d9) };
    if (c >= '0' && c <= '9') { n = s[c - '0'] / (int)sizeof(double) / 2; return t[c - '0']; }
    switch (c) {
        case '.': n = sizeof(dDot) / (int)sizeof(double) / 2; return dDot;
        case 'm': case 'M': n = sizeof(dM) / (int)sizeof(double) / 2; return dM;
        case 'k': case 'K': n = sizeof(dK) / (int)sizeof(double) / 2; return dK;
        case 'i': case 'I': n = sizeof(dI) / (int)sizeof(double) / 2; return dI;
        case 'f': case 'F': n = sizeof(dF) / (int)sizeof(double) / 2; return dF;
        case 't': case 'T': n = sizeof(dT) / (int)sizeof(double) / 2; return dT;
        case 'y': case 'Y': n = sizeof(dY) / (int)sizeof(double) / 2; return dY;
        case 'd': case 'D': n = sizeof(dD) / (int)sizeof(double) / 2; return dD;
        default: n = 0; return 0;
    }
}


// Car-confirmed visible bounds of the 0x04/0x05 vector plane and every
// badge placement renderModernHudScene uses, in raw plane coordinates.
// A badge's drawn extent never exceeds its radius (EU disc r, US sign
// 0.82 r wide, alert triangle 0.98 r wide with apex at -0.96 r), so
// centre +/- r inside the bounds proves no clipping on the windscreen.
static const double kHudXMin = 24.0, kHudXMax = 144.0;
static const double kHudYMin = 0.0, kHudYMax = 120.0;
struct BadgePlace { double cx, cy, r; };
static const BadgePlace kNavBothSign     = { 123.0, 28.0, 18.5 };
static const BadgePlace kNavBothAlert    = { 123.0, 82.0, 18.0 };
static const BadgePlace kNavSingleSign   = { 121.0, 58.0, 21.5 };
static const BadgePlace kNavSingleAlert  = { 121.0, 59.0, 21.0 };
static const BadgePlace kCruiseBothSign  = { 84.0, 31.0, 23.5 };
static const BadgePlace kCruiseBothAlert = { 84.0, 88.0, 22.5 };
static const BadgePlace kCruiseSingleSign  = { 84.0, 60.0, 27.0 };
static const BadgePlace kCruiseSingleAlert = { 84.0, 61.0, 26.0 };
// Lane row and arrow column extents in the same plane coordinates.
static const double kLaneLeft = 28.0, kLaneRightBadges = 94.0;
static const double kLaneRightMany = 95.0, kLaneRightPlain = 138.0;
static const double kLaneTop = 16.0, kLaneBotDist = 86.0, kLaneBot = 110.0;
static const double kArrowCxBadges = 62.0, kArrowCxPlain = 84.0;
static const double kArrowTop = 8.0, kArrowBotDist = 82.0, kArrowBot = 108.0;

// 6WB top-line bitmap alert palette (full ARGB, unlike the fixed-index
// vector palette): the exact peripheral-vision colour coding. Police
// bright blue border with dark blue star, construction MUTCD orange,
// radar red with a cyan lens dot, closed lane red. The cluster's own
// brightness control handles night luminance on this surface.
static const unsigned kBmpPoliceBlue   = 0xFF0091FFu;  // bright blue, not navy
static const unsigned kBmpPoliceStar   = 0xFF003A8Cu;  // bold dark blue
static const unsigned kBmpConstruction = 0xFFFF7A00u;  // MUTCD construction orange
static const unsigned kBmpRadarRed     = 0xFFE01010u;
static const unsigned kBmpLensCyan     = 0xFF35D6FFu;
static const unsigned kBmpClosedRed    = 0xFFE01010u;
static const int kLensDotSegments = 12;  // small filled lens dot, minimal vertices

} // namespace hudicon

#endif
