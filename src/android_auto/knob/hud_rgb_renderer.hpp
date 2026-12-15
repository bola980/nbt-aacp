/* SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0 */
/* hud_rgb_renderer.hpp - Car-verified 16-colour BMW F11/F15 HUD Vector Theme & Config (0x04/0x05).
 *
 * Car-verified F11 full-colour HUD hardware palette (0x00..0x0F on 0x04/0x05, photo 2026-12-14):
 *   0x04 (also 0x00,0x01,0x0C,0x0F) = Pure bright white
 *   0x02 (also 0x0B)                = Vivid BMW amber-orange
 *   0x05, 0x06                      = Traffic-sign bright red / red-orange
 *   0x03, 0x08                      = Deep dark crimson (opaque dark ink / night 3D shadow)
 *   0x07, 0x0E                      = Light silver-grey (day 3D sculpted bevel)
 *   0x0D                            = Soft cool grey (dimmed inactive lanes, dividers, cross-road shadow)
 *   0x09, 0x0A                      = Black / cutout
 *
 * There is no blue, cyan or yellow index in this car-verified palette (the
 * 6WB HUDTerminal palette is likewise white/cream/greys/black/red, no blue
 * or yellow: docs/CLUSTER-HUDTERMINAL.md). Alert classes are therefore
 * colour-coded with the closest faithful indices on vector surfaces: police
 * cool slate-grey 0x0D (the only cool tone), construction amber-orange
 * 0x02 (the MUTCD orange family), radar red 0x05 with a bright silver lens
 * dot, closed lane red. The 6WB top-line bitmap is full ARGB and carries
 * the exact blue/orange/cyan coding (hud_icon_geometry.hpp). Shape always
 * carries the meaning; colour is redundant coding, never the sole channel.
 *
 * Theme override file (optional, easy to wire to iDrive Settings later):
 *   /var/opt/hmi/data/rw/NbtAndroidAutoRT/hud-theme
 *     - absent or "day"   -> Modern Day theme (white + silver 3D arrow, grey/amber lanes, red/white signs)
 *     - "night"           -> BMW Amber Night theme (two-tone amber 3D arrow, grey/amber lanes, red/silver signs)
 *     - "auto"            -> Follows /fs/ram3/nbt-aa-headlights & color-scheme automatically
 *     - key=value lines   -> Fine-grained per-element palette overrides (e.g. arrow=2, lane_active=5, etc.)
 */
#ifndef HUD_RGB_RENDERER_HPP
#define HUD_RGB_RENDERER_HPP

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

namespace hudvec {

static const char* const kThemeFile       = "/var/opt/hmi/data/rw/NbtAndroidAutoRT/hud-theme";
static const char* const kColorSchemeFile = "/var/opt/hmi/data/rw/NbtAndroidAutoRT/color-scheme";
static const char* const kHeadlightsFile  = "/fs/ram3/nbt-aa-headlights";

struct Theme {
    const char* name;
    uint8_t arrowMain;      // Foreground 3D arrow body
    uint8_t arrowBevel;     // 3D drop-bevel / edge highlight
    uint8_t crossRoad;      // Subtle intersecting cross-road behind turn arrow
    uint8_t laneActive;     // Recommended lane arrows
    uint8_t laneInactive;   // Non-recommended lane arrows
    uint8_t laneDivider;    // Vertical dashed lane divider ticks
    uint8_t speedRing;      // Outer red ring of speed-limit sign
    uint8_t speedDisc;      // Inner white/silver disc of speed-limit sign
    uint8_t speedInkOuter;  // Proven opaque dark crimson digit stroke
    uint8_t speedInkCore;   // Black inner core stroke
    uint8_t alertRing;      // Outer red triangle of camera/hazard alert (radar)
    uint8_t alertFill;      // Inner white/silver triangle fill
    uint8_t alertInk;       // Camera / exclamation glyph ink
    uint8_t policeAccent;   // Police triangle border (cool slate, closest to blue)
    uint8_t policeFill;     // Police inner field
    uint8_t policeInk;      // Police star
    uint8_t constructionBorder; // Construction triangle border
    uint8_t constructionFill;   // Construction orange field / barrier stripes
    uint8_t constructionInk;    // Construction barrier board and legs
    uint8_t radarLens;      // Radar camera lens dot (bright silver; no cyan index)
    uint8_t closedAccent;   // Closed-lane ring and X
    uint8_t closedFill;     // Closed-lane inner disc
};

inline Theme modernDay() {
    Theme t;
    t.name          = "modern-day";
    t.arrowMain     = 0x04;  // Pure bright white top 3D face
    t.arrowBevel    = 0x0D;  // Distinct cool slate-grey 3D extruded underside/wall
    t.crossRoad     = 0x0D;  // Soft cool grey 3D perspective road lines
    t.laneActive    = 0x02;  // Vivid BMW amber-orange
    t.laneInactive  = 0x0D;  // Soft cool grey
    t.laneDivider   = 0x0D;  // Soft cool grey
    t.speedRing     = 0x05;  // Bright traffic-sign red
    t.speedDisc     = 0x04;  // Pure white disc
    t.speedInkOuter = 0x09;  // Car-verified opaque jet-black on F11 HUD
    t.speedInkCore  = 0x09;  // Pure jet-black
    t.alertRing     = 0x05;  // Bright traffic-sign red
    t.alertFill     = 0x04;  // Pure white interior
    t.alertInk      = 0x09;  // Pure jet-black camera icon
    t.policeAccent  = 0x0D;  // Soft cool slate-grey, the palette's only cool tone
    t.policeFill    = 0x04;  // Pure white interior
    t.policeInk     = 0x09;  // Bold black star
    t.constructionBorder = 0x09;  // Black border
    t.constructionFill   = 0x02;  // Vivid amber-orange, MUTCD road-work family
    t.constructionInk    = 0x09;  // Black barrier and legs
    t.radarLens     = 0x07;  // Bright silver lens dot
    t.closedAccent  = 0x05;  // Bright traffic-sign red ring and X
    t.closedFill    = 0x04;  // Pure white interior
    return t;
}

inline Theme amberNight() {
    Theme t;
    t.name          = "amber-night";
    t.arrowMain     = 0x02;  // Vivid BMW amber-orange top 3D face
    t.arrowBevel    = 0x03;  // Deep crimson-amber 3D extruded underside/wall
    t.crossRoad     = 0x0D;  // Soft dimmed grey 3D road lines
    t.laneActive    = 0x02;  // Vivid BMW amber-orange
    t.laneInactive  = 0x0D;  // Soft dimmed grey
    t.laneDivider   = 0x0D;  // Soft dimmed grey
    t.speedRing     = 0x05;  // Traffic-sign red
    t.speedDisc     = 0x07;  // Warm silver-white disc for night comfort
    t.speedInkOuter = 0x09;  // Pure jet-black
    t.speedInkCore  = 0x09;
    t.alertRing     = 0x05;
    t.alertFill     = 0x07;
    t.alertInk      = 0x09;
    // Same colour coding at night, fills dropped to silver for glare-free
    // luminance; accents keep their hue identity against the amber theme.
    t.policeAccent  = 0x0D;
    t.policeFill    = 0x07;
    t.policeInk     = 0x09;
    t.constructionBorder = 0x09;
    t.constructionFill   = 0x02;
    t.constructionInk    = 0x09;
    t.radarLens     = 0x07;
    t.closedAccent  = 0x05;
    t.closedFill    = 0x07;
    return t;
}

inline bool isCarNight() {
    FILE* cf = fopen(kColorSchemeFile, "r");
    if (cf) {
        char b[32] = "";
        if (fgets(b, sizeof(b), cf)) {
            fclose(cf);
            if (!strncmp(b, "night", 5)) return true;
            if (!strncmp(b, "day", 3)) return false;
        } else {
            fclose(cf);
        }
    }
    FILE* hf = fopen(kHeadlightsFile, "r");
    if (!hf) return false;
    char b[96] = "";
    const size_t n = fread(b, 1, sizeof(b) - 1, hf);
    fclose(hf);
    b[n] = 0;
    const char* p = strstr(b, "\"headlights\":");
    if (!p) return false;
    return atoi(p + 13) != 0;
}

inline uint8_t parseCol(const char* v, uint8_t defVal) {
    char* end = 0;
    long c = strtol(v, &end, 0);
    if (end == v || c < 0 || c > 15) return defVal;
    return (uint8_t)c;
}

inline Theme loadTheme() {
    Theme t = modernDay();
    FILE* f = fopen(kThemeFile, "r");
    if (!f) return t;
    char line[96];
    while (fgets(line, sizeof(line), f)) {
        size_t l = strlen(line);
        while (l > 0 && (line[l - 1] == '\n' || line[l - 1] == '\r' || line[l - 1] == ' ')) line[--l] = 0;
        if (l == 0 || line[0] == '#') continue;
        if (!strcmp(line, "night")) t = amberNight();
        else if (!strcmp(line, "day")) t = modernDay();
        else if (!strcmp(line, "auto")) t = isCarNight() ? amberNight() : modernDay();
        else if (!strncmp(line, "arrow=", 6))         t.arrowMain    = parseCol(line + 6, t.arrowMain);
        else if (!strncmp(line, "bevel=", 6))         t.arrowBevel   = parseCol(line + 6, t.arrowBevel);
        else if (!strncmp(line, "crossroad=", 10))    t.crossRoad    = parseCol(line + 10, t.crossRoad);
        else if (!strncmp(line, "lane_active=", 12))  t.laneActive   = parseCol(line + 12, t.laneActive);
        else if (!strncmp(line, "lane_inactive=", 14))t.laneInactive = parseCol(line + 14, t.laneInactive);
        else if (!strncmp(line, "lane_div=", 9))      t.laneDivider  = parseCol(line + 9, t.laneDivider);
        else if (!strncmp(line, "speed_ring=", 11))   t.speedRing    = parseCol(line + 11, t.speedRing);
        else if (!strncmp(line, "speed_disc=", 11))   t.speedDisc    = parseCol(line + 11, t.speedDisc);
        else if (!strncmp(line, "alert_ring=", 11))   t.alertRing    = parseCol(line + 11, t.alertRing);
        else if (!strncmp(line, "alert_fill=", 11))   t.alertFill    = parseCol(line + 11, t.alertFill);
        else if (!strncmp(line, "alert_ink=", 10))    t.alertInk     = parseCol(line + 10, t.alertInk);
        else if (!strncmp(line, "speed_ink=", 10))    t.speedInkCore = t.speedInkOuter = parseCol(line + 10, t.speedInkCore);
        else if (!strncmp(line, "police_accent=", 14)) t.policeAccent = parseCol(line + 14, t.policeAccent);
        else if (!strncmp(line, "police_fill=", 12))  t.policeFill   = parseCol(line + 12, t.policeFill);
        else if (!strncmp(line, "police_ink=", 11))   t.policeInk    = parseCol(line + 11, t.policeInk);
        else if (!strncmp(line, "construction_border=", 20)) t.constructionBorder = parseCol(line + 20, t.constructionBorder);
        else if (!strncmp(line, "construction_fill=", 18))   t.constructionFill   = parseCol(line + 18, t.constructionFill);
        else if (!strncmp(line, "construction_ink=", 17))    t.constructionInk    = parseCol(line + 17, t.constructionInk);
        else if (!strncmp(line, "radar_lens=", 11))   t.radarLens    = parseCol(line + 11, t.radarLens);
        else if (!strncmp(line, "closed_accent=", 14)) t.closedAccent = parseCol(line + 14, t.closedAccent);
        else if (!strncmp(line, "closed_fill=", 12))  t.closedFill   = parseCol(line + 12, t.closedFill);
    }
    fclose(f);
    return t;
}

inline int themeKey(const Theme& t) {
    unsigned k = 0;   // unsigned: 22 fields overflow a signed accumulator
    // Every palette field: a theme-file edit to any of them must redraw.
    const uint8_t f[] = {t.arrowMain, t.arrowBevel, t.crossRoad, t.laneActive, t.laneInactive,
                         t.laneDivider, t.speedRing, t.speedDisc, t.speedInkOuter, t.speedInkCore,
                         t.alertRing, t.alertFill, t.alertInk, t.policeAccent, t.policeFill,
                         t.policeInk, t.constructionBorder, t.constructionFill, t.constructionInk,
                         t.radarLens, t.closedAccent, t.closedFill};
    for (size_t i = 0; i < sizeof(f); ++i) k = k * 17u + f[i];
    return (int)k;
}

} // namespace hudvec

#endif
