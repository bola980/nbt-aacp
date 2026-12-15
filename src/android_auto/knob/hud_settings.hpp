// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// hud_settings.hpp - HUD & Cluster settings shared by the iDrive plugin (writer) and nbt_cluster (reader).
//
// The plugin persists choices as files in the package directory, absent file = default, exactly like every
// other setting (aa_entry_plugin.cpp choiceGet/choiceSet, flag files). nbt_cluster polls them live, so a
// change applies without a reboot. Defaults preserve the behaviour before these settings existed:
// routing follows the car's own HUD navigation setting (both buffer pairs drawn, the car renders one),
// arrows keep the layout's native style, speed signs auto-detect, every alert class is shown.
//
// Files (in /var/opt/hmi/data/rw/NbtAndroidAutoRT):
//   hud-routing     "follow" (default) | "hud" | "cluster"
//   hud-arrow-style "3d" (default) | "classic"
//   hud-signs       "auto" (default) | "us" | "eu"
//   hud-alert-police-off / hud-alert-radar-off / hud-alert-construction-off / hud-alert-closed-off
//                   presence hides that alert class (the hud-*-off pattern of hud-lanes-off etc.)
#pragma once
#include <string>

namespace hudset {

enum Routing { kFollowCar = 0, kHudOnly = 1, kClusterOnly = 2 };
enum ArrowStyle { kArrow3d = 0, kArrowClassic = 1 };
enum SignMode { kSignAuto = 0, kSignUs = 1, kSignEu = 2 };

// alert classes as written by nbt_sli.h into the speed-limit state file (alert=N)
enum Alert { kAlertNone = 0, kAlertPolice = 1, kAlertRadar = 2, kAlertConstruction = 3, kAlertClosedLane = 4 };

struct Settings {
    Routing routing;
    ArrowStyle arrow;
    SignMode signs;
    bool showPolice, showRadar, showConstruction, showClosedLane;
    Settings() : routing(kFollowCar), arrow(kArrow3d), signs(kSignAuto),
                 showPolice(true), showRadar(true), showConstruction(true), showClosedLane(true) {}
};

inline std::string firstWord(const std::string& s) {
    size_t b = 0;
    while (b < s.size() && (s[b] == ' ' || s[b] == '\t' || s[b] == '\r' || s[b] == '\n')) ++b;
    size_t e = b;
    while (e < s.size() && s[e] != ' ' && s[e] != '\t' && s[e] != '\r' && s[e] != '\n') ++e;
    return s.substr(b, e - b);
}

inline Routing parseRouting(const std::string& fileText) {
    const std::string w = firstWord(fileText);
    if (w == "hud") return kHudOnly;
    if (w == "cluster") return kClusterOnly;
    return kFollowCar;   // "follow", absent, or anything unknown: the car's own setting decides
}

inline ArrowStyle parseArrow(const std::string& fileText) {
    return firstWord(fileText) == "classic" ? kArrowClassic : kArrow3d;
}

inline SignMode parseSigns(const std::string& fileText) {
    const std::string w = firstWord(fileText);
    if (w == "us") return kSignUs;
    if (w == "eu") return kSignEu;
    return kSignAuto;
}

// Which surfaces receive guidance. followCar draws both pairs like the factory navigation does and lets
// the iDrive "HUD navigation" setting render one of them (discussion 38); the explicit choices suppress
// the other surface so it stays clean even when the car setting points the other way.
inline bool drawHud(const Settings& s) { return s.routing != kClusterOnly; }
inline bool drawCluster(const Settings& s) { return s.routing != kHudOnly; }

// The surface decision for one routing choice on one car. haveCluster / haveHud say which renderers
// actually exist in this layout (probed, never assumed): a 6WA with HUD mirror has both buffer pairs, a
// 6WB with a windscreen HUD has the cluster renderer plus the dedicated HUD renderer when its fields
// answer the probe, a plain 6WB or a dedicated-HUD-only layout has one. An explicit choice for a surface
// the car does not have yields kActiveNone: guidance is suppressed rather than drawn on the surface the
// driver asked to keep clean. followCar yields kActiveBoth only where the car itself gates the two pairs
// (6WA mirror, followBoth); where both renderers exist but no car gating is known (6WB plus dedicated
// HUD) followCar keeps the layout's primary surface, which is the pre-settings behaviour.
enum ActiveSurface { kActiveNone = 0, kActiveCluster = 1, kActiveHud = 2, kActiveBoth = 3 };
inline ActiveSurface activeSurface(Routing routing, bool haveCluster, bool haveHud,
                                   bool primaryHud, bool followBoth) {
    if (routing == kHudOnly) return haveHud ? kActiveHud : kActiveNone;
    if (routing == kClusterOnly) return haveCluster ? kActiveCluster : kActiveNone;
    if (haveCluster && haveHud && followBoth) return kActiveBoth;
    if (primaryHud) return haveHud ? kActiveHud : (haveCluster ? kActiveCluster : kActiveNone);
    return haveCluster ? kActiveCluster : (haveHud ? kActiveHud : kActiveNone);
}
inline bool surfaceHasCluster(ActiveSurface a) { return a == kActiveCluster || a == kActiveBoth; }
inline bool surfaceHasHud(ActiveSurface a) { return a == kActiveHud || a == kActiveBoth; }

// The alert to display after the per-class toggles: a hidden class shows nothing.
inline int visibleAlert(const Settings& s, int alert) {
    switch (alert) {
        case kAlertPolice: return s.showPolice ? alert : kAlertNone;
        case kAlertRadar: return s.showRadar ? alert : kAlertNone;
        case kAlertConstruction: return s.showConstruction ? alert : kAlertNone;
        case kAlertClosedLane: return s.showClosedLane ? alert : kAlertNone;
        default: return alert;   // unknown future classes pass through rather than vanish
    }
}

// Speed sign rendering choice: the detector reports the sign family it read (usRect), the setting can
// force one family. Auto renders what was read.
inline bool renderUsSign(const Settings& s, bool detectedUsRect) {
    if (s.signs == kSignUs) return true;
    if (s.signs == kSignEu) return false;
    return detectedUsRect;
}

}  // namespace hudset
