// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Host test for hud_settings.hpp: parsing, routing, alert toggles, sign choice.
// Build: g++ -std=gnu++0x -O1 -Wall -Wextra -o /tmp/test_hud_settings test_hud_settings_host.cpp
#include "hud_settings.hpp"
#include <cstdio>

static int checks = 0, failed = 0;
#define CHECK(cond) do { ++checks; if (!(cond)) { ++failed; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); } } while (0)

int main() {
    using namespace hudset;

    // defaults preserve pre-settings behaviour
    Settings d;
    CHECK(d.routing == kFollowCar && d.arrow == kArrow3d && d.signs == kSignAuto);
    CHECK(drawHud(d) && drawCluster(d));
    CHECK(visibleAlert(d, kAlertPolice) == kAlertPolice);
    CHECK(visibleAlert(d, kAlertClosedLane) == kAlertClosedLane);
    CHECK(renderUsSign(d, true) && !renderUsSign(d, false));

    // parsing: absent/unknown/garbage fall back to defaults, whitespace tolerated
    CHECK(parseRouting("") == kFollowCar);
    CHECK(parseRouting("follow\n") == kFollowCar);
    CHECK(parseRouting("hud\n") == kHudOnly);
    CHECK(parseRouting("  cluster \n") == kClusterOnly);
    CHECK(parseRouting("nonsense") == kFollowCar);
    CHECK(parseArrow("") == kArrow3d);
    CHECK(parseArrow("classic\n") == kArrowClassic);
    CHECK(parseArrow("3d") == kArrow3d);
    CHECK(parseSigns("") == kSignAuto);
    CHECK(parseSigns("us\n") == kSignUs);
    CHECK(parseSigns("eu") == kSignEu);
    CHECK(parseSigns("mph") == kSignAuto);

    // routing mutual exclusivity
    Settings h; h.routing = kHudOnly;
    CHECK(drawHud(h) && !drawCluster(h));
    Settings c; c.routing = kClusterOnly;
    CHECK(!drawHud(c) && drawCluster(c));

    // surface decision per car layout. 6WA+HUD: both pairs, car gates follow.
    CHECK(activeSurface(kFollowCar, true, true, false, true) == kActiveBoth);
    CHECK(activeSurface(kHudOnly, true, true, false, true) == kActiveHud);
    CHECK(activeSurface(kClusterOnly, true, true, false, true) == kActiveCluster);
    // 6WB+HUD (both renderers probed, no known car gating): follow keeps the primary surface,
    // explicit choices reach the other renderer instead of suppressing into nothing.
    CHECK(activeSurface(kFollowCar, true, true, false, false) == kActiveCluster);
    CHECK(activeSurface(kFollowCar, true, true, true, false) == kActiveHud);
    CHECK(activeSurface(kHudOnly, true, true, false, false) == kActiveHud);
    CHECK(activeSurface(kClusterOnly, true, true, true, false) == kActiveCluster);
    // single-surface cars: the opposite explicit choice suppresses, never draws on the clean surface.
    CHECK(activeSurface(kHudOnly, true, false, false, false) == kActiveNone);
    CHECK(activeSurface(kClusterOnly, false, true, true, false) == kActiveNone);
    CHECK(activeSurface(kFollowCar, true, false, false, false) == kActiveCluster);
    CHECK(activeSurface(kFollowCar, false, true, true, false) == kActiveHud);
    CHECK(activeSurface(kFollowCar, false, false, false, false) == kActiveNone);
    CHECK(surfaceHasCluster(kActiveBoth) && surfaceHasHud(kActiveBoth));
    CHECK(surfaceHasCluster(kActiveCluster) && !surfaceHasHud(kActiveCluster));
    CHECK(!surfaceHasCluster(kActiveHud) && surfaceHasHud(kActiveHud));
    CHECK(!surfaceHasCluster(kActiveNone) && !surfaceHasHud(kActiveNone));

    // per-class alert toggles hide only their class
    Settings t; t.showPolice = false; t.showClosedLane = false;
    CHECK(visibleAlert(t, kAlertPolice) == kAlertNone);
    CHECK(visibleAlert(t, kAlertRadar) == kAlertRadar);
    CHECK(visibleAlert(t, kAlertConstruction) == kAlertConstruction);
    CHECK(visibleAlert(t, kAlertClosedLane) == kAlertNone);
    CHECK(visibleAlert(t, kAlertNone) == kAlertNone);
    CHECK(visibleAlert(t, 9) == 9);   // unknown classes pass through

    // forced sign family overrides detection
    Settings us; us.signs = kSignUs;
    CHECK(renderUsSign(us, false) && renderUsSign(us, true));
    Settings eu; eu.signs = kSignEu;
    CHECK(!renderUsSign(eu, true) && !renderUsSign(eu, false));

    printf("%d/%d checks passed\n", checks - failed, checks);
    return failed ? 1 : 0;
}
