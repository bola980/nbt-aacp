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
