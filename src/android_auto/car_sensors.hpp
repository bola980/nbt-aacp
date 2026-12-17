// SPDX-License-Identifier: GPL-3.0-only
// car_sensors.hpp - Build #3 driving-status plumbing, LOG ONLY (toggle aa-car-sensors-on, default off).
// Proven car signals: CDS driving.gear + driving.speedActual via plugin vehicle feed
// (/fs/ram3/nbt-aa-vehicle, vehicle_feed.hpp). NOT proven / absent: parking-brake signal,
// AA gear/parking-brake proto constants, DRIVING_STATUS payload encoding. Nothing here is
// sent to the phone; it derives parked/moving for logs so tonight's car test can prove the
// signal path before any wire encoding is invented. Pure, host-tested.
#ifndef NBT_CAR_SENSORS_HPP
#define NBT_CAR_SENSORS_HPP

#include <string.h>

namespace carsens {

enum State { kUnknown, kParked, kMoving };

struct Reading {
    char gear;      // P R N D ? (0 = none seen)
    long speedMm;   // last speed mm/s, -1 unknown
    State state;
};

// Parse vehicle-feed text ("g <ms> <letter>", "s <ms> <mm/s>" lines). Last of each wins.
inline Reading parse(const char* text) {
    Reading r;
    r.gear = 0;
    r.speedMm = -1;
    r.state = kUnknown;
    if (!text) return r;
    const char* p = text;
    while (*p) {
        const char* eol = strchr(p, '\n');
        const size_t len = eol ? (size_t)(eol - p) : strlen(p);
        if (len > 4 && p[0] == 'g' && p[1] == ' ') {
            const char g = p[len - 1];
            if (g == 'P' || g == 'R' || g == 'N' || g == 'D' || g == '?') r.gear = g;
        } else if (len > 4 && p[0] == 's' && p[1] == ' ') {
            long v = -1;
            bool any = false;
            for (size_t i = len; i > 2 && p[i - 1] >= '0' && p[i - 1] <= '9'; --i) any = true;
            if (any) {
                v = 0;
                size_t i = len;
                while (i > 2 && p[i - 1] >= '0' && p[i - 1] <= '9') --i;
                for (; i < len; ++i) v = v * 10 + (p[i] - '0');
                r.speedMm = v;
            }
        }
        if (!eol) break;
        p = eol + 1;
    }
    // Parked only on positive evidence: gear P, or speed exactly 0 in N.
    // Moving on speed > 0.5 m/s. Everything else stays unknown (no guessing).
    if (r.speedMm > 500) r.state = kMoving;
    else if (r.gear == 'P') r.state = kParked;
    else if (r.gear == 'N' && r.speedMm == 0) r.state = kParked;
    return r;
}

inline const char* stateName(State s) { return s == kParked ? "parked" : s == kMoving ? "moving" : "unknown"; }

}  // namespace carsens

#endif
