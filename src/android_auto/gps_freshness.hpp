// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// gps_freshness.hpp - car GPS fix freshness, shared by the file consumer (aa_video_capture.cpp).
//
// The fix carries the time the car's GPSPosition update was received (epoch ms, written into
// /fs/ram3/nbt-aa-gps by the plugin) and the accuracy the car reported, or -1 when it reported
// none. Freshness is judged by that timestamp, not by the file's mtime alone: a rewritten file
// must not make an old fix look new, and the session must never stamp a stale fix with the
// current time. The NBT-AAD patch (patches/nbt-aad-zz-sensor-gps.patch) mirrors the same
// 5 s limit at send time; keep the two in step.
#pragma once
#include <stdint.h>

namespace gpsfresh {

enum { kMaxFixAgeMs = 5000, kMaxFutureMs = 1000 };

inline bool fixFresh(int64_t fixTimeMs, int64_t nowMs) {
    if (fixTimeMs <= 0) return false;
    const int64_t age = nowMs - fixTimeMs;
    return age >= -kMaxFutureMs && age <= kMaxFixAgeMs;
}

// Accuracy in millimetres as sent to the phone, or -1 for unknown. Unknown stays unknown:
// fabricating a confident accuracy for a fix of unknown quality is worse than omitting it.
inline bool accuracyKnown(int32_t accuracyE3) { return accuracyE3 >= 0 && accuracyE3 <= 1000000; }

}  // namespace gpsfresh
