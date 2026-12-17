#pragma once
// Entertainment volume popup gate (build4). Window widened 350->900 ms: F16 C08 may arrive
// later than the old window (bar never showed, volume itself worked). Telephone revert C08
// (~500 ms after a telephone step) stays suppressed by the 1500 ms telephone guard.
// Mic-busy suppression expires 60 s after the last connection-table refresh that showed a
// telephone connection, so a stale table cannot suppress the bar forever; during a real call
// volume keys produce telephone steps, whose guard covers the entertainment revert.
namespace volgate {
struct In { long long now, volKeyAt, muteKeyAt, knobHeldAt, wheelHeldAt, telVolAt, micBusyAt;
            bool knobHeld, wheelHeld, micBusy; unsigned kind; };
enum Out { kShow, kNoKey, kDuringCall };
inline Out decide(const In& i) {
    const bool user = (i.now - i.volKeyAt < 900) || (i.now - i.muteKeyAt < 900) ||
                      (i.knobHeld && i.now - i.knobHeldAt < 10000) ||
                      (i.wheelHeld && i.now - i.wheelHeldAt < 10000);
    if (!user) return kNoKey;
    const bool busy = i.micBusy && (i.now - i.micBusyAt < 60000);
    if (i.kind == 0 && (busy || i.now - i.telVolAt < 1500)) return kDuringCall;
    return kShow;
}
}  // namespace volgate
