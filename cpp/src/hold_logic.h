// HOLD handover decisions that need no XPLM (host-testable).
//
// A HOLD row is flown by the model's native LNAV: the plugin hands the lateral
// axis over when the active fix is the hold fix and the CDI distance is under
// 3 NM.  Until 2026-12-19 the "active fix" was read only from g_track, which is
// invalid while a DIR is active (the DIR branch returns before leg tracking).
// A HOLD inserted after DIR, at the DIR target, was therefore never handed
// over.  The live flight also still showed the DIR's T-P marker on the FPLN,
// so the old !dirPressed gate blocked the handover a second time.
#pragma once

#include <string>

namespace a333 {

// Which fix must be compared with FplnHold::fix for the handover trigger.
// While a DIR is active its target is the active fix (g_track is not built).
// Outside DIR the tracked leg fix is the active fix.
inline std::string HoldHandoverActiveFix(bool dirActive,
                                         const std::string& dirTarget,
                                         bool trackValid,
                                         const std::string& trackFix) {
    if (dirActive && !dirTarget.empty()) return dirTarget;
    return trackValid ? trackFix : std::string();
}

// Is the DIR (T-P) marker now a NEW pilot command that must break the active
// hold handover?  When the hold was inserted while its DIR target was already
// shown, the same marker remains in the book for the next frames; it is the
// context that led to the handover, not a command to leave it.  A different DIR
// target always releases, and any DIR during an ordinary hold (fromDir=false)
// releases as before.  The caller clears fromDir once the marker disappears, so
// a later DIR to the same fix is again treated as new.
inline bool HoldReleasedByDir(bool fromDir, const std::string& heldDirTarget,
                              bool dirPressed,
                              const std::string& currentDirTarget) {
    if (!dirPressed) return false;
    return !(fromDir && !heldDirTarget.empty() &&
             currentDirTarget == heldDirTarget);
}

// A hold that is armed while the DIR marker is already present (and still
// points at the hold fix) must remember that context so the same marker does
// not release the handover next frame.
inline bool HoldArmedUnderDir(bool dirActive, bool dirPressed,
                              const std::string& dirTarget,
                              const std::string& holdFix) {
    return dirActive && dirPressed && !dirTarget.empty() && dirTarget == holdFix;
}

// The FPLN can keep showing the completed DIR's T-P row for a while after the
// aircraft passed its target.  BuildRouteFromBook already treats that marker
// as consumed via g_dirCompletedTarget and suppresses DIR re-entry.  The hold
// code must do the same: when a HOLD at the NEXT fix (e.g. SS200 after a DIR to
// PD507) hands over to native LNAV, the stale T-P->PD507 otherwise looks like
// a fresh DIR command on the very next frame and releases the handover again.
// That produced a handover/release loop every frame at SS200 on 2026-12-19
// (1.0.4, 388 handover + 388 release logs in ~5 s, native LNAV never stayed).
inline bool HoldDirMarkerIsStale(bool dirPressed,
                                 const std::string& dirTarget,
                                 const std::string& completedDirTarget) {
    return dirPressed && !completedDirTarget.empty() &&
           dirTarget == completedDirTarget;
}

}  // namespace a333
