// A330 RF bank control and end-of-arc bridge.
// Kept separate from the 757 guidance engine so the A330 control law can be
// regression-tested on the host without X-Plane or any 757 source changes.
#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include "guidance.h"

namespace a333 {

struct RfBankTuning {
    double captureTrimMaxDeg = 10.0;
    double radialGainDegPerNm = 8.0;
    double radialDampDegPerNmPerSec = 8.0;
    double radialMaxDeg = 6.0;
};

struct RfBankRuntime {
    bool feedForwardUsed = true;
    bool trendInit = false;
    double lastDesiredMagDeg = 0.0;
    bool radialRateInit = false;
    double lastRadialErrNm = 0.0;

    void reset() { *this = RfBankRuntime{}; }
};

struct RfBankDebug {
    bool feedForwardUsed = true;
    bool outsideCircle = false;
    double gateErrDeg = 0.0;
    double courseDeltaDeg = 0.0;
    double trackTrimDeg = 0.0;
    double radialTrimDeg = 0.0;
};

inline double RfBankTargetDeg(const lvnv::LnavResult& l, double trackMagDeg,
                              double kTrack, double maxBankDeg, double dt,
                              const RfBankTuning& tuning, RfBankRuntime& runtime,
                              RfBankDebug* debug = nullptr) {
    using lvnv::clampd;
    using lvnv::normalize180;
    const double trackErr = normalize180(l.desiredCourseMagDeg - trackMagDeg);

    // This gate protects against a genuinely inconsistent arc direction.  It
    // must not, however, disable radial capture merely because the aircraft
    // entered a short arc with the previous leg's bank and track.
    const double gateErr = l.arcTangentValid
                               ? normalize180(l.arcTangentMagDeg - trackMagDeg)
                               : trackErr;
    bool useFf = true;
    const double dropDeg = runtime.feedForwardUsed ? 2.0 : 0.5;
    if (std::abs(gateErr) > dropDeg && gateErr * l.turnBankDeg < 0.0) {
        useFf = false;
    }
    const double courseDelta =
        normalize180(l.desiredCourseMagDeg - runtime.lastDesiredMagDeg);
    if (runtime.trendInit && std::abs(courseDelta) > 0.12 &&
        courseDelta * l.turnBankDeg < 0.0) {
        useFf = false;
    }
    runtime.trendInit = true;
    runtime.lastDesiredMagDeg = l.desiredCourseMagDeg;
    runtime.feedForwardUsed = useFf;

    // The rotated RF target already contains the geometric radial capture
    // command.  Unlike ArcFeedForwardFallbackDeg, this capture is allowed to
    // reverse a small nominal bank when the aircraft is INSIDE the circle:
    // that reversal is what widens the path back onto the radius.  The old
    // fallback pinned the nominal bank and let the 2026-12-13 LS803->LS602
    // radial error grow from -0.06 to -0.73 NM without correcting it.
    const bool inside = l.turnRadialErrNm < 0.0;
    const double trackTrim =
        inside ? kTrack * trackErr
               : clampd(0.3 * kTrack * trackErr,
                        -tuning.captureTrimMaxDeg, tuning.captureTrimMaxDeg);

    double radialRate = 0.0;
    if (runtime.radialRateInit && dt > 1.0e-3) {
        radialRate = clampd(
            (l.turnRadialErrNm - runtime.lastRadialErrNm) / dt, -2.0, 2.0);
    }
    runtime.lastRadialErrNm = l.turnRadialErrNm;
    runtime.radialRateInit = true;

    // The additional fly-by radial term is useful OUTSIDE the circle, where
    // it has the same sign as the rotated-target capture.  Inside a LEFT arc
    // the generic signed helper has the opposite sign to that capture, so
    // applying it here would fight the geometric correction.  Inside either
    // turn direction, use the rotated-target term alone.
    const bool outside = l.turnRadialErrNm > 0.0;
    const double radialTrim =
        outside ? lvnv::ArcRadialBankCorrectionDeg(
                      l.turnRadialErrNm, radialRate, l.turnBankDeg,
                      tuning.radialGainDegPerNm,
                      tuning.radialDampDegPerNmPerSec, tuning.radialMaxDeg)
                : 0.0;

    if (debug) {
        debug->feedForwardUsed = useFf;
        debug->outsideCircle = outside;
        debug->gateErrDeg = gateErr;
        debug->courseDeltaDeg = courseDelta;
        debug->trackTrimDeg = trackTrim;
        debug->radialTrimDeg = radialTrim;
    }

    if (inside) {
        // At a large inside error the tangent itself keeps rotating at the
        // arc rate.  The old 0.3*kTrack trim saturated before it could catch
        // that rotation.  Use the configured track gain and the plugin's normal
        // total-bank limit; the existing 3 deg/s output slew remains in force.
        return clampd(l.turnBankDeg + trackTrim, -maxBankDeg, maxBankDeg);
    }
    if (useFf) {
        return clampd(l.turnBankDeg + trackTrim + radialTrim,
                      -maxBankDeg, maxBankDeg);
    }
    return clampd(lvnv::ArcFeedForwardFallbackDeg(
                      l.turnBankDeg, trackErr, kTrack, maxBankDeg,
                      tuning.captureTrimMaxDeg) + radialTrim,
                  -maxBankDeg, maxBankDeg);
}

// Physical identity of an RF arc leg.  Book row indices are NOT an identity:
// every FPLN rescan renumbers the rows (live 2026-12-13 t=705.7: the very same
// LS819 arc moved leg=47 -> 1 -> 7), so a row-based key dropped the exit bridge
// mid-arc and the synthetic fly-by then commanded 25 deg of opposite bank.
struct RfArcIdentity {
    std::string fixId;       // exit fix of the arc leg
    double radiusNm = 0.0;   // arc radius printed for that leg
    std::string nextId;      // fix after the arc; separates two occurrences of
                             // the same exit fix in a merged book
};

inline bool RfArcIdentityValid(const RfArcIdentity& id) {
    return !id.fixId.empty() && id.radiusNm >= 0.3;
}

// Same physical arc?  The radius is printed in whole NM while CIFP carries
// 0.001 NM, so compare it with a tolerance.  A missing nextId on either side
// (the book tail has not been scanned yet) must NOT release the bridge: rolling
// out of a live arc is far worse than holding a bounded course command for a
// few more seconds.
inline bool RfArcIdentitySame(const RfArcIdentity& a, const RfArcIdentity& b) {
    if (!RfArcIdentityValid(a) || !RfArcIdentityValid(b)) return false;
    if (a.fixId != b.fixId) return false;
    if (std::abs(a.radiusNm - b.radiusNm) > 0.25) return false;
    if (!a.nextId.empty() && !b.nextId.empty() && a.nextId != b.nextId) {
        return false;
    }
    return true;
}

// An RF leg can reach its computed radial end before the A330 FMS sequences.
// While the tracked leg is the SAME PHYSICAL ARC, hold its exit tangent with a
// bounded course-only command instead of letting a synthetic fly-by demand full
// bank in the opposite direction.  A real leg advance changes the identity and
// releases this bridge immediately.
inline bool RfExitBridgeActive(const std::string& source, bool rememberedRf,
                               bool trackedArc, const RfArcIdentity& remembered,
                               const RfArcIdentity& tracked) {
    return source != "RF ARC" && rememberedRf && trackedArc &&
           RfArcIdentitySame(remembered, tracked);
}

// Which course the bridge steers to: the frozen exit tangent, or the arc's own
// tangent at the aircraft when the next leg continues the same turn as another
// RF arc (chained arcs, e.g. ZULS DEP28R).  Freezing the exit tangent there
// rolls the aircraft out of a turn that has to keep going.
inline double RfExitBridgeRefCourseMagDeg(double exitCourseMagDeg,
                                          double liveArcTangentMagDeg,
                                          bool followArc) {
    return followArc ? liveArcTangentMagDeg : exitCourseMagDeg;
}

inline double RfExitBridgeBankDeg(double refCourseMagDeg, double trackMagDeg,
                                  double kTrack, double trimMaxDeg = 10.0,
                                  bool followArc = false) {
    // Holding a FIXED exit tangent is a soft course-only law: the arc is over,
    // so only a gentle roll-out is wanted.  Following a LIVE arc tangent is
    // path tracking, so it uses the normal track gain.
    const double gain = followArc ? kTrack : 0.3 * kTrack;
    return lvnv::clampd(
        gain * lvnv::normalize180(refCourseMagDeg - trackMagDeg),
        -trimMaxDeg, trimMaxDeg);
}

} // namespace a333
