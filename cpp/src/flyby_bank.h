#pragma once

#include <algorithm>
#include <cmath>

#include "guidance.h"

namespace a333 {

// Heading still to be turned while the wings roll from `bankDeg` back to level
// at `rollRateDegPerSec`: the turn rate decays linearly with the bank, so the
// area under it is half of omega * roll-out time.  omega = g*tan(bank)/v in
// deg/s is 1092.4 * tan(bank) / gs[kt].
inline double RollOutHeadingDeg(double bankDeg, double gsKts,
                                double rollRateDegPerSec) {
    if (!(gsKts > 30.0) || !(rollRateDegPerSec > 0.1) ||
        !std::isfinite(bankDeg)) {
        return 0.0;
    }
    const double omega =
        1092.4 * std::tan(lvnv::deg2rad(std::fabs(bankDeg))) / gsKts;
    return 0.5 * omega * std::fabs(bankDeg) / rollRateDegPerSec;
}

// Roll-out knee for large fly-by corners.  The fixed 8 deg knee is correct at
// cruise speed, where a 22 deg bank only carries ~5 deg of extra heading while
// the wings unload.  The same bank at approach speed carries far more:
// 17.3 deg at 140 kt.  Live 2026-12-19 arrival AA143/AA142/AA141: the aircraft
// stayed at 22-25 deg of bank until the geometric arc ended and then overshot
// the outbound course by ~8 deg at 235 kt and up to 28 deg at 140 kt before
// rolling back.  Size the knee from the heading the bank actually carries
// during roll-out, with margin for the X-Plane AP roll-out lag.  Shallow turns
// and invalid data keep the original knee.  The guidance engine clamps the
// result to half the corner angle exactly as it does for the configured value.
inline double AdaptiveBigTurnRolloutKneeDeg(double baseKneeDeg,
                                           double turnBankDeg,
                                           double totalTurnDeg,
                                           double gsKts,
                                           double rollRateDegPerSec = 2.0) {
    if (!(std::abs(totalTurnDeg) >= 45.0) || !(gsKts > 30.0) ||
        !(rollRateDegPerSec > 0.1) || !std::isfinite(turnBankDeg) ||
        std::abs(turnBankDeg) < 0.1) {
        return baseKneeDeg;
    }
    const double carried =
        RollOutHeadingDeg(turnBankDeg, gsKts, rollRateDegPerSec);
    if (!(carried > 0.0) || !std::isfinite(carried)) return baseKneeDeg;
    // 1.5 x the ideal roll-out heading plus 4 deg for the delay between the
    // command reversal and the wings actually starting to unload.
    const double needed = 1.5 * carried + 4.0;
    const double cap = std::max(baseKneeDeg, std::abs(totalTurnDeg) * 0.5);
    return std::max(baseKneeDeg, std::min(needed, cap));
}

// Minimum-radius policy for ordinary fly-by corners.  The scheduled bank
// (22 deg) gives a radius below 1 NM at low approach speeds: 0.71 NM at
// 140 kt, 0.36 NM at 100 kt.  Clamp the planned fly-by radius to at least
// minRadiusNm by widening the radius through the engine's radius scale; the
// engine then derives the arc bank for that radius from v^2/(g*R), so the
// aircraft flies the wider arc at a correspondingly shallower bank instead of
// being asked to turn inside 1 NM.  Returns 1.0 where the natural radius is
// already >= minRadiusNm, and for invalid input.  RF arcs are fixed procedure
// geometry and do not use this scale.
inline double FlybyRadiusFactorForMinimumNm(double minRadiusNm, double gsKts,
                                           double scheduledBankDeg) {
    if (!(minRadiusNm > 0.0) || !(gsKts > 30.0) ||
        !std::isfinite(minRadiusNm) || !std::isfinite(gsKts) ||
        !std::isfinite(scheduledBankDeg)) {
        return 1.0;
    }
    const double naturalRadius =
        lvnv::turnRadiusNm(gsKts, scheduledBankDeg);
    if (!(naturalRadius > 0.01) || !std::isfinite(naturalRadius)) return 1.0;
    return std::max(1.0, minRadiusNm / naturalRadius);
}

// Straight-leg course-line homing.  xtkRightNm is positive when the aircraft
// is right of the course line.  The cross-track first establishes an intercept
// track; only that resulting track error drives bank, so the two corrections
// are not double-counted.
//
// bankDeg / gsKts / rollRateDegPerSec add the roll-out anticipation: a bank
// held until the track error is zero overshoots by the heading turned while
// the wings come back to level (live 0.6.38: 25 deg held to 13 deg past the
// intercept course, heading coasted to 23 deg past).  The heading that the
// roll-out will still consume is taken off the error, but only while the
// aircraft is already turning towards the target.  bankDeg = 0 (the default)
// leaves the law exactly as it was.
//
// maxInterceptDeg is the cross-track intercept cap.  Normal legs use 30 (the
// previous fixed cap).  A DIR leg may use the engine's direct-intercept cap
// (45): after a HOLD at high speed the aircraft can be over 10 NM off the
// start->fix line with the fix already less than 20 NM away; a 30 deg cap needs
// more along-track distance than remains and never captures before the fix
// (live 2026-12-19: T-P UNTAN, track stayed 247 deg exactly on the 30 deg
// intercept with the target 4.1 NM abeam, then it kept flying past the fix).
inline double StraightHomingBankDeg(double courseMagDeg, double trackMagDeg,
                                    double xtkRightNm, double distanceNm,
                                    double kTrack, double kXtk,
                                    double maxBankDeg, double bankDeg = 0.0,
                                    double gsKts = 0.0,
                                    double rollRateDegPerSec = 2.0,
                                    double maxInterceptDeg = 30.0) {
    const double lookahead = lvnv::clampd(0.5 * distanceNm, 1.5, 5.0);
    const double cap = std::max(0.0, maxInterceptDeg);
    const double interceptDeg = lvnv::clampd(
        kXtk * lvnv::rad2deg(std::atan2(xtkRightNm, lookahead)), -cap, cap);
    const double desiredTrack = courseMagDeg - interceptDeg;
    double err = lvnv::normalize180(desiredTrack - trackMagDeg);
    if (bankDeg * err > 0.0) {
        const double rollOut =
            RollOutHeadingDeg(bankDeg, gsKts, rollRateDegPerSec);
        err -= (err > 0.0 ? rollOut : -rollOut);
    }
    return lvnv::clampd(kTrack * err, -maxBankDeg, maxBankDeg);
}

// Reference course for the straight-leg homing bank law above.  With the A333
// engine configuration (lnavXtkControlEnable = 0) desiredCourseMagDeg is the
// plain leg course for small cross-track.  Once the engine's straight-leg
// cross-track safety net holds (|route xtk| > 1 NM), however, the engine bends
// desiredCourseMagDeg toward the course by up to 30 deg.  The bank law builds
// its own homing target from xtk, so feeding it that already-bent desired course
// subtracts the same intercept twice and makes the aircraft settle on a
// parallel track ~30 deg off course (live 2026-12-19 HOLD->DIR, OMUDI:
// cur=282.9, trk=252.9, err=30.0, cmd=0 while the FMS xtk kept growing to
// 8.1 NM).  Use the pure leg course whenever the engine has applied its net.
inline double StraightLegHomingReferenceMagDeg(const lvnv::LnavResult& l) {
    return l.xtkSafetyNetActive ? l.baseCourseMagDeg : l.desiredCourseMagDeg;
}

// The A330 FMS can leave the GPS CDI describing a leg that no longer exists:
// after a sequence it may flip the course back to the previous leg (from-to
// goes TO -> FROM, to-id empty, distance ~0) and its cross-track then grows
// without bound (live 2026-12-16 0.6.28: course 338.1 -> 248.8, xtk -0.3 ->
// -12.4 NM while the route was still valid).  The homing law must only trust
// the CDI cross-track while the CDI still belongs to the leg being flown.
inline bool CdiMatchesRouteLeg(bool cdiValid, int fromTo, double cdiCourseMagDeg,
                              double refCourseMagDeg, double tolDeg) {
    if (!cdiValid || fromTo != 1) return false;
    double d = cdiCourseMagDeg - refCourseMagDeg;
    while (d > 180.0) d -= 360.0;
    while (d < -180.0) d += 360.0;
    return std::fabs(d) <= tolDeg;
}

// "Leg passed" for the plugin's own waypoint determination: the along-track
// projection of the aircraft on the leg line has reached the end fix (within
// 0.12 NM).  Legs of 0.5 NM or less are never "passed" this way - their
// projection is meaningless.  Shared by UpdateTrack's pass test and by
// InitTrack, which must not initialise onto a fix the FMS still reports but
// the aircraft has already flown (offset: the FMS does not sequence).
inline bool TrackLegPassed(double legLenNm, double alongNm) {
    return legLenNm > 0.5 && legLenNm - alongNm < 0.12;
}

// Cross-track for the straight leg law, positive = aircraft right of course.
// cdiXtkNm is positive when the aircraft is LEFT of course (A330 sign), the
// route value already uses the right-of-course convention.  The route's own
// cross-track is used whenever the route is being held or the CDI no longer
// describes the leg being flown.
inline double StraightLegXtkRightNm(bool routeHoldActive, bool cdiOnLeg,
                                    double cdiXtkNm, double routeXtkNm) {
    return (!routeHoldActive && cdiOnLeg) ? -cdiXtkNm : routeXtkNm;
}

// Ordinary SHALLOW fly-by roll-out: fade the planned arc bank out while fading
// the already-active outbound CDI homing law in.  At weight zero this is exactly
// the next straight-leg command.  Corners of 45 deg or more retain the previous
// pure feed-forward law, so previously flown 90 deg turns are completely
// unchanged.  Invalid/missing angle or CDI also selects that safe fallback:
// route XTK can still refer to the inbound leg.
inline double FlybyRolloutBankDeg(double feedForwardWeight, double turnBankDeg,
                                  double totalTurnDeg, double homingBankDeg,
                                  bool cdiValid, double maxBankDeg) {
    const double w = lvnv::clampd(feedForwardWeight, 0.0, 1.0);
    if (!(std::abs(totalTurnDeg) < 45.0) || !cdiValid ||
        !std::isfinite(homingBankDeg)) {
        return lvnv::clampd(w * turnBankDeg, -maxBankDeg, maxBankDeg);
    }
    return lvnv::clampd(w * turnBankDeg + (1.0 - w) * homingBankDeg,
                        -maxBankDeg, maxBankDeg);
}

} // namespace a333
