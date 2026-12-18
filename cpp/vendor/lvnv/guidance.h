// ===================================================================
// LNAV / VNAV 范围速查（本头文件两边的声明都在）
// -------------------------------------------------------------------
// LNAV（横向，冻结）：flyByBankDeg 起，到 FdTurnArcBankDeg /
//     FdTurnLeadInBankDeg / FdTurnLeadInterceptDeg 等 FD 转弯律
//     （L29-L380 附近），以及 LnavResult（L645 起）。
// VNAV（纵向，可改）：VnavProfileAngleForGs（L386）与 VnavResult（L719 起）。
// 共享：class Guidance 的 reset()；computeLnav / computeVnav 是两个入口。
// -------------------------------------------------------------------
// 致AI的一个警告：如果用户给你的指令是搞VNAV，请不要动上面 LNAV 的声明与 inline 律。
// If the user's instruction is about VNAV, do not modify the LNAV declarations.
// ===================================================================

#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "config.h"
#include "geo.h"
#include "route_model.h"

namespace lvnv {

// Bank used to predict a fly-by turn radius.  Scheduled from lnavTurnBankDeg
// at/below lnavTurnBankLowKts to lnavTurnBankHighDeg (22 by default, the
// ToLiss steady bank) at/above lnavTurnBankHighKts.  An operator who finds the
// AFDS holds less bank at high speed can lower the high-speed value again.
// 22 deg, not 25: the arc bank must leave margin below lnavBankMaxDeg, or
// the bank lag of the roll-in can never be recovered and the aircraft flies
// 0.1-0.2 NM outside the planned circle (closed-loop simulation, 2026-12-02).
constexpr double kFlyByBankHighDeg = 22.0;

inline double flyByBankDeg(const Config& cfg, double gsKts) {
    const double lo = std::min(cfg.lnavTurnBankLowKts, cfg.lnavTurnBankHighKts);
    const double hi = std::max(cfg.lnavTurnBankLowKts, cfg.lnavTurnBankHighKts);
    if (hi - lo < 1.0) return cfg.lnavTurnBankHighDeg;
    const double t = clampd((gsKts - lo) / (hi - lo), 0.0, 1.0);
    return cfg.lnavTurnBankDeg +
           (cfg.lnavTurnBankHighDeg - cfg.lnavTurnBankDeg) * t;
}

// Extra bank needed to pull the aircraft back onto a planned fly-by circle.
// Kept deliberately small and damped: guidance.cpp already feeds the same
// radial error into the target course via radialCorrDeg, so this term must not
// double-correct it.  1.2.49 used gain 8 / cap 8 with no damping and drove the
// command to the 25 deg bank limit, pushing the aircraft through the circle.
// The rate term backs the correction off as the error closes, and the result
// is bounded so the total bank can never reverse the planned turn.
inline double ArcRadialBankCorrectionDeg(double radialErrNm,
                                         double radialRateNmPerSec,
                                         double turnBankDeg,
                                         double gainDegPerNm,
                                         double dampDegPerNmPerSec,
                                         double maxDeg) {
    if (gainDegPerNm <= 0.0 || maxDeg <= 0.0 ||
        !std::isfinite(radialErrNm) || std::abs(radialErrNm) <= 0.1) {
        return 0.0;
    }
    const double rate = std::isfinite(radialRateNmPerSec)
                            ? radialRateNmPerSec : 0.0;
    const double raw = gainDegPerNm * radialErrNm +
                       dampDegPerNmPerSec * rate;
    const double capped = std::clamp(raw, -maxDeg, maxDeg);
    const double limit = std::max(0.0, std::abs(turnBankDeg) - 0.5);
    const double sign = turnBankDeg >= 0.0 ? 1.0 : -1.0;
    return sign * std::clamp(capped, -limit, limit);
}

// RF-style guidance for an ordinary fly-by arc (experimental).
// The RF ARC branch steers the tangent at the aircraft's CURRENT radial plus a
// look-ahead correction that turns it back onto the circle:
//   desired = radialNow + dir*(90 + clamp(atan2(radialErr, L), +/-30))
// The legacy fly-by law instead used a fixed time-table (inbound course +
// already-swept angle), which is open loop once the aircraft is off the circle.
// lookaheadNm <= 0 keeps that legacy law (see guidance.cpp).
//
// KEPT EXACTLY AS TESTED: the user confirmed the resulting arc is smooth and
// well-tracked.  The one defect (a sudden full-bank roll to the right on a left
// arc) is a bank-controller transient, not a guidance-geometry problem, and is
// fixed in ComputeBankTarget()/BankLegHold instead of by weakening this law.
inline double FlybyArcDesiredTrueDeg(double radialNowDeg, double radialErrNm,
                                     double sign, double lookaheadNm,
                                     double nextCourseDeg) {
    const double la = std::max(0.1, lookaheadNm);
    const double corr = std::clamp(
        rad2deg(std::atan2(radialErrNm, la)), -30.0, 30.0);
    const double wanted = normalize360(radialNowDeg + sign * (90.0 + corr));
    // The RF tangent law has no inherent roll-out: once the aircraft drifts
    // off the synthetic fly-by circle the radial keeps advancing and the
    // target course can sail PAST the outbound course.  Live 2026-11-29: a
    // 90 deg left turn (159 -> 68.8) commanded 50.9 deg, over-turning by 18
    // deg; the leg change then applied a full opposite-bank intercept and the
    // aircraft oscillated (ANP 7.99 NM).  Clamp the target to the outbound
    // course while keeping the RF correction law itself unchanged.
    if (std::isfinite(nextCourseDeg) &&
        sign * normalize180(nextCourseDeg - wanted) < 0.0) {
        return normalize360(nextCourseDeg);
    }
    return wanted;
}
// Four-argument form (unit tests / callers without roll-out information):
// NaN disables the clamp.
inline double FlybyArcDesiredTrueDeg(double radialNowDeg, double radialErrNm,
                                     double sign, double lookaheadNm) {
    return FlybyArcDesiredTrueDeg(radialNowDeg, radialErrNm, sign, lookaheadNm,
                                  std::numeric_limits<double>::quiet_NaN());
}

// --- FD-led path turn (lnav_turn_mode=1, ToLiss style) ---------------------
// How the FF757 autopilot follows the FD bar (flight log 2026-12-02, ZSHC
// HC306 -> HC606 and the early HC604 turn): roll rate is roughly proportional
// to the gap between FD bar and bank, about 0.2 deg/s per degree of gap,
// capped near 3 deg/s, with ~1.5 s of transport delay.  ToLiss rolls at
// ~3 deg/s with the FD bar only 5-7 deg ahead; the FF757 needs a 12-15 deg
// gap for the same rate, which is what "the roll does not follow the FD bar"
// looked like.  So the plugin never lets the FD bar run more than
// lnavTurnFdMaxLeadDeg ahead of the wings, and starts the roll early enough
// (lnavTurnFdRollInLeadSec) that the bank is established at the tangent point.
constexpr double kFdTurnApRollGain = 0.2;   // deg/s of roll per deg of FD lead

// How far before a leg's start fix the guidance refuses to fly that leg.  The
// CDU reader decides the active leg from a LEGS list that renumbers itself as
// fixes drop off; one bad frame handed the outbound course of a 75 deg corner
// to an aircraft that was still seven miles before it (live ZSPD 16R
// 2026-12-03 19:5x).  Geometry is checked separately in computeLnav so a bad
// index can no longer start a turn early - see the guard there.
constexpr double kLegStartAheadNm = 0.5;
constexpr double kFdTurnFullBankDeltaDeg = 25.0;  // turn size that earns full bank
constexpr double kFdTurnMinBankScale = 0.15;      // floor for near-straight corners
// Corners at or below this size cap the FD roll-in lead at the tangent
// distance.  A 30 deg corner at 250 kt has a 0.6 NM tangent but needs ~17 s to
// roll to 22 deg; the uncapped lead opened the turn zone 2.0 NM before the fix
// and the aircraft was already 14 deg into the turn at the tangent (live
// PD302 2026-12-10).  Larger corners keep the full lead: their tangent is
// longer than the roll-in, so the bank can be established without cutting in.
constexpr double kShallowTurnMaxDeltaDeg = 45.0;

// Corner hold across an FMS sequence (see TurnHoldStillNeeded below).  The
// wings are treated as "on the outbound course" within 2 deg, which is the
// same tolerance the roll-out window aims for; the distance guard is just
// above the largest planned fly-by radius (~2 NM at 25 deg of bank), so the
// hold can never run past the corner it belongs to.
// Bank scale for shallow corners.  The planned fly-by radius comes from the
// bank limit, so a corner of a few degrees still asked for the full 22 deg:
// at 460 kt the 12 s lead window is then several times the corner's own arc,
// the wings reach ~15 deg of bank and the aircraft swings 6-7 deg past the
// outbound course before the FD can roll out and pull it back (live 2026-12-03
// 06:4x, AND: a 3.4 deg corner banked +19, track 59.3 -> 66.1, then -5 to
// recover).  A transport rolls into a 3 deg course change with a couple of
// degrees of bank, so scale the arc bank by the turn size: full bank from
// kFdTurnFullBankDeltaDeg up, proportional below, never under the floor.
inline double FdTurnArcBankScale(double absDeltaDeg) {
    if (!std::isfinite(absDeltaDeg)) return 1.0;
    return std::clamp(absDeltaDeg / kFdTurnFullBankDeltaDeg,
                      kFdTurnMinBankScale, 1.0);
}

constexpr double kTurnHoldReleaseDeg = 2.0;
constexpr double kTurnHoldMaxDistNm = 3.0;
// The guard is the larger of that floor and this many turn radii: at 400 kt
// and 22 deg of bank the planned circle is already 5.8 NM across, so a fixed
// few miles would cut the hold short on a wide, high-speed corner.
constexpr double kTurnHoldMaxRadiusFactor = 2.5;

// Turn rate of the planned arc (deg/s) from groundspeed and radius.
inline double ArcTurnRateDegPerSec(double gsKts, double radiusNm) {
    return rad2deg((gsKts * kMpsPerKt) /
                   (std::max(radiusNm, 0.05) * kMetersPerNm));
}

// Roll rate the autopilot can actually sustain under the lead limit:
// gain x limit, never more than the FD slew rate.  0 (no limit) = slew rate.
inline double FdTurnEffectiveRollRateDegPerSec(double slewDegPerSec,
                                               double maxLeadDeg) {
    if (maxLeadDeg <= 0.0) return std::max(slewDegPerSec, 0.5);
    return std::max(std::min(slewDegPerSec, kFdTurnApRollGain * maxLeadDeg), 0.5);
}

// The FD bar may lead the wings by at most maxLeadDeg in either direction.
inline double FdTurnLeadLimitDeg(double targetDeg, double rollDeg,
                                 double maxLeadDeg) {
    if (!(maxLeadDeg > 0.0) || !std::isfinite(rollDeg)) return targetDeg;
    return std::clamp(targetDeg, rollDeg - maxLeadDeg, rollDeg + maxLeadDeg);
}

// Degrees of arc over which the curvature feed-forward fades IN.  With the
// FD rate limit at 3 deg/s a 22 deg bank needs ~7 s anyway, so this only
// guards the very first degrees of the arc; it never exceeds half the turn.
inline double FdTurnRollInDeg(double omegaDegPerSec, double rollInSec,
                              double totalDeg) {
    const double half = std::max(totalDeg * 0.5, 1.0);
    return std::clamp(std::max(omegaDegPerSec * rollInSec, 1.0), 1.0, half);
}

// Degrees of arc before the tangent point at which the feed-forward starts
// fading in (turn rate x lead seconds).  The aircraft needs the bank already
// established when it reaches the circle: starting from zero AT the tangent
// point leaves it ~0.15 NM outside the arc while it rolls (closed-loop
// simulation, 2026-12-02).  The ToLiss FD bar likewise moves 2-3 deg of
// heading before the tangent point.  With the FF757's slow roll (0.2 deg/s per
// degree of lead, 8 deg lead) the roll-in to 22 deg takes ~14 s, hence the
// 12 s default: bank at the tangent point ~12 deg instead of ~1 deg.
inline double FdTurnRollInLeadDeg(double omegaDegPerSec, double leadSec) {
    return std::max(0.0, omegaDegPerSec) * std::max(0.0, leadSec);
}

// Base roll-in lead (seconds): enough to roll from level to the arc bank at
// the roll rate the FD lead limit sustains, plus the AP lag, but never less
// than the tuned base.  Live 12-05 21:5x: 12 s < 22/1.6 = 13.75 s left the
// wings at -2.8 deg at the tangent point of an 89.8 deg turn; the early-arc
// outside error then pinned the mid-arc bank command at the limit for the
// whole turn and the ND trend line stood off the magenta arc.
inline double FdTurnRollInLeadSec(double baseSec, double arcBankDeg,
                                  double rollRateDegPerSec, double lagSec) {
    if (!std::isfinite(arcBankDeg)) return std::max(0.0, baseSec);
    return std::max(std::max(0.0, baseSec),
                    std::abs(arcBankDeg) / std::max(rollRateDegPerSec, 0.5) +
                        std::max(0.0, lagSec));
}

// Knee (degrees of turn still to be flown) at which the feed-forward starts to
// fade out.
//
// The roll-out must be driven by the turn still to be made, not by the clock
// or by the arc position.  1.2.70-1.2.78 sized it from the planned turn rate
// and the FD slew rate plus a 5 s tail, which assumed the wings unload as fast
// as the bar.  On the FF757 they unload at ~1.0-1.2 deg/s, so the fade opened
// with ~25 deg of turn still to fly and the aircraft reached the arc end 9 deg
// short of the outbound course (live 2026-12-06 09:0x, NINAS 159.0 -> 68.7:
// roll-out flagged at arc 62.3/90.3 with track 93.5, wings level at arc 83.9
// with track 77.9, then the straight-leg law finished the turn).  Driving the
// weight with the remaining turn instead holds the full arc bank while the
// aircraft is behind and unloads proportionally as the outbound course comes
// in - same shape for any autopilot roll rate.  Never more than half the turn,
// so a shallow corner still carries its full bank at the start.
inline double FdTurnRollOutErrDeg(double configuredDeg, double totalDeg) {
    return std::clamp(configuredDeg, 1.0, std::max(totalDeg * 0.5, 1.0));
}

// Weight on the feed-forward in roll-out: 1 while the remaining turn exceeds
// kneeDeg, then proportional to it (0 on the outbound course).
inline double FdTurnRollOutWeightByTurn(double remainingTurnDeg, double kneeDeg) {
    if (!std::isfinite(remainingTurnDeg)) return 1.0;
    return std::clamp(std::abs(remainingTurnDeg) / std::max(kneeDeg, 0.5),
                      0.0, 1.0);
}

// --- Holding the flying corner across an FMS sequence ----------------------
// The FMS sequences to the next leg at its own turn-anticipation point, which
// on a fly-by corner lies ON the arc: the aircraft's along-track has passed
// the fix while 15-20 deg of turn are still to be flown.  legStillAhead()
// then releases the corner latch, turnFeedForwardWeight steps to 0 and the
// straight-leg law takes over with a bank command proportional to the
// remaining track error.  That command only asymptotes to zero, it never runs
// out to level at the outbound course, so the wings stay banked after the
// course and the track crosses it (live 2026-12-02 21:5x, SUPAR->OKTUG at
// 461 kt: sequence at arc 42 of 58.8 deg, command -25 -> -13.6 deg, track
// crossed the course by 1.2 deg / 0.19 NM and then had to be pulled back).
// While the hold applies the corner keeps its own geometry, so its feed-
// forward weight keeps fading on schedule and the wings arrive level.
//
// Release when the wings are within releaseDeg of the outbound course (or
// already past it), and in any case once the corner fix is further than
// maxDistNm away - a wide arc never needs the hold beyond that, and a stuck
// latch would otherwise freeze the route.
inline bool TurnHoldStillNeeded(double outboundMagDeg, double trackMagDeg,
                                double distToCornerNm, double releaseDeg,
                                double maxDistNm, bool arcComplete = false) {
    if (arcComplete) return false;  // the corner has been flown; never hold it twice
    if (!(maxDistNm > 0.0)) return false;
    if (!std::isfinite(outboundMagDeg) || !std::isfinite(trackMagDeg) ||
        !std::isfinite(distToCornerNm)) {
        return false;
    }
    if (!(distToCornerNm <= maxDistNm)) return false;
    return std::abs(normalize180(outboundMagDeg - trackMagDeg)) > releaseDeg;
}

// Feed-forward weight on the arc: ramps 0 -> 1 over the roll-in window (which
// begins at arcDeg = -leadDeg, before the tangent point), then min() with the
// roll-out weight (see FdTurnRollOutWeightByTurn; 1 = no fade).  Continuous
// everywhere, so the FD target never steps (the legacy law jumped to the full
// arc bank the moment the turn zone was entered).  arcDeg is negative before
// the tangent point.
inline double FdTurnFeedForwardWeight(double arcDeg, double rollInDeg,
                                      double leadDeg, double rollOutWeight) {
    const double wIn = std::clamp((arcDeg + leadDeg) / std::max(rollInDeg, 0.5),
                                  0.0, 1.0);
    return std::min(wIn, std::clamp(rollOutWeight, 0.0, 1.0));
}

// Mid-arc bank command: faded curvature feed-forward plus track error against
// the arc tangent (which already carries the radial look-ahead correction).
inline double FdTurnArcBankDeg(double weight, double arcBankDeg,
                               double desiredCourseDeg, double trackDeg,
                               double kTrack, double maxBankDeg) {
    const double trackErr = normalize180(desiredCourseDeg - trackDeg);
    return std::clamp(weight * arcBankDeg + kTrack * trackErr,
                      -maxBankDeg, maxBankDeg);
}

// Small-radius, large-angle corners cannot use the full lead bank: the FF757
// needs ~17 s to roll to 22 deg, and on a 1.5 NM / 90 deg corner that is
// almost the whole tangent.  It then enters the arc already ~24 deg into the
// turn and the mid-arc kTrack flattens the bank to compensate (live NJ112
// 2026-12-11, arc 0: track 267.7 vs base 244.0; bankCmd 22 -> 6.5 through the
// arc).  Cap the LEAD bank for tight corners; the mid-arc law still uses the
// full planned bank.  Wide/high-speed corners and shallow corners are
// unchanged, and the RF branch never calls this.
inline double FdTurnTightLeadBankDeg(double turnBankDeg, double radiusNm,
                                     double totalDeg, double tightRadiusNm,
                                     double tightBankDeg) {
    if (!(tightRadiusNm > 0.0) || !(tightBankDeg > 0.0)) return turnBankDeg;
    if (!(totalDeg >= 75.0) || !(radiusNm > 0.0) || radiusNm >= tightRadiusNm) {
        return turnBankDeg;
    }
    const double cap = std::min(std::abs(turnBankDeg), tightBankDeg);
    return turnBankDeg < 0.0 ? -cap : cap;
}

// Segmented mid-arc track-error gain.  The roll-in lead necessarily turns the
// aircraft before the tangent; on a 90 deg corner the track is already 13-19
// deg past the tangent when the arc starts (live NJ112 2026-12-10), and the
// full gain commanded a negative bank (left "correction") followed by another
// right roll - the S-turn.  Use the low entry gain for the first ~22 % of the
// arc, then blend smoothly to the configured main gain by ~44 %.  The bank
// law itself is unchanged; only its kTrack argument is scheduled.
inline double FdTurnBankKTrackAt(double entryK, double mainK,
                                 double arcDeg, double totalDeg) {
    if (!(totalDeg > 1.0) || !std::isfinite(arcDeg)) return mainK;
    const double frac = clampd(arcDeg / totalDeg, 0.0, 1.0);
    const double t = clampd((frac - 0.22) / 0.22, 0.0, 1.0);
    const double s = t * t * (3.0 - 2.0 * t);
    return entryK + (mainK - entryK) * s;
}

// Lead-window bank (before the tangent point, reference = inbound course):
// pure feed-forward schedule.  Track error against the inbound course must
// NOT enter here: pre-rolling necessarily deviates from inbound, and the old
// k_track term either pinned the command at the limit while the weight was
// still small (track short of inbound) or unloaded it at the tangent point
// (track overshoot; live 12-05 NINAS: bankCmd -9.6, wings -9.7 instead of
// -22, the arc bulged outside and the mid-arc loop pinned at the limit for
// the whole turn).  Hold any same-sign bank already established so the
// window can only grow bank, never unload it; opposite-sign or level wings
// follow the schedule alone (the reversal lead extension in guidance.cpp
// gives an opposite-sign entry the time to unwind).
inline double FdTurnLeadInBankDeg(double weight, double arcBankDeg,
                                  double rollDeg) {
    if (!std::isfinite(arcBankDeg) || arcBankDeg == 0.0) return 0.0;
    double holdFrac = 0.0;
    if (std::isfinite(rollDeg) && rollDeg * arcBankDeg > 0.0) {
        holdFrac = std::clamp(std::abs(rollDeg) / std::abs(arcBankDeg), 0.0, 1.0);
    }
    return arcBankDeg * std::max(weight, holdFrac);
}

// Same-sign intercept completion inside the lead window.  The pure schedule
// ignores track error, so an entry still intercepting the inbound line (live
// 12-06 NINAS: track 179.5 vs inbound 159 at zone open, xtk -0.16) stalls:
// bank follows the weight only, the aircraft crosses the inbound line AFTER
// the tangent point and enters the arc outside with ~8 deg of outward drift
// the mid-arc loop cannot recover at the bank limit.  Only the error component
// demanding MORE turn bank is added; the opposite-sign component (pre-roll
// deviation) stays excluded so the 12-05 tangent-point unload cannot return.
// Capped well below the bank limit: the lead limit already saturates the roll
// rate, and a large extra would over-pre-roll past the arc bank and cut inside
// at the tangent point.
constexpr double kFdTurnLeadInterceptMaxDeg = 6.0;

inline double FdTurnLeadInterceptDeg(double trackErrDeg, double arcBankDeg,
                                     double kTrack, double maxExtraDeg) {
    if (!(kTrack > 0.0) || !(maxExtraDeg > 0.0) ||
        !std::isfinite(trackErrDeg) || arcBankDeg == 0.0) {
        return 0.0;
    }
    if (trackErrDeg * arcBankDeg <= 0.0) return 0.0;
    const double sign = arcBankDeg > 0.0 ? 1.0 : -1.0;
    return sign * std::min(kTrack * std::abs(trackErrDeg), maxExtraDeg);
}

// Lead-window bank composition: schedule/hold plus the same-sign intercept
// term, bounded by the bank limit.  Kept pure so the lead law stays unit
// testable (and revertible) as one function.
inline double FdTurnLeadBankDeg(double weight, double arcBankDeg,
                                double rollDeg, double trackErrDeg,
                                double kTrack, double maxBankDeg,
                                double maxExtraDeg) {
    const double base = FdTurnLeadInBankDeg(weight, arcBankDeg, rollDeg);
    const double extra =
        FdTurnLeadInterceptDeg(trackErrDeg, arcBankDeg, kTrack, maxExtraDeg);
    return clampd(base + extra, -maxBankDeg, maxBankDeg);
}

// Extra lead seconds so an entry still intercepting the inbound line can
// converge before the tangent point: error / planned turn rate, capped.
// Same-sign only (an entry already deviating into the turn needs no extra).
inline double FdTurnInterceptLeadSec(double entryErrDeg, double turnSign,
                                     double omegaDegPerSec, double capSec) {
    if (!(omegaDegPerSec > 0.0) || !(capSec > 0.0) ||
        !std::isfinite(entryErrDeg)) {
        return 0.0;
    }
    if (entryErrDeg * turnSign <= 0.0) return 0.0;
    return std::min(std::abs(entryErrDeg) / omegaDegPerSec, capSec);
}

// Gentle course-line convergence from the FF757 / X-Plane GPS CDI on straight
// legs.  With lnav_xtk_control_enable=0 the route xtk no longer steers, so a
// lateral offset would persist.  The CDI deviation is a better source than our
// reconstructed route xtk: it is what the FMS actually displays, its dot sign
// is calibrated (cdiSign_), and it saturates.  Two laws, selected by degPerNm:
//   degPerNm > 0 : angle = degPerNm * correction   (fixed e-fold distance
//                  57.3/degPerNm NM, independent of the distance to the fix);
//   degPerNm = 0 : the legacy cdiFallback law atan2(gain*correction, distance),
//                  which aims the aircraft at the fix and so only reaches the
//                  line there.  Live 2026-11-29 12:4x: 0.2-0.5 NM offset,
//                  0.1-0.4 deg correction for 30+ NM, the offset never
//                  decayed - reported by the user as "cannot correct".
// The result is proportional to the deviation and acts on the ground track,
// so a steady crosswind is rejected and the offset decays exponentially
// without crossing to the other side.  Only valid when the FMS course agrees
// with our leg (otherwise the FMS is on another leg after a sequencing jump)
// and the caller has excluded arcs / turn zones.
// Idle-path slope for the VNAV descent profile, in degrees.
//
// A real FMS does not fly a fixed 3.0 deg: its idle path steepens with speed
// (same idle thrust, more knots -> more fpm) and shallows when slow, and it is
// rebuilt from the performance model on every leg.  The plugin has no
// performance model, so it moves the slope with groundspeed instead: 3.0 deg
// at 300 kt, 0.1 deg per 25 kt, clamped to 2.8-3.2.  The caller low-passes the
// result so a speed change cannot step the whole path up or down in one frame.
inline double VnavProfileAngleForGs(double gsKts, double baseDeg) {
    if (!std::isfinite(gsKts) || !std::isfinite(baseDeg)) return baseDeg;
    return clampd(baseDeg + (gsKts - 300.0) * 0.004, 2.8, 3.2);
}

// Flight path angle (deg, negative = descending) that a vertical-speed command
// implies at this groundspeed.  asin, not the flat VS-per-degree factor: the
// linear conversion (1.767 fpm per knot per degree) is the small-angle limit
// and under-asks by ~2 % on a 3 deg path.  The takeover law adds the measured
// angle of attack to this, so theta = gamma + alpha is pure kinematics.
inline double VsCommandToGammaDeg(double vsFpm, double gsKts) {
    if (!std::isfinite(vsFpm) || !std::isfinite(gsKts)) return 0.0;
    const double vFps = std::max(gsKts, 60.0) * 1.68781;  // kt -> ft/s
    const double s = clampd(vsFpm / 60.0 / vFps, -0.99, 0.99);
    return std::asin(s) * 57.29577951308232;
}

inline double GpsCdiConvergeDeg(double correctionNm, double distanceNm,
                                double gain, double maxDeg,
                                double courseDiffDeg, bool enabled,
                                double degPerNm = 0.0,
                                double minNm = 0.05) {
    if (!enabled || !std::isfinite(correctionNm) ||
        std::abs(correctionNm) <= minNm || !std::isfinite(courseDiffDeg) ||
        std::abs(courseDiffDeg) > 10.0) {
        return 0.0;
    }
    double raw;
    if (degPerNm > 0.0) {
        raw = degPerNm * correctionNm;
    } else {
        const double dist = std::max(0.2, distanceNm);
        raw = rad2deg(std::atan2(gain * correctionNm, dist));
    }
    return std::clamp(raw, -maxDeg, maxDeg);
}

// Master gate for cross-track in the control chain (see
// lnav_xtk_control_enable).  Disabled by default: xtk caused the repeated
// opposite-bank twitches and S-turns; the RF arc radial correction and the
// leg course are sufficient to steer.  Reporting/monitoring still uses xtk.
// Cross-track that actually reaches the bank law.  With `lnav_xtk_control_enable=0`
// the FMS CDI convergence is the only lateral reference; when that reference is
// unusable (pegged, or measuring another leg after a route reload) the plugin
// would fly parallel to its own leg and never come back.  Live 12-04 17:4x:
// 3.5 NM right of course, `corr=+0.00`, `bankCmd=0.0`, wings level to the fix,
// `fmsDot` running off scale.
//
// The net engages at 1 NM (about 20x the normal straight-leg error, so it is
// never a CDI artefact) and stays engaged until the aircraft is back on the
// leg.  Releasing at the engage threshold cannot work: the closed-loop run
// (tools/xtk_net_sim.cpp) showed the desired course stepping 12-30 deg every
// time |xtk| crossed 1.0, which the wings answered with a 25 deg reversal every
// 35 s - and the capture parked at 0.9 NM instead of finishing.
constexpr double kXtkNetEngageNm = 1.0;
constexpr double kXtkNetReleaseNm = 0.10;

// Latch state for the net; call once per frame with the leg cross-track.
inline bool UpdateXtkNet(bool held, double xtkNm) {
    if (!std::isfinite(xtkNm)) return false;
    return held ? std::abs(xtkNm) > kXtkNetReleaseNm
                : std::abs(xtkNm) > kXtkNetEngageNm;
}

inline double ControlXtkNm(double xtkNm, bool enabled, bool safetyNetHeld) {
    if (enabled || safetyNetHeld) return xtkNm;
    return 0.0;
}

// The direct-bank deadband exists to ignore sub-degree track jitter.  With
// lnav_xtk_control_enable=0 the cross-track term is identically zero, so the
// old test "track error < deadband => level the wings" also killed the standing
// CDI convergence bias: at 0.1 NM the bias is 1 deg, the wings were levelled as
// soon as the track came within 0.5 deg of the biased target, and the offset
// parked there (live 2026-12-03: 0.11-0.16 NM that never closed).  The deadband
// is therefore only applied while no convergence bias is being asked for.
constexpr double kBankDeadbandBiasDeg = 0.2;   // 0.02 NM at the 10 deg/NM law

inline bool BankDeadbandApplies(double trackErrDeg, double convergeBiasDeg,
                                double deadbandDeg) {
    if (!std::isfinite(trackErrDeg) || !std::isfinite(convergeBiasDeg)) {
        return false;
    }
    if (std::abs(convergeBiasDeg) >= kBankDeadbandBiasDeg) return false;
    return std::abs(trackErrDeg) < deadbandDeg;
}

// Suppress cross-track in the bank command briefly after leaving a fly-by arc.
// On the leg change xtk is re-measured against the outbound leg while the
// aircraft still has 10-20 deg of roll-out left; even -0.5 NM then produces a
// right-bank command in the middle of a left turn.  The bank leg hold is too
// short (0.2 s) to cover the whole transient, and a longer freeze feels laggy.
// Track-error control is untouched, so the aircraft keeps turning smoothly.
struct PostArcXtkSuppress {
    double remainSec = 0.0;

    void update(bool onArc, double dt, double windowSec) {
        if (onArc) remainSec = std::max(0.0, windowSec);
        else remainSec = std::max(0.0, remainSec - std::max(dt, 0.0));
    }
    double xtk(double xtkNm, bool onArc) const {
        return (!onArc && remainSec > 0.0) ? 0.0 : xtkNm;
    }
};

// Synthetic inbound course for a single-point first leg.  The FF757 LEGS
// page starts at the active waypoint, so the first real fix of a mid-route
// scan has no start fix and its inbound line is rebuilt from the FMS CDI
// course on every frame.  The FMS sequences to the next leg at ITS turn
// initiation point - the moment the plugin's own fly-by arc at that fix
// starts - and the CDI course steps to the next leg.  Followed blindly, the
// synthetic inbound rotates with it, the corner vanishes from the geometry
// and guidance homes the new line from 60 deg of track error at full bank
// (live ZSHC SUPA8D HC604, 2026-11-29: ANP 2.94 NM, bankCmd -25).
//
// A course step larger than kStableDeg is adopted only after it has
// persisted ~2 s, and never once the turn zone has frozen the leg, so the
// FMS sequencing step cannot rotate the inbound under an arc that has
// already begun.  Slow or small course changes are followed directly.  The
// state is re-initialised whenever the guidance leg changes.
struct SyntheticInboundCourse {
    static constexpr int kAdoptFrames = 40;    // ~2 s at the 20 Hz flight loop
    static constexpr double kStableDeg = 3.0;

    int leg = -1;
    double courseTrue = 0.0;
    double candTrue = 0.0;
    int candFrames = 0;
    bool frozen = false;

    void reset() { *this = SyntheticInboundCourse(); }

    void freeze() { frozen = true; }

    double update(int guideLeg, double cdiCourseTrue) {
        if (guideLeg != leg) {
            leg = guideLeg;
            courseTrue = cdiCourseTrue;
            candTrue = cdiCourseTrue;
            candFrames = 0;
            frozen = false;
            return courseTrue;
        }
        if (frozen) return courseTrue;
        if (std::abs(normalize180(cdiCourseTrue - courseTrue)) <= kStableDeg) {
            courseTrue = cdiCourseTrue;
            candFrames = 0;
        } else if (std::abs(normalize180(cdiCourseTrue - candTrue)) <= kStableDeg) {
            if (++candFrames >= kAdoptFrames) {
                courseTrue = cdiCourseTrue;
                candFrames = 0;
            }
        } else {
            candTrue = cdiCourseTrue;
            candFrames = 0;
        }
        return courseTrue;
    }
};

// Hold the previous direct-bank target briefly when the guidance leg changes.
// On a leg change cross-track is re-measured against the NEW leg, so a large
// xtk can briefly out-vote the track error and produce a bank command of the
// opposite sign: the aircraft rolls the wrong way for a second and then
// resumes the turn (live 2026-11-29: bankCmd -17.0 -> +15.6 at a leg change,
// actual roll +3.3, next frame -25.0).  Freezing the target across that
// transient removes the twitch without changing steady-state guidance.
// Bank command to use when ComputeBankTarget() drops the arc feed-forward on
// its direction-consistency checks but the aircraft is STILL on a planned
// fly-by arc.  Falling through to the normal cross-track controller is wrong
// there: xtk is measured against a straight leg, so on an arc it can command
// full bank of the opposite sign (live 2026-11-29: -15.4 -> +25.0 on a left
// arc, the aircraft rolled right mid-turn).  Keep the planned turn direction,
// allow only the same +/-4 deg track trim the feed-forward branch allows, and
// never let that trim reverse the turn.
inline double ArcFeedForwardFallbackDeg(double turnBankDeg, double trackErrDeg,
                                        double kTrack, double maxBankDeg,
                                        double trimMaxDeg = 4.0) {
    const double corr = std::clamp(0.3 * kTrack * trackErrDeg,
                                   -trimMaxDeg, trimMaxDeg);
    const double cmd = turnBankDeg + corr;
    if (cmd * turnBankDeg < 0.0) return turnBankDeg;
    return std::clamp(cmd, -maxBankDeg, maxBankDeg);
}

struct BankLegHold {
    int lastLeg = -1;
    double lastBase = 0.0;
    bool haveBase = false;
    double holdSec = 0.0;
    double lastBank = 0.0;
    bool haveBank = false;
    bool lastFeedForward = true;
    bool haveFeedForward = false;

    double apply(double target, double dt, int activeLeg, double baseDeg,
                 double holdSeconds, bool feedForward = true) {
        const bool baseChanged =
            !haveBase || (std::isfinite(baseDeg) && std::isfinite(lastBase) &&
                          std::abs(normalize180(baseDeg - lastBase)) > 2.0);
        // ComputeBankTarget() can drop the arc feed-forward mid-leg when the
        // target-course trend disagrees with the planned bank direction.
        // That path also re-measures xtk and can flip the command sign, with
        // no leg or base change to trigger the hold (live 2026-11-29: ff 1->0,
        // bankCmd -15.4 -> +25.0 on an unchanged left arc).
        const bool ffLost = haveFeedForward && lastFeedForward && !feedForward;
        lastFeedForward = feedForward;
        haveFeedForward = true;
        const bool changed = activeLeg != lastLeg || baseChanged || ffLost;
        if (changed) {
            if (haveBank) holdSec = std::max(0.0, holdSeconds);
            lastLeg = activeLeg;
            lastBase = baseDeg;
            haveBase = std::isfinite(baseDeg);
        }
        if (!haveBank) {
            haveBank = true;
            lastBank = target;
            return target;
        }
        if (holdSec > 0.0) {
            holdSec = std::max(0.0, holdSec - std::max(dt, 0.0));
            if (holdSec > 0.0) return lastBank;
        }
        lastBank = target;
        return target;
    }
};

struct AircraftState {
    bool valid = false;
    bool onGround = true;
    bool apEngaged = false;
    bool lnavOverride = false;
    bool lnavModeDetected = false;
    bool vnavMode = false;
    bool vnavSpeedMode = false;  // VNAV SPD: pitch is used to hold speed

    double lat = 0.0;
    double lon = 0.0;
    double trackTrueDeg = 0.0;
    double magVarDeg = 0.0;
    double gsKts = 0.0;
    double altFt = 0.0;
    double vsFpm = 0.0;
    double vsAccelFpmPerSec = 0.0;
    double iasKts = 0.0;
    double selectedAltFt = 0.0;  // MCP altitude (0 when unavailable)
    double fdRollDeg = 0.0;      // FF757-owned FD roll (positive right)
    double bankDeg = 0.0;        // actual roll angle (positive right), for the
                                 // turn-zone roll-in lead when the wings enter
                                 // the zone banked against the corner
    // Pitch attitude (theta) for the VNAV takeover absolute-pitch bias
    // estimator.  Pure addition; LNAV does not consume it.
    double pitchDeg = 0.0;
    bool pitchDegValid = false;
    // Measured angle of attack (deg, sim/flightmodel/position/alpha).  The VNAV
    // takeover feed-forward is theta = gamma + alpha, so a measured alpha makes
    // the command exact instead of relying on a frozen level-flight estimate.
    // Pure addition; LNAV does not consume it.
    double alphaDeg = 0.0;
    bool alphaDegValid = false;
    // Sideslip angle (beta, positive = slip right) for rudder turn
    // coordination.  Pure addition; LNAV/VNAV guidance does not consume it.
    double betaDeg = 0.0;
};

struct CdiInput {
    bool valid = false;
    bool xtkValid = false;
    double courseMagDeg = 0.0;
    double distanceNm = 0.0;
    double xtkNm = 0.0;          // CDI dot sign, or correction sign when signIsCorrection
    bool signIsCorrection = false;
    int fromTo = 0;
};

// ==================== LNAV 区：结果与入口 ====================
// 本文件上半部分（flyByBankDeg 到 FD 转弯律、TurnHold 等 inline 函数）全是横向的。
// 纵向只有 VnavProfileAngleForGs 之后的 VnavResult / computeVnav。
struct LnavResult {
    bool active = false;
    bool routeBased = false;
    bool cdiFallback = false;
    int activeWpt = -1;
    int activeLeg = -1;
    int nextLeg = -1;
    // Set when the geometric guard refused the leg the index asked for because
    // its start fix was still ahead (see kLegStartAheadNm).  -1 = nothing was
    // refused; refusedStartNm is how far ahead that fix was.
    int refusedLeg = -1;
    double refusedStartNm = 0.0;
    double xtkNm = 0.0;          // positive = right of course (route convention)
    // Straight-leg cross-track safety net is holding (see kXtkNetEngageNm):
    // the plugin's own offset is in the control chain even with
    // lnav_xtk_control_enable=0, because the FMS CDI cannot be trusted.
    bool xtkSafetyNetActive = false;
    double distanceNm = 0.0;
    double baseCourseMagDeg = 0.0;
    double desiredCourseMagDeg = 0.0;
    double correctionDeg = 0.0;
    double rollCorrectionDeg = 0.0;
    double turnProgress = 0.0;
    // Feed-forward bank for the planned turn (RF or fly-by arc).  The direct
    // bank mode uses this so the aircraft rolls to the arc's bank immediately
    // instead of waiting for track error to build up.
    double turnBankDeg = 0.0;
    bool turnBankValid = false;
    // Radial error against the planned fly-by circle or the RF arc's circle
    // (+ = outside).  Zero outside a turn-anticipation block.
    double turnRadialErrNm = 0.0;
    // RF arc tangent at the aircraft's current radial, magnetic.  The target
    // course is this tangent rotated by the radial correction; the bank law's
    // direction check must read the tangent, not the rotated target, or an
    // aircraft inside the circle looks "over-turned" and the arc bank is
    // dropped for the whole leg.
    double arcTangentMagDeg = 0.0;
    bool arcTangentValid = false;
    // True only while the EXPERIMENTAL RF-style fly-by arc owns the bank.
    // RF ARC legs leave this false, so their bank controller is untouched.
    bool flybyArcActive = false;
    // Fly-by diagnostics (0 / -1 when not in a turn-anticipation block).
    double turnRemainNm = 0.0;
    double turnTangentNm = 0.0;
    double turnArcDeg = 0.0;
    int turnZone = 0;
    // FD-led path turn (lnav_turn_mode=1).  Total turn angle and planned
    // radius of the fly-by arc (0 outside a turn-anticipation block), the
    // feed-forward weight in effect (0 at the tangent point, 1 mid-arc, 0 at
    // roll-out), and whether the reference is the outbound course (roll-out
    // window) rather than the arc tangent.
    double turnArcTotalDeg = 0.0;
    double turnRadiusNm = 0.0;
    double turnFeedForwardWeight = 0.0;
    // Degrees of turn still to be flown to the outbound course (+ = turn
    // still coming).  This is what the roll-out weight follows, so a lagging
    // aircraft keeps its bank instead of rolling out early.
    double turnRemainingDeg = 0.0;
    bool turnRollOut = false;
    // True in the lead window before the tangent point, where the reference
    // is still the inbound course.  The bank law there is the pure
    // feed-forward schedule (FdTurnLeadInBankDeg), never track error.
    bool turnLeadIn = false;
    // Straight-leg GPS CDI deviation used for convergence (+ = correction to
    // the right, i.e. aircraft left of the FMS course line), 0 when not in use.
    double cdiCorrectionNm = 0.0;
    // RNP / ANP monitoring (777 FMC style).  rnpNm = 0 when monitoring is off.
    double rnpNm = 0.0;              // required navigation performance in effect
    double anpNm = 0.0;              // actual navigation performance estimate
    bool rnpUnable = false;          // ANP exceeded RNP, sustained (hysteresis)
    std::string source;
    std::string note;
};

// ==================== VNAV 区：结果与入口 ====================
struct VnavResult {
    bool active = false;
    bool pathBased = false;
    bool passThrough = false;    // true = do not write FD pitch at all
    double targetAltFt = 0.0;
    double requiredVsFpm = 0.0;
    double vsErrorFpm = 0.0;
    double correctionDeg = 0.0;
    // Integrated vertical-path deviation (ft, negative = above the profile).
    // Used to hold pitch authority while the aircraft is genuinely off path
    // instead of releasing into the FD deadband and handing pitch back to the
    // FF757 on the first small VS-error frame.
    double pathErrorFt = 0.0;
    bool pathHeld = false;
    // Speed-limit summary (FAR 250 KT below 10000 ft or DECEL point).  Used
    // for the status window and for pitch softening so the path ends at the
    // constraint at the right speed instead of forcing a hard brake at the
    // fix.  targetSpdKt = 0 means no speed constraint ahead.
    double targetSpdKt = 0.0;
    double targetSpdDistNm = 0.0;  // distance along the route to the fix
    double targetSpdLeadNm = 0.0;  // deceleration lead distance, 0 when none
    // Full-DES takeover: an absolute pitch command owns the pitch axis for the
    // whole VNAV PTH descent (see cfg.vnavDesTakeover).  When takeover is true
    // the flight loop writes pitchTargetDeg via WriteFdPitchAbsolute instead of
    // the legacy correction-on-baseline augmenter.
    bool takeover = false;
    double pitchTargetDeg = 0.0;   // absolute FD pitch target (deg)
    double pitchBiasDeg = 0.0;     // online level-flight pitch bias (deg)
    // Takeover feed-forward terms, for the servo log: gammaReqDeg is the flight
    // path angle the VS command asks for; alphaDeg is what was used for the
    // angle of attack (measured when alphaUsed, otherwise the frozen bias);
    // pitchIntegralDeg is the VS-error integral that removes the P-only
    // steady-state error.
    double gammaReqDeg = 0.0;
    double alphaDeg = 0.0;
    bool alphaUsed = false;
    double pitchIntegralDeg = 0.0;
    std::string source;
    std::string note;
};

class Guidance {
public:
    // ---- LNAV（横向，冻结）----
    LnavResult computeLnav(const AircraftState& state,
                           const RouteSnapshot& route,
                           const CdiInput& cdi,
                           const Config& cfg);

    // ---- VNAV（纵向，可以改）----
    VnavResult computeVnav(const AircraftState& state,
                           const RouteSnapshot& route,
                           const Config& cfg,
                           double dtSec = 0.0);

    // ---- 共享 ----
    void reset();

    // Release the full-DES takeover latch.  Called by the flight loop when the
    // FF757 takes the pitch axis back near approach (servos off / artstab on).
    void releaseVnavTakeover();

    int cdiSign() const { return cdiSign_; }

private:
    int cdiSign_ = 1;   // +1: positive CDI dot means "turn right"
    int cdiDisagreeCount_ = 0;
    int fdRollDisagreeCount_ = 0;
    // Set once a trusted route cross-track has confirmed the dot sign.  The
    // FD-roll bootstrap must not flip it afterwards: during a recovery turn
    // the FF757 banks towards its own course while the aircraft is still off
    // the CDI, which reads as the opposite sign.
    bool cdiSignVerified_ = false;

    // CDI cross-check hysteresis.  A single frame of disagreement (route
    // rescan, sequencing, a lagging FMS course) must not drop LNAV to GPS CDI
    // steering; both checks need ~2 s of continuous disagreement.
    int cdiCourseRejectCount_ = 0;
    int cdiDistRejectCount_ = 0;

    // Short route gap: hold the last route-based command for ~1 s when the
    // snapshot is momentarily unusable instead of falling back to CDI dots.
    bool holdValid_ = false;
    int holdFrames_ = 0;
    double holdCourseMagDeg_ = 0.0;
    double holdXtkNm_ = 0.0;
    double holdDistNm_ = 0.0;

    // ANP estimator: low-passed mean |cross-track|, doubled for a ~95%
    // containment proxy.  The alert uses hysteresis so a noisy edge does not
    // flash the message.
    double anpMeanAbsXtk_ = 0.0;
    bool anpInit_ = false;
    int rnpExceedCount_ = 0;
    int rnpRecoverCount_ = 0;
    bool rnpUnable_ = false;

    // RF arc tracking state.  Arc progress is unwrapped incrementally so arcs
    // longer than 180 deg do not wrap; the state is re-initialised whenever a
    // different leg becomes active.
    int rfLegIdx_ = -1;
    double rfLastRadialDeg_ = 0.0;
    double rfProgressDeg_ = 0.0;

    // LNAV turn-transition state.  The FF757 FMS sequences to the next leg
    // several miles before the fix at high speed.  Following that immediately
    // makes the plugin chase the new leg's line with a 30 deg intercept,
    // starting the turn far too early.  The compromise latch keeps steering
    // the previous leg until the aircraft has passed the shared fix (the
    // projection onto the inbound leg passes the fix while the fly-by arc is
    // still being flown), then hands over to the FMS-active leg.
    //
    // The intercept magnitude in use at the sequencing frame is carried for a
    // few seconds and decayed linearly; it is tied to one leg change only so a
    // later leg cannot inherit a stale turn command.
    int lastGuideLeg_ = -1;
    double lastInterceptDeg_ = 0.0;
    double cornerCarryDeg_ = 0.0;
    int cornerCarryFrames_ = 0;
    // Straight-leg cross-track safety-net latch (see kXtkNetEngageNm).  Kept on
    // this object because the same latch has to gate both the intercept in
    // legIntercept and the bank term in plugin.cpp; releasing either one a
    // frame apart is exactly the step the hysteresis removes.
    bool xtkNetHeld_ = false;
    // Whether the previous frame was flying a planned turn.  A turn grows the
    // cross-track against the leg being left by design, so the net must not
    // read that as an offset and command an intercept back onto it.
    bool lastTurnActive_ = false;
    // Inbound course in use for a single-point (no start fix) guide leg.
    SyntheticInboundCourse synthCourse_;
    // Sticky leg latch.  The FMS can sequence two or more legs within one
    // high-speed turn (HC306 -> HC606 -> SUPAR in the live departure), so a
    // latch that is recomputed from route.activeLeg every frame would abandon
    // the turn when the second sequence arrives.  Hold this leg until the
    // aircraft passes its end fix.
    int latchedLeg_ = -1;
    // Ident of the latched leg's corner (end) fix.  The FF757 renumbers its
    // LEGS list when a rescan drops already-passed fixes, so a latch stored as
    // a bare index re-anchors to a different leg.  computeLnav re-resolves
    // latchedLeg_ by this ident every frame to keep the same physical corner.
    std::string latchedCornerId_;

    // Corner hold.  Set while a fly-by arc is being flown, so that a sequence
    // arriving before the arc is finished keeps the corner geometry instead
    // of dropping it; cleared when the arc ends.  See TurnHoldStillNeeded().
    bool turnHoldValid_ = false;
    int turnHoldLeg_ = -1;
    double turnHoldOutboundMag_ = 0.0;
    double turnHoldRadiusNm_ = 0.0;
    // True on the frame the planned fly-by arc reached its far tangent.  Used
    // on the NEXT frame's latch decision so a completed corner can never be
    // held a second time (live NJ105 STAR 2026-12-06: the hold outlived the
    // 90 deg arc and the stale leg's base flew the aircraft into a circle).
    bool arcCompleteLast_ = false;

    // VNAV pitch-authority state.  vnavPathHeld_ keeps the plugin on pitch
    // after a correction starts, with hysteresis, until both the VS error and
    // the integrated path deviation are small.  vnavPathErrorFt_ integrates
    // vsError (ft, negative = above profile) so a small instantaneous error
    // cannot hide a persistent altitude deviation.
    bool vnavPathHeld_ = false;
    double vnavPathErrorFt_ = 0.0;
    int vnavTargetIndex_ = -1;
    // Last E/D waypoint of the profile-mode path.  Kept separate from
    // vnavTargetIndex_ because the legacy target is the first differing
    // altitude while the profile is anchored on the last one; sharing the
    // index would reset the pitch latch on every frame.
    int vnavProfileEndWpt_ = -1;

    // Full-DES takeover state (independent of the legacy vnavPathHeld_ latch).
    // vnavTakeoverHeld_ keeps the plugin on the absolute pitch command for the
    // whole descent; it is never released by a small-error deadband.  The bias
    // estimator tracks the level-flight pitch (≈ AoA) online so the absolute
    // command stays trimmed as speed/weight change.  vnavTakeoverReleaseSec_
    // accumulates continuous level-off time before handing pitch back.
    bool vnavTakeoverHeld_ = false;
    bool vnavPitchBiasInit_ = false;
    double vnavPitchBiasDeg_ = 0.0;
    double vnavTakeoverReleaseSec_ = 0.0;
    // VS-error integral for the takeover law, in degrees of pitch.  The law is
    // otherwise pure P, so any error in the theta/gamma/alpha model (weight,
    // speed, a stale alpha) stays in the loop as a permanent VS offset: live
    // 12-06, reqVS -2869 against vs -2224 for the whole descent, with the path
    // deviation stuck at +965 ft.  Cleared on engage, level-off and release.
    double vnavPitchIntegralDeg_ = 0.0;
    // Measured-alpha feed-forward smoothing.  The AoA dataref drops out and
    // returns in steps (live 12-11: 6.49 -> 2.52 -> 6.49 within seconds), and
    // using it raw made theta = gamma + alpha jump 3-4 deg, which the elevator
    // followed as an up/down oscillation.  A 1.5 s low-pass plus a 0.5 deg/s
    // slew keeps the command continuous; samples below the frozen bias are
    // held and decay toward it instead of pulling the nose down instantly.
    double vnavAlphaFilteredDeg_ = 0.0;
    double vnavAlphaEffectiveDeg_ = 0.0;
    bool vnavAlphaFilterInit_ = false;
    // Before-TOD latch with hysteresis (enter at -500 ft of profile deviation,
    // leave at -200 ft).  A bare -50 ft test chattered against the descent
    // tracking error and handed pitch back to the FF757 every few seconds.
    bool vnavBeforeTodHeld_ = false;
    // Last valid MCP altitude.  The FF757 publishes 0 for a frame while it
    // rescans the route; using that frame dropped the descent floor and let the
    // profile fall to the next constraint (live 12-03: +6572 ft in one frame).
    double vnavLastSelectedAltFt_ = 0.0;
    // Speed-dependent idle-path slope (deg) and its low-pass state.  See
    // VnavProfileAngleForGs: 2.8-3.2 deg, moving with groundspeed.
    double vnavProfileAngleDeg_ = 3.0;
    bool vnavProfileAngleInit_ = false;

    // Shared RNP/ANP monitor: phase RNP selection, ANP low-pass and the
    // hysteresis alert.  absLateralErrNm is |cross-track| on straight legs,
    // |radial error| on RF arcs and planned fly-by arcs, and the outbound
    // cross-track once a fly-by arc has been completed (the path being flown).
    void updateRnp(const Config& cfg, double absLateralErrNm,
                   double distToDestNm, LnavResult& out);
};

} // namespace lvnv
