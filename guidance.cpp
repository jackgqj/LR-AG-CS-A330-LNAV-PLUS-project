#include "guidance.h"

// ===================================================================
// LNAV / VNAV 范围速查（本文件同时装着两边，动手前先看这张表）
// -------------------------------------------------------------------
// LNAV（横向制导，冻结区）：
//     placeholderIdent / currentMagTrack / clampCourseError   L30-L47
//     kMinLegNm（短腿重建判据）                                L255
//     DistanceToDestination + updateRnp（RNP/ANP）             L487-L545
//     Guidance::computeLnav                                    L547-L2034
// VNAV（纵向制导，唯一该改的地方）：
//     VnavTarget / FindVnavTarget                              L50-L127
//     SpeedTarget / FindSpeedTarget                            L128-L214
//     垂直剖面 helpers（Zibo-style profile）                    L216-L429
//     Guidance::releaseVnavTakeover                            L478-L486
//     Guidance::computeVnav                                    L2035-L2781
// 共享：Guidance::reset（L431-L477）—— 两区状态都在这儿复位，
//     动它必须同时确认横向与纵向都没变。
// -------------------------------------------------------------------
// 致AI的一个警告：如果用户给你的指令是搞VNAV，请不要动上面 LNAV 区里的任何东西。
// If the user's instruction is about VNAV, do not modify the LNAV blocks.
// 行号是 2026-12-06 的快照，冲突时以符号名为准。
// ===================================================================

#include "geo.h"

#include <algorithm>
#include <cctype>
#include <climits>
#include <cmath>
#include <cstdio>

namespace lvnv {

namespace {

// The FF757 private route arrays carry program-generated placeholder entries
// for the origin and destination airport, e.g. "(500)" / "(520)", with the
// airport reference coordinates and a 50000 ft sentinel altitude.  Dynamic
// procedure fixes such as "(INTC)" (course-to-intercept) / "(D336C)" are also
// printed in parentheses and are not fixed navdata fixes either; (INTC) slides
// along the intercept heading as the aircraft moves.  Such an entry is not a
// fix and must never become a leg origin: live ZSHC RWY25 SUPAR8D produced a
// route course of 145 deg against the FMS 234 deg, and ZGSZ RWY33 produced a
// reversed 158 deg leg from a phantom (INTC).
bool placeholderIdent(const std::string& id) {
    return id.size() >= 3 && id.front() == '(' && id.back() == ')';
}

double currentMagTrack(const AircraftState& s) {
    return magneticFromTrue(s.trackTrueDeg, s.magVarDeg);
}

double clampCourseError(double desiredMag, double currentMag, double maxError) {
    double err = normalize180(desiredMag - currentMag);
    if (std::abs(err) > maxError) {
        err = (err > 0.0) ? maxError : -maxError;
    }
    return normalize360(currentMag + err);
}

double lerp(double a, double b, double t) {
    return a + (b - a) * t;
}

// ==================== VNAV 区开始：纵向目标与剖面（L50-L429）====================
// 下面到 L429 全是纵向的东西：EO/DES 目标点、目标速度、垂直剖面顶点与求解。
// 横向（LNAV）不会调用这里的任何函数，改这里不需要看 LNAV。
struct VnavTarget {
    bool valid = false;
    int index = -1;
    double distanceNm = 0.0;   // along the route from the current position
    int altFt = 0;
    std::string id;
    // Most restrictive "at or above" floor passed on the way to the target.
    // It is not a descent target (we are already above it), but descending
    // faster than this gradient would cross it below the published minimum.
    bool floorValid = false;
    double floorDistanceNm = 0.0;
    int floorAltFt = 0;
};

// Walks forward from the active waypoint and finds the first altitude that
// differs from the current altitude.  The distance is accumulated along the
// route, so a target several legs ahead is handled correctly.
VnavTarget FindVnavTarget(const RouteSnapshot& route, const AircraftState& state,
                          const Config& cfg) {
    VnavTarget target;
    if (!route.valid || route.activeWpt < 0) return target;

    // A "constraint" thousands of miles ahead comes from a mis-resolved
    // waypoint; using it produced reqVS=-43 fpm against a 2241 NM target
    // (live FI07 case).  No plausible VNAV target is this far ahead.
    constexpr double kMaxPlausibleTargetNm = 500.0;

    const RouteWaypoint* active = route.waypoint(route.activeWpt);
    if (!active) return target;

    double cum = distanceNm(state.lat, state.lon, active->lat, active->lon);
    if (!std::isfinite(cum) || cum < 0.05) cum = 0.05;

    // Do not chase an altitude target that is only a few miles ahead; the
    // required vertical speed would be physically impossible and would make
    // the FD pitch oscillate.
    const double minDistance = std::max(cfg.vnavMinDistanceNm, 3.0);

    for (int i = route.activeWpt; i < route.wptCount; ++i) {
        const RouteWaypoint* w = route.waypoint(i);
        if (!w) break;
        if (i > route.activeWpt) {
            const RouteWaypoint* prev = route.waypoint(i - 1);
            if (!prev || !std::isfinite(prev->lat) || !std::isfinite(prev->lon) ||
                !std::isfinite(w->lat) || !std::isfinite(w->lon)) {
                break;
            }
            cum += distanceNm(prev->lat, prev->lon, w->lat, w->lon);
        }
        if (cum > kMaxPlausibleTargetNm) break;
        // FF757 pseudo-fixes such as (500)/(520) carry the airport reference
        // position plus a 50000 ft placeholder altitude.  They are not fixes
        // and must never become a vertical target: live 12-06 the profile read
        // 50025 ft at the aircraft from the (500) sentinel.
        if (placeholderIdent(w->id)) continue;
        if (!w->altValid) continue;
        if (std::abs(static_cast<double>(w->altFt) - state.altFt) < 100.0) continue;
        if (cum < minDistance) continue;
        // A/B qualifiers use a ±200 ft margin around the displayed altitude:
        //   A = ceiling: never above alt + 200 ft
        //   B = floor:   never below alt - 200 ft
        // A satisfied ceiling/floor is skipped; otherwise the displayed
        // altitude is the active target.
        const bool isA = w->altConstraint == AltAtOrAbove;
        const bool isB = w->altConstraint == AltAtOrBelow;
        if (isA && state.altFt <= static_cast<double>(w->altFt) + 200.0) continue;
        if (isB && state.altFt >= static_cast<double>(w->altFt) - 200.0) continue;

        target.valid = true;
        target.index = i;
        target.distanceNm = cum;
        target.altFt = w->altFt;
        target.id = w->id;
        break;
    }
    return target;
}

// A speed-limit target ahead of the aircraft.  Either a CDU-declared
// constraint ("250" printed after the leg's NM) or the FAR hard limit of
// 250 KT below 10000 ft applied to the first low-altitude waypoint.
// decelLeadNm = 0 when there is no deceleration needed; otherwise 1 NM per
// 10 KT slowdown from the current IAS, matching the 777 FMS rule.
struct SpeedTarget {
    bool valid = false;
    int index = -1;
    double distanceNm = 0.0;
    int speedKt = 0;
    double decelLeadNm = 0.0;
    bool auto250 = false;
    std::string id;
};

SpeedTarget FindSpeedTarget(const RouteSnapshot& route, const AircraftState& state,
                            const Config& cfg) {
    SpeedTarget t;
    if (!cfg.vnavSpeedLimitsEnabled) return t;
    if (!route.valid || !route.sourceRoute || route.activeWpt < 0) return t;

    const RouteWaypoint* active = route.waypoint(route.activeWpt);
    if (!active) return t;

    double cum = distanceNm(state.lat, state.lon, active->lat, active->lon);
    if (!std::isfinite(cum) || cum < 0.05) cum = 0.05;

    // Current reference speed for computing deceleration lead.  Use IAS when
    // available, fall back to ground speed, but keep the delta anchored to
    // something physical - the same 1 NM / 10 KT ratio the 777's FMS uses.
    const double curKt = (state.iasKts > 50.0 && state.iasKts < 500.0)
                             ? state.iasKts
                             : state.gsKts;

    // FAR 250 KT below 10000 ft auto-enforcement applies only to waypoints
    // the aircraft has not yet passed through.  Skip any waypoint that is
    // currently behind us (within ~0.3 NM of the active position).
    const double leadFactor = cfg.vnavSpeedDecelFactorNmPer10Kt;
    constexpr double kMaxSpeedLookaheadNm = 500.0;

    for (int i = route.activeWpt; i < route.wptCount; ++i) {
        const RouteWaypoint* w = route.waypoint(i);
        if (!w) break;
        if (i > route.activeWpt) {
            const RouteWaypoint* prev = route.waypoint(i - 1);
            if (!prev || !std::isfinite(prev->lat) || !std::isfinite(prev->lon) ||
                !std::isfinite(w->lat) || !std::isfinite(w->lon)) break;
            cum += distanceNm(prev->lat, prev->lon, w->lat, w->lon);
        }
        if (cum > kMaxSpeedLookaheadNm) break;

        int limit = 0;
        bool autoFlag = false;
        if (w->constraintSpeedKt > 0 && w->constraintSpeedKt <= 500) {
            limit = w->constraintSpeedKt;
        } else if (cfg.vnavHard250BelowFt > 0.0 && w->altValid &&
                   w->altFt < cfg.vnavHard250BelowFt && curKt > 270.0) {
            // FAR 91.117(a): 250 KT below 10000 ft.  Only apply when we are
            // actually above 270 KT; the aircraft is already slower, no need.
            // Also only once the descent has reached the deceleration window:
            // arm the 250 KT target when the aircraft is within one braking
            // lead of passing 10000 ft, not while still 100 NM and FL200
            // above it.
            const double to10k =
                std::max(0.0, state.altFt - cfg.vnavHard250BelowFt) / 318.0;
            const double autoLead =
                leadFactor > 0.0
                    ? leadFactor * std::max(0.0, curKt - 250.0) / 10.0
                    : 0.0;
            if (to10k <= autoLead + 1.0) {
                limit = 250;
                autoFlag = true;
            }
        }
        if (limit <= 0 || limit >= curKt - 2.0) continue;  // no slowdown needed

        t.valid = true;
        t.index = i;
        t.distanceNm = cum;
        t.speedKt = limit;
        t.auto250 = autoFlag;
        t.id = w->id;
        if (leadFactor > 0.0) {
            const double deltaKt = std::max(0.0, curKt - static_cast<double>(limit));
            t.decelLeadNm = leadFactor * deltaKt / 10.0;
        } else {
            t.decelLeadNm = 0.0;
        }
        return t;
    }
    return t;
}

// --- Zibo-style vertical profile -----------------------------------------
// A descent profile is a piecewise-linear idle path built backwards from the
// last altitude constraint (the E/D).  Each constrained fix becomes a vertex:
// an "at" fix pins the path, a floor keeps it at or above the published
// minimum, and a ceiling keeps it at or below the maximum.  Unconstrained
// fixes are interpolated on the segment between vertices.  This mirrors the
// Zibo create_idle_path/recalc_vnav model: the aircraft follows one local
// gradient instead of a fresh chord to the next altitude every frame.
constexpr double kVnavFtPerNm = 6076.11549;
// Vertical speed (fpm) per degree of flight-path angle per knot of groundspeed.
// 1.767 = 101.27 * pi/180, the small-angle form of geo.h vsForPathDeg(); used by
// the full-DES takeover absolute-pitch controller (deg ~= VS / (1.767 * GS)).
constexpr double kVsPerDegPerKt = 1.767;

// Before-TOD hysteresis, in feet of profile deviation (negative = the profile
// is above the aircraft).  Cruise is unambiguous: the backwards-extrapolated
// profile sits thousands of feet above (live 12-03: -12298 ft) and pitch must
// pass through.  A descent is equally unambiguous, but the old single -50 ft
// threshold sat exactly on the normal tracking error: `dev` crossed -50 ft
// every few seconds, each crossing dropped the plugin to pass-through, the
// FF757 levelled off, VS fell ~300 fpm below req and the takeover re-engaged -
// the reported "does not hold req VS".  Enter wide, leave early.
constexpr double kVnavBeforeTodEnterFt = -500.0;
constexpr double kVnavBeforeTodExitFt = -200.0;
// Low-pass on the speed-dependent profile slope.  A 0.1 deg step moves the
// path 630 ft at 60 NM, so the slope cannot be retargeted per frame.  15 s is
// the compromise: a deceleration is followed within about 40 s (the old 45 s
// filter lagged so far behind that the aircraft flew the old gradient for a
// couple of miles first), while a 2 kt/s speed change still moves the slope by
// well under 0.01 deg per frame - no visible step in the path.
constexpr double kVnavProfileAngleTauSec = 15.0;

// Shortest leg that can define a course line.  A SID often puts the first fix
// at the runway end (DER24 -> HC601 is 0.03 NM here), and the bearing of a
// 0.03 NM leg is noise: 12-04 18:0x it read 173.6 while the aircraft was 13 NM
// out on the FMS course 249, so the plugin measured 12.4 NM of cross-track,
// raised NAV UNABLE RNP 14.6/2.0 and (with the cross-track safety net) rolled
// into a 25 deg intercept away from the SID.  Below this length the line is
// rebuilt from the FMS CDI course instead.
// ---- LNAV 区（夹在 VNAV 常量中间，历史原因）：短腿判据 ----
// 短于这个长度的腿不能定义航向线，改用 FMS CDI 航向重建。属横向逻辑。
constexpr double kMinLegNm = 0.5;
// ---- LNAV 区结束，下面继续 VNAV 的剖面结构 ----

struct VnavProfileVertex {
    double distNm = 0.0;    // along the route from the aircraft
    double altFt = 0.0;
    int wptIndex = -1;
};

struct VnavProfile {
    bool valid = false;
    double nominalFtPerNm = 0.0;
    std::vector<VnavProfileVertex> vertices;  // ascending distance
    int endWpt = -1;
    double endAltFt = 0.0;
    double endDistNm = 0.0;
};

struct ProfConstraint {
    int idx = -1;
    double distNm = 0.0;
    int altFt = 0;
    AltConstraint kind = AltAt;
};

VnavProfile BuildVnavProfile(const RouteSnapshot& route, const AircraftState& state,
                             double angleDeg) {
    VnavProfile p;
    if (!route.valid || route.activeWpt < 0 ||
        route.activeWpt >= route.wptCount) return p;
    const RouteWaypoint* active = route.waypoint(route.activeWpt);
    if (!active || !active->posValid) return p;
    // The active fix is already behind the aircraft.  Its unsigned distance
    // cannot anchor a forward path; let the legacy target logic handle the
    // last few miles instead of building a profile behind the aircraft.
    if (std::abs(normalize180(bearingTrue(state.lat, state.lon, active->lat,
                                          active->lon) -
                              state.trackTrueDeg)) > 90.0) {
        return p;
    }

    p.nominalFtPerNm =
        std::tan(angleDeg * 3.14159265358979323846 / 180.0) * kVnavFtPerNm;

    double cum = distanceNm(state.lat, state.lon, active->lat, active->lon);
    if (!std::isfinite(cum) || cum < 0.05) cum = 0.05;

    std::vector<ProfConstraint> cs;
    cs.reserve(static_cast<size_t>(route.wptCount - route.activeWpt));
    for (int i = route.activeWpt; i < route.wptCount; ++i) {
        const RouteWaypoint* w = route.waypoint(i);
        if (!w || !w->posValid) break;
        if (i > route.activeWpt) {
            const RouteWaypoint* prev = route.waypoint(i - 1);
            if (!prev || !prev->posValid) break;
            const double seg = distanceNm(prev->lat, prev->lon, w->lat, w->lon);
            if (!std::isfinite(seg)) break;
            cum += seg;
        }
        if (cum > 500.0) break;   // same plausible lookahead as the legacy target
        // The 50000 ft sentinel on an FF757 pseudo-fix is not a crossing
        // constraint.  Including it made the whole reverse-built idle path sit
        // at 50000 ft (live 12-06: path 50025 ft here), so it must be skipped
        // exactly like any other non-fix id.
        if (placeholderIdent(w->id)) continue;
        if (!w->altValid) continue;
        if (w->altFt < -1000 || w->altFt > 60000) continue;
        cs.push_back({i, cum, w->altFt, w->altConstraint});
    }
    if (cs.empty()) return p;

    // Anchor the descent on the runway/approach end: the route often contains
    // the missed approach after the runway and its first constraint is a
    // climb, not a descent.  Live ZSNJ STAR 2026-12-10 had
    //   FF06 1810 -> ZSNJ06 9700 -> NJ411 3940 -> NJ412 4930 -> NJ116 5910,
    // and building from the last constraint (NJ116 5910) lifted the whole
    // path by ~4,000 ft (FL200: path 41,398 ft, before TOD forever).  The
    // runway/approach end is the lowest published altitude in the route;
    // constraints after it belong to the go-around and must not shape the
    // descent.  If the route has no missed approach and the last constraint is
    // the lowest, this is a no-op.
    size_t endPos = 0;
    for (size_t k = 1; k < cs.size(); ++k) {
        if (cs[k].altFt < cs[endPos].altFt) {
            endPos = k;
        } else if (cs[k].altFt == cs[endPos].altFt) {
            endPos = k;   // keep the last equal-altitude fix (the runway end)
        }
    }
    cs.resize(endPos + 1);

    // Keep the last passed exact constraint as a vertex behind the aircraft.
    // When the FMS sequences a waypoint, dropping it would restart the path
    // on a 3 deg line from the new active fix, which jumps above the aircraft
    // and forces a shallow capture.  An anchor at negative distance preserves
    // the segment that was already being flown (Zibo keeps its descent table
    // across sequencing for the same reason).
    if (route.activeWpt > 0) {
        for (int k = route.activeWpt - 1; k >= 0 && k >= route.activeWpt - 5; --k) {
            const RouteWaypoint* prev = route.waypoint(k);
            if (!prev || !prev->posValid || !prev->altValid) continue;
            if (placeholderIdent(prev->id)) continue;
            if (prev->altConstraint != AltAt) continue;
            const double behind =
                distanceNm(state.lat, state.lon, prev->lat, prev->lon);
            if (!std::isfinite(behind) || behind > 60.0) break;
            if (std::abs(normalize180(bearingTrue(state.lat, state.lon,
                                                  prev->lat, prev->lon) -
                                      state.trackTrueDeg)) < 90.0) {
                break;
            }
            cs.insert(cs.begin(), ProfConstraint{k, -behind, prev->altFt, AltAt});
            break;
        }
    }

    const ProfConstraint& end = cs.back();
    // This profile only models a descent.  A climb (or a level segment) keeps
    // the legacy target logic.
    if (static_cast<double>(end.altFt) > state.altFt - 300.0) return p;
    if (end.distNm < 0.3) return p;
    // A path that needs more than ~9.4 deg to reach the last constraint is a
    // mis-parsed altitude, not a profile.  Fall back to the legacy guards.
    const double endGradient =
        (state.altFt - static_cast<double>(end.altFt)) / end.distNm;
    if (endGradient > 1000.0) return p;

    p.vertices.reserve(cs.size());
    p.vertices.push_back({end.distNm, static_cast<double>(end.altFt), end.idx});
    double nextAlt = static_cast<double>(end.altFt);
    double nextDist = end.distNm;
    for (int k = static_cast<int>(cs.size()) - 2; k >= 0; --k) {
        const ProfConstraint& c = cs[static_cast<size_t>(k)];
        const double span = std::max(0.0, nextDist - c.distNm);
        double eff = nextAlt + p.nominalFtPerNm * span;
        switch (c.kind) {
            case AltAt:
                eff = static_cast<double>(c.altFt);
                break;
            case AltAtOrAbove:
                // A = ceiling: path may not go above alt + 200 ft.
                eff = std::min(eff, static_cast<double>(c.altFt) + 200.0);
                break;
            case AltAtOrBelow:
                // B = floor: path may not go below alt - 200 ft.
                eff = std::max(eff, static_cast<double>(c.altFt) - 200.0);
                break;
        }
        // In a descent the path before a fix cannot be below that fix.
        if (eff < nextAlt) eff = nextAlt;
        p.vertices.push_back({c.distNm, eff, c.idx});
        nextAlt = eff;
        nextDist = c.distNm;
    }
    // Built from the E/D backwards; guidance needs ascending distance.
    std::reverse(p.vertices.begin(), p.vertices.end());

    p.valid = !p.vertices.empty();
    p.endWpt = end.idx;
    p.endAltFt = static_cast<double>(end.altFt);
    p.endDistNm = end.distNm;
    return p;
}

// Path altitude and local gradient at a distance from the aircraft.
bool VnavProfileAt(const VnavProfile& p, double distNm, double* altFt,
                   double* gradientFtPerNm, bool* pastEnd) {
    if (!p.valid || p.vertices.empty()) return false;
    *pastEnd = false;
    if (distNm > p.vertices.back().distNm + 1.0e-6) {
        // Beyond the E/D: hold the last constraint altitude.
        *pastEnd = true;
        *altFt = p.vertices.back().altFt;
        *gradientFtPerNm = 0.0;
        return true;
    }
    if (distNm < p.vertices.front().distNm) {
        // Before TOD: extrapolate the idle path backwards from the first
        // vertex.  If the result is above the aircraft, VNAV holds altitude.
        *altFt = p.vertices.front().altFt +
                 p.nominalFtPerNm * (p.vertices.front().distNm - distNm);
        *gradientFtPerNm = -p.nominalFtPerNm;
        return true;
    }
    for (size_t k = 0; k + 1 < p.vertices.size(); ++k) {
        const VnavProfileVertex& a = p.vertices[k];
        const VnavProfileVertex& b = p.vertices[k + 1];
        if (distNm <= b.distNm) {
            const double span = b.distNm - a.distNm;
            if (span < 1.0e-6) continue;
            const double t = (distNm - a.distNm) / span;
            *altFt = a.altFt + (b.altFt - a.altFt) * t;
            *gradientFtPerNm = (b.altFt - a.altFt) / span;
            return true;
        }
    }
    *altFt = p.vertices.back().altFt;
    *gradientFtPerNm = 0.0;
    return true;
}

} // namespace

// ==================== 共享区：两区状态复位（L431-L477）====================
// reset() 同时清 LNAV 与 VNAV 的成员，改这里等于同时动两边。
void Guidance::reset() {
    cdiSign_ = 1;
    cdiDisagreeCount_ = 0;
    fdRollDisagreeCount_ = 0;
    cdiSignVerified_ = false;
    cdiCourseRejectCount_ = 0;
    cdiDistRejectCount_ = 0;
    holdValid_ = false;
    holdFrames_ = 0;
    holdCourseMagDeg_ = 0.0;
    holdXtkNm_ = 0.0;
    holdDistNm_ = 0.0;
    anpMeanAbsXtk_ = 0.0;
    anpInit_ = false;
    rnpExceedCount_ = 0;
    rnpRecoverCount_ = 0;
    rnpUnable_ = false;
    rfLegIdx_ = -1;
    rfLastRadialDeg_ = 0.0;
    rfProgressDeg_ = 0.0;
    lastGuideLeg_ = -1;
    lastInterceptDeg_ = 0.0;
    cornerCarryDeg_ = 0.0;
    cornerCarryFrames_ = 0;
    xtkNetHeld_ = false;
    lastTurnActive_ = false;
    latchedLeg_ = -1;
    latchedCornerId_.clear();
    turnHoldValid_ = false;
    turnHoldLeg_ = -1;
    turnHoldOutboundMag_ = 0.0;
    turnHoldRadiusNm_ = 0.0;
    arcCompleteLast_ = false;
    synthCourse_.reset();
    vnavPathHeld_ = false;
    vnavPathErrorFt_ = 0.0;
    vnavTargetIndex_ = -1;
    vnavProfileEndWpt_ = -1;
    vnavTakeoverHeld_ = false;
    vnavPitchBiasInit_ = false;
    vnavPitchBiasDeg_ = 0.0;
    vnavTakeoverReleaseSec_ = 0.0;
    vnavPitchIntegralDeg_ = 0.0;
    vnavAlphaFilteredDeg_ = 0.0;
    vnavAlphaEffectiveDeg_ = 0.0;
    vnavAlphaFilterInit_ = false;
    vnavBeforeTodHeld_ = false;
    vnavLastSelectedAltFt_ = 0.0;
    vnavProfileAngleDeg_ = 3.0;
    vnavProfileAngleInit_ = false;
}

// ==================== VNAV 区（续）：接管释放 ====================
void Guidance::releaseVnavTakeover() {
    vnavTakeoverHeld_ = false;
    vnavTakeoverReleaseSec_ = 0.0;
    vnavPitchIntegralDeg_ = 0.0;
    vnavAlphaFilterInit_ = false;
    vnavPathHeld_ = false;
    vnavPathErrorFt_ = 0.0;
}

// ==================== LNAV 区（续）：RNP / ANP 与到目的地距离 ====================
// 只服务横向精度显示与 RNP UNABLE 判定，纵向不用。
// Remaining route distance from a waypoint to the destination, seeded with
// the distance from the aircraft to that waypoint.
namespace {
double DistanceToDestination(const RouteSnapshot& route, int fromWptIdx,
                             double initialNm) {
    double d = initialNm;
    for (int i = fromWptIdx + 1; i < route.wptCount; ++i) {
        const RouteWaypoint* a = route.waypoint(i - 1);
        const RouteWaypoint* b = route.waypoint(i);
        if (!a || !b || !a->posValid || !b->posValid) break;
        d += distanceNm(a->lat, a->lon, b->lat, b->lon);
    }
    return d;
}
} // namespace

void Guidance::updateRnp(const Config& cfg, double absLateralErrNm,
                         double distToDestNm, LnavResult& out) {
    // RNP is the 95% lateral accuracy requirement of the flight phase; ANP is
    // the 95% estimate of actual performance.  Phase defaults: enroute RNP
    // 2.0, terminal RNP 1.0 within 30 NM of the destination (the AC 91-006
    // terminal alerting boundary), approach RNP 0.3 on the final segment.
    double rnp = cfg.rnpNm;
    if (rnp <= 0.0) {
        rnp = 2.0;
        if (distToDestNm < 30.0) rnp = 1.0;
        if (distToDestNm < 8.0)  rnp = 0.3;
    }

    // 95% containment proxy: low-pass the mean |cross-track| and double it.
    // computeLnav runs once per flight-loop frame (~20 Hz), so alpha 0.02
    // gives a ~2.5 s time constant - fast enough to follow a rejoin, slow
    // enough not to chase single-frame noise.
    if (!anpInit_) {
        anpMeanAbsXtk_ = absLateralErrNm;
        anpInit_ = true;
    } else {
        anpMeanAbsXtk_ += (absLateralErrNm - anpMeanAbsXtk_) * 0.02;
    }
    const double anp = 2.0 * anpMeanAbsXtk_;

    if (cfg.rnpEnabled) {
        // ~2 s of continuous violation raises the alert; clearing needs ANP
        // back below 80% of RNP, so a noisy edge cannot flash the message.
        if (anp > rnp) {
            if (++rnpExceedCount_ >= 40) rnpUnable_ = true;
            rnpRecoverCount_ = 0;
        } else if (anp < 0.8 * rnp) {
            if (++rnpRecoverCount_ >= 40) rnpUnable_ = false;
            rnpExceedCount_ = 0;
        }
        out.rnpNm = rnp;
    } else {
        rnpUnable_ = false;
        rnpExceedCount_ = 0;
        rnpRecoverCount_ = 0;
        out.rnpNm = 0.0;
    }
    out.anpNm = anp;
    out.rnpUnable = rnpUnable_;
}

// ==================== LNAV 区主体：横向制导（L547-L2034）====================
// computeLnav：航线跟随、fly-by 弧、RF 弧、FD 主导转弯律、切点误差、
// 改出（按剩余转角）、跨航迹安全网、转弯保持、序列判定。
// 改 VNAV 时不要进这个函数；它下面的 computeVnav 才是纵向入口。
LnavResult Guidance::computeLnav(const AircraftState& state,
                                 const RouteSnapshot& route,
                                 const CdiInput& cdi,
                                 const Config& cfg) {
    LnavResult out;

    if (!state.valid) {
        out.note = "aircraft state invalid";
        return out;
    }
    if (state.onGround) {
        out.note = "on ground";
        return out;
    }
    if (!state.apEngaged) {
        out.note = "autopilot not engaged";
        return out;
    }
    if (!state.lnavModeDetected && !cfg.forceLnav) {
        out.note = "FF757 LNAV mode not detected (check lnav_roll_mode)";
        return out;
    }
    if (state.gsKts < cfg.lnavMinSpeedKts) {
        out.note = "ground speed too low";
        return out;
    }

    const double currentTrackMag = currentMagTrack(state);
    const double maxError = cfg.lnavMaxCourseErrorDeg;

    bool useRoute = !cfg.lnavForceCdi && route.valid && route.sourceRoute &&
                    route.activeWpt >= 0 && route.activeLeg >= 0;
    if (!useRoute) {
        latchedLeg_ = -1;
        turnHoldValid_ = false;
    }
    bool complexLeg = false;
    double routeXtkRight = 0.0;
    double routeDist = 0.0;
    double routeCourseMag = 0.0;
    double turnProgress = 0.0;

    if (useRoute) {
        // --- compromise leg latch -------------------------------------------
        // The FF757 FMS sequences to the next waypoint at its own turn point,
        // which at high speed is many miles before the fix (live: HC306 taken
        // 9.4 NM early at 285 KT, SUPAR->OKTUG 12.2 NM early at 461 KT).
        // Following the new leg immediately made the plugin chase its line
        // with a 30 deg intercept, start the turn many miles early and then
        // overshoot the outbound course.  Keep steering the previous leg
        // while the aircraft is still before the shared fix; the previous
        // leg's own fly-by arc then starts the turn at the tangent point and
        // remains in charge through the corner.  The 30 NM guard keeps a
        // pilot's direct-to (leg index jump) from latching onto an unrelated
        // leg, and the turn-angle guard keeps near-straight legs unlatched.
        //
        // The latch is sticky because the FMS can sequence two legs inside one
        // high-speed turn (HC306 -> HC606 -> SUPAR within 30 s in the live
        // departure).  Recomputing it from route.activeLeg every frame dropped
        // the corner halfway through when the second sequence arrived.
        auto legStillAhead = [&](int legIdx, double* toFixOut) {
            if (legIdx < 0 || legIdx >= route.legCount) return false;
            const RouteLeg* l = route.leg(legIdx);
            if (!l || l->complex) return false;
            const RouteWaypoint* end = route.waypoint(l->lastWpt);
            int startIdx = l->firstWpt;
            if (l->firstWpt == l->lastWpt) {
                startIdx = findPreviousLegEnd(route, legIdx);
            }
            const RouteWaypoint* start = route.waypoint(startIdx);
            if (!end || !end->posValid || !start || !start->posValid) return false;
            if (startIdx == l->lastWpt) return false;
            // A leg that starts on an FF757 pseudo-fix ((500), D323P ...) has
            // no start the geometry can trust: the ROUTE branch flies it as a
            // single-point leg and rebuilds the inbound from the CDI course.
            // Its geometry must not latch either.  Live ZSHC SUPA8D
            // 2026-12-02 21:2x: a rescan during the HC604 turn re-projected
            // (500) 17 NM BEYOND HC604, so leg (500) -> HC604 pointed
            // backwards; the aircraft's projection on it was "short of the
            // end" forever, and once the reader advanced to HC307 the latch
            // kept steering the finished HC604 corner with the course frozen
            // at its roll-out value - no turn at HC307 at all.
            // A synthetic start (a DER runway-end pseudo-fix re-projected from
            // the CDU remaining distance) drifts with the FMS just the same:
            // live ZSHC RWY24 2026-12-04 18:3x a rescan moved DER24 7.9 NM
            // behind the aircraft mid-corner, the drifting line still read
            // "ahead", and the latch kept steering the finished HC601 turn.
            if (placeholderIdent(start->id) || start->synthetic) return false;
            const double legLen = distanceNm(start->lat, start->lon,
                                             end->lat, end->lon);
            const double along = alongTrackNm(state.lat, state.lon,
                                              start->lat, start->lon,
                                              end->lat, end->lon);
            if (!std::isfinite(legLen) || !std::isfinite(along)) return false;
            const double remain = legLen - along;
            const double toFix = distanceNm(state.lat, state.lon,
                                            end->lat, end->lon);
            if (toFixOut) *toFixOut = toFix;
            return legLen > 0.5 && along < legLen - 0.1 && remain > 0.2 &&
                   toFix < 30.0;
        };

        auto turnAngleDeg = [&](int prevLeg, int nextLeg) {
            const RouteLeg* prev = route.leg(prevLeg);
            const RouteLeg* next = route.leg(nextLeg);
            if (!prev || !next) return 0.0;
            const RouteWaypoint* a = route.waypoint(prev->firstWpt);
            const RouteWaypoint* b = route.waypoint(prev->lastWpt);
            const RouteWaypoint* c = route.waypoint(next->lastWpt);
            if (!a || !b || !c || !a->posValid || !b->posValid || !c->posValid) {
                return 0.0;
            }
            return std::abs(normalize180(
                bearingTrue(b->lat, b->lon, c->lat, c->lon) -
                bearingTrue(a->lat, a->lon, b->lat, b->lon)));
        };

        int guideLeg = route.activeLeg;
        int guideNext = route.nextLeg;
        bool latched = false;

        if (!cfg.lnavTurnLatch) {
            latchedLeg_ = -1;
            turnHoldValid_ = false;
        }

        // RF legs do not use the sticky turn latch at all.  This is RF-only:
        // an ordinary LNAV leg keeps exactly the same latch behavior as before.
        const RouteLeg* activeLegPtr = route.leg(route.activeLeg);
        const bool activeIsRf = activeLegPtr && activeLegPtr->rfArc;
        if (activeIsRf) {
            latchedLeg_ = -1;
            turnHoldValid_ = false;
        }

        // The FF757 renumbers its LEGS list when a rescan drops already-passed
        // fixes, so a latch stored as a leg INDEX silently re-anchors to a
        // different leg.  Live ZSHC RWY24 2026-12-05 16:2x: DER24 dropped mid
        // HC307 turn, the stale index then pointed at the outbound HC307->HC306
        // leg, the corner was flown as a 43 deg straight intercept and the
        // track overshot the outbound course by 3.3 deg (HC306 repeated it).
        // Re-resolve the latched leg by its corner fix IDENT every frame so a
        // renumbering keeps the same physical corner.
        if (latchedLeg_ >= 0 && !latchedCornerId_.empty()) {
            int resolved = -1;
            for (int i = 0; i < route.legCount; ++i) {
                const RouteLeg* l = route.leg(i);
                if (!l) continue;
                const RouteWaypoint* end = route.waypoint(l->lastWpt);
                if (end && end->id == latchedCornerId_) { resolved = i; break; }
            }
            if (resolved >= 0) {
                latchedLeg_ = resolved;
                if (turnHoldValid_) turnHoldLeg_ = resolved;
            } else {
                // The corner fix itself left the route: the corner is gone.
                latchedLeg_ = -1;
                turnHoldValid_ = false;
                latchedCornerId_.clear();
            }
        }

        // Sticky latch first: keep the corner that is already being flown.
        if (cfg.lnavTurnLatch && !activeIsRf && latchedLeg_ >= 0 &&
            route.activeLeg - latchedLeg_ <= 3) {
            bool rfBetween = false;
            for (int i = latchedLeg_ + 1;
                 i <= route.activeLeg && i < route.legCount; ++i) {
                const RouteLeg* between = route.leg(i);
                if (between && between->rfArc) {
                    rfBetween = true;
                    break;
                }
            }
            if (rfBetween) {
                latchedLeg_ = -1;
                turnHoldValid_ = false;
            }
        }

        if (cfg.lnavTurnLatch && !activeIsRf && latchedLeg_ >= 0 &&
            route.activeLeg - latchedLeg_ <= 3) {
            double toFix = 0.0;
            const bool ahead = legStillAhead(latchedLeg_, &toFix);
            // The FMS sequences at its turn-anticipation point, which on a
            // fly-by corner is ON the arc - along-track is past the fix while
            // 15-20 deg of turn remain.  Releasing here dropped the corner's
            // feed-forward and handed the rest of the turn to the straight-leg
            // law, which kept a few degrees of bank past the outbound course.
            // Keep the corner until the wings are on the outbound course.
            bool turnHold = false;
            if (!ahead && turnHoldValid_ && turnHoldLeg_ == latchedLeg_) {
                const RouteLeg* holdLeg = route.leg(latchedLeg_);
                const RouteWaypoint* holdEnd =
                    holdLeg ? route.waypoint(holdLeg->lastWpt) : nullptr;
                if (holdEnd && holdEnd->posValid) {
                    turnHold = TurnHoldStillNeeded(
                        turnHoldOutboundMag_, currentTrackMag,
                        distanceNm(state.lat, state.lon, holdEnd->lat,
                                   holdEnd->lon),
                        kTurnHoldReleaseDeg,
                        std::max(kTurnHoldMaxDistNm,
                                 kTurnHoldMaxRadiusFactor * turnHoldRadiusNm_),
                        arcCompleteLast_);
                }
            }
            // An arc that finished last frame is never held again, even when
            // the FMS renumbered its LEGS list and the old fix still reads as
            // ahead: holding it would keep the old leg's base course in the
            // correction, which is exactly the NJ105 STAR loop.
            if ((ahead && !arcCompleteLast_) || turnHold) {
                guideLeg = latchedLeg_;
                guideNext = (latchedLeg_ + 1 < route.legCount) ? latchedLeg_ + 1 : -1;
                latched = true;
            } else {
                latchedLeg_ = -1;
                turnHoldValid_ = false;
            }
        } else if (latchedLeg_ >= 0 && route.activeLeg - latchedLeg_ > 3) {
            // A pilot direct-to jumped the route; drop the stale latch.
            latchedLeg_ = -1;
            turnHoldValid_ = false;
        }

        // Normal latch when the FMS has just sequenced early.  Never latch
        // onto an RF leg; RF legs bypass the latch above.
        if (!latched && !activeIsRf && cfg.lnavTurnLatch && route.activeLeg > 0 &&
            !arcCompleteLast_) {
            const int candidate = route.activeLeg - 1;
            const RouteLeg* candidateLeg = route.leg(candidate);
            const double delta = turnAngleDeg(candidate, route.activeLeg);
            double toFix = 0.0;
            if (!(candidateLeg && candidateLeg->rfArc) && delta > 5.0 &&
                delta < 120.0 && legStillAhead(candidate, &toFix)) {
                latchedLeg_ = candidate;
                const RouteWaypoint* cornerW =
                    route.waypoint(candidateLeg->lastWpt);
                latchedCornerId_ = cornerW ? cornerW->id : std::string();
                guideLeg = candidate;
                guideNext = route.activeLeg;
                latched = true;
            }
        }

        // ---- Last line of defence: never fly a leg whose start fix is still
        // ahead of the aircraft.  Everything above trusts the index the CDU
        // reader published this frame, and the FF757 renumbers its LEGS list as
        // fixes drop off it, so a single bad frame is enough to hand the
        // outbound course of a corner to an aircraft that has not reached the
        // corner yet.  Live ZSPD 16R 2026-12-03 19:5x: `base` read 3.8 (the
        // outbound) while the aircraft was still on 288, seven miles before
        // SS303, so the straight-leg law flew a 60 deg intercept, the 75 deg
        // corner was never flown and the aircraft rolled out six miles east of
        // the route - the FMS then held its page and the corner could not be
        // re-flown.  Geometry cannot be renumbered: if the leg's start fix is
        // still ahead, hold the leg before it instead.
        //
        // Only for a real corner (> 5 deg) and only onto a leg that has real
        // endpoints, so a straight join keeps sequencing as before.
        if (!latched && !activeIsRf && guideLeg > 0) {
            const RouteLeg* guardLeg = route.leg(guideLeg);
            const RouteLeg* guardPrev = route.leg(guideLeg - 1);
            const RouteWaypoint* guardStart =
                guardLeg ? route.waypoint(guardLeg->firstWpt) : nullptr;
            const RouteWaypoint* guardEnd =
                guardLeg ? route.waypoint(guardLeg->lastWpt) : nullptr;
            const bool guardUsable =
                guardLeg && guardPrev && guardStart && guardEnd &&
                guardStart->posValid && guardEnd->posValid &&
                guardLeg->firstWpt != guardLeg->lastWpt &&
                guardPrev->firstWpt != guardPrev->lastWpt &&
                !guardLeg->rfArc && !guardPrev->rfArc;
            if (guardUsable) {
                // Signed projection of the aircraft onto the leg, measured
                // from its start fix: negative = still short of that fix.
                // alongTrackNm() is unsigned, so the sign comes from the
                // bearing difference.
                const double toStart = distanceNm(
                    state.lat, state.lon, guardStart->lat, guardStart->lon);
                const double brgFromStart = bearingTrue(
                    guardStart->lat, guardStart->lon, state.lat, state.lon);
                const double brgLeg = bearingTrue(
                    guardStart->lat, guardStart->lon, guardEnd->lat,
                    guardEnd->lon);
                const double signedAlong =
                    toStart * std::cos(deg2rad(normalize180(brgFromStart - brgLeg)));
                const double guardDelta = turnAngleDeg(guideLeg - 1, guideLeg);
                if (std::isfinite(signedAlong) &&
                    signedAlong < -kLegStartAheadNm && guardDelta > 5.0) {
                    out.refusedLeg = guideLeg;
                    out.refusedStartNm = toStart;
                    guideLeg -= 1;
                    guideNext = guideLeg + 1;
                    latched = true;
                }
            }
        }

        const RouteLeg* leg = route.leg(guideLeg);

        // ===================================================================
        // RF (radius-to-fix) CODE — DO NOT MODIFY WITHOUT USER APPROVAL
        // 如使用AI工具，AI在没有用户允许的情况下，不得擅自修改(必须询问用户)。
        // This covers RF capture, centre/radius/turn/sweep, bank feed-forward,
        // lead-in and RF latch handling.  Ask the user before changing any of
        // it; do not "fix" RF behaviour on your own initiative.
        // ===================================================================

        // An RF leg becomes active many miles before its arc entry.  Tracking
        // the tangent from there commanded a course up to 50-60 deg off the
        // inbound leg (seen at ZULS: 82 deg vs the FMS course of 33 deg) and
        // produced a ~7 NM phantom cross-track plus a false NAV UNABLE RNP.
        // Take over only once the aircraft is actually on the circle, at or
        // past the entry radial, and only when the arc's entry tangent agrees
        // with the FMS course.
        // An arc this plugin has already flown to its end must never be
        // captured again.  A route re-sequencing glitch that pulled the active
        // leg back onto a finished arc used to make the aircraft turn around
        // and fly the whole circle a second time (ZULS DEP28L DUM28,
        // LS610->LS614, 2026-11-28).  Only the arc that is currently being
        // tracked can be "flown"; a leg change re-anchors the progress.
        auto rfArcFlown = [&](const RouteLeg* l) {
            return l && l->rfArc && l->rfTotalSweptDeg > 5.0 &&
                   rfLegIdx_ == guideLeg &&
                   rfProgressDeg_ >= l->rfTotalSweptDeg - 1.0;
        };

        auto rfEngaged = [&](const RouteLeg* l) {
            if (!l->rfArc || !cfg.lnavRfEnabled || l->rfTurn == 0) return false;
            if (l->rfRadiusNm < 0.3 || l->rfTotalSweptDeg < 5.0) return false;
            if (rfArcFlown(l)) return false;
            const RouteWaypoint* exitW = route.waypoint(l->lastWpt);
            if (!exitW || !exitW->posValid) return false;
            const double dir = static_cast<double>(l->rfTurn);
            const double radialNow =
                bearingTrue(l->rfCenterLat, l->rfCenterLon, state.lat, state.lon);
            const double radialErr =
                distanceNm(l->rfCenterLat, l->rfCenterLon, state.lat, state.lon) -
                l->rfRadiusNm;
            // Before capture the aircraft may be miles off the circle; once we
            // are tracking the arc, allow a wider band so a bank-limited arc
            // does not drop out every frame.
            const bool alreadyTracking =
                rfLegIdx_ == guideLeg && rfProgressDeg_ > 0.5;
            if (std::abs(radialErr) > (alreadyTracking ? 3.0 : 1.5)) return false;
            const double swept =
                normalize180(dir * (radialNow - l->rfRadialStartDeg));
            // Purely geometric gate: no FMS/CDI cross-check.  On RNP segments
            // the FF757's own route computation is unreliable, so the arc is
            // accepted from the CIFP geometry alone.
            return swept >= -1.0;
        };

        // The FF757's own LNAV cannot fly RF legs (it chains straight segments),
        // so an RF leg must never be handed back.  Before the arc entry the
        // plugin flies the inbound course to the entry fix itself, and takes
        // over the circle once the aircraft is actually on it.
        const bool rfNow = leg && rfEngaged(leg);
        int rfEntryIdx = -1;
        int rfLeadStartIdx = -1;
        bool rfLeadIn = false;
        if (leg && leg->rfArc && cfg.lnavRfEnabled && !rfNow && leg->rfTurn != 0 &&
            leg->rfEntryValid && !rfArcFlown(leg)) {
            // The CDU LEGS cache starts at the active waypoint, so an RF leg
            // may be active with its entry fix absent from the route: the entry
            // coordinates come from the CIFP row in that case.
            const int idx = leg->rfEntryWpt;
            const double dir = static_cast<double>(leg->rfTurn);
            const double swept = normalize180(
                dir * (bearingTrue(leg->rfCenterLat, leg->rfCenterLon,
                                   state.lat, state.lon) -
                       leg->rfRadialStartDeg));
            // Lead in only while still short of the entry radial; past it the
            // entry fix is behind the aircraft and steering there would turn
            // it around.
            //
            // An exit-only CIFP match (entry fix missing from the route cache)
            // can borrow an RF arc from an unrelated airport's procedure that
            // merely shares the exit ident.  Live: LS987 -> (INTC) from the
            // ZULS database ended on the enroute fix and its 145.7 deg tangent
            // was flown while the aircraft was established on the 091.6 leg,
            // creating a 12.8 NM phantom cross-track.  Require the FMS course
            // to roughly agree with the arc's entry tangent before taking over
            // in that case.  A pair match with the entry fix in the route is
            // specific enough and stays purely geometric (RNP segments).
            bool entryCourseAgrees = true;
            if (idx < 0 && cdi.valid) {
                const double tangent =
                    normalize360(leg->rfRadialStartDeg + dir * 90.0);
                const double fmsTrue =
                    trueFromMagnetic(cdi.courseMagDeg, state.magVarDeg);
                entryCourseAgrees =
                    std::abs(normalize180(tangent - fmsTrue)) <= 30.0;
            }
            if (swept < -0.5 && entryCourseAgrees) {
                rfLeadIn = true;
                rfEntryIdx = idx;
                const RouteWaypoint* prevW = route.waypoint(idx - 1);
                if (idx >= 0 && prevW && prevW->posValid) rfLeadStartIdx = idx - 1;
            }
        }

        if (!leg) {
            useRoute = false;
            out.note = "active leg missing";
        } else if (rfNow) {
            // RF constant-radius-to-fix arc (geometry resolved from CIFP).
            // The reference path is the circle itself: steer the tangent at
            // the current radial plus a small correction that pulls the
            // aircraft back onto the circle, instead of the FF757's polygonal
            // approximation of the same leg.
            const RouteWaypoint* exitW = route.waypoint(leg->lastWpt);
            if (!exitW || !exitW->posValid) {
                useRoute = false;
                complexLeg = true;
                out.note = "RF arc exit waypoint missing; passing through";
            } else {
                const double dir = static_cast<double>(leg->rfTurn);
                const double total = leg->rfTotalSweptDeg;
                const double radialNow =
                    bearingTrue(leg->rfCenterLat, leg->rfCenterLon,
                                state.lat, state.lon);

                // Progress is unwrapped incrementally so arcs beyond 180 deg
                // cannot wrap; a leg change or an implausible radial jump
                // (route rescan) re-anchors the unwrap at the entry radial.
                const double step =
                    normalize180(dir * (radialNow - rfLastRadialDeg_));
                if (guideLeg != rfLegIdx_ || std::abs(step) > 10.0) {
                    rfLegIdx_ = guideLeg;
                    rfProgressDeg_ = clampd(
                        normalize180(dir * (radialNow - leg->rfRadialStartDeg)),
                        0.0, total);
                } else {
                    rfProgressDeg_ =
                        clampd(rfProgressDeg_ + step, 0.0, total);
                }
                rfLastRadialDeg_ = radialNow;

                const double remaining = total - rfProgressDeg_;
                const double v = state.gsKts * kMpsPerKt;
                const double reqBank = rad2deg(std::atan2(
                    v * v, 9.80665 * leg->rfRadiusNm * kMetersPerNm));

                // Roll-out lead.  A fixed 4 deg is far too short: the FF757
                // needs ~15 s to take 27 deg of bank off (bar 3 deg/s, wings
                // 0.2 deg/s per degree of gap), which at 235 kt is 25 deg of
                // arc.  Live 12-04 17:0x the wings were still at +27 deg when
                // the 130 deg arc ended, the aircraft rolled 18 deg past the
                // outbound course and started the 18 deg reverse arc 0.5 NM
                // off (xtk 0.52 -> 0.78).  Time the unload so the wings
                // arrive level on the exit tangent; skip it when the next leg
                // keeps turning the same way, because a continuous multi-leg
                // arc must not be unloaded in the middle.
                const RouteLeg* after = route.leg(guideNext);
                const bool nextKeepsTurning =
                    after && after->rfArc && after->rfTurn == leg->rfTurn &&
                    after->rfTurn != 0;
                double rolloutLead = 0.0;
                if (!nextKeepsTurning) {
                    const double omega = ArcTurnRateDegPerSec(
                        state.gsKts, leg->rfRadiusNm);
                    const double rollRate = FdTurnEffectiveRollRateDegPerSec(
                        cfg.lnavBankRateDegPerSec, cfg.lnavTurnFdMaxLeadDeg);
                    rolloutLead =
                        std::min(omega * reqBank / std::max(rollRate, 0.5),
                                 total * 0.45);
                }
                // 1 outside the window, 0 on the exit tangent: the bank
                // feed-forward is unloaded at the rate the wings can follow.
                const double bankHold =
                    (rolloutLead > 0.25 && remaining < rolloutLead)
                        ? clampd(remaining / rolloutLead, 0.0, 1.0)
                        : 1.0;

                // Positive = outside the circle.
                const double radialErr =
                    distanceNm(leg->rfCenterLat, leg->rfCenterLon,
                               state.lat, state.lon) -
                    leg->rfRadiusNm;

                // Tangent at the aircraft's own radial; the target is this
                // rotated by the radial correction below.
                const double tangentTrue =
                    normalize360(radialNow + dir * 90.0);
                out.arcTangentMagDeg =
                    magneticFromTrue(tangentTrue, state.magVarDeg);
                out.arcTangentValid = true;

                double desiredTrue = 0.0;
                if (remaining <= rolloutLead) {
                    // Roll-out: freeze on the outbound tangent so the AP
                    // levels the wings on the next course instead of
                    // overshooting through it.
                    desiredTrue =
                        normalize360(leg->rfRadialEndDeg + dir * 90.0);
                    turnProgress = 1.0;
                } else {
                    const double corr = clampd(
                        rad2deg(std::atan2(radialErr, 1.0)), -30.0, 30.0);
                    desiredTrue = normalize360(tangentTrue + dir * corr);
                    turnProgress = clampd(
                        rfProgressDeg_ /
                            std::max(1e-6, total - rolloutLead),
                        0.0, 1.0);
                }

                // Distance to go along the arc, not the chord.
                routeDist = leg->rfRadiusNm * deg2rad(std::max(0.0, remaining));
                routeXtkRight = -dir * radialErr;  // route convention
                routeCourseMag = magneticFromTrue(
                    normalize360(leg->rfRadialStartDeg + dir * 90.0),
                    state.magVarDeg);

                updateRnp(cfg, std::abs(radialErr),
                          DistanceToDestination(route, leg->lastWpt, routeDist),
                          out);

                double desiredMag =
                    magneticFromTrue(desiredTrue, state.magVarDeg);
                desiredMag =
                    clampCourseError(desiredMag, currentTrackMag, maxError);

                out.active = true;
                out.routeBased = true;
                out.cdiFallback = false;
                out.activeWpt = leg->lastWpt;
                out.activeLeg = guideLeg;
                out.nextLeg = guideNext;
                out.xtkNm = routeXtkRight;
                out.distanceNm = routeDist;
                out.baseCourseMagDeg = routeCourseMag;
                out.desiredCourseMagDeg = desiredMag;
                out.correctionDeg = normalize180(desiredMag - routeCourseMag);
                out.rollCorrectionDeg =
                    clampd(cfg.lnavRollGain * out.correctionDeg,
                           -cfg.lnavMaxRollCorrectionDeg,
                           cfg.lnavMaxRollCorrectionDeg);
                out.turnProgress = turnProgress;
                out.source = "RF ARC";
                lastTurnActive_ = true;

                // Publish the arc's own geometry to the bank law.  The fly-by
                // branch fills these (turnRadialErrNm, turnArcDeg, ...) but the
                // RF branch only set turnBankDeg, so on an RF leg the radial
                // term of the arc law was fed a hard 0.00 NM: the wings sat on
                // the nominal-radius bank and any offset at roll-in was never
                // corrected.  Live 12-03 22:0x, LS614->LS819 (R 14.1, 24 deg):
                // entering from a 90 deg left turn the aircraft drifted 0.9 NM
                // outside while the wings rolled, `rerr=+0.00 arc=0.0 tot=0.0`
                // on every frame, xtk grew -0.56 -> -0.89 NM and the commanded
                // bank stayed at the 7 deg the nominal radius needs instead of
                // steepening.  Same convention as the fly-by arc: + = outside.
                out.turnRadialErrNm = radialErr;
                out.turnArcDeg = rfProgressDeg_;
                out.turnArcTotalDeg = total;
                out.turnRemainNm = routeDist;
                out.turnRadiusNm = leg->rfRadiusNm;

                // Bank the published radius needs, unloaded over the roll-out
                // window so the wings arrive level on the exit tangent.
                out.turnBankDeg = dir * reqBank * bankHold;
                out.turnBankValid = true;
                char note[180];
                std::snprintf(
                    note, sizeof(note),
                    "RF arc R=%.2f nm %s, %.0f deg to go, needs %.0f deg bank%s",
                    leg->rfRadiusNm, leg->rfTurn > 0 ? "R" : "L", remaining,
                    reqBank,
                    reqBank > cfg.lnavMaxBankDeg ? " (exceeds bank limit)" : "");
                out.note = note;
            }
        } else if (leg->complex && !rfLeadIn) {
            // Arcs / holds / procedure turns need the full leg geometry.  An
            // RF leg is handled above (arc, or plugin-owned lead-in), so only
            // a genuinely uncapturable arc falls through to the FF757 here.
            useRoute = false;
            complexLeg = true;
            if (leg->hold) {
                const RouteWaypoint* w = route.waypoint(leg->lastWpt);
                out.source = "HOLD PASS";
                out.note = "HOLD at ";
                out.note += (w && !w->id.empty()) ? w->id : "fix";
                out.note += ": FF757 owns the hold";
            } else {
                out.note = leg->rfArc
                               ? "RF arc not captured yet; passing through"
                               : "active leg is a multi-point leg; passing through";
            }
        } else {
            // RF lead-in tracks the inbound course to the arc entry fix; a
            // normal leg uses its own endpoints.
            int endIdx = rfLeadIn ? rfEntryIdx : leg->lastWpt;
            int startIdx = rfLeadIn ? (rfLeadStartIdx >= 0 ? rfLeadStartIdx : rfEntryIdx)
                                    : leg->firstWpt;

            // A one-waypoint leg's course is defined by the previous fix.
            if (leg->firstWpt == leg->lastWpt && !rfLeadIn) {
                startIdx = findPreviousLegEnd(route, guideLeg);
            }

            // An RF lead-in targets the arc entry fix even when that fix is not
            // in the route snapshot (CDU LEGS starts at the active waypoint).
            RouteWaypoint entryFallback;
            const RouteWaypoint* end = nullptr;
            if (rfLeadIn && rfEntryIdx < 0) {
                entryFallback.id = leg->rfEntryId;
                entryFallback.lat = leg->rfEntryLat;
                entryFallback.lon = leg->rfEntryLon;
                entryFallback.posValid = true;
                end = &entryFallback;
            } else {
                end = route.waypoint(endIdx);
            }
            if (!end || !end->posValid) {
                useRoute = false;
                out.note = "active waypoint missing";
            } else {
                const double dist = distanceNm(state.lat, state.lon, end->lat, end->lon);

                double startLat = state.lat;
                double startLon = state.lon;
                bool syntheticInbound = false;
                const RouteWaypoint* start = route.waypoint(startIdx);
                // A leg shorter than kMinLegNm has no usable bearing: its two
                // fixes are the same point to within GPS noise (runway-end
                // fixes).  Treat it like a missing start so the line is rebuilt
                // from the CDI course, not from a 0.03 NM arrow.  A synthetic
                // start is re-projected from the CDU remaining distance and
                // drifts with the FMS, so even a long leg's bearing is not
                // trustworthy: live ZSHC RWY24 2026-12-04 18:3x DER24 jumped
                // 7.9 NM mid-corner and flipped the held 89.8 deg left turn
                // into a 107.6 deg right turn (NAV UNABLE RNP, ANP 2.09).
                const double legLenNm =
                    (start && start->posValid)
                        ? distanceNm(start->lat, start->lon, end->lat, end->lon)
                        : 0.0;
                if (start && startIdx != endIdx && start->posValid &&
                    !placeholderIdent(start->id) && !start->synthetic &&
                    legLenNm >= kMinLegNm) {
                    startLat = start->lat;
                    startLon = start->lon;
                } else if (rfLeadIn) {
                    // No start fix available: build the inbound line from the
                    // arc's own entry tangent (radial +/- 90 deg).  This keeps
                    // the lead-in independent of the FF757 route.
                    const double dir = static_cast<double>(leg->rfTurn);
                    const double tangent =
                        normalize360(leg->rfRadialStartDeg + dir * 90.0);
                    const double behind = std::max(dist + 10.0, 20.0);
                    destinationPoint(end->lat, end->lon,
                                     normalize360(tangent + 180.0), behind,
                                     startLat, startLon);
                } else if (cdi.valid && cdi.distanceNm >= 0.1) {
                    // The CDU LEGS cache starts at the active waypoint, so the
                    // inbound fix is missing.  Reconstruct the inbound course
                    // line from the FF757 desired track through the active
                    // waypoint, then compute cross-track from the route
                    // geometry instead of falling back to CDI dots.
                    //
                    // Filtered by SyntheticInboundCourse: the FMS steps its
                    // course to the next leg at its turn-initiation point and
                    // must not rotate this line under a fly-by arc that has
                    // already started at the fix.
                    const double cdiCourseTrue =
                        trueFromMagnetic(cdi.courseMagDeg, state.magVarDeg);
                    const double courseTrueFromCdi =
                        synthCourse_.update(guideLeg, cdiCourseTrue);
                    const double behind = std::max(dist + 10.0, 20.0);
                    destinationPoint(end->lat, end->lon,
                                     normalize360(courseTrueFromCdi + 180.0), behind,
                                     startLat, startLon);
                    syntheticInbound = true;
                }

                double courseTrue = bearingTrue(startLat, startLon, end->lat, end->lon);
                double courseMag = magneticFromTrue(courseTrue, state.magVarDeg);

                double xtk = crossTrackNm(state.lat, state.lon,
                                          startLat, startLon,
                                          end->lat, end->lon);
                bool courseFromCdi = false;

                // A synthetic inbound line is rebuilt from the CDI course seen
                // when the leg started, so a tiny course difference leaves a
                // steady cross-track against the FMS (live: a constant ~0.4 NM
                // offset while the CDI showed a different sign).  On these legs
                // trust the CDI cross-track directly so both references agree;
                // the route geometry still supplies course and turn
                // anticipation.
                //
                // Only while the CDI is still on THIS leg.  The FMS sequences
                // at its turn-initiation point; from then on the CDI deviation
                // is measured from the NEXT leg's line.  Taken raw it read
                // -2.15 NM with the aircraft on its inbound 1.7 NM before HC604
                // (live ZSHC SUPA8D 2026-12-02 21:2x): the planned circle
                // jumped 2 NM, the desired course slewed 2 deg/s to the
                // roll-out clamp at 25 deg bank and ANP read 3.24.  The
                // synthetic course is frozen through the corner, so a CDI
                // course that no longer matches it means the CDI has moved on.
                if (syntheticInbound && cdi.valid && cdi.xtkValid) {
                    const double cdiCourseTrue =
                        trueFromMagnetic(cdi.courseMagDeg, state.magVarDeg);
                    if (std::abs(normalize180(cdiCourseTrue - courseTrue)) <= 10.0) {
                        xtk = -(cdi.signIsCorrection ? cdi.xtkNm
                                                     : cdiSign_ * cdi.xtkNm);
                    }
                }

                // Corner window: a turn at the active fix makes the FMS CDI
                // course and distance jump while the aircraft is still on the
                // inbound side, and the sustained-disagreement check used to
                // drop the whole leg to GPS CDI exactly when the fly-by arc
                // needed to run (live: bank fell abruptly right after the fix,
                // turn progress stayed 0 and 14 frames went to CDI).  Inside
                // this window the route is trusted and the CDI checks are
                // skipped.
                bool cornerWindow = false;
                {
                    const RouteLeg* nxt = route.leg(guideNext);
                    const RouteWaypoint* nEnd =
                        (nxt && !nxt->complex) ? route.waypoint(nxt->lastWpt)
                                               : nullptr;
                    // A pseudo-fix end/destination is moving or synthetic; it
                    // must not open the CDI bypass window.  Live ZGSZ 33: the
                    // phantom (INTC) end made the window compare 155 deg with
                    // 336 deg on every frame, so the reversed course was
                    // trusted until the aircraft had already rolled off final.
                    if (nEnd && nEnd->posValid && nxt->lastWpt != endIdx &&
                        !placeholderIdent(end->id) &&
                        !placeholderIdent(nEnd->id)) {
                        const double nextCourse =
                            bearingTrue(end->lat, end->lon, nEnd->lat, nEnd->lon);
                        const double delta =
                            std::abs(normalize180(nextCourse - courseTrue));
                        if (delta > 5.0 && dist < 20.0) cornerWindow = true;
                    }
                }

                // The FF757's route computation is unreliable on RNP segments,
                // so an RF lead-in is driven purely by CIFP geometry: no course
                // anchoring and no CDI validation.
                if (cdi.valid && !rfLeadIn && !cornerWindow) {
                    const double dCourse = normalize180(courseMag - cdi.courseMagDeg);
                    const double absCourse = std::abs(dCourse);
                    const double tolerance = std::max(10.0, cdi.distanceNm * 0.5);
                    const bool distAgrees = std::abs(dist - cdi.distanceNm) <= tolerance;

                    if (absCourse > 25.0) {
                        // Only a sustained disagreement falls back to CDI; a
                        // single frame (rescan, sequencing, lagging FMS course)
                        // must not take the route away.  With the CDI fallback
                        // disabled the parsed route always wins: a flipped FMS
                        // course must not replace it and hand the aircraft back
                        // to the native AP chasing that course.
                        if (cfg.lnavAllowCdiFallback &&
                            ++cdiCourseRejectCount_ >= 40) {
                            useRoute = false;
                            out.note = "route course disagrees with CDI (sustained)";
                        } else {
                            out.note = "route course differs from CDI; holding route";
                        }
                    } else {
                        cdiCourseRejectCount_ = 0;
                        if (!distAgrees) {
                            if (cfg.lnavAllowCdiFallback &&
                                ++cdiDistRejectCount_ >= 40) {
                                useRoute = false;
                                out.note = "route distance disagrees with CDI (sustained)";
                            } else {
                                out.note = "route distance differs from CDI; holding route";
                            }
                        } else {
                            cdiDistRejectCount_ = 0;
                            // Anchor the course line on the FMS course only for
                            // small differences.  A large one means the FMS is
                            // on another leg or procedure, and its value must
                            // not override our own geometry.
                            if (absCourse > 0.15 && absCourse <= 8.0 && !syntheticInbound) {
                                // One degree of course difference over a 60 NM
                                // leg is a ~1 NM phantom cross-track, which
                                // used to command a 20 deg intercept at 400 kt.
                                courseMag = cdi.courseMagDeg;
                                courseTrue = trueFromMagnetic(courseMag, state.magVarDeg);
                                courseFromCdi = true;

                                // Long legs: the FMS CDI course is the LOCAL
                                // great-circle track at the aircraft while the
                                // route course is the leg's initial bearing.
                                // Rebuilding the line from the local course
                                // rotates the leg by its convergence (0.4 deg
                                // over 130 NM is ~1 NM) and produced a persistent
                                // 1.12-1.36 NM offset in ROUTE mode while the CDI
                                // showed ~0.05 NM.  Trust the FMS cross-track
                                // directly on these legs; the route geometry
                                // still supplies the course and turn anticipation.
                                const double cdiCorrectionNm =
                                    cdi.signIsCorrection ? cdi.xtkNm
                                                         : cdiSign_ * cdi.xtkNm;
                                if (dist > 30.0 && cdi.xtkValid) {
                                    xtk = -cdiCorrectionNm;
                                } else {
                                    const double behind = std::max(dist + 10.0, 20.0);
                                    destinationPoint(end->lat, end->lon,
                                                     normalize360(courseTrue + 180.0),
                                                     behind, startLat, startLon);
                                    xtk = crossTrackNm(state.lat, state.lon,
                                                       startLat, startLon,
                                                       end->lat, end->lon);
                                }
                            }
                        }
                    }
                }

                if (useRoute) {
                    routeXtkRight = xtk;
                    routeDist = dist;
                    routeCourseMag = courseMag;

                    // Calibrate the CDI dot sign while the route is trusted.
                    if (cdi.valid && !cdi.signIsCorrection &&
                        std::abs(xtk) > 0.05 && std::abs(cdi.xtkNm) > 0.05) {
                        double routeCorrection = -xtk;   // positive = turn right
                        double cdiCorrection = cdiSign_ * cdi.xtkNm;
                        if (routeCorrection * cdiCorrection < 0.0) {
                            if (++cdiDisagreeCount_ >= 5) {
                                cdiSign_ = -cdiSign_;
                                cdiDisagreeCount_ = 0;
                                cdiSignVerified_ = true;
                            }
                        } else {
                            cdiDisagreeCount_ = 0;
                            // A real route cross-track (> 0.15 NM) that agrees
                            // with the CDI settles the sign.  Freeze it: the
                            // FD-roll bootstrap in the CDI branch misreads a
                            // recovery turn as a sign change.
                            if (std::abs(xtk) > 0.15) cdiSignVerified_ = true;
                        }
                    }

                    // --- RNP / ANP monitoring (Boeing 777 FMC logic) ---
                    // Shared with the RF arc branch: phase RNP selection, ANP
                    // low-pass and the hysteresis NAV UNABLE RNP alert.  The
                    // monitor is fed AFTER the turn-anticipation block so the
                    // lateral error is measured against the path being flown
                    // (inbound line -> planned arc -> outbound line), not
                    // against the inbound extension while the aircraft is
                    // legitimately turning off it.  Live ZSHC SUPA8D
                    // 2026-11-29: a 90 deg fly-by at R 4.46 NM reads |xtk| 2.1
                    // -> 2.8 NM against the inbound extension with the
                    // aircraft exactly on its planned circle, which raised
                    // three false NAV UNABLE RNP alerts.
                    double anpAbsErrNm = std::abs(xtk);
                    double anpOutboundXtkNm = 0.0;
                    bool anpOnOutbound = false;

                    const RouteLeg* next = route.leg(guideNext);
                    double nextCourseTrue = courseTrue;
                    bool haveNext = false;
                    const RouteWaypoint* nextEnd = nullptr;

                    // An RF leg is tangent to the inbound at its entry fix, so
                    // there is no fly-by corner to anticipate.  The chord to the
                    // arc's exit would otherwise read as a phantom turn (live
                    // 2026-12-15 LS983->LS985: 37.7 deg "corner" on a tangent
                    // entry, 22 deg of bank 1.7 NM early, then -25 deg to recover
                    // from 1.5 NM inside the R=12 arc).  The plugin sequences at
                    // the entry fix and the RF branch (or its lead-in) takes over
                    // there, exactly like rfLeadIn above.
                    if (next && !next->complex && !next->rfArc &&
                        !placeholderIdent(end->id)) {
                        nextEnd = route.waypoint(next->lastWpt);
                        if (nextEnd && nextEnd->posValid && next->lastWpt != endIdx &&
                            !placeholderIdent(nextEnd->id)) {
                            nextCourseTrue = bearingTrue(end->lat, end->lon,
                                                         nextEnd->lat, nextEnd->lon);
                            haveNext = true;
                        }
                    }
                    // A fix is behind the aircraft when its bearing has flipped
                    // past 90 deg from the inbound course.  Direction-based, so
                    // it also works for a synthetic inbound leg.
                    const bool pastFix =
                        std::abs(normalize180(
                            bearingTrue(state.lat, state.lon, end->lat, end->lon) -
                            courseTrue)) > 90.0;

                    double desiredTrue = courseTrue;

                    // Boeing course capture: well off the track, command a
                    // constant intercept (default 30 deg) back to the course
                    // line; close to the track, home direct to the fix
                    // (allowed up to 45 deg).  The hand-over is smooth and the
                    // homing angle decays as the offset closes, so the capture
                    // never snaps and never commands a long-range S-turn.
                    // Straight-leg cross-track safety net (see
                    // kXtkNetEngageNm).  A turn makes the cross-track against
                    // the leg being left grow by design, so the net is dropped
                    // while one is being flown; `lastTurnActive_` is one frame
                    // old and that frame is covered by the intercept gate at
                    // the end of this block.
                    if (!useRoute || rfLeadIn || lastTurnActive_) {
                        xtkNetHeld_ = false;
                    } else {
                        xtkNetHeld_ = UpdateXtkNet(xtkNetHeld_, xtk);
                    }
                    out.xtkSafetyNetActive = xtkNetHeld_;

                    auto legIntercept = [&](double legXtk, double legDist) {
                        legXtk = ControlXtkNm(
                            legXtk, cfg.lnavXtkControlEnable > 0.0,
                            xtkNetHeld_);
                        const double ax = std::abs(legXtk);
                        // Direct-to-fix geometry: when the offset is small the
                        // course that reaches the fix differs from the leg
                        // course by atan(xtk / distance-to-fix), so the
                        // correction decays as the aircraft closes on the fix
                        // instead of holding a fixed angle.  A short distance
                        // floor only guards the divide near the fix.
                        const double homing = rad2deg(
                            std::atan2(ax, std::max(legDist, 0.3)));
                        const double nearAng =
                            std::min(homing, cfg.lnavDirectInterceptDeg);
                        const double farAng = cfg.lnavMaxInterceptDeg;
                        // Hand over to the constant capture angle only when the
                        // aircraft really is off the course line.  The old
                        // blend (ax / 2.5) already commanded ~21 deg for a
                        // 1.2 NM offset 50 NM from the fix, which at 400 kt
                        // swung the aircraft through a needless S-turn.
                        const double blend = std::max(0.1, cfg.lnavXtkBlendNm);
                        const double t =
                            smoothstep01((ax - 0.8 * blend) / (0.4 * blend));
                        const double ang = nearAng + (farAng - nearAng) * t;
                        return clampd(ang, 0.0, 60.0) *
                               (legXtk >= 0.0 ? 1.0 : -1.0);
                    };
                    double interceptDeg = legIntercept(xtk, dist);

                    // Carry the intercept through the sequencing instant: the
                    // homing angle collapses when dist jumps to the next leg
                    // length, which reads as an abrupt reduction in turn.  Carry
                    // the previous magnitude for at most 3 s (60 frames at
                    // 20 Hz), decayed linearly, and only while the aircraft is
                    // still off the new course; the state is keyed to a single
                    // leg change so legs cannot contaminate each other.
                    if (lastGuideLeg_ >= 0 && guideLeg != lastGuideLeg_) {
                        cornerCarryDeg_ = std::abs(lastInterceptDeg_);
                        cornerCarryFrames_ = 60;
                    }
                    lastGuideLeg_ = guideLeg;
                    if (cornerCarryFrames_ > 0 && std::abs(xtk) > 0.3) {
                        const double carry =
                            cornerCarryDeg_ * cornerCarryFrames_ / 60.0;
                        if (std::abs(interceptDeg) < carry) {
                            interceptDeg = (xtk >= 0.0 ? -1.0 : 1.0) * carry;
                        }
                        --cornerCarryFrames_;
                    } else {
                        cornerCarryFrames_ = 0;
                    }
                    lastInterceptDeg_ = interceptDeg;

                    // No fly-by anticipation during an RF lead-in: the arc is
                    // tangent to the inbound course, so the turn starts exactly
                    // at the entry and the arc itself handles it.
                    if (haveNext && !rfLeadIn) {
                        const double delta = normalize180(nextCourseTrue - courseTrue);
                        if (std::abs(delta) > 3.0 && std::abs(delta) < 120.0) {
                            const double absDelta = std::abs(delta);
                            const double sign = delta > 0.0 ? 1.0 : -1.0;

                            // Fly-by geometry as used by the 757/767 FMC family:
                            // a steady arc of radius R (groundspeed at the bank
                            // limit) is tangent to both legs.  Its tangent points
                            // sit R*tan(delta/2) before the fix on each leg, and
                            // the centre is R inside the inbound course measured
                            // from that tangent point.
                            //
                            // The centre used to be placed R inside the *fix*
                            // instead.  That circle is tangent to the inbound leg
                            // at the fix, so the aircraft reached the end of the
                            // arc while still `tangent` miles short, LNAV rolled
                            // out immediately and the corner was cut.
                            //
                            // The lead factor scales the RADIUS, not just the
                            // tangent distance: a wider arc (shallower bank)
                            // starts earlier at factor * t0 yet stays tangent to
                            // both legs, so roll-out has zero built-in cross-track.
                            // Scaling only the tangent distance moved the centre
                            // off the outbound tangent and ended the arc inside
                            // the new course, forcing an intercept over-correction
                            // after every corner.
                            const double radius =
                                turnRadiusNm(state.gsKts,
                                             flyByBankDeg(cfg, state.gsKts)) *
                                cfg.lnavTurnLeadFactor;
                            const double tangent =
                                clampd(radius * std::tan(deg2rad(absDelta * 0.5)),
                                       0.3, 20.0);

                            double tLat = 0.0, tLon = 0.0, cLat = 0.0, cLon = 0.0;
                            destinationPoint(end->lat, end->lon,
                                             normalize360(courseTrue + 180.0),
                                             tangent, tLat, tLon);
                            destinationPoint(tLat, tLon,
                                             normalize360(courseTrue + sign * 90.0),
                                             radius, cLat, cLon);

                            // Arc progress is the bearing seen from the centre.
                            // Chord/straight distance is not a position measure
                            // once the aircraft is off the circle: with a lateral
                            // offset it reads as "half the turn already done" at
                            // the tangent point.
                            const double radialStart =
                                normalize360(courseTrue - sign * 90.0);
                            const double radialNow =
                                bearingTrue(cLat, cLon, state.lat, state.lon);

                            // Radial error against the planned fly-by circle
                            // (+ = outside).  A tangent-only command is open
                            // loop: when the aircraft banks less than the
                            // assumed fly-by bank it falls outside the circle;
                            // with the tangent alone the LNAV bank then stays
                            // shallow and the turn overshoots the outbound
                            // course.  asin(error / radius) turns the distance
                            // off the circle into an extra (or reduced) turn
                            // angle, which raises the commanded bank until the
                            // aircraft is back on the planned path.
                            const double radialErr =
                                distanceNm(cLat, cLon, state.lat, state.lon) - radius;
                            const double radialCorrDeg = clampd(
                                1.5 * rad2deg(std::asin(clampd(
                                    radialErr / std::max(radius, 0.2), -1.0, 1.0))),
                                -25.0, 25.0);

                            // Remaining distance along the leg (not the straight
                            // line to the fix) so a lateral offset cannot start
                            // the turn early.
                            const double legLength =
                                distanceNm(startLat, startLon, end->lat, end->lon);
                            const double remainAlong =
                                legLength - alongTrackNm(state.lat, state.lon,
                                                         startLat, startLon,
                                                         end->lat, end->lon);
                            // FD-led turn: the zone opens before the tangent
                            // point so the bank is established when the
                            // aircraft reaches the circle.  The base lead
                            // covers rolling from level to the arc bank at the
                            // lead-limited roll rate plus the AP lag (12 s left
                            // the wings at -2.8 deg at the tangent point of the
                            // 89.8 deg HC601 turn, live 12-05 21:5x: the arc
                            // bulged outside, bankCmd pinned at 25 for the whole
                            // arc and the ND trend line stood off the magenta
                            // path).  Entering the
                            // zone with OPPOSITE bank (residual intercept or a
                            // transient command) must first unwind that bank at
                            // the lead-limited roll rate, or the aircraft
                            // crosses the tangent point still rolling and
                            // bulges outside the planned arc; the radial loop
                            // then pins at the bank limit and never recovers
                            // (live 12-05 17:0x NINAS: bank -15 at zone entry,
                            // rerr +0.84 NM, bankCmd 25 for the whole arc, ND
                            // trend line outside the magenta arc).  Extend the
                            // lead by that reversal time; same-sign entries
                            // keep the tuned lead unchanged.
                            double leadSec = FdTurnRollInLeadSec(
                                cfg.lnavTurnFdRollInLeadSec,
                                flyByBankDeg(cfg, state.gsKts) *
                                    FdTurnArcBankScale(absDelta),
                                FdTurnEffectiveRollRateDegPerSec(
                                    cfg.lnavBankRateDegPerSec,
                                    cfg.lnavTurnFdMaxLeadDeg),
                                cfg.lnavTurnFdRollInLagSec);
                            double reversalLeadSec = 0.0;
                            if (cfg.lnavTurnMode > 0.0 &&
                                sign * state.bankDeg < 0.0) {
                                const double rollRate =
                                    FdTurnEffectiveRollRateDegPerSec(
                                        cfg.lnavBankRateDegPerSec,
                                        cfg.lnavTurnFdMaxLeadDeg);
                                reversalLeadSec =
                                    (flyByBankDeg(cfg, state.gsKts) *
                                         FdTurnArcBankScale(absDelta) +
                                     std::abs(state.bankDeg)) / rollRate;
                                leadSec = std::max(leadSec, reversalLeadSec);
                            }
                            // A shallow corner's tangent is shorter than the
                            // time needed to roll to the arc bank, so the full
                            // roll-in lead puts the aircraft into the turn
                            // before the tangent (live PD302 2026-12-10: a
                            // 29.8 deg corner opened at 2.1 NM, track was
                            // already 14 deg into the turn at the 0.7 NM
                            // tangent).  Cap the NOMINAL lead at the tangent
                            // distance.  A reversal still keeps its own lead,
                            // and the intercept extension below starts from the
                            // capped base so a large entry error can still open
                            // the window.  Corners above kShallowTurnMaxDeltaDeg
                            // keep the full lead: their tangent is longer than
                            // the roll-in and must not be shortened.
                            double interceptBaseSec =
                                cfg.lnavTurnFdRollInLeadSec;
                            if (cfg.lnavTurnMode > 0.0 &&
                                absDelta <= kShallowTurnMaxDeltaDeg &&
                                cfg.lnavTurnShallowLeadFactor > 0.0) {
                                const double gsNmPerSec = std::max(
                                    state.gsKts * kMpsPerKt / kMetersPerNm,
                                    1.0e-3);
                                const double capSec =
                                    tangent / gsNmPerSec *
                                    cfg.lnavTurnShallowLeadFactor;
                                if (capSec > 0.0 && capSec < leadSec) {
                                    leadSec =
                                        std::max(reversalLeadSec, capSec);
                                    interceptBaseSec =
                                        std::min(interceptBaseSec, leadSec);
                                }
                            }
                            // An entry still intercepting the inbound line
                            // needs the lead window to cover the intercept
                            // closure as well, or the schedule-only lead bank
                            // lets the aircraft cross the line after the
                            // tangent point (live 12-06 NINAS: xtk +0.09 and
                            // 8 deg outward drift at entry, rerr +0.66 by arc
                            // end).  max() not += so the extension does not
                            // shrink frame-by-frame as the error closes; the
                            // total is capped at twice the base lead so a
                            // short leg cannot open its zone miles early.
                            const double interceptSec = FdTurnInterceptLeadSec(
                                normalize180(courseTrue - state.trackTrueDeg),
                                sign,
                                ArcTurnRateDegPerSec(state.gsKts, radius),
                                interceptBaseSec);
                            leadSec = std::max(
                                leadSec,
                                std::min(interceptBaseSec + interceptSec,
                                         2.0 * interceptBaseSec));
                            const double leadNm = cfg.lnavTurnMode > 0.0
                                ? state.gsKts * kMpsPerKt * leadSec /
                                      kMetersPerNm
                                : 0.0;
                            // A corner can only be flown while the aircraft is
                            // near its arc.  "Fix behind the wing" alone is not
                            // enough: after an abandoned corner (a wide or early
                            // turn, or a sequencing slip) the aircraft sits
                            // miles outside the planned circle, and re-arming
                            // the arc there pinned `turnProgress` at 1.0 while
                            // the aircraft flew away (live ZSPD 16R 2026-12-03
                            // 19:5x: arc 75.2/75.2, `dist` growing 5.4 -> 6.0
                            // NM, no release).  Fly the straight-leg intercept
                            // instead - it can actually get back to the line.
                            const double arcTolNm = std::max(2.0, 0.35 * radius);
                            const bool nearArc = std::abs(radialErr) <= arcTolNm;
                            const bool onArcZone = nearArc &&
                                (pastFix || remainAlong <= tangent + leadNm + 0.1);
                            out.turnRemainNm = remainAlong;
                            out.turnTangentNm = tangent;
                            out.turnZone = onArcZone ? 1 : 0;

                            if (onArcZone) {
                                // A synthetic inbound is frozen for the rest
                                // of this leg once the corner has begun: the
                                // FMS sequencing step arrives right here.
                                if (syntheticInbound) synthCourse_.freeze();
                                const double signedArcRaw = normalize180(
                                    sign * (radialNow - radialStart));
                                const double arcAngle = clampd(
                                    signedArcRaw, 0.0, absDelta);
                                out.turnArcDeg = arcAngle;
                                // ANP reference: once the arc has started the
                                // planned circle is the path, exactly as on an
                                // RF arc (+ = outside, so abs() is the error).
                                if (arcAngle > 0.0) {
                                    anpAbsErrNm = std::abs(radialErr);
                                }
                                const double v = state.gsKts * kMpsPerKt;
                                // Shallow corners do not get the full planned
                                // bank: a 3 deg course change banked 19 deg in
                                // the live 2026-12-03 flight and swung 7 deg
                                // past the outbound course (see
                                // FdTurnArcBankScale in guidance.h).
                                const double arcBankDeg = sign * rad2deg(std::atan2(
                                    v * v, 9.80665 * radius * kMetersPerNm)) *
                                    FdTurnArcBankScale(absDelta);

                                if (cfg.lnavTurnMode > 0.0) {
                                    // FD-led path turn: the reference is the
                                    // arc tangent for the whole arc except a
                                    // roll-out window at the end, where it is
                                    // the outbound course.  The curvature
                                    // feed-forward fades in/out (weight in
                                    // turnFeedForwardWeight) instead of
                                    // stepping in at zone entry.  The arc
                                    // angle is signed: negative in the lead
                                    // window before the tangent point, where
                                    // the reference is still the inbound
                                    // course and only the feed-forward grows.
                                    const double omega = ArcTurnRateDegPerSec(
                                        state.gsKts, radius);
                                    const double leadDeg = FdTurnRollInLeadDeg(
                                        omega, leadSec);
                                    const double signedArc = clampd(
                                        signedArcRaw, -leadDeg - 10.0, absDelta);
                                    // Ramp the weight over the lead window minus
                                    // the AP lag, so the bar holds the full arc
                                    // bank for the last lagSec and the wings
                                    // arrive at the tangent point banked.
                                    const double rollInDeg = FdTurnRollInDeg(
                                        omega,
                                        std::max(cfg.lnavTurnFdRollInSec,
                                                 leadSec -
                                                     cfg.lnavTurnFdRollInLagSec),
                                        absDelta);
                                    // Roll-out follows the turn still to be
                                    // flown, not a window in arc degrees: the
                                    // wings unload far slower than the FD bar
                                    // (live 12-06: fade opened with 25 deg to
                                    // go, aircraft reached the arc end 9 deg
                                    // short).  w = 1 until the remaining turn
                                    // is down to the knee, then proportional
                                    // to it.
                                    const double kneeDeg = FdTurnRollOutErrDeg(
                                        cfg.lnavTurnFdRollOutErrDeg, absDelta);
                                    const double remainingTurnDeg =
                                        std::abs(normalize180(nextCourseTrue -
                                                              state.trackTrueDeg));
                                    const double rollOutWeight =
                                        FdTurnRollOutWeightByTurn(
                                            remainingTurnDeg, kneeDeg);
                                    out.turnArcTotalDeg = absDelta;
                                    out.turnRadiusNm = radius;
                                    out.turnRemainingDeg = remainingTurnDeg;
                                    out.turnFeedForwardWeight =
                                        FdTurnFeedForwardWeight(
                                            signedArc, rollInDeg, leadDeg,
                                            rollOutWeight);
                                    turnProgress = clampd(arcAngle / absDelta, 0.0, 1.0);
                                    if (arcAngle < absDelta) {
                                        out.turnBankDeg = arcBankDeg;
                                        out.turnBankValid = true;
                                        out.turnRadialErrNm = radialErr;
                                        out.flybyArcActive = true;
                                        if (signedArc <= 0.0) {
                                            // Lead window: inbound course
                                            // (with its small intercept), so
                                            // the hand-over from the straight
                                            // leg is seamless.
                                            desiredTrue = courseTrue;
                                            out.turnLeadIn = true;
                                        } else if (rollOutWeight < 1.0) {
                                            out.turnRollOut = true;
                                            desiredTrue = nextCourseTrue;
                                        } else {
                                            desiredTrue = FlybyArcDesiredTrueDeg(
                                                radialNow, radialErr, sign,
                                                cfg.lnavTurnFdRadialLookaheadNm,
                                                nextCourseTrue);
                                        }
                                        if (signedArc > 0.0) interceptDeg = 0.0;
                                    }
                                } else {
                                    // Legacy roll-out lead: freeze the target
                                    // on the outbound course a few degrees
                                    // before the arc ends.  The autopilot needs
                                    // time to level the wings; without the lead
                                    // its own capture lag carried the turn past
                                    // the new course.
                                    const double rolloutLead =
                                        std::min(cfg.lnavRolloutLeadDeg,
                                                 absDelta * 0.25);
                                    turnProgress = clampd(
                                        arcAngle /
                                            std::max(1e-6, absDelta - rolloutLead),
                                        0.0, 1.0);
                                    if (arcAngle > 0.0 &&
                                        arcAngle < absDelta - rolloutLead) {
                                        out.turnBankDeg = arcBankDeg;
                                        out.turnBankValid = true;
                                        out.turnRadialErrNm = radialErr;
                                        out.flybyArcActive = true;
                                    }

                                    if (arcAngle > 0.0 &&
                                        arcAngle < absDelta - rolloutLead) {
                                        // On the arc the path itself is the
                                        // reference: steer the tangent course
                                        // plus the radial correction, and add
                                        // no cross-track intercept, which used
                                        // to double the turn command.
                                        if (cfg.lnavFlybyRfLookaheadNm > 0.0) {
                                            // EXPERIMENTAL: borrow the RF ARC
                                            // closed-loop tangent law.  Set
                                            // lnav_flyby_rf_lookahead_nm=0 to
                                            // restore the legacy time-table.
                                            desiredTrue = FlybyArcDesiredTrueDeg(
                                                radialNow, radialErr, sign,
                                                cfg.lnavFlybyRfLookaheadNm,
                                                nextCourseTrue);
                                        } else {
                                            desiredTrue = courseTrue +
                                                sign * (arcAngle + radialCorrDeg);
                                        }
                                        interceptDeg = 0.0;
                                    } else if (arcAngle >= absDelta - rolloutLead &&
                                               arcAngle < absDelta) {
                                        // Frozen on the outbound course while
                                        // the AP levels the wings; no intercept.
                                        desiredTrue = nextCourseTrue;
                                        interceptDeg = 0.0;
                                    } else if (arcAngle <= 0.0) {
                                        turnProgress = 0.0;
                                    }
                                }

                                if (arcAngle >= absDelta) {
                                    // Roll-out: track the outbound leg with its
                                    // own cross-track and distance to go.
                                    desiredTrue = nextCourseTrue;
                                    const double xtkNext = crossTrackNm(
                                        state.lat, state.lon,
                                        end->lat, end->lon,
                                        nextEnd->lat, nextEnd->lon);
                                    const double distNext = distanceNm(
                                        state.lat, state.lon,
                                        nextEnd->lat, nextEnd->lon);
                                    interceptDeg = legIntercept(xtkNext, distNext);
                                    // Past the arc the outbound leg is the path.
                                    anpOutboundXtkNm = xtkNext;
                                    anpOnOutbound = true;
                                }
                            } else {
                                turnProgress = 0.0;
                            }
                        }
                    }

                    if (anpOnOutbound) anpAbsErrNm = std::abs(anpOutboundXtkNm);
                    updateRnp(cfg, anpAbsErrNm,
                              DistanceToDestination(route, endIdx, dist), out);

                    lastTurnActive_ =
                        out.turnBankValid || out.flybyArcActive;
                    // The intercept is a straight-leg term.  With xtk out of
                    // the chain it is identically zero on an arc today; the
                    // safety net must not inject one here, where the tangent
                    // already is the path and subtracting it would rotate the
                    // tangent by up to the 30 deg intercept.
                    if (lastTurnActive_ &&
                        cfg.lnavXtkControlEnable <= 0.0) {
                        interceptDeg = 0.0;
                    }

                    // Positive xtk means the aircraft is right of course, so the
                    // intercept correction is to the left.
                    desiredTrue -= interceptDeg;

                    // With route xtk removed from control, let the FMS GPS CDI
                    // gently pull the aircraft back onto the course line on
                    // STRAIGHT legs only.  Arcs keep their own radial law.
                    if (cfg.lnavXtkControlEnable <= 0.0 &&
                        cfg.lnavCdiConvergeEnable > 0.0 &&
                        !out.flybyArcActive && turnProgress <= 0.0 &&
                        cdi.valid && cdi.xtkValid) {
                        const double cdiCorrection =
                            cdi.signIsCorrection ? cdi.xtkNm
                                                 : cdiSign_ * cdi.xtkNm;
                        const double cdiConverge = GpsCdiConvergeDeg(
                            cdiCorrection, cdi.distanceNm, cfg.lnavGain,
                            cfg.lnavCdiConvergeMaxDeg,
                            normalize180(courseMag - cdi.courseMagDeg), true,
                            cfg.lnavCdiConvergeGainDegPerNm,
                            cfg.lnavCdiConvergeMinNm);
                        if (cdiConverge != 0.0) out.cdiCorrectionNm = cdiCorrection;
                        desiredTrue = normalize360(desiredTrue + cdiConverge);
                    }

                    double desiredMag = magneticFromTrue(desiredTrue, state.magVarDeg);
                    desiredMag = clampCourseError(desiredMag, currentTrackMag, maxError);

                    out.active = true;
                    out.routeBased = true;
                    out.cdiFallback = false;
                    out.activeWpt = leg->lastWpt;
                    out.activeLeg = guideLeg;
                    out.nextLeg = guideNext;
                    out.xtkNm = routeXtkRight;
                    out.distanceNm = routeDist;
                    out.baseCourseMagDeg = routeCourseMag;
                    out.desiredCourseMagDeg = desiredMag;
                    out.correctionDeg = normalize180(desiredMag - routeCourseMag);
                    out.rollCorrectionDeg =
                        clampd(cfg.lnavRollGain * out.correctionDeg,
                               -cfg.lnavMaxRollCorrectionDeg,
                               cfg.lnavMaxRollCorrectionDeg);
                    out.turnProgress = turnProgress;

                    // Remember the corner being flown so that a sequence
                    // arriving before the arc is finished cannot drop it (see
                    // TurnHoldStillNeeded in guidance.h).  The latch is armed
                    // here, while the arc owns the aircraft, because the FMS
                    // may already have sequenced before the corner was ever
                    // latched.  Cleared as soon as the arc completes, so a
                    // corner is never held twice.
                    const bool arcComplete =
                        out.turnArcTotalDeg > 0.0 &&
                        out.turnArcDeg >= out.turnArcTotalDeg - 0.5;
                    arcCompleteLast_ = arcComplete;
                    turnHoldValid_ = !arcComplete && out.flybyArcActive &&
                                     turnProgress < 0.98 && haveNext;
                    turnHoldLeg_ = guideLeg;
                    turnHoldOutboundMag_ =
                        magneticFromTrue(nextCourseTrue, state.magVarDeg);
                    turnHoldRadiusNm_ = out.turnRadiusNm;
                    if (turnHoldValid_) {
                        latchedLeg_ = guideLeg;
                        const RouteWaypoint* cornerW =
                            route.waypoint(leg->lastWpt);
                        latchedCornerId_ = cornerW ? cornerW->id : std::string();
                    }
                    out.source = syntheticInbound ? "ROUTE/SYNTH" : "ROUTE";
                    if (out.note.empty()) {
                        out.note = syntheticInbound
                                       ? "route geometry with synthetic inbound course"
                                       : "FF757 route + turn anticipation";
                    }
                    if (rfLeadIn) {
                        out.note = "RF arc lead-in to ";
                        out.note += leg->rfEntryId.empty() ? "entry fix"
                                                           : leg->rfEntryId;
                    }
                    if (courseFromCdi) out.note += " (course from FMS)";
                    if (latched && !rfLeadIn) out.note += " (leg latch)";
                }
            }
        }
    }

    if (out.active && out.routeBased) {
        // Refresh the hold: a route command stays valid for ~1 s (20 frames),
        // so a CDU rescan or a sequencing gap does not drop LNAV to CDI dots.
        holdValid_ = true;
        holdFrames_ = 20;
        holdCourseMagDeg_ = out.desiredCourseMagDeg;
        holdXtkNm_ = out.xtkNm;
        holdDistNm_ = out.distanceNm;
    }

    if (!useRoute && !complexLeg && holdValid_ && holdFrames_ > 0) {
        // Route snapshot momentarily unusable: keep steering the last known
        // route instead of falling back to GPS CDI steering.
        out.active = true;
        out.routeBased = true;
        out.cdiFallback = false;
        out.xtkNm = holdXtkNm_;
        out.distanceNm = holdDistNm_;
        out.baseCourseMagDeg = holdCourseMagDeg_;
        const double desired =
            clampCourseError(holdCourseMagDeg_, currentTrackMag, maxError);
        out.desiredCourseMagDeg = desired;
        out.correctionDeg = normalize180(desired - holdCourseMagDeg_);
        out.rollCorrectionDeg = clampd(cfg.lnavRollGain * out.correctionDeg,
                                       -cfg.lnavMaxRollCorrectionDeg,
                                       cfg.lnavMaxRollCorrectionDeg);
        out.source = "ROUTE HOLD";
        out.note = "route temporarily unavailable; holding last route guidance";
        --holdFrames_;
        if (holdFrames_ <= 0) holdValid_ = false;
        return out;
    }

    if (!useRoute && !complexLeg && cdi.valid &&
        cfg.lnavAllowCdiFallback && cdi.distanceNm >= cfg.lnavMinDistanceNm) {
        // Calibrate the CDI dot sign against the bank the FF757 is actually
        // commanding.  This is a bootstrap only: once a trusted route
        // cross-track has confirmed the sign, or when the user forces the GPS
        // CDI source, the sign stays frozen.  During a recovery turn the
        // FF757 banks towards its own course while the aircraft is still off
        // the CDI, so a live disagreement reads as the opposite sign (live:
        // xtk +0.97 -> -0.89, corr -3.46 -> +3.41, steering away from the
        // course for the rest of the segment).  Require the track to be
        // aligned with the CDI course and the disagreement to persist ~2 s
        // before flipping.
        const double cdiTrackErrDeg =
            std::abs(normalize180(currentTrackMag - cdi.courseMagDeg));
        if (!cdi.signIsCorrection && !cdiSignVerified_ && !cfg.lnavForceCdi &&
            cdiTrackErrDeg < 10.0 && std::abs(state.fdRollDeg) > 8.0 &&
            std::abs(cdi.xtkNm) > 0.1) {
            const double cdiCorrection = cdiSign_ * cdi.xtkNm;
            if (cdiCorrection * state.fdRollDeg < 0.0) {
                if (++fdRollDisagreeCount_ >= 120) {
                    cdiSign_ = -cdiSign_;
                    fdRollDisagreeCount_ = 0;
                    cdiSignVerified_ = true;
                }
            } else {
                fdRollDisagreeCount_ = 0;
            }
        } else {
            fdRollDisagreeCount_ = 0;
        }

        const double dist = std::max(cdi.distanceNm, 0.2);
        const double correctionNm = cdi.signIsCorrection
                                        ? cdi.xtkNm
                                        : cdiSign_ * cdi.xtkNm;  // positive = turn right
        const double intercept =
            rad2deg(std::atan2(cfg.lnavGain * correctionNm, dist));
        const double clampedIntercept =
            clampd(intercept, -cfg.lnavMaxInterceptDeg, cfg.lnavMaxInterceptDeg);

        double desiredMag = normalize360(cdi.courseMagDeg + clampedIntercept);
        desiredMag = clampCourseError(desiredMag, currentTrackMag, maxError);

        lastTurnActive_ = false;
        out.active = true;
        out.routeBased = false;
        out.cdiFallback = true;
        out.activeWpt = route.activeWpt;
        out.activeLeg = route.activeLeg;
        out.nextLeg = route.nextLeg;
        out.xtkNm = -correctionNm;   // report in the route convention
        out.distanceNm = cdi.distanceNm;
        out.baseCourseMagDeg = cdi.courseMagDeg;
        out.desiredCourseMagDeg = desiredMag;
        out.correctionDeg = normalize180(desiredMag - cdi.courseMagDeg);
        out.rollCorrectionDeg =
            clampd(cfg.lnavRollGain * out.correctionDeg,
                   -cfg.lnavMaxRollCorrectionDeg,
                   cfg.lnavMaxRollCorrectionDeg);
        out.turnProgress = 0.0;
        out.source = "GPS CDI";
        if (out.note.empty()) {
            out.note = cfg.lnavForceCdi ? "GPS CDI source (forced)"
                                        : "route fallback: GPS CDI";
        }
        return out;
    }

    if (!out.active && out.note.empty()) {
        out.note = "no usable FMS route or CDI guidance";
    }
    return out;
}

// ==================== LNAV 区到此结束 ↑↑↑ ====================
// ==================== VNAV 区主体：纵向制导（L2035-L2781）====================
// computeVnav：垂直剖面跟踪、DES 接管、速度模式、VNAV SPD 的俯仰权限。
// 纵向改动都落在本函数与上面的 VNAV helpers 里，横向不经过这里。
VnavResult Guidance::computeVnav(const AircraftState& state,
                                 const RouteSnapshot& route,
                                 const Config& cfg,
                                 double dtSec) {
    VnavResult out;

    // Any mode change drops the path-authority latch: the deviation estimate
    // was integrated against a different vertical mode.
    if (!state.valid || state.onGround || !state.apEngaged ||
        (!state.vnavMode && !cfg.forceVnav) ||
        (state.vnavSpeedMode && !cfg.vnavAugmentSpeedMode)) {
        vnavPathHeld_ = false;
        vnavPathErrorFt_ = 0.0;
        vnavTargetIndex_ = -1;
        vnavTakeoverHeld_ = false;
        vnavTakeoverReleaseSec_ = 0.0;
        vnavPitchBiasInit_ = false;
    }

    if (!state.valid) {
        out.note = "aircraft state invalid";
        return out;
    }
    if (state.onGround) {
        out.note = "on ground";
        return out;
    }
    if (!state.apEngaged) {
        out.note = "autopilot not engaged";
        return out;
    }
    if (!state.vnavMode && !cfg.forceVnav) {
        out.note = "VNAV mode not detected";
        return out;
    }

    // In VNAV SPD the FF757 uses pitch to hold the FMC target speed.  Adding
    // a vertical-path correction here directly fights the speed loop, which
    // shows up as "VNAV SPD but the speed runs away".  Pass through untouched
    // unless the user explicitly opts in.
    if (state.vnavSpeedMode && !cfg.vnavAugmentSpeedMode) {
        out.active = true;       // report the mode, but do not write pitch
        out.pathBased = false;
        out.passThrough = true;
        out.source = "VNAV SPD PASS";
        out.note = "VNAV SPD holds speed with pitch; path correction suppressed";
        return out;
    }

    // Full-DES takeover: online level-flight pitch bias (≈ AoA) estimator.
    // Runs every frame while takeover is armed (including cruise before TOD) so
    // the bias is converged by the time the descent starts.  This is a gated
    // measurement filter on the physical quantity alpha = theta - gamma, not an
    // error integrator, so it cannot wind up and it tracks speed/weight changes.
    if (cfg.vnavDesTakeover && state.pitchDegValid && state.apEngaged &&
        !state.onGround) {
        const double gsBias = std::max(state.gsKts, 60.0);
        const double vsPerDegBias = kVsPerDegPerKt * gsBias;
        const double alphaMeas =
            clampd(state.pitchDeg - state.vsFpm / vsPerDegBias, -5.0, 12.0);
        // Learn the level-flight bias ONLY in level flight.  The original test
        // was `|vsAccel| < 150` alone, which is also true through a steady
        // idle descent - and in a descent this estimator is not measuring alpha,
        // it is measuring (alpha + the error of kVsPerDegPerKt).  With the
        // constant 6 % optimistic, that fed a slow upward drift of the bias:
        // live 12-03 21:0x, bias 4.89 -> 5.40 deg over 200 s of DES, which is
        // 0.5 deg of pitch = ~250 fpm of lost descent rate, while `vs` sat
        // 30-60 fpm above (shallower than) reqVS the whole way.  Freeze it as
        // soon as the aircraft is descending; a first estimate is still taken
        // in the descent so a mid-air takeover can engage with a usable bias.
        const bool steady = std::abs(state.vsAccelFpmPerSec) < 150.0;
        const bool levelFlight = std::abs(state.vsFpm) < 300.0;
        if (steady) {
            if (!vnavPitchBiasInit_) {
                vnavPitchBiasDeg_ = alphaMeas;
                vnavPitchBiasInit_ = true;
            } else if (levelFlight && dtSec > 0.0) {
                const double tau = std::max(2.0, cfg.vnavTakeoverBiasTauSec);
                const double a = 1.0 - std::exp(-dtSec / tau);
                vnavPitchBiasDeg_ += a * (alphaMeas - vnavPitchBiasDeg_);
            }
        }
    }

    bool usedAltitude = false;
    const VnavTarget target = FindVnavTarget(route, state, cfg);
    const SpeedTarget spd = FindSpeedTarget(route, state, cfg);
    if (spd.valid) {
        out.targetSpdKt = static_cast<double>(spd.speedKt);
        out.targetSpdDistNm = spd.distanceNm;
        out.targetSpdLeadNm = spd.decelLeadNm;
    }
    out.pathErrorFt = vnavPathErrorFt_;

    // Zibo-style vertical profile (opt-in): follow one continuous idle path
    // built backwards from the last altitude constraint instead of a chord to
    // the next one.  The legacy path below is left untouched as the fallback.
    if (cfg.vnavPathProfile || cfg.vnavDesTakeover) {
        // Slope from groundspeed, low-passed: an FMS rebuilds its idle path
        // from the performance model and it steepens with speed, while this
        // plugin only has GS to go on (see VnavProfileAngleForGs).  The 45 s
        // filter keeps a speed change from stepping the whole path.
        const double angleWanted =
            VnavProfileAngleForGs(state.gsKts, cfg.vnavPathAngleDeg);
        if (!vnavProfileAngleInit_) {
            vnavProfileAngleDeg_ = angleWanted;
            vnavProfileAngleInit_ = true;
        } else if (dtSec > 0.0) {
            const double a = 1.0 - std::exp(-dtSec / kVnavProfileAngleTauSec);
            vnavProfileAngleDeg_ += a * (angleWanted - vnavProfileAngleDeg_);
        }
        const VnavProfile profile =
            BuildVnavProfile(route, state, vnavProfileAngleDeg_);
        // Takeover held but the profile is no longer usable: release at once
        // and fall back to the legacy target logic below.
        if (vnavTakeoverHeld_ && !profile.valid) {
            vnavTakeoverHeld_ = false;
            vnavTakeoverReleaseSec_ = 0.0;
        }
        if (profile.valid) {
            double pathAlt = 0.0;
            double gradientFtPerNm = 0.0;
            bool pastEnd = false;
            if (VnavProfileAt(profile, 0.0, &pathAlt, &gradientFtPerNm, &pastEnd)) {
                if (profile.endWpt != vnavProfileEndWpt_) {
                    vnavPathHeld_ = false;
                    vnavPathErrorFt_ = 0.0;
                    vnavProfileEndWpt_ = profile.endWpt;
                }

                // The MCP altitude is a floor in a descent.  Clamp the profile
                // only while the aircraft is above it; an MCP below the
                // current altitude must never start a dive.
                //
                // `selectedAltFt` can read 0 for a frame while the FF757
                // rescans its route.  Taking that at face value removed the
                // floor for one frame, let the profile drop to the next (much
                // lower) constraint and started the takeover: live 12-03
                // 21:1x, `targetAlt=20004 reqVs=0` one frame, then
                // `target=13430 dev=+6572` and a 200 s chase at max VS.  Hold
                // the last valid value, and keep the floor while the aircraft
                // is within 150 ft of it (level flight drifts a few feet).
                if (state.selectedAltFt > 1000.0 && state.selectedAltFt < 60000.0) {
                    vnavLastSelectedAltFt_ = state.selectedAltFt;
                }
                const double selectedAlt = vnavLastSelectedAltFt_;
                bool mcpLimited = false;
                if (cfg.vnavRespectSelectedAlt && selectedAlt > 0.0 &&
                    selectedAlt > profile.endAltFt &&
                    state.altFt > selectedAlt - 150.0 && pathAlt < selectedAlt) {
                    pathAlt = selectedAlt;
                    gradientFtPerNm = 0.0;
                    mcpLimited = true;
                }

                const double pathDev = state.altFt - pathAlt;  // + above path
                // Before TOD the idle path is above the aircraft: hold the
                // cruise altitude until the path intercepts, exactly like the
                // legacy ROUTE HOLD but using the real profile.  A climb or a
                // small vertical-speed transient must not let a backwards-
                // extrapolated profile altitude through as the PTH target.
                //
                // Once a real descent is established, however, this is no
                // longer pre-TOD level flight.  The legacy target logic has
                // always released its hold below -200 fpm; without the same
                // exception here, the A333 could descend for minutes with VS
                // < -4000 while this branch kept returning ROUTE HOLD and
                // repeatedly cleared the takeover latch (live 12-13).
                //
                // Hysteresis, not a single threshold: a 50 ft gate chattered
                // against the normal descent tracking error (see
                // kVnavBeforeTodEnterFt).
                const bool establishedDescent = state.vsFpm < -200.0;
                if (!pastEnd && !establishedDescent) {
                    if (pathDev < kVnavBeforeTodEnterFt) {
                        vnavBeforeTodHeld_ = true;
                    } else if (pathDev > kVnavBeforeTodExitFt) {
                        vnavBeforeTodHeld_ = false;
                    }
                } else {
                    vnavBeforeTodHeld_ = false;
                }
                const bool beforeTod = !pastEnd && vnavBeforeTodHeld_;
                if (beforeTod) {
                    vnavPathHeld_ = false;
                    vnavPathErrorFt_ = 0.0;
                    vnavTakeoverHeld_ = false;
                    vnavTakeoverReleaseSec_ = 0.0;
                    out.active = true;
                    out.pathBased = false;
                    out.passThrough = true;
                    out.targetAltFt = state.altFt;
                    out.requiredVsFpm = 0.0;
                    out.vsErrorFpm = 0.0;
                    out.correctionDeg = 0.0;
                    out.source = "ROUTE HOLD";
                    char note[220];
                    std::snprintf(note, sizeof(note),
                                  "before TOD: path %.0f ft here (dev %+.0f ft, %.0f ft/NM)",
                                  pathAlt, pathDev, gradientFtPerNm);
                    out.note = note;
                    return out;
                }

                const double gs = std::max(state.gsKts, 60.0);
                double reqVs = gradientFtPerNm * gs / 60.0;
                // ROD_cmd = ROD_path + (h_actual - h_path) / tau.
                // tau is in minutes (default 1.5), matching the B757 model.
                // The old gain (fpm per ft) remains as a fallback only.
                const double tauMin =
                    cfg.vnavPathTauMin > 0.05
                        ? cfg.vnavPathTauMin
                        : (cfg.vnavPathDevGain > 0.01
                               ? 1.0 / cfg.vnavPathDevGain
                               : 1.5);
                reqVs -= clampd(pathDev, -1500.0, 1500.0) / tauMin;
                // Keep the 777 decel lead, but only for a speed target inside
                // this profile: soften the gradient so the fix is reached at
                // the published speed without a hard brake.
                if (spd.valid && spd.decelLeadNm > 0.3 &&
                    spd.distanceNm <= profile.endDistNm + 1.0 &&
                    spd.distanceNm <= std::max(5.0, spd.decelLeadNm + 2.0)) {
                    const double d = std::max(spd.distanceNm, 0.1);
                    reqVs *= std::max(0.3, d / (d + spd.decelLeadNm));
                }
                if (reqVs > 0.0) reqVs = 0.0;   // VNAV PTH never commands a climb
                reqVs = clampd(reqVs, -cfg.vnavMaxVsFpm, cfg.vnavMaxVsFpm);

                out.active = true;
                out.targetAltFt = pathAlt;
                out.requiredVsFpm = reqVs;
                out.vsErrorFpm = reqVs - state.vsFpm;
                vnavPathErrorFt_ = pathDev;
                out.pathErrorFt = pathDev;

                // ---- Full-DES takeover: absolute pitch command ----
                // When armed, the plugin owns pitch for the whole descent.  It
                // engages only once the aircraft is established in the descent
                // (vs < -200 fpm), never initiates from cruise level, and holds
                // continuously (no small-error FD PASS release).  reqVs above is
                // reused verbatim; the absolute target comes from the physical
                // inverse model plus the online level-flight bias.
                if (cfg.vnavDesTakeover) {
                    const double vsPerDeg = kVsPerDegPerKt * gs;
                    // MCP level-off is judged against the selected altitude
                    // directly, not mcpLimited (which drops once alt reaches the
                    // MCP).  The floor is active whenever the MCP is above the
                    // route end and the aircraft is level within 100 ft of it.
                    const bool mcpFloorActive =
                        cfg.vnavRespectSelectedAlt && selectedAlt > 0.0 &&
                        selectedAlt > profile.endAltFt;
                    const bool mcpLevelOff =
                        mcpFloorActive &&
                        std::abs(state.altFt - selectedAlt) < 100.0 &&
                        std::abs(state.vsFpm) < 200.0;
                    const bool pastEndLevelOff =
                        pastEnd &&
                        std::abs(state.altFt - profile.endAltFt) < 100.0 &&
                        std::abs(state.vsFpm) < 200.0;
                    const bool levelOff = mcpLevelOff || pastEndLevelOff;
                    if (levelOff) vnavTakeoverReleaseSec_ += dtSec;
                    else vnavTakeoverReleaseSec_ = 0.0;

                    if (!vnavTakeoverHeld_) {
                        const bool canEngage =
                            !beforeTod && vnavPitchBiasInit_ &&
                            state.pitchDegValid && state.vsFpm < -200.0 &&
                            !levelOff;
                        if (canEngage) {
                            vnavTakeoverHeld_ = true;
                            vnavPathHeld_ = false;
                            vnavPathErrorFt_ = 0.0;
                            vnavTakeoverReleaseSec_ = 0.0;
                            vnavPitchIntegralDeg_ = 0.0;
                        }
                    } else if (levelOff && vnavTakeoverReleaseSec_ >= 1.0) {
                        vnavTakeoverHeld_ = false;
                        vnavPitchIntegralDeg_ = 0.0;
                    }

                    if (vnavTakeoverHeld_) {
                        // At a level-off (MCP floor / past E/D) hold level flight
                        // instead of following the profile below the floor while
                        // the release timer runs.
                        const double reqVsHold = levelOff ? 0.0 : reqVs;
                        const double vsError = reqVsHold - state.vsFpm;
                        out.requiredVsFpm = reqVsHold;
                        out.vsErrorFpm = vsError;
                        if (mcpLevelOff) out.targetAltFt = selectedAlt;
                        else if (pastEndLevelOff) out.targetAltFt = profile.endAltFt;
                        // Feed-forward is theta = gamma_req + alpha, pure
                        // kinematics.  alpha is the measured AoA when the sim
                        // publishes one; the frozen level-flight bias is only
                        // the fallback.  The bias was learned in level flight at
                        // cruise and is held through the descent, but alpha
                        // moves ~1 deg between FL350 cruise and a 250 kt
                        // descent - ~800 fpm of model error, which the P-only
                        // loop turned into a permanent VS offset (live 12-06:
                        // reqVS -2869, vs -2224 for the whole descent).
                        const double gammaReqDeg = VsCommandToGammaDeg(reqVsHold, gs);
                        const double alphaMeas = clampd(state.alphaDeg, -5.0, 12.0);
                        // Guard the measured alpha against a dead or wrong
                        // dataref: alpha and the frozen bias describe the same
                        // physical angle and can only differ by a couple of
                        // degrees across the envelope, so a 4 deg disagreement
                        // means the measurement is not usable.
                        const bool alphaValid =
                            cfg.vnavTakeoverAlphaFf && state.alphaDegValid &&
                            (!vnavPitchBiasInit_ ||
                             std::abs(alphaMeas - vnavPitchBiasDeg_) <= 4.0);
                        // Smooth the alpha feed-forward.  The dataref steps
                        // between ~6.5 and ~2.5 deg (live 12-11), and using it
                        // raw made theta = gamma + alpha jump 3-4 deg; the
                        // elevator followed as an up/down oscillation.  A 1.5 s
                        // low-pass plus a 0.5 deg/s slew keeps the command
                        // continuous.  Samples below the frozen bias are
                        // treated as dropouts: hold the last filtered value and
                        // decay toward the bias, never pull the nose down
                        // instantly.
                        const double step = clampd(dtSec > 0.0 ? dtSec : 0.05, 0.0, 0.5);
                        bool alphaJustInit = false;
                        if (!vnavAlphaFilterInit_) {
                            vnavAlphaFilterInit_ = true;
                            vnavAlphaFilteredDeg_ =
                                alphaValid ? alphaMeas : vnavPitchBiasDeg_;
                            vnavAlphaEffectiveDeg_ = vnavAlphaFilteredDeg_;
                            alphaJustInit = true;
                        }
                        if (!alphaJustInit && alphaValid &&
                            alphaMeas >= vnavPitchBiasDeg_) {
                            const double k = 1.0 - std::exp(-step / 1.5);
                            vnavAlphaFilteredDeg_ +=
                                (alphaMeas - vnavAlphaFilteredDeg_) * k;
                        }
                        const double alphaTarget =
                            (alphaValid && alphaMeas >= vnavPitchBiasDeg_)
                                ? vnavAlphaFilteredDeg_
                                : vnavPitchBiasDeg_;
                        if (!alphaJustInit) {
                            const double maxAlphaStep = 0.5 * step;
                            vnavAlphaEffectiveDeg_ = clampd(
                                alphaTarget,
                                vnavAlphaEffectiveDeg_ - maxAlphaStep,
                                vnavAlphaEffectiveDeg_ + maxAlphaStep);
                        }
                        const double alphaUsed = vnavAlphaEffectiveDeg_;
                        const double thetaFf = gammaReqDeg + alphaUsed;
                        const double thetaFb =
                            (cfg.vnavTakeoverKp * vsError -
                             cfg.vnavTakeoverKdSec *
                                 clampd(state.vsAccelFpmPerSec, -1000.0, 1000.0)) /
                            vsPerDeg;
                        // VS-error integral.  Held only while the path is being
                        // flown: no integration at a level-off (the command is
                        // 0 there and would wind up), none on a gross error
                        // (before the aircraft has responded), and a hard clamp
                        // so a stuck axis cannot bank pitch authority forever.
                        if (levelOff) {
                            vnavPitchIntegralDeg_ = 0.0;
                        } else if (dtSec > 0.0 && std::abs(vsError) < 1200.0) {
                            vnavPitchIntegralDeg_ = clampd(
                                vnavPitchIntegralDeg_ +
                                    cfg.vnavTakeoverKi * vsError * dtSec,
                                -cfg.vnavTakeoverIntegralMaxDeg,
                                cfg.vnavTakeoverIntegralMaxDeg);
                        }
                        const double thetaTarget =
                            clampd(thetaFf + thetaFb + vnavPitchIntegralDeg_,
                                   -cfg.vnavTakeoverMaxPitchDeg,
                                   cfg.vnavTakeoverMaxPitchDeg);
                        out.takeover = true;
                        out.pitchTargetDeg = thetaTarget;
                        out.pitchBiasDeg = vnavPitchBiasDeg_;
                        out.gammaReqDeg = gammaReqDeg;
                        out.alphaDeg = alphaUsed;
                        out.alphaUsed = alphaValid;
                        out.pitchIntegralDeg = vnavPitchIntegralDeg_;
                        out.pathBased = true;
                        out.passThrough = false;
                        out.pathHeld = true;
                        out.correctionDeg = 0.0;
                        out.source = mcpLimited ? "VNAV TKO/MCP" : "VNAV TAKEOVER";
                        char tnote[260];
                        std::snprintf(tnote, sizeof(tnote),
                                      "VNAV TAKEOVER %.0f ft (dev %+.0f ft) | "
                                      "alt=%.0f gs=%.0f reqVS=%+.0f tgt=%+.2f "
                                      "bias=%+.2f g=%+.2f a=%+.2f%s%s i=%+.2f",
                                      pathAlt, pathDev, state.altFt, state.gsKts,
                                      reqVs, thetaTarget, vnavPitchBiasDeg_,
                                      gammaReqDeg, alphaUsed,
                                      alphaValid ? "" : " (bias)",
                                      mcpLimited ? " (MCP limited)" : "",
                                      vnavPitchIntegralDeg_);
                        out.note = tnote;
                        return out;
                    }

                    // Armed but not engaged: pass through and skip the legacy
                    // hysteresis/augmenter so we never half-write pitch.
                    out.active = true;
                    out.pathBased = false;
                    out.passThrough = true;
                    out.targetAltFt = state.altFt;
                    out.requiredVsFpm = 0.0;
                    out.vsErrorFpm = 0.0;
                    out.correctionDeg = 0.0;
                    out.source = "VNAV TKO STBY";
                    out.note = "DES takeover armed; waiting for established descent";
                    return out;
                }

                // Same pitch-authority hysteresis as the legacy path: latch on
                // a real error, release only when both VS and path deviation
                // are small, so the FF757 cannot take pitch back between
                // frames and start a tug-of-war.
                bool holdPitch = vnavPathHeld_;
                if (holdPitch) {
                    holdPitch = std::abs(out.vsErrorFpm) >= 80.0 ||
                                std::abs(pathDev) >= 120.0;
                } else {
                    holdPitch = std::abs(out.vsErrorFpm) > 200.0 ||
                                std::abs(pathDev) > 250.0;
                }
                vnavPathHeld_ = holdPitch;
                out.pathHeld = holdPitch;

                if (!holdPitch) {
                    out.pathBased = false;
                    out.passThrough = true;
                    out.targetAltFt = state.altFt;
                    out.requiredVsFpm = 0.0;
                    out.vsErrorFpm = 0.0;
                    out.correctionDeg = 0.0;
                    out.source = "FD PASS";
                    out.note = "path deviation inside deadband; FF757 owns pitch";
                    return out;
                }

                double correction = cfg.vnavVsGain * out.vsErrorFpm / 1000.0;
                correction -= cfg.vnavAccelGain *
                              clampd(state.vsAccelFpmPerSec, -1000.0, 1000.0);
                out.correctionDeg = clampd(correction,
                                           -cfg.vnavMaxCorrectionDeg,
                                           cfg.vnavMaxCorrectionDeg);
                out.pathBased = true;
                out.source = mcpLimited ? "VNAV PATH/MCP" : "VNAV PATH";
                char note[260];
                std::snprintf(note, sizeof(note),
                              "VNAV PATH %.0f ft (dev %+.0f ft, %.0f ft/NM)%s"
                              " | alt=%.0f gs=%.0f reqVS=%+.0f%s",
                              pathAlt, pathDev, gradientFtPerNm,
                              mcpLimited ? " (MCP limited)" : "",
                              state.altFt, state.gsKts, reqVs,
                              pastEnd ? " (past E/D)" : "");
                out.note = note;
                return out;
            }
        }
    }

    // Deceleration lead: when the speed constraint's required braking
    // distance exceeds the natural descent distance for an ahead target,
    // soften the descent path by commanding a shallower profile so we reach
    // the fix at the right speed instead of having to brake hard on the
    // short final.  The same 1 NM / 10 KT factor is used on the pitch side
    // (treating extra deceleration distance as level-out distance).
    // Legacy target bookkeeping.  Skipped whenever the profile branch above
    // took over, so a profile descent keeps its own pitch latch.
    if (!target.valid || target.index != vnavTargetIndex_) {
        vnavPathHeld_ = false;
        vnavPathErrorFt_ = 0.0;
        vnavTargetIndex_ = target.valid ? target.index : -1;
    }
    out.pathErrorFt = vnavPathErrorFt_;
    double speedHoldLead = 0.0;
    if (spd.valid && spd.decelLeadNm > 0.0 && target.valid && spd.index == target.index) {
        // Aligned: the altitude target IS the DECEL fix.  Use the decel lead
        // to pull out of the descent earlier, at a gentler VS.
        speedHoldLead = spd.decelLeadNm;
    } else if (spd.valid && spd.distanceNm < 1.5) {
        // Already inside the decel fix itself: don't keep descending hard.
        speedHoldLead = std::max(speedHoldLead, 0.5);
    }
    if (target.valid) {
        // The MCP altitude is a ceiling in a climb and a floor in a descent.
        // Without this clamp a route constraint below the selected altitude
        // makes the plugin command a descent even though the FF757 is level
        // at the MCP altitude (for example 34100 ft).
        double profileAlt = static_cast<double>(target.altFt);
        const double selectedAlt =
            (state.selectedAltFt > 1000.0 && state.selectedAltFt < 60000.0)
                ? state.selectedAltFt
                : 0.0;
        bool mcpLimited = false;
        if (selectedAlt > 0.0 && cfg.vnavRespectSelectedAlt) {
            if (profileAlt > state.altFt) {
                // Target above us.  The MCP caps a climb only when the MCP is
                // also above us.  With 3000 selected while descending through
                // 8300, min(8625,3000) turned the 8625 crossing estimate into
                // a -1800 fpm dive (live ZSNJ: "3000 ft (MCP limited)",
                // reqVs=-1838).  When the MCP is below us, hold the current
                // altitude until the profile drops below.
                profileAlt = (selectedAlt > state.altFt)
                                 ? std::min(profileAlt, selectedAlt)
                                 : state.altFt;
            } else {
                profileAlt = std::max(profileAlt, selectedAlt);
            }
            mcpLimited = std::abs(profileAlt - static_cast<double>(target.altFt)) > 1.0;
        }

        const double deltaAlt = profileAlt - state.altFt;
        const double gs = std::max(state.gsKts, 60.0);
        const double timeHr = target.distanceNm / gs;
        const double rawRequired = deltaAlt / std::max(timeHr * 60.0, 1.0e-3);

        // Guard against a mis-parsed three-digit value ("350" meaning either
        // 350 ft or FL350) while at cruise altitude.
        const bool suspiciousLowAlt = (profileAlt < 1000 && state.altFt > 5000.0);
        const double maxPlausibleDelta =
            std::min(cfg.vnavMaxAltDeltaFt,
                     std::max(8000.0, target.distanceNm * 1200.0));
        if (suspiciousLowAlt) {
            out.note = "low altitude target ignored at high altitude";
        } else if (std::abs(deltaAlt) > maxPlausibleDelta) {
            out.note = "altitude target is implausible for the distance";
        } else if (std::abs(deltaAlt) < 100.0) {
            // The effective target has been clamped to the MCP altitude, or
            // the route constraint is effectively the current altitude.
            vnavPathHeld_ = false;
            vnavPathErrorFt_ = 0.0;
            out.active = true;
            out.pathBased = false;
            out.passThrough = true;   // the FF757 owns this level-off
            out.targetAltFt = state.altFt;
            out.requiredVsFpm = 0.0;
            out.vsErrorFpm = 0.0;
            out.correctionDeg = 0.0;
            out.source = mcpLimited ? "MCP HOLD" : "ALT HOLD";
            char note[180];
            std::snprintf(note, sizeof(note), "%s: holding %.0f ft",
                          mcpLimited ? "MCP altitude" : "route altitude",
                          state.altFt);
            out.note = note;
            usedAltitude = true;
        } else {
            bool beforeTod = false;
            if (deltaAlt < -100.0) {
                // A nominal 3-degree path loses about 318 ft/NM.  If the
                // target is farther away than that, the aircraft is still
                // before TOD and should hold altitude rather than start a
                // shallow, early descent.
                //
                // This hold only applies while the aircraft is still level.
                // Once the FF757 has started its VNAV descent, the path is
                // live even if the 3-degree estimate says the fix is farther
                // away; holding there left the plugin in ROUTE HOLD/PTH STBY
                // with written=0 for most of a descent that the PFD showed as
                // VNAV PTH (live: vs=-1619, target 31 NM away).
                const double descentDistance = std::abs(deltaAlt) / 318.0;
                beforeTod = target.distanceNm > descentDistance + 2.0 &&
                            std::abs(state.vsFpm) < 200.0;
            }

            if (beforeTod) {
                vnavPathHeld_ = false;
                vnavPathErrorFt_ = 0.0;
                out.active = true;
                out.pathBased = false;
                out.passThrough = true;   // level until the FF757 starts the descent
                out.targetAltFt = state.altFt;
                out.requiredVsFpm = 0.0;
                out.vsErrorFpm = 0.0;
                out.correctionDeg = 0.0;
                out.source = "ROUTE HOLD";
                char note[220];
                std::snprintf(note, sizeof(note),
                              "before TOD: %s %d ft at %.1f NM (3 deg needs %.1f NM)%s%s",
                              target.id.empty() ? "WPT" : target.id.c_str(),
                              target.altFt, target.distanceNm,
                              std::abs(deltaAlt) / 318.0,
                              spd.valid ? " | decel lead " : "",
                              spd.valid ? std::to_string(spd.decelLeadNm).c_str() : "");
                out.note = note;
                usedAltitude = true;
            } else {
                // The nominal required VS for the altitude target.  Soften it
                // when a deceleration lead overlaps the descent so we descend
                // shallower than 3 deg.  This is the pitch-side expression of
                // "need braking distance X NM - plan the descent so you cover
                // that distance without hard brakes".
                double finalRequired = rawRequired;
                if (speedHoldLead > 0.0) {
                    // Treat the decel lead as extra level distance inside the
                    // descent, reducing the fpm requirement linearly.
                    const double softened =
                        rawRequired * std::max(0.3,
                                               target.distanceNm /
                                                   (target.distanceNm + speedHoldLead));
                    finalRequired = clampd(softened, -cfg.vnavMaxVsFpm, cfg.vnavMaxVsFpm);
                }

                // An "at or above" floor between us and the target is not a
                // target, but the path still may not cross it below its
                // published minimum.  Limit the descent gradient to the one
                // that reaches the floor exactly.
                bool floorClamped = false;
                if (target.floorValid && finalRequired < 0.0) {
                    const double floorGs = std::max(state.gsKts, 60.0);
                    const double floorTimeMin =
                        target.floorDistanceNm / floorGs * 60.0;
                    const double floorAllowed =
                        -(state.altFt - static_cast<double>(target.floorAltFt)) /
                        std::max(floorTimeMin, 1.0e-3);
                    if (finalRequired < floorAllowed) {
                        finalRequired = floorAllowed;
                        floorClamped = true;
                    }
                }
                out.targetAltFt = profileAlt;
                out.requiredVsFpm = finalRequired;

                // Never initiate a vertical path the FF757 is not already
                // flying.  If the aircraft is level while the route target
                // demands a climb/descent, or if the FF757 is moving in the
                // opposite direction, its own VNAV/ALT mode owns the
                // vertical axis.  This prevents a route constraint from
                // starting a descent against an MCP level-off and from
                // fighting a VNAV SPD climb.
                const bool levelAircraft = std::abs(state.vsFpm) < 200.0;
                const bool oppositeDirection =
                    out.requiredVsFpm * state.vsFpm < 0.0;
                const bool letFF757OwnVertical =
                    (levelAircraft && std::abs(out.requiredVsFpm) > 500.0) ||
                    (oppositeDirection && std::abs(out.requiredVsFpm) > 800.0);

                if (letFF757OwnVertical) {
                    vnavPathHeld_ = false;
                    vnavPathErrorFt_ = 0.0;
                    out.active = true;
                    out.pathBased = false;
                    out.passThrough = true;   // FF757 owns the vertical axis
                    out.targetAltFt = state.altFt;
                    out.requiredVsFpm = 0.0;
                    out.vsErrorFpm = 0.0;
                    out.correctionDeg = 0.0;
                    out.source = "FF757 OWNS VS";
                    out.note = levelAircraft
                                   ? "aircraft level; vertical path not initiated"
                                   : "FF757 vertical direction differs; path correction suppressed";
                } else {
                    out.vsErrorFpm = out.requiredVsFpm - state.vsFpm;

                    // Integrate the VS disagreement into an altitude deviation
                    // (ft).  A persistent "above profile" state produces a
                    // negative integral even when individual frames happen to
                    // sit inside the VS deadband.
                    if (dtSec > 0.0) {
                        vnavPathErrorFt_ += out.vsErrorFpm * dtSec / 60.0;
                        vnavPathErrorFt_ =
                            clampd(vnavPathErrorFt_, -6000.0, 6000.0);
                    }
                    out.pathErrorFt = vnavPathErrorFt_;

                    // Pitch-authority hysteresis.  The old logic released at
                    // |vsError| < 150 fpm, which handed pitch back to the
                    // FF757 on the first small-error frame; it then descended
                    // at its own (shallower) VNAV rate, the error regrew, and
                    // the plugin took pitch again.  The net descent stayed
                    // shallow and the aircraft sat ~1600 ft above the FMC
                    // profile.  Engage above 200 fpm or 250 ft of deviation,
                    // release only below 80 fpm AND 120 ft of deviation.
                    const bool softening = speedHoldLead > 0.0;
                    bool holdPitch = vnavPathHeld_;
                    if (holdPitch) {
                        holdPitch = softening ||
                                    std::abs(out.vsErrorFpm) >= 80.0 ||
                                    std::abs(vnavPathErrorFt_) >= 120.0;
                    } else {
                        holdPitch = softening ||
                                    std::abs(out.vsErrorFpm) > 200.0 ||
                                    std::abs(vnavPathErrorFt_) > 250.0;
                    }
                    vnavPathHeld_ = holdPitch;
                    out.pathHeld = holdPitch;

                    if (!holdPitch) {
                        // Small residual error: leave the FF757's pitch loop
                        // alone instead of injecting a micro-correction that
                        // can turn into a porpoising feedback loop.  But
                        // DO NOT apply this deadband while we are softening
                        // the descent for a DECEL lead - the whole point of
                        // the softening is to intentionally aim for a shallower
                        // VS than the aircraft is currently flying, so a small
                        // difference is not "residual" - it is the plan.
                        out.active = true;
                        out.pathBased = false;
                        out.passThrough = true;
                        out.targetAltFt = state.altFt;
                        out.requiredVsFpm = 0.0;
                        out.vsErrorFpm = 0.0;
                        out.correctionDeg = 0.0;
                        out.source = "FD PASS";
                        out.note = "vertical path within deadband; FF757 owns pitch";
                    } else {
                        double correction = cfg.vnavVsGain * out.vsErrorFpm / 1000.0;
                        correction -= cfg.vnavAccelGain *
                                      clampd(state.vsAccelFpmPerSec, -1000.0, 1000.0);
                        out.correctionDeg = clampd(correction,
                                                   -cfg.vnavMaxCorrectionDeg,
                                                   cfg.vnavMaxCorrectionDeg);
                        out.active = true;
                        out.pathBased = true;
                        out.source = mcpLimited ? "ROUTE/MCP" : "ROUTE PROFILE";
                        // Built with plain snprintf: computeVnav runs on every
                        // flight-loop frame, so string concatenation here
                        // would allocate continuously.
                        char note[260];
                        const char* floorText =
                            floorClamped ? " | at-or-above floor kept" : "";
                        if (spd.valid && speedHoldLead > 0.0) {
                            std::snprintf(note, sizeof(note),
                                          "VNAV profile to %s, %.1f NM, %.0f ft%s"
                                          " | alt=%.0f gs=%.0f delta=%+.0f"
                                          " | speed %d kt @ %.0f NM, decel lead %.1f NM%s%s",
                                          target.id.empty() ? "WPT" : target.id.c_str(),
                                          target.distanceNm, profileAlt,
                                          mcpLimited ? " (MCP limited)" : "",
                                          state.altFt, state.gsKts, deltaAlt,
                                          spd.speedKt, spd.distanceNm,
                                          spd.decelLeadNm,
                                          spd.auto250 ? " (auto 250/10000)" : "",
                                          floorText);
                        } else if (spd.valid) {
                            std::snprintf(note, sizeof(note),
                                          "VNAV profile to %s, %.1f NM, %.0f ft%s"
                                          " | alt=%.0f gs=%.0f delta=%+.0f"
                                          " | speed %d kt @ %.0f NM%s%s",
                                          target.id.empty() ? "WPT" : target.id.c_str(),
                                          target.distanceNm, profileAlt,
                                          mcpLimited ? " (MCP limited)" : "",
                                          state.altFt, state.gsKts, deltaAlt,
                                          spd.speedKt, spd.distanceNm,
                                          spd.auto250 ? " (auto 250/10000)" : "",
                                          floorText);
                        } else {
                            std::snprintf(note, sizeof(note),
                                          "VNAV profile to %s, %.1f NM, %.0f ft%s"
                                          " | alt=%.0f gs=%.0f delta=%+.0f%s",
                                          target.id.empty() ? "WPT" : target.id.c_str(),
                                          target.distanceNm, profileAlt,
                                          mcpLimited ? " (MCP limited)" : "",
                                          state.altFt, state.gsKts, deltaAlt,
                                          floorText);
                        }
                        out.note = note;
                    }
                }
                usedAltitude = true;
            }
        }
    } else {
        out.note = "no usable altitude target ahead";
    }


    if (!usedAltitude && std::abs(route.vtk) > 0.01) {
        const double gs = std::max(state.gsKts, 60.0);
        const double vtkAbs = std::abs(route.vtk);
        double requiredVs = 0.0;
        std::string source = "VTK";
        if (vtkAbs < 20.0) {
            requiredVs = vsForPathDeg(route.vtk, gs);
            source = "VTK angle";
        } else if (vtkAbs <= 2000.0) {
            // Some builds expose a ft/nm gradient instead of an angle.
            requiredVs = route.vtk * gs / 60.0;
            source = "VTK gradient";
        } else {
            requiredVs = route.vtk;
            source = "VTK fpm";
        }

        out.targetAltFt = 0.0;
        out.requiredVsFpm = clampd(requiredVs, -cfg.vnavMaxVsFpm, cfg.vnavMaxVsFpm);
        out.vsErrorFpm = out.requiredVsFpm - state.vsFpm;

        const bool levelAircraft = std::abs(state.vsFpm) < 200.0;
        const bool oppositeDirection =
            out.requiredVsFpm * state.vsFpm < 0.0;
        const bool letFF757OwnVertical =
            (levelAircraft && std::abs(out.requiredVsFpm) > 500.0) ||
            (oppositeDirection && std::abs(out.requiredVsFpm) > 800.0) ||
            std::abs(out.vsErrorFpm) < 150.0;
        if (letFF757OwnVertical) {
            out.active = true;
            out.pathBased = false;
            out.passThrough = true;
            out.targetAltFt = state.altFt;
            out.requiredVsFpm = 0.0;
            out.vsErrorFpm = 0.0;
            out.correctionDeg = 0.0;
            out.source = "FF757 OWNS VS";
            out.note = "vtk path not initiated or within deadband";
            return out;
        }

        double correction = cfg.vnavVsGain * out.vsErrorFpm / 1000.0;
        correction -= cfg.vnavAccelGain * clampd(state.vsAccelFpmPerSec, -1000.0, 1000.0);
        out.correctionDeg = clampd(correction,
                                   -cfg.vnavMaxCorrectionDeg,
                                   cfg.vnavMaxCorrectionDeg);
        out.active = true;
        out.pathBased = true;
        out.source = source;
        out.note = "vertical path from FF757 vtk";
        return out;
    }

    // VNAV is engaged, but the route altitude/vtk data is unavailable.  Do not
    // write a smoothed pitch command: smoothing a mode that we cannot model is
    // the most likely source of a porpoising FD/AoA oscillation.  Pass through.
    if (!out.active) {
        out.active = true;
        out.pathBased = false;
        out.passThrough = true;
        out.source = "VNAV PASS";
        out.correctionDeg = 0.0;
        out.note = out.note.empty()
                       ? "VNAV mode; FF757 owns pitch"
                       : out.note + "; FF757 owns pitch";
    }
    return out;
}

} // namespace lvnv
