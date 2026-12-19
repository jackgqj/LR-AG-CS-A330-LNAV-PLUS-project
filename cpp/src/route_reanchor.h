// Select the same physical route occurrence after an FPLN book refresh.
// Header-only and independent of XPLM so the occurrence rules can be host-tested.
#pragma once

#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

namespace a333 {

struct RouteReanchorCandidate {
    std::string ident;
    int wptRow = -1;
    int legRow = -1;
    int course = 0;
    std::string nextId;
    bool arc = false;
    double arcRadiusNm = 0.0;
};

struct RouteReanchorContext {
    int wptRow = -1;
    std::string fixId;
    int legCourse = 0;
    std::string nextId;
    bool arc = false;
    double arcRadiusNm = 0.0;
};

inline double ReanchorCourseDeltaDeg(int fromDeg, int toDeg) {
    double delta = std::fmod(static_cast<double>(toDeg - fromDeg), 360.0);
    if (delta > 180.0) delta -= 360.0;
    else if (delta < -180.0) delta += 360.0;
    return delta;
}

inline bool ReanchorArcMatches(const RouteReanchorContext& previous,
                               const RouteReanchorCandidate& candidate) {
    if (previous.arc != candidate.arc) return false;
    if (!previous.arc) return true;
    return std::isfinite(previous.arcRadiusNm) &&
           std::isfinite(candidate.arcRadiusNm) &&
           std::abs(previous.arcRadiusNm - candidate.arcRadiusNm) <= 0.05;
}

// Return the selected waypoint row, or -1 when the current fix is absent.  The
// production caller only supplies same-book candidates with a valid inbound leg.
// Keeping the old physical row takes precedence over all signatures: a genuine
// route edit may change its course or successor and must not make us jump to a
// different occurrence merely because that other occurrence looks like the old
// route.  Otherwise successor, course and arc signature are compared in that
// order; row proximity only breaks an occurrence tie.
inline int SelectReanchorWaypoint(
    const std::vector<RouteReanchorCandidate>& candidates,
    const RouteReanchorContext& previous) {
    if (previous.fixId.empty()) return -1;

    for (const RouteReanchorCandidate& candidate : candidates) {
        if (candidate.ident == previous.fixId &&
            candidate.wptRow == previous.wptRow &&
            candidate.legRow >= 0) {
            return candidate.wptRow;
        }
    }

    int bestRow = -1;
    int bestNext = 0;
    int bestCourse = 0;
    int bestArc = 0;
    int bestDistance = 0;
    for (const RouteReanchorCandidate& candidate : candidates) {
        if (candidate.ident != previous.fixId || candidate.wptRow < 0 ||
            candidate.legRow < 0) {
            continue;
        }
        const int nextMatch = candidate.nextId == previous.nextId ? 1 : 0;
        const int courseMatch =
            std::abs(ReanchorCourseDeltaDeg(previous.legCourse,
                                            candidate.course)) <= 5.0
                ? 1
                : 0;
        const int arcMatch = ReanchorArcMatches(previous, candidate) ? 1 : 0;
        const int distance = std::abs(candidate.wptRow - previous.wptRow);

        const bool better =
            bestRow < 0 || nextMatch > bestNext ||
            (nextMatch == bestNext &&
             (courseMatch > bestCourse ||
              (courseMatch == bestCourse &&
               (arcMatch > bestArc ||
                (arcMatch == bestArc &&
                 (distance < bestDistance ||
                  (distance == bestDistance && candidate.wptRow > bestRow)))))));
        if (better) {
            bestRow = candidate.wptRow;
            bestNext = nextMatch;
            bestCourse = courseMatch;
            bestArc = arcMatch;
            bestDistance = distance;
        }
    }
    return bestRow;
}

// After the FMS sequences to the next fix, a fresh FPLN page may start at the
// old active fix: [old fix][inbound leg to next][next fix]...  The old fix has
// no inbound leg any more so SelectReanchorWaypoint has no candidate for it.
// Find the already-known next ident as a proper waypoint with an inbound leg,
// so the caller can advance onto that new active leg using the new row numbers.
// Templated on the row type so host tests can use a tiny struct and the plugin
// can pass BookRow directly.
template <typename Row>
inline bool FindInboundLegForWaypoint(const std::vector<Row>& rows,
                                      const std::string& ident, int& legRow,
                                      int& wptRow, int& course) {
    legRow = -1;
    wptRow = -1;
    course = 0;
    if (ident.empty()) return false;
    for (int i = 0; i < static_cast<int>(rows.size()); ++i) {
        if (rows[static_cast<std::size_t>(i)].leg ||
            rows[static_cast<std::size_t>(i)].ident != ident) {
            continue;
        }
        for (int j = i - 1; j >= 0; --j) {
            if (rows[static_cast<std::size_t>(j)].leg) {
                legRow = j;
                wptRow = i;
                course = rows[static_cast<std::size_t>(j)].course;
                return true;
            }
        }
    }
    return false;
}

} // namespace a333
