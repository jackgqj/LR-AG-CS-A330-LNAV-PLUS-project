// DIR TO relock geometry (no XPLM, host-testable).
//
// The frame a DIR is first seen the FMS CDI is usually still on the OLD leg
// (old course, old distance), so the direct target can only be projected from
// it.  A frame or two later the FMS flips its CDI onto the direct leg and the
// leg must be locked again.  Rotating the old line onto the new course is not
// enough: the FMS direct line starts where DIR was pressed (the T-P marker),
// so by the time the CDI flips the aircraft has already drifted off that line
// by the CDI cross-track, and a target projected from the aircraft along the
// FMS course ends up a parallel offset away from the real fix (live
// 2026-12-18 LUPMI: the plugin line sat 0.67 NM beside the FMS direct line).
//
// The relock therefore rebuilds the leg against the live CDI: step across onto
// the FMS line by the CDI cross-track to obtain its foot, then run the
// along-track component of the FMS distance to the fix along the FMS course.
// The leg is [foot -> target on the FMS direct line], i.e. the line the FMS
// actually draws.  (1.0.2–1.0.5 stored the aircraft position as the leg origin
// instead of the foot.  For a large cross-track, e.g. 5.97 NM after a HOLD→DIR
// at t=383.2, the plugin then flew the diagonal aircraft→fix while the ND drew
// the FMS course line through the foot; the user reported "没跟 FMS 绘制的航线"
// on 2026-12-19.)
//
// cdiDistanceNm is X-Plane's gps_dme_distance_nm: the straight-line distance
// from the aircraft to the waypoint, NOT the distance remaining along the
// course line.  Running that full distance from the foot of the perpendicular
// overshoots the fix by dist - sqrt(dist^2 - xtk^2); after HOLD->DIR the
// aircraft was 21 NM off course and the target landed 4.4 NM beyond OMUDI
// (live 2026-12-19).  Convert to the along-track distance first.
#pragma once

#include <algorithm>
#include <cmath>

#include "geo.h"

namespace a333 {

struct DirRelockGeometry {
    double startLat = 0.0;        // leg origin = the aircraft's present position
    double startLon = 0.0;
    double fixLat = 0.0;          // direct target
    double fixLon = 0.0;
    double courseTrueDeg = 0.0;   // FMS direct course
    double legLenNm = 0.0;
    bool distPlausible = false;   // FMS remaining distance usable
};

// cdiXtkNm follows the A330 sign convention (+ = aircraft LEFT of course).
// While the FMS remaining distance is still nonsense (right after the DIR key
// press it reported 472 NM) the entry projection's length is kept and only the
// course is taken from the FMS.
inline DirRelockGeometry DirRelockFromCdi(double acLat, double acLon,
                                          double cdiCourseMagDeg,
                                          double cdiDistanceNm, double cdiXtkNm,
                                          double magVarDeg,
                                          double fallbackLenNm) {
    DirRelockGeometry g;
    g.startLat = acLat;
    g.startLon = acLon;
    g.courseTrueDeg = lvnv::trueFromMagnetic(cdiCourseMagDeg, magVarDeg);
    g.distPlausible = cdiDistanceNm > 0.2 && cdiDistanceNm < 300.0 &&
                      std::abs(cdiXtkNm) < cdiDistanceNm;
    if (g.distPlausible) {
        // Onto the FMS line first, then along it: the line does not pass
        // through the aircraft, so projecting along the course from here would
        // keep the target a parallel offset away from the real fix.
        const double xtkRight = -cdiXtkNm;
        double onLat = acLat;
        double onLon = acLon;
        if (std::abs(xtkRight) > 1e-6) {
            const double perp = xtkRight >= 0.0 ? g.courseTrueDeg - 90.0
                                                : g.courseTrueDeg + 90.0;
            lvnv::destinationPoint(acLat, acLon, perp, std::abs(xtkRight), onLat,
                                   onLon);
        }
        // The route leg must be the FMS line itself, starting at the foot, not
        // a new line from the aircraft to the target.  The latter is rotated by
        // atan(xtk/dist) from the drawn line and never agrees with it.
        g.startLat = onLat;
        g.startLon = onLon;
        const double alongNm = std::sqrt(std::max(
            0.0, cdiDistanceNm * cdiDistanceNm - cdiXtkNm * cdiXtkNm));
        lvnv::destinationPoint(onLat, onLon, g.courseTrueDeg, alongNm,
                               g.fixLat, g.fixLon);
    } else {
        lvnv::destinationPoint(acLat, acLon, g.courseTrueDeg,
                               std::max(fallbackLenNm, 1.0), g.fixLat, g.fixLon);
    }
    g.legLenNm = lvnv::distanceNm(g.startLat, g.startLon, g.fixLat, g.fixLon);
    return g;
}

// After HOLD->DIR the FMS CDI course/xtk can describe a line that passes
// through the real fix yet is far from the direct course (live 2026-12-19:
// course 290.9 / xtk 21.16 while the FPLN read BRG315 and the target was 52 NM
// away).  A nav-database target is the ground truth; accept a CDI relock only
// when the target it reconstructs still lands on that fix.  Small rounding
// differences (LUPMI 2026-12-18: 0.03 NM) stay inside the tolerance.
inline double DirRelockMatchToleranceNm(double legLenNm) {
    return std::max(0.5, 0.005 * legLenNm);
}

inline bool DirRelockMatchesFix(const DirRelockGeometry& relock,
                                double fixLat, double fixLon) {
    return lvnv::distanceNm(relock.fixLat, relock.fixLon, fixLat, fixLon) <=
           DirRelockMatchToleranceNm(relock.legLenNm);
}

// When the FMS redraws/rotates its course line (for example inserting a HOLD
// at SS200 while already cleared direct to SS200 rotated the FMS course from
// 251.8 to 248.4 at t=442.9 on 2026-12-19), the line no longer coincides with
// the locked one.  The old 10-degree trigger ignored this 3.4-degree change,
// leaving the aircraft ~1.5 NM beside the FMS-drawn route (ND showed "1.5L").
// A genuine leg course is steady to about 0.1 degree, so 0.5 degree is enough
// to detect a recalculated line.
inline bool DirCourseChangedForRelock(double lockedCourseMagDeg,
                                     double currentCourseMagDeg) {
    return std::abs(lvnv::normalize180(currentCourseMagDeg -
                                       lockedCourseMagDeg)) > 0.5;
}

// A DIR target change can arrive after the FMS CDI has already switched to the
// new direct line (1.0.6 flight t=440.6: target changed PD507→SS200 with
// cdi course 249.0, distance 29.25 ≈ navdb 29.28, xtk=6.64 left; the aircraft
// was still on the old line/turning toward it).  DIR entry normally starts the
// leg at the aircraft, a diagonal that ignores that xtk.  Adopt the CDI line
// (foot → target) at entry only when it reconstructs the nav target AND the
// cross-track can be captured by the ±45° direct intercept before the fix
// (xtk/along-track ≤ 0.9, i.e. ≤42°).  Without this guard the HOLD→UNTAN case
// (xtk=17 NM, along-track only 8.07 NM; 65° needed) would adopt an
// uncapturable line; that case keeps the direct aircraft→nav-target leg.
inline bool DirRelockLineCapturable(const DirRelockGeometry& relock,
                                    double xtkNm) {
    return relock.distPlausible && relock.legLenNm > 0.5 &&
           std::abs(xtkNm) <= 0.9 * relock.legLenNm;
}

}  // namespace a333
