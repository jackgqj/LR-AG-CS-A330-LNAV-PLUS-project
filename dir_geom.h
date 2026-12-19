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
// The relock therefore always rebuilds the leg from the aircraft's present
// position against the live CDI: step across onto the FMS line by the CDI
// cross-track, then run the along-track component of the FMS distance to the
// fix along the FMS course.  The leg becomes [present position -> target on the
// FMS direct line], so the engine can track that line with the real CDI.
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

}  // namespace a333
