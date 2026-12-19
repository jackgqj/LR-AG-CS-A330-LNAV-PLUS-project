#include <cmath>
#include <cstdio>

#include "geo.h"
#include "guidance.h"

namespace {

int failures = 0;

void Check(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

bool Near(double actual, double expected, double tolerance) {
    return std::abs(actual - expected) <= tolerance;
}

// Live 2026-12-15 geometry: straight leg IDBON -> LS983, then the RF arc
// LS983 -> LS985 (R=12 NM, 75 deg right, entry tangent north).  Before the fix
// the chord to LS985 read as a 37.5 deg fly-by corner and the aircraft turned
// 1.7 NM early, ending 1.5 NM inside the arc.
lvnv::RouteSnapshot EntryRoute(bool nextIsRfArc) {
    lvnv::RouteSnapshot r;
    r.valid = true;
    r.sourceRoute = true;
    r.activeWpt = 1;
    r.activeLeg = 0;
    r.nextLeg = 1;
    r.activeId = "LS983";

    const double entryLat = 30.0;
    const double entryLon = 100.0;
    double cLat = 0.0;
    double cLon = 0.0;
    lvnv::destinationPoint(entryLat, entryLon, 90.0, 12.0, cLat, cLon);
    double exitLat = 0.0;
    double exitLon = 0.0;
    lvnv::destinationPoint(cLat, cLon, 345.0, 12.0, exitLat, exitLon);

    lvnv::RouteWaypoint prev;
    prev.lat = entryLat - 5.0 / 60.0;
    prev.lon = entryLon;
    prev.posValid = true;
    prev.id = "IDBON";
    lvnv::RouteWaypoint entry;
    entry.lat = entryLat;
    entry.lon = entryLon;
    entry.posValid = true;
    entry.id = "LS983";
    lvnv::RouteWaypoint exit;
    exit.lat = exitLat;
    exit.lon = exitLon;
    exit.posValid = true;
    exit.id = "LS985";
    r.wpts = {prev, entry, exit};
    r.wptCount = 3;

    lvnv::RouteLeg inbound;
    inbound.firstWpt = 0;
    inbound.lastWpt = 1;
    inbound.inboundCourseValid = true;
    inbound.inboundCourseTrueDeg = 0.0;

    lvnv::RouteLeg arc;
    arc.firstWpt = 1;
    arc.lastWpt = 2;
    if (nextIsRfArc) {
        arc.rfArc = true;
        arc.rfTurn = 1;
        arc.rfRadiusNm = 12.0;
        arc.rfCenterLat = cLat;
        arc.rfCenterLon = cLon;
        arc.rfRadialStartDeg = 270.0;
        arc.rfRadialEndDeg = 345.0;
        arc.rfTotalSweptDeg = 75.0;
        arc.rfEntryWpt = 1;
        arc.rfEntryId = "LS983";
        arc.rfEntryLat = entryLat;
        arc.rfEntryLon = entryLon;
        arc.rfEntryValid = true;
    }
    r.legs = {inbound, arc};
    r.legCount = 2;
    return r;
}

lvnv::AircraftState EntryState() {
    lvnv::AircraftState s;
    s.valid = true;
    s.onGround = false;
    s.apEngaged = true;
    s.lnavModeDetected = true;
    s.lat = 30.0 - 1.6 / 60.0;
    s.lon = 100.0;
    s.trackTrueDeg = 0.0;
    s.magVarDeg = 0.0;
    s.gsKts = 450.0;
    s.altFt = 30000.0;
    s.iasKts = 280.0;
    return s;
}

void TestNoFlybyBeforeRfEntry() {
    lvnv::Guidance guidance;
    lvnv::Config cfg;
    const auto state = EntryState();
    lvnv::CdiInput cdi;
    cdi.valid = true;
    cdi.courseMagDeg = 0.0;
    cdi.distanceNm = 1.6;

    const auto out = guidance.computeLnav(state, EntryRoute(true), cdi, cfg);
    Check(out.active && out.source == "ROUTE",
          "straight leg into the RF entry must stay active");
    Check(!out.turnBankValid,
          "RF entry must not open a fly-by turn zone before the entry fix");
    Check(!out.flybyArcActive, "RF entry must not publish a fly-by arc");
    Check(out.turnZone == 0, "RF entry turn zone must stay closed");
    Check(!(std::abs(out.turnArcTotalDeg) > 1.0),
          "RF entry must not plan a phantom fly-by corner");
    Check(out.nextLeg == 1, "RF arc must stay the next leg for entry sequencing");
}

void TestOrdinaryNextLegStillPlansFlyby() {
    lvnv::Guidance guidance;
    lvnv::Config cfg;
    const auto state = EntryState();
    lvnv::CdiInput cdi;
    cdi.valid = true;
    cdi.courseMagDeg = 0.0;
    cdi.distanceNm = 1.6;

    const auto out = guidance.computeLnav(state, EntryRoute(false), cdi, cfg);
    Check(out.turnBankValid,
          "an ordinary next leg must keep its fly-by turn anticipation");
    Check(out.turnZone == 1, "an ordinary corner inside its zone must be flown");
    Check(Near(std::abs(out.turnArcTotalDeg), 37.5, 1.5),
          "an ordinary corner keeps the chord-based turn angle");
}

}  // namespace

int main() {
    TestNoFlybyBeforeRfEntry();
    TestOrdinaryNextLegStillPlansFlyby();
    if (failures != 0) {
        std::fprintf(stderr, "%d failure(s)\n", failures);
        return 1;
    }
    std::printf("rf_entry_test: PASS\n");
    return 0;
}
