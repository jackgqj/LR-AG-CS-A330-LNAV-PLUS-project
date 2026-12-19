#include "cifp_rf.h"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

namespace {

void Require(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        std::exit(1);
    }
}

void Near(double actual, double expected, double tolerance, const std::string& label) {
    Require(std::abs(actual - expected) <= tolerance,
            label + ": actual=" + std::to_string(actual) +
                " expected=" + std::to_string(expected));
}

struct Expected {
    const char* entry;
    const char* exit;
    const char* center;
    double radius;
    int turn;
    double radialStart;
    double radialEnd;
    double swept;
};

} // namespace

int main(int argc, char** argv) {
    // ZULS DEP28R, copied verbatim from the current ARINC 424 CIFP file.
    const std::vector<std::string> lines = {
        "SID:020,5,DEP28R,RW28R,LS803,ZU,P,C,E   , ,302,TF, , , , , ,      ,    ,    ,    ,    , ,     ,     ,     , ,   ,    ,   , , , , , , ,F,D;",
        "SID:030,5,DEP28R,RW28R,LS602,ZU,P,C,E   ,L,302,RF, , , , , ,004700,    ,    ,    ,0022, ,     ,     ,     , ,   ,    ,   ,LS041,ZU,P,C, , ,F,D;",
        "SID:040,5,DEP28R,RW28R,LS606,ZU,P,C,E   ,R,302,RF, , , , , ,002700,    ,    ,    ,0045, ,     ,     ,     , ,   ,    ,   ,LS016,ZU,P,C, , ,F,D;",
        "SID:050,5,DEP28R,RW28R,LS608,ZU,P,C,E   ,R,302,RF, , , , , ,002700,    ,    ,    ,0061, ,     ,     ,     ,-,200,    ,   ,LS016,ZU,P,C, , ,F,D;",
        "SID:060,5,DEP28R,RW28R,LS610,ZU,P,C,EE  ,L,302,RF, , , , , ,005700,    ,    ,    ,0018,+,16400,     ,     , ,   ,    ,   ,LS017,ZU,P,C, , ,F,D;"
    };
    const std::vector<a333::CifpRfArc> arcs = a333::ParseCifpRfLines(lines);
    Require(arcs.size() == 4, "four RF rows parsed with the previous TF as first entry");

    const Expected expected[] = {
        {"LS803", "LS602", "LS041", 4.700, -1, 358.930200, 332.585459, 26.344742},
        {"LS602", "LS606", "LS016", 2.700, 1, 152.469248, 248.117969, 95.648721},
        {"LS606", "LS608", "LS016", 2.700, 1, 248.117969, 18.235128, 130.117159},
        {"LS608", "LS610", "LS017", 5.700, -1, 198.224252, 179.868524, 18.355727},
    };
    const double positions[][2] = {
        {29.300861111, 90.870027778}, {29.292055556, 90.830638889},
        {29.315277778, 90.758944444}, {29.374861111, 90.822944444},
        {29.370055556, 90.857250000},
    };
    const double centers[][2] = {
        {29.223027778, 90.871694444}, {29.332027778, 90.806750000},
        {29.332027778, 90.806750000}, {29.465000000, 90.857000000},
    };

    for (std::size_t i = 0; i < 4; ++i) {
        const Expected& e = expected[i];
        const a333::CifpRfArc& arc = arcs[i];
        Require(arc.entryIdent == e.entry && arc.exitIdent == e.exit,
                "entry/exit pair " + std::to_string(i));
        Require(arc.centerIdent == e.center, "center identifier " + std::to_string(i));
        Near(arc.radiusNm, e.radius, 1.0e-9, "exact radius " + std::to_string(i));
        Require(arc.turn == e.turn, "turn direction " + std::to_string(i));

        a333::CifpRfGeometry geometry;
        Require(a333::ComputeCifpRfGeometry(
                    arc, positions[i][0], positions[i][1], positions[i + 1][0],
                    positions[i + 1][1], centers[i][0], centers[i][1], geometry),
                "geometry accepted " + std::to_string(i));
        Near(geometry.radialStartDeg, e.radialStart, 0.0001,
             "radial start " + std::to_string(i));
        Near(geometry.radialEndDeg, e.radialEnd, 0.0001,
             "radial end " + std::to_string(i));
        Near(geometry.totalSweptDeg, e.swept, 0.0001,
             "swept angle " + std::to_string(i));
    }

    a333::CifpRfGeometry invalid;
    Require(!a333::ComputeCifpRfGeometry(
                arcs[0], positions[0][0], positions[0][1], positions[1][0],
                positions[1][1], centers[1][0], centers[1][1], invalid),
            "wrong mirror/center is rejected");

    a333::CifpRfIndex index;
    a333::CifpRfArc found;
    Require(!index.find("LS803", "LS602", found),
            "no global or implicit airport lookup");
    if (argc > 1) {
        a333::CifpRfSession session;
        session.index.setRootPath(argv[1]);
        Require(session.index.loadAirport("ZULS"), "lazy-load staged ZULS CIFP");
        Require(session.index.airportCount() == 1, "only the requested airport is loaded");
        session.airports.insert("ZULS");
        Require(session.index.find("LS803", "LS602", found), "full-file RF pair lookup");
        Near(found.radiusNm, 4.700, 1.0e-9, "full-file exact radius");
        Require(found.turn == -1 && found.centerIdent == "LS041",
                "full-file turn and center");
        session.loggedPairs.insert("ZULS|LS803|LS602");

        // This is the same reset entry point used by LnavReset.  It must clear
        // transient log de-duplication without dropping immutable airport data.
        const std::size_t loadedArcCount = session.index.arcCount();
        session.ResetFlight();
        Require(session.loggedPairs.empty(), "flight reset clears CIFP log de-duplication");
        Require(session.airports.count("ZULS") == 1,
                "flight reset retains harvested airport markers");
        Require(session.index.airportCount() == 1 &&
                    session.index.arcCount() == loadedArcCount,
                "flight reset retains loaded CIFP airports and arcs");
        Require(session.index.find("LS606", "LS608", found),
                "LS606->LS608 survives a flight reset without rescanning ZULS");
        Near(found.radiusNm, 2.700, 1.0e-9,
             "post-reset LS606->LS608 keeps its exact CIFP radius");
        Require(found.turn == 1 && found.centerIdent == "LS016",
                "post-reset LS606->LS608 keeps its turn and center");

        Require(session.index.loadAirport("ZUUU"), "default-data CIFP fallback");
        Require(session.index.airportCount() == 2, "custom and fallback airports loaded once");
        Require(session.index.find("LS606", "LS608", found) && found.radiusNm == 2.700,
                "fallback airport RF lookup");
        Require(!session.index.loadAirport("ZZZZ"), "missing airport is a safe negative");
        Require(session.index.airportCount() == 2, "missing airport adds no cache data");
    }
    std::cout << "CIFP RF tests: PASS (4 arcs, exact radii/turns/centers/geometry";
    if (argc > 1) std::cout << ", full-file lazy load, flight-reset retention";
    std::cout << ")\n";
    return 0;
}
