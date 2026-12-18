// Lightweight, per-airport CIFP RF lookup for A333 NAV+.
// Independent of the FF757 airport database; no global CIFP scan is performed.

#pragma once

#include <cstddef>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace a333 {

struct CifpRfArc {
    std::string airport;
    std::string entryIdent;
    std::string exitIdent;
    std::string centerIdent;
    double radiusNm = 0.0;
    int turn = 0;  // +1 right, -1 left
};

struct CifpRfGeometry {
    double radialStartDeg = 0.0;
    double radialEndDeg = 0.0;
    double totalSweptDeg = 0.0;
};

// Public for host-side parser tests.  RF rows use ARINC 424 fields 9/11/17/30;
// the entry fix is the previous row in the same procedure/transition block.
std::vector<CifpRfArc> ParseCifpRfLines(const std::vector<std::string>& lines);

bool ComputeCifpRfGeometry(const CifpRfArc& arc,
                           double entryLat, double entryLon,
                           double exitLat, double exitLon,
                           double centerLat, double centerLon,
                           CifpRfGeometry& out);

class CifpRfIndex {
public:
    void setRootPath(const std::string& xplaneRoot) { root_ = xplaneRoot; }

    // Load one airport only.  Custom Data/CIFP wins; default data is the
    // fallback.  Missing airports are remembered so there is no file I/O per frame.
    bool loadAirport(const std::string& icao);
    bool find(const std::string& entryIdent, const std::string& exitIdent,
              CifpRfArc& out) const;

    std::size_t airportCount() const { return airports_.size(); }
    std::size_t arcCount() const;

private:
    std::string root_;
    std::set<std::string> attempted_;
    std::map<std::string, std::vector<CifpRfArc>> airports_;
};

// CIFP is immutable navigation data, not per-flight lateral state.  LnavReset
// calls ResetFlight: route-specific log de-duplication is cleared, but loaded
// airports and exact RF geometry remain available when a flight is restarted.
struct CifpRfSession {
    CifpRfIndex index;
    std::set<std::string> airports;
    std::set<std::string> loggedPairs;

    void ResetFlight() { loggedPairs.clear(); }
};

} // namespace a333
