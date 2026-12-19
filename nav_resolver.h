// Waypoint ident -> coordinates resolver for A333 NAV+.
//
// Same index/lookup logic as the 757LVNAVPlus nav_database module, limited to
// X-Plane's own fix database (Resources/default data/earth_fix.dat) because the
// Calibra A330 flies the default X-Plane FMS navdata, not the FF757 files.
// Used to build the route from real waypoint positions instead of inheriting
// the GPS CDI's cross-track bias.

#pragma once

#include <atomic>
#include <cstddef>
#include <map>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace lvnv {

struct NavFix {
    double lat = 0.0;
    double lon = 0.0;
    bool valid = false;
};

class NavResolver {
public:
    NavResolver() = default;
    ~NavResolver();

    // X-Plane root with a trailing separator.
    void setRootPath(const std::string& xplaneRoot) { root_ = xplaneRoot; }
    const std::string& rootPath() const { return root_; }
    const std::string& lastError() const { return lastError_; }

    // Build the whole index once.  Reads Custom Data/earth_fix.dat (the
    // Navigraph/Aerosoft override X-Plane actually flies) first, then the
    // default database as the fallback.
    void preload();
    // Same, on a worker thread: XPluginStart must never block for the ~0.6 s
    // the 500k-fix index takes to build.
    void startAsyncPreload();
    bool ready() const { return ready_.load(std::memory_order_acquire); }
    std::size_t fixCount() const { return index_.size(); }
    const std::string& sources() const { return sources_; }

    // Nearest-candidate resolution along the route: each ident picks the fix
    // closest to the previous one (the first uses the anchor), and a candidate
    // more than 500 NM away is rejected as a navdata collision.
    bool resolve(const std::vector<std::string>& idents, double anchorLat,
                 double anchorLon, std::vector<NavFix>& out);

private:
    struct FixEntry {
        char id[6];
        float lat;
        float lon;
    };

    void ensureIndex();
    bool addEarthFixRows(const std::string& path);
    bool addEarthNavRows(const std::string& path);
    void indexLookup(const std::string& ident);

    std::thread worker_;
    std::atomic<bool> ready_{false};
    std::string root_;
    std::string lastError_;
    std::string sources_;
    std::map<std::string, std::vector<NavFix>> cache_;
    std::vector<FixEntry> index_;
    bool indexBuilt_ = false;
    std::set<std::string> attempted_;
};

} // namespace lvnv
