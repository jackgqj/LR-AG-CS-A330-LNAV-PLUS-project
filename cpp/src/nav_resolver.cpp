#include "nav_resolver.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>

namespace lvnv {

namespace {

std::string Trim(const std::string& value) {
    size_t b = 0;
    size_t e = value.size();
    while (b < e && std::isspace(static_cast<unsigned char>(value[b]))) ++b;
    while (e > b && std::isspace(static_cast<unsigned char>(value[e - 1]))) --e;
    return value.substr(b, e - b);
}

std::string Upper(const std::string& value) {
    std::string out = value;
    for (char& c : out) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
    return out;
}

bool ParseCoord(const std::string& text, double& out) {
    const std::string value = Trim(text);
    if (value.empty()) return false;
    char* end = nullptr;
    const double parsed = std::strtod(value.c_str(), &end);
    if (end == value.c_str()) return false;
    out = parsed;
    return true;
}

void AddCandidate(std::map<std::string, std::vector<NavFix>>& cache,
                  const std::string& ident, double lat, double lon) {
    if (!(lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0)) return;
    if (std::abs(lat) < 0.00001 && std::abs(lon) < 0.00001) return;
    std::vector<NavFix>& list = cache[ident];
    for (const NavFix& existing : list) {
        if (std::abs(existing.lat - lat) < 1e-6 &&
            std::abs(existing.lon - lon) < 1e-6) {
            return;
        }
    }
    if (list.size() >= 8) return;
    NavFix fix;
    fix.lat = lat;
    fix.lon = lon;
    fix.valid = true;
    list.push_back(fix);
}

double RoughDistanceSq(double lat1, double lon1, double lat2, double lon2) {
    const double dlat = lat1 - lat2;
    double dlon = lon1 - lon2;
    if (dlon > 180.0) dlon -= 360.0;
    if (dlon < -180.0) dlon += 360.0;
    const double cosLat = std::cos((lat1 + lat2) * 0.5 * 0.0174532925199433);
    return dlat * dlat + (dlon * cosLat) * (dlon * cosLat);
}

} // namespace

void NavResolver::ensureIndex() {
    if (indexBuilt_) return;
    indexBuilt_ = true;
    index_.reserve(500000);
    // X-Plane flies Custom Data when it is installed (Navigraph/Aerosoft), so
    // that file must win; the default database is only the fallback.
    const bool custom = addEarthFixRows(root_ + "Custom Data/earth_fix.dat");
    const bool def = addEarthFixRows(root_ + "Resources/default data/earth_fix.dat");
    // Navaids (VOR/NDB/DME) live in a separate database and are valid route
    // and DIR targets even when they are not enroute fixes (live 2026-12-15
    // KDJ: the FMS shows the Kangding VOR/DME, earth_fix.dat has no KDJ).
    const bool navCustom = addEarthNavRows(root_ + "Custom Data/earth_nav.dat");
    const bool navDef =
        addEarthNavRows(root_ + "Resources/default data/earth_nav.dat");
    if (custom) sources_ = "custom";
    if (def) sources_ += sources_.empty() ? "default" : "+default";
    if (navCustom || navDef) sources_ += "+nav";
    if (!custom && !def) {
        lastError_ = "earth_fix.dat not found (Custom Data + default data)";
    }
    std::sort(index_.begin(), index_.end(),
              [](const FixEntry& a, const FixEntry& b) {
                  return std::strcmp(a.id, b.id) < 0;
              });
}

void NavResolver::preload() {
    ensureIndex();
    ready_.store(true, std::memory_order_release);
}

void NavResolver::startAsyncPreload() {
    if (ready_.load(std::memory_order_acquire) || worker_.joinable()) return;
    worker_ = std::thread([this] {
        ensureIndex();
        ready_.store(true, std::memory_order_release);
    });
}

NavResolver::~NavResolver() {
    if (worker_.joinable()) worker_.join();
}

bool NavResolver::addEarthFixRows(const std::string& path) {
    std::ifstream file(path);
    if (!file.is_open()) return false;
    std::string line;
    while (std::getline(file, line)) {
        // Row layout: "<lat> <lon> <IDENT> <region> ..." (whitespace
        // separated); header/footer lines do not start with a number.
        size_t pos = 0;
        while (pos < line.size() &&
               std::isspace(static_cast<unsigned char>(line[pos]))) {
            ++pos;
        }
        if (pos >= line.size()) continue;
        const char first = line[pos];
        if (!(std::isdigit(static_cast<unsigned char>(first)) || first == '-' ||
              first == '+' || first == '.')) {
            continue;
        }
        std::string latText;
        std::string lonText;
        std::string identText;
        auto token = [&line](size_t& p, std::string& out) {
            while (p < line.size() &&
                   std::isspace(static_cast<unsigned char>(line[p]))) {
                ++p;
            }
            const size_t start = p;
            while (p < line.size() &&
                   !std::isspace(static_cast<unsigned char>(line[p]))) {
                ++p;
            }
            out.assign(line, start, p - start);
        };
        token(pos, latText);
        token(pos, lonText);
        token(pos, identText);
        if (identText.empty()) continue;
        double lat = 0.0;
        double lon = 0.0;
        if (!ParseCoord(latText, lat) || !ParseCoord(lonText, lon)) continue;
        if (!(lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0)) {
            continue;
        }
        const std::string key = Upper(Trim(identText));
        if (key.empty() || key.size() > 5) continue;

        FixEntry entry;
        const size_t n = std::min<size_t>(key.size(), 5);
        std::memcpy(entry.id, key.data(), n);
        entry.id[n] = '\0';
        entry.lat = static_cast<float>(lat);
        entry.lon = static_cast<float>(lon);
        index_.push_back(entry);
        if (index_.size() >= 700000) break;   // hard memory cap (~11 MB)
    }
    return true;
}

bool NavResolver::addEarthNavRows(const std::string& path) {
    std::ifstream file(path);
    if (!file.is_open()) return false;
    std::string line;
    while (std::getline(file, line)) {
        // Row layout (earth_nav.dat):
        // "<type> <lat> <lon> <elev> <freq> <range> <hdg> <IDENT> <region> ..."
        size_t pos = 0;
        while (pos < line.size() &&
               std::isspace(static_cast<unsigned char>(line[pos]))) {
            ++pos;
        }
        if (pos >= line.size() ||
            !std::isdigit(static_cast<unsigned char>(line[pos]))) {
            continue;
        }
        std::string tokenText;
        auto token = [&line](size_t& p, std::string& out) {
            while (p < line.size() &&
                   std::isspace(static_cast<unsigned char>(line[p]))) {
                ++p;
            }
            const size_t start = p;
            while (p < line.size() &&
                   !std::isspace(static_cast<unsigned char>(line[p]))) {
                ++p;
            }
            out.assign(line, start, p - start);
        };
        std::string typeText;
        std::string latText;
        std::string lonText;
        token(pos, typeText);
        token(pos, latText);
        token(pos, lonText);
        for (int i = 0; i < 4; ++i) token(pos, tokenText);   // elev/freq/range/hdg
        std::string identText;
        token(pos, identText);
        if (identText.empty()) continue;
        const int type = std::atoi(typeText.c_str());
        // 2 = NDB, 3 = VOR, 12 = DME.  ILS/localizer/glideslope/marker rows use
        // runway-style idents and would collide with route fixes.
        if (type != 2 && type != 3 && type != 12) continue;
        double lat = 0.0;
        double lon = 0.0;
        if (!ParseCoord(latText, lat) || !ParseCoord(lonText, lon)) continue;
        if (!(lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0)) {
            continue;
        }
        const std::string key = Upper(Trim(identText));
        if (key.empty() || key.size() > 5) continue;

        FixEntry entry;
        const size_t n = std::min<size_t>(key.size(), 5);
        std::memcpy(entry.id, key.data(), n);
        entry.id[n] = '\0';
        entry.lat = static_cast<float>(lat);
        entry.lon = static_cast<float>(lon);
        index_.push_back(entry);
        if (index_.size() >= 700000) break;   // hard memory cap (~11 MB)
    }
    return true;
}

void NavResolver::indexLookup(const std::string& ident) {    if (index_.empty()) return;
    FixEntry probe;
    std::snprintf(probe.id, sizeof(probe.id), "%s", Upper(Trim(ident)).c_str());
    auto it = std::lower_bound(index_.begin(), index_.end(), probe,
                               [](const FixEntry& a, const FixEntry& b) {
                                   return std::strcmp(a.id, b.id) < 0;
                               });
    for (; it != index_.end() && std::strcmp(it->id, probe.id) == 0; ++it) {
        AddCandidate(cache_, probe.id, it->lat, it->lon);
    }
}

bool NavResolver::resolve(const std::vector<std::string>& idents,
                          double anchorLat, double anchorLon,
                          std::vector<NavFix>& out) {
    out.assign(idents.size(), NavFix{});
    if (idents.empty()) return false;
    // The worker thread may still be reading earth_fix.dat; until it finishes
    // the route falls back to the CDI geometry instead of stalling the sim.
    if (!ready_.load(std::memory_order_acquire)) {
        lastError_ = "nav index still loading";
        return false;
    }

    std::vector<std::string> missing;
    for (const std::string& ident : idents) {
        const std::string key = Upper(Trim(ident));
        if (key.empty()) continue;
        if (cache_.find(key) != cache_.end()) continue;
        if (attempted_.count(key) != 0) continue;
        missing.push_back(key);
    }
    if (!missing.empty()) {
        ensureIndex();
        for (const std::string& key : missing) indexLookup(key);
        for (const std::string& key : missing) attempted_.insert(key);
    }

    double prevLat = anchorLat;
    double prevLon = anchorLon;
    bool any = false;
    for (size_t i = 0; i < idents.size(); ++i) {
        const std::string key = Upper(Trim(idents[i]));
        auto it = cache_.find(key);
        if (it == cache_.end() || it->second.empty()) continue;
        const NavFix* best = nullptr;
        double bestDist = 1e30;
        for (const NavFix& fix : it->second) {
            const double d = RoughDistanceSq(prevLat, prevLon, fix.lat, fix.lon);
            if (d < bestDist) {
                bestDist = d;
                best = &fix;
            }
        }
        if (!best) continue;
        const double bestNm = std::sqrt(bestDist) * 60.0;
        if (bestNm > 500.0) {
            lastError_ = "fix too far from route; ignored";
            continue;
        }
        out[i] = *best;
        prevLat = best->lat;
        prevLon = best->lon;
        any = true;
    }
    return any;
}

} // namespace lvnv
