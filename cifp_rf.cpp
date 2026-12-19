#include "cifp_rf.h"

#include "geo.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>

namespace a333 {
namespace {

std::string Trim(const std::string& value) {
    std::size_t first = 0;
    std::size_t last = value.size();
    while (first < last && std::isspace(static_cast<unsigned char>(value[first]))) {
        ++first;
    }
    while (last > first &&
           std::isspace(static_cast<unsigned char>(value[last - 1]))) {
        --last;
    }
    return value.substr(first, last - first);
}

std::string Upper(const std::string& value) {
    std::string out = value;
    for (char& c : out) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
    return out;
}

std::vector<std::string> SplitComma(const std::string& line) {
    std::vector<std::string> fields;
    std::size_t begin = 0;
    while (true) {
        const std::size_t comma = line.find(',', begin);
        if (comma == std::string::npos) {
            fields.push_back(line.substr(begin));
            break;
        }
        fields.push_back(line.substr(begin, comma - begin));
        begin = comma + 1;
    }
    return fields;
}

bool ValidPosition(double lat, double lon) {
    return lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0;
}

} // namespace

std::vector<CifpRfArc> ParseCifpRfLines(const std::vector<std::string>& lines) {
    std::vector<CifpRfArc> arcs;
    std::string blockKey;
    std::string previousFix;

    for (const std::string& line : lines) {
        const std::vector<std::string> fields = SplitComma(line);
        if (fields.size() < 12) {
            blockKey.clear();
            previousFix.clear();
            continue;
        }
        const std::string head = Upper(Trim(fields[0]));
        const std::size_t colon = head.find(':');
        const std::string section = head.substr(0, colon);
        if (section != "SID" && section != "STAR" && section != "APPCH") {
            blockKey.clear();
            previousFix.clear();
            continue;
        }

        const std::string key = section + "|" + Upper(Trim(fields[2])) + "|" +
                                Upper(Trim(fields[3]));
        if (key != blockKey) {
            blockKey = key;
            previousFix.clear();
        }

        if (fields.size() > 30 && Upper(Trim(fields[11])) == "RF" &&
            !previousFix.empty()) {
            CifpRfArc arc;
            arc.entryIdent = Upper(previousFix);
            arc.exitIdent = Upper(Trim(fields[4]));
            arc.centerIdent = Upper(Trim(fields[30]));
            const std::string direction = Upper(Trim(fields[9]));
            arc.turn = direction == "L" ? -1 : direction == "R" ? 1 : 0;
            arc.radiusNm = std::atof(Trim(fields[17]).c_str()) / 1000.0;
            if (arc.turn != 0 && arc.radiusNm >= 0.3 &&
                !arc.entryIdent.empty() && !arc.exitIdent.empty() &&
                !arc.centerIdent.empty()) {
                const auto duplicate = std::find_if(
                    arcs.begin(), arcs.end(), [&](const CifpRfArc& existing) {
                        return existing.entryIdent == arc.entryIdent &&
                               existing.exitIdent == arc.exitIdent;
                    });
                if (duplicate == arcs.end()) arcs.push_back(arc);
            }
        }
        previousFix = Trim(fields[4]);
    }
    return arcs;
}

bool ComputeCifpRfGeometry(const CifpRfArc& arc,
                           double entryLat, double entryLon,
                           double exitLat, double exitLon,
                           double centerLat, double centerLon,
                           CifpRfGeometry& out) {
    if (arc.turn == 0 || arc.radiusNm < 0.3 ||
        !ValidPosition(entryLat, entryLon) || !ValidPosition(exitLat, exitLon) ||
        !ValidPosition(centerLat, centerLon)) {
        return false;
    }

    const double entryRadius = lvnv::distanceNm(centerLat, centerLon, entryLat, entryLon);
    const double exitRadius = lvnv::distanceNm(centerLat, centerLon, exitLat, exitLon);
    const double tolerance = std::max(0.30, arc.radiusNm * 0.15);
    if (std::abs(entryRadius - arc.radiusNm) > tolerance ||
        std::abs(exitRadius - arc.radiusNm) > tolerance) {
        return false;
    }

    const double radialStart =
        lvnv::bearingTrue(centerLat, centerLon, entryLat, entryLon);
    const double radialEnd =
        lvnv::bearingTrue(centerLat, centerLon, exitLat, exitLon);
    double swept = lvnv::normalize180(arc.turn * (radialEnd - radialStart));
    if (swept < 0.0) swept += 360.0;
    if (swept < 5.0 || swept > 355.0) return false;

    const double chord = lvnv::distanceNm(entryLat, entryLon, exitLat, exitLon);
    if (chord < 0.05 || arc.radiusNm * lvnv::deg2rad(swept) < chord * 0.98) {
        return false;
    }
    out.radialStartDeg = radialStart;
    out.radialEndDeg = radialEnd;
    out.totalSweptDeg = swept;
    return true;
}

bool CifpRfIndex::loadAirport(const std::string& icao) {
    const std::string airport = Upper(Trim(icao));
    if (airport.size() != 4 || root_.empty()) return false;
    const auto loaded = airports_.find(airport);
    if (loaded != airports_.end()) return true;
    if (!attempted_.insert(airport).second) return false;

    const std::string custom = root_ + "Custom Data/CIFP/" + airport + ".dat";
    const std::string fallback =
        root_ + "Resources/default data/CIFP/" + airport + ".dat";
    std::ifstream file(custom);
    if (!file.is_open()) file.open(fallback);
    if (!file.is_open()) return false;

    std::vector<std::string> lines;
    std::string line;
    while (std::getline(file, line)) lines.push_back(line);
    std::vector<CifpRfArc> arcs = ParseCifpRfLines(lines);
    for (CifpRfArc& arc : arcs) arc.airport = airport;
    airports_[airport] = std::move(arcs);
    return true;
}

bool CifpRfIndex::find(const std::string& entryIdent,
                       const std::string& exitIdent, CifpRfArc& out) const {
    const std::string entry = Upper(Trim(entryIdent));
    const std::string exit = Upper(Trim(exitIdent));
    if (entry.empty() || exit.empty()) return false;
    for (const auto& airport : airports_) {
        for (const CifpRfArc& arc : airport.second) {
            if (arc.entryIdent == entry && arc.exitIdent == exit) {
                out = arc;
                return true;
            }
        }
    }
    return false;
}

std::size_t CifpRfIndex::arcCount() const {
    std::size_t count = 0;
    for (const auto& airport : airports_) count += airport.second.size();
    return count;
}

} // namespace a333
