// Airbus OFFSET page reader for A333 NAV+.
//
// The pilot opens the OFFSET page on the LEFT CDU (FMS1).  This module only
// READS the 16 text lines of that page - it must never press a key.  The page
// carries the offset distance/side, the intercept angle, the start and end
// waypoints, and (once the pilot presses INSERT) the data is latched into a
// side file so it cannot pollute the right-seat FPLN book.
//
// The right FPLN shows the accepted offset by printing "<-ENDWPT" on the leg
// row above every waypoint of the offset segment.  Losing those markers (or a
// DIR) ends the offset and the route rejoins.
//
// Header only and free of XPLM so the parsing can be unit-tested on the host.

#pragma once

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

#include "fpln.h"

namespace a333 {

struct OffsetSpec {
    bool pageSeen = false;    // the left CDU currently shows the OFFSET page
    bool insertShown = false; // the INSERT prompt is visible
    bool armed = false;       // INSERT seen with usable data
    bool active = false;      // right FPLN carries the <-END markers
    bool rejoining = false;   // markers gone: fly back to the original route
    double distNm = 0.0;      // [ ] offset distance
    // The OFFSET page does not always keep the entered value visible (the FMS
    // clears the bracket), so the active offset is also MEASURED from the CDI
    // cross-track, which is exactly how far the offset line sits from the
    // original route.  It follows pilot changes automatically.
    double measuredNm = 0.0;
    char side = 'R';          // 'L' or 'R' (from the [ ] entry, default right)
    double angleDeg = 45.0;   // INTC PT ANGLE
    std::string startWpt;     // START WPT (PPOS = current position)
    std::string endWpt;       // END WPT
};

namespace offset_detail {

inline bool StartsWith(const std::string& s, const char* prefix) {
    return s.rfind(prefix, 0) == 0;
}

inline std::string TrimCopy(const std::string& s) {
    std::size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    std::size_t b = s.size();
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

inline std::string UpperCopy(const std::string& s) {
    std::string out = s;
    for (char& c : out) {
        if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    }
    return out;
}

// Keep only the characters an Airbus ident can contain; strips arrows, the
// overfly triangle, the entry/exit marker and the trailing "*".
inline std::string CleanIdent(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-') {
            out.push_back(static_cast<char>(
                std::toupper(static_cast<unsigned char>(c))));
        }
    }
    return out;
}

// "[5L]", "[ 5 ]", "[5.0R]" -> dist 5, side 'L'/'R'.  An empty bracket or a
// malformed value leaves dist at 0.
inline bool ParseOffsetValue(const std::string& text, double& dist, char& side) {
    const std::string t = UpperCopy(TrimCopy(text));
    if (t.empty()) return false;
    std::size_t i = 0;
    std::string number;
    while (i < t.size() && (std::isdigit(static_cast<unsigned char>(t[i])) ||
                            t[i] == '.' || t[i] == '-' || t[i] == '+')) {
        number.push_back(t[i]);
        ++i;
    }
    if (number.empty()) return false;
    const double v = std::atof(number.c_str());
    if (!(std::fabs(v) > 0.0)) return false;
    dist = std::fabs(v);
    for (; i < t.size(); ++i) {
        if (t[i] == 'L') { side = 'L'; break; }
        if (t[i] == 'R') { side = 'R'; break; }
    }
    return true;
}

// CDU 行里度数符号的位置。实飞原始字节证明：CDU 文本按 24 字节截断，两字节的
// UTF-8 度数符号被切成只剩一个 0xC2（2026-12-16 20:00 日志："2L ... 34 35 C2"），
// 所以 "\xC2\xB0" 永远匹配不上，裸距离值和拦截角都读不到。之前看到的 U+FFFD 只是
// 读取工具把单个非法字节解码成的替代字符，不是 CDU 的真实编码。
inline std::size_t FindDegree(const std::string& row) {
    static const char* const kMarks[] = {"\xC2\xB0", "\xEF\xBF\xBD", "\xB0"};
    std::size_t best = std::string::npos;
    for (const char* m : kMarks) {
        const std::size_t p = row.find(m);
        if (p != std::string::npos && (best == std::string::npos || p < best)) best = p;
    }
    // 行尾被截断的度数符号：只剩 0xC2，0xB0 被丢掉。
    if (!row.empty() && static_cast<unsigned char>(row.back()) == 0xC2) {
        const std::size_t p = row.size() - 1;
        if (best == std::string::npos || p < best) best = p;
    }
    return best;
}

inline double ParseNumberBeforeDegree(const std::string& row, bool& ok) {
    // Finds "<number>°" in the row.
    const std::size_t deg = FindDegree(row);
    if (deg == std::string::npos) { ok = false; return 0.0; }
    std::size_t i = deg;
    while (i > 0 && (std::isdigit(static_cast<unsigned char>(row[i - 1])) ||
                     row[i - 1] == '.')) {
        --i;
    }
    const std::string num = row.substr(i, deg - i);
    if (num.empty()) { ok = false; return 0.0; }
    ok = true;
    return std::atof(num.c_str());
}

} // namespace offset_detail

// Parse the LEFT CDU page.  `prev` keeps the latched values; a page that is
// not the OFFSET page only clears `pageSeen` (the plugin decides what that
// transition means).
inline OffsetSpec OffsetParseLeftPage(const CduRows& rows, const OffsetSpec& prev) {
    using namespace offset_detail;
    OffsetSpec spec = prev;
    const bool offsetPage =
        !rows.empty() && UpperCopy(rows[0]).find("OFFSET") != std::string::npos;
    spec.pageSeen = offsetPage;
    if (!offsetPage) {
        spec.insertShown = false;
        return spec;
    }

    // INSERT prompt (bottom right).  The 24-char CDU line truncates it to
    // "INSER" (live dump: "←ERASE           INSER"), so match the stem.
    spec.insertShown = false;
    for (const std::string& r : rows) {
        if (UpperCopy(r).find("INSER") != std::string::npos) {
            spec.insertShown = true;
            break;
        }
    }

    // [ distance side ] - the brackets may be on any row.  The field is only
    // shown while it is being entered (the FMS clears it after INSERT), so a
    // valid value is LATCHED and an empty bracket must not wipe it.
    for (const std::string& r : rows) {
        const std::size_t open = r.find('[');
        const std::size_t close = open == std::string::npos ? std::string::npos
                                                           : r.find(']', open + 1);
        if (open == std::string::npos || close == std::string::npos) continue;
        double dist = 0.0;
        char side = spec.side;
        if (ParseOffsetValue(r.substr(open + 1, close - open - 1), dist, side)) {
            spec.distNm = dist;
            spec.side = side;
        }
        break;
    }

    // Once the value is entered the FMS drops the brackets and prints it bare
    // on the angle row (" 2L                  45°", live 2026-12-16), so the
    // bracket scan above never sees it and the offset stayed unarmed with
    // markers on the right FPLN.  Distance and angle share that row: take
    // everything left of the angle number.  Only a row that actually yields a
    // value ends the scan, so an earlier row that merely carries a degree
    // marker cannot hide the real one.
    for (const std::string& r : rows) {
        const std::size_t deg = FindDegree(r);
        if (deg == std::string::npos) continue;
        std::size_t numStart = deg;
        while (numStart > 0 &&
               (std::isdigit(static_cast<unsigned char>(r[numStart - 1])) ||
                r[numStart - 1] == '.')) {
            --numStart;
        }
        if (numStart == deg) continue;
        double dist = 0.0;
        char side = spec.side;
        if (ParseOffsetValue(r.substr(0, numStart), dist, side)) {
            spec.distNm = dist;
            spec.side = side;
            break;
        }
    }

    // INTC PT ANGLE: the value is on the label row or right below it.
    for (std::size_t i = 0; i < rows.size(); ++i) {
        const std::string u = UpperCopy(rows[i]);
        if (u.find("ANGLE") == std::string::npos) continue;
        bool ok = false;
        double angle = ParseNumberBeforeDegree(rows[i], ok);
        if (!ok && i + 1 < rows.size()) {
            angle = ParseNumberBeforeDegree(rows[i + 1], ok);
        }
        if (ok && angle > 0.0 && angle < 180.0) spec.angleDeg = angle;
        break;
    }

    // START WPT / END WPT: the labels sit on one row and the values on the row
    // below it (24-char CDU lines: "START WPT        END WPT" / " PPOS").
    // Never parse the label row itself: its right-hand label "END WPT" used to
    // be read as the start fix ("ENDWPT").
    for (std::size_t i = 0; i < rows.size(); ++i) {
        const std::string u = UpperCopy(rows[i]);
        if (u.find("START WPT") == std::string::npos) continue;
        const std::size_t endLabel = u.find("END WPT");
        const std::size_t split =
            endLabel != std::string::npos ? endLabel : u.size() / 2;
        spec.startWpt.clear();
        spec.endWpt.clear();
        for (std::size_t j = i + 1; j < rows.size(); ++j) {
            const std::string& vals = rows[j];
            if (TrimCopy(vals).empty()) continue;
            if (UpperCopy(vals).find("WPT") != std::string::npos) break;
            const std::string left = CleanIdent(vals.substr(0, split));
            const std::string right =
                split < vals.size() ? CleanIdent(vals.substr(split)) : std::string();
            if (!left.empty()) spec.startWpt = left;
            if (!right.empty()) spec.endWpt = right;
            break;
        }
        break;
    }

    if (spec.insertShown && spec.distNm > 0.0 && !spec.startWpt.empty() &&
        !spec.endWpt.empty()) {
        spec.armed = true;
    }
    return spec;
}

// Count "<-ENDWPT" marker rows.  Matches both the UTF-8 left arrow and a plain
// '<'.  Used against the scanned right-CDU pages and the live page.
inline int OffsetMarkerCount(const std::vector<std::string>& rows,
                             const std::string& endWpt) {
    if (endWpt.empty()) return 0;
    const std::string end = offset_detail::CleanIdent(endWpt);
    int count = 0;
    for (const std::string& r : rows) {
        const bool arrow = r.find("\xE2\x86\x90") != std::string::npos ||
                           r.find('<') != std::string::npos;
        if (!arrow) continue;
        const std::string ident = offset_detail::CleanIdent(r);
        if (ident.empty()) continue;
        if (ident.find(end) != std::string::npos) ++count;
    }
    return count;
}

} // namespace a333
