// Airbus MCDU FPLN page parser for A330 NAV+.
//
//   <ident>[->]  <UTC>  <SPD/ALT>  <ALT>           waypoint, left aligned
//    <procedure|airway>  BRG|TRK  <deg>  <dist>     leg, indented one space
//
// White indented rows are departure procedures / airways, not waypoints.  The
// leg row under a waypoint leads to the NEXT waypoint and its TRK is the track
// when passing that next point.  So the leg above the active (->) waypoint is
// the leg being flown, the leg below it is the outbound course for turn
// anticipation.  Times may be "----" before performance data is entered, hence
// the indentation test instead of a 4-digit time test.
//
// Ported verbatim from the flight-tested Lua prototype (0.2.1-xtk).  Header
// only and free of XPLM so it can be unit-tested on the host.

#pragma once

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "route_model.h"

namespace a333 {

using CduRows = std::vector<std::string>;

inline std::string TrimTrailing(const std::string& s) {
    std::size_t end = s.size();
    while (end > 0 && (s[end - 1] == ' ' || s[end - 1] == '\t')) --end;
    return s.substr(0, end);
}

inline std::string CduSignature(const CduRows& rows) {
    std::string sig;
    for (const std::string& r : rows) {
        sig += r;
        sig += '|';
    }
    return sig;
}

struct FplnItem {
    bool leg = false;
    std::string ident;      // waypoint
    std::string utc;
    bool marked = false;    // carried U+0394 / U+2192 (stripped from ident)
    // U+0394 (delta) only: an OVERFLY fix.  The aircraft must cross it before
    // turning; procedure-entry/exit arrows also set `marked` but not this.
    bool overfly = false;
    int course = 0;         // leg
    int dist = 0;
    // RF (constant-radius) leg: the FPLN prints "<RR> ARC   <arcLen>" on the leg
    // row, e.g. "05 ARC   2NM" between two fixes.  RR is the radius in NM
    // (verified against the ZULS DEP28R geometry: R=5 fits LS803->LS602 to
    // 0.02 NM, R=3 fits LS602->LS606), the trailing number is the arc length.
    // `course` stays the previous leg's TRK, which is the arc's entry tangent.
    bool arc = false;
    double arcRadiusNm = 0.0;
    // Vertical prediction / constraint from the waypoint's SPD/ALT field.
    // A star immediately before ALT marks a constraint; without it ALT is the
    // FMS crossing prediction.  Both are useful to the continuous VNAV path.
    int altFt = 0;
    bool altValid = false;
    lvnv::AltConstraint altConstraint = lvnv::AltAt;
    bool altIsConstraint = false;
    int estSpeedKt = 0;
    bool speedValid = false;       // plain knots only; Mach and --- are invalid
    int constraintSpeedKt = 0;     // reserved: A333 speed control is not enabled
};

// The Calibra/X-Plane MCDU marks two different things on an FPLN page:
// U+0394 (delta) = an OVERFLY fix, U+2192 (arrow) = the procedure/airway entry
// and exit fixes (the same arrow at both ends, so a page can carry several).
// Neither marks the active waypoint: on Airbus the active fix is simply the
// waypoint row BELOW the leg row being flown (e.g. SS303 under the PIKAS1
// BRG288 leg).  Markers are therefore stripped and otherwise ignored.
// A HOLD pseudo-row ("HOLD R  0732  250/ HOLD*"): the hold fix is the waypoint
// row directly above it (Airbus).  The row itself is not a waypoint/leg, so it
// is kept out of `items`.  Its right-hand field is the hold status:
//   blank   no exit condition entered yet (live: at the fix, before the hold),
//   EXIT    the hold is programmed / being flown,
//   HOLD    the FMS is LEAVING the hold (user-confirmed 2026-12-12 23:2x).
// The field flips as the flight progresses, so it is recorded per scan and
// logged, but it must not gate the hold hand-over.
struct FplnHold {
    std::string fix;
    bool armed = false;   // right-hand field reads HOLD = leaving the hold
};

struct FplnPage {
    std::string title;
    std::vector<FplnItem> items;
    int active = -1;
    std::string activeIdent;
    bool hasPrevCourse = false;
    int prevCourse = 0;
    bool hasNextCourse = false;
    int nextCourse = 0;
    int nextDist = 0;
    // Waypoint on the far side of the next leg (the "TO" of the leg following
    // the active fix), so the UI can name the next point instead of only
    // printing its course.
    std::string nextIdent;
    double courseAtParse = 0.0;
    std::vector<FplnHold> holds;
};

inline double TurnDelta(double fromDeg, double toDeg) {
    double d = toDeg - fromDeg;
    if (d > 180.0) d -= 360.0;
    else if (d < -180.0) d += 360.0;
    return d;
}

namespace detail {

inline bool IsSpaceByte(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

inline bool IsDigitByte(char c) { return c >= '0' && c <= '9'; }

// Top-of-climb / top-of-descent / deceleration are vertical profile
// annotations, not lateral fixes.  Their rows also carry UTC and SPD/ALT, so
// without this explicit exclusion they satisfy the ordinary waypoint-row
// grammar below.  Keep other parenthesized rows (for example LIM/SPD) under
// their existing rules.
inline bool IsVerticalProfilePseudoWaypoint(const std::string& ident) {
    return ident == "(T/C)" || ident == "(T/D)" || ident == "(DECEL)";
}

// Parenthesized rows such as (LIM), (SPD), (INTC) or (500) are annotations /
// program placeholders, never a lateral fix.  They remain in `items` because
// vertical constraints are read from them (or because callers already filter
// them), but they must not become the fix of a following HOLD row.  The route
// builder's IsPlaceholderRow and the guidance engine's placeholderIdent agree
// with this test.  Live 2026-12-19 1.0.4 HSH: after HOLD AT HSH the page read
// `HSH / (SPD) / (LIM) 0626 250/10000 / C014 TRK187 27 / HOLD R ...`; taking
// the row "directly above" the HOLD made the hold fix `(LIM)`, so no active-fix
// comparison with HSH ever matched and the plugin kept flying its own route.
inline bool IsPlaceholderPseudoWaypoint(const std::string& ident) {
    return ident.size() >= 3 && ident.front() == '(' && ident.back() == ')';
}

// Three digits, then any non-digits, then the distance digits.  Mirrors the Lua
// pattern (%d%d%d)%D*(%d+).
inline bool ParseDegDist(const std::string& s, std::size_t i, int& deg, int& dist) {
    const std::size_t n = s.size();
    if (i + 3 > n) return false;
    if (!IsDigitByte(s[i]) || !IsDigitByte(s[i + 1]) || !IsDigitByte(s[i + 2])) {
        return false;
    }
    deg = (s[i] - '0') * 100 + (s[i + 1] - '0') * 10 + (s[i + 2] - '0');
    i += 3;
    while (i < n && !IsDigitByte(s[i])) ++i;
    if (i >= n) return false;
    int value = 0;
    const std::size_t start = i;
    while (i < n && IsDigitByte(s[i])) {
        value = value * 10 + (s[i] - '0');
        ++i;
    }
    if (i == start) return false;
    dist = value;
    return true;
}

inline bool IsBrgOrTrk(const std::string& s, std::size_t i) {
    if (i + 3 > s.size()) return false;
    const char a = s[i], b = s[i + 1], c = s[i + 2];
    return (a == 'B' || a == 'T') && b == 'R' && (c == 'G' || c == 'K');
}

inline bool ParsePlainInt(const std::string& s, std::size_t begin,
                          std::size_t end, int& value) {
    while (begin < end && IsSpaceByte(s[begin])) ++begin;
    while (end > begin && IsSpaceByte(s[end - 1])) --end;
    if (begin == end) return false;
    int v = 0;
    for (std::size_t k = begin; k < end; ++k) {
        if (!IsDigitByte(s[k])) return false;
        v = v * 10 + (s[k] - '0');
        if (v > 100000) return false;
    }
    value = v;
    return true;
}

// `rest` starts at the four-character UTC field.  The vertical field is
// SPD/ALT, with optional whitespace after the slash and an optional constraint
// star before ALT.  Only an ordinary integer SPD is knots: .74 is Mach and
// must never enter the knots-based guidance schema.
inline void ParseWaypointVertical(const std::string& rest, FplnItem& item) {
    const std::size_t slash = rest.find('/', 4);
    if (slash == std::string::npos) return;

    int speed = 0;
    if (ParsePlainInt(rest, 4, slash, speed) && speed > 0 && speed <= 500) {
        item.estSpeedKt = speed;
        item.speedValid = true;
    }

    std::size_t i = slash + 1;
    while (i < rest.size() && IsSpaceByte(rest[i])) ++i;
    if (i < rest.size() && rest[i] == '*') {
        item.altIsConstraint = true;
        ++i;
        while (i < rest.size() && IsSpaceByte(rest[i])) ++i;
    }
    bool flightLevel = false;
    if (i + 2 <= rest.size() && rest.compare(i, 2, "FL") == 0) {
        flightLevel = true;
        i += 2;
    }
    while (i < rest.size() && IsSpaceByte(rest[i])) ++i;
    const std::size_t digitBegin = i;
    int rawAlt = 0;
    while (i < rest.size() && IsDigitByte(rest[i])) {
        rawAlt = rawAlt * 10 + (rest[i] - '0');
        if (rawAlt > 100000) return;
        ++i;
    }
    if (i == digitBegin) return;

    // Live A333 pages print 145/192 for 14500/19200 ft, explicit FL284 for
    // 28400 ft, and the low-altitude example 500 for 500 ft.  The 600--900 ft
    // presentation has not been observed yet; retain the same three-digit
    // convention there and let the profile plausibility gates reject a bad
    // path rather than inventing a more specific low-altitude rule.
    const std::size_t digits = i - digitBegin;
    const long alt = flightLevel ? static_cast<long>(rawAlt) * 100L
                                 : (rawAlt == 500 ? 500L
                                    : (digits == 3 ? static_cast<long>(rawAlt) * 100L
                                                   : static_cast<long>(rawAlt)));
    if (alt < -1000L || alt > 60000L) return;
    item.altFt = static_cast<int>(alt);
    item.altValid = true;
}

} // namespace detail

inline FplnPage ParseFpln(const CduRows& rows) {
    FplnPage page;
    page.title = rows.empty() ? std::string() : rows[0];
    int lastLegCourse = -1;
    std::string lastWpt;
    // Only a leg split by a filtered (T/C)/(T/D) row is joined.  A waypoint row
    // that fails to parse (DISCONTINUITY, junk) must NOT let two unrelated legs
    // merge: normal approach procedures put discontinuities between legs.
    bool mergeNextLeg = false;

    // A pseudo-waypoint ((T/C)/(T/D)) is dropped, so a leg split around it
    // arrives as two consecutive leg items (live 2026-12-15: IDBON ->
    // (T/C) "9" + "TRK070 1" for a 10 NM leg, and LS821 -> "20 ARC 1" + "9").
    // Keeping them apart made the last 1 NM fragment the whole leg, the exit
    // fix was projected 1 NM from the previous fix, the track "passed" it at
    // once and the guidance turned to the leg after it (user: sudden hard
    // right turn).  Join them: distances add up, the later segment owns the
    // course, and an ARC keeps its radius.  mergeNextLeg makes this apply ONLY
    // to the pseudo-waypoint split, never to two legs that merely follow each
    // other after an unparsed row.
    auto pushLeg = [&page, &mergeNextLeg](const a333::FplnItem& item) {
        if (mergeNextLeg && !page.items.empty() && page.items.back().leg) {
            a333::FplnItem& prev = page.items.back();
            prev.dist += item.dist;
            if (item.course != 0) prev.course = item.course;
            if (item.arc) {
                prev.arc = true;
                prev.arcRadiusNm = item.arcRadiusNm;
            }
            mergeNextLeg = false;
            return;
        }
        mergeNextLeg = false;
        page.items.push_back(item);
    };

    for (int row = 1; row < static_cast<int>(rows.size()); ++row) {
        const std::string& s = rows[row];
        if (s.empty()) continue;

        std::size_t lead = 0;
        while (lead < s.size() && detail::IsSpaceByte(s[lead])) ++lead;

        if (lead > 0) {
            // Indented row: a leg (procedure / airway / TRK).
            std::size_t i = lead;
            const std::size_t nameStart = i;
            while (i < s.size() && !detail::IsSpaceByte(s[i])) ++i;
            const std::string name = s.substr(nameStart, i - nameStart);

            int deg = 0;
            int dist = 0;
            bool parsed = false;
            std::size_t j = i;
            while (j < s.size() && detail::IsSpaceByte(s[j])) ++j;
            // RF leg ("05 ARC   2NM"): leading two digits = radius in NM.  It is
            // a leg with no TRK, so its course stays the previous leg's (the
            // entry tangent) and the waypoint below it is the arc's exit fix.
            if (!name.empty() && j > i && s.compare(j, 3, "ARC") == 0) {
                bool radiusDigits = true;
                for (char c : name) {
                    if (!detail::IsDigitByte(c)) radiusDigits = false;
                }
                if (radiusDigits) {
                    double radius = 0.0;
                    for (char c : name) radius = radius * 10.0 + (c - '0');
                    int arcLen = 0;
                    std::size_t k = j + 3;
                    // Some ARC rows print the entry tangent before the length
                    // ("20 ARC BRG085  1"); the trailing number is the arc
                    // length, not the tangent's degrees.
                    while (k < s.size() && detail::IsSpaceByte(s[k])) ++k;
                    if (s.compare(k, 3, "BRG") == 0 || s.compare(k, 3, "TRK") == 0) {
                        k += 3;
                        while (k < s.size() && !detail::IsDigitByte(s[k])) ++k;
                        while (k < s.size() && detail::IsDigitByte(s[k])) ++k;
                    }
                    while (k < s.size() && !detail::IsDigitByte(s[k])) ++k;
                    while (k < s.size() && detail::IsDigitByte(s[k])) {
                        arcLen = arcLen * 10 + (s[k] - '0');
                        ++k;
                    }
                    // An ARC row stays an ARC even when its printed length
                    // rounds to 0; the CIFP lookup only runs for rows the FMS
                    // labels ARC, so losing the flag would drop the RF leg.
                    if (radius >= 0.3) {
                        FplnItem item;
                        item.leg = true;
                        item.arc = true;
                        item.arcRadiusNm = radius;
                        item.course = lastLegCourse >= 0 ? lastLegCourse : 0;
                        item.dist = arcLen;
                        pushLeg(item);
                        continue;
                    }
                }
            }
            if (!name.empty() && j > i && detail::IsBrgOrTrk(s, j)) {
                j += 3;
                while (j < s.size() && detail::IsSpaceByte(s[j])) ++j;
                parsed = detail::ParseDegDist(s, j, deg, dist);
            }
            if (!parsed) {
                // Nameless leg row, e.g. "        TRK325  82" or the DIR page's
                // "        BRG339   53" (no procedure name in front).
                std::size_t k = lead;
                if (s.compare(k, 3, "TRK") == 0 || s.compare(k, 3, "BRG") == 0) {
                    k += 3;
                    while (k < s.size() && detail::IsSpaceByte(s[k])) ++k;
                    parsed = detail::ParseDegDist(s, k, deg, dist);
                }
            }
            if (!parsed && !name.empty() && name[0] != '(') {
                // Distance-only continuation row, e.g. "        19" (the whole
                // first token is the distance; Airbus omits the course on a
                // same-course leg).  Seen on the DIR page under PIKAS.
                bool allDigits = true;
                for (char c : name) {
                    if (!detail::IsDigitByte(c)) {
                        allDigits = false;
                        break;
                    }
                }
                if (allDigits) {
                    int value = 0;
                    for (char c : name) value = value * 10 + (c - '0');
                    if (value > 0) {
                        deg = lastLegCourse >= 0 ? lastLegCourse : 0;
                        dist = value;
                        parsed = true;
                    }
                }
            }
            if (!parsed && !name.empty() && name[0] != '(') {
                // Airbus omits the course when a leg continues the previous
                // one (" PIKAS1            7").  Constraint rows such as
                // "(SPD) 6" start with '(' and are not legs.
                std::size_t k = i;
                while (k < s.size() && !detail::IsDigitByte(s[k])) ++k;
                if (k < s.size()) {
                    int value = 0;
                    while (k < s.size() && detail::IsDigitByte(s[k])) {
                        value = value * 10 + (s[k] - '0');
                        ++k;
                    }
                    if (value > 0) {
                        deg = lastLegCourse >= 0 ? lastLegCourse : 0;
                        dist = value;
                        parsed = true;
                    }
                }
            }
            if (parsed) {
                // Rows carrying the OFFSET marker ("←NIVIK BRG118° 7") print the
                // marker's own bearing, not the leg course.  Using it as the
                // course made the guidance plan a fake turn at the next fix
                // (live 2026-12-16: 161.8 deg left right after WY, course 338
                // versus a printed BRG118/176).  Keep the previous leg course
                // and only take the distance.
                if (s.find("\xE2\x86\x90") != std::string::npos ||
                    s.find('<') != std::string::npos) {
                    deg = lastLegCourse >= 0 ? lastLegCourse : 0;
                }
                FplnItem item;
                item.leg = true;
                item.course = deg;
                item.dist = dist;
                pushLeg(item);
                lastLegCourse = deg;
            }
            continue;
        }

        // Left-aligned row: a waypoint when the second column starts with a
        // 4-digit UTC or "----".
        std::size_t i = 0;
        while (i < s.size() && !detail::IsSpaceByte(s[i])) ++i;
        const std::string wid = s.substr(0, i);
        // (T/C) and (T/D) only annotate the vertical profile.  Never emit them
        // as waypoints or let them become the previous fix for a HOLD row.
        if (detail::IsVerticalProfilePseudoWaypoint(wid)) {
            mergeNextLeg = !page.items.empty() && page.items.back().leg;
            continue;
        }
        // HOLD pseudo-row ("HOLD R  0733 ..."): the hold fix is the most recent
        // real waypoint row above it.  Parenthesized annotations such as (LIM)
        // sitting between the fix and the hold row must not replace it.
        if (wid.compare(0, 4, "HOLD") == 0) {
            mergeNextLeg = false;
            if (!lastWpt.empty()) {
                FplnHold hold;
                hold.fix = lastWpt;
                // Right-hand field: "HOLD*" armed, "EXIT*" not entered, blank
                // when no exit condition is set.  The row label itself is the
                // only other "HOLD" on the line, hence the search from 1.
                hold.armed = s.find("HOLD", 1) != std::string::npos;
                page.holds.push_back(hold);
            }
            // The leg row(s) between the hold fix and the HOLD marker describe
            // the hold itself (its course/pattern, e.g. "C282° TRK186° 65"),
            // not the route.  Drop them, so the route continues with the leg
            // AFTER the HOLD row (full page: PIMOL / C282 TRK186 65 / HOLD R /
            // A593 TRK331 16 / XUTGU -> PIMOL -> 331/16 -> XUTGU).
            while (!page.items.empty() && page.items.back().leg) {
                page.items.pop_back();
            }
            continue;
        }
        while (i < s.size() && detail::IsSpaceByte(s[i])) ++i;
        if (i >= s.size()) continue;
        const std::string rest = s.substr(i);
        bool utcOk = rest.size() >= 4;
        if (utcOk) {
            const std::string utc = rest.substr(0, 4);
            utcOk = utc == "----";
            if (!utcOk) {
                utcOk = true;
                for (int k = 0; k < 4; ++k) {
                    if (!detail::IsDigitByte(utc[static_cast<std::size_t>(k)])) utcOk = false;
                }
            }
        }
        if (!utcOk) {
            mergeNextLeg = false;
            continue;
        }

        FplnItem item;
        item.leg = false;
        item.utc = rest.substr(0, 4);
        detail::ParseWaypointVertical(rest, item);
        static const std::string kArrow = "\xE2\x86\x92";   // U+2192 right arrow
        static const std::string kArrowL = "\xE2\x86\x90";  // U+2190 left arrow
        static const std::string kDelta = "\xCE\x94";       // U+0394 delta
        static const std::string kInc = "\xE2\x88\x86";     // U+2206 increment
        item.ident = wid;
        const std::size_t arrow = item.ident.find(kArrow);
        const std::size_t arrowL = item.ident.find(kArrowL);
        const std::size_t delta = item.ident.find(kDelta);
        const std::size_t inc = item.ident.find(kInc);
        item.marked = arrow != std::string::npos || arrowL != std::string::npos ||
                      delta != std::string::npos || inc != std::string::npos;
        item.overfly = delta != std::string::npos;
        if (arrow != std::string::npos) item.ident.erase(arrow, kArrow.size());
        // The left arrow marks the other end of the same procedure/airway
        // segment (live: "LS803←", "LS608←"); without stripping it the ident
        // never resolves in the nav database.
        if (arrowL != std::string::npos) item.ident.erase(arrowL, kArrowL.size());
        if (delta != std::string::npos) item.ident.erase(delta, kDelta.size());
        if (inc != std::string::npos) item.ident.erase(inc, kInc.size());
        if (!detail::IsPlaceholderPseudoWaypoint(item.ident)) {
            lastWpt = item.ident;
        }
        mergeNextLeg = false;
        page.items.push_back(item);
    }

    return page;
}

// Stable identity of a parsed FPLN page for scan bookkeeping.  The CDU
// continuously rewrites the active leg's BRG/TRK prediction and its rounded
// distance while the aircraft moves through a turn, so neither the raw CDU
// text nor the leg course/dist columns are a page identity.  During the
// 2026-12-19 ZSPD RWY34L departure the BRG changed on every 0.3 s page read;
// the scan thought every press of Page Down produced a new page, collected the
// same FPLN page six times and committed 48 rows instead of 8 (a duplicated
// route with a phantom next leg back to the runway).  Compare only the stable
// structure here: waypoint identifiers, the pattern of legs and holds.  Callers
// that also need the HOLD armed flag for content-edit detection append it
// separately.
inline std::string FplnPageIdentity(const CduRows& rows) {
    const FplnPage p = ParseFpln(rows);
    std::string s;
    for (const FplnItem& it : p.items) {
        if (it.leg) {
            s += it.arc ? 'A' : 'L';
        } else {
            s += 'W';
            s += it.ident;
        }
        s += '|';
    }
    for (const FplnHold& h : p.holds) {
        s += 'H';
        s += h.fix;
        s += '|';
    }
    return s;
}

// Index of the leg row the aircraft is flying: its course matches the FMS
// course, and (first pass) the remaining distance still fits inside the leg.
inline int FindActiveLegItem(const FplnPage& page, double courseMag, double distNm) {
    int best = -1;
    double bestErr = 15.0;
    for (int pass = 0; pass < 2 && best < 0; ++pass) {
        for (int i = 0; i < static_cast<int>(page.items.size()); ++i) {
            const FplnItem& it = page.items[static_cast<std::size_t>(i)];
            if (!it.leg) continue;
            const double err =
                std::abs(TurnDelta(static_cast<double>(it.course), courseMag));
            if (err >= bestErr) continue;
            if (pass == 0 && it.dist > 0 && distNm > it.dist + 2.0) continue;
            bestErr = err;
            best = i;
        }
    }
    return best;
}

// Airbus rule: the active fix is the waypoint row BELOW the active leg row.
// Markers (overfly delta, procedure entry/exit arrow) play no part.
inline bool SelectActiveByLegCourse(FplnPage& page, double courseMag, double distNm) {
    const int k = FindActiveLegItem(page, courseMag, distNm);
    if (k < 0) return false;
    int wpt = -1;
    for (int i = k + 1; i < static_cast<int>(page.items.size()); ++i) {
        if (!page.items[static_cast<std::size_t>(i)].leg) {
            wpt = i;
            break;
        }
    }
    if (wpt < 0) return false;
    page.active = wpt;
    page.activeIdent = page.items[static_cast<std::size_t>(wpt)].ident;
    page.hasPrevCourse = true;
    page.prevCourse = page.items[static_cast<std::size_t>(k)].course;
    page.hasNextCourse = false;
    page.nextCourse = 0;
    page.nextDist = 0;
    for (int i = wpt + 1; i < static_cast<int>(page.items.size()); ++i) {
        if (page.items[static_cast<std::size_t>(i)].leg) {
            page.hasNextCourse = true;
            page.nextCourse = page.items[static_cast<std::size_t>(i)].course;
            page.nextDist = page.items[static_cast<std::size_t>(i)].dist;
            for (int j = i + 1; j < static_cast<int>(page.items.size()); ++j) {
                if (!page.items[static_cast<std::size_t>(j)].leg) {
                    page.nextIdent = page.items[static_cast<std::size_t>(j)].ident;
                    break;
                }
            }
            break;
        }
    }
    return true;
}

} // namespace a333
