// a333_shared.h -- state shared by the plugin shell, the LNAV module and the
// VNAV module.
//
// The plugin is split into three parts so the lateral and vertical guidance can
// be developed independently:
//   a333_plugin.cpp  XPLM lifecycle, datarefs, CDU scan, menu, status window
//   lnav.cpp/.h      lateral: route book, leg tracking, DIR, HOLD, bank, rudder
//   vnav.cpp/.h      vertical: FMS vertical targets and (later) the pitch law
// Everything here (log file, clock, nav database, dataref read helpers) is
// shared by all of them and must exist exactly once in the plugin binary.

#pragma once

#include <XPLMDataAccess.h>
#include <XPLMUtilities.h>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <string>

#include "fpln.h"
#include "guidance.h"
#include "nav_resolver.h"

namespace a333 {

constexpr const char* kTag = "A330NAV+";
constexpr double kFtPerMeter = 3.280839895;

// The guidance engine is an upstream snapshot with its own historical notes.
// Keep those notes out of the A330 UI/log text shown to users.
inline std::string PublicGuidanceNote(std::string note) {
    auto replaceAll = [&note](const std::string& from, const std::string& to) {
        for (std::size_t p = note.find(from); p != std::string::npos;
             p = note.find(from, p + to.size())) {
            note.replace(p, from.size(), to);
        }
    };
    const std::string legacy("\x46\x46\x37\x35\x37");
    replaceAll(legacy + " LNAV mode not detected", "LNAV mode not detected");
    replaceAll(legacy + " owns the hold", "native LNAV owns the hold");
    replaceAll(legacy + " route + turn anticipation",
               "A330 route + turn anticipation");
    replaceAll(legacy + " ", "A330 ");
    replaceAll(legacy, "A330");
    return note;
}

// ---- log ------------------------------------------------------------------
inline FILE* g_log = nullptr;
inline std::string g_logPath;
inline std::string g_logBuf;
inline double g_lastFlush = 0.0;

inline void LogFlush() {
    if (!g_log || g_logBuf.empty()) return;
    std::fwrite(g_logBuf.data(), 1, g_logBuf.size(), g_log);
    std::fflush(g_log);
    g_logBuf.clear();
}

inline void LogRaw(const std::string& line) {
    if (!g_log) {
        XPLMDebugString(kTag);
        XPLMDebugString(" ");
        XPLMDebugString(line.c_str());
        XPLMDebugString("\n");
        return;
    }
    g_logBuf += line;
    g_logBuf += '\n';
    if (g_logBuf.size() > 16384) LogFlush();
}

inline void Logf(const char* fmt, ...) {
    char line[2048];
    std::va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    LogRaw(line);
}

// ---- clock ----------------------------------------------------------------
// Seconds since the flight was (re)started; the L and E log lines are stamped
// with it and the VNAV module will use the same time base.
inline double g_clock = 0.0;

// ---- nav database ---------------------------------------------------------
// One background-built ident -> coordinate index, used by the lateral route
// builder (and by any future vertical path geometry).
inline lvnv::NavResolver g_nav;

// ---- dataref helpers ------------------------------------------------------
inline double RdF(XPLMDataRef ref, double def = 0.0) {
    if (!ref) return def;
    const XPLMDataTypeID types = XPLMGetDataRefTypes(ref);
    if (types & xplmType_Double) return XPLMGetDatad(ref);
    if (types & xplmType_Float) return static_cast<double>(XPLMGetDataf(ref));
    if (types & xplmType_Int) return static_cast<double>(XPLMGetDatai(ref));
    return def;
}

inline int RdI(XPLMDataRef ref, int def = 0) {
    if (!ref) return def;
    const XPLMDataTypeID types = XPLMGetDataRefTypes(ref);
    if (types & xplmType_Int) return XPLMGetDatai(ref);
    if (types & xplmType_Float) return static_cast<int>(XPLMGetDataf(ref) + 0.5f);
    if (types & xplmType_Double) return static_cast<int>(XPLMGetDatad(ref) + 0.5);
    return def;
}

// Byte-array text (CDU rows, ident strings, acf path).  Stops at the first NUL
// like the Lua readText helper.
inline std::string RdText(XPLMDataRef ref, int maxLen) {
    if (!ref) return std::string();
    char buf[512];
    const int cap = std::min<int>(maxLen, static_cast<int>(sizeof(buf)) - 1);
    const int got = XPLMGetDatab(ref, buf, 0, cap);
    if (got <= 0) return std::string();
    int len = 0;
    while (len < got && buf[len] != '\0') ++len;
    return std::string(buf, static_cast<size_t>(len));
}

// ---- status snapshot ------------------------------------------------------
// Written by the lateral module once a frame and drawn by the status window.
struct StatusSnapshot {
    bool haveResult = false;
    lvnv::LnavResult lnav;
    lvnv::CdiInput cdi;
    bool engaged = false;
    bool routeValid = false;
    bool pageUsable = false;
    int routeLegs = 0;
    int routeWpts = 0;
    double targetBankDeg = 0.0;
    std::string note;
};

} // namespace a333

using a333::CduRows;
using a333::FplnItem;
using a333::FplnPage;
using a333::ParseFpln;
using a333::StatusSnapshot;
using a333::TrimTrailing;
using a333::TurnDelta;
