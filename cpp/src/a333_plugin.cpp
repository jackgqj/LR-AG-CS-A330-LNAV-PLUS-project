//*************************************************************************************--
//* A330 NAV+ for the Calibra/AG/LR A330-200 -- native XPLM plugin
//*
//* Uses the built-in lvnv::Guidance lateral/vertical engine and keeps the A330
//* I/O that was proven in flight with the xLua prototype:
//*   - right-hand MCDU (FMS2) FPLN page read + auto page scan
//*   - A330 GPS CDI (course / distance / cross-track) as the lateral source
//*   - FD roll override (legacy flight_director_roll + override_flightdir_roll)
//*
//* The route snapshot is rebuilt from the FPLN page: the active fix sits at the
//* FMS remaining distance on the current course, the next fix at the next leg's
//* course/distance.  guidance.cpp then flies the fly-by corner geometry,
//* including the turn-lead arc that the Lua prototype had to hand-roll.
//*
//* Log: <X-Plane>/Output/A333NavPlus.log
//**************************************************************************************--

#include <XPLMPlugin.h>
#include <XPLMProcessing.h>
#include <XPLMUtilities.h>
#include <XPLMDataAccess.h>
#include <XPLMDisplay.h>
#include <XPLMGraphics.h>
#include <XPLMMenus.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include "a333_shared.h"
#include "ap_state.h"
#include "fpln.h"
#include "guidance.h"
#include "lnav.h"
#include "nav_resolver.h"
#include "offset.h"
#include "vnav.h"

namespace {

using namespace lvnv;
using namespace a333;

constexpr const char* kBuild = "1.0.19-cpp";
constexpr const char* kLogName = "A333NavPlus.log";

//*************************************************************************************--
//* LOG / DATAREFS
//* The log file, clock and dataref helpers are shared with the LNAV and VNAV
//* modules (a333_shared.h); this file only owns its own dataref table.
//*************************************************************************************--

struct Refs {
    // aircraft state
    XPLMDataRef lat = nullptr, lon = nullptr, elev = nullptr;
    XPLMDataRef truePsi = nullptr, magPsi = nullptr, hpath = nullptr;
    XPLMDataRef gs = nullptr, vs = nullptr, theta = nullptr, phi = nullptr, alpha = nullptr;
    XPLMDataRef onground = nullptr, paused = nullptr;
    XPLMDataRef ias = nullptr, altInd = nullptr, ra = nullptr;
    // autopilot state
    XPLMDataRef apOn = nullptr, ap2On = nullptr, servos = nullptr, servos2 = nullptr;
    XPLMDataRef hmode = nullptr, amode = nullptr;
    XPLMDataRef navst = nullptr, gpss = nullptr;
    // flight director / override
    XPLMDataRef fdRollLeg = nullptr, fdPitchLeg = nullptr;
    XPLMDataRef fdRoll2 = nullptr, fdPitch2 = nullptr;
    XPLMDataRef ovrRoll = nullptr, ovrPitch = nullptr, ovrNav = nullptr;
    XPLMDataRef navSteer = nullptr;
    // GPS / FMS lateral
    XPLMDataRef gpsCourse = nullptr, gpsDistM = nullptr, gpsDot = nullptr, gpsDotNm = nullptr;
    XPLMDataRef gpsFromTo = nullptr, gpsSeq = nullptr;
    XPLMDataRef gpsDistNm = nullptr, gpsXtk = nullptr, gpsDots = nullptr, gpsToId = nullptr;
    XPLMDataRef gpsTimeMin = nullptr, gpsSpeed = nullptr;
    XPLMDataRef magvar = nullptr;
    // Airbus FMA outputs
    XPLMDataRef fmaHdg = nullptr, fmaAlt = nullptr, navArm = nullptr;
    // identity
    XPLMDataRef acfPath = nullptr;
    // CDU screens (left = pilot, right = first officer)
    XPLMDataRef cdu1[16] = {};
    XPLMDataRef cdu2[16] = {};
    // rudder turn coordination
    XPLMDataRef rudderTrim = nullptr;
    XPLMDataRef beta = nullptr;
    // commands
    XPLMCommandRef fms2Down = nullptr, fms2Up = nullptr;
};

Refs R;

// Remaining distance to the FMS active fix, used by the page selection.  The
// lateral module has its own copy; this one keeps the CDU scan independent of
// the guidance state.
double LnavDistanceNm() {
    double d = RdF(R.gpsDistNm);
    if (d <= 0.01) {
        const double speed = RdF(R.gpsSpeed);
        const double minutes = RdF(R.gpsTimeMin);
        d = speed * minutes / 60.0;
    }
    return d;
}

double RdF(XPLMDataRef ref, double def = 0.0) {
    if (!ref) return def;
    const XPLMDataTypeID types = XPLMGetDataRefTypes(ref);
    if (types & xplmType_Double) return XPLMGetDatad(ref);
    if (types & xplmType_Float) return static_cast<double>(XPLMGetDataf(ref));
    if (types & xplmType_Int) return static_cast<double>(XPLMGetDatai(ref));
    return def;
}

int RdI(XPLMDataRef ref, int def = 0) {
    if (!ref) return def;
    const XPLMDataTypeID types = XPLMGetDataRefTypes(ref);
    if (types & xplmType_Int) return XPLMGetDatai(ref);
    if (types & xplmType_Float) return static_cast<int>(XPLMGetDataf(ref) + 0.5f);
    if (types & xplmType_Double) return static_cast<int>(XPLMGetDatad(ref) + 0.5);
    return def;
}

// Byte-array text (CDU rows, ident strings, acf path).  Stops at the first NUL
// like the Lua readText helper.
std::string RdText(XPLMDataRef ref, int maxLen) {
    if (!ref) return std::string();
    char buf[512];
    const int cap = std::min<int>(maxLen, static_cast<int>(sizeof(buf)) - 1);
    const int got = XPLMGetDatab(ref, buf, 0, cap);
    if (got <= 0) return std::string();
    int len = 0;
    while (len < got && buf[len] != '\0') ++len;
    return std::string(buf, static_cast<size_t>(len));
}

//*************************************************************************************--
//* CDU TEXT
//*************************************************************************************--

using CduRows = a333::CduRows;
using a333::CduSignature;
using a333::FplnItem;
using a333::FplnPage;
using a333::FplnPageIdentity;
using a333::ParseFpln;
using a333::SelectActiveByLegCourse;
using a333::TrimTrailing;
using a333::TurnDelta;

CduRows ReadCdu(XPLMDataRef refs[16]) {
    CduRows rows;
    rows.reserve(16);
    for (int i = 0; i < 16; ++i) rows.push_back(TrimTrailing(RdText(refs[i], 24)));
    return rows;
}

void DumpCdu(const char* tag, const CduRows& rows) {
    for (int i = 0; i < static_cast<int>(rows.size()); ++i) {
        if (!rows[i].empty()) Logf("%s%d|%s", tag, i, rows[i].c_str());
    }
}

// Content signature of a page: stable waypoint/leg structure + HOLD armed
// flag.  The raw CduSignature includes UTC / SPD / ALT columns that change
// every second, and the active leg's printed BRG/TRK + rounded distance are
// recalculated on every frame or turn (live 2026-12-19 ZSPD34L: BRG went
// 350,...344,341,338,334,328 within 1 s) — using those made every 5 s poll look
// like a pilot edit and made a six-read scan collect the same page six times.
// FplnPageIdentity keeps only ident/leg-pattern/hold-fix; append the HOLD field
// here because EXIT -> HOLD flips must still trigger a rescan.
std::string PageContentSig(const CduRows& rows) {
    const FplnPage p = ParseFpln(rows);
    std::string s = FplnPageIdentity(rows);
    // The hold field flips EXIT -> HOLD when the FMS arms the hold; that edit
    // must trigger a rescan or the book keeps the unarmed copy.
    for (const a333::FplnHold& h : p.holds) {
        s += h.armed ? 'H' : 'X';
        s += h.fix;
        s += '|';
    }
    return s;
}

//*************************************************************************************--
//* FMS "TO WAYPOINT" PROBE (read only)
//*
//* Selecting the active leg from the CDI course + distance is what makes the
//* sequencing frames so hard: the FMS changes the course at its turn lead but
//* keeps gps_dme_distance_nm on the old fix.  If the FMS publishes the active
//* waypoint anywhere we can match it to the book directly.  This probe lists
//* every candidate dataref once, then logs their values once a second so a
//* single flight tells us what is actually available (gps_dme_id has always
//* been empty; gps_fromto / gps_sequencing were still unknown).
//*************************************************************************************--

struct FmsProbe {
    bool init = false;
    XPLMDataRef fromto = nullptr;
    XPLMDataRef seq = nullptr;
    XPLMDataRef dmeId = nullptr;
    XPLMDataRef dmeIdLegacy = nullptr;
    XPLMDataRef toId = nullptr;
    XPLMDataRef destId = nullptr;
};
FmsProbe P;
double g_fmsProbeT = 0.0;

void FmsProbeInit() {
    if (P.init) return;
    P.init = true;
    static const char* kNames[] = {
        "sim/cockpit/radios/gps_fromto",
        "sim/cockpit/radios/gps_sequencing",
        "sim/cockpit/radios/gps_dme_id",
        "sim/cockpit2/radios/indicators/gps_fromto",
        "sim/cockpit2/radios/indicators/gps_sequencing",
        "sim/cockpit2/radios/indicators/gps_dme_id",
        "sim/cockpit2/radios/indicators/gps_to_id",
        "sim/cockpit2/radios/indicators/gps_destination_id",
        "sim/cockpit2/radios/indicators/gps_origin_id",
        "sim/cockpit2/fmc/fms_to_waypoint",
        "sim/cockpit2/fmc/fms_active_waypoint",
        "sim/cockpit/fms/fms_to_waypoint",
        "sim/cockpit2/radios/indicators/fms_to_waypoint",
        "sim/cockpit2/radios/indicators/gps_dme_distance_nm",
    };
    for (const char* n : kNames) {
        XPLMDataRef r = XPLMFindDataRef(n);
        Logf("PROBE,%s,found=%d,type=%d,writable=%d", n, r ? 1 : 0,
             r ? static_cast<int>(XPLMGetDataRefTypes(r)) : 0,
             (r && XPLMCanWriteDataRef(r)) ? 1 : 0);
    }
    P.fromto = XPLMFindDataRef("sim/cockpit/radios/gps_fromto");
    P.seq = XPLMFindDataRef("sim/cockpit/radios/gps_sequencing");
    P.dmeId = XPLMFindDataRef("sim/cockpit2/radios/indicators/gps_dme_id");
    P.dmeIdLegacy = XPLMFindDataRef("sim/cockpit/radios/gps_dme_id");
    P.toId = XPLMFindDataRef("sim/cockpit2/radios/indicators/gps_to_id");
    P.destId = XPLMFindDataRef("sim/cockpit2/radios/indicators/gps_destination_id");
    Logf("PROBE,cdu1_0|%s", TrimTrailing(RdText(R.cdu1[0], 24)).c_str());
    Logf("PROBE,cdu1_2|%s", TrimTrailing(RdText(R.cdu1[2], 24)).c_str());
}

void FmsProbeTick(double dt) {
    FmsProbeInit();
    g_fmsProbeT += dt;
    if (g_fmsProbeT < 1.0) return;
    g_fmsProbeT = 0.0;
    const std::string dme2 = RdText(P.dmeId, 12);
    const std::string dmeL = RdText(P.dmeIdLegacy, 12);
    const std::string to = RdText(P.toId, 12);
    const std::string dest = RdText(P.destId, 12);
    const std::string cdu1 = TrimTrailing(RdText(R.cdu1[0], 24));
    Logf("FMSV,fromto=%d,seq=%d,to='%s',dest='%s',dme2='%s',dmeL='%s',cdu1='%s'",
         RdI(P.fromto), RdI(P.seq), to.c_str(), dest.c_str(), dme2.c_str(),
         dmeL.c_str(), cdu1.c_str());
}


//*************************************************************************************--
//* PARSER SELF-TEST
//*************************************************************************************--

// Start-up parser test.  Pure text, no sim access; the same three pages the Lua
// self-test used (live page, pre-departure page, nameless-leg page).
void SelfTestCdu() {
    const char* okText = "PASS";
    std::string detail;

    const CduRows rows1 = {
        " FROM             114 \xE2\x86\x90\xE2\x86\x92",
        "         UTC  SPD/ALT",
        "500     0724  250/*  500",
        " C152   BRG152\xC2\xB0   4",
        "PD311\xE2\x86\x92  0726  250/  5910",
        " PIKAS1 TRK259\xC2\xB0  10",
        "PD302   0728  250/*  \"",
        " (SPD)            6",
        "(LIM)   0730  250/ 10000",
        " PIKAS1 TRK289\xC2\xB0   7NM",
        "PD307   0731  309/*FL127",
        "DEST     UTC  DIST  EFOB",
        "ZBAA    0903   681  10.1",
        "                      \xE2\x86\x91\xE2\x86\x93",
    };
    const CduRows rows2 = {
        " FROM             115 \xE2\x86\x90\xE2\x86\x92",
        "500      ----   ----/  +500",
        " C152    TRK152\xC2\xB0   7",
        "PD311\xE2\x86\x92   ----   ----/ ------",
        " PIKAS1  TRK259\xC2\xB0   10",
        "PD302    ----  *  0/  5910",
        " PIKAS1  TRK289\xC2\xB0   13",
        "PD307    ----   \"/  +8860",
        " PIKAS1            18NM",
        "SS303    ----   \"/  \"",
    };
    const CduRows rows3 = {
        " FROM             115 \xE2\x86\x90\xE2\x86\x92",
        "        TIME  SPD/ALT",
        "ZSPD    ----  ---/    12",
        " (SPD)           15",
        "(LIM)   0003  250/ 10000",
        "        TRK325\xC2\xB0  82",
        "PIKAS\xE2\x86\x92  0733  .78/ FL302",
        " G330   TRK282\xC2\xB0   4NM",
        "UNTAN   0736  .78/ FL341",
    };

    auto fail = [&](const char* what) {
        if (detail.empty()) detail = what;
    };

    {
        FplnPage p = ParseFpln(rows1);
        if (!SelectActiveByLegCourse(p, 151.5, 4.0)) fail("select1");
        if (p.activeIdent != "PD311") fail("active1");
        if (!p.hasPrevCourse || p.prevCourse != 152) fail("prev1");
        if (!p.hasNextCourse || p.nextCourse != 259) fail("next1");
        if (p.nextDist != 10) fail("dist1");
        if (std::abs(TurnDelta(151.5, p.nextCourse) - 107.5) > 0.6) fail("turn1");
        if (p.items.size() < 8) fail("items1");
    }
    {
        FplnPage p = ParseFpln(rows2);
        if (!SelectActiveByLegCourse(p, 151.5, 7.0)) fail("select2");
        if (p.activeIdent != "PD311") fail("active2");
        if (!p.hasPrevCourse || p.prevCourse != 152) fail("prev2");
        if (!p.hasNextCourse || p.nextCourse != 259) fail("next2");
        if (p.nextDist != 10) fail("dist2");
        int wpts = 0;
        for (const FplnItem& it : p.items) {
            if (!it.leg) ++wpts;
        }
        if (wpts != 5) fail("wpts2");
    }
    {
        FplnPage p = ParseFpln(rows3);
        if (!SelectActiveByLegCourse(p, 325.0, 82.0)) fail("select3");
        if (p.activeIdent != "PIKAS") fail("active3");
        if (!p.hasPrevCourse || p.prevCourse != 325) fail("prev3");
        if (!p.hasNextCourse || p.nextCourse != 282) fail("next3");
        if (p.nextDist != 4) fail("dist4");
    }

    if (detail.empty()) Logf("SELFTEST cdu: %s", okText);
    else Logf("SELFTEST cdu: FAIL %s", detail.c_str());
}

//*************************************************************************************--
//* RUNTIME STATE
//*************************************************************************************--
double g_sampleT = 0.0;
double g_turnT = 0.0;
double g_cduT = 0.0;
double g_tickT = 0.0;
double g_modeT = 0.0;
bool g_started = false;
std::string g_acfPath;
std::string g_lastModeSig;
bool g_haveLastCourse = false;
double g_lastCourse = 0.0;
std::string g_cduSig;
std::string g_cdu2Sig;

// Last usable FPLN page.  The lateral module gets it as an argument; the plugin
// keeps it only for the status window and the page parser logs.
FplnPage g_page;
bool g_pageValid = false;

// CDU page stack captured by the running scan.  Committed to the lateral module
// (which owns the route book) only when the scan completes.
std::map<int, CduRows> g_scanPages;

// OFFSET: read-only mirror of the LEFT CDU page.  Accepted offset data lives in
// its own side file so it can never pollute the right-seat FPLN book.
OffsetSpec g_offset;
std::string g_offsetPath;
std::string g_offsetSig;
std::string g_offsetRawSig;          // raw left-page text, for the page dump
std::vector<std::string> g_offsetBookRows;   // rows of the last committed scan
double g_offsetMarkT = 0.0;
double g_offsetPageLogT = -100.0;
int g_offsetMarkers = 0;            // live "<-END" marker count, for the window
// OFFSET 总开关。左 CDU 读取/激活/平移整套逻辑已停用（2026-12-16 用户决定），
// 插件回到"无 OFFSET"行为；改成外部窗口输入后从这里接回。
constexpr bool kOffsetEnabled = false;

// ---- OFFSET 外部输入（状态窗口键盘）-----------------------------------------
// FMS 侧不做 OFFSET：距离/方向/起止点/拦截角全部在本窗口键盘输入，提交后直接
// 交给横向引擎（LnavSetOffset），不需要 FMS 的 ←END 标记，也不要再按 INSERT。
enum OffsetField { kOffDist = 0, kOffSide, kOffStart, kOffEnd, kOffAngle, kOffFieldCount };

struct OffsetInput {
    bool editing = false;
    int field = kOffDist;
    std::string text[kOffFieldCount];
};

OffsetInput g_offIn{false, kOffDist, {"", "R", "", "", "45"}};
OffsetSpec g_offSpec;               // 最近一次提交给横向引擎的偏移
int g_offLineY = -100000;           // 输入行的全局 y（绘制时记录，点击判定用）
int g_lastKeyVk = -1;               // 上一次被接受的按键（重复投递判定）
double g_lastKeyT = 0.0;

std::string g_sysPath;             // X-Plane root, trailing separator
bool g_navLogged = false;

struct ScanState {
    int state = 0;             // 0 idle, 1 paging down, 2 returning up
    double t = 0.0;
    int down = 0;
    int up = 0;
    double last = -1000.0;
    std::string lastSig;
    // Content signature (idents + leg courses/distances) of every captured
    // page.  A rescan is triggered only when the displayed page matches NONE
    // of them, i.e. a waypoint actually changed - no periodic rescan.
    std::map<int, std::string> pageSigs;   // committed by the last scan
    std::map<int, std::string> scanSigs;   // running scan
    // Page (1-based, relative to where the scan started) that holds the active
    // leg: the scan returns here instead of page 1, so the pilot keeps seeing
    // the active waypoint.
    int activePage = 1;
    bool available = false;
    // CDI course/distance seen by the previous idle check, used to notice an FMS
    // sequence while a DIR is active (see UpdateScan).
    double prevDirCourse = 0.0;
    double prevDirDist = 0.0;
    // Right-seat FMS2 left its FPLN pages.  The route book cannot be refreshed
    // while that is true, so lateral guidance is handed back to native LNAV
    // instead of flying an incomplete/stale book (live 2026-12-20: FMS2 stayed
    // on DEST APPR from t=4978 to the end, the book ended at UU505 with no next
    // leg, and the aircraft kept 114 deg while the FMS had sequenced to 024).
    // sourceLostT measures how long it has been unavailable; sourceRescan is
    // set when it returns so a fresh full scan completes before re-engaging.
    double sourceLostT = -1.0;
    bool sourceUnavailable = false;
    bool sourceRescan = false;
};

ScanState S;

// Scan completion bookkeeping (status window "Scan" line).
double g_scanDoneT = -1.0;
int g_scanDonePages = 0;
int g_scanDoneRows = 0;
bool g_scanDoneValid = false;

XPLMWindowID g_window = nullptr;
bool g_windowVisible = true;

// Force the FMS GPS CDI as the lateral source even when the pre-built route is
// usable.  Needed for a direct-to or an offset route, where the FMS path no
// longer matches the page-derived geometry.  Toggled from the menu and handed
// to the lateral module every frame.
bool g_forceCdi = false;

// Master disable: release every override and stop writing anything, without
// unloading the plugin (menu toggle, so the pilot can compare with the native
// LNAV or get out of trouble in flight).
bool g_disabled = false;
//*************************************************************************************--
//* SAMPLE LINE (same fields as the Lua build, so analyze.ps1 keeps working)
//*************************************************************************************--

std::string SampleLine() {
    char buf[1200];
    const std::string toid = TrimTrailing(RdText(R.gpsToId, 16));
    // Vertical fields come from the VNAV module: the lateral part of the plugin
    // does not touch the vertical datarefs at all.
    const VnavSample v = VnavRead();
    const lvnv::VnavResult& vr = VnavGuidanceStatus();
    std::snprintf(
        buf, sizeof(buf),
        "S,t=%.1f,lat=%.6f,lon=%.6f,alt=%.0f,ra=%.0f,ias=%.0f,gs=%.0f,vs=%.0f,"
        "pitch=%.2f,bank=%.2f,hdg=%.1f,trk=%.1f,ap=%d,srv=%d,ap2=%d,srv2=%d,hm=%d,am=%d,"
        "nav=%d,gpss=%d,vnav=%d,vspd=%d,fmsv=%d,fdR=%.2f,fdP=%.2f,"
        "gc=%.1f,gd=%.2f,xdot=%.3f,xnpd=%.3f,gd2=%.2f,xtk=%.3f,dots=%.2f,"
        "gtime=%.2f,gspd=%.0f,mv=%.2f,toid=%s,ft=%d,seq=%d,"
        "vpa=%.2f,vtk=%.0f,fpta=%.0f,tod=%.1f,vmsg=%d,fmaH=%d,fmaA=%d,arm=%d,selAlt=%.0f,"
        "vsrc=%s,vTgt=%.0f,vReq=%.0f,vErr=%.0f,vDev=%.0f,vPTgt=%.2f,vPOut=%.2f,"
        "vTko=%d,vPass=%d,vWr=%d",
        g_clock, RdF(R.lat), RdF(R.lon), RdF(R.altInd), RdF(R.ra),
        RdF(R.ias), RdF(R.gs), RdF(R.vs),
        RdF(R.theta), RdF(R.phi), RdF(R.magPsi), RdF(R.hpath),
        RdI(R.apOn), RdI(R.servos), RdI(R.ap2On), RdI(R.servos2),
        RdI(R.hmode), RdI(R.amode),
        RdI(R.navst), RdI(R.gpss), v.status, v.speedStatus,
        v.fmsVnav, RdF(R.fdRoll2), v.fdPitchDeg,
        RdF(R.gpsCourse), RdF(R.gpsDistM) / 1852.0,
        RdF(R.gpsDot), RdF(R.gpsDotNm),
        RdF(R.gpsDistNm), RdF(R.gpsXtk), RdF(R.gpsDots),
        RdF(R.gpsTimeMin), RdF(R.gpsSpeed), RdF(R.magvar),
        toid.c_str(), RdI(R.gpsFromTo), RdI(R.gpsSeq),
        v.vpaDeg, v.vtkDeg, v.fptaFt,
        v.todNm, v.msg,
        RdI(R.fmaHdg), v.fmaAlt, RdI(R.navArm), v.selAltFt,
        vr.source.empty() ? "-" : vr.source.c_str(), vr.targetAltFt,
        vr.requiredVsFpm, vr.vsErrorFpm, vr.pathErrorFt, vr.pitchTargetDeg,
        VnavPitchOut(), vr.takeover ? 1 : 0, vr.passThrough ? 1 : 0,
        VnavPitchWritten() ? 1 : 0);
    return std::string(buf);
}

//*************************************************************************************--
//* RIGHT MCDU AUTO-PAGE SCAN
//*************************************************************************************--

void Press2(XPLMCommandRef cmd) {
    if (cmd) XPLMCommandOnce(cmd);
}

void ScanStart() {
    const CduRows rows = ReadCdu(R.cdu2);
    // The scan starts from the page the pilot left the FO MCDU on.  Pages are
    // collected into a work map and only committed when the scan completes, so
    // flipping pages never disturbs the route the guidance is flying.
    g_scanPages.clear();
    g_scanPages[1] = rows;
    FplnPage p = ParseFpln(rows);
    const double cur = RdF(R.gpsCourse);
    if (cur != 0.0) SelectActiveByLegCourse(p, cur, LnavDistanceNm());
    if (!p.activeIdent.empty() && p.hasNextCourse) {
        p.courseAtParse = cur;
        g_page = p;
        g_pageValid = true;
        Logf("SC,p1,active=%s,next=%d,dist=%d", p.activeIdent.c_str(), p.nextCourse, p.nextDist);
    }
    // Structural identity, not raw text: the active leg's BRG prediction
    // changes while the page is open (see FplnPageIdentity).
    S.lastSig = FplnPageIdentity(rows);
    S.scanSigs.clear();
    S.scanSigs[1] = PageContentSig(rows);
    S.activePage = 1;
    S.down = 1;
    Press2(R.fms2Down);
    S.state = 1;
    S.t = g_clock;
    Logf("SCAN start");
}

void UpdateScan() {
    if (!S.available) return;
    const double now = g_clock;

    if (S.state == 0) {
        // No on-ground gate: the CDU is scanned before takeoff so the route is
        // pre-built when LNAV engages.
        const CduRows rows = ReadCdu(R.cdu2);
        const bool rightOnFpln =
            !rows.empty() && rows[0].find("FROM") != std::string::npos;
        if (!rightOnFpln) {
            if (S.sourceLostT < 0.0) S.sourceLostT = now;
            if (!S.sourceUnavailable && now - S.sourceLostT >= 0.5) {
                S.sourceUnavailable = true;
                Logf("E,t=%.1f,FMS2 left FPLN page; lateral LNAV released to native until FPLN returns",
                     g_clock);
            }
            return;
        }
        if (S.sourceUnavailable && !S.sourceRescan) {
            // Returning to FPLN is not enough: the cached pageSigs are from the
            // old scan, so force a complete scan before releasing the hold.
            S.sourceRescan = true;
            Logf("E,t=%.1f,FMS2 FPLN page returned; scanning before lateral re-engage",
                 g_clock);
        }
        S.sourceLostT = -1.0;
        if (now - S.last < 5.0 && !S.sourceRescan) return;
        // Rescan ONLY when a waypoint changed: the displayed page's content
        // signature must match one of the pages captured by the last scan.
        // Course movement, UTC/SPD/ALT updates and elapsed time are ignored
        // (they used to trigger a full rescan every few seconds and reset the
        // leg track each time).
        const std::string sig = PageContentSig(rows);
        bool known = false;
        for (const auto& kv : S.pageSigs) {
            if (kv.second == sig) {
                known = true;
                break;
            }
        }
        // A DIR can sequence without the displayed page changing: the T-P marker
        // lives on FPLN page 1, so the book keeps a stale DIR and the lateral
        // module stays on the finished direct leg.  Live 2026-12-12: the T-P
        // disappeared at t=1614 but no scan ran until t=1848, and the stale DIR
        // rolled the aircraft 25 deg the wrong way 6 NM past the target.  The FMS
        // sequence is visible in the CDI course/distance even when the page text
        // is not, so force one scan for it.
        const double cdiCourse = RdF(R.gpsCourse);
        const double cdiDist = LnavDistanceNm();
        const bool cdiJump =
            (S.prevDirCourse > 0.0 &&
             std::abs(TurnDelta(S.prevDirCourse, cdiCourse)) > 15.0) ||
            (S.prevDirDist > 0.05 && cdiDist > S.prevDirDist + 1.0);
        const bool dirSeq = LnavDirActive() && cdiJump;
        // A leg with no following book row cannot advance.  When the FMS has
        // just sequenced (course/distance jump) this is the scrambled-book-tail
        // case (live 2026-12-15 LS985 -> LS987: 105 s until a manual DIR), not a
        // finished route, so rescan now instead of waiting for the 5 s poll.
        const bool tailSeq = LnavStalledAtTail() && cdiJump;
        S.prevDirCourse = cdiCourse;
        S.prevDirDist = cdiDist;
        const bool firstScan = S.pageSigs.empty();
        if (!firstScan && known && !dirSeq && !tailSeq && !S.sourceRescan) return;
        if (dirSeq) Logf("E,t=%.1f,SCAN forced (DIR sequence gc=%.1f gd=%.2f)",
                         g_clock, cdiCourse, cdiDist);
        if (tailSeq) Logf("E,t=%.1f,SCAN forced (no next leg gc=%.1f gd=%.2f)",
                          g_clock, cdiCourse, cdiDist);
        ScanStart();
        return;
    }

    if (now - S.t < 0.30) return;
    S.t = now;

    if (S.state == 1) {
        const CduRows rows = ReadCdu(R.cdu2);
        // Compare parsed structure, not raw text: the BRG/rounded distance on
        // the active leg keeps changing while the scan presses Page Down, so
        // a text comparison treated the same page as six new pages (live
        // 2026-12-19 leading to BK rows=48 with a duplicated route).
        const std::string sig = FplnPageIdentity(rows);
        // Only FPLN pages carry "FROM" on the title row.  Scrolling past the
        // end of the stack used to capture other FMS pages and splice their
        // rows into the route book (live 2026-12-16: 6 pages / 48 rows, then a
        // wrong 187 deg leg after HC602 and a hard left turn).
        const bool fplnPage =
            !rows.empty() && rows[0].find("FROM") != std::string::npos;
        if (sig == S.lastSig || S.down >= 6 || !fplnPage) {
            // Return to the page that holds the active leg, not page 1.
            S.up = std::max(0, S.down - S.activePage + (fplnPage ? 0 : 1));
            Logf("SCAN stop %s (down=%d, up=%d, rows=%d)",
                 fplnPage ? "repeat" : "non-FPLN page", S.down, S.up,
                 static_cast<int>(rows.size()));
            S.state = 2;
            return;
        }
        S.lastSig = sig;
        g_scanPages[S.down + 1] = rows;
        S.scanSigs[S.down + 1] = PageContentSig(rows);
        FplnPage p = ParseFpln(rows);
        const double cur = RdF(R.gpsCourse);
        if (cur != 0.0) SelectActiveByLegCourse(p, cur, LnavDistanceNm());
        if (!p.activeIdent.empty() && p.hasNextCourse) {
            p.courseAtParse = cur;
            g_page = p;
            g_pageValid = true;
            S.activePage = S.down + 1;
            Logf("SC,p%d,active=%s,next=%d,dist=%d", S.down + 1, p.activeIdent.c_str(),
                 p.nextCourse, p.nextDist);
        }
        Press2(R.fms2Down);
        ++S.down;
        return;
    }

    if (S.up > 0) {
        Press2(R.fms2Up);
        --S.up;
    } else {
        // Scan complete: commit the captured page stack and rebuild the book
        // once, so the route never changes while pages are being flipped.  The
        // book itself belongs to the lateral module.
        if (!g_scanPages.empty()) {
            LnavCommitPages(g_scanPages);
            // Keep the raw rows so the OFFSET marker check can look at every
            // scanned page, not only the live one.
            g_offsetBookRows.clear();
            for (const auto& kv : g_scanPages) {
                for (const std::string& row : kv.second) g_offsetBookRows.push_back(row);
            }
            Logf("BK,pages=%d,rows=%d,valid=%d,armedholds=%d", LnavBookPages(),
                 LnavBookRows(), LnavBookValid() ? 1 : 0,
                 LnavHoldCount());
        }
        g_scanDoneT = now;
        g_scanDonePages = LnavBookPages();
        g_scanDoneRows = LnavBookRows();
        g_scanDoneValid = LnavBookValid();
        S.pageSigs = S.scanSigs;
        Logf("SCAN complete,pages=%d,rows=%d,valid=%d",
             g_scanDonePages, g_scanDoneRows, g_scanDoneValid ? 1 : 0);
        if (S.sourceUnavailable) {
            S.sourceUnavailable = false;
            S.sourceRescan = false;
            Logf("E,t=%.1f,FMS2 FPLN rescan complete; lateral guidance restored",
                 g_clock);
        }
        S.state = 0;
        S.last = now;
    }
}

//*************************************************************************************--
//* LEFT CDU OFFSET (read-only)
//*************************************************************************************--

void OffsetWriteFile(const OffsetSpec& spec) {
    if (g_offsetPath.empty()) return;
    std::FILE* f = std::fopen(g_offsetPath.c_str(), "w");
    if (!f) return;
    std::fprintf(f, "# A330 Nav+ OFFSET (read-only from the left CDU)\n");
    std::fprintf(f,
                 "dist=%.1f\nside=%c\nangle=%.0f\nstart=%s\nend=%s\narmed=%d\nactive=%d\n",
                 spec.distNm, spec.side, spec.angleDeg, spec.startWpt.c_str(),
                 spec.endWpt.c_str(), spec.armed ? 1 : 0, spec.active ? 1 : 0);
    std::fclose(f);
}

void OffsetClearFile() {
    if (!g_offsetPath.empty()) std::remove(g_offsetPath.c_str());
}

int OffsetMarkersNow(const CduRows& liveRight, const std::string& endWpt) {
    int n = OffsetMarkerCount(g_offsetBookRows, endWpt);
    n += OffsetMarkerCount(liveRight, endWpt);
    return n;
}

// The left CDU is READ ONLY: no key is ever pressed on it.  The pilot opens
// OFFSET, fills the distance/angle/start/end and presses INSERT.  The right
// FPLN's "<-END" markers are the authoritative acceptance: the FMS keeps the
// OFFSET page open after INSERT, so the markers alone activate the offset.
void OffsetUpdate(double dt) {
    if (!kOffsetEnabled) return;
    const CduRows left = ReadCdu(R.cdu1);
    const CduRows right = ReadCdu(R.cdu2);
    const bool wasPage = g_offset.pageSeen;
    OffsetSpec parsed = OffsetParseLeftPage(left, g_offset);
    const int markers = OffsetMarkersNow(right, parsed.endWpt);
    g_offsetMarkers = markers;

    if (!parsed.active && !parsed.endWpt.empty() && markers > 0 &&
        (parsed.armed || parsed.distNm > 0.0)) {
        parsed.active = true;
        parsed.rejoining = false;
        Logf("E,t=%.1f,OFFSET active start=%s end=%s dist=%.1f%c angle=%.0f markers=%d",
             g_clock, parsed.startWpt.c_str(), parsed.endWpt.c_str(), parsed.distNm,
             parsed.side, parsed.angleDeg, markers);
    } else if (wasPage && !parsed.pageSeen && parsed.armed && !parsed.active) {
        Logf("E,t=%.1f,OFFSET clear (no markers end=%s)", g_clock,
             parsed.endWpt.c_str());
        parsed = OffsetSpec();
        OffsetClearFile();
        g_offsetSig.clear();
    }
    g_offset = parsed;
    if (!g_offset.pageSeen) g_offsetRawSig.clear();

    if (g_offset.pageSeen) {
        if (g_clock - g_offsetPageLogT >= 1.0) {
            g_offsetPageLogT = g_clock;
            Logf("OFFSET page dist=%.1f side=%c angle=%.0f start=%s end=%s insert=%d armed=%d markers=%d",
                 g_offset.distNm, g_offset.side, g_offset.angleDeg,
                 g_offset.startWpt.c_str(), g_offset.endWpt.c_str(),
                 g_offset.insertShown ? 1 : 0, g_offset.armed ? 1 : 0, markers);
        }
        char sig[160];
        std::snprintf(sig, sizeof(sig), "%.1f/%c/%.0f/%s/%s/%d/%d", g_offset.distNm,
                      g_offset.side, g_offset.angleDeg, g_offset.startWpt.c_str(),
                      g_offset.endWpt.c_str(), g_offset.armed ? 1 : 0,
                      g_offset.active ? 1 : 0);
        if (sig != g_offsetSig) {
            g_offsetSig = sig;
            OffsetWriteFile(g_offset);
        }
        // Raw page dump on ANY page change (not only when the parsed values
        // change): a field the parser rejects, or text typed into the
        // scratchpad, must still leave evidence in the log.  The exact 24-char
        // layout is the only reliable way to fix a column parse.
        const std::string rawSig = CduSignature(left);
        if (rawSig != g_offsetRawSig) {
            g_offsetRawSig = rawSig;
            for (int i = 0; i < 16 && i < static_cast<int>(left.size()); ++i) {
                const std::string t = TrimTrailing(left[i]);
                if (!t.empty()) Logf("OF,%d|%s", i, t.c_str());
            }
        }
        g_offsetMarkT = 0.0;
    } else if (g_offset.active) {
        if (LnavDirActive()) {
            Logf("E,t=%.1f,OFFSET cancel (DIR)", g_clock);
            g_offset.active = false;
            g_offset.armed = false;
            g_offset.rejoining = false;
            OffsetClearFile();
            g_offsetSig.clear();
        } else {
            g_offsetMarkT += dt;
            if (g_offsetMarkT >= 1.0) {
                g_offsetMarkT = 0.0;
                if (g_offset.distNm <= 0.05) {
                    // The page bracket is cleared by the FMS after INSERT, so
                    // measure the offset from the CDI cross-track.  On the
                    // offset line the CDI still shows the distance to the
                    // ORIGINAL course, which is exactly the offset size.
                    const double xtk = RdF(R.gpsXtk);   // + = left of the line
                    if (std::fabs(xtk) > 0.1 && std::fabs(xtk) < 30.0) {
                        g_offset.measuredNm +=
                            0.25 * (std::fabs(xtk) - g_offset.measuredNm);
                        g_offset.side = xtk > 0.0 ? 'L' : 'R';
                        Logf("OFFSET measure dist=%.2f%c cdiXtk=%.2f", g_offset.measuredNm,
                             g_offset.side, xtk);
                    }
                }
                if (OffsetMarkersNow(right, g_offset.endWpt) == 0) {
                    Logf("E,t=%.1f,OFFSET cancel (markers gone end=%s) - rejoining",
                         g_clock, g_offset.endWpt.c_str());
                    g_offset.active = false;
                    g_offset.armed = false;
                    g_offset.rejoining = true;
                    OffsetClearFile();
                    g_offsetSig.clear();
                }
            }
        }
    }
    LnavSetOffset(g_offset);
}

//*************************************************************************************--
//* OFFSET WINDOW INPUT (keyboard; the FMS side does no OFFSET)
//*************************************************************************************--

const char* const kOffFieldNames[kOffFieldCount] = {"dist", "side", "start", "end",
                                                    "angle"};

void OffsetInputReset() {
    g_offIn = OffsetInput{false, kOffDist, {"", "R", "", "", "45"}};
}

// 放弃未提交的输入：输入框回到已生效的偏移，偏移本身不变。
void OffsetInputLoad(const OffsetSpec& spec) {
    OffsetInputReset();
    if (!spec.active) return;
    char b[32];
    std::snprintf(b, sizeof(b), "%.1f", spec.distNm);
    g_offIn.text[kOffDist] = b;
    g_offIn.text[kOffSide] = std::string(1, spec.side);
    g_offIn.text[kOffStart] = "PPOS";
    g_offIn.text[kOffEnd] = spec.endWpt;
    std::snprintf(b, sizeof(b), "%.0f", spec.angleDeg);
    g_offIn.text[kOffAngle] = b;
}

// 提交：构造 OffsetSpec 交给横向引擎。距离为 0（或无效）即取消偏移。
// 起点留空 = 从当前位置（PPOS）开始；终点留空 = 一直到航路末端。
void OffsetInputApply() {
    const double dist = std::atof(g_offIn.text[kOffDist].c_str());
    const double angle = std::atof(g_offIn.text[kOffAngle].c_str());
    OffsetSpec spec;
    if (dist > 0.05) {
        spec.active = true;
        spec.armed = true;
        spec.distNm = dist;
        spec.side = (g_offIn.text[kOffSide] == "L") ? 'L' : 'R';
        spec.startWpt = "PPOS";   // 起点固定为当前位置（起始点自定义已取消）
        spec.endWpt = offset_detail::CleanIdent(g_offIn.text[kOffEnd]);
        spec.angleDeg = (angle > 0.0 && angle < 180.0) ? angle : 45.0;
    }
    g_offSpec = spec;
    LnavSetOffset(g_offSpec);
    Logf("E,t=%.1f,OFFSET input %s dist=%.1f%c angle=%.0f start=%s end=%s", g_clock,
         spec.active ? "apply" : "clear", spec.distNm, spec.side, spec.angleDeg,
         spec.startWpt.c_str(), spec.endWpt.c_str());
    LogFlush();
}

void OffsetInputClear() {
    g_offSpec = OffsetSpec();
    LnavSetOffset(g_offSpec);
    OffsetInputReset();
    Logf("E,t=%.1f,OFFSET input clear", g_clock);
    LogFlush();
}

// 窗口拿到键盘焦点后所有按键都进这里；编辑结束后必须把焦点还给 X-Plane。
void HandleStatusKey(XPLMWindowID, char key, XPLMKeyFlags flags, char vkey, void*,
                     int losingFocus) {
    if (losingFocus) {
        if (g_offIn.editing) OffsetInputLoad(g_offSpec);
        return;
    }
    if (!g_offIn.editing) return;
    const unsigned char vk = static_cast<unsigned char>(vkey);
    const unsigned char c = static_cast<unsigned char>(key);
    // 实飞 2026-12-16：按一次 2 进了两个 2。窗口按键回调对一次物理按键会来两个事件
    //（按下 + 松开，flags 带 xplm_UpFlag），松开不算输入；同一次按键在 30 ms 内的
    // 重复投递也只算一次。每条事件都写日志，便于核对模拟器到底投递了什么。
    const double now = XPLMGetElapsedTime();
    const double dtMs = (now - g_lastKeyT) * 1000.0;
    Logf("OFFSET key vk=%02X c=%02X flags=%d dt=%.0fms", vk, c, flags, dtMs);
    if (flags & xplm_UpFlag) return;
    if (vk == g_lastKeyVk && dtMs < 30.0) return;
    g_lastKeyVk = vk;
    g_lastKeyT = now;
    if (vk == XPLM_VK_ESCAPE) {
        OffsetInputLoad(g_offSpec);
        Logf("OFFSET input cancel");
        XPLMTakeKeyboardFocus(0);
        return;
    }
    if (vk == XPLM_VK_RETURN || vk == XPLM_VK_NUMPAD_ENT) {
        OffsetInputApply();
        g_offIn.editing = false;
        XPLMTakeKeyboardFocus(0);
        return;
    }
    if (vk == XPLM_VK_TAB) {
        const int step = (flags & xplm_ShiftFlag) ? -1 : 1;
        int f = g_offIn.field;
        do {
            f = (f + step + kOffFieldCount) % kOffFieldCount;
        } while (f == kOffStart);   // 起点固定 PPOS，不是可编辑字段
        g_offIn.field = f;
        return;
    }
    if (vk == XPLM_VK_BACK) {
        if (g_offIn.field == kOffStart) return;
        std::string& t = g_offIn.text[g_offIn.field];
        if (!t.empty()) t.pop_back();
        return;
    }
    if (vk == XPLM_VK_DELETE) {
        OffsetInputClear();
        XPLMTakeKeyboardFocus(0);
        return;
    }
    // 数字/字母直接进当前字段（小键盘数字没有字符，走虚拟键）。
    char ch = 0;
    if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
        c == '.') {
        ch = static_cast<char>(std::toupper(c));
    } else if (vk >= XPLM_VK_NUMPAD0 && vk <= XPLM_VK_NUMPAD9) {
        ch = static_cast<char>('0' + (vk - XPLM_VK_NUMPAD0));
    }
    if (ch == 0) return;
    std::string& t = g_offIn.text[g_offIn.field];
    switch (g_offIn.field) {
        case kOffDist:
            if (!(ch >= '0' && ch <= '9') && ch != '.') return;
            if (t.size() < 5) t.push_back(ch);
            break;
        case kOffSide:
            if (ch != 'L' && ch != 'R') return;
            t.assign(1, ch);
            break;
        case kOffStart:
            return;   // 起点固定 PPOS，不接受输入
        case kOffEnd:
            if (!std::isalnum(static_cast<unsigned char>(ch))) return;
            if (t.size() < 8) t.push_back(ch);
            break;
        case kOffAngle:
            if (!(ch >= '0' && ch <= '9')) return;
            if (t.size() < 3) t.push_back(ch);
            break;
        default:
            break;
    }
}

// 只有点在本窗口的 OFFSET 输入行上才进入编辑，避免误点抢走键盘焦点。
int HandleStatusClick(XPLMWindowID window, int, int y, XPLMMouseStatus mouse, void*) {
    if (mouse != xplm_MouseDown) return 1;
    if (y < g_offLineY - 4 || y > g_offLineY + 15) return 1;
    if (!g_offIn.editing) {
        g_offIn.editing = true;
        Logf("OFFSET input edit start field=%s", kOffFieldNames[g_offIn.field]);
    }
    XPLMTakeKeyboardFocus(window);
    return 1;
}

//*************************************************************************************--
//* FLIGHT START
//*************************************************************************************--

void OpenLog() {
    char sysPath[1024] = {0};
    XPLMGetSystemPath(sysPath);
    std::string base(sysPath);
    if (base.empty()) return;
    if (base.back() != '/' && base.back() != '\\') base += '/';
    g_logPath = base + "Output/" + kLogName;
    g_sysPath = base;
    g_log = std::fopen(g_logPath.c_str(), "w");
    if (!g_log) {
        XPLMDebugString(kTag);
        XPLMDebugString(" log open failed: ");
        XPLMDebugString(g_logPath.c_str());
        XPLMDebugString("\n");
    }
}

void BindRefs() {
    R.lat = XPLMFindDataRef("sim/flightmodel/position/latitude");
    R.lon = XPLMFindDataRef("sim/flightmodel/position/longitude");
    R.elev = XPLMFindDataRef("sim/flightmodel/position/elevation");
    R.truePsi = XPLMFindDataRef("sim/flightmodel/position/true_psi");
    R.magPsi = XPLMFindDataRef("sim/flightmodel/position/mag_psi");
    R.hpath = XPLMFindDataRef("sim/flightmodel/position/hpath");
    R.gs = XPLMFindDataRef("sim/flightmodel/position/groundspeed");
    R.vs = XPLMFindDataRef("sim/flightmodel/position/vh_ind_fpm");
    R.theta = XPLMFindDataRef("sim/flightmodel/position/theta");
    R.phi = XPLMFindDataRef("sim/flightmodel/position/phi");
    R.alpha = XPLMFindDataRef("sim/flightmodel/position/alpha");
    R.onground = XPLMFindDataRef("sim/flightmodel/failures/onground_any");
    R.paused = XPLMFindDataRef("sim/time/paused");
    R.ias = XPLMFindDataRef("sim/cockpit2/gauges/indicators/airspeed_kts_pilot");
    R.altInd = XPLMFindDataRef("sim/cockpit2/gauges/indicators/altitude_ft_pilot");
    R.ra = XPLMFindDataRef("sim/cockpit2/gauges/indicators/radio_altimeter_height_ft_pilot");

    R.apOn = XPLMFindDataRef("sim/cockpit2/autopilot/autopilot_on");
    R.ap2On = XPLMFindDataRef("sim/cockpit2/autopilot/autopilot2_on");
    R.servos = XPLMFindDataRef("sim/cockpit2/autopilot/servos_on");
    R.servos2 = XPLMFindDataRef("sim/cockpit2/autopilot/servos2_on");
    R.hmode = XPLMFindDataRef("sim/cockpit2/autopilot/heading_mode");
    R.amode = XPLMFindDataRef("sim/cockpit2/autopilot/altitude_mode");
    R.navst = XPLMFindDataRef("sim/cockpit2/autopilot/nav_status");
    R.gpss = XPLMFindDataRef("sim/cockpit2/autopilot/gpss_status");

    R.fdRollLeg = XPLMFindDataRef("sim/cockpit/autopilot/flight_director_roll");
    R.fdPitchLeg = XPLMFindDataRef("sim/cockpit/autopilot/flight_director_pitch");
    R.fdRoll2 = XPLMFindDataRef("sim/cockpit2/autopilot/flight_director_roll_deg");
    R.fdPitch2 = XPLMFindDataRef("sim/cockpit2/autopilot/flight_director_pitch_deg");
    R.ovrRoll = XPLMFindDataRef("sim/operation/override/override_flightdir_roll");
    R.ovrPitch = XPLMFindDataRef("sim/operation/override/override_flightdir_ptch");
    R.ovrNav = XPLMFindDataRef("sim/operation/override/override_nav_heading");
    R.navSteer = XPLMFindDataRef("sim/cockpit/autopilot/nav_steer_deg_mag");

    R.gpsCourse = XPLMFindDataRef("sim/cockpit/radios/gps_course_degtm");
    R.gpsDistM = XPLMFindDataRef("sim/cockpit/radios/gps_dme_dist_m");
    R.gpsDot = XPLMFindDataRef("sim/cockpit/radios/gps_hdef_dot");
    R.gpsDotNm = XPLMFindDataRef("sim/cockpit/radios/gps_hdef_nm_per_dot");
    R.gpsFromTo = XPLMFindDataRef("sim/cockpit/radios/gps_fromto");
    R.gpsSeq = XPLMFindDataRef("sim/cockpit/radios/gps_sequencing");
    R.gpsDistNm = XPLMFindDataRef("sim/cockpit2/radios/indicators/gps_dme_distance_nm");
    R.gpsXtk = XPLMFindDataRef("sim/cockpit2/radios/indicators/gps_xtk");
    R.gpsDots = XPLMFindDataRef("sim/cockpit2/radios/indicators/gps_hdef_dots_pilot");
    R.gpsToId = XPLMFindDataRef("sim/cockpit2/radios/indicators/gps_dme_id");
    R.gpsTimeMin = XPLMFindDataRef("sim/cockpit2/radios/indicators/gps_dme_time_min");
    R.gpsSpeed = XPLMFindDataRef("sim/cockpit2/radios/indicators/gps_dme_speed_kts");
    R.magvar = XPLMFindDataRef("sim/flightmodel/position/magnetic_variation");

    // Vertical datarefs (FMS vpa/vtk/fpta/tod, vnav status, FMA alt) are owned
    // by the VNAV module; the plugin reads them through VnavRead().
    R.fmaHdg = XPLMFindDataRef("laminar/A333/FMAs/hdg_mode_enum");
    R.navArm = XPLMFindDataRef("laminar/A333/PFD/FMAs/nav_loc_arm_status");

    R.acfPath = XPLMFindDataRef("sim/aircraft/view/acf_relative_path");

    R.rudderTrim = XPLMFindDataRef("sim/cockpit2/controls/rudder_trim");
    R.beta = XPLMFindDataRef("sim/flightmodel/position/beta");

    for (int i = 0; i < 16; ++i) {
        char name1[96];
        char name2[96];
        std::snprintf(name1, sizeof(name1),
                      "sim/cockpit2/radios/indicators/fms_cdu1_text_line%d", i);
        std::snprintf(name2, sizeof(name2),
                      "sim/cockpit2/radios/indicators/fms_cdu2_text_line%d", i);
        R.cdu1[i] = XPLMFindDataRef(name1);
        R.cdu2[i] = XPLMFindDataRef(name2);
    }

    R.fms2Down = XPLMFindCommand("sim/FMS2/down");
    R.fms2Up = XPLMFindCommand("sim/FMS2/up");
}

std::string Describe(const char* name, double value) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "%s=%.3f", name, value);
    return std::string(buf);
}

std::string Describe(const char* name, const std::string& value) {
    return std::string(name) + "=" + value;
}

void StartFlight() {
    g_clock = 0.0;
    g_sampleT = 0.0;
    g_turnT = 0.0;
    g_cduT = 0.0;
    g_tickT = 0.0;
    g_modeT = 0.0;
    g_lastModeSig.clear();
    g_haveLastCourse = false;
    g_lastCourse = 0.0;
    g_cduSig.clear();
    g_cdu2Sig.clear();
    g_page = FplnPage();
    g_pageValid = false;
    g_scanPages.clear();
    S = ScanState();
    g_scanDoneT = -1.0;
    g_scanDonePages = 0;
    g_scanDoneRows = 0;
    g_scanDoneValid = false;
    // OFFSET side file: reset with the flight and live outside the FPLN book.
    g_offsetPath = g_sysPath.empty()
                       ? std::string()
                       : g_sysPath + "Output/A333NavPlus_offset.txt";
    if (!g_offsetPath.empty()) std::remove(g_offsetPath.c_str());
    g_offset = OffsetSpec();
    g_offsetSig.clear();
    g_offsetBookRows.clear();
    g_offsetMarkT = 0.0;
    // OFFSET 外部输入：随飞行重置。
    OffsetInputReset();
    g_offSpec = OffsetSpec();
    LnavSetOffset(g_offSpec);
    // The route book, leg track, DIR/HOLD state and the lateral guidance
    // latches all live in the lateral module now.
    LnavReset();
    VnavReset();
    g_started = true;

    // Another plugin may have registered its datarefs/commands after we were
    // loaded, so take a fresh look now that the aircraft is in.
    BindRefs();
    LnavBind();
    VnavBind();

    Logf("==== %s build %s ====", kTag, kBuild);
    Logf("acf=%s", g_acfPath.c_str());
    Logf("log=%s (write)", g_logPath.c_str());

    Logf("-- datarefs --");
    const VnavSample vnav = VnavRead();
    const std::vector<std::string> refs = {
        Describe("lat", RdF(R.lat)),
        Describe("lon", RdF(R.lon)),
        Describe("elev", RdF(R.elev)),
        Describe("truePsi", RdF(R.truePsi)),
        Describe("magPsi", RdF(R.magPsi)),
        Describe("hpath", RdF(R.hpath)),
        Describe("gs", RdF(R.gs)),
        Describe("vs", RdF(R.vs)),
        Describe("theta", RdF(R.theta)),
        Describe("phi", RdF(R.phi)),
        Describe("alpha", RdF(R.alpha)),
        Describe("onground", RdI(R.onground)),
        Describe("paused", RdI(R.paused)),
        Describe("ias", RdF(R.ias)),
        Describe("altInd", RdF(R.altInd)),
        Describe("ra", RdF(R.ra)),
        Describe("selAlt", vnav.selAltFt),
        Describe("apOn", RdI(R.apOn)),
        Describe("ap2On", RdI(R.ap2On)),
        Describe("servos", RdI(R.servos)),
        Describe("servos2", RdI(R.servos2)),
        Describe("hmode", RdI(R.hmode)),
        Describe("amode", RdI(R.amode)),
        Describe("navst", RdI(R.navst)),
        Describe("gpss", RdI(R.gpss)),
        Describe("vnavst", vnav.status),
        Describe("vnavspd", vnav.speedStatus),
        Describe("fmsvnav", vnav.fmsVnav),
        Describe("trkfpa", vnav.trkFpa),
        Describe("fdRollLeg", RdF(R.fdRollLeg)),
        Describe("fdPitchLeg", RdF(R.fdPitchLeg)),
        Describe("fdRoll2", RdF(R.fdRoll2)),
        Describe("fdPitch2", RdF(R.fdPitch2)),
        Describe("ovrRoll", RdI(R.ovrRoll)),
        Describe("ovrPitch", RdI(R.ovrPitch)),
        Describe("ovrNav", RdI(R.ovrNav)),
        Describe("navSteer", RdF(R.navSteer)),
        Describe("gpsCourse", RdF(R.gpsCourse)),
        Describe("gpsDistM", RdF(R.gpsDistM)),
        Describe("gpsDot", RdF(R.gpsDot)),
        Describe("gpsDotNm", RdF(R.gpsDotNm)),
        Describe("gpsFromTo", RdI(R.gpsFromTo)),
        Describe("gpsSeq", RdI(R.gpsSeq)),
        Describe("gpsDistNm", RdF(R.gpsDistNm)),
        Describe("gpsXtk", RdF(R.gpsXtk)),
        Describe("gpsDots", RdF(R.gpsDots)),
        Describe("gpsToId", TrimTrailing(RdText(R.gpsToId, 16))),
        Describe("gpsTimeMin", RdF(R.gpsTimeMin)),
        Describe("gpsSpeed", RdF(R.gpsSpeed)),
        Describe("magvar", RdF(R.magvar)),
        Describe("fmsVpa", vnav.vpaDeg),
        Describe("fmsVtk", vnav.vtkDeg),
        Describe("fmsFpta", vnav.fptaFt),
        Describe("fmsTod", vnav.todNm),
        Describe("fmsVmsg", vnav.msg),
        Describe("fmaHdg", RdI(R.fmaHdg)),
        Describe("fmaAlt", vnav.fmaAlt),
        Describe("navArm", RdI(R.navArm)),
    };
    for (size_t i = 0; i < refs.size(); i += 4) {
        char line[4 * 64];
        std::snprintf(line, sizeof(line), "%-46s %-46s %-46s %s",
                      refs[i].c_str(),
                      i + 1 < refs.size() ? refs[i + 1].c_str() : "",
                      i + 2 < refs.size() ? refs[i + 2].c_str() : "",
                      i + 3 < refs.size() ? refs[i + 3].c_str() : "");
        LogRaw(line);
    }

    const CduRows rows = ReadCdu(R.cdu1);
    Logf("-- CDU screen --");
    DumpCdu("C", rows);
    g_cduSig = CduSignature(rows);
    SelfTestCdu();

    const CduRows rows2 = ReadCdu(R.cdu2);
    Logf("-- CDU2 screen --");
    DumpCdu("D", rows2);
    g_cdu2Sig = CduSignature(rows2);

    // FMA remains read-only.  FD roll/pitch are written only while their
    // respective LNAV/VNAV guidance paths are actually engaged.
    Logf("override flags: roll=%d pitch=%d nav=%d", RdI(R.ovrRoll),
         RdI(R.ovrPitch), RdI(R.ovrNav));

    S.available = R.fms2Down != nullptr && R.fms2Up != nullptr;
    Logf("SCAN enabled=true fms2=%s", S.available ? "true" : "false");
    Logf("==== probe end ====");
    LogFlush();
}

//*************************************************************************************--
//* 0.5 s TICK: aircraft identity + CDU page capture
//*************************************************************************************--

void TickCdu() {
    // Custom datarefs (Airbus FMA, Calibra commands) may be created by other
    // plugins after ours loads, so re-bind once the aircraft is in.
    if (!R.acfPath) BindRefs();
    const std::string acf = RdText(R.acfPath, 512);
    if (!acf.empty() && acf != g_acfPath) {
        g_acfPath = acf;
        StartFlight();
    }
    if (!g_started) return;

    // Pilot MCDU: page changes and the FPLN parse.
    const CduRows rows = ReadCdu(R.cdu1);
    const std::string csig = CduSignature(rows);
    if (csig != g_cduSig) {
        Logf("C,changed,t=%.1f,alt=%.0f", g_clock, RdF(R.altInd));
        DumpCdu("C", rows);
        FplnPage p = ParseFpln(rows);
        const double cur = RdF(R.gpsCourse);
        if (cur != 0.0) SelectActiveByLegCourse(p, cur, LnavDistanceNm());
        if (p.title.find("FROM") != std::string::npos && !p.activeIdent.empty()) {
            p.courseAtParse = cur;
            g_page = p;
            g_pageValid = true;
        }
        if (!p.activeIdent.empty()) {
            const std::string toid = TrimTrailing(RdText(R.gpsToId, 16));
            char turnText[16];
            if (p.hasNextCourse && cur != 0.0) {
                std::snprintf(turnText, sizeof(turnText), "%+.1f",
                              TurnDelta(cur, static_cast<double>(p.nextCourse)));
            } else {
                std::snprintf(turnText, sizeof(turnText), "-");
            }
            char prevText[16];
            if (p.hasPrevCourse) std::snprintf(prevText, sizeof(prevText), "%d", p.prevCourse);
            else std::snprintf(prevText, sizeof(prevText), "-");
            char nextText[16];
            if (p.hasNextCourse) std::snprintf(nextText, sizeof(nextText), "%d", p.nextCourse);
            else std::snprintf(nextText, sizeof(nextText), "-");
            Logf("P,active=%s,to=%s,prev=%s,next=%s,turn=%s,cur=%.1f,dist=%.2f,xtk=%.3f,page=%s",
                 p.activeIdent.c_str(), toid.c_str(), prevText, nextText, turnText, cur,
                 RdF(R.gpsDistNm), RdF(R.gpsXtk), p.title.c_str());
        }
        g_cduSig = csig;
    }

    // First-officer MCDU: the scan source.
    const CduRows rows2 = ReadCdu(R.cdu2);
    const std::string csig2 = CduSignature(rows2);
    if (csig2 != g_cdu2Sig) {
        Logf("D,changed,t=%.1f,alt=%.0f", g_clock, RdF(R.altInd));
        DumpCdu("D", rows2);
        if (rows2[0].find("FROM") != std::string::npos) {
            FplnPage p = ParseFpln(rows2);
            const double cur = RdF(R.gpsCourse);
            if (cur != 0.0) SelectActiveByLegCourse(p, cur, LnavDistanceNm());
            // While our own scan is flipping pages this is not a stable page:
            // leave the stored page alone until the scan finishes.
            if (S.state == 0 && !p.activeIdent.empty() && p.hasNextCourse) {
                p.courseAtParse = cur;
                g_page = p;
                g_pageValid = true;
            }
        }
        g_cdu2Sig = csig2;
    }
}

//*************************************************************************************--
//* FLIGHT LOOP
//*************************************************************************************--

float FlightLoopCallback(float sinceLastCall, float, int, void*) {
    if (RdI(R.paused, 0) != 0) return -1.0f;

    double dt = sinceLastCall;
    if (!(dt > 0.0) || dt > 1.0) dt = 0.02;
    g_clock += dt;
    g_sampleT += dt;
    g_turnT += dt;
    g_cduT += dt;
    g_tickT += dt;
    g_lastFlush += dt;

    if (g_tickT >= 0.5) {
        g_tickT = 0.0;
        TickCdu();
    }
    if (!g_navLogged && g_nav.ready()) {
        g_navLogged = true;
        Logf("navdb: ready fixes=%d sources=%s %s", static_cast<int>(g_nav.fixCount()),
             g_nav.sources().c_str(),
             g_nav.lastError().empty() ? "" : g_nav.lastError().c_str());
    }
    if (!g_started) return -1.0f;

    // Mode transitions explain every guidance phase change.
    const VnavSample vnav = VnavRead();
    char sig[64];
    std::snprintf(sig, sizeof(sig), "%d/%d/%d/%d/%d/%d/%d/%d/%d/%d",
                  RdI(R.hmode), RdI(R.amode), RdI(R.navst), RdI(R.gpss),
                  vnav.status, vnav.speedStatus, vnav.fmsVnav, RdI(R.apOn),
                  RdI(R.ap2On), RdI(R.servos2));
    if (sig != g_lastModeSig) {
        Logf("M,sig=%s,t=%.1f,alt=%.0f,ias=%.0f", sig, g_clock, RdF(R.altInd), RdF(R.ias));
        g_lastModeSig = sig;
    }

    // FMS sequencing / course change.
    const double course = RdF(R.gpsCourse);
    if (g_haveLastCourse && course != 0.0) {
        const double d = TurnDelta(g_lastCourse, course);
        if (std::abs(d) > 3.0) {
            Logf("E,course %.1f -> %.1f,d=%.1f,gd=%.2f,ft=%d,seq=%d,t=%.1f", g_lastCourse,
                 course, d, RdF(R.gpsDistM) / 1852.0, RdI(R.gpsFromTo), RdI(R.gpsSeq),
                 g_clock);
        }
    }
    if (course != 0.0) {
        g_lastCourse = course;
        g_haveLastCourse = true;
    }

    const bool airborne = RdI(R.onground, 1) == 0;
    const bool inTurn = std::abs(RdF(R.phi)) > 3.0;
    double interval = 1.0;
    if (airborne) {
        interval = 0.2;
        if (inTurn && g_turnT >= 0.1) interval = 0.1;
    }
    if (g_sampleT >= interval) {
        g_sampleT = 0.0;
        g_turnT = 0.0;
        LogRaw(SampleLine());
    }

    UpdateScan();
    OffsetUpdate(dt);
    // Only the lateral channel is held while FMS2 is away from FPLN; VNAV is
    // independent and keeps its own enable state.
    LnavUpdate(dt, g_page, g_pageValid, g_forceCdi,
               g_disabled || S.sourceUnavailable);
    VnavUpdate(dt, g_disabled);
    FmsProbeTick(dt);

    if (g_lastFlush >= 1.0) {
        g_lastFlush = 0.0;
        LogFlush();
    }
    return -1.0f;
}

XPLMFlightLoopID g_flightLoop = nullptr;
XPLMMenuID g_menu = nullptr;

//*************************************************************************************--
//* STATUS WINDOW (translucent text panel,
//* toggled from Plugins -> A330 Nav+)
//*************************************************************************************--

void DrawText(int x, int y, const char* text, float r, float g, float b) {
    float color[3] = {r, g, b};
    XPLMDrawString(color, x, y, const_cast<char*>(text), nullptr, xplmFont_Basic);
}

// 画一段文字并返回下一个 x（同一行接着画用）。
int DrawTextAdvance(int x, int y, const char* text, float r, float g, float b) {
    DrawText(x, y, text, r, g, b);
    const int n = static_cast<int>(std::strlen(text));
    return static_cast<int>(XPLMMeasureString(xplmFont_Basic, text, n)) + 10;
}

// 当前生效的偏移 + 横向引擎对它的处理结果（on: 已平移 / skip: 起止点对不上）。
std::string OffsetStatusText() {
    if (!g_offSpec.active) return "none";
    char b[220];
    const std::string& route = LnavOffsetRouteState();
    std::snprintf(b, sizeof(b), "%.1f%c  %s -> %s  angle=%.0f  ACTIVE  route=%s",
                  g_offSpec.distNm, g_offSpec.side,
                  g_offSpec.startWpt.empty() ? "PPOS" : g_offSpec.startWpt.c_str(),
                  g_offSpec.endWpt.empty() ? "ROUTE END" : g_offSpec.endWpt.c_str(),
                  g_offSpec.angleDeg, route.empty() ? "-" : route.c_str());
    return b;
}

const char* ScanStateName() {
    if (!S.available) return "off";
    if (S.state == 1) return "down";
    if (S.state == 2) return "up";
    if (g_scanDoneT >= 0.0) return g_scanDoneValid ? "done" : "done-invalid";
    return "idle";
}

// Human-readable scan progress for the status window.  "DONE" means the whole
// FPLN page stack has been captured and the route book rebuilt; pages/rows are
// the result and the age tells how stale it is (an edit triggers a rescan).
std::string ScanStatusText() {
    char b[128];
    if (!S.available) return "not available (FMS2 not found)";
    if (S.state == 1) {
        std::snprintf(b, sizeof(b), "scanning down p%d (max 6)", S.down + 1);
        return b;
    }
    if (S.state == 2) {
        std::snprintf(b, sizeof(b), "returning to p1 (%d left)", S.up);
        return b;
    }
    if (g_scanDoneT >= 0.0) {
        std::snprintf(b, sizeof(b), "%s  pages=%d rows=%d  age=%.0fs",
                      g_scanDoneValid ? "DONE" : "DONE (no usable route)",
                      g_scanDonePages, g_scanDoneRows, g_clock - g_scanDoneT);
        return b;
    }
    return "not scanned yet";
}

void LogStatusLine() {
    const StatusSnapshot& st = LnavStatus();
    const LnavResult& ln = st.lnav;
    Logf("MENU status: build=%s engaged=%d ap=%d srv=%d ap2=%d srv2=%d gpss=%d hm=%d ra=%.0f "
         "alt=%.0f course=%.1f xtk=%.3f lnav=%s src=%s scan=%s "
         "scan_pages=%d scan_rows=%d note=%s",
         kBuild, st.engaged ? 1 : 0, RdI(R.apOn), RdI(R.servos),
         RdI(R.ap2On), RdI(R.servos2), RdI(R.gpss),
         RdI(R.hmode), RdF(R.ra), RdF(R.altInd), RdF(R.gpsCourse), RdF(R.gpsXtk),
         ln.active ? "ACTIVE" : "idle",
         ln.source.empty() ? "-" : ln.source.c_str(), ScanStateName(),
         g_scanDonePages, g_scanDoneRows, st.note.c_str());
    Logf("MENU VNAV: %s note=%s", VnavGuidanceText().c_str(),
         VnavGuidanceStatus().note.c_str());
    LogFlush();
}

void DrawStatusWindow(XPLMWindowID window, void*) {
    int left = 0, top = 0, right = 0, bottom = 0;
    XPLMGetWindowGeometry(window, &left, &top, &right, &bottom);
    XPLMDrawTranslucentDarkBox(left, top, right, bottom);

    const int x = left + 10;
    const int lineH = 15;
    int y = top - 20;
    char buf[512];

    std::snprintf(buf, sizeof(buf), "A330 Nav+  v%s", kBuild);
    DrawText(x, y, buf, 0.55f, 0.85f, 1.0f);
    y -= lineH;
    DrawText(x, y, "A330 LNAV/VNAV guidance + MCDU/GPS I/O", 0.75f, 0.75f, 0.75f);
    y -= lineH;
    std::snprintf(buf, sizeof(buf), "Aircraft: %s", g_acfPath.c_str());
    DrawText(x, y, buf, 0.75f, 0.75f, 0.75f);
    y -= lineH + 4;

    std::snprintf(buf, sizeof(buf),
                  "AP      : ap=%d/%d srv=%d/%d gpss=%d hm=%d  engaged=%d  ra=%.0f ft  gs=%.0f kt",
                  RdI(R.apOn), RdI(R.ap2On), RdI(R.servos), RdI(R.servos2),
                  RdI(R.gpss), RdI(R.hmode),
                  AnyAutopilotEngaged(RdI(R.apOn), RdI(R.servos),
                                      RdI(R.ap2On), RdI(R.servos2)) ? 1 : 0,
                  RdF(R.ra), RdF(R.gs) * kKtPerMps);
    DrawText(x, y, buf, 1.0f, 1.0f, 1.0f);
    y -= lineH;

    const StatusSnapshot& st = LnavStatus();
    const LnavResult& ln = st.lnav;
    const bool active = st.haveResult && ln.active;
    std::snprintf(buf, sizeof(buf),
                  "LNAV    : %s  src=%s  xtk=%+.2f nm  rx=%+.2f  dist=%.1f nm",
                  active ? "ACTIVE" : "idle",
                  ln.source.empty() ? "-" : ln.source.c_str(), RdF(R.gpsXtk),
                  -ln.xtkNm, ln.distanceNm);
    if (active) DrawText(x, y, buf, 0.55f, 1.0f, 0.55f);
    else DrawText(x, y, buf, 0.8f, 0.8f, 0.8f);
    y -= lineH;

    char turnText[16];
    if (g_pageValid && g_page.hasNextCourse && RdF(R.gpsCourse) != 0.0) {
        std::snprintf(turnText, sizeof(turnText), "%+.1f",
                      TurnDelta(RdF(R.gpsCourse), static_cast<double>(g_page.nextCourse)));
    } else {
        std::snprintf(turnText, sizeof(turnText), "-");
    }
    std::snprintf(buf, sizeof(buf),
                  "          base=%6.1f  target=%6.1f  corr=%+.1f deg  turn=%s deg",
                  ln.baseCourseMagDeg, ln.desiredCourseMagDeg, ln.correctionDeg, turnText);
    DrawText(x, y, buf, 0.9f, 0.9f, 0.9f);
    y -= lineH;

    std::snprintf(buf, sizeof(buf),
                  "          cmd=%+.1f  out=%+.1f  bank=%+.1f  rud=%+.3f  zone=%d  ff=%.2f  ld=%d ro=%d",
                  st.targetBankDeg, LnavBankOut(), RdF(R.phi), LnavRudderOut(),
                  ln.turnZone, ln.turnFeedForwardWeight, ln.turnLeadIn ? 1 : 0,
                  ln.turnRollOut ? 1 : 0);
    DrawText(x, y, buf, 0.9f, 0.9f, 0.9f);
    y -= lineH + 4;

    const bool navPageValid = LnavActiveValid() || g_pageValid;
    const FplnPage& sp = LnavActiveValid() ? LnavActivePage() : g_page;
    const bool spValid = navPageValid;
    char prevText[16];
    char nextText[40];
    if (spValid && sp.hasPrevCourse)
        std::snprintf(prevText, sizeof(prevText), "%d", sp.prevCourse);
    else
        std::snprintf(prevText, sizeof(prevText), "-");
    // Name the next waypoint, not just its course: "next=271" alone is
    // unreadable in flight (the MCDU shows a fix name there).
    if (spValid && sp.hasNextCourse) {
        if (!sp.nextIdent.empty())
            std::snprintf(nextText, sizeof(nextText), "%s/%d",
                          sp.nextIdent.c_str(), sp.nextCourse);
        else
            std::snprintf(nextText, sizeof(nextText), "%d", sp.nextCourse);
    } else {
        std::snprintf(nextText, sizeof(nextText), "-");
    }
    std::snprintf(buf, sizeof(buf), "FPLN    : active=%s  prev=%s  next=%s  usable=%d",
                  spValid ? sp.activeIdent.c_str() : "-", prevText, nextText,
                  st.pageUsable ? 1 : 0);
    // 偏移期间 FMS 不知道偏移，飞机横向偏出它的航线后它可能一直不切点：它的 TO 航点
    // 会停在插件已经飞过的航点上。标出来；插件不去按 CDU，飞行计划由飞行员自己处理。
    if (LnavOffsetActive()) {
        FmsProbeInit();
        const std::string fmsTo = TrimTrailing(RdText(P.toId, 12));
        const std::string& trackFix = LnavTrackFixId();
        if (!fmsTo.empty() && !trackFix.empty() && fmsTo != trackFix) {
            std::string line(buf);
            line += "  FMS-TO=" + fmsTo + " (not sequenced)";
            std::snprintf(buf, sizeof(buf), "%s", line.c_str());
        }
    }
    DrawText(x, y, buf, 0.9f, 0.9f, 0.9f);
    y -= lineH;

    std::snprintf(buf, sizeof(buf), "          page=%s  fms2=%d",
                  spValid ? sp.title.c_str() : "-", S.available ? 1 : 0);
    DrawText(x, y, buf, 0.9f, 0.9f, 0.9f);
    y -= lineH;

    std::snprintf(buf, sizeof(buf), "Scan    : %s", ScanStatusText().c_str());
    if (g_scanDoneT >= 0.0 && g_scanDoneValid && S.state == 0)
        DrawText(x, y, buf, 0.55f, 1.0f, 0.55f);   // route fully scanned
    else if (g_scanDoneT >= 0.0 && !g_scanDoneValid && S.state == 0)
        DrawText(x, y, buf, 1.0f, 0.6f, 0.2f);
    else
        DrawText(x, y, buf, 1.0f, 0.85f, 0.3f);    // scanning / not yet
    y -= lineH;

    std::snprintf(buf, sizeof(buf),
                  "Route   : valid=%d  legs=%d  wpts=%d  bk=%d/%d  navfix=%d  hold=%d  dir=%d  active=%s",
                  st.routeValid ? 1 : 0, st.routeLegs, st.routeWpts,
                  LnavBookRows(), LnavBookPages(),
                  LnavRouteNavFix() ? 1 : 0, LnavCornerHoldActive() ? 1 : 0,
                  LnavDirActive() ? 1 : 0,
                  ln.active ? (spValid ? sp.activeIdent.c_str() : "-") : "-");
    DrawText(x, y, buf, 0.9f, 0.9f, 0.9f);
    y -= lineH;

    std::snprintf(buf, sizeof(buf), "CDI     : valid=%d  course=%.1f  dist=%.1f  xtk=%+.2f",
                  st.cdi.valid ? 1 : 0, st.cdi.courseMagDeg,
                  st.cdi.distanceNm, RdF(R.gpsXtk));
    DrawText(x, y, buf, 0.9f, 0.9f, 0.9f);
    y -= lineH;

    // OFFSET：FMS 侧不做，参数全部在本窗口键盘输入。
    std::snprintf(buf, sizeof(buf), "OFFSET  : %s", OffsetStatusText().c_str());
    if (g_offSpec.active) DrawText(x, y, buf, 0.55f, 1.0f, 0.55f);
    else DrawText(x, y, buf, 0.8f, 0.8f, 0.8f);
    y -= lineH;
    g_offLineY = y;
    int cx = x;
    cx += DrawTextAdvance(cx, y, "OFFSET in:", 0.75f, 0.75f, 0.75f);
    for (int f = 0; f < kOffFieldCount; ++f) {
        const bool on = g_offIn.editing && g_offIn.field == f;
        std::snprintf(buf, sizeof(buf), "%s[%s]%s", kOffFieldNames[f],
                      g_offIn.text[f].c_str(), on ? "_" : "");
        cx += DrawTextAdvance(cx, y, buf, on ? 1.0f : 0.9f, on ? 0.85f : 0.9f,
                              on ? 0.3f : 0.9f);
    }
    y -= lineH;
    DrawText(x, y,
             g_offIn.editing
                 ? "          Tab/Shift+Tab=field  Enter=apply  Esc=cancel  Delete=clear"
                 : "          click the line above, then type dist / side L|R / start(PPOS=here) / end / angle",
             0.65f, 0.65f, 0.65f);
    y -= lineH + 4;

    const lvnv::VnavResult& vn = VnavGuidanceStatus();
    std::snprintf(buf, sizeof(buf),
                  "VNAV    : %s  target=%.0f ft  reqVS=%+.0f  err=%+.0f fpm",
                  vn.source.empty() ? "OFF" : vn.source.c_str(), vn.targetAltFt,
                  vn.requiredVsFpm, vn.vsErrorFpm);
    DrawText(x, y, buf, VnavPitchWritten() ? 0.55f : 0.9f,
             VnavPitchWritten() ? 1.0f : 0.9f,
             VnavPitchWritten() ? 0.55f : 0.9f);
    y -= lineH;
    std::snprintf(buf, sizeof(buf),
                  "          dev=%+.0f ft  pitch=%+.2f  out=%+.2f  tko=%d  pass=%d  wr=%d",
                  vn.pathErrorFt, vn.pitchTargetDeg, VnavPitchOut(),
                  vn.takeover ? 1 : 0, vn.passThrough ? 1 : 0,
                  VnavPitchWritten() ? 1 : 0);
    DrawText(x, y, buf, 0.9f, 0.9f, 0.9f);
    y -= lineH + 4;

    const lvnv::Config& cfg = LnavConfig();
    std::snprintf(buf, sizeof(buf),
                  "Config  : LNAV=%d  turnBank=%.0f/%.0f  kTrack=%.1f  arcK=%.1f  eK=%.1f  kXtk=%.1f  CDIforce=%d",
                  cfg.enableLnav ? 1 : 0, cfg.lnavTurnBankDeg,
                  cfg.lnavBankMaxDeg, cfg.lnavBankKTrack,
                  cfg.lnavTurnFdKTrack, cfg.lnavTurnFdKTrackEntry,
                  cfg.lnavBankKXtk, g_forceCdi ? 1 : 0);
    DrawText(x, y, buf, 0.85f, 0.85f, 0.85f);
    y -= lineH;

    std::snprintf(buf, sizeof(buf), "Status  : %s",
                  st.engaged ? "LNAV engaged (FD roll override)"
                             : (st.note.empty() ? "idle" : st.note.c_str()));
    if (st.engaged) DrawText(x, y, buf, 0.55f, 1.0f, 0.55f);
    else DrawText(x, y, buf, 1.0f, 0.8f, 0.2f);
    y -= lineH;

    std::snprintf(buf, sizeof(buf), "Notes   : %s",
                  ln.note.empty() ? "-" : ln.note.c_str());
    DrawText(x, y, buf, 0.75f, 0.75f, 0.75f);

    std::snprintf(buf, sizeof(buf), "Menu: Plugins -> A330 Nav+");
    DrawText(left + 10, bottom + 10, buf, 0.65f, 0.65f, 0.65f);
}

void SetStatusWindowVisible(bool visible) {
    g_windowVisible = visible;
    if (g_window) XPLMSetWindowIsVisible(g_window, visible ? 1 : 0);
}

void CreateStatusWindow() {
    int sl = 0, st = 0, sr = 0, sb = 0;
    XPLMGetScreenBoundsGlobal(&sl, &st, &sr, &sb);

    XPLMCreateWindow_t params{};
    params.structSize = static_cast<int>(sizeof(params));
    params.left = sl + 80;
    params.top = st - 90;
    params.right = params.left + 640;
    params.bottom = params.top - 400;
    params.visible = g_windowVisible ? 1 : 0;
    params.drawWindowFunc = DrawStatusWindow;
    params.handleMouseClickFunc = HandleStatusClick;
    params.handleKeyFunc = HandleStatusKey;
    params.handleCursorFunc = nullptr;
    params.handleMouseWheelFunc = nullptr;
    params.refcon = nullptr;
    params.decorateAsFloatingWindow = xplm_WindowDecorationRoundRectangle;
    params.layer = xplm_WindowLayerFloatingWindows;

    g_window = XPLMCreateWindowEx(&params);
    if (g_window) {
        XPLMSetWindowTitle(g_window, "A330 Nav+");
        XPLMSetWindowIsVisible(g_window, g_windowVisible ? 1 : 0);
    } else {
        Logf("could not create status window");
    }
}

void UpdateForceCdiMenuItem() {
    if (g_menu) {
        XPLMSetMenuItemName(g_menu, 2,
                            g_forceCdi ? "Force GPS CDI: ON" : "Force GPS CDI: OFF", 1);
    }
}

void UpdateDisableMenuItem() {
    if (g_menu) {
        XPLMSetMenuItemName(g_menu, 3,
                            g_disabled ? "Plugin: DISABLED" : "Plugin: ENABLED", 1);
    }
}

void MenuHandler(void*, void* item) {
    const std::intptr_t id = reinterpret_cast<std::intptr_t>(item);
    if (id == 1) {
        SetStatusWindowVisible(!g_windowVisible);
    } else if (id == 2) {
        LogStatusLine();
    } else if (id == 3) {
        g_forceCdi = !g_forceCdi;
        UpdateForceCdiMenuItem();
        Logf("MENU force GPS CDI=%d", g_forceCdi ? 1 : 0);
        LogFlush();
    } else if (id == 4) {
        g_disabled = !g_disabled;
        if (g_disabled) {
            LnavRelease();
            VnavRelease();
        }
        UpdateDisableMenuItem();
        Logf("MENU plugin disabled=%d", g_disabled ? 1 : 0);
        LogFlush();
    }
}

} // namespace

//*************************************************************************************--
//* XPLM ENTRY POINTS
//*************************************************************************************--

PLUGIN_API int XPluginStart(char* outName, char* outSig, char* outDesc) {
    std::snprintf(outName, 256, "%s", "A330 Nav+");
    std::snprintf(outSig, 256, "%s", "a333.navplus");
    std::snprintf(outDesc, 1024, "%s",
                  "LNAV/VNAV guidance for the Calibra A330-200 with A330 "
                  "MCDU/GPS I/O.");

    OpenLog();
    BindRefs();
    LnavBind();
    VnavBind();

    g_nav.setRootPath(g_sysPath);
    g_nav.startAsyncPreload();
    Logf("navdb: loading Custom Data/earth_fix.dat in background");

    g_menu = XPLMCreateMenu("A330 Nav+", nullptr, 0, MenuHandler, nullptr);
    if (g_menu) {
        XPLMAppendMenuItem(g_menu, "Status window",
                           reinterpret_cast<void*>(static_cast<std::intptr_t>(1)), 0);
        XPLMAppendMenuItem(g_menu, "Write status to log",
                           reinterpret_cast<void*>(static_cast<std::intptr_t>(2)), 0);
        XPLMAppendMenuItem(g_menu, "Force GPS CDI: OFF",
                           reinterpret_cast<void*>(static_cast<std::intptr_t>(3)), 0);
        XPLMAppendMenuItem(g_menu, "Plugin: ENABLED",
                           reinterpret_cast<void*>(static_cast<std::intptr_t>(4)), 0);
    }
    CreateStatusWindow();

    Logf("%s build %s loading", kTag, kBuild);
    if (!g_log) Logf("log open failed, writing to Log.txt only");
    return 1;
}

PLUGIN_API void XPluginStop(void) {
    LnavRelease();
    VnavRelease();
    if (g_window) {
        XPLMDestroyWindow(g_window);
        g_window = nullptr;
    }
    if (g_menu) {
        XPLMDestroyMenu(g_menu);
        g_menu = nullptr;
    }
    if (g_flightLoop) {
        XPLMDestroyFlightLoop(g_flightLoop);
        g_flightLoop = nullptr;
    }
    LogFlush();
    if (g_log) {
        std::fclose(g_log);
        g_log = nullptr;
    }
}

PLUGIN_API int XPluginEnable(void) {
    if (g_flightLoop) return 1;

    XPLMCreateFlightLoop_t params{};
    params.structSize = static_cast<int>(sizeof(params));
    params.phase = xplm_FlightLoop_Phase_BeforeFlightModel;
    params.callbackFunc = FlightLoopCallback;
    params.refcon = nullptr;

    g_flightLoop = XPLMCreateFlightLoop(&params);
    if (!g_flightLoop) {
        Logf("could not create flight loop");
        return 0;
    }
    XPLMScheduleFlightLoop(g_flightLoop, -1.0f, 1);
    Logf("flight loop enabled");
    return 1;
}

PLUGIN_API void XPluginDisable(void) {
    LnavRelease();
    VnavRelease();
    if (g_flightLoop) {
        XPLMDestroyFlightLoop(g_flightLoop);
        g_flightLoop = nullptr;
    }
    Logf("flight loop disabled");
    LogFlush();
}

PLUGIN_API void XPluginReceiveMessage(XPLMPluginID, int message, void* inParam) {
    // PLANE_LOADED / PLANE_UNLOADED carry the aircraft index: 0 = user plane.
    const int index = static_cast<int>(reinterpret_cast<std::intptr_t>(inParam));
    if ((message == XPLM_MSG_PLANE_LOADED || message == XPLM_MSG_PLANE_UNLOADED) &&
        index != 0) {
        return;
    }
    if (message == XPLM_MSG_PLANE_UNLOADED) {
        // Stop writing the FD before the aircraft's datarefs disappear.
        LnavRelease();
        VnavRelease();
        g_started = false;
        g_acfPath.clear();
        return;
    }
    if (message == XPLM_MSG_PLANE_LOADED || message == XPLM_MSG_AIRPORT_LOADED) {
        g_acfPath.clear();
    }
}
