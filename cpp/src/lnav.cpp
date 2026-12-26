//*************************************************************************************--
//* A330 NAV+ -- lateral guidance (LNAV)
//*
//* Route book from the scanned FPLN pages, leg tracking, DIR, HOLD handover,
//* bank law and rudder turn coordination.  The vertical axis lives in vnav.cpp;
//* a333_plugin.cpp only does XPLM I/O, CDU scanning and the UI.
//*
//* The lateral engine is lvnv::Guidance::computeLnav and its bank law; everything
//* here is the A330-specific route reconstruction and the actuation of the FD
//* roll + rudder trim datarefs.
//**************************************************************************************--

#include "lnav.h"

#include <XPLMDataAccess.h>
#include <XPLMUtilities.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "a333_shared.h"
#include "ap_state.h"
#include "bank_controller.h"
#include "cifp_rf.h"
#include "dir_geom.h"
#include "fpln.h"
#include "flyby_bank.h"
#include "guidance.h"
#include "hold_logic.h"
#include "nav_resolver.h"
#include "offset_geom.h"
#include "rudder_controller.h"
#include "rf_bank.h"
#include "rf_advance.h"
#include "route_book_merge.h"
#include "route_reanchor.h"

namespace {

using namespace lvnv;
using namespace a333;
using a333::SelectActiveByLegCourse;

// ---- OFFSET --------------------------------------------------------------
// The offset shifts the synthetic route parallel between START WPT and END WPT.
// The geometry lives in offset_geom.h (host-testable); this only logs the
// result and publishes the state string for the status window.
OffsetSpec g_offsetSpec;
OffsetPposState g_offsetPpos;
std::string g_offsetLogSig;
// 偏移已经作用在正在飞的航段上（飞机已过起点航点）。没到起点航点之前偏移不生效：
// 引擎继续跟 FMS 的 CDI，飞机严格沿原航线飞。
bool g_offsetEffective = false;
double g_routeHoldLogT = -100.0;
double g_lastRouteT = -1000.0;
// True on frames where the route is the held last-valid one (FMS course flip).
// The CDI cross-track then belongs to the flipped course and must not be used.
bool g_routeHoldActive = false;

void ApplyOffsetToRoute(RouteSnapshot& route, const OffsetSpec& spec, double pposLat,
                        double pposLon, bool turnBusy) {
    const OffsetRouteResult r =
        ApplyOffsetGeometry(route, spec, pposLat, pposLon, g_offsetPpos, turnBusy);
    g_offsetEffective =
        r.status == OffsetRouteStatus::Applied && r.effective && !r.pposIntercept;
    if (r.status == OffsetRouteStatus::NotApplicable) return;
    char sig[160];
    if (r.status == OffsetRouteStatus::Applied) {
        const double d = spec.distNm > 0.05 ? spec.distNm : spec.measuredNm;
        std::snprintf(sig, sizeof(sig), "on:%.1f/%c/%d/%d/%d%s%s%s", d, spec.side,
                      r.startIdx, r.endIdx, r.shifted,
                      r.pposIntercept ? "/intc" : (r.ppos ? "/pp" : ""),
                      r.rejoinPoint ? "/rj" : "", r.effective ? "" : "/wait");
    } else {
        std::snprintf(sig, sizeof(sig), "skip:%s:%s", spec.startWpt.c_str(),
                      spec.endWpt.c_str());
    }
    if (sig == g_offsetLogSig) return;
    g_offsetLogSig = sig;
    if (r.status == OffsetRouteStatus::Applied) {
        const double d = spec.distNm > 0.05 ? spec.distNm : spec.measuredNm;
        Logf("E,t=%.1f,OFFSET route start=PPOS(%d) end=%s(%d) dist=%.1f%c angle=%.0f shifted=%d ppos=%d intc=%.0f rj=%d rjDeg=%.0f eff=%d",
             g_clock, r.startIdx, spec.endWpt.c_str(), r.endIdx,
             d, spec.side, spec.angleDeg, r.shifted, r.pposIntercept ? 1 : 0,
             r.interceptDeg, r.rejoinPoint ? 1 : 0, r.rejoinDeg, r.effective ? 1 : 0);
    } else {
        Logf("E,t=%.1f,OFFSET skip start=%s(%d) end=%s(%d) wpts=%d", g_clock,
             spec.startWpt.c_str(), r.startIdx, spec.endWpt.c_str(), r.endIdx,
             static_cast<int>(route.wpts.size()));
    }
}

// Guide gates copied from the flight-proven Lua build.
constexpr double kMinRadioAltFt = 600.0;
constexpr double kCourseSignCheckDeg = 15.0;
// The CDI cross-track may only feed the straight-leg / roll-out homing law
// while the CDI still describes the leg being flown (see CdiMatchesRouteLeg).
constexpr double kCdiLegCourseTolDeg = 10.0;

// Rudder turn coordination.
// Additive bias on sim/cockpit2/controls/rudder_trim only: no override flag, so
// the model's own yaw damper/AP keep working underneath.  Authority is faded
// out between kRudderFullRaFt and kRudderCutoffRaFt and released at/below the
// cutoff, i.e. the rudder is back on the model trim BEFORE the 600 ft LNAV
// hand-off (user requirement: rudder back to neutral before RA 600).
constexpr double kRudderFullRaFt = 750.0;
constexpr double kRudderCutoffRaFt = kMinRadioAltFt;
constexpr double kRudderMaxTrim = 0.28;
constexpr double kRudderSlewPerSec = 0.4;
constexpr double kRudderKBank = 0.006;
constexpr double kRudderKBeta = 0.03;
constexpr double kRudderKRoll = 0.012;
constexpr double kRudderArcK = 0.25;
constexpr double kRudderArcMaxTrim = 0.08;

// Datarefs the lateral chain reads and actuates.  The plugin shell keeps its
// own copy of the read-only state refs; this one is deliberately limited to what
// LNAV needs so the module can be moved out of the plugin.
struct LnavRefs {
    XPLMDataRef lat = nullptr, lon = nullptr, truePsi = nullptr, magPsi = nullptr;
    XPLMDataRef hpath = nullptr, gs = nullptr, vs = nullptr;
    XPLMDataRef theta = nullptr, phi = nullptr, alpha = nullptr;
    XPLMDataRef onground = nullptr, ias = nullptr, altInd = nullptr, ra = nullptr;
    XPLMDataRef selAlt = nullptr;
    XPLMDataRef apOn = nullptr, ap2On = nullptr, servos = nullptr, servos2 = nullptr;
    XPLMDataRef hmode = nullptr, gpss = nullptr;
    XPLMDataRef fdRollLeg = nullptr, fdRoll2 = nullptr, fdRollCopilot = nullptr;
    XPLMDataRef ovrRoll = nullptr;
    XPLMDataRef gpsCourse = nullptr, gpsDistNm = nullptr, gpsXtk = nullptr;
    XPLMDataRef gpsFromTo = nullptr, gpsTimeMin = nullptr, gpsSpeed = nullptr;
    XPLMDataRef magvar = nullptr;
    XPLMDataRef rudderTrim = nullptr, beta = nullptr;
};
LnavRefs R;

void BindRefs() {
    R.lat = XPLMFindDataRef("sim/flightmodel/position/latitude");
    R.lon = XPLMFindDataRef("sim/flightmodel/position/longitude");
    R.truePsi = XPLMFindDataRef("sim/flightmodel/position/true_psi");
    R.magPsi = XPLMFindDataRef("sim/flightmodel/position/mag_psi");
    R.hpath = XPLMFindDataRef("sim/flightmodel/position/hpath");
    R.gs = XPLMFindDataRef("sim/flightmodel/position/groundspeed");
    R.vs = XPLMFindDataRef("sim/flightmodel/position/vh_ind_fpm");
    R.theta = XPLMFindDataRef("sim/flightmodel/position/theta");
    R.phi = XPLMFindDataRef("sim/flightmodel/position/phi");
    R.alpha = XPLMFindDataRef("sim/flightmodel/position/alpha");
    R.onground = XPLMFindDataRef("sim/flightmodel/failures/onground_any");
    R.ias = XPLMFindDataRef("sim/cockpit2/gauges/indicators/airspeed_kts_pilot");
    R.altInd = XPLMFindDataRef("sim/cockpit2/gauges/indicators/altitude_ft_pilot");
    R.ra = XPLMFindDataRef("sim/cockpit2/gauges/indicators/radio_altimeter_height_ft_pilot");
    R.selAlt = XPLMFindDataRef("sim/cockpit/autopilot/altitude");

    R.apOn = XPLMFindDataRef("sim/cockpit2/autopilot/autopilot_on");
    R.ap2On = XPLMFindDataRef("sim/cockpit2/autopilot/autopilot2_on");
    R.servos = XPLMFindDataRef("sim/cockpit2/autopilot/servos_on");
    R.servos2 = XPLMFindDataRef("sim/cockpit2/autopilot/servos2_on");
    R.hmode = XPLMFindDataRef("sim/cockpit2/autopilot/heading_mode");
    R.gpss = XPLMFindDataRef("sim/cockpit2/autopilot/gpss_status");

    R.fdRollLeg = XPLMFindDataRef("sim/cockpit/autopilot/flight_director_roll");
    R.fdRoll2 = XPLMFindDataRef("sim/cockpit2/autopilot/flight_director_roll_deg");
    R.fdRollCopilot = XPLMFindDataRef("sim/cockpit2/autopilot/flight_director2_roll_deg");
    R.ovrRoll = XPLMFindDataRef("sim/operation/override/override_flightdir_roll");

    R.gpsCourse = XPLMFindDataRef("sim/cockpit/radios/gps_course_degtm");
    R.gpsDistNm = XPLMFindDataRef("sim/cockpit2/radios/indicators/gps_dme_distance_nm");
    R.gpsXtk = XPLMFindDataRef("sim/cockpit2/radios/indicators/gps_xtk");
    R.gpsFromTo = XPLMFindDataRef("sim/cockpit/radios/gps_fromto");
    R.gpsTimeMin = XPLMFindDataRef("sim/cockpit/radios/gps_dme_time_min");
    R.gpsSpeed = XPLMFindDataRef("sim/cockpit/radios/gps_dme_speed_kts");
    R.magvar = XPLMFindDataRef("sim/flightmodel/position/magnetic_variation");

    R.rudderTrim = XPLMFindDataRef("sim/cockpit2/controls/rudder_trim");
    R.beta = XPLMFindDataRef("sim/flightmodel/position/beta");
}

// Inputs the plugin shell hands in every frame (menu state + the last usable
// CDU page).  Kept as file statics so the lateral code reads them exactly the
// way it did before the split.
FplnPage g_page;
bool g_pageValid = false;
bool g_forceCdi = false;
bool g_disabled = false;

// Lateral state owned by this module.
FplnPage g_activePage;         // page with the course-consistent active fix
bool g_activeValid = false;
Guidance g_guidance;
Config g_cfg;
bool g_routeNavFix = false;    // active fix came from navdata

struct LnavRuntime {
    bool owned = false;
    bool seeded = false;
    double filt = 0.0;
    double out = 0.0;
    double logT = 0.0;
    double idleLogT = 0.0;
};

LnavRuntime L;

// Rudder turn coordination runtime.  The command is an ADDITIVE bias on the
// rudder trim; baseTrim is recovered from the readback every frame so the
// model's own trim survives, and release writes it straight back.
struct RudderRuntime {
    bool init = false;
    bool owned = false;
    double baseTrim = 0.0;
    double lastOut = 0.0;
    double out = 0.0;
    double lastBank = 0.0;
    double rollRate = 0.0;
    bool rollRateInit = false;
    int fightCount = 0;
    double divTimer = 0.0;
    double logT = 0.0;
};
RudderRuntime Y;

// Corner hold across an FMS sequence.  The X-Plane FMS advances its active leg
// at its own turn-anticipation distance (2-3 NM before the fix, i.e. right in
// the middle of a large turn).  Rebuilding the route from the new CDI course at
// that instant throws away the fly-by arc the aircraft is already flying: the
// synthetic leg starts at the new course, the guidance sees an arc of a few
// degrees around a point on that course and the FD rolls out, reverses and then
// pins at the bank limit (live 2026-12-12 PD311, 107 deg corner: command
// 22 -> 2 -> 25 deg, bank 21 -> 7 -> 25, aircraft 0.8 NM inside then 0.86 NM
// outside the outbound).  Keep the route (and therefore the arc) that the
// aircraft is flying until its wings are on the outbound course.
// A corner only earns the hold when it is big enough to still be in progress
// at the sequence instant.  15 deg keeps a normal 30 deg en-route turn (the
// X-Plane FMS sequences it 1 NM before the fix) while leaving small heading
// tweaks on the ordinary law.
constexpr double kCornerHoldMinArcDeg = 15.0;

struct CornerHold {
    bool valid = false;
    RouteSnapshot route;
    std::string activeIdent;
    bool hasNext = false;
    int nextCourse = 0;
    double outboundMagDeg = 0.0;
    double armedT = 0.0;
    // "FMS sequenced the course but not the fix" hold: gps_dme_distance_nm
    // still points at the OLD fix, so the distance must not be used to place
    // the next corner.  Released when the distance jumps to the new leg.
    bool waitDistanceJump = false;
    double armCdiDist = 0.0;
};
CornerHold g_hold;

// The route / CDI the guidance saw on the previous frame, used to recognise the
// sequence instant (a CDI course jump that lands on the planned outbound).
RouteSnapshot g_lastRoute;
bool g_haveLastRoute = false;
std::string g_lastActiveIdent;
bool g_lastHasNext = false;
int g_lastNextCourse = 0;
double g_lastCdiCourse = 0.0;
bool g_haveLastCdiCourse = false;
double g_lastCdiDist = 0.0;
bool g_haveLastCdiDist = false;

// Last planned-turn bank command and its age.  Used only to bridge a one/two
// frame arc drop-out so the straight-leg law can never fire mid-turn (see
// BankTargetFromGuidance).
double g_turnMemBankDeg = 0.0;
double g_turnMemT = -1000.0;
bool g_turnMemRollOut = false;
bool g_turnMemRfArc = false;
// Physical identity of the arc the remembered RF command belonged to.  Book row
// indices cannot be used: every FPLN rescan renumbers them (live 2026-12-13
// t=705.7: the same LS819 arc moved leg=47 -> 1 -> 7) and the bridge was lost
// mid-arc.
RfArcIdentity g_turnMemRfId;

// Snapshot the status window draws from (written by UpdateLnav once a frame).
StatusSnapshot g_stat;

//*************************************************************************************--
//* AIRCRAFT STATE / CDI
//*************************************************************************************--

AircraftState ReadAircraftState() {
    AircraftState st;
    st.lat = RdF(R.lat);
    st.lon = RdF(R.lon);
    if (!std::isfinite(st.lat) || !std::isfinite(st.lon) ||
        std::abs(st.lat) > 90.0 || (st.lat == 0.0 && st.lon == 0.0)) {
        return st;
    }
    st.valid = true;
    st.onGround = RdI(R.onground, 1) == 1;
    const int ap1 = RdI(R.apOn), srv1 = RdI(R.servos);
    const int ap2 = RdI(R.ap2On), srv2 = RdI(R.servos2);
    st.apEngaged = a333::AnyAutopilotEngaged(ap1, srv1, ap2, srv2);
    st.lnavModeDetected = RdI(R.gpss) >= 1 || RdI(R.hmode) == 13;
    st.trackTrueDeg = RdF(R.hpath);
    st.magVarDeg = RdF(R.magvar);
    st.gsKts = RdF(R.gs) * kKtPerMps;
    st.altFt = RdF(R.altInd);
    st.vsFpm = RdF(R.vs);
    st.iasKts = RdF(R.ias);
    st.selectedAltFt = RdF(R.selAlt);
    st.fdRollDeg = a333::Autopilot2OnlyEngaged(ap1, srv1, ap2, srv2)
                       ? RdF(R.fdRollCopilot)
                       : RdF(R.fdRoll2);
    st.bankDeg = RdF(R.phi);
    st.pitchDeg = RdF(R.theta);
    st.pitchDegValid = true;
    st.alphaDeg = RdF(R.alpha);
    st.alphaDegValid = true;
    return st;
}

double LnavDistanceNm() {
    double d = RdF(R.gpsDistNm);
    if (d <= 0.01) {
        const double speed = RdF(R.gpsSpeed);
        const double minutes = RdF(R.gpsTimeMin);
        d = speed * minutes / 60.0;
    }
    return d;
}

CdiInput ReadCdi() {
    CdiInput cdi;
    const double course = RdF(R.gpsCourse);
    cdi.courseMagDeg = course;
    cdi.valid = course != 0.0;
    cdi.xtkNm = RdF(R.gpsXtk);      // + = aircraft left of course (A330)
    cdi.xtkValid = cdi.valid;
    cdi.signIsCorrection = false;
    cdi.distanceNm = LnavDistanceNm();
    cdi.fromTo = RdI(R.gpsFromTo);
    return cdi;
}

//*************************************************************************************--
//* SYNTHETIC ROUTE
//* Only the active leg and the next leg are known from the FPLN page, so the
//* snapshot is rebuilt from the FMS remaining distance, the current course and
//* the next leg's course/distance.  guidance.cpp then owns the fly-by corner.
//*************************************************************************************--

bool PageUsable(const FplnPage& p, double courseMag) {
    if (p.activeIdent.empty() || !p.hasNextCourse) return false;
    if (p.hasPrevCourse &&
        std::abs(TurnDelta(static_cast<double>(p.prevCourse), courseMag)) > kCourseSignCheckDeg) {
        return false;
    }
    if (p.courseAtParse != 0.0 &&
        std::abs(TurnDelta(p.courseAtParse, courseMag)) > kCourseSignCheckDeg) {
        return false;
    }
    return true;
}

void CopyVertical(RouteWaypoint& w, const FplnItem& item);
void CopyVertical(RouteWaypoint& w, const FplnPage& page, const std::string& ident);

RouteSnapshot BuildSyntheticRoute(const FplnPage& page, const AircraftState& st,
                                  const CdiInput& cdi) {
    RouteSnapshot r;
    if (!cdi.valid || !(cdi.distanceNm > 0.05) || page.activeIdent.empty()) return r;

    const double courseTrue = trueFromMagnetic(cdi.courseMagDeg, st.magVarDeg);
    // A330 gps_xtk is positive to the LEFT.  Project the aircraft onto the real
    // course line before placing the active fix.  destinationPoint() clamps a
    // negative distance to zero, so the perpendicular move must use |xtk| with
    // the bearing chosen by the sign: otherwise a right-hand offset built the
    // line through the aircraft (xtk read 0) and the 0.2 NM bias never closed.
    const double xtkRight = -cdi.xtkNm;
    const double absXtk = std::abs(xtkRight);
    const double perpBearing = xtkRight >= 0.0 ? courseTrue - 90.0 : courseTrue + 90.0;

    double onLat = st.lat;
    double onLon = st.lon;
    if (absXtk > 1e-6) {
        destinationPoint(st.lat, st.lon, perpBearing, absXtk, onLat, onLon);
    }

    double fixLat = 0.0;
    double fixLon = 0.0;
    destinationPoint(onLat, onLon, courseTrue, cdi.distanceNm, fixLat, fixLon);

    const double legLen = std::max(40.0, cdi.distanceNm + 30.0);
    double startLat = 0.0;
    double startLon = 0.0;
    destinationPoint(fixLat, fixLon, courseTrue + 180.0, legLen, startLat, startLon);

    RouteWaypoint w0;
    w0.lat = startLat;
    w0.lon = startLon;
    w0.posValid = true;
    w0.id = "";

    RouteWaypoint w1;
    w1.lat = fixLat;
    w1.lon = fixLon;
    w1.posValid = true;
    w1.id = page.activeIdent;
    CopyVertical(w1, page, page.activeIdent);

    RouteLeg leg0;
    leg0.firstWpt = 0;
    leg0.lastWpt = 1;
    leg0.inboundCourseValid = true;
    leg0.inboundCourseTrueDeg = courseTrue;

    r.wpts.push_back(w0);
    r.wpts.push_back(w1);
    r.legs.push_back(leg0);

    const bool haveNext = page.hasNextCourse && page.nextDist > 0;
    if (haveNext) {
        const double nextTrue = trueFromMagnetic(static_cast<double>(page.nextCourse), st.magVarDeg);
        RouteWaypoint w2;
        destinationPoint(fixLat, fixLon, nextTrue, static_cast<double>(page.nextDist),
                         w2.lat, w2.lon);
        w2.posValid = true;
        w2.id = "";
        CopyVertical(w2, page, page.nextIdent);
        RouteLeg leg1;
        leg1.firstWpt = 1;
        leg1.lastWpt = 2;
        r.wpts.push_back(w2);
        r.legs.push_back(leg1);
        r.nextLeg = 1;
        r.nextId = "";
    }

    r.valid = true;
    r.sourceRoute = true;
    r.wptCount = static_cast<int>(r.wpts.size());
    r.legCount = static_cast<int>(r.legs.size());
    r.activeWpt = 1;
    r.activeLeg = 0;
    r.activeId = page.activeIdent;
    return r;
}

//*************************************************************************************--
//* PRE-BUILT ROUTE FROM THE SCANNED FPLN PAGE STACK
//* The auto page scan captures every FPLN page; the whole stack is turned into
//* one ordered row list and the active leg is the one whose course matches the
//* FMS course.  The fixes after it are laid out leg by leg from the page's
//* course/distance pairs, so guidance can anticipate every corner ahead instead
//* of only the next one.  Airbus marks nothing on most pages: the active fix is
//* simply the waypoint row BELOW the active leg row (e.g. SS303 under the
//* PIKAS1 BRG288 leg), which is what this uses.
//*************************************************************************************--

struct BookRow {
    bool leg = false;
    std::string ident;   // waypoint
    bool overfly = false;   // U+0394 (delta) fix: cross before turning
    int course = 0;      // leg
    int dist = 0;        // leg
    bool arc = false;    // RF leg ("05 ARC"): course is the entry tangent
    double arcRadiusNm = 0.0;
    int altFt = 0;
    bool altValid = false;
    AltConstraint altConstraint = AltAt;
    int estSpeedKt = 0;
    bool speedValid = false;
    int constraintSpeedKt = 0;
};

void CopyVertical(RouteWaypoint& w, const FplnItem& item) {
    w.altFt = item.altFt;
    w.altValid = item.altValid;
    w.altConstraint = item.altConstraint;
    w.estSpeedKt = item.estSpeedKt;
    w.speedValid = item.speedValid;
    w.constraintSpeedKt = item.constraintSpeedKt;
}

void CopyVertical(RouteWaypoint& w, const BookRow& row) {
    w.altFt = row.altFt;
    w.altValid = row.altValid;
    w.altConstraint = row.altConstraint;
    w.estSpeedKt = row.estSpeedKt;
    w.speedValid = row.speedValid;
    w.constraintSpeedKt = row.constraintSpeedKt;
}

void CopyVertical(RouteWaypoint& w, const FplnPage& page, const std::string& ident) {
    if (ident.empty()) return;
    for (const FplnItem& item : page.items) {
        if (!item.leg && item.ident == ident) {
            CopyVertical(w, item);
            return;
        }
    }
}

struct FplnBook {
    std::vector<BookRow> rows;
    bool valid = false;
};

std::map<int, CduRows> g_pages;   // committed page stack
FplnBook g_book;
int g_bookGen = 0;   // bumped on every committed scan (see RouteTrack)

// CIFP is deliberately harvested from the actual route, not scanned globally.
// Only airports named on the captured FPLN pages are loaded (and each only once).
CifpRfSession g_cifp;

void RememberCifpAirport(const std::string& token) {
    if (token.size() != 4) return;
    std::string icao = token;
    for (char& c : icao) {
        if (!std::isalpha(static_cast<unsigned char>(c))) return;
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
    if (!g_cifp.airports.insert(icao).second) return;
    if (g_cifp.index.loadAirport(icao)) {
        Logf("CIFP airport=%s arcs=%zu", icao.c_str(), g_cifp.index.arcCount());
    }
}

void HarvestCifpAirports(const std::map<int, CduRows>& pages) {
    g_cifp.index.setRootPath(g_nav.rootPath());
    for (const auto& page : pages) {
        bool destinationNext = false;
        for (const std::string& line : page.second) {
            if (line.compare(0, 4, "DEST") == 0) {
                destinationNext = true;
                continue;
            }
            if (destinationNext && !line.empty()) {
                std::size_t end = 0;
                while (end < line.size() &&
                       !std::isspace(static_cast<unsigned char>(line[end]))) {
                    ++end;
                }
                RememberCifpAirport(line.substr(0, end));
                destinationNext = false;
            }

            // A standalone four-letter origin/destination on a left-aligned row.
            if (!line.empty() &&
                !std::isspace(static_cast<unsigned char>(line[0]))) {
                RememberCifpAirport(line.substr(0, 4));
            }
            // Procedure/runway labels such as ZULS28R and ZULS10L.
            for (std::size_t i = 0; i + 6 <= line.size(); ++i) {
                if (i > 0 && std::isalnum(static_cast<unsigned char>(line[i - 1]))) {
                    continue;
                }
                bool match = true;
                for (std::size_t j = 0; j < 4; ++j) {
                    if (!std::isalpha(static_cast<unsigned char>(line[i + j]))) {
                        match = false;
                    }
                }
                if (!match || !std::isdigit(static_cast<unsigned char>(line[i + 4])) ||
                    !std::isdigit(static_cast<unsigned char>(line[i + 5]))) {
                    continue;
                }
                const std::size_t end = i + 6;
                if (end < line.size() &&
                    std::isalpha(static_cast<unsigned char>(line[end])) &&
                    line[end] != 'L' && line[end] != 'R' && line[end] != 'C') {
                    continue;
                }
                RememberCifpAirport(line.substr(i, 4));
            }
        }
    }
}

// Hold fixes found on the FPLN pages ("HOLD R" rows).  Our route model has no
// racetrack support: when the active fix is one of these, the lateral axis is
// handed back to the model's native LNAV, which flies the FMS hold.
//
// `armed` is the right-hand field of the HOLD row.  Per the user (2026-12-12
// 23:2x) HOLD means the FMS is LEAVING the hold, not entering it: the live log
// shows the field blank at the fix and "EXIT" while the aircraft is holding, so
// it must not gate the handover (that would hand over exactly on the way out).
// It is kept and logged; it may later gate the resume.
std::vector<a333::FplnHold> g_holds;

void RebuildBook() {
    FplnBook b;
    g_holds.clear();
    std::vector<std::string> seenPages;
    for (const auto& kv : g_pages) {
        // Cut the destination summary ("DEST  UTC  DIST  EFOB" + the airport
        // line) off the last page: it parses like a waypoint.
        CduRows rows;
        for (const std::string& line : kv.second) {
            if (line.compare(0, 4, "DEST") == 0) break;
            rows.push_back(line);
        }
        // A scan started on a later page can capture the same page twice (the
        // page-down press did not change the CDU).  Concatenating the duplicate
        // repeats every row and, worse, can place downstream fixes before the
        // active leg - the book then cannot advance past its own active fix
        // (live 2026-12-15 LS985: next= empty while LS987 sat earlier in the
        // book, every rescan rejected as a partial tail subset).  Keep the
        // first capture of each page.
        std::string pageSig;
        for (const std::string& line : rows) {
            pageSig += line;
            pageSig.push_back('\x1f');
        }
        if (!pageSig.empty() &&
            std::find(seenPages.begin(), seenPages.end(), pageSig) !=
                seenPages.end()) {
            continue;
        }
        if (!pageSig.empty()) seenPages.push_back(pageSig);
        const FplnPage p = ParseFpln(rows);
        // Only real F-PLN pages carry the route.  The page scan can also land on
        // DIR TO / ALTN / DATA pages (or a page the CDU wrapped onto); those
        // parse into bogus legs and duplicate the idents, which then lets the
        // track advance through them (live 2026-12-13: LS608/LS610/LS420/LS422
        // appeared twice in one book).  Every F-PLN page title carries "FROM".
        if (p.title.find("FROM") == std::string::npos) continue;
        for (const a333::FplnHold& h : p.holds) {
            if (h.fix.empty()) continue;
            bool known = false;
            for (a333::FplnHold& e : g_holds) {
                if (e.fix != h.fix) continue;
                e.armed = h.armed;   // the field flips as the FMS leaves the hold
                known = true;
                break;
            }
            if (!known) g_holds.push_back(h);
        }
        for (const FplnItem& it : p.items) {
            BookRow row;
            row.leg = it.leg;
            row.ident = it.leg ? std::string() : it.ident;
            row.overfly = it.overfly;
            row.course = it.course;
            row.dist = it.dist;
            row.arc = it.arc;
            row.arcRadiusNm = it.arcRadiusNm;
            row.altFt = it.altFt;
            row.altValid = it.altValid;
            row.altConstraint = it.altConstraint;
            row.estSpeedKt = it.estSpeedKt;
            row.speedValid = it.speedValid;
            row.constraintSpeedKt = it.constraintSpeedKt;
            b.rows.push_back(row);
        }
    }
    b.valid = b.rows.size() >= 2;
    // Never replace a working book with an empty/broken capture.
    if (!b.valid && g_book.valid) return;
    g_book = b;
    ++g_bookGen;
}

// (The old course-only FindActiveLegRow was removed: InitTrack now scores the
// candidates by course plus the navdata distance of their end fix, because a
// course-only match picked a distant leg on the same heading.)

//*************************************************************************************--
//* LEG TRACKING
//*
//* Selecting the active leg from the CDI course + distance every frame is what
//* made sequencing fragile: the FMS changes the course at its turn lead but
//* keeps gps_dme_distance_nm on the OLD fix, so the rebuilt route planned the
//* next corner at the old fix's distance (live 2026-12-12: POMOK's 27.8 deg
//* corner was flown 6 NM early and the turn ended 1.4 NM wide).  Instead the
//* leg is selected ONCE from the CDI, its end fix is LOCKED in space, and the
//* track only advances when the aircraft has actually flown the corner.
//*************************************************************************************--

struct RouteTrack {
    bool valid = false;
    int bookGen = -1;
    int legRow = -1;        // book leg row being flown
    int wptRow = -1;        // its end-fix waypoint row
    int legCourse = 0;      // page course of that leg (re-anchor fallback)
    std::string fixId;
    double startLat = 0.0, startLon = 0.0;
    double fixLat = 0.0, fixLon = 0.0;
    int nextLegRow = -1;
    int nextWptRow = -1;
    std::string nextId;
    double nextLat = 0.0, nextLon = 0.0;
    double legLen = 0.0;
    double lastDistToFix = 1.0e9;
    // RF leg being flown: the guidance flies the circle itself when the leg
    // carries its geometry (radius, centre, turn), so the track keeps the arc
    // parameters that the FPLN row and the fix geometry give.
    bool arc = false;
    // RF geometry is complete and this leg is waiting for the FMS to sequence.
    // This must survive across frames because the next fly-by may already be busy.
    bool rfAdvanceReady = false;
    double arcRadiusNm = 0.0;
    double arcEntryCourseTrueDeg = 0.0;   // tangent at the entry fix
    // Outbound tangent of the arc, carried forward so a chained arc (two ARC
    // rows in a row, as on the ZULS DEP28R) uses the previous arc's exit
    // tangent instead of the stale printed TRK.
    double arcExitTangentTrueDeg = 0.0;
    // Geometry of the tracked arc as the guidance last accepted it.  The exit
    // bridge needs it to keep following the circle when the next leg continues
    // the same turn as another RF arc.
    bool rfGeomValid = false;
    double rfCenterLat = 0.0, rfCenterLon = 0.0;
    double rfRadiusNm = 0.0;
    int rfTurn = 0;                  // +1 right, -1 left
    double rfRadialEndDeg = 0.0;
};
RouteTrack g_track;
bool g_arcWasBusy = false;
void ResetRfArcRuntime();

int NextWptRow(const FplnBook& b, int legRow) {
    for (int i = legRow + 1; i < static_cast<int>(b.rows.size()); ++i) {
        if (!b.rows[i].leg) return i;
    }
    return -1;
}

// "(LIM)   0712  250/ FL100" 这类带括号的行满足航点行语法，但它不是航路点：
// 引擎的 placeholderIdent() 拒绝让它当航段起点，转而用 CDI 航向重建入弯线
// （2026-12-16 0.6.30 实飞：HC212 / (LIM) / "←HC213 BRG148° 22" 让最后一段变成
// ROUTE/SYNTH 去追已经失效的 248.9 航向，cmd=-25）。航段起点查找因此跳过它们，
// 向上取最近的真实航点行；这些行仍留在路书里，纵向剖面照常使用其限制。
bool IsPlaceholderRow(const BookRow& row) {
    const std::string& id = row.ident;
    return id.size() >= 3 && id.front() == '(' && id.back() == ')';
}

int PrevWptRow(const FplnBook& b, int legRow) {
    for (int i = legRow - 1; i >= 0; --i) {
        if (!b.rows[i].leg && !IsPlaceholderRow(b.rows[i])) return i;
    }
    return -1;
}

int NextLegRow(const FplnBook& b, int wptRow) {
    for (int i = wptRow + 1; i < static_cast<int>(b.rows.size()); ++i) {
        if (b.rows[i].leg) return i;
    }
    return -1;
}

// Waypoint row for an identifier (needed to find the leg after a HOLD when the
// DIR branch was active and no RouteTrack exists for it).
int FindWptRowByIdent(const FplnBook& b, const std::string& ident) {
    if (ident.empty()) return -1;
    for (int i = 0; i < static_cast<int>(b.rows.size()); ++i) {
        if (!b.rows[i].leg && b.rows[i].ident == ident) return i;
    }
    return -1;
}

// End fix of a book leg: the real nav fix when it resolves to a plausible
// distance ahead, otherwise the leg's own course/distance from the start fix.
// The CDI distance is deliberately NOT used here - that is what used to move
// the corner every frame.
bool PlaceFixFrom(const FplnBook& b, int wptRow, double startLat,
                  double startLon, double magVarDeg, double& outLat,
                  double& outLon, bool& navFix) {
    navFix = false;
    if (wptRow < 0 || wptRow >= static_cast<int>(b.rows.size())) return false;
    int legRow = -1;
    for (int i = wptRow - 1; i >= 0; --i) {
        if (b.rows[i].leg) {
            legRow = i;
            break;
        }
    }
    if (legRow < 0) return false;
    const BookRow& leg = b.rows[static_cast<size_t>(legRow)];
    const std::string& id = b.rows[static_cast<size_t>(wptRow)].ident;
    if (!id.empty()) {
        std::vector<std::string> one(1, id);
        std::vector<NavFix> out;
        g_nav.resolve(one, startLat, startLon, out);
        if (!out.empty() && out[0].valid) {
            const double d = distanceNm(startLat, startLon, out[0].lat, out[0].lon);
            const double expect = static_cast<double>(leg.dist);
            // An ARC row on the active leg prints the REMAINING arc distance,
            // not the leg length (live 2026-12-15: "20 ARC BRG085 1" on an
            // 8.6 NM arc).  Judging the nav fix by that number rejects the
            // real fix and projects the exit fix 1 NM ahead, which then reads
            // as "passed" immediately.  Arc rows only need a sane radius.
            const bool plausible =
                leg.arc ? (d > 0.05 && d < std::max(60.0, leg.arcRadiusNm * 6.0))
                        : (expect > 0.0 ? (d > 0.05 && d < expect * 3.0 + 5.0)
                                        : (d > 0.05 && d < 60.0));
            if (plausible) {
                outLat = out[0].lat;
                outLon = out[0].lon;
                navFix = true;
                return true;
            }
        }
    }
    if (leg.dist <= 0) return false;
    destinationPoint(startLat, startLon,
                     trueFromMagnetic(static_cast<double>(leg.course), magVarDeg),
                     static_cast<double>(leg.dist), outLat, outLon);
    return true;
}

// Place the leg after the given track's end fix.  Legs without geometry
// (heading / placeholder, dist <= 0) are skipped so the track can never stall
// on the leg it just flew.
void PlaceTrackNext(const FplnBook& b, const AircraftState& st, RouteTrack& t) {
    t.nextWptRow = -1;
    t.nextId.clear();
    t.nextLegRow = NextLegRow(b, t.wptRow);
    for (int tries = 0; tries < 3 && t.nextLegRow >= 0; ++tries) {
        t.nextWptRow = NextWptRow(b, t.nextLegRow);
        if (t.nextWptRow < 0) break;
        bool nf = false;
        if (PlaceFixFrom(b, t.nextWptRow, t.fixLat, t.fixLon, st.magVarDeg,
                         t.nextLat, t.nextLon, nf)) {
            t.nextId = b.rows[static_cast<size_t>(t.nextWptRow)].ident;
            return;
        }
        t.nextLegRow = NextLegRow(b, t.nextWptRow);
        t.nextWptRow = -1;
    }
    if (t.nextWptRow < 0) t.nextLegRow = -1;
}

// Keep the cached geometry of the next waypoint tied to the navigation
// database, not to a page-predicted leg.  On an active FPLN leg the FMS rewrites
// the BRG/dist line continuously (and drops the course on the following
// dist-only row); those live-prediction rows are not route geometry.  A stale
// or projected nextLat makes the turn-anticipation and AdvanceTrack believe a
// waypoint is one mile away: live 2026-12-20, active UU614 on final approach,
// g_track.nextLat was ~1 NM from UU615 while the true UU614 was 8.1 NM ahead;
// track advance logged len=1.0 and immediately turned the aircraft right.
// Refreshing by identifier from the nav index keeps the next-fix position
// authoritative on every update; the book rows still supply sequencing.
void RefreshTrackNextFromNav() {
    if (!g_track.valid || g_track.nextId.empty()) return;
    std::vector<std::string> one(1, g_track.nextId);
    std::vector<NavFix> out;
    g_nav.resolve(one, g_track.fixLat, g_track.fixLon, out);
    if (out.empty() || !out[0].valid) return;
    if (!std::isfinite(out[0].lat) || !std::isfinite(out[0].lon)) return;
    const double navDist =
        distanceNm(g_track.fixLat, g_track.fixLon, out[0].lat, out[0].lon);
    if (!(navDist > 0.05) || !(navDist < 500.0)) return;
    const double cachedDist =
        distanceNm(g_track.fixLat, g_track.fixLon, g_track.nextLat, g_track.nextLon);
    g_track.nextLat = out[0].lat;
    g_track.nextLon = out[0].lon;
    if (!(std::abs(navDist - cachedDist) <= 0.05)) {
        Logf("E,t=%.1f,track next nav refresh fix=%s nav=%.2f cached=%.2f",
             g_clock, g_track.nextId.c_str(), navDist, cachedDist);
    }
}

bool InitTrack(const FplnBook& b, const AircraftState& st, const CdiInput& cdi) {
    // Pick the active leg by COURSE AND navdata distance.  A course-only match
    // (the old FindActiveLegRow) picked a leg 400 NM away on the same 270 deg
    // course (live 2026-12-13 ZULS: DUMIX instead of the SID leg), which put
    // the active point and its turn at the wrong fix.  Only legs whose end fix
    // sits at the FMS remaining distance are accepted; when none does (fix not
    // resolvable, or the CDI distance lags), the best course match is kept and
    // the fix is projected from the CDI as before.
    int k = -1;
    int w = -1;
    double fixLat = 0.0;
    double fixLon = 0.0;
    bool navFix = false;
    {
        double bestScore = 1.0e9;
        int bestCourseOnly = -1;
        double bestCourseErr = 1.0e9;
        // A leg may only be the active one if its end fix is in the same
        // neighbourhood as the aircraft: on a long route the same heading
        // repeats hundreds of miles apart (live 2026-12-13: LADUP, 700 NM down
        // the route, beat the real ZULS SID leg and the aircraft never
        // sequenced at LS803).
        const double maxFixDistNm = std::max(80.0, cdi.distanceNm * 8.0);
        for (int i = 0; i < static_cast<int>(b.rows.size()); ++i) {
            if (!b.rows[i].leg) continue;
            const double courseErr =
                std::abs(TurnDelta(static_cast<double>(b.rows[i].course),
                                   cdi.courseMagDeg));
            // An RF leg prints only its ENTRY tangent, so the live CDI course
            // walks away from it as the arc is flown: with the 12 deg window the
            // arc leg drops out half way round and a leg two fixes later wins
            // (live 2026-12-13: active LS422 while the ND showed LS608).  The
            // window covers the arc's swept angle (arc length / radius).
            double courseWin = 12.0;
            if (b.rows[i].arc) {
                const double sweep =
                    b.rows[i].arcRadiusNm > 0.3 && b.rows[i].dist > 0
                        ? static_cast<double>(b.rows[i].dist) /
                              b.rows[i].arcRadiusNm * 57.29578
                        : 30.0;
                courseWin = std::min(120.0, std::max(25.0, sweep + 15.0));
            }
            if (courseErr > courseWin) continue;
            if (courseErr < bestCourseErr) {
                bestCourseErr = courseErr;
                bestCourseOnly = i;
            }
            const int wi = NextWptRow(b, i);
            if (wi < 0) continue;
            const std::string& id = b.rows[static_cast<size_t>(wi)].ident;
            if (id.empty()) continue;
            std::vector<std::string> one(1, id);
            std::vector<NavFix> out;
            g_nav.resolve(one, st.lat, st.lon, out);
            if (out.empty() || !out[0].valid) continue;
            const double d = distanceNm(st.lat, st.lon, out[0].lat, out[0].lon);
            if (d < 0.2 || d > maxFixDistNm) continue;
            // Distance error dominates; the course only breaks ties between
            // legs that end at the same place.
            const double score = std::abs(d - cdi.distanceNm) + 0.5 * courseErr;
            if (score < bestScore) {
                bestScore = score;
                k = i;
                w = wi;
                fixLat = out[0].lat;
                fixLon = out[0].lon;
                navFix = true;
            }
        }
        // Nothing resolvable near the aircraft: keep the best course match and
        // project the fix from the CDI (the old behaviour, logged navfix=0).
        if (k < 0 && bestCourseOnly >= 0) {
            k = bestCourseOnly;
            w = NextWptRow(b, k);
            if (w < 0) return false;
        }
    }
    if (k < 0) return false;
    BookRow leg = b.rows[static_cast<size_t>(k)];
    double courseTrue =
        trueFromMagnetic(static_cast<double>(leg.course), st.magVarDeg);

    // Active fix: the real nav fix when it sits at the FMS remaining distance,
    // otherwise project the aircraft onto the CDI line.  This is the only place
    // the CDI distance positions a fix - afterwards it is locked.
    if (!navFix) {
        const std::string& id = b.rows[static_cast<size_t>(w)].ident;
        if (!id.empty()) {
            std::vector<std::string> one(1, id);
            std::vector<NavFix> out;
            g_nav.resolve(one, st.lat, st.lon, out);
            if (!out.empty() && out[0].valid) {
                const double d =
                    distanceNm(st.lat, st.lon, out[0].lat, out[0].lon);
                const double tol = std::max(3.0, cdi.distanceNm * 0.25);
                if (std::abs(d - cdi.distanceNm) <= tol) {
                    fixLat = out[0].lat;
                    fixLon = out[0].lon;
                    navFix = true;
                }
            }
        }
    }
    if (!navFix) {
        const double xtkRight = -cdi.xtkNm;
        const double absXtk = std::abs(xtkRight);
        const double perp =
            xtkRight >= 0.0 ? courseTrue - 90.0 : courseTrue + 90.0;
        double onLat = st.lat;
        double onLon = st.lon;
        if (absXtk > 1e-6) {
            destinationPoint(st.lat, st.lon, perp, absXtk, onLat, onLon);
        }
        destinationPoint(onLat, onLon, courseTrue, cdi.distanceNm, fixLat, fixLon);
    }

    // Leg start: the real previous fix when available (the fix-to-fix line is
    // the one the ND draws), otherwise extrapolate back along the leg.
    double startLat = 0.0;
    double startLon = 0.0;
    bool haveStart = false;
    const int pw = PrevWptRow(b, k);
    if (pw >= 0 && !b.rows[static_cast<size_t>(pw)].ident.empty()) {
        std::vector<std::string> one(1, b.rows[static_cast<size_t>(pw)].ident);
        std::vector<NavFix> out;
        g_nav.resolve(one, st.lat, st.lon, out);
        if (!out.empty() && out[0].valid) {
            const double d =
                distanceNm(out[0].lat, out[0].lon, fixLat, fixLon);
            if (d > 0.2 && (leg.dist <= 0 || d < leg.dist * 3.0 + 10.0)) {
                startLat = out[0].lat;
                startLon = out[0].lon;
                haveStart = true;
            }
        }
    }
    if (!haveStart) {
        destinationPoint(fixLat, fixLon, courseTrue + 180.0,
                         std::max(40.0, cdi.distanceNm + 30.0), startLat,
                         startLon);
    }
    // 偏移生效期间 FMS 的 CDI 可能还停在一个已经飞过的航点上：它不知道偏移，飞机
    // 横向偏出它的航线后它不切点。按这种 CDI 初始化会把已过的航点当活动点、往回飞，
    // 所以顺延到下一段。判定与 UpdateTrack 的过点判定一致：沿航迹投影已到航点。
    if (g_offsetSpec.active) {
        for (int step = 0; step < 4; ++step) {
            const double len = distanceNm(startLat, startLon, fixLat, fixLon);
            const double along =
                alongTrackNm(st.lat, st.lon, startLat, startLon, fixLat, fixLon);
            if (!TrackLegPassed(len, along)) break;
            const int nk = NextLegRow(b, w);
            const int nw = nk >= 0 ? NextWptRow(b, nk) : -1;
            double nLat = 0.0;
            double nLon = 0.0;
            bool nf = false;
            if (nk < 0 || nw < 0 ||
                !PlaceFixFrom(b, nw, fixLat, fixLon, st.magVarDeg, nLat, nLon,
                              nf)) {
                break;
            }
            Logf("E,t=%.1f,track init skip passed fix=%s -> %s", g_clock,
                 b.rows[static_cast<size_t>(w)].ident.c_str(),
                 b.rows[static_cast<size_t>(nw)].ident.c_str());
            startLat = fixLat;
            startLon = fixLon;
            fixLat = nLat;
            fixLon = nLon;
            k = nk;
            w = nw;
            leg = b.rows[static_cast<size_t>(k)];
        }
    }
    courseTrue = bearingTrue(startLat, startLon, fixLat, fixLon);

    g_track = RouteTrack{};
    g_track.valid = true;
    g_track.bookGen = g_bookGen;
    g_track.legRow = k;
    g_track.wptRow = w;
    g_track.legCourse = leg.course;
    g_track.fixId = b.rows[static_cast<size_t>(w)].ident;
    g_track.startLat = startLat;
    g_track.startLon = startLon;
    g_track.fixLat = fixLat;
    g_track.fixLon = fixLon;
    g_track.legLen = distanceNm(startLat, startLon, fixLat, fixLon);
    g_track.lastDistToFix =
        distanceNm(st.lat, st.lon, g_track.fixLat, g_track.fixLon);
    g_track.arc = leg.arc;
    g_track.arcRadiusNm = leg.arcRadiusNm;
    if (leg.arc) {
        // The FPLN row above the entry fix carries the TRK through it, which is
        // the arc's entry tangent - but consecutive ARC rows print no TRK, so on
        // a chained arc `leg.course` is the last STRAIGHT leg's track and the
        // tangent is wrong by half the swept angle (live 2026-12-13: 255 used
        // for an arc whose tangent was 267, centre half a sweep off, the aircraft
        // flew the plugin's circle perfectly and drifted 0.4 NM off the FMS one).
        // The chord bearing comes from the two fixes and the swept angle from
        // arc length / radius, so the tangent is chord -/+ sweep/2; the aircraft's
        // own track says which side.
        double tangent =
            leg.course != 0
                ? trueFromMagnetic(static_cast<double>(leg.course), st.magVarDeg)
                : courseTrue;
        // The inbound leg's printed TRK is the arc's entry tangent (an RF arc
        // is tangent to the inbound at the entry fix), matching the CIFP entry
        // value.  Prefer it over the track-side guess below, which
        // mid-arc sits near the EXIT tangent and flips the mirror (live
        // 2026-12-13 0.4.5 t=141.4: R=5 left arc re-init picked turn=+1 and the
        // entry reversed the bank -11.9 -> +11).
        int prevLeg = -1;
        for (int j = k - 1; j >= 0; --j) {
            if (b.rows[static_cast<size_t>(j)].leg) { prevLeg = j; break; }
        }
        const bool haveInbound =
            prevLeg >= 0 && b.rows[static_cast<size_t>(prevLeg)].course != 0;
        if (haveInbound) {
            tangent = trueFromMagnetic(
                static_cast<double>(b.rows[static_cast<size_t>(prevLeg)].course),
                st.magVarDeg);
        } else if (leg.arcRadiusNm > 0.3 && std::isfinite(st.trackTrueDeg)) {
            const double chord = bearingTrue(startLat, startLon, fixLat, fixLon);
            const double chordNm = distanceNm(startLat, startLon, fixLat, fixLon);
            // Swept angle from the geometry (chord and radius), not from the
            // printed arc length, which is rounded to whole miles.
            double sweep = 0.0;
            if (chordNm > 0.05 && chordNm <= 2.0 * leg.arcRadiusNm) {
                sweep = 2.0 *
                        std::asin(std::min(1.0, chordNm / (2.0 * leg.arcRadiusNm))) *
                        57.29578;
            } else if (leg.dist > 0) {
                sweep = static_cast<double>(leg.dist) / leg.arcRadiusNm * 57.29578;
            }
            sweep = std::min(170.0, sweep);
            // Only when the aircraft is roughly heading along the arc, otherwise
            // the track belongs to the previous leg and would pick the wrong side.
            if (sweep > 1.0 &&
                std::abs(TurnDelta(chord, st.trackTrueDeg)) <=
                    0.5 * sweep + 10.0) {
                const double right = normalize360(chord - 0.5 * sweep);
                const double left = normalize360(chord + 0.5 * sweep);
                tangent = std::abs(TurnDelta(st.trackTrueDeg, right)) <=
                                  std::abs(TurnDelta(st.trackTrueDeg, left))
                              ? right
                              : left;
            }
        }
        g_track.arcEntryCourseTrueDeg = tangent;
    }
    g_routeNavFix = navFix;

    g_track.nextLegRow = NextLegRow(b, w);
    PlaceTrackNext(b, st, g_track);
    Logf("E,t=%.1f,track init leg=%d fix=%s navfix=%d len=%.1f next=%s",
         g_clock, k, g_track.fixId.c_str(), navFix ? 1 : 0, g_track.legLen,
         g_track.nextId.c_str());
    if (g_track.arc) {
        ResetRfArcRuntime();
        Logf("E,t=%.1f,arc leg fix=%s R=%.1f entry_tangent=%.0f true", g_clock,
             g_track.fixId.c_str(), g_track.arcRadiusNm,
             g_track.arcEntryCourseTrueDeg);
    }
    return true;
}

bool AdvanceTrack(const FplnBook& b, const AircraftState& st) {
    if (!g_track.valid || g_track.nextLegRow < 0 || g_track.nextWptRow < 0) {
        return false;
    }
    RouteTrack t;
    t.valid = true;
    t.bookGen = g_bookGen;
    t.legRow = g_track.nextLegRow;
    t.wptRow = g_track.nextWptRow;
    t.fixId = g_track.nextId;
    const BookRow& nl = b.rows[static_cast<size_t>(t.legRow)];
    t.legCourse = nl.course;
    t.arc = nl.arc;
    t.arcRadiusNm = nl.arcRadiusNm;
    t.arcEntryCourseTrueDeg =
        nl.course != 0 ? trueFromMagnetic(static_cast<double>(nl.course),
                                          st.magVarDeg)
                       : 0.0;
    // Chained arcs: the tangent at this arc's entry is the previous arc's exit
    // tangent (the FPLN does not print a TRK on an ARC row).
    if (t.arc && g_track.arc && g_track.arcExitTangentTrueDeg > 0.0) {
        t.arcEntryCourseTrueDeg = g_track.arcExitTangentTrueDeg;
    }
    t.startLat = g_track.fixLat;
    t.startLon = g_track.fixLon;
    t.fixLat = g_track.nextLat;
    t.fixLon = g_track.nextLon;
    t.legLen = distanceNm(t.startLat, t.startLon, t.fixLat, t.fixLon);
    t.lastDistToFix = 1.0e9;
    PlaceTrackNext(b, st, t);
    // A330 snapshots always use activeLeg=0.  RF progress therefore cannot
    // distinguish two physical arcs by leg index; clear it at an RF boundary
    // instead of carrying the old arc's completed angle into the next.
    if (g_track.arc || t.arc) ResetRfArcRuntime();
    g_track = t;
    Logf("E,t=%.1f,track advance leg=%d fix=%s len=%.1f next=%s", g_clock,
         t.legRow, t.fixId.c_str(), t.legLen, t.nextId.c_str());
    if (t.arc) {
        Logf("E,t=%.1f,arc leg fix=%s R=%.1f entry_tangent=%.0f true", g_clock,
             t.fixId.c_str(), t.arcRadiusNm, t.arcEntryCourseTrueDeg);
    }
    return true;
}

// A scan taken just after the FMS sequences to the next fix starts the new
// FPLN page at the OLD active fix: e.g. AA146 (first row) / AVBO8Y BRG351 21 /
// AA145 / ...  The old fix is still present but no longer has an inbound leg,
// so ReanchorTrack finds no candidate for it.  The track was not lost: we
// already hold the next fix that the FMS selected.  If that fix exists as a
// proper waypoint in the fresh book and the live CDI distance/course agree
// with it, advance onto its leg using the new book's row numbers instead of
// invalidating the track and relying on InitTrack.
// Live 2026-12-19: at t=4333.7 the FMS sequenced AA146→AA145 mid-corner; the
// scan at t=4334.1 replaced rows16 with rows8 [AA146, leg, AA145, ...].
// Reanchor had no candidate for AA146 (it is row0 with no inbound leg), track
// was lost during the corner hold, and after the arc ended at t=4361 the route
// stayed invalid ("route hold (FMS course stuck) id=AA146") until the pilot
// pressed DIR AA145 at t=4391.6.  ACTIVE never changed to AA145 by itself.
bool AdvanceToFreshBookNext(const FplnBook& b, const AircraftState& st,
                            const CdiInput& cdi) {
    if (!g_track.valid || g_track.nextId.empty()) return false;
    int nl = -1;
    int nw = -1;
    int nextCourse = 0;
    if (!a333::FindInboundLegForWaypoint(b.rows, g_track.nextId, nl, nw,
                                         nextCourse) ||
        !cdi.valid) {
        return false;
    }
    const double dNext =
        distanceNm(st.lat, st.lon, g_track.nextLat, g_track.nextLon);
    const double distTol = std::max(3.0, 0.25 * cdi.distanceNm);
    if (std::abs(dNext - cdi.distanceNm) > distTol) return false;
    if (std::abs(TurnDelta(static_cast<double>(nextCourse),
                           cdi.courseMagDeg)) > 12.0) {
        return false;
    }
    g_track.nextLegRow = nl;
    g_track.nextWptRow = nw;
    return AdvanceTrack(b, st);
}

// Re-anchor an existing track on a freshly scanned book without confusing two
// occurrences of the same identifier.  A merged book can contain the previous
// circuit as well as the current one: taking the first CZH here moved the live
// 119-degree leg back to the old 179-degree CZH -> UU901 leg (2026-12-13 t=786).
void ReanchorTrack(const FplnBook& b, const AircraftState& st,
                   const CdiInput& cdi) {
    if (!g_track.valid || g_track.bookGen == g_bookGen) return;

    std::vector<RouteReanchorCandidate> candidates;
    for (int i = 0; i < static_cast<int>(b.rows.size()); ++i) {
        if (b.rows[i].leg || b.rows[i].ident != g_track.fixId) continue;
        int lr = -1;
        for (int j = i - 1; j >= 0; --j) {
            if (b.rows[j].leg) {
                lr = j;
                break;
            }
        }
        if (lr < 0) continue;

        // Use the same successor placement as the real track, including its
        // geometry-less-leg skipping, so nextId is a reliable occurrence key.
        RouteTrack probe = g_track;
        probe.legRow = lr;
        probe.wptRow = i;
        PlaceTrackNext(b, st, probe);

        RouteReanchorCandidate candidate;
        candidate.ident = b.rows[static_cast<size_t>(i)].ident;
        candidate.wptRow = i;
        candidate.legRow = lr;
        candidate.course = b.rows[static_cast<size_t>(lr)].course;
        candidate.nextId = probe.nextId;
        candidate.arc = b.rows[static_cast<size_t>(lr)].arc;
        candidate.arcRadiusNm = b.rows[static_cast<size_t>(lr)].arcRadiusNm;
        candidates.push_back(candidate);
    }

    RouteReanchorContext previous;
    previous.wptRow = g_track.wptRow;
    previous.fixId = g_track.fixId;
    previous.legCourse = g_track.legCourse;
    previous.nextId = g_track.nextId;
    previous.arc = g_track.arc;
    previous.arcRadiusNm = g_track.arcRadiusNm;
    const int w = SelectReanchorWaypoint(candidates, previous);
    if (w < 0) {
        // FMS sequenced during a corner and the refreshed page now starts at
        // the old fix (no inbound leg): continue onto the new active fix.
        if (AdvanceToFreshBookNext(b, st, cdi)) return;
        // Do not substitute an unrelated leg with a similar course.  The next
        // update rebuilds from the CDI through the established InitTrack gates.
        g_track.valid = false;
        return;
    }

    int lr = -1;
    for (const RouteReanchorCandidate& candidate : candidates) {
        if (candidate.wptRow == w) {
            lr = candidate.legRow;
            break;
        }
    }
    if (lr < 0) {
        g_track.valid = false;
        return;
    }

    const int oldLegRow = g_track.legRow;
    const int oldWptRow = g_track.wptRow;
    g_track.legRow = lr;
    g_track.wptRow = w;
    g_track.bookGen = g_bookGen;
    const BookRow& lrRow = b.rows[static_cast<size_t>(lr)];
    g_track.arc = lrRow.arc;
    g_track.arcRadiusNm = lrRow.arcRadiusNm;
    if (lrRow.arc && lrRow.course != 0 && g_track.arcEntryCourseTrueDeg <= 0.0) {
        g_track.arcEntryCourseTrueDeg =
            trueFromMagnetic(static_cast<double>(lrRow.course), st.magVarDeg);
    }
    PlaceTrackNext(b, st, g_track);
    if (oldLegRow != lr || oldWptRow != w) {
        Logf("E,t=%.1f,track reanchor fix=%s leg=%d->%d wpt=%d->%d next=%s",
             g_clock, g_track.fixId.c_str(), oldLegRow, lr, oldWptRow, w,
             g_track.nextId.c_str());
    }
}

void UpdateTrack(const FplnBook& b, const AircraftState& st, const CdiInput& cdi) {
    ReanchorTrack(b, st, cdi);
    if (!g_track.valid) return;
    RefreshTrackNextFromNav();
    const double distToFix =
        distanceNm(st.lat, st.lon, g_track.fixLat, g_track.fixLon);
    const double along = alongTrackNm(st.lat, st.lon, g_track.startLat,
                                      g_track.startLon, g_track.fixLat,
                                      g_track.fixLon);
    const double remain = g_track.legLen - along;
    // 偏移生效期间按平移后的角点判过点：原航点比偏移角点沿航迹靠前
    // d·tan(转弯角/2)，按原航点判会在弯还没飞完（或小角度弯还没转）时就推进，剩下的
    // 由直线段截获律硬修。上一帧已平移的航路里有这一段的几何，直接用它；RF 弧航段
    // 不用（它仍等 FMS 切点，行为不变）。
    double geomLen = g_track.legLen;
    double geomAlong = along;
    double geomRemain = remain;
    bool offsetGeom = false;
    if (g_offsetSpec.active && g_haveLastRoute &&
        g_lastActiveIdent == g_track.fixId) {
        for (int i = 1; i < g_lastRoute.wptCount; ++i) {
            const auto& f = g_lastRoute.wpts[static_cast<size_t>(i)];
            if (f.id != g_track.fixId || !f.posValid) continue;
            const auto& s = g_lastRoute.wpts[static_cast<size_t>(i - 1)];
            if (!s.posValid) break;
            geomLen = distanceNm(s.lat, s.lon, f.lat, f.lon);
            geomAlong = alongTrackNm(st.lat, st.lon, s.lat, s.lon, f.lat, f.lon);
            geomRemain = geomLen - geomAlong;
            offsetGeom = true;
            break;
        }
    }
    // Never drop a live corner: the guidance's arc is still being flown.
    const bool arcBusyRaw =
        g_stat.haveResult && (g_stat.lnav.flybyArcActive ||
                              (g_stat.lnav.turnProgress > 0.02 &&
                               g_stat.lnav.turnProgress < 0.98));
    // Once an RF arc's radial has completed, the engine stops reporting RF and
    // plans a SYNTHETIC fly-by at the leg's chord end.  That zone is not this
    // arc still being flown, and counting it as busy froze the leg on the fake
    // corner (live 2026-12-13 R=14.1: 6 s pinned at 22 deg of bank, then 25 deg
    // the opposite way).  g_turnMemRfArc proves this leg really was flown as an
    // RF arc, so the drop-out is the engine's, not a genuine corner.
    const bool syntheticArcBusy = arcBusyRaw && g_track.arc && g_turnMemRfArc &&
                                  g_stat.lnav.source != "RF ARC";
    const bool arcBusy = arcBusyRaw && !syntheticArcBusy;
    // The along-track projection stops short of the fix on a large fly-by
    // corner (the aircraft never reaches it), so the arc simply ending is the
    // reliable "corner flown" signal there - but only for THIS leg's corner:
    // a stale "arc ended" must not advance a leg that is still miles ahead
    // (live 2026-12-12: a mid-turn re-init followed by arc-ended skipped
    // PD302->PD307 and put the route 3.5 NM off, forcing GPS CDI).
    const bool arcFinished = g_arcWasBusy && !arcBusy && remain < 1.5 &&
                             g_track.legLen > 0.5 &&
                             along > 0.5 * g_track.legLen;
    const bool arcFinishedGeom = g_arcWasBusy && !arcBusy && geomRemain < 1.5 &&
                                 geomLen > 0.5 && geomAlong > 0.5 * geomLen;
    g_arcWasBusy = arcBusy;
    const bool closest =
        distToFix < 0.6 && distToFix > g_track.lastDistToFix + 0.01;
    // A leg can only be passed when the aircraft is actually near its fix.  A
    // partial or scrambled page stack makes several legs look "behind" the
    // aircraft at once, and the advance then ran through eight legs in 0.8 s
    // (live 2026-12-13: LS610 -> LS420 -> LS422 -> LS428 -> LS608 -> LS610 ...,
    // which left the active fix 3 legs ahead of the FMS and dropped LNAV to
    // GPS CDI).  The arc test additionally needs most of the leg to be flown:
    // a 2 NM RF leg has remain < 1.5 almost from the entry fix.
    const bool nearFix = distToFix <= g_track.legLen + 2.0;
    const bool passed = nearFix && ((remain < 0.12) || closest || arcFinished);
    // 直线/普通 fly-by 航段在偏移期间用平移后的几何。最近点判据只对原航点有意义，
    // 偏移时不用：沿航迹投影和弧结束已经覆盖。
    const bool passedGeom =
        nearFix && (geomRemain < 0.12 || (!offsetGeom && closest) ||
                    arcFinishedGeom);
    g_track.lastDistToFix = distToFix;
    // An RF arc terminates AT its fix, so the FMS sequences there; the plugin
    // must not run ahead of it.  Completion and the one-frame CDI jump need not
    // coincide: LS614 completed at t=555.3, FMS selected LS819 at t=569.0, but
    // the old code waited until t=583.3 because pass/arcBusy had changed.  Latch
    // completion until the FMS sequence, without weakening the near-fix guard.
    static double lastCdiDist = -1.0, lastCdiCourse = -1.0;
    const bool fmsSequenced =
        (lastCdiDist > 0.05 && cdi.distanceNm > lastCdiDist + 1.0) ||
        (lastCdiCourse > 0.0 &&
         std::abs(TurnDelta(lastCdiCourse, cdi.courseMagDeg)) > 15.0);
    lastCdiDist = cdi.distanceNm;
    lastCdiCourse = cdi.courseMagDeg;
    if (g_track.arc) {
        RfAdvanceInput input;
        input.nearFix = nearFix;
        input.passed = passed;
        input.arcBusy = arcBusyRaw;
        input.syntheticArcBusy = syntheticArcBusy;
        input.fmsSequenced = fmsSequenced;
        input.ready = g_track.rfAdvanceReady;
        input.remainNm = remain;
        const RfAdvanceDecision decision = DecideRfAdvance(input);
        g_track.rfAdvanceReady = decision.ready;
        if (decision.held) {
            static int heldLeg = -1;
            if (heldLeg != g_track.legRow) {
                heldLeg = g_track.legRow;
                Logf("E,t=%.1f,arc advance held fix=%s d=%.2f (FMS not sequenced)",
                     g_clock, g_track.fixId.c_str(), distToFix);
            }
        }
        if (decision.sequenceRelease) {
            Logf("E,t=%.1f,RF sequence advance fix=%s d=%.2f latched=%d",
                 g_clock, g_track.fixId.c_str(), distToFix, input.ready ? 1 : 0);
        }
        if (decision.advance) {
            AdvanceTrack(b, st);
            g_arcWasBusy = false;
        }
    } else if (passedGeom && !arcBusy) {
        // Straight / ordinary fly-by legs keep their established pass tests
        // (offset active: against the shifted corner, see above).
        AdvanceTrack(b, st);
        g_arcWasBusy = false;
    }
}

//*************************************************************************************--
//* MCDU DIR (direct-to)
//*
//* After a DIR the FPLN page starts with the pseudo-waypoint "T-P" (the point
//* where DIR was pressed), then the direct leg and the real target:
//*   T-P      ----  307/ FL117
//*          BRG339°   53
//*   PIKAS    0728  .80/ FL327
//* The page's course is only a snapshot: the FMS flies the live bearing to the
//* target, so the leg is rebuilt from the aircraft's position (locked at DIR
//* entry) instead of being matched by course like a normal leg.
//*************************************************************************************--

bool IsDirMarker(const std::string& id) {
    return id.size() >= 3 && id[0] == 'T' && (id[1] == '-' || id[1] == '/') &&
           id[2] == 'P';
}

bool BookDirTarget(const FplnBook& b, std::string& target, int& targetRow,
                   int& legRow) {
    // Search for the T-P pseudo-waypoint anywhere in the book: the scan starts
    // from whatever page is displayed, so the DIR page is not always first.
    for (int w = 0; w < static_cast<int>(b.rows.size()); ++w) {
        if (b.rows[w].leg) continue;
        if (!IsDirMarker(b.rows[static_cast<size_t>(w)].ident)) continue;
        const int lr = NextLegRow(b, w);
        if (lr < 0) continue;
        const int tw = NextWptRow(b, lr);
        if (tw < 0) continue;
        target = b.rows[static_cast<size_t>(tw)].ident;
        if (target.empty()) continue;
        targetRow = tw;
        legRow = lr;
        return true;
    }
    return false;
}

struct DirMode {
    bool active = false;
    int bookGen = -1;
    std::string targetId;
    double startLat = 0.0, startLon = 0.0;   // locked at DIR entry
    double fixLat = 0.0, fixLon = 0.0;
    bool haveNext = false;
    double nextLat = 0.0, nextLon = 0.0;
    std::string nextId;
    // Pass detection.  The DIR branch rebuilds [start, fix, next] with
    // activeLeg = 0 every frame, and the guidance never advances a route leg by
    // itself, so the direct leg has to be ended here once the aircraft is
    // through the target (live 2026-12-12: 240 s on the finished leg, desired
    // course clamped 60 deg off track, 25 deg bank the wrong way 6 NM past
    // PD307, then ROUTE HOLD -> GPS CDI).
    double lastCdiCourse = 0.0;
    double lastCdiDist = 0.0;
    // True when the direct target came from the nav database.  navFixLat/Lon
    // remain the ground truth even after a consistent CDI relock replaces
    // fixLat/fixLon with a reconstructed point on the live FMS line.
    bool navFixValid = false;
    double navFixLat = 0.0, navFixLon = 0.0;
    double lockedCourseMagDeg = 0.0;
};
DirMode D;
// A completed direct target remains suppressed while its stale T-P marker is
// still present in the scanned book.  This is a marker-lifetime latch, not a
// one-frame guard: otherwise the next frame re-enters DIR on the finished fix.
std::string g_dirCompletedTarget;
bool g_dirSuppressLogged = false;
// Book leg row whose RF geometry was rejected last, so the log line appears once
// per leg instead of every frame.
int g_rfRejectLeg = -1;
int g_rfAcceptLeg = -1;

// Handover of the lateral axis to the model's native LNAV at a HOLD fix.
struct HoldHandover {
    bool active = false;
    double t = 0.0;
    std::string fixId;
    int postCourse = 0;   // page course of the leg after the hold
    // The hold was inserted at the target of a DIR whose T-P marker was
    // already on the FPLN (live 2026-12-19).  That same marker must not be
    // mistaken for a new "DIR out of the hold" command on the next frame.
    bool fromDir = false;
    std::string dirTarget;
};
HoldHandover HH;

// Prefer the procedure's own RF record.  Its exact radius, turn and centre remove
// both the rounded-MCDU-radius error and the mirror ambiguity of track guesses.
bool FillCifpRfArcLeg(RouteLeg& leg, const std::string& entryId,
                      const std::string& exitId, double entryLat, double entryLon,
                      double exitLat, double exitLon) {
    CifpRfArc arc;
    if (!g_cifp.index.find(entryId, exitId, arc)) return false;
    std::vector<NavFix> center;
    g_nav.resolve(std::vector<std::string>{arc.centerIdent}, exitLat, exitLon, center);
    if (center.empty() || !center[0].valid) return false;
    CifpRfGeometry geometry;
    if (!ComputeCifpRfGeometry(arc, entryLat, entryLon, exitLat, exitLon,
                               center[0].lat, center[0].lon, geometry)) {
        return false;
    }
    leg.rfArc = true;
    leg.rfRadiusNm = arc.radiusNm;
    leg.rfCenterLat = center[0].lat;
    leg.rfCenterLon = center[0].lon;
    leg.rfTurn = arc.turn;
    leg.rfRadialStartDeg = geometry.radialStartDeg;
    leg.rfRadialEndDeg = geometry.radialEndDeg;
    leg.rfTotalSweptDeg = geometry.totalSweptDeg;
    leg.rfEntryWpt = leg.firstWpt;
    leg.rfEntryId = arc.entryIdent;
    leg.rfEntryLat = entryLat;
    leg.rfEntryLon = entryLon;
    leg.rfEntryValid = true;

    const std::string key = arc.airport + "|" + arc.entryIdent + "|" + arc.exitIdent;
    if (g_cifp.loggedPairs.insert(key).second) {
        Logf("E,t=%.1f,RF CIFP entry=%s exit=%s R=%.3f turn=%d center=%s swept=%.1f",
             g_clock, arc.entryIdent.c_str(), arc.exitIdent.c_str(), arc.radiusNm,
             arc.turn, arc.centerIdent.c_str(), leg.rfTotalSweptDeg);
    }
    return true;
}

// Resolve the RF arc geometry of a leg from the FPLN radius and its two fixes.
// The centre is the intersection of the two radius-circles around entry and
// exit (circle-circle intersection), so it is EXACTLY `radius` from both fixes
// for any chord <= 2R.  The old construction placed the centre on the normal of
// a guessed entry tangent and rejected the arc when that tangent was off by a
// few degrees (live 2026-12-13 t=197.5: LS606 R=3 chord=4.00 rejected even with
// the correct chained tangent 268, degrading to a fly-by and desynchronising
// the FMS sequencing).  Of the two mirror centres the turn direction is picked
// by whichever derived entry tangent is closest to the caller's hint.
// Verified on ZULS DEP28R: R=5 left for LS803->LS602, R=3 right for
// LS602->LS606.
bool FillRfArcLeg(RouteLeg& leg, double entryLat, double entryLon,
                  double exitLat, double exitLon, double radiusNm,
                  double entryCourseTrueDeg, double acLat, double acLon) {
    if (radiusNm < 0.3) return false;
    const double chord = distanceNm(entryLat, entryLon, exitLat, exitLon);
    if (chord < 0.05 || chord > 2.02 * radiusNm) return false;
    const double chordBrg = bearingTrue(entryLat, entryLon, exitLat, exitLon);
    const double half = 0.5 * chord;
    const double h = std::sqrt(std::max(0.0, radiusNm * radiusNm - half * half));
    const double midLat = 0.5 * (entryLat + exitLat);
    const double midLon = 0.5 * (entryLon + exitLon);
    // The two mirror centres both sit exactly `radius` from entry and exit, so
    // geometry alone cannot pick the turn side.  The minor arc bulges to one side
    // of the chord and the centre sits on the OTHER side, so the aircraft's side
    // of the chord picks the centre while it is on the arc.  (The entry-tangent
    // hint cannot be used mid-arc: there the track equals the chord bearing, the
    // two candidate tangents are equidistant and the tie-break always chose
    // "right", flipping every left-turn arc -- live 2026-12-13, R=5 left arc.)
    // Near the entry the aircraft is on the chord and the hint decides.
    const double acBrg = bearingTrue(entryLat, entryLon, acLat, acLon);
    const double acDist = distanceNm(entryLat, entryLon, acLat, acLon);
    const double acSide =
        std::sin(TurnDelta(chordBrg, acBrg) * 0.017453292519943295) * acDist;
    const bool useSide = std::abs(acSide) > 0.2;
    const int preferredS = acSide > 0.0 ? -1 : 1;
    double cX[2], cY[2], cRS[2], cRE[2], cSw[2], cHint[2];
    int cT[2], cS[2];
    int n = 0;
    for (int s = -1; s <= 1; s += 2) {
        double px = 0.0;
        double py = 0.0;
        destinationPoint(midLat, midLon, normalize360(chordBrg + s * 90.0), h,
                         px, py);
        const double rs = bearingTrue(px, py, entryLat, entryLon);
        const double re = bearingTrue(px, py, exitLat, exitLon);
        const double cw = normalize360(re - rs);
        const int t = cw <= 180.0 ? 1 : -1;
        const double sw = t == 1 ? cw : 360.0 - cw;
        if (sw < 5.0 || sw > 355.0) continue;
        // Same convention as the guidance: centre = entry + (tangent + turn*90).
        const double tangent = normalize360(rs + 180.0 - t * 90.0);
        cHint[n] = entryCourseTrueDeg > 0.0
                       ? std::abs(TurnDelta(entryCourseTrueDeg, tangent))
                       : (t == 1 ? 0.0 : 1.0);
        cX[n] = px; cY[n] = py; cRS[n] = rs; cRE[n] = re; cSw[n] = sw; cT[n] = t;
        cS[n] = s;
        ++n;
    }
    if (n == 0) return false;
    double bestScore = 1.0e9;
    int best = -1;
    // A real entry-tangent hint (inbound TRK / chained exit tangent) decides
    // the mirror; the aircraft-side test is only the fallback when no hint
    // exists, because mid-arc on a shallow arc the side offset is < 0.2 NM and
    // the old tie-break flipped left arcs to the right mirror.
    const bool useHint = entryCourseTrueDeg > 0.0;
    for (int i = 0; i < n; ++i) {
        const double score =
            useHint ? cHint[i]
                    : (useSide ? (cS[i] == preferredS ? 0.0 : 1.0) : cHint[i]);
        if (score < bestScore) { bestScore = score; best = i; }
    }
    const double cx = cX[best];
    const double cy = cY[best];
    const int turn = cT[best];
    const double radialStart = cRS[best];
    const double radialEnd = cRE[best];
    const double swept = cSw[best];

    leg.rfArc = true;
    leg.rfRadiusNm = radiusNm;
    leg.rfCenterLat = cx;
    leg.rfCenterLon = cy;
    leg.rfTurn = turn;
    leg.rfRadialStartDeg = radialStart;
    leg.rfRadialEndDeg = radialEnd;
    leg.rfTotalSweptDeg = swept;
    leg.rfEntryWpt = leg.firstWpt;
    leg.rfEntryLat = entryLat;
    leg.rfEntryLon = entryLon;
    leg.rfEntryValid = true;
    return true;
}

// A DIR replaces the route: every turn the engine and the bank law still hold
// belongs to the route the pilot just abandoned (a latched fly-by corner, a
// turn hold, the 1 s arc drop-out bridge).  Dropping them makes the engine
// steer [present position -> direct target] from the first frame instead of
// finishing the old corner first.
void ResetDirTurnState() {
    ResetRfArcRuntime();
    g_turnMemBankDeg = 0.0;
    g_turnMemT = -1000.0;
    g_turnMemRollOut = false;
}

RouteSnapshot BuildRouteFromBook(const FplnBook& book, const AircraftState& st,
                                 const CdiInput& cdi, std::string& activeIdent,
                                 bool& hasNext, int& nextCourse) {
    RouteSnapshot r;
    if (!book.valid || !cdi.valid || !(cdi.distanceNm > 0.05)) return r;

    // ---- DIR mode -----------------------------------------------------------
    {
        std::string target;
        int targetRow = -1;
        int dirLegRow = -1;
        bool isDir = BookDirTarget(book, target, targetRow, dirLegRow);
        if (!g_dirCompletedTarget.empty()) {
            if (!isDir || target != g_dirCompletedTarget) {
                // A new direct target is explicit pilot intent; a missing T-P
                // means the old marker has finally left the FMS route.
                g_dirCompletedTarget.clear();
                g_dirSuppressLogged = false;
            } else {
                isDir = false;
                if (!g_dirSuppressLogged) {
                    g_dirSuppressLogged = true;
                    Logf("E,t=%.1f,DIR re-entry suppressed target=%s", g_clock,
                         target.c_str());
                }
            }
        }
        // End the direct leg once the aircraft is through the target.  The
        // guidance cannot advance to the leg after it (this branch pins
        // activeLeg = 0), so continuing would steer the finished inbound leg.
        if (isDir && D.active) {
            const double dToFix = distanceNm(st.lat, st.lon, D.fixLat, D.fixLon);
            const bool sequenced =
                D.lastCdiDist > 0.05 && cdi.distanceNm > D.lastCdiDist + 1.0 &&
                dToFix < 3.0;
            const bool courseJumped =
                D.lastCdiCourse > 0.0 && dToFix < 3.0 &&
                std::abs(TurnDelta(D.lastCdiCourse, cdi.courseMagDeg)) > 15.0;
            // Along-track test, not "distance stopped shrinking": a DIR to a fix
            // behind the aircraft would otherwise trip on the turn-back.
            const double legLen =
                distanceNm(D.startLat, D.startLon, D.fixLat, D.fixLon);
            const double dStart = distanceNm(D.startLat, D.startLon, st.lat, st.lon);
            const double rel = normalize180(
                bearingTrue(D.startLat, D.startLon, st.lat, st.lon) -
                bearingTrue(D.startLat, D.startLon, D.fixLat, D.fixLon));
            const double along = dStart * std::cos(deg2rad(rel));
            const double offTrack = dStart * std::sin(deg2rad(rel));
            const bool through =
                legLen > 0.5 && along > legLen + 0.15 && std::abs(offTrack) < 2.0;
            if (through || sequenced || courseJumped) {
                Logf("E,t=%.1f,DIR exit (past %s d=%.2f seq=%d turn=%d)", g_clock,
                     D.targetId.c_str(), dToFix, sequenced ? 1 : 0,
                     courseJumped ? 1 : 0);
                g_dirCompletedTarget = D.targetId;
                g_dirSuppressLogged = false;
                D = DirMode{};
                g_track.valid = false;
                isDir = false;
            } else {
                D.lastCdiCourse = cdi.courseMagDeg;
                D.lastCdiDist = cdi.distanceNm;
            }
        }
        if (isDir) {
            // Re-lock only when the DIR target actually changes.  A periodic
            // CDU rescan bumps the book generation every few seconds; re-locking
            // on that would move the DIR origin to the aircraft's current
            // position each time and shift the course (logged "DIR entry" spam).
            if (!D.active || D.targetId != target) {
                D = DirMode{};
                D.active = true;
                D.bookGen = g_bookGen;
                D.targetId = target;
                D.startLat = st.lat;
                D.startLon = st.lon;
                bool ok = false;
                bool fromNavdb = false;
                bool navFixValid = false;
                double navFixLat = 0.0, navFixLon = 0.0;
                double navDist = 0.0;
                {
                    std::vector<std::string> one(1, target);
                    std::vector<NavFix> out;
                    g_nav.resolve(one, st.lat, st.lon, out);
                    if (!out.empty() && out[0].valid) {
                        const double d =
                            distanceNm(st.lat, st.lon, out[0].lat, out[0].lon);
                        navDist = d;
                        if (d > 0.2) {
                            // The database target is ground truth.  Do not throw it
                            // away because the CDI still reports the old leg:
                            // live 2026-12-19 HOLD->DIR (SUBKU, DIR OMUDI) kept
                            // cdi.distanceNm on the hold fix (16.2 NM, xtk -14.58)
                            // while OMUDI was 52.25 NM away.  The old mismatch
                            // test discarded the real fix, projected a target ~9 NM
                            // past SUBKU from that stale CDI, and the next frame's
                            // CDI flip relocked from the wrong line.  The resolver
                            // already picks only the nearest occurrence within
                            // 500 NM and rejects farther ones.
                            D.fixLat = out[0].lat;
                            D.fixLon = out[0].lon;
                            ok = true;
                            fromNavdb = true;
                            navFixValid = true;
                            navFixLat = out[0].lat;
                            navFixLon = out[0].lon;
                        }
                    }
                }
                if (!ok) {
                    const double courseTrue =
                        trueFromMagnetic(cdi.courseMagDeg, st.magVarDeg);
                    const double xtkRight = -cdi.xtkNm;
                    const double perp =
                        xtkRight >= 0.0 ? courseTrue - 90.0 : courseTrue + 90.0;
                    double onLat = st.lat;
                    double onLon = st.lon;
                    if (std::abs(xtkRight) > 1e-6) {
                        destinationPoint(st.lat, st.lon, perp,
                                         std::abs(xtkRight), onLat, onLon);
                    }
                    destinationPoint(onLat, onLon, courseTrue, cdi.distanceNm,
                                     D.fixLat, D.fixLon);
                }
                // A target change can arrive after the FMS CDI has already
                // switched to the new direct line (live 1.0.6 t=440.6: target
                // PD507→SS200, cdi course249.0, dist29.25≈navdb29.28, xtk6.64
                // left while the aircraft was still on the old line).  The
                // generic entry above starts at the aircraft → again the
                // diagonal instead of the ND-drawn FMS line.  If the CDI line
                // reconstructs the nav target and is capturable by the ±45°
                // direct intercept, adopt its foot→target geometry now.
                if (ok && cdi.valid) {
                    const double initialLen = distanceNm(
                        D.startLat, D.startLon, D.fixLat, D.fixLon);
                    const DirRelockGeometry entry =
                        DirRelockFromCdi(st.lat, st.lon, cdi.courseMagDeg,
                                         cdi.distanceNm, cdi.xtkNm,
                                         st.magVarDeg, initialLen);
                    if (DirRelockLineCapturable(entry, cdi.xtkNm) &&
                        DirRelockMatchesFix(entry, navFixLat, navFixLon)) {
                        D.startLat = entry.startLat;
                        D.startLon = entry.startLon;
                        D.fixLat = entry.fixLat;
                        D.fixLon = entry.fixLon;
                        Logf("E,t=%.1f,DIR entry FMS line target=%s course=%.1f len=%.1f xtk=%.2f",
                             g_clock, target.c_str(), cdi.courseMagDeg,
                             entry.legLenNm, cdi.xtkNm);
                    }
                }
                const int nlr = NextLegRow(book, targetRow);
                const int nw = nlr >= 0 ? NextWptRow(book, nlr) : -1;
                if (nw >= 0) {
                    bool nf = false;
                    if (PlaceFixFrom(book, nw, D.fixLat, D.fixLon,
                                     st.magVarDeg, D.nextLat, D.nextLon, nf)) {
                        D.haveNext = true;
                        D.nextId = book.rows[static_cast<size_t>(nw)].ident;
                    }
                }
                g_track.valid = false;   // the DIR leg bypasses leg tracking
                D.lastCdiCourse = cdi.courseMagDeg;
                D.lastCdiDist = cdi.distanceNm;
                ResetDirTurnState();
                Logf("E,t=%.1f,DIR entry target=%s dist=%.1f next=%s", g_clock,
                     target.c_str(), cdi.distanceNm, D.nextId.c_str());
                if (fromNavdb) {
                    Logf("E,t=%.1f,DIR fix from navdb target=%s cdi=%.1f nav=%.2f",
                         g_clock, target.c_str(), cdi.distanceNm, navDist);
                }
                D.navFixValid = navFixValid;
                D.navFixLat = navFixLat;
                D.navFixLon = navFixLon;
                D.lockedCourseMagDeg = cdi.courseMagDeg;
            }
            // Right after the DIR key press the FMS still reports the OLD leg's
            // course for a frame or two, so the entry projection can lock the
            // route line well off the real direct course (live 2026-12-15 KDJ:
            // locked 60.6 vs FMS 82.1).  As soon as the FMS course really
            // differs, rebuild against the live CDI (see dir_geom.h): the leg
            // now starts at the foot on the FMS course line, exactly as the ND
            // draws it, not at the aircraft's position.  A smaller 0.5 deg
            // trigger also catches a line recalculated by a flight-plan edit:
            // inserting HOLD at SS200 while cleared direct to SS200 changed the
            // FMS course 251.8 -> 248.4 at t=442.9 and the 10 deg trigger kept
            // the old line, leaving the aircraft 1.5 NM beside the drawn route.
            // If the target is in the nav database, only trust that rebuild
            // when its reconstructed target agrees with the real fix: after
            // HOLD->DIR the CDI can describe a line through the fix that is
            // 24 deg off the direct course (live 2026-12-19 OMUDI).  Otherwise
            // keep the database target and start the direct leg from the
            // present position.  The FMS distance is unreliable for a few
            // seconds (it reported 472 NM), so the entry projection's length is
            // kept until it is plausible.
            if (cdi.valid &&
                a333::DirCourseChangedForRelock(D.lockedCourseMagDeg,
                                                cdi.courseMagDeg)) {
                const double oldLen =
                    distanceNm(D.startLat, D.startLon, D.fixLat, D.fixLon);
                const DirRelockGeometry relock =
                    DirRelockFromCdi(st.lat, st.lon, cdi.courseMagDeg,
                                     cdi.distanceNm, cdi.xtkNm, st.magVarDeg,
                                     oldLen);
                const bool useRelock =
                    !D.navFixValid ||
                    DirRelockMatchesFix(relock, D.navFixLat, D.navFixLon);
                if (useRelock) {
                    D.startLat = relock.startLat;
                    D.startLon = relock.startLon;
                    D.fixLat = relock.fixLat;
                    D.fixLon = relock.fixLon;
                    const int rlr = NextLegRow(book, targetRow);
                    const int rnw = rlr >= 0 ? NextWptRow(book, rlr) : -1;
                    if (rnw >= 0) {
                        bool nf = false;
                        if (PlaceFixFrom(book, rnw, D.fixLat, D.fixLon,
                                         st.magVarDeg, D.nextLat, D.nextLon, nf)) {
                            D.haveNext = true;
                        }
                    }
                    Logf("E,t=%.1f,DIR relock target=%s course=%.1f len=%.1f xtk=%.2f cdi=%d",
                         g_clock, D.targetId.c_str(), cdi.courseMagDeg,
                         relock.legLenNm, cdi.xtkNm,
                         relock.distPlausible ? 1 : 0);
                } else {
                    // The live CDI is not a usable description of the direct
                    // course (HOLD->DIR 2026-12-19: course 290.9 with xtk 21.16
                    // and the target 52.33 NM away; the reconstructed target
                    // missed OMUDI by 4.4 NM).  Keep the nav-database target
                    // and start a clean direct leg from the present position.
                    const double errNm =
                        distanceNm(relock.fixLat, relock.fixLon,
                                   D.navFixLat, D.navFixLon);
                    D.startLat = st.lat;
                    D.startLon = st.lon;
                    D.fixLat = D.navFixLat;
                    D.fixLon = D.navFixLon;
                    Logf("E,t=%.1f,DIR relock rejected target=%s course=%.1f len=%.1f xtk=%.2f err=%.2f nm navdb=1",
                         g_clock, D.targetId.c_str(), cdi.courseMagDeg,
                         relock.legLenNm, cdi.xtkNm, errNm);
                }
                D.lockedCourseMagDeg = cdi.courseMagDeg;
                ResetDirTurnState();
            }
            // Direct route from the locked geometry: aircraft -> target
            // (-> following fix, so the corner at the target still gets an arc).
            std::vector<RouteWaypoint> wpts;
            RouteWaypoint w0;
            w0.lat = D.startLat;
            w0.lon = D.startLon;
            w0.posValid = true;
            wpts.push_back(w0);
            RouteWaypoint w1;
            w1.lat = D.fixLat;
            w1.lon = D.fixLon;
            w1.posValid = true;
            w1.id = D.targetId;
            if (targetRow >= 0) {
                CopyVertical(w1, book.rows[static_cast<size_t>(targetRow)]);
            }
            wpts.push_back(w1);
            hasNext = false;
            nextCourse = 0;
            if (D.haveNext) {
                RouteWaypoint w2;
                w2.lat = D.nextLat;
                w2.lon = D.nextLon;
                w2.posValid = true;
                w2.id = D.nextId;
                const int nextLegRow = NextLegRow(book, targetRow);
                const int nextWptRow = nextLegRow >= 0 ? NextWptRow(book, nextLegRow) : -1;
                if (nextWptRow >= 0) {
                    CopyVertical(w2, book.rows[static_cast<size_t>(nextWptRow)]);
                }
                wpts.push_back(w2);
                hasNext = true;
                nextCourse = magneticFromTrue(
                    bearingTrue(D.fixLat, D.fixLon, D.nextLat, D.nextLon),
                    st.magVarDeg);
            }
            for (size_t i = 0; i + 1 < wpts.size(); ++i) {
                RouteLeg leg;
                leg.firstWpt = static_cast<int>(i);
                leg.lastWpt = static_cast<int>(i + 1);
                if (i == 0) {
                    leg.inboundCourseValid = true;
                    leg.inboundCourseTrueDeg =
                        bearingTrue(D.startLat, D.startLon, D.fixLat, D.fixLon);
                }
                r.legs.push_back(leg);
            }
            r.wpts = wpts;
            r.valid = true;
            r.sourceRoute = true;
            r.wptCount = static_cast<int>(r.wpts.size());
            r.legCount = static_cast<int>(r.legs.size());
            r.activeWpt = 1;
            r.activeLeg = 0;
            r.nextLeg = r.legCount > 1 ? 1 : -1;
            activeIdent = D.targetId;
            r.activeId = activeIdent;
            return r;
        }
        if (D.active) {
            Logf("E,t=%.1f,DIR exit", g_clock);
            D = DirMode{};
            g_track.valid = false;
        }
    }

    if (!g_track.valid) {
        if (!InitTrack(book, st, cdi)) return r;
    } else {
        UpdateTrack(book, st, cdi);
        if (!g_track.valid && !InitTrack(book, st, cdi)) return r;
    }

    activeIdent = g_track.fixId;
    const double courseTrue =
        bearingTrue(g_track.startLat, g_track.startLon, g_track.fixLat,
                    g_track.fixLon);

    std::vector<RouteWaypoint> wpts;
    std::vector<int> wptBookRows;
    const int startWptRow = PrevWptRow(book, g_track.legRow);
    RouteWaypoint w0;
    w0.lat = g_track.startLat;
    w0.lon = g_track.startLon;
    w0.posValid = true;
    if (startWptRow >= 0) {
        w0.id = book.rows[static_cast<size_t>(startWptRow)].ident;
        CopyVertical(w0, book.rows[static_cast<size_t>(startWptRow)]);
    }
    wpts.push_back(w0);
    wptBookRows.push_back(startWptRow);
    RouteWaypoint w1;
    w1.lat = g_track.fixLat;
    w1.lon = g_track.fixLon;
    w1.posValid = true;
    w1.id = g_track.fixId;
    CopyVertical(w1, book.rows[static_cast<size_t>(g_track.wptRow)]);
    wpts.push_back(w1);
    wptBookRows.push_back(g_track.wptRow);

    hasNext = false;
    nextCourse = 0;
    double curLat = g_track.fixLat;
    double curLon = g_track.fixLon;
    int row = g_track.wptRow + 1;
    if (g_track.nextLegRow >= 0 && g_track.nextWptRow >= 0) {
        RouteWaypoint w2;
        w2.lat = g_track.nextLat;
        w2.lon = g_track.nextLon;
        w2.posValid = true;
        w2.id = g_track.nextId;
        CopyVertical(w2, book.rows[static_cast<size_t>(g_track.nextWptRow)]);
        wpts.push_back(w2);
        wptBookRows.push_back(g_track.nextWptRow);
        curLat = g_track.nextLat;
        curLon = g_track.nextLon;
        row = g_track.nextWptRow + 1;
        hasNext = true;
        nextCourse = book.rows[static_cast<size_t>(g_track.nextLegRow)].course;
    }

    // Resolve the idents that follow the locked corner from the X-Plane fix
    // database, so the later legs are the real FMS geometry.
    std::vector<std::string> idents;
    std::vector<int> identRows;
    std::vector<NavFix> fixes;
    for (int i = row; i < static_cast<int>(book.rows.size()) && idents.size() < 9;
         ++i) {
        if (!book.rows[i].leg) {
            idents.push_back(book.rows[i].ident);
            identRows.push_back(i);
        }
    }
    g_nav.resolve(idents, st.lat, st.lon, fixes);
    while (row < static_cast<int>(book.rows.size()) && wpts.size() < 9) {
        if (!book.rows[row].leg) {
            ++row;
            continue;
        }
        const BookRow& leg = book.rows[static_cast<size_t>(row)];
        int nextWpt = -1;
        for (int j = row + 1; j < static_cast<int>(book.rows.size()); ++j) {
            if (!book.rows[j].leg) {
                nextWpt = j;
                break;
            }
        }
        if (nextWpt < 0) break;
        if (!hasNext) {
            hasNext = true;
            nextCourse = leg.course;
        }
        double nLat = 0.0;
        double nLon = 0.0;
        bool placed = false;
        const auto itf = std::find(identRows.begin(), identRows.end(), nextWpt);
        if (itf != identRows.end()) {
            const size_t fi = static_cast<size_t>(itf - identRows.begin());
            if (fi < fixes.size() && fixes[fi].valid) {
                const double d = distanceNm(curLat, curLon, fixes[fi].lat,
                                             fixes[fi].lon);
                // A resolved fix must sit roughly one leg length ahead; a
                // far-off same-ident fix is a navdata collision.
                const double expect = static_cast<double>(leg.dist);
                const bool plausible =
                    expect > 0.0 ? (d > 0.05 && d < expect * 3.0 + 5.0)
                                 : (d > 0.05 && d < 60.0);
                if (plausible) {
                    nLat = fixes[fi].lat;
                    nLon = fixes[fi].lon;
                    placed = true;
                }
            }
        }
        if (!placed) {
            if (leg.dist <= 0) {   // heading / placeholder leg: no geometry
                row = nextWpt + 1;
                continue;
            }
            destinationPoint(
                curLat, curLon,
                trueFromMagnetic(static_cast<double>(leg.course), st.magVarDeg),
                static_cast<double>(leg.dist), nLat, nLon);
        }
        RouteWaypoint w;
        w.lat = nLat;
        w.lon = nLon;
        w.posValid = true;
        w.id = book.rows[static_cast<size_t>(nextWpt)].ident;
        CopyVertical(w, book.rows[static_cast<size_t>(nextWpt)]);
        wpts.push_back(w);
        wptBookRows.push_back(nextWpt);
        curLat = nLat;
        curLon = nLon;
        row = nextWpt + 1;
    }

    for (size_t i = 0; i + 1 < wpts.size(); ++i) {
        RouteLeg leg;
        leg.firstWpt = static_cast<int>(i);
        leg.lastWpt = static_cast<int>(i + 1);
        if (i == 0) {
            leg.inboundCourseValid = true;
            leg.inboundCourseTrueDeg = courseTrue;
        }

        // Only rows the FMS actually labels ARC may borrow a CIFP RF record.
        // Pair matching alone is unsafe: the same exit can occur in another
        // procedure as an ordinary TF leg.
        bool arcRow = false;
        const int exitBookRow = wptBookRows[i + 1];
        if (exitBookRow >= 0) {
            for (int j = exitBookRow - 1; j >= 0; --j) {
                if (book.rows[static_cast<size_t>(j)].leg) {
                    arcRow = book.rows[static_cast<size_t>(j)].arc;
                    break;
                }
            }
        }
        bool rfOk = false;
        if (arcRow && !wpts[i].id.empty() && !wpts[i + 1].id.empty()) {
            rfOk = FillCifpRfArcLeg(leg, wpts[i].id, wpts[i + 1].id,
                                    wpts[i].lat, wpts[i].lon,
                                    wpts[i + 1].lat, wpts[i + 1].lon);
        }
        if (i == 0 && g_track.arc) {
            // No matching CIFP (or a navdata mismatch): retain the old circle
            // reconstruction solely for the active leg as a safe fallback.
            if (!rfOk) {
                rfOk = FillRfArcLeg(
                    leg, g_track.startLat, g_track.startLon, g_track.fixLat,
                    g_track.fixLon, g_track.arcRadiusNm,
                    g_track.arcEntryCourseTrueDeg, st.lat, st.lon);
                if (rfOk && g_rfAcceptLeg != g_track.legRow) {
                    Logf("E,t=%.1f,RF fallback entry=%s exit=%s", g_clock,
                         wpts[i].id.c_str(), wpts[i + 1].id.c_str());
                }
            }
            if (rfOk) {
                g_track.arcExitTangentTrueDeg = normalize360(
                    leg.rfRadialEndDeg + leg.rfTurn * 90.0);
                g_track.rfGeomValid = true;
                g_track.rfCenterLat = leg.rfCenterLat;
                g_track.rfCenterLon = leg.rfCenterLon;
                g_track.rfRadiusNm = leg.rfRadiusNm;
                g_track.rfTurn = leg.rfTurn;
                g_track.rfRadialEndDeg = leg.rfRadialEndDeg;
                if (g_rfAcceptLeg != g_track.legRow) {
                    g_rfAcceptLeg = g_track.legRow;
                    Logf("E,t=%.1f,RF arc ok fix=%s R=%.3f turn=%d swept=%.1f",
                         g_clock, g_track.fixId.c_str(), leg.rfRadiusNm,
                         leg.rfTurn, leg.rfTotalSweptDeg);
                }
            } else if (g_rfRejectLeg != g_track.legRow) {
                g_track.rfGeomValid = false;
                g_rfRejectLeg = g_track.legRow;
                Logf("E,t=%.1f,RF arc rejected fix=%s R=%.1f chord=%.2f",
                     g_clock, g_track.fixId.c_str(), g_track.arcRadiusNm,
                     distanceNm(g_track.startLat, g_track.startLon,
                                g_track.fixLat, g_track.fixLon));
            }
        }
        r.legs.push_back(leg);
    }
    r.wpts = wpts;
    r.valid = true;
    r.sourceRoute = true;
    r.wptCount = static_cast<int>(r.wpts.size());
    r.legCount = static_cast<int>(r.legs.size());
    r.activeWpt = 1;
    r.activeLeg = 0;
    r.nextLeg = r.legCount > 1 ? 1 : -1;
    // A fly-over fix (Δ) must be crossed before turning.  The guidance engine
    // only knows fly-by corners, so hide the following leg from it while the
    // active endpoint is overfly: it then flies straight to the fix instead of
    // starting the arc early.  Once track advances the next active leg has its
    // own nextLeg and turns normally.  Live 2026-12-19 ZSPD RWY34L departure:
    // DE34LΔ followed by HSH; the engine rolled to 25 deg bank 0.5 NM before
    // DER, overshot the 15 deg outbound to 35 deg and swung back to 3.5 deg.
    if (g_track.wptRow >= 0 &&
        g_track.wptRow < static_cast<int>(book.rows.size()) &&
        book.rows[static_cast<size_t>(g_track.wptRow)].overfly) {
        r.nextLeg = -1;
    }
    r.activeId = activeIdent;
    return r;
}

//*************************************************************************************--
//* LNAV BANK LAW
//* The planned arc owns the bank while guidance reports one (feed-forward plus
//* bounded track trim), otherwise the straight-leg course/xtk law applies.
//* Kept small on purpose -- the geometry lives in
//* guidance.cpp.
//*************************************************************************************--

// Largest opposite-direction trim the mid-arc tangent law may take off the
// planned arc bank.  The A330 rolls slowly (about 1.3 deg/s at 250 kt), so an
// entry over-rotation of ~9 deg would otherwise unload ~5 deg
// and the arc would bulge before the radial loop recovered it.  When the
// aircraft is INSIDE the planned circle (it cut the corner - large at high
// speed, where the 12 s roll-in lead pre-turns it several degrees before the
// tangent) a bigger unload is allowed so the turn can be widened instead of
// staying pinned and cutting further in.
constexpr double kArcReverseTrimMaxDeg = 3.0;
constexpr double kArcReverseTrimMaxDegInside = 5.0;
constexpr double kArcInsideErrNm = -0.10;

// Roll rate used for the straight-leg roll-out anticipation: the wings take
// about this long per degree to come back to level.  Live 0.6.38 at 269 kt:
// 25 deg of bank was gone 12 s after the command dropped to zero (~2 deg/s),
// slower than the 3 deg/s FD slew, which is what the overshoot came from.
constexpr double kRollOutRateDegPerSec = 2.0;
// Ordinary fly-by corners never plan a radius tighter than this.  At approach
// speed the scheduled 22 deg bank would give 0.71 NM at 140 kt and less at
// lower speed; the radius scale below widens those arcs to the 1 NM floor.
constexpr double kMinFlybyTurnRadiusNm = 1.0;
// Straight-leg track-error gain.  Pilot feedback on the 2.0 cross-track trial:
// response felt over-damped after a large intercept (track 12.7 deg off course
// produced only about 3.4 deg of bank, taking tens of seconds to turn onto the
// line).  Raise only the ordinary straight-leg bank-per-track-error gain from
// 1.4 to 1.8; RF, turn lead/feed-forward and rollout homing keep cfg's 1.4.
constexpr double kStraightHomingTrackGain = 1.8;

// RF bank law: the rotated target already carries the radial capture drive, so
// the trim clamp is wider than the fly-by 4 deg and the radial loop closes the
// path.  Defaults: radial gain/damping/max = 8/8/6 deg.
constexpr RfBankTuning kRfBankTuning{};
RfBankRuntime g_rfBank;
RfBankDebug g_rfDebug;

void ResetRfArcRuntime() {
    g_guidance.reset();
    g_rfBank.reset();
    g_rfDebug = RfBankDebug{};
    g_turnMemRfArc = false;
    g_turnMemRfId = RfArcIdentity{};
}

RfArcIdentity TrackRfIdentity() {
    RfArcIdentity id;
    id.fixId = g_track.fixId;
    id.radiusNm = g_track.arcRadiusNm;
    id.nextId = g_track.nextId;
    return id;
}

bool RfExitBridgeForResult(const LnavResult& l) {
    return RfExitBridgeActive(l.source, g_turnMemRfArc, g_track.valid && g_track.arc,
                              g_turnMemRfId, TrackRfIdentity());
}

// Does the leg after this arc continue the same turn as another RF arc?  An ARC
// row prints no TRK, so the direction comes from the next chord against this
// arc's exit tangent: a right-hand arc's chord sits clockwise of its entry
// tangent.
bool NextLegContinuesArc(const FplnBook& b) {
    if (!g_track.rfGeomValid || g_track.rfTurn == 0) return false;
    if (g_track.nextLegRow < 0 || g_track.nextWptRow < 0) return false;
    if (g_track.nextLegRow >= static_cast<int>(b.rows.size())) return false;
    if (!b.rows[static_cast<size_t>(g_track.nextLegRow)].arc) return false;
    const double chord = bearingTrue(g_track.fixLat, g_track.fixLon,
                                     g_track.nextLat, g_track.nextLon);
    const double delta = normalize180(chord - g_track.arcExitTangentTrueDeg);
    if (std::abs(delta) < 1.0) return false;
    const int nextTurn = delta > 0.0 ? 1 : -1;
    return nextTurn == g_track.rfTurn;
}

// Tangent of the tracked circle at the aircraft: the path the arc itself would
// still be steering to.
double RfArcTangentTrueDegAt(double acLat, double acLon) {
    const double radial =
        bearingTrue(g_track.rfCenterLat, g_track.rfCenterLon, acLat, acLon);
    return normalize360(radial + g_track.rfTurn * 90.0);
}

double BankTargetFromGuidanceCore(const LnavResult& l, const AircraftState& st,
                                  const CdiInput& cdi, double dt) {
    const double trackMag = magneticFromTrue(st.trackTrueDeg, st.magVarDeg);
    const double trackErr = normalize180(l.desiredCourseMagDeg - trackMag);
    // Straight leg.  Build a DESIRED TRACK from the cross-track first, then
    // point the bank at that track.  Adding course error and cross-track as
    // two independent corrections double-counts the intercept that is already
    // established: 0.1 NM right of course and tracking 1 deg left of it gave
    // kTrack*1.0 - kXtk*1.6 = +0.1 deg of bank, i.e. inside the AP roll
    // deadband, so the offset never closed (live 2026-12-12: 0.1 NM held for
    // minutes at 269 kt, user report "一直偏0.1").  The homing form has its
    // equilibrium on the line, not at an offset.
    // Use the FMS CDI cross-track, not the route's: the synthetic route line
    // can be offset by ~0.5 NM when the active fix has to be projected from the
    // CDI distance (live 2026-12-12 18:2x takeoff: route rx said 0.53 NM RIGHT
    // while the CDI/ND showed 0.53 NM LEFT, and the homing law rolled the
    // aircraft 13-17 deg the wrong way).  The CDI is also exactly what the
    // pilot sees on the ND.  cdi.xtkNm is + = aircraft left of course.
    // That only holds while the CDI still describes this leg: after the FMS
    // flips the course back (from-to FROM, to-id empty) its cross-track grows
    // without bound and the capped 30 deg intercept pins the aircraft 30 deg
    // off the route forever (live 2026-12-16 0.6.28: route xtk 0 -> 2.66 NM).
    // 偏移生效期间 FMS 并没有做偏移，它的 CDI 仍在原航线上：归航律一律用路书横差
    //（已平移的航路），否则飞机先被 CDI 拽出去 2 NM，再被路书横差猛修回来 → 严重
    // 过冲（实飞教训）。菜单 Force GPS CDI 在偏移期间同样不豁免——要回到 FMS 请先
    // 清掉偏移（窗口 Delete）。
    const bool offsetOn = g_offsetSpec.active && g_offsetEffective;
    const bool cdiOnLeg =
        !offsetOn &&
        (g_forceCdi ||
         CdiMatchesRouteLeg(cdi.valid, cdi.fromTo, cdi.courseMagDeg,
                            l.baseCourseMagDeg, kCdiLegCourseTolDeg));
    const double xtkRight = StraightLegXtkRightNm(
        g_routeHoldActive, cdiOnLeg, cdi.xtkNm, l.xtkNm);
    if (!l.turnBankValid) {
        g_rfBank.radialRateInit = false;
        g_rfBank.lastRadialErrNm = 0.0;
    }

    // RF radial completion can precede the A330 FMS leg advance.  During that
    // gap, never rebuild a synthetic fly-by which commands opposite full bank.
    if (RfExitBridgeForResult(l)) {
        const double exitCourse = magneticFromTrue(
            g_track.arcExitTangentTrueDeg, st.magVarDeg);
        // Chained arcs: when the next leg continues this turn as another RF
        // arc, freezing the exit tangent rolls the aircraft out of a turn that
        // has to keep going, so follow the circle's own tangent instead.
        const bool followArc = NextLegContinuesArc(g_book);
        const double liveTangent =
            followArc
                ? magneticFromTrue(RfArcTangentTrueDegAt(st.lat, st.lon),
                                   st.magVarDeg)
                : exitCourse;
        return RfExitBridgeBankDeg(
            RfExitBridgeRefCourseMagDeg(exitCourse, liveTangent, followArc),
            trackMag, g_cfg.lnavBankKTrack, kRfBankTuning.captureTrimMaxDeg,
            followArc);
    }

    if (l.turnBankValid) {
        // Remember the last planned-turn command.  guidance only reports a turn
        // while its arc zone is open, and the zone can flicker for a frame or
        // two (nearArc / remainAlong gates).  Without this memory a drop-out
        // falls through to the straight-leg law, which measures cross-track
        // against the leg the aircraft is turning AWAY from (several NM
        // mid-turn) and would command full bank the opposite way.
        auto remember = [&](double b) {
            g_turnMemBankDeg = b;
            g_turnMemT = g_clock;
            g_turnMemRollOut = l.turnRollOut;
            g_turnMemRfArc = l.source == "RF ARC";
            g_turnMemRfId = TrackRfIdentity();
            return b;
        };
        const bool fdArc = g_cfg.lnavTurnMode > 0.0 && l.flybyArcActive;
        if (fdArc) {
            if (l.turnRollOut) {
                // Pure feed-forward levels the wings on a schedule but ignores
                // the XTK left by a shallow turn.  Blend in the outbound CDI
                // homing law as the arc feed-forward fades.  During roll-out
                // l.distanceNm still refers to the corner, so use the straight
                // law's capped 5 NM lookahead rather than that unrelated range.
                // The roll-out steers towards the outbound course, so the
                // outbound desired course is the reference here: the leg's
                // base course is still the inbound one while the arc is open.
                // 偏移生效期间 FMS 的 CDI 仍在原航线上，出弯归航律同样只用路书横差
                //（见直线段处的说明）；此时 homingBank 为 0，退回纯前馈收坡度。
                const bool cdiOnOutbound =
                    !g_offsetSpec.active &&
                    (g_forceCdi ||
                     CdiMatchesRouteLeg(cdi.valid, cdi.fromTo, cdi.courseMagDeg,
                                        l.desiredCourseMagDeg,
                                        kCdiLegCourseTolDeg));
                const double homingBank = cdiOnOutbound
                    ? StraightHomingBankDeg(l.desiredCourseMagDeg, trackMag,
                                            -cdi.xtkNm, 10.0,
                                            g_cfg.lnavBankKTrack,
                                            g_cfg.lnavBankKXtk,
                                            g_cfg.lnavBankMaxDeg)
                    : 0.0;
                return remember(FlybyRolloutBankDeg(
                    l.turnFeedForwardWeight, l.turnBankDeg, l.turnArcTotalDeg,
                    homingBank, cdiOnOutbound, g_cfg.lnavBankMaxDeg));
            }
            if (l.turnLeadIn) {
                const double leadBank = FdTurnTightLeadBankDeg(
                    l.turnBankDeg, l.turnRadiusNm, l.turnArcTotalDeg,
                    g_cfg.lnavTurnFdTightRadiusNm, g_cfg.lnavTurnFdTightLeadBankDeg);
                double lead = FdTurnLeadBankDeg(
                    l.turnFeedForwardWeight, leadBank, st.bankDeg, trackErr,
                    g_cfg.lnavTurnFdKTrack, g_cfg.lnavBankMaxDeg,
                    kFdTurnLeadInterceptMaxDeg);
                // Roll-in timing.  guidance opens the lead window early enough
                // for its slow effective roll rate (12-18 s at high speed), and
                // the FD-led pre-roll then turns the aircraft several degrees
                // before the tangent - at 441 kt that was ~9 deg of a 27.6 deg
                // corner, so the aircraft cut inside and ended 0.5 NM left of
                // the outbound.  Burn the lead from the tangent backwards: hold
                // the wings until `rollSec` seconds before the tangent and let
                // the arc finish the roll-in.  Big corners keep the full lead
                // (they have a long tangent and need the bank established).
                const double deltaDeg = std::abs(l.turnArcTotalDeg);
                const double rollSec = (deltaDeg < 45.0) ? 5.0 : 12.0;
                const double gsNmPerSec =
                    std::max(st.gsKts * 2.7778e-4, 1.0e-3);
                const double toTangentNm =
                    std::max(0.0, l.turnRemainNm - l.turnTangentNm);
                const double tTangent = toTangentNm / gsNmPerSec;
                const double preRoll =
                    clampd((rollSec - tTangent) / rollSec, 0.0, 1.0);
                lead *= preRoll;
                if (g_cfg.lnavTurnFdMaxLeadDeg > 0.0) {
                    // The lead limit keeps the pre-roll within 8 deg of the
                    // wings.  Its reference scales with preRoll: before the
                    // pre-roll starts, clamping a zero command to "wings - 8"
                    // rolled a still-turning aircraft out at the wrong moment
                    // (live 0.6.38: 24 deg of bank at 13 deg past the intercept
                    // course, heading coasted to 23 deg past).  At preRoll = 1
                    // this is the unchanged limit.
                    const double ref = preRoll * st.bankDeg;
                    lead = clampd(lead, ref - g_cfg.lnavTurnFdMaxLeadDeg,
                                  ref + g_cfg.lnavTurnFdMaxLeadDeg);
                }
                double bank = lead;
                if (preRoll < 1.0) {
                    // Until the pre-roll starts, keep flying the inbound leg
                    // (straight-leg homing with roll-out anticipation) instead
                    // of holding the wings level: guidance opens the lead window
                    // early precisely when the entry is still intercepting the
                    // inbound line.  An established leg homing to zero, so its
                    // pre-roll is unchanged.
                    bank += (1.0 - preRoll) *
                            StraightHomingBankDeg(
                                l.baseCourseMagDeg, trackMag, xtkRight,
                                l.distanceNm, g_cfg.lnavBankKTrack,
                                g_cfg.lnavBankKXtk, g_cfg.lnavBankMaxDeg,
                                st.bankDeg, st.gsKts, kRollOutRateDegPerSec);
                }
                return remember(bank);
            }
            const double kTrackMid = FdTurnBankKTrackAt(
                g_cfg.lnavTurnFdKTrackEntry, g_cfg.lnavTurnFdKTrack,
                l.turnArcDeg, l.turnArcTotalDeg);
            double bank = FdTurnArcBankDeg(l.turnFeedForwardWeight, l.turnBankDeg,
                                           l.desiredCourseMagDeg, trackMag,
                                           kTrackMid, g_cfg.lnavBankMaxDeg);
            // Entry over-rotation.  The FD-led roll-in deliberately turns the
            // aircraft before the tangent, so the first part of the arc shows a
            // track error that points AGAINST the turn.  Letting the tangent
            // law unload the full `kTrack * error` there is the reverse
            // correction that makes the arc stop being round: the bank drops,
            // the turn rate falls below the planned arc's, the aircraft drifts
            // outside, the radial loop reloads the bank and the path bulges
            // (live 2026-12-12 PD302/PD307: command 22 -> 17.4 at the tangent,
            // rerr 0.3 -> 0.6 NM).  Cap the reverse correction at
            // kArcReverseTrimMaxDeg; same-sign corrections (bank needed) are
            // untouched.
            const double turnSign = l.turnBankDeg >= 0.0 ? 1.0 : -1.0;
            if (turnSign * bank < std::abs(l.turnBankDeg)) {
                const double revCap = (l.turnRadialErrNm < kArcInsideErrNm)
                                          ? kArcReverseTrimMaxDegInside
                                          : kArcReverseTrimMaxDeg;
                const double floorDeg = std::abs(l.turnBankDeg) - revCap;
                if (turnSign * bank < floorDeg) bank = turnSign * floorDeg;
            }
            if (g_cfg.lnavTurnFdMaxLeadDeg > 0.0) {
                bank = FdTurnLeadLimitDeg(bank, st.bankDeg, g_cfg.lnavTurnFdMaxLeadDeg);
            }
            return remember(bank);
        }
        if (l.source == "RF ARC") {
            return remember(RfBankTargetDeg(
                l, trackMag, g_cfg.lnavBankKTrack, g_cfg.lnavBankMaxDeg, dt,
                kRfBankTuning, g_rfBank, &g_rfDebug));
        }
        return remember(ArcFeedForwardFallbackDeg(
            l.turnBankDeg, trackErr, g_cfg.lnavBankKTrack,
            g_cfg.lnavBankMaxDeg, 4.0));
    }

    // Arc drop-out bridge: hold the last turn command briefly.  Only the
    // roll-out frames are allowed to fall through immediately, because there
    // the outbound leg is already the path and the straight-leg law is correct.
    if (!g_turnMemRollOut && (g_clock - g_turnMemT) < 1.0) {
        return clampd(g_turnMemBankDeg, -g_cfg.lnavBankMaxDeg, g_cfg.lnavBankMaxDeg);
    }

    // The engine's straight-leg cross-track safety net bends desiredCourseMagDeg
    // by the intercept before we get here; using it as the homing reference
    // would subtract that intercept a second time (see
    // StraightLegHomingReferenceMagDeg).
    // A DIR leg is a direct approach to a fix from wherever the turn started.
    // Its turn can leave a much larger cross-track than an ordinary leg, and
    // the default 30 deg intercept then needs more distance to get back than
    // remains: the aircraft flies the intercept course through the abeam point
    // and never closes on the fix (live 2026-12-19 HOLD at UNTAN -> DIR UNTAN:
    // cur=trk=247.1, err=0, cmd=0 for minutes with res.xtk=-4.07 NM at 4.13 NM
    // from the fix).  Use the engine's direct-intercept allowance for DIR only;
    // ordinary route legs keep the 30 deg cap.
    const double maxInterceptDeg =
        D.active ? g_cfg.lnavDirectInterceptDeg : 30.0;
    return StraightHomingBankDeg(StraightLegHomingReferenceMagDeg(l), trackMag,
                                 xtkRight, l.distanceNm,
                                 kStraightHomingTrackGain, g_cfg.lnavBankKXtk,
                                 g_cfg.lnavBankMaxDeg, st.bankDeg, st.gsKts,
                                 kRollOutRateDegPerSec, maxInterceptDeg);
}

// OFFSET on an ordinary fly-by corner: the inside keeps the planned radius
// (the bank is unchanged), the outside must widen to R + offset.  Widening the
// radius at the same speed means reducing the bank by tan(bank') =
// tan(bank) * R/(R+d), with R = v^2/(g*tan(bank)).
double OffsetOuterBankScale(double bankDeg, double gsKts, double dNm) {
    if (dNm <= 0.05 || std::fabs(bankDeg) < 1.0) return bankDeg;
    const double b = deg2rad(std::fabs(bankDeg));
    const double v = gsKts * 0.5144444444444;
    const double radiusNm =
        (v * v) / (9.80665 * std::tan(std::max(0.05, b))) / 1852.0;
    const double nb = std::atan(std::tan(b) * radiusNm / (radiusNm + dNm));
    return (bankDeg < 0.0 ? -1.0 : 1.0) * rad2deg(nb);
}

double BankTargetFromGuidance(const LnavResult& l, const AircraftState& st,
                              const CdiInput& cdi, double dt) {
    const double bank = BankTargetFromGuidanceCore(l, st, cdi, dt);
    if (!g_offsetSpec.active || g_offsetSpec.distNm <= 0.05) return bank;
    if (!l.turnBankValid || !l.flybyArcActive) return bank;
    if (l.source == "RF ARC") return bank;   // RF is moved geometrically
    const bool rightTurn = bank >= 0.0;
    const bool inside = (rightTurn && g_offsetSpec.side == 'R') ||
                        (!rightTurn && g_offsetSpec.side == 'L');
    if (inside) return bank;
    return OffsetOuterBankScale(bank, st.gsKts, g_offsetSpec.distNm);
}

void WriteFdRoll(double bankDeg) {
    if (R.ovrRoll) XPLMSetDatai(R.ovrRoll, 1);
    if (R.fdRollLeg) XPLMSetDataf(R.fdRollLeg, static_cast<float>(bankDeg));
}

// Remove the additive rudder-trim bias, restoring the base (pilot/model) trim.
// There is no override flag on this channel, so release is just writing the
// base back and clearing the runtime state.
void ClearRudder() {
    if (Y.owned && R.rudderTrim) {
        XPLMSetDataf(R.rudderTrim, static_cast<float>(Y.baseTrim));
    }
    Y = RudderRuntime{};
}

void ReleaseLnav() {
    if (L.owned) {
        if (R.ovrRoll) XPLMSetDatai(R.ovrRoll, 0);
        L.owned = false;
        Logf("LNAV release");
    }
    ClearRudder();
    L.seeded = false;
    L.filt = 0.0;
    L.out = 0.0;
    g_hold.valid = false;
    g_haveLastRoute = false;
    g_haveLastCdiCourse = false;
    g_haveLastCdiDist = false;
    g_turnMemBankDeg = 0.0;
    g_turnMemT = -1000.0;
    g_turnMemRollOut = false;
    g_turnMemRfArc = false;
    g_turnMemRfId = RfArcIdentity{};
}

// Magnetic course of a route leg, taken from the waypoint geometry (the same
// line guidance steers); NaN when the leg or its fixes are missing.
double RouteLegCourseMag(const RouteSnapshot& r, int legIdx, double magVarDeg) {
    if (!r.valid || legIdx < 0 || legIdx >= r.legCount) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const RouteLeg& leg = r.legs[static_cast<size_t>(legIdx)];
    const RouteWaypoint* a = r.waypoint(leg.firstWpt);
    const RouteWaypoint* b = r.waypoint(leg.lastWpt);
    if (!a || !b || !a->posValid || !b->posValid) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return magneticFromTrue(bearingTrue(a->lat, a->lon, b->lat, b->lon), magVarDeg);
}

// Rudder turn coordination, same law as the reference project: adverse-yaw /
// sideslip feedback plus an arc-tracking assist that puts rudder INTO the turn
// while the aircraft is outside the planned fly-by circle.  The authority is
// faded out as the radio altitude falls towards 600 ft and the channel is
// released there, so the model trim is restored before the LNAV hand-off.
void UpdateRudder(double dt, const LnavResult& ln, const AircraftState& st,
                  double raFt) {
    if (!R.rudderTrim || !XPLMCanWriteDataRef(R.rudderTrim)) return;
    if (!L.owned || !ln.active || st.onGround) {
        ClearRudder();
        return;
    }
    const double w = clampd((raFt - kRudderCutoffRaFt) /
                                (kRudderFullRaFt - kRudderCutoffRaFt),
                            0.0, 1.0);
    if (w <= 0.0) {
        ClearRudder();
        return;
    }

    const double trimLimit = 1.0;
    const double bank = st.bankDeg;
    const double beta = RdF(R.beta, 0.0);

    Y.rollRate = RudderCoordRollRate(bank, Y.lastBank, dt, Y.rollRate, 0.15,
                                     Y.rollRateInit);
    Y.rollRateInit = true;
    Y.lastBank = bank;

    const double readTrim = RdF(R.rudderTrim, 0.0);
    if (!Y.init) {
        Y.baseTrim = clampd(readTrim, -trimLimit, trimLimit);
        Y.lastOut = 0.0;
        Y.init = true;
    } else {
        const double newBase = RudderRecoverBase(readTrim, Y.lastOut, trimLimit);
        if (std::abs(newBase - Y.baseTrim) > 0.5) {
            // The model reset or overwrote the trim between frames; do not
            // accumulate a wrong bias.
            Logf("RUD released: trim base drift (%.3f -> %.3f)", Y.baseTrim,
                 newBase);
            ClearRudder();
            return;
        }
        Y.baseTrim = newBase;
    }

    const double raw = RudderCoordRaw(bank, beta, Y.rollRate, kRudderKBank,
                                      kRudderKBeta, kRudderKRoll);
    double assist = 0.0;
    if (ln.flybyArcActive && ln.turnBankValid) {
        assist = RudderArcAssistTrim(ln.turnBankDeg, ln.turnRadialErrNm,
                                     ln.turnFeedForwardWeight, kRudderArcK,
                                     kRudderArcMaxTrim);
    }
    const double target = (raw + assist) * w;
    const double out = RudderCoordSlewClamp(target, Y.lastOut, dt,
                                            kRudderMaxTrim, kRudderSlewPerSec);
    const double total = clampd(Y.baseTrim + out, -trimLimit, trimLimit);
    XPLMSetDataf(R.rudderTrim, static_cast<float>(total));

    // Another writer (model yaw damper / AP) fighting the trim: release rather
    // than overwrite it every frame.
    const double readback = RdF(R.rudderTrim, 0.0);
    if (std::abs(readback - total) > 0.05) {
        if (++Y.fightCount >= 5) {
            Logf("RUD released: trim writeback fight (%.3f vs %.3f)", readback,
                 total);
            ClearRudder();
            return;
        }
    } else {
        Y.fightCount = 0;
    }
    if (std::abs(beta) > 8.0) {
        Y.divTimer += dt;
        if (Y.divTimer > 2.0) {
            Logf("RUD released: beta diverging (%+.1f deg)", beta);
            ClearRudder();
            return;
        }
    } else {
        Y.divTimer = 0.0;
    }

    Y.lastOut = out;
    Y.out = out;
    Y.owned = true;
    Y.logT += dt;
    if (Y.logT >= 2.0) {
        Y.logT = 0.0;
        Logf("RUD,ra=%.0f,w=%.2f,bank=%.1f,beta=%.2f,roll=%.2f,raw=%.3f,assist=%.3f,out=%.3f,base=%.3f",
             raFt, w, bank, beta, Y.rollRate, raw, assist, out, Y.baseTrim);
    }
}

void UpdateLnav(double dt) {
    if (g_disabled) {
        // Master disable: never write FD roll / rudder; the native AP stays in
        // full control.  Scans keep running so the status window still shows
        // the route.
        ReleaseLnav();
        g_stat.haveResult = false;
        g_stat.engaged = false;
        g_stat.note = "plugin disabled (menu)";
        return;
    }
    const bool apOn = a333::AnyAutopilotEngaged(
        RdI(R.apOn), RdI(R.servos), RdI(R.ap2On), RdI(R.servos2));
    const bool navOn = RdI(R.gpss) >= 1 || RdI(R.hmode) == 13;
    if (!apOn || !navOn || RdI(R.onground, 1) == 1 || RdF(R.ra) < kMinRadioAltFt) {
        ReleaseLnav();
        g_stat.haveResult = false;
        g_stat.engaged = false;
        if (!apOn) g_stat.note = "AP/servos not engaged";
        else if (!navOn) g_stat.note = "NAV/GPSS not active";
        else if (RdI(R.onground, 1) == 1) g_stat.note = "on ground";
        else g_stat.note = "below 600 ft RA";
        return;
    }

    const AircraftState st = ReadAircraftState();
    if (!st.valid) {
        ReleaseLnav();
        g_stat.haveResult = false;
        g_stat.engaged = false;
        g_stat.note = "aircraft position invalid";
        return;
    }

    const CdiInput cdi = ReadCdi();
    if (!cdi.valid) {
        ReleaseLnav();
        g_stat.haveResult = false;
        g_stat.engaged = false;
        g_stat.cdi = cdi;
        g_stat.note = "GPS course unavailable";
        return;
    }

    // ---- HOLD handover ------------------------------------------------------
    // A HOLD row on the FPLN means a racetrack, which our route model cannot
    // fly.  Hand the lateral axis back to the model's native LNAV at the hold
    // fix, and take it back once the FMS is on the post-hold leg.
    // A DIR (T-P marker on the F-PLN page) is an explicit pilot command and the
    // model's native LNAV starts flying it at once.  It therefore overrides a
    // hold handover that was already running: the resume conditions below look
    // for the post-hold leg, so they never match a direct leg and the plugin
    // would only grab the guidance back seconds later, several miles off the
    // direct track (live 2026-12-12).
    //
    // The reverse order also matters (live 2026-12-19): first DIR to DALIM
    // (T-P still shown), then a HOLD inserted at DALIM.  The DIR branch returns
    // before leg tracking, so g_track is not valid and the old !dirPressed gate
    // blocked the handover forever (the page still showed T-P when the CDI
    // reached 1.67 NM).  The active fix is therefore the DIR target while DIR
    // is active, and a DIR marker that was already present when the hold was
    // armed ("fromDir") is not a new command to leave the hold.
    std::string dirTarget;
    int dirTargetRow = -1;
    int dirLegRow = -1;
    // A T-P marker that survived after its DIR already completed (DIR exit)
    // must not act as a fresh pilot command.  BuildRouteFromBook already uses
    // g_dirCompletedTarget to suppress DIR re-entry; use the same suppression
    // here or a HOLD handed over at the following fix is released again on the
    // next frame (live 2026-12-19 1.0.4: HOLD at SS200 after DIR PD507, 388
    // handover/release pairs in five seconds, native LNAV never stayed in).
    const bool dirMarkerVisible =
        g_book.valid && BookDirTarget(g_book, dirTarget, dirTargetRow, dirLegRow);
    const bool dirPressed =
        dirMarkerVisible &&
        !a333::HoldDirMarkerIsStale(true, dirTarget, g_dirCompletedTarget);
    bool releasedForDirThisFrame = false;
    if (HH.active) {
        const bool dirReleases =
            a333::HoldReleasedByDir(HH.fromDir, HH.dirTarget, dirPressed,
                                    dirTarget);
        if (dirReleases) {
            Logf("E,t=%.1f,HOLD release %s (DIR %s)", g_clock, HH.fixId.c_str(),
                 dirTarget.c_str());
            HH = HoldHandover{};
            releasedForDirThisFrame = true;
        } else {
            if (!dirPressed) HH.fromDir = false;
            ReleaseLnav();
            g_stat.haveResult = false;
            g_stat.engaged = false;
            g_stat.cdi = cdi;
            g_stat.note = "HOLD " + HH.fixId + ": native LNAV";
            const bool past =
                HH.postCourse != 0 &&
                std::abs(TurnDelta(cdi.courseMagDeg,
                                   static_cast<double>(HH.postCourse))) <= 10.0 &&
                // The hold's inbound course and the post-hold leg are nearly the
                // same here (330 vs 331), so the course alone cannot tell them
                // apart: on the hold's outbound leg the CDI distance already
                // grows past 3 NM (live 2026-12-12: false resume at d=3.0 -> the
                // plugin re-captured the 330 route mid-hold).  Require the
                // aircraft to be well past the fix AND tracking the post-hold
                // course.
                cdi.distanceNm > 8.0 &&
                std::abs(TurnDelta(
                    magneticFromTrue(st.trackTrueDeg, st.magVarDeg),
                    static_cast<double>(HH.postCourse))) <= 15.0;
            const bool timeout = g_clock - HH.t > 600.0;
            if (past || timeout) {
                Logf("E,t=%.1f,HOLD resume %s (%s)", g_clock, HH.fixId.c_str(),
                     past ? "post-hold leg" : "timeout");
                HH = HoldHandover{};
            }
            return;
        }
    }
    // Do not re-arm on the frame a hold handover was just released by a DIR:
    // g_track still holds the old hold fix until the DIR branch rebuilds the
    // route later in this same UpdateLnav call.  On the following frames the
    // active fix is D.targetId, so a DIR target that merely happens to be near
    // the old hold fix no longer re-arms it (the live 2026-12-12 issue).
    if (!releasedForDirThisFrame && !g_holds.empty() && cdi.distanceNm < 3.0) {
        const std::string activeId = a333::HoldHandoverActiveFix(
            D.active, D.targetId, g_track.valid, g_track.fixId);
        if (!activeId.empty()) {
            int activeWptRow = -1;
            if (D.active) {
                if (dirPressed && dirTarget == activeId) activeWptRow = dirTargetRow;
                else activeWptRow = FindWptRowByIdent(g_book, activeId);
            } else if (g_track.valid) {
                activeWptRow = g_track.wptRow;
            }
            for (const a333::FplnHold& h : g_holds) {
                if (h.fix.empty() || h.fix != activeId) continue;
                HH.active = true;
                HH.t = g_clock;
                HH.fixId = h.fix;
                HH.postCourse = 0;
                HH.fromDir =
                    a333::HoldArmedUnderDir(D.active, dirPressed, dirTarget, h.fix);
                HH.dirTarget = HH.fromDir ? dirTarget : std::string();
                if (activeWptRow >= 0) {
                    const int nl = NextLegRow(g_book, activeWptRow);
                    if (nl >= 0)
                        HH.postCourse = g_book.rows[static_cast<size_t>(nl)].course;
                }
                // exitfield=1 means the FPLN hold row already reads HOLD, i.e. the
                // FMS is leaving this hold (it is blank at the fix and EXIT while
                // holding), so this frame is late by one hold.
                Logf("E,t=%.1f,HOLD handover %s d=%.1f post=%d exitfield=%d", g_clock,
                     h.fix.c_str(), cdi.distanceNm, HH.postCourse, h.armed ? 1 : 0);
                ReleaseLnav();
                g_stat.haveResult = false;
                g_stat.engaged = false;
                g_stat.cdi = cdi;
                g_stat.note = "HOLD " + h.fix + ": native LNAV";
                return;
            }
        }
    }

    RouteSnapshot route;
    FplnPage page = g_page;
    const bool pageSelected =
        g_pageValid && SelectActiveByLegCourse(page, cdi.courseMagDeg, cdi.distanceNm);
    const bool pageUsable = pageSelected && PageUsable(page, cdi.courseMagDeg);

    std::string activeIdent;
    bool hasNext = false;
    int nextCourse = 0;
    if (g_book.valid) {
        route = BuildRouteFromBook(g_book, st, cdi, activeIdent, hasNext, nextCourse);
    }
    // GPS CDI fallback is DISABLED by user request (2026-12-16).  When the
    // route book cannot be rebuilt the plugin releases instead of chasing the
    // CDI; only an explicit DIR or the menu "Force GPS CDI" still builds a
    // CDI-based synthetic route.
    const bool cdiFallbackAllowed = D.active || g_forceCdi;
    if (!route.valid && pageUsable && cdiFallbackAllowed) {
        route = BuildSyntheticRoute(page, st, cdi);
        activeIdent = page.activeIdent;
        hasNext = page.hasNextCourse;
        nextCourse = page.nextCourse;
    }
    ApplyOffsetToRoute(route, g_offsetSpec, st.lat, st.lon,
                       g_stat.haveResult &&
                           (g_stat.lnav.flybyArcActive ||
                            (g_stat.lnav.turnProgress > 0.02 &&
                             g_stat.lnav.turnProgress < 0.98)));

    // --- corner hold across an FMS sequence (see CornerHold) ---------------
    // A DIR is an explicit pilot command that replaces the route, and the
    // remembered route is exactly the geometry the DIR just replaced: holding
    // it here threw the relocked direct leg away for 35 s and the aircraft flew
    // the old waypoint's corner (live 2026-12-18 LUPMI, 0.37 NM off the FMS
    // direct line afterwards).
    if (g_hold.valid && D.active) {
        Logf("E,t=%.1f,hold corner release id=%s (DIR %s)", g_clock,
             g_hold.activeIdent.c_str(), D.targetId.c_str());
        g_hold.valid = false;
    }
    const double trackMagNow = magneticFromTrue(st.trackTrueDeg, st.magVarDeg);
    if (g_hold.valid) {
        const double offOutbound =
            normalize180(g_hold.outboundMagDeg - trackMagNow);
        const double cdiOff =
            normalize180(cdi.courseMagDeg - g_hold.outboundMagDeg);
        const double age = g_clock - g_hold.armedT;
        const bool arcEnded = !g_stat.haveResult ||
                              !g_stat.lnav.flybyArcActive;
        const bool onOutbound = std::abs(offOutbound) <= 3.0;
        // The FMS sometimes jumps the CDI course BACK to the leg being left
        // (live 2026-12-12: 258.9 -> 151.5 at t=336 mid-turn).  That is not a
        // resequence: while the arc is being flown the course jump must not
        // release the corner, or the route is rebuilt mid-turn and falls back to
        // GPS CDI.
        const bool resequenced =
            std::abs(cdiOff) > 30.0 && !arcEnded &&
            !(g_stat.haveResult && g_stat.lnav.flybyArcActive);
        const bool timeout = age > 120.0;
        if (g_hold.waitDistanceJump) {
            // The old route stays correct until the FMS distance actually
            // jumps to the next leg; track/arc state is irrelevant here (the
            // old corner's outbound IS the new leg's course, so "on outbound"
            // would release 6 NM early).
            const bool newLegDist = cdi.distanceNm > g_hold.armCdiDist + 1.0;
            if (newLegDist || age > 20.0) {
                Logf("E,t=%.1f,hold distance release id=%s d=%.2f age=%.1f %s",
                     g_clock, g_hold.activeIdent.c_str(), cdi.distanceNm, age,
                     newLegDist ? "new-leg" : "timeout");
                g_hold.valid = false;
            }
        } else if (arcEnded || onOutbound || resequenced || timeout) {
            Logf("E,t=%.1f,hold corner release id=%s off=%.1f cdiOff=%.1f age=%.1f %s",
                 g_clock, g_hold.activeIdent.c_str(), offOutbound, cdiOff, age,
                 arcEnded ? "arc-ended"
                          : onOutbound ? "on-outbound"
                                       : timeout ? "timeout" : "resequenced");
            const std::string heldFix = g_hold.activeIdent;
            g_hold.valid = false;
            // Belt and braces for the FMS sequence during a corner: if a fresh
            // book did not already re-anchor us (e.g. it arrived one frame
            // later), advance from the old fix to the tracked next fix now that
            // the corner no longer owns the route.  The helper re-checks the
            // live CDI distance/course before touching the track.
            if (g_track.valid && g_track.fixId == heldFix) {
                AdvanceToFreshBookNext(g_book, st, cdi);
            }
        }
    }
    // NOTE: the FRESH route is deliberately not required to be valid here.
    // The frame the FMS sequences is exactly the frame the rebuilt route can
    // fail (the new active fix cannot be resolved and the CDI distance no
    // longer matches), and that is the frame that most needs the old corner
    // (live 2026-12-12 17:4x: fresh route invalid -> guidance fell to
    // "ROUTE HOLD" -> straight-leg law commanded -25 deg of bank in a 75 deg
    // right turn, the turn was abandoned 37 deg short and the aircraft flew
    // 1.3 NM wide).
    if (!g_hold.valid && !g_forceCdi && !D.active && g_stat.haveResult &&
        g_haveLastRoute && g_haveLastCdiCourse) {
        const LnavResult& prev = g_stat.lnav;
        const double cdiJump =
            std::abs(normalize180(cdi.courseMagDeg - g_lastCdiCourse));
        const double lastOutbound =
            RouteLegCourseMag(g_lastRoute, 1, st.magVarDeg);
        // The X-Plane FMS advances the CDI course at its turn-anticipation
        // point but keeps gps_dme_distance_nm on the OLD fix until that fix is
        // crossed.  Rebuilding the route from the new course with the old
        // distance synthesises the NEXT corner at the old fix's distance
        // (live 2026-12-12 POMOK: a 27.8 deg corner was planned 6 NM early,
        // the aircraft turned at EKIMU, rolled out 3 deg short and ended
        // 1.4 NM wide; the page showed a 6.3 deg corner at that fix).  While
        // the distance still lags, keep the previous route.
        const bool turnSequence =
            prev.active && prev.flybyArcActive &&
            prev.turnArcTotalDeg >= kCornerHoldMinArcDeg &&
            prev.turnProgress < 0.9 && cdiJump > 8.0 &&
            std::isfinite(lastOutbound) &&
            std::abs(normalize180(cdi.courseMagDeg - lastOutbound)) <= 15.0;
        const bool distanceLags =
            prev.active && cdiJump > 5.0 && cdi.distanceNm < 1.5 &&
            g_haveLastCdiDist && g_lastCdiDist < 2.5;
        if (turnSequence || distanceLags) {
            g_hold.valid = true;
            g_hold.route = g_lastRoute;
            g_hold.activeIdent = g_lastActiveIdent;
            g_hold.hasNext = g_lastHasNext;
            g_hold.nextCourse = g_lastNextCourse;
            g_hold.outboundMagDeg = lastOutbound;
            g_hold.armedT = g_clock;
            g_hold.waitDistanceJump = distanceLags && !turnSequence;
            g_hold.armCdiDist = cdi.distanceNm;
            Logf("E,t=%.1f,hold %s id=%s inbound=%.1f outbound=%.1f cdi=%.1f d=%.2f jmp=%.1f arc=%.1f rem=%.1f",
                 g_clock, g_hold.waitDistanceJump ? "distance" : "corner",
                 g_lastActiveIdent.c_str(),
                 RouteLegCourseMag(g_lastRoute, 0, st.magVarDeg), lastOutbound,
                 cdi.courseMagDeg, cdi.distanceNm, cdiJump,
                 prev.turnArcTotalDeg, prev.turnRemainingDeg);
        }
    }
    if (g_hold.valid) {
        route = g_hold.route;
        activeIdent = g_hold.activeIdent;
        hasNext = g_hold.hasNext;
        nextCourse = g_hold.nextCourse;
    }
    // Mid-turn safety net: if the rebuild failed while the guidance is still
    // flying the previous arc, keep steering the last valid route instead of
    // falling through to ROUTE HOLD / GPS CDI (the CDI course/distance are
    // unreliable during the FMS sequence, and a CDI fallback mid-turn commands
    // bank against the turn).  After the turn the FMS can flip the CDI course
    // back (live 2026-12-15 WY: 338 -> 249); releasing there hands the aircraft
    // to the native AP, which chases that stuck course at full bank, so hold
    // the known-good route for a bounded time instead.
    bool holdRoute = false;
    const char* holdWhy = "mid-turn";
    if (!route.valid && g_haveLastRoute && !D.active) {
        if (g_stat.haveResult && g_stat.lnav.flybyArcActive) {
            holdRoute = true;
        } else {
            double lastCourse = 0.0;
            if (const RouteLeg* leg = g_lastRoute.leg(g_lastRoute.activeLeg)) {
                if (leg->inboundCourseValid) {
                    lastCourse =
                        magneticFromTrue(leg->inboundCourseTrueDeg, st.magVarDeg);
                }
            }
            const bool stuck = lastCourse != 0.0 && cdi.courseMagDeg != 0.0 &&
                std::abs(TurnDelta(cdi.courseMagDeg, lastCourse)) > 45.0;
            if (stuck && g_clock - g_lastRouteT < 90.0) {
                holdRoute = true;
                holdWhy = "FMS course stuck";
            }
        }
    }
    if (holdRoute) {
        route = g_lastRoute;
        activeIdent = g_lastActiveIdent;
        hasNext = g_lastHasNext;
        nextCourse = g_lastNextCourse;
        if (g_clock - g_routeHoldLogT >= 1.0) {            g_routeHoldLogT = g_clock;
            Logf("E,t=%.1f,route hold (%s) id=%s", g_clock, holdWhy,
                 activeIdent.c_str());
        }
    }
    // Keep the last VALID route (not the current frame's possibly broken one):
    // the corner hold re-uses it on the frame the FMS sequence breaks the
    // rebuild, and a one-frame route hiccup must not erase the memory.
    g_routeHoldActive = holdRoute;
    if (route.valid) {
        g_lastRoute = route;
        g_haveLastRoute = true;
        g_lastActiveIdent = activeIdent;
        g_lastHasNext = hasNext;
        g_lastNextCourse = nextCourse;
        g_lastRouteT = g_clock;
    }
    g_lastCdiCourse = cdi.courseMagDeg;
    g_haveLastCdiCourse = true;
    g_lastCdiDist = cdi.distanceNm;
    g_haveLastCdiDist = true;

    g_activePage = FplnPage();
    if (route.valid && !activeIdent.empty()) {
        g_activePage.activeIdent = activeIdent;
        g_activePage.hasNextCourse = hasNext;
        g_activePage.nextCourse = nextCourse;
        // Name the next point for the status window: the leg tracking and DIR
        // branches both carry it, so the pilot can compare against the MCDU
        // instead of reading a bare course number.
        if (g_track.valid && !g_track.nextId.empty()) {
            g_activePage.nextIdent = g_track.nextId;
        } else if (D.active) {
            g_activePage.nextIdent = D.nextId;
        }
        g_activePage.title = g_pageValid ? g_page.title : std::string();
        g_activeValid = true;
    } else {
        g_activeValid = false;
    }

    // GPS CDI automatic fallback is DISABLED (user request 2026-12-16).  The
    // engine would otherwise still steer on the CDI whenever the route is
    // unusable (its "!useRoute" branch), which is exactly the release state
    // "CDI fallback xtk too large (route lost)" seen in flight.  Without a
    // route the aircraft goes back to the native LNAV instead.
    if (!route.valid && !cdiFallbackAllowed) {
        ReleaseLnav();
        g_stat.haveResult = false;
        g_stat.engaged = false;
        g_stat.cdi = cdi;
        g_stat.routeValid = false;
        g_stat.routeLegs = 0;
        g_stat.routeWpts = 0;
        g_stat.pageUsable = false;
        g_stat.note = "route lost: native LNAV (CDI fallback off)";
        L.idleLogT += dt;
        if (L.idleLogT >= 5.0) {
            L.idleLogT = 0.0;
            Logf("LNAV hold: no route, cdi fallback off (course=%.1f dist=%.2f xtk=%.2f)",
                 cdi.courseMagDeg, cdi.distanceNm, cdi.xtkNm);
        }
        return;
    }

    // Force GPS CDI 在偏移生效期间不豁免：偏移航路优先，引擎照常走航路。
    const bool offsetOn = g_offsetSpec.active && g_offsetEffective;
    g_cfg.lnavForceCdi = g_forceCdi && !offsetOn;
    // 偏移生效期间不把 FMS 的 CDI 交给引擎：CDI 仍在原航线上，引擎会拿它的航向/横差
    // 去"校准"被平移的航段（长航段直接用 CDI 横差），偏移会被抹掉。插件自己的排序、
    // 转角保持和状态显示仍然用真 CDI。飞机还没到起点航点时偏移不生效，CDI 照常交给
    // 引擎——否则飞机在起点之前就跟着插件的书本几何偏出去了。
    CdiInput engineCdi = cdi;
    if (offsetOn) engineCdi.valid = false;
    // Enforce the 1 NM minimum fly-by turn radius before the engine builds its
    // planned corner: scale the radius, not the bank directly, so tangent
    // geometry and the v^2/(g R) arc bank stay mutually consistent.
    g_cfg.lnavTurnLeadFactor = FlybyRadiusFactorForMinimumNm(
        kMinFlybyTurnRadiusNm, st.gsKts,
        flyByBankDeg(g_cfg, st.gsKts));
    LnavResult res = g_guidance.computeLnav(st, route, engineCdi, g_cfg);
    res.note = PublicGuidanceNote(res.note);
    // A 22-25 deg bank needs much more turn-out distance at arrival speed than
    // at cruise.  Feed the next frame's guidance a knee derived from the
    // current turn's bank and groundspeed so roll-out starts while there is
    // still enough heading left to unload the bank.  Without this, low-speed
    // STAR corners hit the geometric arc end with full bank and overshot the
    // outbound course by 8 deg (AA142 at 235 kt) and up to 28 deg (AA141 at
    // 140 kt).  The helper returns the 8 deg baseline for shallow turns.
    g_cfg.lnavTurnFdRollOutErrDeg = AdaptiveBigTurnRolloutKneeDeg(
        8.0, res.turnBankDeg, res.turnArcTotalDeg, st.gsKts,
        kRollOutRateDegPerSec);
    if (!res.active) {
        ReleaseLnav();
        g_stat.haveResult = false;
        g_stat.engaged = false;
        g_stat.lnav = res;
        g_stat.cdi = cdi;
        g_stat.routeValid = route.valid;
        g_stat.routeLegs = route.legCount;
        g_stat.routeWpts = route.wptCount;
        g_stat.pageUsable = route.valid;
        g_stat.note = res.note;
        L.idleLogT += dt;
        if (L.idleLogT >= 5.0) {
            L.idleLogT = 0.0;
            Logf("LNAV idle: %s", res.note.c_str());
        }
        return;
    }
    L.idleLogT = 0.0;

    const double target = BankTargetFromGuidance(res, st, cdi, dt);
    const double tau = std::max(0.02, g_cfg.lnavRollSmoothingTauSec);
    const double alpha = clampd(1.0 - std::exp(-dt / tau), 0.0, 1.0);
    L.filt += alpha * (target - L.filt);

    if (!L.owned) {
        if (R.ovrRoll) XPLMSetDatai(R.ovrRoll, 1);
        L.owned = true;
        Logf("LNAV engage alt=%.0f gs=%.0f course=%.1f src=%s",
             RdF(R.altInd), RdF(R.gs) * kKtPerMps, cdi.courseMagDeg, res.source.c_str());
    }
    if (!L.seeded) {
        const bool ap2Only = a333::Autopilot2OnlyEngaged(
            RdI(R.apOn), RdI(R.servos), RdI(R.ap2On), RdI(R.servos2));
        double seed = ap2Only ? RdF(R.fdRollCopilot) : RdF(R.fdRoll2);
        if (seed == 0.0) seed = RdF(R.fdRollLeg);
        L.out = clampd(seed, -g_cfg.lnavBankMaxDeg, g_cfg.lnavBankMaxDeg);
        L.seeded = true;
    }

    const double maxStep = g_cfg.lnavRollRateLimitDegPerSec * dt;
    L.out += clampd(L.filt - L.out, -maxStep, maxStep);
    WriteFdRoll(L.out);
    UpdateRudder(dt, res, st, RdF(R.ra));

    g_stat.haveResult = true;
    g_stat.lnav = res;
    g_stat.cdi = cdi;
    g_stat.engaged = L.owned;
    g_stat.routeValid = route.valid;
    g_stat.routeLegs = route.legCount;
    g_stat.routeWpts = route.wptCount;
    g_stat.pageUsable = route.valid;
    g_stat.targetBankDeg = target;
    g_stat.note = res.note;

    L.logT += dt;
    if (L.logT >= 0.5) {
        L.logT = 0.0;
        const double trackMag = magneticFromTrue(st.trackTrueDeg, st.magVarDeg);
        const double trackErr = normalize180(res.desiredCourseMagDeg - trackMag);
        char turnText[16];
        const FplnPage& tp = g_activeValid ? g_activePage : g_page;
        const bool tpValid = g_activeValid || g_pageValid;
        if (tpValid && tp.hasNextCourse) {
            std::snprintf(turnText, sizeof(turnText), "%+.1f",
                          TurnDelta(cdi.courseMagDeg,
                                    static_cast<double>(tp.nextCourse)));
        } else {
            std::snprintf(turnText, sizeof(turnText), "-");
        }
        Logf("L,t=%.1f,cur=%.1f,trk=%.1f,dist=%.2f,xtk=%.3f,turn=%s,w=%.2f,err=%.1f,"
             "cmd=%.1f,out=%.1f,src=%s,zone=%d,ff=%.2f,tb=%.1f,rem=%.1f,arc=%.1f,"
             "R=%.2f,rerr=%.2f,ld=%d,ro=%d,rx=%.3f,prog=%.1f,rfu=%d,rtc=%.2f,"
             "rrc=%.2f,rfx=%d",
             g_clock, res.desiredCourseMagDeg, trackMag, res.distanceNm, RdF(R.gpsXtk),
             turnText, res.turnFeedForwardWeight, trackErr, target, L.out,
             res.source.c_str(), res.turnZone, res.turnFeedForwardWeight,
             res.turnBankDeg, res.turnRemainingDeg, res.turnArcTotalDeg,
             res.turnRadiusNm, res.turnRadialErrNm,
             res.turnLeadIn ? 1 : 0, res.turnRollOut ? 1 : 0, -res.xtkNm,
             res.turnArcDeg, g_rfDebug.feedForwardUsed ? 1 : 0,
             g_rfDebug.trackTrimDeg, g_rfDebug.radialTrimDeg,
             RfExitBridgeForResult(res) ? 1 : 0);
    }
}

} // namespace

//*************************************************************************************--
//* PUBLIC API (see lnav.h)
//*************************************************************************************--

namespace a333 {

void LnavSetOffset(const OffsetSpec& spec) {
    g_offsetSpec = spec;
    g_offsetSpec.startWpt = "PPOS";   // 起点固定为当前位置
    if (!spec.active) g_offsetEffective = false;
}

void LnavConfigure() {
    // A330 values proven in the Lua flight: 22 deg fly-by bank, 25 deg limit,
    // 1.4 deg bank per deg of track error.  Straight legs steer a desired track
    // built from route cross-track (homing law in BankTargetFromGuidance), not
    // a CDI shim.
    g_cfg.enableLnav = true;
    // Vertical authority stays off until vnav.cpp takes it: the vertical axis is
    // a separate module and must not be activated from the lateral config.
    g_cfg.enableVnav = false;
    g_cfg.lnavTurnMode = 1.0;
    g_cfg.lnavTurnLeadFactor = 1.0;
    // Baseline for high-speed corners; UpdateLnav raises this each frame for
    // the larger heading carry of a banked low-speed turn (see
    // AdaptiveBigTurnRolloutKneeDeg in flyby_bank.h).
    g_cfg.lnavTurnFdRollOutErrDeg = 8.0;
    g_cfg.lnavTurnLatch = true;
    g_cfg.lnavCdiConvergeEnable = 0.0;
    g_cfg.lnavTurnBankDeg = 22.0;
    g_cfg.lnavTurnBankHighDeg = 22.0;
    g_cfg.lnavTurnBankLowKts = 180.0;
    g_cfg.lnavTurnBankHighKts = 260.0;
    g_cfg.lnavBankMaxDeg = 25.0;
    g_cfg.lnavMaxBankDeg = 25.0;
    g_cfg.lnavTurnFdKTrack = 1.6;
    // Entry gain: owned value from the field tuning table (0.5).  The reverse
    // correction is capped separately (kArcReverseTrimMaxDeg), so the entry
    // error cannot flip the bank mid-arc.
    g_cfg.lnavTurnFdKTrackEntry = 0.5;
    g_cfg.lnavBankKTrack = 1.4;
    // Cross-track intercept gain: multiplied by atan(xtk / (0.5 dist, 1.5-5 NM))
    // to build the desired track on a straight leg (see the homing law).
    // Accuracy trial compromise: raise from 1.5 to 2.0 (less aggressive than
    // the 2.5 trial) so the last 0.03-0.06 NM converges faster without sitting
    // in the AP/FD small-command deadband.  Track gain stays 1.4; the existing
    // 30 deg intercept cap bounds large-error recovery.
    g_cfg.lnavBankKXtk = 2.0;
    g_cfg.lnavMaxCourseErrorDeg = 60.0;
    g_cfg.lnavRollRateLimitDegPerSec = 3.0;
    g_cfg.lnavRollSmoothingTauSec = 0.10;
    g_cfg.lnavMinSpeedKts = 60.0;
    g_cfg.lnavMinDistanceNm = 0.05;
    // GPS CDI fallback is REMOVED for the A330 (user request 2026-12-16): the
    // engine must never steer on the CDI by itself.  Only the DIR synthetic
    // route and the menu "Force GPS CDI" may use the CDI (g_cfg.lnavForceCdi).
    g_cfg.lnavAllowCdiFallback = false;
}

void LnavBind() {
    BindRefs();
    LnavConfigure();
}

void LnavReset() {
    g_page = FplnPage();
    g_pageValid = false;
    g_activePage = FplnPage();
    g_activeValid = false;
    g_pages.clear();
    g_book = FplnBook();
    g_bookGen = 0;
    g_holds.clear();
    g_cifp.ResetFlight();
    Logf("CIFP cache retained airports=%zu arcs=%zu",
         g_cifp.index.airportCount(), g_cifp.index.arcCount());
    g_track = RouteTrack{};
    g_arcWasBusy = false;
    D = DirMode{};
    g_dirCompletedTarget.clear();
    g_dirSuppressLogged = false;
    g_rfRejectLeg = -1;
    g_rfAcceptLeg = -1;
    HH = HoldHandover{};
    L = LnavRuntime();
    Y = RudderRuntime();
    g_hold = CornerHold{};
    g_lastRoute = RouteSnapshot();
    g_haveLastRoute = false;
    g_lastActiveIdent.clear();
    g_lastHasNext = false;
    g_lastNextCourse = 0;
    g_offsetSpec = OffsetSpec();
    g_offsetPpos = OffsetPposState();
    g_offsetLogSig.clear();
    g_offsetEffective = false;
    g_haveLastCdiCourse = false;
    g_haveLastCdiDist = false;
    g_turnMemBankDeg = 0.0;
    g_turnMemT = -1000.0;
    g_turnMemRollOut = false;
    g_turnMemRfArc = false;
    g_turnMemRfId = RfArcIdentity{};
    g_routeNavFix = false;
    ResetRfArcRuntime();
    g_stat = StatusSnapshot();
}

void LnavCommitPages(const std::map<int, CduRows>& scanPages) {
    // Airport harvesting survives the partial-book guards below: even when an
    // old route book is kept, its newly seen origin/destination CIFP is usable.
    HarvestCifpAirports(scanPages);
    // A partial capture (the FO MCDU was not parked on FPLN page 1, so the scan
    // only saw one or two pages) can be missing the very leg the aircraft is
    // flying.  Committing it makes InitTrack pick the nearest leg the capture
    // still has, and fixes get "skipped" (live 2026-12-13: a 2-page book held
    // neither LS606 nor LS608, the active fix jumped from LS606 to LS610).
    // Keep the previous book unless the new capture still has the active fix,
    // or a DIR marker (which legitimately replaces the route).
    const FplnBook prevBook = g_book;
    const int prevGen = g_bookGen;
    g_pages = scanPages;
    RebuildBook();
    if (prevBook.valid && g_book.valid && g_track.valid && !g_track.fixId.empty()) {
        const int newRows = static_cast<int>(g_book.rows.size());
        const int oldRows = static_cast<int>(prevBook.rows.size());
        const bool subset = RouteBookIsSubset(prevBook.rows, g_book.rows);
        const bool stalledAtTail =
            g_track.valid && g_track.nextLegRow < 0 && g_track.nextWptRow < 0;
        const RouteBookMergePlan plan =
            PlanRouteBookMerge(prevBook.rows, g_book.rows, g_track.fixId,
                               stalledAtTail, g_track.wptRow);
        // Merge instead of choose: a capture that reaches the old book's tail
        // extends the route downstream (live 2026-12-13: the kept 45-row book
        // ended at LS610, the LS610->LS420 pages were rejected as "active
        // missing"/"subset", AdvanceTrack had no next leg and ACTIVE froze).
        // A capture that already contains the active fix must not be spliced at
        // a later old-book tail: that discards the active region.  Only an
        // active-missing capture (or active == old tail) may extend downstream.
        // The 0.6.6 last-occurrence rule also collapsed 12 + 54 back to 12.
        if (plan.action == RouteBookMergeAction::Extend ||
            plan.action == RouteBookMergeAction::Prepend) {
            g_book.rows = ApplyRouteBookMerge(prevBook.rows, g_book.rows, plan);
            g_book.valid = g_book.rows.size() >= 2;
            if (plan.action == RouteBookMergeAction::Extend) {
                Logf("BK merge extend (old rows=%d + new rows=%d -> %d, tail=%s oldCut=%d newCut=%d)",
                     oldRows, newRows, static_cast<int>(g_book.rows.size()),
                     LastRouteWaypoint(prevBook.rows).c_str(), plan.oldCut, plan.newCut);
            } else {
                Logf("BK merge prepend (new rows=%d + old rows=%d -> %d)", newRows,
                     oldRows, static_cast<int>(g_book.rows.size()));
            }
        } else if (plan.action == RouteBookMergeAction::KeepOld) {
            g_book = prevBook;
            g_bookGen = prevGen;
            Logf("BK keep old book (%s rows=%d, kept rows=%d)",
                 subset ? "partial tail subset" : "active missing",
                 newRows, oldRows);
        } else if (plan.action == RouteBookMergeAction::UseNew) {
            Logf("BK use new book (rows=%d, old rows=%d)", newRows, oldRows);
        }
    }
}

void LnavUpdate(double dt, const FplnPage& page, bool pageValid, bool forceCdi,
                bool disabled) {
    g_page = page;
    g_pageValid = pageValid;
    g_forceCdi = forceCdi;
    g_disabled = disabled;
    UpdateLnav(dt);
}

void LnavRelease() { ReleaseLnav(); }

const StatusSnapshot& LnavStatus() { return g_stat; }

bool LnavStalledAtTail() {
    return g_track.valid && g_track.nextLegRow < 0 && g_track.nextWptRow < 0;
}

const FplnPage& LnavActivePage() { return g_activePage; }

bool LnavActiveValid() { return g_activeValid; }

const lvnv::Config& LnavConfig() { return g_cfg; }

const lvnv::RouteSnapshot& LnavCurrentRoute() { return g_lastRoute; }

int LnavBookRows() { return static_cast<int>(g_book.rows.size()); }

const std::string& LnavOffsetRouteState() { return g_offsetLogSig; }

bool LnavOffsetActive() { return g_offsetSpec.active; }

const std::string& LnavTrackFixId() {
    static const std::string kEmpty;
    return g_track.valid ? g_track.fixId : kEmpty;
}

int LnavBookPages() { return static_cast<int>(g_pages.size()); }

bool LnavBookValid() { return g_book.valid; }

int LnavHoldCount() { return static_cast<int>(g_holds.size()); }

bool LnavCornerHoldActive() { return g_hold.valid; }

bool LnavHoldHandoverActive() { return HH.active; }

bool LnavDirActive() { return D.active; }

bool LnavRouteNavFix() { return g_routeNavFix; }

double LnavBankOut() { return L.out; }

double LnavRudderOut() { return Y.out; }

} // namespace a333
