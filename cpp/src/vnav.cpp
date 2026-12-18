// vnav.cpp -- A330 vertical dataref I/O and VNAV pitch authority.
//
// The guidance/runtime policy is host-tested in vnav_core.h.  This file only
// reads X-Plane, applies the A333 gates, and writes the two pitch datarefs that
// stage one owns.  It deliberately does not probe or write cockpit2 FD pitch.

#include "vnav.h"

#include <XPLMDataAccess.h>

#include <cmath>
#include <cstdio>
#include <string>

#include "a333_shared.h"
#include "ap_state.h"
#include "lnav.h"
#include "vnav_core.h"

namespace a333 {
namespace {

constexpr double kMinRadioAltFt = 600.0;

struct VnavRefs {
    XPLMDataRef status = nullptr, speedStatus = nullptr, fmsVnav = nullptr;
    XPLMDataRef trkFpa = nullptr, altMode = nullptr;
    XPLMDataRef vpa = nullptr, vtk = nullptr, fpta = nullptr, tod = nullptr, msg = nullptr;
    XPLMDataRef fmaAlt = nullptr, selAlt = nullptr;
    XPLMDataRef lat = nullptr, lon = nullptr, trackTrue = nullptr, gs = nullptr;
    XPLMDataRef altFt = nullptr, vsFpm = nullptr, iasKt = nullptr;
    XPLMDataRef theta = nullptr, alpha = nullptr, ra = nullptr, onGround = nullptr;
    XPLMDataRef apOn = nullptr, ap2On = nullptr, servos = nullptr, servos2 = nullptr;
    XPLMDataRef fdPitch2 = nullptr, fdPitchLegacy = nullptr, overridePitch = nullptr;
};
VnavRefs V;
VnavCore Core;
lvnv::VnavResult Result;
bool OwnPitchOverride = false;
bool PitchWritten = false;
std::string LastLogSource;

void ClearPitchOverride() {
    if (OwnPitchOverride && V.overridePitch) XPLMSetDatai(V.overridePitch, 0);
    OwnPitchOverride = false;
    PitchWritten = false;
}

bool WriteFdPitchAbsolute(double pitchDeg) {
    // No writability probe: stage one trusts only the established legacy FD
    // path.  A missing output/override dataref is a hard pass-through.
    if (!V.fdPitchLegacy || !V.overridePitch || !std::isfinite(pitchDeg)) return false;
    if (XPLMGetDatai(V.overridePitch) == 0) {
        XPLMSetDatai(V.overridePitch, 1);
        OwnPitchOverride = true;
    } else if (OwnPitchOverride) {
        XPLMSetDatai(V.overridePitch, 1);
    }
    XPLMSetDataf(V.fdPitchLegacy, static_cast<float>(pitchDeg));
    PitchWritten = true;
    return true;
}

lvnv::AircraftState MakeAircraftState(const VnavSample& s) {
    lvnv::AircraftState st;
    st.lat = s.lat;
    st.lon = s.lon;
    st.valid = std::isfinite(s.lat) && std::isfinite(s.lon) &&
               std::abs(s.lat) <= 90.0 && std::abs(s.lon) <= 180.0 &&
               !(s.lat == 0.0 && s.lon == 0.0);
    st.onGround = s.onGround == 1;
    st.apEngaged = AnyAutopilotEngaged(s.apOn, s.servos, s.ap2On, s.servos2);
    st.vnavMode = VnavModeFromFms(s.altMode, s.status, s.fmsVnav);
    st.vnavSpeedMode = VnavSpeedModeFromFms(s.speedStatus, s.vsFpm);
    st.trackTrueDeg = s.trackTrueDeg;
    st.gsKts = s.gsKt;
    st.altFt = s.altFt;
    st.vsFpm = s.vsFpm;
    st.iasKts = s.iasKt;
    st.selectedAltFt = s.selAltFt;
    st.pitchDeg = s.thetaDeg;
    st.pitchDegValid = std::isfinite(s.thetaDeg) && std::abs(s.thetaDeg) < 60.0;
    st.alphaDeg = s.alphaDeg;
    st.alphaDegValid = !st.onGround && s.gsKt > 60.0 &&
                       std::isfinite(s.alphaDeg) && s.alphaDeg > 0.2 &&
                       s.alphaDeg < 25.0;
    return st;
}

void LogGuidanceTransition(const VnavSample& s) {
    if (Result.source == LastLogSource) return;
    LastLogSource = Result.source;
    Logf("VNAV,t=%.1f,src=%s,alt=%.0f,tgt=%.0f,reqVS=%+.0f,vsErr=%+.0f,"
         "dev=%+.0f,pitchT=%+.2f,pitchO=%+.2f,tko=%d,pass=%d,wr=%d,note=%s",
         g_clock, Result.source.empty() ? "-" : Result.source.c_str(), s.altFt,
         Result.targetAltFt, Result.requiredVsFpm, Result.vsErrorFpm,
         Result.pathErrorFt, Result.pitchTargetDeg, Core.pitchOutDeg(),
         Result.takeover ? 1 : 0, Result.passThrough ? 1 : 0,
         PitchWritten ? 1 : 0, Result.note.c_str());
}

} // namespace

void VnavBind() {
    V.status = XPLMFindDataRef("sim/cockpit2/autopilot/vnav_status");
    V.speedStatus = XPLMFindDataRef("sim/cockpit2/autopilot/vnav_speed_status");
    V.fmsVnav = XPLMFindDataRef("sim/cockpit2/autopilot/fms_vnav");
    V.trkFpa = XPLMFindDataRef("sim/cockpit2/autopilot/trk_fpa");
    V.altMode = XPLMFindDataRef("sim/cockpit2/autopilot/altitude_mode");

    V.vpa = XPLMFindDataRef("sim/cockpit2/radios/indicators/fms_vpa_pilot");
    V.vtk = XPLMFindDataRef("sim/cockpit2/radios/indicators/fms_vtk_pilot");
    V.fpta = XPLMFindDataRef("sim/cockpit2/radios/indicators/fms_fpta_pilot");
    V.tod = XPLMFindDataRef("sim/cockpit2/radios/indicators/fms_distance_to_tod_pilot");
    V.msg = XPLMFindDataRef("sim/cockpit2/radios/indicators/fms_vertical_msg_pilot");

    V.fmaAlt = XPLMFindDataRef("laminar/A333/FMAs/alt_mode_enum");
    V.selAlt = XPLMFindDataRef("sim/cockpit/autopilot/altitude");

    V.lat = XPLMFindDataRef("sim/flightmodel/position/latitude");
    V.lon = XPLMFindDataRef("sim/flightmodel/position/longitude");
    V.trackTrue = XPLMFindDataRef("sim/flightmodel/position/hpath");
    V.gs = XPLMFindDataRef("sim/flightmodel/position/groundspeed");
    V.altFt = XPLMFindDataRef("sim/cockpit2/gauges/indicators/altitude_ft_pilot");
    V.vsFpm = XPLMFindDataRef("sim/flightmodel/position/vh_ind_fpm");
    V.iasKt = XPLMFindDataRef("sim/cockpit2/gauges/indicators/airspeed_kts_pilot");
    V.theta = XPLMFindDataRef("sim/flightmodel/position/theta");
    V.alpha = XPLMFindDataRef("sim/flightmodel/position/alpha");
    V.ra = XPLMFindDataRef("sim/cockpit2/gauges/indicators/radio_altimeter_height_ft_pilot");
    V.onGround = XPLMFindDataRef("sim/flightmodel/failures/onground_any");
    V.apOn = XPLMFindDataRef("sim/cockpit2/autopilot/autopilot_on");
    V.ap2On = XPLMFindDataRef("sim/cockpit2/autopilot/autopilot2_on");
    V.servos = XPLMFindDataRef("sim/cockpit2/autopilot/servos_on");
    V.servos2 = XPLMFindDataRef("sim/cockpit2/autopilot/servos2_on");

    V.fdPitch2 = XPLMFindDataRef("sim/cockpit2/autopilot/flight_director_pitch_deg");
    V.fdPitchLegacy = XPLMFindDataRef("sim/cockpit/autopilot/flight_director_pitch");
    V.overridePitch = XPLMFindDataRef("sim/operation/override/override_flightdir_ptch");
}

VnavSample VnavRead() {
    VnavSample s;
    s.status = RdI(V.status);
    s.speedStatus = RdI(V.speedStatus);
    s.fmsVnav = RdI(V.fmsVnav);
    s.trkFpa = RdI(V.trkFpa);
    s.altMode = RdI(V.altMode);
    s.vpaDeg = RdF(V.vpa);
    s.vtkDeg = RdF(V.vtk);
    s.fptaFt = RdF(V.fpta);
    s.todNm = RdF(V.tod);
    s.msg = RdI(V.msg);
    s.fmaAlt = RdI(V.fmaAlt);
    s.selAltFt = RdF(V.selAlt);
    s.lat = RdF(V.lat);
    s.lon = RdF(V.lon);
    s.trackTrueDeg = RdF(V.trackTrue);
    s.gsKt = RdF(V.gs) * lvnv::kKtPerMps;
    s.altFt = RdF(V.altFt);
    s.vsFpm = RdF(V.vsFpm);
    s.iasKt = RdF(V.iasKt);
    s.thetaDeg = RdF(V.theta);
    s.alphaDeg = RdF(V.alpha);
    s.raFt = RdF(V.ra);
    s.onGround = RdI(V.onGround, 1);
    s.apOn = RdI(V.apOn);
    s.servos = RdI(V.servos);
    s.ap2On = RdI(V.ap2On);
    s.servos2 = RdI(V.servos2);
    s.fdPitchDeg = RdF(V.fdPitch2);
    return s;
}

void VnavReset() {
    ClearPitchOverride();
    Core.reset();
    Result = lvnv::VnavResult{};
    LastLogSource.clear();
}

void VnavUpdate(double dt, bool disabled) {
    const VnavSample s = VnavRead();
    lvnv::AircraftState st = MakeAircraftState(s);

    const char* inhibit = "";
    if (disabled) inhibit = "plugin disabled (menu)";
    else if (!st.valid) inhibit = "aircraft position invalid";
    else if (!st.apEngaged) inhibit = "AP/servos not engaged";
    else if (st.onGround) inhibit = "on ground";
    else if (!(s.raFt > kMinRadioAltFt)) inhibit = "below 600 ft RA";
    else if (LnavDirActive()) inhibit = "DIR: native vertical guidance";
    else if (LnavHoldHandoverActive()) inhibit = "HOLD: native vertical guidance";
    if (!kCustomVnavEnabled) inhibit = "custom VNAV disabled: native vertical guidance";

    lvnv::RouteSnapshot route = LnavCurrentRoute();
    route.vtk = s.vtkDeg;
    Result = Core.update(st, route, dt, s.fdPitchDeg, *inhibit == '\0', inhibit);

    if (Core.pitchCommandValid()) {
        if (!WriteFdPitchAbsolute(Core.pitchOutDeg())) {
            ClearPitchOverride();
            Core.release();
            Result.takeover = false;
            Result.pathBased = false;
            Result.passThrough = true;
            Result.source = "VNAV OFF";
            Result.note = "legacy FD pitch or override unavailable";
        }
    } else {
        ClearPitchOverride();
    }
    LogGuidanceTransition(s);
}

void VnavRelease() {
    ClearPitchOverride();
    Core.release();
    Result = lvnv::VnavResult{};
    Result.passThrough = true;
    Result.source = "VNAV OFF";
    Result.note = "vertical guidance released";
}

const lvnv::VnavResult& VnavGuidanceStatus() { return Result; }
double VnavPitchOut() { return Core.pitchOutDeg(); }
bool VnavPitchCommandValid() { return Core.pitchCommandValid(); }
bool VnavPitchWritten() { return PitchWritten; }

std::string VnavStatusText(const VnavSample& s) {
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "VNAV    : st=%d spd=%d fmsv=%d alt=%d  vpa=%.2f vtk=%.0f tod=%.1f",
                  s.status, s.speedStatus, s.fmsVnav, s.fmaAlt, s.vpaDeg,
                  s.vtkDeg, s.todNm);
    return std::string(buf);
}

std::string VnavGuidanceText() {
    char buf[360];
    std::snprintf(buf, sizeof(buf),
                  "%s tgt=%.0f reqVS=%+.0f err=%+.0f dev=%+.0f "
                  "pitch=%+.2f/%.2f tko=%d pass=%d wr=%d",
                  Result.source.empty() ? "VNAV OFF" : Result.source.c_str(),
                  Result.targetAltFt, Result.requiredVsFpm, Result.vsErrorFpm,
                  Result.pathErrorFt, Result.pitchTargetDeg, Core.pitchOutDeg(),
                  Result.takeover ? 1 : 0, Result.passThrough ? 1 : 0,
                  PitchWritten ? 1 : 0);
    return std::string(buf);
}

} // namespace a333
