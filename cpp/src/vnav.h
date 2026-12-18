// vnav.h -- vertical guidance module (A333 NAV+).
//
// LNAV writes FD roll / rudder trim; VNAV writes only the legacy FD pitch and
// its own override while an established VNAV PTH descent is being tracked.
// Climb, VNAV SPD, pre-TOD level flight, DIR and HOLD always pass through.

#pragma once

#include <string>

#include "guidance.h"

namespace a333 {

// Production remains on the aircraft's native vertical guidance and A/THR.
// Keep the host-tested custom implementation dormant until explicitly resumed.
constexpr bool kCustomVnavEnabled = false;

// One frame of vertical data from the aircraft / FMS.
struct VnavSample {
    // FMS / autopilot vertical state
    int status = 0;        // sim/cockpit2/autopilot/vnav_status
    int speedStatus = 0;   // sim/cockpit2/autopilot/vnav_speed_status
    int fmsVnav = 0;       // sim/cockpit2/autopilot/fms_vnav
    int trkFpa = 0;        // sim/cockpit2/autopilot/trk_fpa
    int altMode = 0;       // sim/cockpit2/autopilot/altitude_mode
    // FMS vertical targets
    double vpaDeg = 0.0;   // fms_vpa_pilot
    double vtkDeg = 0.0;   // fms_vtk_pilot
    double fptaFt = 0.0;   // fms_fpta_pilot
    double todNm = 0.0;    // fms_distance_to_tod_pilot
    int msg = 0;           // fms_vertical_msg_pilot
    // Airbus FMA and baro state (read only)
    int fmaAlt = 0;        // laminar/A333/FMAs/alt_mode_enum
    double selAltFt = 0.0; // sim/cockpit/autopilot/altitude
    // Current aircraft state.
    double lat = 0.0;
    double lon = 0.0;
    double trackTrueDeg = 0.0;
    double gsKt = 0.0;
    double altFt = 0.0;
    double vsFpm = 0.0;
    double iasKt = 0.0;
    double thetaDeg = 0.0;
    double alphaDeg = 0.0;
    double raFt = 0.0;
    int onGround = 1;
    int apOn = 0;
    int servos = 0;
    int ap2On = 0;
    int servos2 = 0;
    double fdPitchDeg = 0.0;  // independent cockpit2 FD, used only as a seed
};

// Resolve the vertical datarefs.  Called at plugin start and aircraft load.
void VnavBind();

// Read-only snapshot.  Cheap enough to call once per flight-loop frame.
VnavSample VnavRead();

// Flight lifecycle and per-frame vertical guidance.  Update runs after LNAV so
// it consumes the same valid route and the current DIR/HOLD handover state.
void VnavReset();
void VnavUpdate(double dt, bool disabled);
void VnavRelease();

// Read-only views for the status window / logs.
const lvnv::VnavResult& VnavGuidanceStatus();
double VnavPitchOut();
bool VnavPitchCommandValid();
bool VnavPitchWritten();
std::string VnavStatusText(const VnavSample& s);
std::string VnavGuidanceText();

} // namespace a333
