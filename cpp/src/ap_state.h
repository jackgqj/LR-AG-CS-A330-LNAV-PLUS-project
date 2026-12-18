// Autopilot engagement gates shared by LNAV and the dormant VNAV runtime.
// AP2 has independent engage and servo datarefs in X-Plane 12; AP1 state alone
// is not sufficient to decide whether the aircraft is under autopilot control.

#pragma once

namespace a333 {

inline bool AutopilotChannelEngaged(int apOn, int servosOn) {
    return apOn == 1 && servosOn == 1;
}

inline bool AnyAutopilotEngaged(int ap1On, int servos1On,
                                int ap2On, int servos2On) {
    return AutopilotChannelEngaged(ap1On, servos1On) ||
           AutopilotChannelEngaged(ap2On, servos2On);
}

inline bool Autopilot2OnlyEngaged(int ap1On, int servos1On,
                                  int ap2On, int servos2On) {
    return !AutopilotChannelEngaged(ap1On, servos1On) &&
           AutopilotChannelEngaged(ap2On, servos2On);
}

} // namespace a333
