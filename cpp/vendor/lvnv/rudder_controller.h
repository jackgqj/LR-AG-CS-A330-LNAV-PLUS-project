// Rudder turn-coordination helpers (ruddercoord).  Header-only and free of
// XPLM so they can be unit tested directly, like the bank helpers in
// guidance.h.  The command is an ADDITIVE bias on sim/cockpit2/controls/
// rudder_trim only: no override flags are set, so the FF757 AP roll/pitch and
// the VNAV pitch-authority guard (which watches override_artstab / servos_on)
// are never touched.
#pragma once

#include <algorithm>
#include <cmath>

namespace lvnv {

// Raw coordination command in native trim units (cockpit2 controls trim is a
// ratio [-1,1]).  Sign convention: right bank > 0, right slip beta > 0 and
// right roll rate > 0 all command positive (right) rudder, which counters
// adverse yaw and drives beta toward zero (X-Plane beta > 0 = relative wind
// from the right).  Deadband: wings level and no slip -> no command.
inline double RudderCoordRaw(double bankDeg, double betaDeg,
                             double rollRateDegPerSec,
                             double kBank, double kBeta, double kRoll) {
    if (!std::isfinite(bankDeg)) bankDeg = 0.0;
    if (!std::isfinite(betaDeg)) betaDeg = 0.0;
    if (!std::isfinite(rollRateDegPerSec)) rollRateDegPerSec = 0.0;
    if (std::abs(bankDeg) < 1.0 && std::abs(betaDeg) < 0.5) return 0.0;
    return kBank * bankDeg + kBeta * betaDeg + kRoll * rollRateDegPerSec;
}

// Arc-tracking assist (arcrudder): the bank alone cannot hold the planned
// fly-by circle (live 12-06: the aircraft cut inside, rerr -0.17, while the
// mid-arc bank law unloaded).  Rudder INTO the turn when outside the circle
// (radialErr > 0) tightens it, out of the turn when inside widens it.  Faded
// by the feed-forward weight so it arrives with the lead window and leaves
// before the roll-out ("适时"); the 0.05 NM deadband keeps it quiet on the
// line.  Trim ratio units, same sign convention as RudderCoordRaw (right
// positive).  turnBankDeg carries the turn direction (left < 0).
inline double RudderArcAssistTrim(double turnBankDeg, double radialErrNm,
                                  double weight, double kArc, double maxArc) {
    if (!(kArc > 0.0) || !(maxArc > 0.0)) return 0.0;
    if (!std::isfinite(turnBankDeg) || turnBankDeg == 0.0 ||
        !std::isfinite(radialErrNm) || std::abs(radialErrNm) <= 0.05) return 0.0;
    const double sign = turnBankDeg > 0.0 ? 1.0 : -1.0;
    const double w = std::isfinite(weight) ? std::clamp(weight, 0.0, 1.0) : 0.0;
    return w * std::clamp(sign * kArc * radialErrNm, -maxArc, maxArc);
}

// Clamp the target to +/-max, then slew-limit the step from lastOut so the
// trim never jumps (mirrors the WriteBankDirect slew pattern).  max <= 0
// disables the command entirely (the cfg-off / zero-authority case).
inline double RudderCoordSlewClamp(double target, double lastOut, double dt,
                                   double max, double slewPerSec) {
    if (!(max > 0.0)) return 0.0;
    if (!std::isfinite(target)) target = 0.0;
    if (!std::isfinite(lastOut)) lastOut = 0.0;
    const double capped = std::clamp(target, -max, max);
    const double step = std::max(slewPerSec, 0.0) * std::max(dt, 0.001);
    const double out = lastOut + std::clamp(capped - lastOut, -step, step);
    return std::clamp(out, -max, max);
}

// Filtered roll rate (deg/s) from successive bank samples.  Uses an EMA so
// turbulence does not feed straight into the rudder; the first sample (init
// false) returns the instantaneous rate.  Avoids depending on the units of a
// roll_rate dataref - bankDeg is already available.
inline double RudderCoordRollRate(double bankDeg, double lastBankDeg, double dt,
                                  double lastFiltered, double tau, bool init) {
    if (!std::isfinite(bankDeg)) return lastFiltered;
    const double d = std::max(dt, 0.001);
    const double inst = (bankDeg - lastBankDeg) / d;
    if (!init) return inst;
    const double t = std::max(tau, 0.0);
    const double alpha = t > 0.0
                             ? std::clamp(1.0 - std::exp(-d / t), 0.0, 1.0)
                             : 1.0;
    return alpha * inst + (1.0 - alpha) * lastFiltered;
}

// Recover the base (pilot/model) trim from the current readback by removing
// our previous additive contribution, clamped to the valid trim range.  This
// is what makes the bias additive: write base+out, next frame read it back and
// subtract out to recover base, so the model's own trim is preserved.
inline double RudderRecoverBase(double readTrim, double lastContrib,
                                double trimLimit) {
    if (!std::isfinite(readTrim)) return 0.0;
    if (!std::isfinite(lastContrib)) lastContrib = 0.0;
    const double lim = std::max(trimLimit, 0.0);
    return std::clamp(readTrim - lastContrib, -lim, lim);
}

} // namespace lvnv