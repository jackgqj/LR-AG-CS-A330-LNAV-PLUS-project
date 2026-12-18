// vnav_core.h -- host-testable vertical guidance runtime for A333 NAV+.
//
// No XPLM calls belong here.  vnav.cpp only translates datarefs to/from this
// runtime, so the exact engagement, release and absolute-pitch slew logic can
// be exercised on the host.  The Guidance instance is VNAV-only: resetting it
// can never disturb the lateral Guidance owned by lnav.cpp.

#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include "guidance.h"

namespace a333 {

inline bool VnavModeFromFms(int altMode, int status, int fmsVnav) {
    return altMode == 9 || altMode == 20 || status >= 2 || fmsVnav != 0;
}

inline bool VnavSpeedModeFromFms(int speedStatus, double vsFpm) {
    // Any established climb belongs to the native speed-with-pitch loop, even
    // if the FMS phase/status label has not caught up yet.
    return speedStatus == 1 || vsFpm > 300.0;
}

class VnavCore {
public:
    VnavCore() {
        cfg_.enableVnav = true;
        cfg_.vnavDesTakeover = true;
        cfg_.vnavAugmentSpeedMode = false;
        cfg_.vnavRespectSelectedAlt = true;
        // Stage one is pitch-path only.  In particular, do not create speed
        // targets or give the impression that A/THR is being controlled.
        cfg_.vnavSpeedLimitsEnabled = false;
        cfg_.vnavTakeoverAlphaFf = true;
        cfg_.vnavTakeoverMaxPitchDeg = 12.0;
        cfg_.vnavRateLimitDegPerSec = 3.0;
    }

    void reset() {
        guidance_.reset();
        result_ = lvnv::VnavResult{};
        resetFilters();
    }

    // Release authority but retain no stale pitch/VS filter state.  The next
    // valid takeover is always seeded from the then-current FD/actual pitch.
    void release() {
        guidance_.releaseVnavTakeover();
        resetFilters();
        result_ = lvnv::VnavResult{};
    }

    const lvnv::VnavResult& update(lvnv::AircraftState state,
                                   const lvnv::RouteSnapshot& route,
                                   double dtSec, double fdPitchSeedDeg,
                                   bool enabled, const char* inhibitReason = "") {
        dtSec = std::isfinite(dtSec) ? std::clamp(dtSec, 0.0, 0.5) : 0.0;
        if (!enabled) {
            release();
            result_.passThrough = true;
            result_.source = "VNAV OFF";
            result_.note = inhibitReason && *inhibitReason ? inhibitReason
                                                           : "vertical guidance inhibited";
            return result_;
        }

        updateVsAcceleration(state, dtSec);
        result_ = guidance_.computeVnav(state, route, cfg_, dtSec);

        const bool writeAbsolute =
            result_.takeover && result_.active && result_.pathBased &&
            !result_.passThrough && std::isfinite(result_.pitchTargetDeg);
        if (writeAbsolute) {
            updatePitch(result_.pitchTargetDeg, state, dtSec, fdPitchSeedDeg);
        } else {
            pitchInit_ = false;
            pitchCommandValid_ = false;
            pitchOutDeg_ = 0.0;
        }
        return result_;
    }

    const lvnv::VnavResult& result() const { return result_; }
    const lvnv::Config& config() const { return cfg_; }
    bool pitchCommandValid() const { return pitchCommandValid_; }
    double pitchOutDeg() const { return pitchOutDeg_; }
    double vsAccelFpmPerSec() const { return vsAccelFpmPerSec_; }

private:
    void resetFilters() {
        vsInit_ = false;
        lastVsFpm_ = 0.0;
        vsAccelFpmPerSec_ = 0.0;
        pitchInit_ = false;
        pitchCommandValid_ = false;
        pitchOutDeg_ = 0.0;
    }

    void updateVsAcceleration(lvnv::AircraftState& state, double dtSec) {
        if (!std::isfinite(state.vsFpm)) return;
        if (!vsInit_) {
            vsInit_ = true;
            lastVsFpm_ = state.vsFpm;
            vsAccelFpmPerSec_ = 0.0;
        } else if (dtSec > 1.0e-4) {
            const double raw = (state.vsFpm - lastVsFpm_) / dtSec;
            if (std::isfinite(raw)) {
                // Same 0.85/0.15 low-pass used by the 757 flight loop.
                vsAccelFpmPerSec_ = 0.85 * vsAccelFpmPerSec_ + 0.15 * raw;
            }
            lastVsFpm_ = state.vsFpm;
        }
        state.vsAccelFpmPerSec = vsAccelFpmPerSec_;
    }

    void updatePitch(double targetDeg, const lvnv::AircraftState& state,
                     double dtSec, double fdPitchSeedDeg) {
        if (!pitchInit_) {
            double seed = fdPitchSeedDeg;
            if (!std::isfinite(seed) || std::abs(seed) > 30.0) {
                seed = state.pitchDegValid && std::isfinite(state.pitchDeg)
                           ? state.pitchDeg
                           : 0.0;
            }
            pitchOutDeg_ = std::clamp(seed, -cfg_.vnavTakeoverMaxPitchDeg,
                                      cfg_.vnavTakeoverMaxPitchDeg);
            pitchInit_ = true;
        }
        targetDeg = std::clamp(targetDeg, -cfg_.vnavTakeoverMaxPitchDeg,
                               cfg_.vnavTakeoverMaxPitchDeg);
        const double maxStep = cfg_.vnavRateLimitDegPerSec * std::max(dtSec, 0.001);
        pitchOutDeg_ += std::clamp(targetDeg - pitchOutDeg_, -maxStep, maxStep);
        pitchOutDeg_ = std::clamp(pitchOutDeg_, -cfg_.vnavTakeoverMaxPitchDeg,
                                  cfg_.vnavTakeoverMaxPitchDeg);
        pitchCommandValid_ = true;
    }

    lvnv::Guidance guidance_;
    lvnv::Config cfg_;
    lvnv::VnavResult result_;

    bool vsInit_ = false;
    double lastVsFpm_ = 0.0;
    double vsAccelFpmPerSec_ = 0.0;

    bool pitchInit_ = false;
    bool pitchCommandValid_ = false;
    double pitchOutDeg_ = 0.0;
};

} // namespace a333
