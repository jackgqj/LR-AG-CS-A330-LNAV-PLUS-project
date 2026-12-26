#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "rf_bank.h"

namespace {

int failures = 0;

void Check(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

void Near(double actual, double expected, double tolerance, const char* message) {
    if (!(std::abs(actual - expected) <= tolerance)) {
        std::fprintf(stderr, "FAIL: %s (actual %.6f expected %.6f)\n",
                     message, actual, expected);
        ++failures;
    }
}

struct FlightFrame {
    double desired;
    double track;
    double nominalBank;
    double radialErr;
};

lvnv::LnavResult LeftArcFrame(const FlightFrame& f) {
    lvnv::LnavResult l;
    l.active = true;
    l.source = "RF ARC";
    l.turnBankValid = true;
    l.turnBankDeg = f.nominalBank;
    l.turnRadialErrNm = f.radialErr;
    l.desiredCourseMagDeg = f.desired;
    const double radialCorrection = lvnv::rad2deg(std::atan2(f.radialErr, 1.0));
    // Left RF: desired = tangent - radialCorrection.
    l.arcTangentMagDeg = lvnv::normalize360(f.desired + radialCorrection);
    l.arcTangentValid = true;
    return l;
}

void TestLoggedInsideCapture() {
    // Actual 0.4.8 LS803->LS602 samples.  Each one had an inside radial error,
    // but the old direction gate selected a fallback which returned only the
    // nominal left bank.  The corrected law must steer right, towards the
    // rotated RF target, with a modest bounded command rather than full bank.
    const std::vector<FlightFrame> frames = {
        {272.5, 256.9, -4.5, -0.06},
        {264.1, 249.1, -4.5, -0.12},
        {249.7, 231.3, -5.6, -0.51},
        {243.2, 223.7, -6.1, -0.69},
    };
    a333::RfBankRuntime runtime;
    const a333::RfBankTuning tuning;
    for (size_t i = 0; i < frames.size(); ++i) {
        const auto& f = frames[i];
        a333::RfBankDebug debug;
        const double bank = a333::RfBankTargetDeg(
            LeftArcFrame(f), f.track, 1.4, 25.0, 0.1, tuning, runtime, &debug);
        if (i == 0) {
            Check(!debug.feedForwardUsed,
                  "logged entry transient should exercise the rejected-FF path");
        }
        Check(bank > 0.0 && bank <= 25.0,
              "inside capture must reverse the shallow nominal left bank safely");
        Near(debug.radialTrimDeg, 0.0, 1.0e-9,
             "inside left arc must not add opposing generic radial trim");
    }
}

void TestOutsideAndHealthyArc() {
    const a333::RfBankTuning tuning;
    a333::RfBankRuntime runtime;
    a333::RfBankDebug debug;

    auto outside = LeftArcFrame({230.0, 255.0, -8.0, 0.5});
    // tangent = desired + atan(0.5) = 256.565; gate error opposes left bank.
    const double outsideBank = a333::RfBankTargetDeg(
        outside, 255.0, 1.4, 25.0, 0.1, tuning, runtime, &debug);
    Check(outsideBank < -8.0 && outsideBank >= -25.0,
          "outside left arc should add bounded left capture bank");
    Check(debug.outsideCircle && debug.radialTrimDeg < 0.0,
          "outside radial correction should retain the planned turn sign");

    runtime.reset();
    auto healthy = LeftArcFrame({250.0, 250.0, -8.0, 0.0});
    const double healthyBank = a333::RfBankTargetDeg(
        healthy, 250.0, 1.4, 25.0, 0.1, tuning, runtime, &debug);
    Near(healthyBank, -8.0, 1.0e-9,
         "on-radius on-tangent arc should keep nominal bank");
    Check(debug.feedForwardUsed, "healthy arc should retain feed-forward");

    runtime.reset();
    auto inside = LeftArcFrame({270.0, 250.0, -6.0, -0.36});
    // Tangent is 250, so the direction gate stays healthy.  Only the rotated
    // target should command the widening correction; generic radial trim must
    // not add another left-bank term against it.
    const double insideBank = a333::RfBankTargetDeg(
        inside, 250.0, 1.4, 25.0, 0.1, tuning, runtime, &debug);
    Check(debug.feedForwardUsed, "inside test should keep feed-forward enabled");
    Near(insideBank, 22.0, 1.0e-9,
         "large inside capture should use full configured track gain");
}

void TestClosedLoopRadialConvergence() {
    // Flat-earth host model of the logged short LEFT RF entry.  It deliberately
    // starts with the previous DIR leg's -18 deg bank and 256.9 deg track.  No
// X-Plane or external code is involved: polar kinematics + a 3 deg/s bank plant.
    constexpr double radiusNm = 4.7;
    constexpr double gsKts = 159.0;  // S log gs=82 is m/s; guidance uses knots.
    constexpr double dt = 0.1;
    const double nominalBank = -lvnv::rad2deg(std::atan2(
        std::pow(gsKts * 1852.0 / 3600.0, 2.0),
        9.80665 * radiusNm * 1852.0));
    double radius = radiusNm - 0.06;
    double radialDeg = 0.0;
    double trackDeg = 256.9;
    double bankDeg = -18.0;
    double maxAbsRadial = std::abs(radius - radiusNm);
    a333::RfBankRuntime runtime;
    const a333::RfBankTuning tuning;

    for (int i = 0; i < 1800; ++i) {
        const double radialErr = radius - radiusNm;
        const double tangent = lvnv::normalize360(radialDeg - 90.0);
        const double correction = lvnv::clampd(
            lvnv::rad2deg(std::atan2(radialErr, 1.0)), -30.0, 30.0);
        lvnv::LnavResult l;
        l.active = true;
        l.source = "RF ARC";
        l.turnBankValid = true;
        l.turnBankDeg = nominalBank;
        l.turnRadialErrNm = radialErr;
        l.arcTangentValid = true;
        l.arcTangentMagDeg = tangent;
        l.desiredCourseMagDeg = lvnv::normalize360(tangent - correction);
        const double command = a333::RfBankTargetDeg(
            l, trackDeg, 1.4, 25.0, dt, tuning, runtime);
        bankDeg += lvnv::clampd(command - bankDeg, -3.0 * dt, 3.0 * dt);

        const double gsNmPerSec = gsKts / 3600.0;
        const double trackMinusTangent =
            lvnv::deg2rad(lvnv::normalize180(trackDeg - tangent));
        radius += gsNmPerSec * std::sin(trackMinusTangent) * dt;
        // Aviation bearings increase clockwise.  A LEFT tangent is radial-90,
        // so flying that tangent makes the radial bearing DECREASE.
        radialDeg = lvnv::normalize360(radialDeg - lvnv::rad2deg(
            gsNmPerSec / std::max(radius, 0.1) *
            std::cos(trackMinusTangent) * dt));
        const double turnRateDegPerSec = lvnv::rad2deg(
            9.80665 * std::tan(lvnv::deg2rad(bankDeg)) /
            (gsKts * 1852.0 / 3600.0));
        trackDeg = lvnv::normalize360(trackDeg + turnRateDegPerSec * dt);
        maxAbsRadial = std::max(maxAbsRadial, std::abs(radius - radiusNm));
    }
    Check(std::abs(radius - radiusNm) < 0.02,
          "closed-loop RF simulation should converge inside 0.02 NM");
    Check(maxAbsRadial < 0.35,
          "closed-loop RF simulation should arrest the logged radial divergence");
    if (std::abs(radius - radiusNm) >= 0.02 || maxAbsRadial >= 0.35) {
        std::fprintf(stderr, "RF simulation final radial %.6f, peak %.6f\n",
                     radius - radiusNm, maxAbsRadial);
    }
}

void TestExitBridge() {
    const a333::RfArcIdentity ls602{"LS602", 3.0, "LS606"};
    Check(a333::RfExitBridgeActive("ROUTE", true, true, ls602, ls602),
          "same tracked arc should bridge an RF dropout");
    Check(!a333::RfExitBridgeActive("RF ARC", true, true, ls602, ls602),
          "active RF guidance must retain priority over the bridge");
    Check(!a333::RfExitBridgeActive("ROUTE", true, true, ls602,
                                    a333::RfArcIdentity{"LS606", 3.0, "LS610"}),
          "FMS leg advance must release the bridge");
    Check(!a333::RfExitBridgeActive("ROUTE", true, false, ls602, ls602),
          "a non-arc tracked leg must not inherit the bridge");

    // 2026-12-13 t=705.7: the very same LS819 arc was renumbered leg=47 -> 1 -> 7
    // by a book rescan.  Row indices are not an identity, so the bridge has to
    // survive that (the old key dropped it and the synthetic fly-by then
    // commanded 25 deg of opposite bank).
    const a333::RfArcIdentity ls819{"LS819", 14.0, "LS821"};
    Check(a333::RfExitBridgeActive("ROUTE", true, true, ls819, ls819),
          "a book rescan that renumbers rows must not release the bridge");
    Check(!a333::RfExitBridgeActive("ROUTE", true, true, ls819,
                                    a333::RfArcIdentity{"LS819", 12.0, "LS821"}),
          "a different radius at the same fix is a different physical arc");
    Check(!a333::RfExitBridgeActive("ROUTE", true, true, ls819,
                                    a333::RfArcIdentity{"LS819", 14.0, "LS985"}),
          "a different successor separates two occurrences of the same exit fix");
    Check(a333::RfExitBridgeActive("ROUTE", true, true, ls819,
                                   a333::RfArcIdentity{"LS819", 14.0, ""}),
          "a book tail that is not scanned yet must not release a live arc");
    Check(!a333::RfExitBridgeActive("ROUTE", true, true, a333::RfArcIdentity{},
                                    ls819),
          "an empty remembered identity must never bridge");

    Near(a333::RfExitBridgeBankDeg(290.4, 222.0, 1.4), 10.0, 1.0e-9,
         "large post-RF course error must be capped instead of commanding 25 deg");
    Near(a333::RfExitBridgeBankDeg(290.4, 290.4, 1.4), 0.0, 1.0e-9,
         "aligned exit tangent should command wings level");
    Near(a333::RfExitBridgeBankDeg(245.0, 250.0, 1.4), -2.1, 1.0e-9,
         "exit bridge should preserve normal course-error direction");

    // Chained same-direction arcs: the bridge follows the arc's own tangent
    // with the normal track gain instead of freezing the exit tangent.
    Near(a333::RfExitBridgeRefCourseMagDeg(290.4, 300.0, false), 290.4, 1.0e-9,
         "a frozen exit tangent must stay the reference by default");
    Near(a333::RfExitBridgeRefCourseMagDeg(290.4, 300.0, true), 300.0, 1.0e-9,
         "following the arc must use the live tangent");
    Near(a333::RfExitBridgeBankDeg(300.0, 290.0, 1.4, 10.0, false), 4.2, 1.0e-9,
         "a frozen exit tangent keeps the soft 0.3 gain");
    Near(a333::RfExitBridgeBankDeg(300.0, 290.0, 1.4, 10.0, true), 10.0, 1.0e-9,
         "following a live arc tangent uses the full track gain, still capped");
}

} // namespace

int main() {
    TestLoggedInsideCapture();
    TestOutsideAndHealthyArc();
    TestClosedLoopRadialConvergence();
    TestExitBridge();
    if (failures != 0) {
        std::fprintf(stderr, "%d RF bank regression checks failed\n", failures);
        return 1;
    }
    std::puts("RF bank regression checks passed");
    return 0;
}
