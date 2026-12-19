#include <cmath>
#include <cstdio>
#include <limits>

#include "flyby_bank.h"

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

double Homing(double course, double track, double xtkRight, double distance = 5.0) {
    return a333::StraightHomingBankDeg(course, track, xtkRight, distance,
                                       1.4, 1.5, 25.0);
}

void TestHomingDirectionAndLimit() {
    Check(Homing(77.5, 77.5, -0.10) > 0.0,
          "aircraft left of course must establish a right intercept");
    Check(Homing(77.5, 77.5, 0.10) < 0.0,
          "aircraft right of course must establish a left intercept");
    Near(Homing(77.5, 77.5, 0.0), 0.0, 1.0e-9,
         "on-course on-track flight must not command bank");
    Near(Homing(77.5, 77.5, -100.0, 0.0), 25.0, 1.0e-9,
         "straight homing must remain inside the bank limit");
}

void TestRolloutEndpointsAndContinuity() {
    const double homing = Homing(77.5, 73.5, -0.075, 10.0);
    Near(a333::FlybyRolloutBankDeg(1.0, 14.5, 16.5, homing, true, 25.0),
         14.5, 1.0e-9, "full feed-forward must preserve the planned bank");
    Near(a333::FlybyRolloutBankDeg(0.0, 14.5, 16.5, homing, true, 25.0),
         homing, 1.0e-9, "zero weight must equal the next straight-leg command");
    Near(a333::FlybyRolloutBankDeg(0.5, 14.5, 16.5, homing, true, 25.0),
         0.5 * 14.5 + 0.5 * homing, 1.0e-9,
         "mid roll-out must continuously blend arc and homing commands");
}

void TestLoggedShallowTurns() {
    // 16.5 deg right turn at t=1604.4: old command = 0.50 * 14.5 = 7.25.
    // CDI +0.075 means left of course, hence xtkRight = -0.075.  The blended
    // command must retain more right bank to finish the turn and remove XTK.
    const double rightHoming = Homing(77.5, 73.5, -0.075, 10.0);
    const double right = a333::FlybyRolloutBankDeg(0.50, 14.5, 16.5, rightHoming,
                                                   true, 25.0);
    Check(right > 7.25 && right <= 25.0,
          "logged right shallow turn must add bounded right roll-out correction");

    // Mirror the geometry: right-of-course XTK must add left correction.
    const double leftHoming = Homing(77.5, 81.5, 0.075, 10.0);
    const double left = a333::FlybyRolloutBankDeg(0.50, -14.5, -16.5, leftHoming,
                                                  true, 25.0);
    Check(left < -7.25 && left >= -25.0,
          "mirrored left shallow turn must add bounded left roll-out correction");
}

void TestInvalidCdiAndOppositeBankProtection() {
    Near(a333::FlybyRolloutBankDeg(0.5, 14.5, 16.5, -25.0, false, 25.0),
         7.25, 1.0e-9, "invalid CDI must retain the old pure feed-forward law");
    Near(a333::FlybyRolloutBankDeg(0.0, 14.5, 16.5, -25.0, false, 25.0),
         0.0, 1.0e-9, "invalid CDI at roll-out end must not use route XTK");

    for (int i = 0; i <= 20; ++i) {
        const double w = i / 20.0;
        const double bank = a333::FlybyRolloutBankDeg(w, 22.0, 16.5, -25.0,
                                                      true, 25.0);
        Check(std::isfinite(bank) && bank >= -25.0 && bank <= 25.0,
              "opposite homing transient must never exceed the bank limit");
    }
    Near(a333::FlybyRolloutBankDeg(0.5, 30.0, 16.5, 30.0, true, 25.0),
         25.0, 1.0e-9, "combined roll-out command must remain bounded");
}

void TestLargeTurnsUseLegacyLaw() {
    const double angles[] = {45.0, 90.0, -45.0, -90.0, 180.0};
    for (double angle : angles) {
        Near(a333::FlybyRolloutBankDeg(0.5, 14.5, angle, -25.0, true, 25.0),
             7.25, 1.0e-9,
             "45 deg and larger turns must exactly retain the legacy command");
        Near(a333::FlybyRolloutBankDeg(0.0, 14.5, angle, -25.0, true, 25.0),
             0.0, 1.0e-9,
             "large-turn roll-out end must ignore outbound CDI homing");
    }
    const double belowGate = a333::FlybyRolloutBankDeg(
        0.5, 14.5, 44.9, -25.0, true, 25.0);
    Near(belowGate, -5.25, 1.0e-9,
         "a shallow turn just below the gate must use the new blend");
    Near(a333::FlybyRolloutBankDeg(
             0.5, 14.5, std::numeric_limits<double>::quiet_NaN(),
             -25.0, true, 25.0),
         7.25, 1.0e-9, "missing turn angle must select the legacy law");
}

} // namespace

int main() {
    TestHomingDirectionAndLimit();
    TestRolloutEndpointsAndContinuity();
    TestLoggedShallowTurns();
    TestInvalidCdiAndOppositeBankProtection();
    TestLargeTurnsUseLegacyLaw();
    if (failures != 0) {
        std::fprintf(stderr, "%d fly-by bank test(s) failed\n", failures);
        return 1;
    }
    std::puts("flyby_bank_test: all tests passed");
    return 0;
}
