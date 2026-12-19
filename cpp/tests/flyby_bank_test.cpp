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

// Arrival turns at low speed must start unloading the bank much earlier than
// the fixed 8 deg knee.  Live 2026-12-19: 90 deg STAR corners at AA143/AA142/
// AA141 were flown with a 22 deg commanded bank (actual up to 25 deg) and the
// track sailed 8 deg past course at 235 kt and up to 28 deg at 140 kt because
// full bank was still commanded when the geometric arc ended.
void TestAdaptiveBigTurnRolloutKnee() {
    const double base = 8.0;
    const double low = a333::AdaptiveBigTurnRolloutKneeDeg(
        base, 22.0, 90.0, 140.0, 2.0);
    const double mid = a333::AdaptiveBigTurnRolloutKneeDeg(
        base, 22.0, 90.0, 235.0, 2.0);
    const double high = a333::AdaptiveBigTurnRolloutKneeDeg(
        base, 22.0, 90.0, 480.0, 2.0);
    Check(low > 25.0 && low < 35.0,
          "140 kt 22 deg bank must look ~30 deg ahead to unload before course");
    Check(mid > low - 15.0 && mid > base && mid < low,
          "235 kt arrival turn needs an intermediate roll-out knee");
    Check(high >= base && high < mid,
          "high-speed corner keeps a small but sufficient roll-out knee");
    Near(a333::AdaptiveBigTurnRolloutKneeDeg(base, -22.0, -90.0, 140.0, 2.0),
         low, 1.0e-9, "left and right turns must size the knee symmetrically");
    Near(a333::AdaptiveBigTurnRolloutKneeDeg(base, 22.8, 90.0, 140.0, 2.0),
         std::max(base, 1.5 * a333::RollOutHeadingDeg(22.8, 140.0, 2.0) + 4.0),
         1.0e-9, "knee must follow the banked-roll-out heading integral");
    Near(a333::AdaptiveBigTurnRolloutKneeDeg(base, 22.0, 45.0, 140.0, 2.0),
         22.5, 1.0e-9, "knee must never exceed half the corner angle");
    Near(a333::AdaptiveBigTurnRolloutKneeDeg(base, 22.0, 30.0, 140.0, 2.0),
         base, 1.0e-9, "shallow turns stay on the previously tuned knee");
    Near(a333::AdaptiveBigTurnRolloutKneeDeg(base, 22.0, 90.0, 0.0, 2.0),
         base, 1.0e-9, "invalid groundspeed must not change the knee");
    Near(a333::AdaptiveBigTurnRolloutKneeDeg(base, std::numeric_limits<double>::quiet_NaN(),
                                             90.0, 140.0, 2.0),
         base, 1.0e-9, "invalid bank must not change the knee");
}

// User requirement 2026-12-19: ordinary fly-by turns must not plan a radius
// below 1 NM.  At 140 kt the scheduled 22 deg bank gives only 0.707 NM and at
// 100 kt only 0.361 NM.  Scaling the radius via the engine's radius factor
// must lift each to exactly 1 NM and leave faster turns untouched.
void TestMinimumFlybyTurnRadiusOneNm() {
    const double bank = 22.0;
    const double f140 =
        a333::FlybyRadiusFactorForMinimumNm(1.0, 140.0, bank);
    Check(f140 > 1.3 && f140 < 1.5,
          "140 kt 22 deg bank is naturally below 1 NM and must be scaled out");
    Near(lvnv::turnRadiusNm(140.0, bank) * f140, 1.0, 1.0e-9,
         "140 kt planned radius after the floor must be exactly 1 NM");
    const double f100 =
        a333::FlybyRadiusFactorForMinimumNm(1.0, 100.0, bank);
    Near(lvnv::turnRadiusNm(100.0, bank) * f100, 1.0, 1.0e-9,
         "100 kt planned radius after the floor must be exactly 1 NM");
    Check(f100 > f140, "slower flight needs a larger radius scale");
    const double f235 =
        a333::FlybyRadiusFactorForMinimumNm(1.0, 235.0, bank);
    Near(f235, 1.0, 1.0e-12,
         "a 235 kt turn whose natural radius exceeds 1 NM must be unchanged");
    Check(lvnv::turnRadiusNm(235.0, bank) > 1.0,
          "235 kt must already be outside the minimum-radius floor");
    const double f480 =
        a333::FlybyRadiusFactorForMinimumNm(1.0, 480.0, bank);
    Near(f480, 1.0, 1.0e-12, "cruise-speed turn geometry must be unchanged");
    Near(a333::FlybyRadiusFactorForMinimumNm(0.0, 100.0, bank), 1.0,
         1.0e-12, "a disabled minimum must leave the radius unchanged");
    Near(a333::FlybyRadiusFactorForMinimumNm(
             std::numeric_limits<double>::quiet_NaN(), 100.0, bank),
         1.0, 1.0e-12, "an invalid minimum must fall back to no scaling");
}

} // namespace

int main() {
    TestHomingDirectionAndLimit();
    TestRolloutEndpointsAndContinuity();
    TestLoggedShallowTurns();
    TestInvalidCdiAndOppositeBankProtection();
    TestLargeTurnsUseLegacyLaw();
    TestAdaptiveBigTurnRolloutKnee();
    TestMinimumFlybyTurnRadiusOneNm();
    if (failures != 0) {
        std::fprintf(stderr, "%d fly-by bank test(s) failed\n", failures);
        return 1;
    }
    std::puts("flyby_bank_test: all tests passed");
    return 0;
}
