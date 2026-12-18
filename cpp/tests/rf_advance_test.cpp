#include <cstdio>

#include "rf_advance.h"

namespace {

using a333::DecideRfAdvance;
using a333::RfAdvanceInput;

int failures = 0;

void Check(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

void TestLoggedLs614CrossFrameSequence() {
    // t=555.3: LS614 RF is complete, but the FMS has not sequenced yet.
    RfAdvanceInput input;
    input.nearFix = true;
    input.passed = true;
    input.remainNm = 0.0;
    auto decision = DecideRfAdvance(input);
    Check(!decision.advance && decision.held && decision.ready,
          "completed RF must latch while waiting for the FMS");
    input.ready = decision.ready;

    // The one-frame arcFinished / passed evidence may disappear while waiting.
    input.passed = false;
    input.remainNm = 0.05;
    decision = DecideRfAdvance(input);
    Check(!decision.advance && decision.ready,
          "RF completion must survive after the original pass pulse");

    // t=569.x: guidance can already be busy with the following fly-by when the
    // FMS distance jumps from LS614 (0.10 NM) to LS819 (6.12 NM).
    input.arcBusy = true;
    input.fmsSequenced = true;
    decision = DecideRfAdvance(input);
    Check(decision.advance && decision.sequenceRelease && !decision.ready,
          "latched RF must advance on FMS sequence despite the next fly-by arc");
}

void TestImmediateSequenceStillWorks() {
    RfAdvanceInput input;
    input.nearFix = true;
    input.passed = true;
    input.fmsSequenced = true;
    const auto decision = DecideRfAdvance(input);
    Check(decision.advance && decision.sequenceRelease && !decision.ready,
          "same-frame RF completion and FMS sequence must still advance");
}

void TestBusyArcWithoutCompletionIsNotDropped() {
    RfAdvanceInput input;
    input.nearFix = true;
    input.passed = true;
    input.arcBusy = true;
    input.fmsSequenced = true;
    const auto decision = DecideRfAdvance(input);
    Check(!decision.advance && !decision.ready,
          "an FMS jump alone must not drop an RF arc with no completion evidence");
}

void TestNoSequenceKeepsWaitingWhileNextArcIsBusy() {
    RfAdvanceInput input;
    input.nearFix = true;
    input.ready = true;
    input.arcBusy = true;
    input.remainNm = -0.5;
    const auto decision = DecideRfAdvance(input);
    Check(!decision.advance && decision.ready,
          "next-arc activity must not trigger the no-sequence fallback");
}

void TestPastFixFallbackIsUnchanged() {
    RfAdvanceInput input;
    input.nearFix = true;
    input.passed = true;
    input.remainNm = -0.31;
    const auto decision = DecideRfAdvance(input);
    Check(decision.advance && !decision.sequenceRelease && !decision.ready,
          "not-busy RF may still use the 0.3 NM past-fix fallback");
}

void TestNearFixGuardAndMissingCompletion() {
    RfAdvanceInput input;
    input.ready = true;
    input.fmsSequenced = true;
    auto decision = DecideRfAdvance(input);
    Check(!decision.advance && !decision.ready,
          "stale RF completion must clear outside the near-fix guard");

    input.nearFix = true;
    input.ready = false;
    decision = DecideRfAdvance(input);
    Check(!decision.advance && !decision.ready,
          "FMS sequence without passed or latched completion must not advance");
}

void TestSyntheticCornerDoesNotBlockTheArc() {
    // 2026-12-13 t=699.5: the R=14.1 arc dropped out of RF guidance 1 deg
    // before its radial end (0.246 NM, ~2.4 s at 363 kt) and the engine built a
    // fake fly-by at the leg's chord end.  That zone must not count as "this
    // arc is still being flown", or the leg stays pinned on the fake corner.
    RfAdvanceInput input;
    input.nearFix = true;
    input.passed = true;
    input.arcBusy = true;
    input.syntheticArcBusy = true;
    auto decision = DecideRfAdvance(input);
    Check(!decision.advance && decision.ready && decision.held,
          "a synthetic corner must not block the RF completion latch");
    input.ready = decision.ready;
    input.fmsSequenced = true;
    decision = DecideRfAdvance(input);
    Check(decision.advance && decision.sequenceRelease && !decision.ready,
          "the FMS sequence must release the arc despite the synthetic corner");
}

void TestSyntheticCornerInventsNoCompletion() {
    RfAdvanceInput input;
    input.nearFix = true;
    input.arcBusy = true;
    input.syntheticArcBusy = true;
    input.fmsSequenced = true;
    const auto decision = DecideRfAdvance(input);
    Check(!decision.advance && !decision.ready,
          "ignoring a synthetic corner must not invent completion evidence");
}

void TestSyntheticCornerKeepsPastFixFallback() {
    RfAdvanceInput input;
    input.nearFix = true;
    input.passed = true;
    input.arcBusy = true;
    input.syntheticArcBusy = true;
    input.remainNm = -0.31;
    const auto decision = DecideRfAdvance(input);
    Check(decision.advance && !decision.sequenceRelease && !decision.ready,
          "an arc flown past its fix must still advance through a fake corner");
}

} // namespace

int main() {
    TestLoggedLs614CrossFrameSequence();
    TestImmediateSequenceStillWorks();
    TestBusyArcWithoutCompletionIsNotDropped();
    TestNoSequenceKeepsWaitingWhileNextArcIsBusy();
    TestPastFixFallbackIsUnchanged();
    TestNearFixGuardAndMissingCompletion();
    TestSyntheticCornerDoesNotBlockTheArc();
    TestSyntheticCornerInventsNoCompletion();
    TestSyntheticCornerKeepsPastFixFallback();
    if (failures != 0) {
        std::fprintf(stderr, "%d RF advance checks failed\n", failures);
        return 1;
    }
    std::puts("rf_advance_test: PASS");
    return 0;
}
