// Cross-frame RF completion / FMS sequencing decision.
// Header-only and independent of XPLM so the timing rules can be host-tested.
#pragma once

namespace a333 {

struct RfAdvanceInput {
    bool nearFix = false;
    bool passed = false;
    bool arcBusy = false;
    // guidance's fly-by zone belongs to a SYNTHETIC corner built at the chord
    // end of an RF leg whose radial has already completed (the engine drops RF
    // guidance 1 deg before the radial end).  That zone is not evidence that
    // this arc is still being flown, and treating it as busy froze the leg on
    // the fake corner (live 2026-12-13 R=14.1: 6 s pinned at 22 deg of bank,
    // then 25 deg the opposite way).
    bool syntheticArcBusy = false;
    bool fmsSequenced = false;
    bool ready = false;
    double remainNm = 0.0;
};

struct RfAdvanceDecision {
    bool advance = false;
    bool ready = false;
    bool held = false;
    bool sequenceRelease = false;
};

// An RF arc can finish before the FMS sequences.  Remember that completed state
// instead of requiring "passed" and the one-frame CDI jump to coincide.  Once
// complete, an FMS sequence releases the track even when guidance has already
// started the following fly-by arc (arcBusy).  Without both completion evidence
// and an FMS sequence, the old not-busy / past-fix fallback remains unchanged.
inline RfAdvanceDecision DecideRfAdvance(const RfAdvanceInput& input) {
    RfAdvanceDecision decision;
    const bool busy = input.arcBusy && !input.syntheticArcBusy;
    const bool readyNow = input.nearFix && (input.ready || (input.passed && !busy));
    decision.sequenceRelease = input.nearFix && input.fmsSequenced && readyNow;
    const bool fallback = input.passed && !busy && input.remainNm < -0.3;
    decision.advance = decision.sequenceRelease || fallback;
    decision.ready = readyNow && !decision.advance;
    decision.held = input.passed && !busy && !input.fmsSequenced && !fallback;
    return decision;
}

} // namespace a333
