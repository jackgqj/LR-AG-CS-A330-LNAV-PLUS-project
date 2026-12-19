#pragma once

#include <string>

namespace lvnv {

struct Config {
    // master switches
    bool enabled = true;
    bool enableLnav = true;
    bool enableVnav = true;
    bool enableVnavSmoothing = true;
    // Safety default: the FD-roll bridge is opt-in until it has been flight
    // tested.  The FF757 build observed here reports FD roll 0 in several
    // states; writing a bank correction there can start an unwanted turn.
    bool enableLnavFdRoll = false;

    // ====== LNAV 区（横向，冻结）：从这儿到下面的 VNAV 段 ======
    double lnavGain = 0.65;
    // Boeing course capture: |xtk| beyond lnavXtkBlendNm commands a constant
    // lnavMaxInterceptDeg intercept back to the course line; small offsets
    // home direct to the fix, allowed up to lnavDirectInterceptDeg.
    double lnavMaxInterceptDeg = 30.0;
    double lnavDirectInterceptDeg = 45.0;
    double lnavXtkBlendNm = 2.5;
    // Scales the fly-by arc radius.  1.0 = steady arc at the scheduled fly-by
    // bank, tangent to both legs (the ToLiss geometry: the ND draws exactly
    // this arc and the aircraft flies it).  >1 flies a wider, shallower arc
    // that starts earlier but still rolls out tangent; <1 flies a tighter,
    // steeper arc that starts later.
    double lnavTurnLeadFactor = 1.0;
    // Turn law selector.
    //   0 = legacy feed-forward: on entering the turn zone the FD bank steps
    //       straight to the arc's bank (plus small corrections) and the
    //       course target jumps by atan2(radialErr, 1 NM).
    //   1 = FD-led path turn (ToLiss style): the FD target is a continuous
    //       function of the aircraft's position on the planned path.  The
    //       curvature feed-forward fades in over the first part of the arc
    //       and out over the roll-out window, and track error against the
    //       arc tangent drives the rest, so the FD bar leads the aircraft
    //       and the aircraft follows it (roll timing comes from the path,
    //       not from the moment the turn zone is entered).
    double lnavTurnMode = 1.0;
    // FD-led turn: bank per degree of track error against the arc tangent.
    // 2.5 trims the roll-in lag in ~2 s of arc; 4.0 is no better.  The live
    // cfg is 1.4 since 1.2.86 (segmented entry gain 0.5, see below).
    double lnavTurnFdKTrack = 2.5;
    // FD-led turn: entry segment of the mid-arc track-error gain.  The
    // roll-in lead turns the aircraft before the tangent; using the full gain
    // there commands a reverse bank (S-turn).  The gain stays at this value
    // for the first ~22 % of the arc and blends to lnavTurnFdKTrack by ~44 %.
    double lnavTurnFdKTrackEntry = 0.5;
    // Tight-corner lead bank cap.  A small-radius 90 deg corner cannot roll to
    // the full 22 deg before the tangent; it enters the arc pre-turned and the
    // mid-arc gain then flattens the bank.  When the planned radius is below
    // this threshold and the turn is at least 75 deg, the lead window uses at
    // most the capped bank.  0 disables the cap.
    double lnavTurnFdTightRadiusNm = 1.8;
    double lnavTurnFdTightLeadBankDeg = 12.0;
    // FD-led turn: look-ahead (NM) in atan2(radialErr, L) for the arc tangent
    // target.  2 NM keeps a 0.15 NM radial error at ~4 deg instead of the
    // 8 deg step the 1 NM RF look-ahead produced at zone entry.
    double lnavTurnFdRadialLookaheadNm = 2.0;
    // FD-led turn: seconds before the tangent point at which the turn zone
    // opens and the feed-forward starts to fade in.  The bank must be
    // established when the aircraft reaches the circle.  The FF757 rolls at
    // ~0.2 deg/s per degree of FD lead, so with an 8 deg lead limit the
    // roll-in to 22 deg takes ~14 s: 12 s puts ~12 deg of bank on at the
    // tangent point (3 s: ~1 deg, 0.33 NM outside the arc in the 06:2x flight).
    double lnavTurnFdRollInLeadSec = 12.0;
    // FD-led turn: the FD bar may lead the wings by at most this many degrees
    // (either direction) while the arc owns the bank.  The FF757 autopilot
    // rolls at ~0.2 deg/s per degree of gap; without the limit the FD bar ran
    // 12-15 deg ahead of the roll and pinned itself at the 25 deg limit
    // (2026-12-02).  8 deg gives a steady ~1.6 deg/s roll with the bar just
    // ahead, like ToLiss (5-7 deg).  0 disables the limit.
    double lnavTurnFdMaxLeadDeg = 8.0;
    // FD-led turn: roll-out.  The feed-forward weight follows the turn still
    // to be flown: 1 while more than this many degrees remain, then
    // proportional to the remainder.  Tying the roll-out to the remaining turn
    // (instead of a window in arc degrees sized from the FD slew rate) is what
    // stops the wings levelling before the corner is finished: the FF757
    // unloads at ~1.0-1.2 deg/s, half the FD bar's rate.  8 deg keeps the full
    // arc bank until the outbound course is 8 deg away.  Clamped to half the
    // turn so a shallow corner still carries its full bank.
    double lnavTurnFdRollOutErrDeg = 8.0;
    // FD-led turn: seconds of arc over which the feed-forward fades in.
    double lnavTurnFdRollInSec = 2.0;
    // FD-led turn: AP lag margin (seconds) added to the roll-in time when
    // sizing the base lead, and held at full arc bank before the tangent
    // point so the wings arrive banked.  ~3 s is the FF757 bank lag behind
    // the FD bar.
    double lnavTurnFdRollInLagSec = 3.0;
    // Shallow corners (<= 45 deg) cap the FD roll-in lead at this multiple of
    // the planned tangent distance.  1.0 = lead ends at the tangent; 0 disables
    // the cap (pre-1.2.84 behaviour).  The cap keeps a 30 deg corner from
    // starting the turn two miles early while leaving 90 deg corners untouched
    // (their tangent is longer than the full roll-in lead).
    double lnavTurnShallowLeadFactor = 1.0;
    // EXPERIMENTAL: use the RF ARC closed-loop tangent law on ordinary
    // fly-by arcs.  Look-ahead distance (NM) used by atan2(radialErr, L).
    // 0 disables it and restores the legacy inbound+swept-angle law.
    double lnavFlybyRfLookaheadNm = 1.0;
    double lnavMaxBankDeg = 25.0;
    // Bank assumed when turning a fly-by corner, scheduled towards
    // lnavTurnBankHighDeg as speed rises.  22 deg at every speed is the
    // ToLiss steady bank measured on the TLS A346 (ZSHC HC604 -> HC307, 75 deg
    // left turn at 265 KT GS, 2026-12-02): R ~2.1-2.2 NM, roll starting about
    // 1.5 NM before the fix, 22-25 deg bank.  Keep it below lnavMaxBankDeg
    // (25): the roll-in lag can only be recovered with bank margin, and at
    // 25 the aircraft flies 0.1-0.2 NM outside the planned circle.
    double lnavTurnBankDeg = 22.0;
    double lnavTurnBankLowKts = 180.0;
    double lnavTurnBankHighKts = 260.0;
    double lnavTurnBankHighDeg = 22.0;
    // Hold the previous leg while the FMS has sequenced early (fly-by
    // sequencing happens up to a minute before the fix at high speed).  When
    // false, guidance follows the FMS-active leg immediately (old behaviour).
    bool lnavTurnLatch = true;
    double lnavMaxCourseErrorDeg = 60.0;
    // Degrees of arc completed early before the target course is frozen on the
    // outbound leg, so the autopilot's own capture lag rolls out on course
    // instead of overshooting through it.
    double lnavRolloutLeadDeg = 4.0;
    // RF (constant-radius-to-fix) leg tracking from the CIFP procedure
    // database.  When false, RF legs pass through to the FF757's polygonal
    // approximation like any other complex leg.
    bool lnavRfEnabled = true;
    // Allow a small FD roll nudge on RF arcs only.  The FF757 often leaves
    // override_nav_heading at 0, so the nav target alone cannot hold the
    // published radius; a +/-4 deg roll correction actually bends the path
    // without touching any other leg.
    bool lnavRfFdRoll = true;
    // Force sim/operation/override/override_nav_heading=1 while an RF arc is
    // tracked (heading-direct guidance).  X-Plane's nav controller then flies
    // the plugin's nav_steer target, converted from track to heading with the
    // wind-correction angle and track damping (see lnavTrackDamp*).  The model
    // clears the flag every frame, so it is re-asserted every frame like the
    // 787 reference script; FD roll is skipped while it is live so only one
    // lateral controller commands roll.
    bool lnavRfNavOverride = true;
    // Heading-direct guidance on **all** LNAV legs, not just RF arcs.  The
    // plugin holds override_nav_heading=1 and writes nav_steer as a heading
    // (desired track + wind correction + track damping), so the lateral path is
    // actually flown by this plugin instead of only monitored.  Disable to
    // leave straight legs to the FF757 and keep the override RF-only.
    bool lnavHeadingDirect = true;
    // Force the GPS CDI as the lateral source instead of the parsed route.
    // Useful when the CDU route geometry is suspect (mis-resolved fixes or
    // procedure waypoints): the plugin then tracks the FF757 GPS CDI directly,
    // exactly like its automatic fallback, until the switch is turned off.
    bool lnavForceCdi = false;
    // Automatic fallback to GPS CDI steering when the route is unusable
    // (route temporary loss, sustained CDI/route disagreement, complex leg).
    // The A333 disables it: without a route the aircraft is handed back to the
    // native LNAV instead of chasing the CDI (user request 2026-12-16).
    bool lnavAllowCdiFallback = true;
    // L1-style cross-track term on straight legs (787 reference).  The basic
    // course capture homes at atan(xtk / distance-to-fix), which on a long leg
    // commands only a fraction of a degree and leaves a small steady offset
    // (e.g. 0.15 NM).  This adds the difference to an L1 look-ahead correction
    // (L1 = factor x turn radius, 0.5-8 NM), clamped to +/-4 deg, in
    // heading-direct mode only.  The 1.6 factor puts L1 at the 8 NM cap above
    // ~400 KT, so a 0.15 NM offset commands about 1 deg rather than 1.7 deg.
    // Set 0 to disable.
    double lnavL1Factor = 1.6;
    // Cap on the extra L1 look-ahead correction added to the heading target.
    // 4 deg was too small after a high-speed turn: with a 5-6 NM overshoot the
    // L1 term saturated at 4 deg while the base 30 deg intercept could not
    // close the offset before the next fix.  8 deg keeps the post-turn capture
    // firm without changing the small-offset behaviour (where the term is far
    // below the cap).
    double lnavL1MaxDeg = 8.0;
    // Heading-direct RF command shaping (787 reference): damp = -gain *
    // (actual track - desired track), clamped to +/- max, then converted to a
    // heading with the wind-correction angle.  Suppresses oscillation and
    // wind-induced drift while the nav controller flies the command.
    double lnavTrackDampGain = 0.35;
    double lnavTrackDampMaxDeg = 10.0;
    double lnavMinSpeedKts = 60.0;
    double lnavMinDistanceNm = 0.05;
    double lnavRollGain = 0.25;
    double lnavMaxRollCorrectionDeg = 4.0;
    double lnavRollRateLimitDegPerSec = 3.0;
    double lnavRollSmoothingTauSec = 0.10;
    // Direct bank mode (RNAV1 experiment): write an absolute FD roll target
    // computed from track error and cross-track instead of only a nav_steer
    // heading.  The FF757 AP's own bank limit still applies, but this avoids
    // the heading-direct controller rolling out before the turn is complete.
    bool lnavBankDirect = true;
    double lnavBankKTrack = 1.4;
    double lnavBankKXtk = 0.8;
    // Master switch for cross-track in the CONTROL chain.  0 (default)
    // removes xtk from the desired-course intercept, the L1 look-ahead
    // correction and the bank command; the aircraft then tracks the leg
    // course / RF arc radial correction only.  xtk is still reported in
    // logs, datarefs and RNP/ANP monitoring, and GPS CDI is unaffected.
    // Set 1 to restore the legacy course-capture behaviour for A/B testing.
    double lnavXtkControlEnable = 0.0;
    // Straight-leg course-line convergence using the GPS CDI deviation.
    // Only active while lnavXtkControlEnable is 0 and the FMS course agrees
    // with our leg (<10 deg); arcs and turn zones are excluded in guidance.
    // 0 disables (pure heading hold).  Set 0 if the CDI ever causes a twitch.
    double lnavCdiConvergeEnable = 1.0;
    double lnavCdiConvergeMaxDeg = 8.0;
    // Convergence law.  deg/NM > 0: correction angle = gain * cdiDeviation,
    // independent of the distance to the fix (a fixed e-fold distance of
    // 57.3/gain NM), so a long leg converges as promptly as a short one.
    // 0 restores the 11:25 law atan2(lnavGain * correction / cdiDistance),
    // which only reaches the line at the fix and left 0.2-0.5 NM parallel
    // offsets for 30+ NM on enroute legs (live 2026-11-29 12:4x).
    double lnavCdiConvergeGainDegPerNm = 20.0;
    // Deviation below which the convergence law is switched off.  It used to
    // be a hard 0.05 NM inside GpsCdiConvergeDeg, which is exactly the accuracy
    // the aircraft was asked to hold: at 0.05 NM the law returned 0 and the
    // offset parked there.  With the FMS cdi reading 0-0.03 NM while the true
    // offset was 0.13 NM (live 2026-12-03, 40% of the straight-leg frames),
    // the parking point showed up as 0.1-0.2 NM.  0.015 NM keeps a 0.15 deg
    // bias alive at 0.05 NM so the residual keeps closing.  Lowered again to
    // 0.008 so the last hundredth closes and the status window reads 0.00.
    double lnavCdiConvergeMinNm = 0.008;
    // Arc radial bank feedback.  guidance.cpp already rotates the target
    // course by the radial error, so this is a bounded bank trim on top and it
    // backs off as the error closes.  4/6/4 was too soft to be felt: live
    // 12-04 06:3x on an RF arc, 0.5 NM inside took 30 s to come back and the
    // 0.9 NM entry error took over a minute.  8 deg/NM with damping and a 6 deg
    // ceiling closes the 0.5 NM case in ~27 s; the 1.2.49 overshoot came from
    // 8/8 without the rate term and without the |turnBank| - 0.5 limit that is
    // in ArcRadialBankCorrectionDeg now.  Set gain to 0 for the plain 1.2.48
    // behaviour.
    double lnavBankArcRadialGain = 8.0;
    double lnavBankArcRadialDamp = 8.0;
    double lnavBankArcRadialMaxDeg = 6.0;
    double lnavBankMaxDeg = 25.0;
    // Freeze the direct-bank target briefly when the guidance leg changes.
    // The newly re-measured cross-track can otherwise flip the command sign
    // for a frame and roll the aircraft the wrong way.  0 disables.
    // A short hold smooths the leg-change / ff-drop transient.  The
    // arcguard fall-back keeps the command in the planned turn direction
    // while still on the arc; this covers the switch to the next leg.
    double lnavBankLegHoldSec = 0.2;
    // Optional post-arc cross-track gate.  Disabled: the leg-change
    // opposite-bank command came from the 25 deg INTERCEPT angle on
    // desiredCourse, not from the bank's xtk term, so suppressing xtk in
    // ComputeBankTarget could not stop it.  The real cause was over-turn,
    // fixed by the roll-out clamp in FlybyArcDesiredTrueDeg.  Kept (0 = off)
    // so the experiment can be re-enabled from cfg without rebuilding.
    double lnavBankPostArcXtkSuppressSec = 0.0;
    // FD roll-target slew limit.  3 deg/s is the roll rate observed on the
    // TLS A346 (0 -> 22 deg in ~8 s): the FD bar moves first and the
    // aircraft follows it, instead of the target stepping to full bank.
    double lnavBankRateDegPerSec = 3.0;
    // Small deadband/low-pass on the direct-bank command.  Track and
    // cross-track are instantaneous values, so turbulence otherwise feeds
    // straight into the bank target.
    double lnavBankDeadbandDeg = 0.5;
    double lnavBankDeadbandNm = 0.02;
    double lnavBankFilterTauSec = 0.08;
    // Mild track-rate damping: oppose a developing turn rate so a large
    // capture does not keep 25 deg of bank past the course.
    double lnavBankTrackRateDamp = 0.5;

    // Rudder turn coordination (ruddercoord).  Opt-in, DEFAULT OFF: an additive
    // bias on sim/cockpit2/controls/rudder_trim that drives sideslip beta to ~0
    // during LNAV turns so the ND track-prediction line hugs the magenta arc.
    // No override flags are set, so the FF757 AP roll/pitch, the yaw damper and
    // the VNAV pitch-authority guard are untouched.  Command = kBank*bank +
    // kBeta*beta + kRoll*rollRate (right bank/slip/roll -> right rudder),
    // deadbanded, clamped to +/-max and slew-limited.  Trim is a ratio [-1,1].
    bool enableRudderCoord = false;
    double rudderCoordMax = 0.25;
    double rudderCoordSlewPerSec = 0.4;
    double rudderCoordKBank = 0.006;
    double rudderCoordKBeta = 0.03;
    double rudderCoordKRoll = 0.012;
    // Arc-tracking assist (arcrudder): additive trim bias helping the bank
    // hold the planned fly-by circle - rudder into the turn when outside
    // (radial error > 0), out of it when inside, faded by the feed-forward
    // weight and deadbanded at 0.05 NM.  Trim ratio units.
    double rudderCoordArcK = 0.25;
    double rudderCoordArcMax = 0.08;

    // RNP / ANP monitoring (Boeing 777 FMC logic).  RNP is the 95% lateral
    // accuracy requirement of the flight phase; ANP is the 95% estimate of
    // the actual navigation performance.  When ANP exceeds RNP the FMC raises
    // "NAV UNABLE RNP"; the plugin mirrors that in the status window and log.
    bool rnpEnabled = true;
    // 0 = automatic by flight phase: enroute 2.0 NM, terminal 1.0 NM within
    // 30 NM of the destination, approach 0.3 NM on the final segment.
    double rnpNm = 0.0;

    // ====== VNAV 区（纵向，唯一该改的地方）：从这儿到文件末尾 ======
    // 1.2 deg of FD pitch per 1000 fpm of VS error is about 85% of the
    // physical inverse model at 400 KT (1 deg ~ 707 fpm), so the old 0.8
    // gain felt slow: a 945 fpm error commanded only 0.75 deg (~450 fpm).
    double vnavVsGain = 1.20;
    double vnavAccelGain = 0.0015;
    double vnavMaxCorrectionDeg = 2.5;
    double vnavRateLimitDegPerSec = 3.0;
    double vnavSmoothingTauSec = 0.10;
    double vnavMaxVsFpm = 4000.0;
    double vnavMinDistanceNm = 0.30;
    double vnavMaxAltDeltaFt = 50000.0;
    // VNAV SPD holds speed with pitch; injecting a path correction there
    // breaks the speed loop.  Opt in only for flight testing.
    bool vnavAugmentSpeedMode = false;
    // Respect the MCP selected altitude as a climb ceiling / descent floor.
    bool vnavRespectSelectedAlt = true;
    // Plugin pitch priority during a valid descent path.  The FF757's own
    // VNAV and the plugin both write the FD pitch dataref, so without a latch
    // they alternate ("夺权").  With this enabled the plugin holds pitch
    // authority for as long as its vertical path is valid and only releases
    // after ~2 s of inactivity.  Set 0 to give the FF757 priority again.
    bool vnavPriority = true;
    // VNAV speed-limit handling.  When true, the plugin searches ahead for
    // waypoints with a hard speed constraint ("250/10000 ft" or a DECEL fix)
    // and computes the deceleration lead distance (1 NM per 10 KT slowdown,
    // matching the 777 FMS rule).  The pitch path is then softened so the
    // aircraft reaches the constraint at the published speed instead of
    // having to brake hard at the fix.  The 10000 ft hard restriction
    // (250 KT) is also enforced automatically even when the CDU does not
    // list a constraint, matching FAR 91.117.
    bool vnavSpeedLimitsEnabled = true;
    // Deceleration lead: NM per 10 KT of slowdown.  777 uses 1.0; a heavier
    // bird may want a bit more (e.g. 1.1).  0 disables the lead, which forces
    // the speed to be met exactly at the fix.
    double vnavSpeedDecelFactorNmPer10Kt = 1.0;
    // 250 KT restriction ceiling below 10000 ft.  0 disables auto-enforcement;
    // otherwise the limit is applied to every waypoint below this altitude.
    double vnavHard250BelowFt = 10000.0;

    // Zibo/777-style vertical profile (opt-in).  Instead of chasing the next
    // altitude constraint with a single chord, build one continuous idle
    // descent path backwards from the last constraint, with every constraint
    // becoming a breakpoint and an E/D at the bottom.  Pitch follows the local
    // path gradient plus a deviation term, which is what the real FMC does in
    // VNAV PTH.  Legacy target logic is untouched and is used when this is off
    // or the profile is not usable (climb, no constraints, implausible path).
    bool vnavPathProfile = false;
    // Nominal idle descent angle used between constraints.
    double vnavPathAngleDeg = 3.0;
    // Extra fpm per foot of path deviation (- above path, + below path).
    double vnavPathDevGain = 0.6;
    // Path re-capture time constant: ROD_cmd = ROD_path + (h_actual -
    // h_path) / tau.  tau = 1.5 min matches the B757 model in
    // b757_vnav_descent.py.  The legacy gain is used only if tau <= 0.
    double vnavPathTauMin = 1.5;

    // Full-DES takeover, on by default since 1.2.63.  When enabled the plugin
    // owns the pitch axis for the whole VNAV PTH descent using an absolute
    // pitch command computed from the continuous profile's required VS via the
    // physical inverse model (deg ~= VS / (1.767 * GS)), instead of the legacy
    // frozen-baseline +/-2.5 deg augmenter.  Follow/hold only: it engages once
    // the aircraft is descending (vs < -200 fpm) and never initiates a descent
    // from cruise level.  VNAV SPD segments still pass through to the FF757.
    // Forces the continuous profile backbone even when vnavPathProfile is off.
    // Set 0 to restore the legacy augmenter without swapping the binary.
    bool vnavDesTakeover = true;
    // Takeover VS-error proportional feedback gain (inverse-model units).
    double vnavTakeoverKp = 0.6;
    // Takeover acceleration damping (seconds).
    double vnavTakeoverKdSec = 1.0;
    // Takeover level-flight pitch bias online estimator low-pass tau (seconds).
    double vnavTakeoverBiasTauSec = 20.0;
    // Takeover absolute pitch soft clamp (deg).
    double vnavTakeoverMaxPitchDeg = 12.0;
    // Use the measured angle of attack for the takeover feed-forward
    // (theta = gamma + alpha) instead of the frozen level-flight bias.  The
    // bias is learned in level flight and held through the descent; at a
    // different altitude/speed the real alpha moves by ~1 deg, which is ~800 fpm
    // of model error.  Set 0 to fly the old bias-based law without swapping the
    // binary (A/B on the same leg).
    bool vnavTakeoverAlphaFf = true;
    // Takeover VS-error integral gain, deg of pitch per fpm per second.  This is
    // what removes the residual VS offset a P-only loop cannot: at 4e-5 a
    // 600 fpm error trims 1 deg of pitch in ~42 s.  0 disables the integrator.
    double vnavTakeoverKi = 4.0e-5;
    // Takeover integral clamp (deg of pitch, symmetric).
    double vnavTakeoverIntegralMaxDeg = 2.0;

    // Route cache
    // 0 disables the periodic timer; the default trigger is a visible LEGS
    // page content change (once per change).
    double cduRescanIntervalSec = 0.0;
    // Periodic rescans are opt-in.  The default trigger is a visible page
    // content change; this flag must be set for cduRescanIntervalSec to apply.
    bool cduPeriodicRescan = false;
    // EXEC-only scanning: wait for the CDU to show ACT RTE (MOD -> ACT) and
    // scan once.  Default false: scan once whenever the page content changes.
    bool cduScanOnExecOnly = false;

    // CIFP departure procedure overlay.  When enabled, the active SID is
    // detected by matching the route's first fixes against the airport's CIFP
    // SIDs; the procedure prefix (including RF arcs) is merged ahead of the
    // FMS route at the last common fix.  Disable to use the raw FMS/CDU route.
    bool cifpProcedureRoute = true;

    // FF757 mode codes.  These are undocumented enum values; the defaults
    // match the order of the labels in the FF757 avionics binary.
    // Values observed in the FF757 v2 build: AP CMD=1, LNAV roll mode=2,
    // VNAV pitch modes 0, 5 and 6.  The pitch enum only says "VNAV engaged";
    // the SPD/PTH split comes from vnav_phase (0-2 = climb/SPD, 3+ = path)
    // and actual vertical speed.  -1 disables a slot if a build reports a
    // different value.
    int lnavRollMode = 2;
    int vnavPitchModeA = 0;
    int vnavPitchModeB = 6;
    int vnavPitchModeC = 5;
    int apCmdMode = 1;
    bool lnavWideMode = false;  // treat every non-zero roll mode as LNAV
    bool forceLnav = false;
    bool forceVnav = false;

    // diagnostics
    bool debug = false;

    bool load(const std::string& path);
    bool save(const std::string& path) const;
    void clampValues();
};

} // namespace lvnv
