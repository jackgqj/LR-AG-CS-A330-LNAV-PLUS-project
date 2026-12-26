#include <cstdio>
#include <string>
#include <vector>

#include "route_book_merge.h"

namespace {

using a333::ApplyRouteBookMerge;
using a333::FindRouteWaypoint;
using a333::PlanRouteBookMerge;
using a333::RouteBookMergeAction;
using a333::RouteBookMergePlan;

struct Row {
    bool leg = false;
    std::string ident;
};

int failures = 0;

void Check(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

Row Wpt(const char* ident) {
    Row row;
    row.ident = ident;
    return row;
}

Row Leg() {
    Row row;
    row.leg = true;
    return row;
}

std::string NextFix(const std::vector<Row>& rows, const std::string& fix,
                    bool lastOccurrence = false) {
    int wptRow = -1;
    for (int i = 0; i < static_cast<int>(rows.size()); ++i) {
        if (!rows[i].leg && rows[i].ident == fix) {
            wptRow = i;
            if (!lastOccurrence) break;
        }
    }
    if (wptRow < 0) return std::string();
    int legRow = -1;
    for (int i = wptRow + 1; i < static_cast<int>(rows.size()); ++i) {
        if (rows[i].leg) {
            legRow = i;
            break;
        }
    }
    if (legRow < 0) return std::string();
    for (int i = legRow + 1; i < static_cast<int>(rows.size()); ++i) {
        if (!rows[i].leg) return rows[i].ident;
    }
    return std::string();
}

std::vector<Row> LoggedOldBook(bool missingUu614 = false) {
    std::vector<Row> rows = {
        Wpt("NONOV"), Leg(), Wpt("CZH"),   Leg(), Wpt("UU901"),
        Leg(),        Wpt("UU903"), Leg(), Leg(), Wpt("UU905"),
        Leg(),        Wpt("HLC"),   Leg(), Wpt("UU905"), Leg(),
        Wpt("UU615"), Leg(),
    };
    if (!missingUu614) {
        rows.push_back(Wpt("UU614"));
        rows.push_back(Leg());
    }
    // Keep the logged 57-row size in both variants.  The missing-downstream
    // variant reproduces the 0.6.5 non-subset path without inventing a fix.
    const int fillCount = missingUu614 ? 19 : 18;
    for (int i = 0; i < fillCount; ++i) {
        rows.push_back(Leg());
        rows.push_back(Wpt(("FILL" + std::to_string(i)).c_str()));
    }
    rows.push_back(Leg());
    rows.push_back(Wpt("UU905"));  // repeated old-book tail, row 56
    return rows;
}

std::vector<Row> LoggedOnePageBook() {
    return {
        Wpt("UU903"), Leg(), Wpt("HLC"),   Leg(), Wpt("UU905"),
        Leg(),        Wpt("UU615"), Leg(), Wpt("UU614"),
    };
}

std::vector<Row> LoggedOldTwelveRowBook() {
    // The 19:01 log does not dump the old rows, but oldCut=11 and newCut=6
    // identify the common tail as UU615.  The old book had already lost the
    // usable HLC -> UU905 region; the new page must be allowed to restore it.
    return {
        Leg(), Wpt("CZH"),   Leg(), Wpt("UU901"), Leg(), Wpt("UU903"),
        Leg(), Wpt("UU905"), Leg(), Wpt("UU905"), Leg(), Wpt("UU615"),
    };
}

std::vector<Row> LoggedFull54RowBook() {
    std::vector<Row> rows = {
        Wpt("UU901"), Leg(), Wpt("UU903"), Leg(), Wpt("HLC"), Leg(),
        Wpt("UU905"), Leg(), Wpt("UU615"), Leg(), Wpt("UU614"), Leg(), Leg(),
    };
    for (int i = 0; i < 20; ++i) {
        rows.push_back(Wpt(("DOWN" + std::to_string(i)).c_str()));
        rows.push_back(Leg());
    }
    rows.push_back(Wpt("UU615"));  // repeated final occurrence, row 53
    return rows;
}

void TestHlcSubsetCannotDropUu905() {
    const std::vector<Row> oldRows = LoggedOldBook();
    const std::vector<Row> newRows = LoggedOnePageBook();
    Check(oldRows.size() == 57 && newRows.size() == 9,
          "the regression fixture must match the logged 57 + 9 row counts");

    // Reproduce the logged 57 + 9 -> 14 splice: retain old rows before the
    // first UU905, then join the new page from its UU905.  The active HLC
    // region is in the discarded old middle, so stale next-leg state can no
    // longer advance through HLC -> UU905 and instead selects UU615.
    RouteBookMergePlan legacy;
    legacy.action = RouteBookMergeAction::Extend;
    legacy.oldCut = 9;
    legacy.newCut = 4;
    const std::vector<Row> broken =
        ApplyRouteBookMerge(oldRows, newRows, legacy);
    Check(broken.size() == 14,
          "the legacy fixture must reproduce the logged 14-row corruption");
    Check(FindRouteWaypoint(broken, "HLC") < 0,
          "the legacy splice must discard the active HLC region");

    const RouteBookMergePlan plan =
        PlanRouteBookMerge(oldRows, newRows, "UU903");
    const std::vector<Row> fixed = ApplyRouteBookMerge(oldRows, newRows, plan);
    Check(plan.action == RouteBookMergeAction::KeepOld,
          "a one-page subset must not enter merge extend");
    Check(fixed.size() == 57 && NextFix(fixed, "HLC") == "UU905",
          "the retained book must keep HLC -> UU905 -> UU615");
    Check(NextFix(fixed, "UU615") == "UU614",
          "the retained downstream leg must remain intact");
}

void TestNonSubsetOnePageRestoresHlcWithoutTruncating() {
    const std::vector<Row> oldRows = LoggedOldBook(true);
    const std::vector<Row> newRows = LoggedOnePageBook();
    Check(oldRows.size() == 57 && !a333::RouteBookIsSubset(oldRows, newRows),
          "the live 0.6.5 fixture must enter the non-subset merge path");

    RouteBookMergePlan legacy;
    legacy.action = RouteBookMergeAction::Extend;
    legacy.oldCut = 9;
    legacy.newCut = 4;
    const std::vector<Row> broken =
        ApplyRouteBookMerge(oldRows, newRows, legacy);
    Check(broken.size() == 14 && FindRouteWaypoint(broken, "HLC") < 0,
          "the first-occurrence splice must reproduce 0.6.5's 57 + 9 -> 14 loss");

    const RouteBookMergePlan plan =
        PlanRouteBookMerge(oldRows, newRows, "UU903");
    const std::vector<Row> fixed = ApplyRouteBookMerge(oldRows, newRows, plan);
    Check(plan.action == RouteBookMergeAction::UseNew,
          "a usable active capture must not be truncated by a later old-book tail");
    Check(fixed.size() == 9 && NextFix(fixed, "HLC") == "UU905" &&
              NextFix(fixed, "UU615") == "UU614",
          "the repaired book must restore HLC -> UU905 -> UU615 -> UU614");
}

void TestLiveTwelvePlusNineUsesCompleteActivePage() {
    const std::vector<Row> oldRows = LoggedOldTwelveRowBook();
    const std::vector<Row> newRows = LoggedOnePageBook();
    Check(a333::LastRouteWaypoint(oldRows) == "UU615" && newRows[6].ident == "UU615",
          "the 19:01 fixture must identify UU615 as the logged common tail");

    RouteBookMergePlan legacy;
    legacy.action = RouteBookMergeAction::Extend;
    legacy.oldCut = 11;
    legacy.newCut = 6;
    const std::vector<Row> broken = ApplyRouteBookMerge(oldRows, newRows, legacy);
    Check(broken.size() == 14 && FindRouteWaypoint(broken, "HLC") < 0,
          "the 0.6.6 fixture must reproduce 12 + 9 -> 14 and lose HLC");

    const RouteBookMergePlan plan = PlanRouteBookMerge(oldRows, newRows, "UU903");
    const std::vector<Row> fixed = ApplyRouteBookMerge(oldRows, newRows, plan);
    Check(plan.action == RouteBookMergeAction::UseNew && fixed.size() == 9 &&
              NextFix(fixed, "HLC") == "UU905" &&
              NextFix(fixed, "UU615") == "UU614",
          "the live one-page capture must survive with HLC -> UU905 -> UU615 -> UU614");
}

void TestLiveTwelvePlusFiftyFourDoesNotCollapseToTwelve() {
    const std::vector<Row> oldRows = LoggedOldTwelveRowBook();
    const std::vector<Row> newRows = LoggedFull54RowBook();
    Check(newRows.size() == 54 && newRows[8].ident == "UU615" &&
              newRows[53].ident == "UU615",
          "the full-scan fixture must contain UU615 at rows 8 and 53");

    RouteBookMergePlan legacy;
    legacy.action = RouteBookMergeAction::Extend;
    legacy.oldCut = 11;
    legacy.newCut = 53;
    const std::vector<Row> broken = ApplyRouteBookMerge(oldRows, newRows, legacy);
    Check(broken.size() == 12 && FindRouteWaypoint(broken, "HLC") < 0,
          "the 0.6.6 last-occurrence rule must reproduce 12 + 54 -> 12");

    const RouteBookMergePlan plan = PlanRouteBookMerge(oldRows, newRows, "UU903");
    const std::vector<Row> fixed = ApplyRouteBookMerge(oldRows, newRows, plan);
    Check(plan.action == RouteBookMergeAction::UseNew && fixed.size() == 54 &&
              NextFix(fixed, "HLC") == "UU905",
          "a full active-route scan must replace the stale book without collapsing");
}

void TestNormalDownstreamExtendStillWorks() {
    const std::vector<Row> oldRows = {
        Wpt("LS608"), Leg(), Wpt("LS610"),
    };
    const std::vector<Row> newRows = {
        Wpt("LS610"), Leg(), Wpt("LS420"), Leg(), Wpt("LS422"),
    };
    const RouteBookMergePlan plan =
        PlanRouteBookMerge(oldRows, newRows, "LS610");
    const std::vector<Row> merged =
        ApplyRouteBookMerge(oldRows, newRows, plan);
    Check(plan.action == RouteBookMergeAction::Extend,
          "new downstream fixes must still use merge extend");
    Check(merged.size() == 7 && NextFix(merged, "LS610") == "LS420",
          "the 0.4.4 LS610 -> LS420 tail extension must be preserved");
}

void TestRepeatedTailDownstreamExtendRemainsStable() {
    std::vector<Row> oldRows = {
        Wpt("CZH"), Leg(), Wpt("UU905"), Leg(),
        Wpt("UU615"), Leg(), Wpt("UU905"),
    };
    std::vector<Row> newRows = oldRows;
    newRows.push_back(Leg());
    newRows.push_back(Wpt("UU614"));
    const RouteBookMergePlan plan =
        PlanRouteBookMerge(oldRows, newRows, "UU615");
    const std::vector<Row> merged =
        ApplyRouteBookMerge(oldRows, newRows, plan);
    Check(plan.action == RouteBookMergeAction::UseNew,
          "a complete capture containing the active leg must not be cut at a later UU905");
    Check(merged.size() == newRows.size() && NextFix(merged, "UU905") == "UU615" &&
              NextFix(merged, "UU615") == "UU905",
          "repeated identifiers must not duplicate or reorder a downstream extension");
}

void TestUpstreamPrependStillWorks() {
    const std::vector<Row> oldRows = {
        Wpt("LS420"), Leg(), Wpt("LS422"),
    };
    const std::vector<Row> newRows = {
        Wpt("LS608"), Leg(), Wpt("LS610"), Leg(), Wpt("LS420"),
    };
    const RouteBookMergePlan plan =
        PlanRouteBookMerge(oldRows, newRows, "LS610");
    const std::vector<Row> merged =
        ApplyRouteBookMerge(oldRows, newRows, plan);
    Check(plan.action == RouteBookMergeAction::Prepend && plan.newCut == 4,
          "an upstream fragment must retain the existing prepend branch");
    Check(merged.size() == 7 && NextFix(merged, "LS608") == "LS610" &&
              NextFix(merged, "LS610") == "LS420" &&
              NextFix(merged, "LS420") == "LS422",
          "prepend must join LS608 -> LS610 -> LS420 -> LS422 without loss");
}

void TestDirStillReplacesBook() {
    const std::vector<Row> oldRows = LoggedOldBook();
    const std::vector<Row> dirRows = {
        Wpt("T-P"), Leg(), Wpt("PIKAS"),
    };
    const RouteBookMergePlan plan =
        PlanRouteBookMerge(oldRows, dirRows, "UU903");
    Check(plan.action == RouteBookMergeAction::UseNew,
          "DIR must bypass the subset guard and replace the route book");
}

void TestTailStallSplicesFreshCapture() {
    // Live 2026-12-15 LS983 -> LS985 arc end: the 32-row book had the downstream
    // fixes stranded before the active fix, LS985 was the last row and no leg
    // followed it.  Every rescan looked like a subset of that scrambled book and
    // was rejected, so AdvanceTrack waited 105 s until the pilot pressed DIR.
    std::vector<Row> oldRows = {
        Wpt("LS987"), Leg(), Wpt("UGOVA"), Leg(), Wpt("DUMIX"),
        Leg(),        Wpt("LS821"), Leg(), Wpt("LS983"), Leg(), Wpt("LS985"),
    };
    std::vector<Row> newRows = {
        Wpt("LS985"), Leg(), Wpt("LS987"), Leg(), Wpt("UGOVA"), Leg(),
        Wpt("DUMIX"),
    };
    Check(a333::RouteBookIsSubset(oldRows, newRows),
          "the scrambled fixture must hit the partial-tail-subset guard");
    const RouteBookMergePlan stuck =
        PlanRouteBookMerge(oldRows, newRows, "LS985");
    Check(stuck.action == RouteBookMergeAction::KeepOld,
          "without the stall flag the scrambled tail stays stuck");

    const RouteBookMergePlan plan =
        PlanRouteBookMerge(oldRows, newRows, "LS985", true);
    const std::vector<Row> fixed = ApplyRouteBookMerge(oldRows, newRows, plan);
    Check(plan.action == RouteBookMergeAction::Extend,
          "a tail-stalled track must splice the fresh capture at the active fix");
    Check(NextFix(fixed, "LS985") == "LS987",
          "the repaired tail must continue LS985 -> LS987");
}

void TestTailStallKeepsHealthyTail() {
    // A book that already has a leg after the active fix must not be rewritten
    // just because the leg is the last one being tracked.
    const std::vector<Row> oldRows = {
        Wpt("LS983"), Leg(), Wpt("LS985"), Leg(), Wpt("LS987"),
    };
    const std::vector<Row> newRows = {
        Wpt("LS985"), Leg(), Wpt("LS987"),
    };
    const RouteBookMergePlan plan =
        PlanRouteBookMerge(oldRows, newRows, "LS985", true);
    Check(plan.action != RouteBookMergeAction::Extend,
          "a healthy tail behind the active fix must not be re-spliced");
}

// Live 1.0.7 t=4334.1: the FMS sequenced AA146->AA145 during the corner.
// The fresh page now starts with AA146 as row 0 (no inbound leg), while the
// tracked leg is still AA146 from AVBOX.  Accepting that page as-is loses the
// live leg in ReanchorTrack.  With the tracked active row supplied, the merge
// must KEEP the old prefix through the tracked AA146 (inbound leg + row number
// unchanged) and take the fresh downstream from its first leg onward.
void TestSequenceRefreshKeepsTrackedActiveInbound() {
    const std::vector<Row> oldRows = {
        Wpt("AVBOX"), Leg(), Wpt("AA146"), Leg(), Wpt("AA145"),
        Leg(),        Wpt("AA144"), Leg(), Wpt("AA143"),
    };
    const std::vector<Row> newRows = {
        Wpt("AA146"), Leg(), Wpt("AA145"), Leg(), Wpt("AA144"),
        Leg(),        Wpt("AA143"),
    };
    // Without the tracked-row context this is just a partial tail capture;
    // the planner cannot tell that AA146 is the live leg rather than history.
    const RouteBookMergePlan withoutTrack =
        PlanRouteBookMerge(oldRows, newRows, "AA146");
    Check(withoutTrack.action == RouteBookMergeAction::KeepOld,
          "without the tracked active row the scan remains a partial tail capture");

    const int trackedRow = 2;
    const RouteBookMergePlan plan =
        PlanRouteBookMerge(oldRows, newRows, "AA146", false, trackedRow);
    Check(plan.action == RouteBookMergeAction::Extend,
          "a page starting at the tracked active fix must keep the old active prefix");
    Check(plan.oldCut == trackedRow + 1 && plan.newCut == 1,
          "merge must cut after the tracked AA146 and skip the duplicate first new row");
    const std::vector<Row> merged =
        ApplyRouteBookMerge(oldRows, newRows, plan);
    Check(merged.size() == 9,
          "old prefix through AA146 plus fresh downstream must produce nine rows");
    Check(merged[1].leg && merged[2].ident == "AA146" &&
              FindRouteWaypoint(merged, "AA146") == trackedRow,
          "AA146 must remain the active waypoint at its old row with inbound leg intact");
    Check(NextFix(merged, "AA146") == "AA145" &&
              NextFix(merged, "AA145") == "AA144" &&
              NextFix(merged, "AA144") == "AA143",
          "the retained active context must join the fresh downstream without losing a fix");
    int aa146Count = 0;
    for (const Row& row : merged) {
        if (!row.leg && row.ident == "AA146") ++aa146Count;
    }
    Check(aa146Count == 1, "the refresh merge must not duplicate AA146");

    const RouteBookMergePlan wrongRow =
        PlanRouteBookMerge(oldRows, newRows, "AA146", false, 1);
    Check(wrongRow.action == RouteBookMergeAction::KeepOld,
          "a tracked row that is a leg (not the active fix) must not enter this merge");
}

// Live 2026-12-26: the fresh page started at the tracked active fix PD302,
// then had the constraint pseudo-waypoint (LIM) BEFORE its outgoing leg:
// PD302 / (LIM) / PIKAS1 BRG288 13 / PD307.  The fix must still be preserved;
// requiring newRows[1].leg wrongly rejected this page and dropped the route.
void TestRefreshKeepsTrackedActiveThroughPlaceholder() {
    const std::vector<Row> oldRows = {
        Wpt("PD311"), Leg(), Wpt("PD302"), Leg(), Wpt("PD307"),
    };
    const std::vector<Row> newRows = {
        Wpt("PD302"), Wpt("(LIM)"), Leg(), Wpt("PD307"), Leg(),
        Wpt("SS303"),
    };
    const int trackedRow = 2;
    const RouteBookMergePlan plan =
        PlanRouteBookMerge(oldRows, newRows, "PD302", false, trackedRow);
    Check(plan.action == RouteBookMergeAction::Extend,
          "a placeholder between active fix and its outbound leg must not lose the active leg");
    Check(plan.oldCut == trackedRow + 1 && plan.newCut == 1,
          "merge must retain old rows through PD302 and append the placeholder plus fresh leg");
    const std::vector<Row> merged =
        ApplyRouteBookMerge(oldRows, newRows, plan);
    Check(merged.size() == 8, "three old prefix rows plus five fresh suffix rows expected");
    Check(merged[1].leg && merged[2].ident == "PD302" &&
              FindRouteWaypoint(merged, "PD302") == trackedRow,
          "PD302 must keep its original inbound leg and row");
    Check(merged[3].ident == "(LIM)" && merged[4].leg &&
              NextFix(merged, "PD302") == "PD307",
          "the constraint placeholder must be kept and PD302 must still lead to PD307");
    Check(NextFix(merged, "PD307") == "SS303",
          "fresh downstream after the retained active fix must remain usable");
    int activeCount = 0;
    for (const Row& row : merged) {
        if (!row.leg && row.ident == "PD302") ++activeCount;
    }
    Check(activeCount == 1, "the active fix must not be duplicated in the merged book");
}

} // namespace

int main() {
    TestHlcSubsetCannotDropUu905();
    TestNonSubsetOnePageRestoresHlcWithoutTruncating();
    TestLiveTwelvePlusNineUsesCompleteActivePage();
    TestLiveTwelvePlusFiftyFourDoesNotCollapseToTwelve();
    TestNormalDownstreamExtendStillWorks();
    TestRepeatedTailDownstreamExtendRemainsStable();
    TestUpstreamPrependStillWorks();
    TestDirStillReplacesBook();
    TestTailStallSplicesFreshCapture();
    TestTailStallKeepsHealthyTail();
    TestSequenceRefreshKeepsTrackedActiveInbound();
    TestRefreshKeepsTrackedActiveThroughPlaceholder();
    if (failures != 0) {
        std::fprintf(stderr, "%d route book merge test(s) failed\n", failures);
        return 1;
    }
    std::puts("route_book_merge_test: all tests passed");
    return 0;
}
