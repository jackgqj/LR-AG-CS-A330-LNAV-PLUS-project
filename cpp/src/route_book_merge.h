// Decide how a freshly scanned FPLN page stack joins the retained route book.
// Header-only and independent of XPLM so the merge guards can be host-tested.
#pragma once

#include <string>
#include <vector>

namespace a333 {

enum class RouteBookMergeAction {
    UseNew,
    KeepOld,
    Extend,
    Prepend,
};

struct RouteBookMergePlan {
    RouteBookMergeAction action = RouteBookMergeAction::UseNew;
    int oldCut = -1;
    int newCut = -1;
};

template <typename Row>
int FindRouteWaypoint(const std::vector<Row>& rows, const std::string& ident) {
    if (ident.empty()) return -1;
    for (int i = 0; i < static_cast<int>(rows.size()); ++i) {
        if (!rows[static_cast<size_t>(i)].leg &&
            rows[static_cast<size_t>(i)].ident == ident) {
            return i;
        }
    }
    return -1;
}

template <typename Row>
int FindLastRouteWaypoint(const std::vector<Row>& rows, const std::string& ident) {
    if (ident.empty()) return -1;
    for (int i = static_cast<int>(rows.size()) - 1; i >= 0; --i) {
        if (!rows[static_cast<size_t>(i)].leg &&
            rows[static_cast<size_t>(i)].ident == ident) {
            return i;
        }
    }
    return -1;
}

template <typename Row>
std::string FirstRouteWaypoint(const std::vector<Row>& rows) {
    for (const Row& row : rows) {
        if (!row.leg && !row.ident.empty()) return row.ident;
    }
    return std::string();
}

template <typename Row>
std::string LastRouteWaypoint(const std::vector<Row>& rows) {
    for (int i = static_cast<int>(rows.size()) - 1; i >= 0; --i) {
        if (!rows[static_cast<size_t>(i)].leg &&
            !rows[static_cast<size_t>(i)].ident.empty()) {
            return rows[static_cast<size_t>(i)].ident;
        }
    }
    return std::string();
}

template <typename Row>
bool RouteBookIsSubset(const std::vector<Row>& oldRows,
                       const std::vector<Row>& newRows) {
    if (newRows.size() >= oldRows.size()) return false;
    for (const Row& row : newRows) {
        if (row.leg || row.ident.empty()) continue;
        if (FindRouteWaypoint(oldRows, row.ident) < 0) return false;
    }
    return true;
}

template <typename Row>
bool RouteBookHasDir(const std::vector<Row>& rows) {
    for (const Row& row : rows) {
        if (row.leg || row.ident.size() < 3) continue;
        if (row.ident[0] == 'T' &&
            (row.ident[1] == '-' || row.ident[1] == '/') &&
            row.ident[2] == 'P') {
            return true;
        }
    }
    return false;
}

// True when a leg row still follows the LAST occurrence of `ident`.  A book
// whose tail has only waypoint rows after the active fix cannot advance.
template <typename Row>
bool RouteBookHasLegAfterFix(const std::vector<Row>& rows,
                             const std::string& ident) {
    const int wpt = FindLastRouteWaypoint(rows, ident);
    if (wpt < 0) return false;
    for (int i = wpt + 1; i < static_cast<int>(rows.size()); ++i) {
        if (rows[static_cast<size_t>(i)].leg) return true;
    }
    return false;
}

// A partial tail capture is not a downstream extension when it already contains
// the active fix.  In that case the fresh capture is authoritative: splicing at
// a later old-book tail can discard the active region (live HLC/UU905/UU615).
// Only an active-missing capture, or one whose active fix IS the old tail, may
// extend downstream.  Never choose the new capture's last same-name occurrence:
// the 0.6.6 rule collapsed a full 54-row scan back to the stale 12-row book.
template <typename Row>
RouteBookMergePlan PlanRouteBookMerge(const std::vector<Row>& oldRows,
                                      const std::vector<Row>& newRows,
                                      const std::string& activeFix,
                                      bool trackStalledAtTail = false,
                                      int trackedActiveWptRow = -1) {
    RouteBookMergePlan plan;
    if (RouteBookHasDir(newRows)) return plan;

    bool hasFix = false;
    for (const Row& row : newRows) {
        if (!row.leg && row.ident == activeFix) hasFix = true;
    }
    const bool subset = RouteBookIsSubset(oldRows, newRows);
    const std::string oldLast = LastRouteWaypoint(oldRows);
    const std::string oldFirst = FirstRouteWaypoint(oldRows);
    const std::string newFirst = FirstRouteWaypoint(newRows);
    const int oldLastInNew = FindRouteWaypoint(newRows, oldLast);
    const int oldFirstInNew = FindRouteWaypoint(newRows, oldFirst);
    const int newFirstInOld = FindRouteWaypoint(oldRows, newFirst);

    // A page stack captured from a later page can concatenate out of order:
    // downstream waypoints land BEFORE the active fix, the active fix ends up
    // as the book's last row with no leg after it, and AdvanceTrack has nowhere
    // to go.  Every rescan is then rejected as a "partial tail subset" because
    // the idents all exist somewhere in the scrambled book (live 2026-12-15
    // LS985 -> LS987: 105 s until the pilot pressed DIR).  When the track is
    // stalled at that tail, splice the fresh capture at the active fix so the
    // downstream rows come back in page order.
    if (trackStalledAtTail && hasFix && activeFix == oldLast &&
        oldLastInNew >= 0 && !RouteBookHasLegAfterFix(oldRows, activeFix)) {
        plan.action = RouteBookMergeAction::Extend;
        plan.oldCut = FindLastRouteWaypoint(oldRows, oldLast);
        plan.newCut = oldLastInNew;
        return plan;
    }

    // FMS sequencing during a fly-by turn: the next scan starts its page with
    // the fix we are still tracking as active.  In that copy the active fix is
    // row 0 and has no inbound leg, so accepting it as-is makes ReanchorTrack
    // lose the live leg (live 2026-12-19 AA146: BK use new book rows8 old16,
    // then no track event and ACTIVE stayed on AA146 until DIR).
    //
    // Never let a refresh erase the tracked leg.  Keep the old rows through
    // the exact tracked occurrence (its inbound leg, course and row number
    // stay identical, so ReanchorTrack finds the same physical corner) and
    // append the fresh capture from its first leg onward.  This is prevention,
    // not recovery: g_track.valid and its leg data never get dropped, and the
    // ordinary passed-fix AdvanceTrack then sequences normally after the arc.
    // The tracked row index is supplied only by the production caller; the
    // ident-only planner tests keep their historical behaviour unless they
    // opt in by passing it.
    // A constraint pseudo-waypoint can sit between the active fix and its
    // outgoing leg: live 2026-12-26 the page was PD302 / (LIM) / PIKAS1
    // BRG288 13 / PD307.  Requiring newRows[1].leg missed that refresh and
    // the old code replaced the book with a page that had no inbound leg.
    // Accept any run of parenthesised placeholders before the first real leg;
    // they stay in the merged suffix (newCut=1 only drops the duplicate fix).
    bool newHasOutboundLeg = false;
    for (int i = 1; i < static_cast<int>(newRows.size()); ++i) {
        const Row& row = newRows[static_cast<size_t>(i)];
        if (row.leg) {
            newHasOutboundLeg = true;
            break;
        }
        const std::string& id = row.ident;
        const bool placeholder = id.size() >= 2 && id.front() == '(' &&
                                 id.back() == ')';
        if (!id.empty() && !placeholder) break;
    }
    if (trackedActiveWptRow >= 0 &&
        trackedActiveWptRow < static_cast<int>(oldRows.size()) &&
        !oldRows[static_cast<size_t>(trackedActiveWptRow)].leg &&
        oldRows[static_cast<size_t>(trackedActiveWptRow)].ident == activeFix &&
        newRows.size() >= 2 && !newRows[0].leg &&
        newRows[0].ident == activeFix && newHasOutboundLeg) {
        int oldLeg = -1;
        for (int j = trackedActiveWptRow - 1; j >= 0; --j) {
            if (oldRows[static_cast<size_t>(j)].leg) {
                oldLeg = j;
                break;
            }
        }
        if (oldLeg >= 0) {
            plan.action = RouteBookMergeAction::Extend;
            plan.oldCut = trackedActiveWptRow + 1;
            plan.newCut = 1;   // newRows[0] is the old active fix already kept
            return plan;
        }
    }

    if (!subset && oldLastInNew >= 0) {
        // The fresh scan contains a usable active leg upstream of the old tail.
        // Keep that complete active route instead of cutting away its beginning.
        if (hasFix && activeFix != oldLast) return plan;
        plan.action = RouteBookMergeAction::Extend;
        plan.oldCut = FindLastRouteWaypoint(oldRows, oldLast);
        plan.newCut = oldLastInNew;
    } else if (newFirstInOld < 0 && oldFirstInNew >= 0) {
        plan.action = RouteBookMergeAction::Prepend;
        plan.oldCut = 0;
        plan.newCut = oldFirstInNew;
    } else if (!hasFix || subset) {
        plan.action = RouteBookMergeAction::KeepOld;
    }
    return plan;
}

template <typename Row>
std::vector<Row> ApplyRouteBookMerge(const std::vector<Row>& oldRows,
                                     const std::vector<Row>& newRows,
                                     const RouteBookMergePlan& plan) {
    std::vector<Row> merged;
    switch (plan.action) {
        case RouteBookMergeAction::KeepOld:
            return oldRows;
        case RouteBookMergeAction::Extend:
            if (plan.oldCut < 0 || plan.newCut < 0 ||
                plan.oldCut > static_cast<int>(oldRows.size()) ||
                plan.newCut > static_cast<int>(newRows.size())) {
                return oldRows;
            }
            merged.assign(oldRows.begin(), oldRows.begin() + plan.oldCut);
            merged.insert(merged.end(), newRows.begin() + plan.newCut,
                          newRows.end());
            return merged;
        case RouteBookMergeAction::Prepend:
            if (plan.newCut < 0 ||
                plan.newCut > static_cast<int>(newRows.size())) {
                return oldRows;
            }
            merged.assign(newRows.begin(), newRows.begin() + plan.newCut);
            merged.insert(merged.end(), oldRows.begin(), oldRows.end());
            return merged;
        case RouteBookMergeAction::UseNew:
        default:
            return newRows;
    }
}

} // namespace a333
