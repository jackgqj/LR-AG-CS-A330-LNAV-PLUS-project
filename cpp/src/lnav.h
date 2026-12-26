// lnav.h -- lateral guidance API (A330 NAV+).
//
// The plugin shell feeds the scanned CDU pages and the menu state in and only
// reads snapshots out; the vertical axis is a separate module (vnav.h).  This
// keeps LNAV changes and VNAV development from touching each other.

#pragma once

#include <map>

#include "a333_shared.h"
#include "fpln.h"
#include "guidance.h"
#include "offset.h"

namespace a333 {

// Resolve the lateral datarefs and install the A330 config.  Called once at
// plugin start and again when the aircraft is loaded.
void LnavBind();

// Lateral tuning (A330 values proven in flight).  Safe to call again.
void LnavConfigure();

// Drop transient lateral state: route book, leg track, DIR, HOLD, bank and
// rudder runtime, guidance latches.  Used when a flight (re)starts.  Immutable
// per-airport CIFP data is retained so exact RF arcs survive a flight restart.
void LnavReset();

// A CDU scan finished: commit the captured page stack and rebuild the book.
void LnavCommitPages(const std::map<int, CduRows>& scanPages);

// One flight-loop step.  `page` is the last usable FPLN page (may be empty),
// `forceCdi` / `disabled` are the two menu switches.
void LnavUpdate(double dt, const FplnPage& page, bool pageValid, bool forceCdi,
                bool disabled);

// Release the FD roll override and the rudder bias (menu disable, unload).
void LnavRelease();

// ---- read-only views for the status window / logs -------------------------
const StatusSnapshot& LnavStatus();
const FplnPage& LnavActivePage();
bool LnavActiveValid();
const lvnv::Config& LnavConfig();
// Last valid route used by LNAV, including the read-only FPLN vertical fields.
// VNAV gets its own Guidance instance and never mutates this snapshot.
const lvnv::RouteSnapshot& LnavCurrentRoute();

// OFFSET state read from the left CDU.  When active, the synthetic route is
// shifted parallel between the start and end waypoints.
void LnavSetOffset(const OffsetSpec& spec);

// 最近一次横向引擎处理偏移的结果，供状态窗口显示：
// "on:<dist>/<side>/<startIdx>/<endIdx>/<shifted>" = 航路已平移；
// "skip:<start>:<end>" = 起止点对不上，未平移；空串 = 还没处理过。
const std::string& LnavOffsetRouteState();

// 偏移是否生效（已提交且距离非零）。状态窗口用它标出"FMS 的 TO 航点落后于插件"。
bool LnavOffsetActive();
// 插件自己判定的活动航点（过点判定见 UpdateTrack）。FMS 的 TO 航点与它不一致
// 说明 FMS 没切点——偏移期间这是常态，窗口会标出来。
const std::string& LnavTrackFixId();

int LnavBookRows();
int LnavBookPages();
bool LnavBookValid();
int LnavHoldCount();
bool LnavCornerHoldActive();
bool LnavHoldHandoverActive();
bool LnavDirActive();
bool LnavRouteNavFix();
// The tracked leg has no following book leg: the book tail (or a scrambled
// page stack) is blocking AdvanceTrack.  The plugin uses this to rescan at once
// instead of waiting for the next periodic scan.
bool LnavStalledAtTail();
double LnavBankOut();
double LnavRudderOut();

} // namespace a333
