// OFFSET 航路平移几何（无 XPLM，宿主上可单测）。
//
// 直线段按转角平分线平移；RF 弧按同心圆处理（内侧保持半径、圆心沿内侧平分线
// 滑动，外侧半径加 d）；终点航点保持不动，进入它的那一段先按平行偏移飞、到归航点
// R（最后一条航段的偏移线上、距终点 d/tan(拦截角)）之后才按拦截角归航。终点前一
// 航点的角点绝不能被 R 顶替：0.7.0 实飞（2R/终点 NIVIK）角点被搬到 R，HC212 就
// 开始右转 11°，2 NM 偏置一路涨到 3.1 NM。
// 终点航点不在航点表里时（航点表只有 4~9 个航点，实飞 end=TAPEN(-1)），偏移一直
// 沿用到航路末端，没有归航段。
//
// 起点 = PPOS（或留空）：偏移从飞机当前位置开始，覆盖当前航段及其后的全部航段。
// 航点表前面插入"切入起点 S → 切入转弯点 T"：先按拦截角（INTC PT ANGLE）切到当前
// 航段的偏移线上，再平行飞。S 和 T 在第一次算出来时锁定（之后飞机沿 S→T 飞向 T，
// 引擎才能在 T 之前正常提前压坡度），越过 T 之后不再插切入段，交给直线段归航律。
// 当前航段是 RF 弧、或者离偏移线已经不到一个切入段时，不插 T。
//
// 交给引擎的航段必须是"普通航段"：航段起点不能是 synthetic / 占位航点、航段不能短于
// 0.5 NM，否则引擎会丢掉这条航段的几何，改用 FMS 的 CDI 航向和横差重建航段线——
// 偏移就被悄悄抹掉了（0.6.37 实飞：偏移已提交，但飞机一直沿原航线飞）。
// 所以被平移的真实航点保持非 synthetic，切入段用固定的 S 而不是每帧都在动的飞机位置。
//
// lnav.cpp 只负责按结果写日志和状态串，几何全部在这里。

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "geo.h"
#include "offset.h"
#include "route_model.h"

namespace a333 {

enum class OffsetRouteStatus {
    NotApplicable,  // 偏移未激活 / 航路不可用：航路不动
    Skipped,        // 偏移已激活但起止点对不上航点表：航路不动
    Applied,        // 已平移
};

struct OffsetRouteResult {
    OffsetRouteStatus status = OffsetRouteStatus::NotApplicable;
    int startIdx = -1;
    int endIdx = -1;        // 终点航点行；不在航点表里为 -1
    int lastShiftIdx = -1;  // 最后一个被平移的航点（含）
    bool rejoin = false;    // 终点存在且留在原航线上，末段按拦截角归航
    int shifted = 0;        // 被平移的航点数
    bool ppos = false;          // 起点 = PPOS
    bool pposIntercept = false; // 航点表里插入了"S → T"切入航段
    double interceptDeg = 0.0;  // 实际切入角（可用距离不够时比设定值陡）
    bool rejoinPoint = false;   // 航点表里插入了归航点 R（最后一条航段保持平行）
    double rejoinDeg = 0.0;     // 归航段（R → 终点）相对最后一条航段的夹角
    bool effective = false;     // 偏移已经作用在正在飞的航段上
};

// 起点 = PPOS 的切入状态。几何函数每帧调用，状态由调用方持有。
struct OffsetPposState {
    std::string specKey;        // 偏移参数；变了就重新开始切入
    std::string legKey;         // 当前航段；切入阶段换段要按新航段重算 T
    bool valid = false;         // S/T 有效，飞机还没过 T
    bool established = false;   // 已在偏移线上：不再插切入段
    double sLat = 0.0;          // 切入段起点：算出 T 那一刻的飞机位置，之后固定
    double sLon = 0.0;
    double tLat = 0.0;
    double tLon = 0.0;
    double interceptDeg = 0.0;
    // 飞机已越过归航点 R（且 R 处的弯已改出）：活动航段换成 R → 终点。
    bool rejoinPassed = false;
};

constexpr double kMinPposInterceptNm = 0.5;   // 切入段至少这么长，否则不插
constexpr double kPposPassedNm = 0.2;         // 沿偏移线越过 T 这么多就算切入完成
constexpr double kPposCornerMarginNm = 1.5;   // T 至少离下一个转弯点这么远
constexpr double kMinRejoinLegNm = 0.5;       // 角点 → 归航点 R 至少这么长，否则不插 R
constexpr double kRejoinForceNm = 1.5;        // 沿归航段已飞过这么多就一定过了 R

// 带符号的沿航迹距离：点在 A→B 航向的前方为正、后方为负。
// geo.h 的 alongTrackNm 只给绝对值（acos），判断"飞机是否已经越过 T"必须带符号。
inline double SignedAlongNm(double lat, double lon, double latA, double lonA,
                            double latB, double lonB) {
    const double mag =
        std::fabs(lvnv::alongTrackNm(lat, lon, latA, lonA, latB, lonB));
    const double off = lvnv::normalize180(lvnv::bearingTrue(latA, lonA, lat, lon) -
                                          lvnv::bearingTrue(latA, lonA, latB, lonB));
    return std::fabs(off) <= 90.0 ? mag : -mag;
}

inline OffsetRouteResult ApplyOffsetGeometry(lvnv::RouteSnapshot& route,
                                             const OffsetSpec& spec,
                                             double pposLat, double pposLon,
                                             OffsetPposState& ppos,
                                             bool turnBusy = false) {
    OffsetRouteResult res;
    const double d = spec.distNm > 0.05 ? spec.distNm : spec.measuredNm;
    if (!spec.active || d <= 0.05 || !route.valid) return res;
    int n = static_cast<int>(route.wpts.size());
    if (n < 2) return res;

    // 起点永远是 PPOS：偏移从飞机当前位置开始，当前航段及其后的航段全部平移。
    // 起始点自定义已取消（2026-12-17）：起点航点落在飞机身后时，按它摆的切入点会跑到
    // 飞机侧面，引擎左右猛打方向；起点航点从航点表里掉出去还会把偏移整个掐掉。
    const std::string endId = offset_detail::CleanIdent(spec.endWpt);
    const bool fromPpos = true;
    // 偏移参数变了：切入状态全部重来。
    {
        char specKey[96];
        std::snprintf(specKey, sizeof(specKey), "%.2f/%c/%.0f/%s", d, spec.side,
                      spec.angleDeg, endId.c_str());
        if (ppos.specKey != specKey) ppos = OffsetPposState();
        ppos.specKey = specKey;
    }
    const int startIdx = 0;
    int endIdx = -1;
    for (int i = 0; i < n; ++i) {
        const std::string id = offset_detail::CleanIdent(route.wpts[static_cast<size_t>(i)].id);
        if (!endId.empty() && id == endId) endIdx = i;
    }
    res.startIdx = startIdx;
    res.endIdx = endIdx;
    if (endIdx == 0) {
        res.status = OffsetRouteStatus::Skipped;
        return res;
    }

    // 终点在表里且在起点下游：末段归航；终点不在表里：平移到航路末端。
    const bool rejoin = endIdx > startIdx;
    const int lastShiftIdx = rejoin ? endIdx - 1 : n - 1;
    const int rangeEnd = rejoin ? endIdx : lastShiftIdx;
    res.lastShiftIdx = lastShiftIdx;
    res.rejoin = rejoin;
    res.ppos = fromPpos;

    // ---- 归航点 R（平移前的航段几何）--------------------------------------
    // 最后一条航段（终点前一航点 → 终点）也按平行偏移飞，直到 R：R 在这条航段的
    // 偏移线上、距终点 d/tan(拦截角)。过了 R 才按拦截角切回终点航点。
    bool rejoinPt = false;
    int rejoinSpanLeg = -1;     // 终点航点所在航段（插入时要拆开的那一段）
    double rLat = 0.0;
    double rLon = 0.0;
    double rCourse = 0.0;       // 最后一条航段的航向
    double rOutCourse = 0.0;    // 归航段 R → 终点 的航向
    if (rejoin) {
        const auto& lastW = route.wpts[static_cast<size_t>(lastShiftIdx)];
        const auto& endW = route.wpts[static_cast<size_t>(endIdx)];
        for (int j = 0; j < static_cast<int>(route.legs.size()); ++j) {
            const lvnv::RouteLeg& l = route.legs[static_cast<size_t>(j)];
            if (l.firstWpt < endIdx && l.lastWpt >= endIdx) {
                rejoinSpanLeg = j;
                break;
            }
        }
        const lvnv::RouteLeg* endLeg = route.leg(rejoinSpanLeg);
        if (lastW.posValid && endW.posValid && endLeg && !endLeg->rfArc) {
            rCourse = lvnv::bearingTrue(lastW.lat, lastW.lon, endW.lat, endW.lon);
            const double angle =
                lvnv::deg2rad(std::max(5.0, std::min(80.0, spec.angleDeg)));
            const double along = d / std::tan(angle);
            const double legLen =
                lvnv::distanceNm(lastW.lat, lastW.lon, endW.lat, endW.lon);
            // 最后一条航段太短（放不下平行段 + 归航段）就不插 R：角点直接飞终点。
            if (legLen - along >= kMinRejoinLegNm) {
                double baseLat = 0.0;
                double baseLon = 0.0;
                lvnv::destinationPoint(endW.lat, endW.lon, rCourse + 180.0, along,
                                       baseLat, baseLon);
                lvnv::destinationPoint(baseLat, baseLon,
                                       rCourse + (spec.side == 'R' ? 90.0 : -90.0), d,
                                       rLat, rLon);
                rOutCourse = lvnv::bearingTrue(rLat, rLon, endW.lat, endW.lon);
                rejoinPt = true;
            }
        }
    }

    // ---- PPOS 切入转弯点 T（用平移前的航段几何算）----------------------------
    if (fromPpos) {
        const auto& w0 = route.wpts[0];
        const auto& w1 = route.wpts[1];
        const bool legValid = w0.posValid && w1.posValid;
        const double course = legValid ? lvnv::bearingTrue(w0.lat, w0.lon, w1.lat, w1.lon) : 0.0;
        char specKey[96];
        std::snprintf(specKey, sizeof(specKey), "%.2f/%c/%.0f/%s", d, spec.side,
                      spec.angleDeg, endId.c_str());
        char legKey[96];
        std::snprintf(legKey, sizeof(legKey), "%s/%s/%.0f", w0.id.c_str(), w1.id.c_str(),
                      course);
        const bool specChanged = ppos.specKey != specKey;
        const bool legChanged = ppos.legKey != legKey;
        if (specChanged) ppos = OffsetPposState();
        ppos.specKey = specKey;
        ppos.legKey = legKey;
        if (!specChanged && legChanged) ppos.valid = false;

        const lvnv::RouteLeg* activeLeg = route.leg(route.activeLeg);
        const bool activeRf = activeLeg && activeLeg->rfArc;
        if (!ppos.established && legValid && !activeRf) {
            // T 必须落在当前航段的偏移线上，并且在这条偏移线的第一个转弯点之前。
            const int limitIdx = (lastShiftIdx == 0) ? 0 : 1;
            const auto& lim = route.wpts[static_cast<size_t>(limitIdx)];
            if (!ppos.valid) {
                const double sideSign = (spec.side == 'L') ? -1.0 : 1.0;
                const double angle = std::max(5.0, std::min(80.0, spec.angleDeg));
                const double xtkRight =
                    lvnv::crossTrackNm(pposLat, pposLon, w0.lat, w0.lon, w1.lat, w1.lon);
                const double lateral = d * sideSign - xtkRight;  // 偏移线在飞机哪一侧
                const double alongP =
                    SignedAlongNm(pposLat, pposLon, w0.lat, w0.lon, w1.lat, w1.lon);
                const double alongLimit =
                    lim.posValid
                        ? SignedAlongNm(lim.lat, lim.lon, w0.lat, w0.lon, w1.lat, w1.lon) -
                              alongP - kPposCornerMarginNm
                        : 0.0;
                const double along =
                    std::min(std::fabs(lateral) / std::tan(lvnv::deg2rad(angle)), alongLimit);
                if (along >= kMinPposInterceptNm) {
                    double baseLat = 0.0;
                    double baseLon = 0.0;
                    lvnv::destinationPoint(pposLat, pposLon, course, along, baseLat, baseLon);
                    lvnv::destinationPoint(baseLat, baseLon,
                                           course + (lateral >= 0.0 ? 90.0 : -90.0),
                                           std::fabs(lateral), ppos.tLat, ppos.tLon);
                    // 切入段起点 S 用此刻的飞机位置并固定下来：航段不能每帧从飞机
                    // 脚下重新起算（靠近 T 时会短于 0.5 NM，引擎会丢掉这条航段）。
                    ppos.sLat = pposLat;
                    ppos.sLon = pposLon;
                    ppos.valid = true;
                    ppos.interceptDeg =
                        lvnv::rad2deg(std::atan2(std::fabs(lateral), along));
                } else {
                    ppos.established = true;  // 离偏移线不到一个切入段：直接归航
                }
            }
            if (ppos.valid) {
                // 飞机是否已经越过 T：沿偏移线方向（不是 T -> 下一转弯点，lim 可能在
                // 另一条线上）看飞机在 T 之前还是之后。
                double aheadLat = 0.0;
                double aheadLon = 0.0;
                lvnv::destinationPoint(ppos.tLat, ppos.tLon, course, 10.0, aheadLat,
                                       aheadLon);
                const double along =
                    SignedAlongNm(pposLat, pposLon, ppos.tLat, ppos.tLon, aheadLat,
                                  aheadLon);
                // T 处的弯没改出之前不能把 S/T 撤掉：航路一换，引擎正在飞的弯就被重置，
                // 直线段归航律会带着几十度的航向差猛打方向，横差来回飘（0.7.4 实飞
                // 5R：切入后横差在 4.9~5.4 之间飘）。
                if (along > kPposPassedNm &&
                    (!turnBusy || along > kRejoinForceNm)) {
                    ppos.valid = false;  // 过了 T：航点表回到纯偏移航路
                    ppos.established = true;
                }
            }
        } else if (!ppos.established) {
            // RF 弧或航段不可用：不插切入段，由弧的径向闭环 / 直线段归航律截获。
            ppos.established = true;
        }
        res.pposIntercept = ppos.valid;
        res.interceptDeg = ppos.interceptDeg;
    }

    const double sideSign = (spec.side == 'L') ? -1.0 : 1.0;
    auto courseIn = [&](int i) {
        if (i <= 0) return 0.0;
        const auto& a = route.wpts[static_cast<size_t>(i - 1)];
        const auto& b = route.wpts[static_cast<size_t>(i)];
        if (!a.posValid || !b.posValid) return 0.0;
        return lvnv::bearingTrue(a.lat, a.lon, b.lat, b.lon);
    };
    auto courseOut = [&](int i) {
        if (i + 1 >= n) return 0.0;
        const auto& a = route.wpts[static_cast<size_t>(i)];
        const auto& b = route.wpts[static_cast<size_t>(i + 1)];
        if (!a.posValid || !b.posValid) return 0.0;
        return lvnv::bearingTrue(a.lat, a.lon, b.lat, b.lon);
    };
    int shifted = 0;
    for (int i = startIdx; i <= lastShiftIdx; ++i) {
        auto& w = route.wpts[static_cast<size_t>(i)];
        if (!w.posValid) continue;
        double cIn = courseIn(i);
        double cOut = courseOut(i);
        if (i == startIdx) cIn = cOut;
        if (cIn == 0.0) cIn = cOut;
        if (cOut == 0.0) cOut = cIn;
        if (cIn == 0.0 && cOut == 0.0) continue;
        const double r1 = lvnv::deg2rad(cIn);
        const double r2 = lvnv::deg2rad(cOut);
        // 入弯/出弯航向的右手法线（东、北）。
        double sx = std::cos(r1) + std::cos(r2);
        double sy = -std::sin(r1) - std::sin(r2);
        double len = std::sqrt(sx * sx + sy * sy);
        if (len < 0.4) {
            sx = std::cos(r1);
            sy = -std::sin(r1);
            len = 1.0;
        }
        const double halfCos = std::max(0.2, len * 0.5);
        const double bearing = lvnv::rad2deg(std::atan2(sideSign * sx, sideSign * sy));
        double lat = w.lat;
        double lon = w.lon;
        lvnv::destinationPoint(lat, lon, bearing, d / halfCos, lat, lon);
        w.lat = lat;
        w.lon = lon;
        ++shifted;
    }

    // RF 弧：内侧偏移保持半径，圆沿内侧平分线滑动，弧仍与平移后的直线段相切，
    // 只是入弯/出弯时机变化；外侧偏移半径加 d。
    for (auto& leg : route.legs) {
        if (!leg.rfArc) continue;
        if (leg.firstWpt < startIdx || leg.lastWpt > rangeEnd) continue;
        const bool inside = (leg.rfTurn > 0 && spec.side == 'R') ||
                            (leg.rfTurn < 0 && spec.side == 'L');
        if (inside) {
            const double sweep =
                std::max(10.0, std::min(170.0, std::fabs(leg.rfTotalSweptDeg)));
            const double midRadial =
                leg.rfRadialStartDeg - leg.rfTurn * sweep * 0.5;
            const double shift =
                d / std::max(0.1, std::sin(lvnv::deg2rad(sweep * 0.5)));
            double lat = 0.0;
            double lon = 0.0;
            lvnv::destinationPoint(leg.rfCenterLat, leg.rfCenterLon,
                                   midRadial + 180.0, shift, lat, lon);
            leg.rfCenterLat = lat;
            leg.rfCenterLon = lon;
        } else {
            leg.rfRadiusNm += d;
        }
        const double nr = leg.rfRadiusNm;
        if (nr < 1.0) continue;
        if (leg.rfEntryValid) {
            lvnv::destinationPoint(leg.rfCenterLat, leg.rfCenterLon,
                                   leg.rfRadialStartDeg, nr, leg.rfEntryLat,
                                   leg.rfEntryLon);
            if (leg.rfEntryWpt >= 0) {
                auto& w = route.wpts[static_cast<size_t>(leg.rfEntryWpt)];
                w.lat = leg.rfEntryLat;
                w.lon = leg.rfEntryLon;
            }
        }
        if (leg.lastWpt >= 0) {
            auto& w = route.wpts[static_cast<size_t>(leg.lastWpt)];
            double lat = 0.0;
            double lon = 0.0;
            lvnv::destinationPoint(leg.rfCenterLat, leg.rfCenterLon,
                                   leg.rfRadialEndDeg, nr, lat, lon);
            w.lat = lat;
            w.lon = lon;
        }
    }

    // ---- 切入点 T / 归航点 R：插到航点表里 -----------------------------------
    // 起点航点、终点航点都不动；偏移只在这两者之间：起点 → T（拦截角切入）→ 平行
    // 航段 → R → 终点（拦截角归航）。飞机飞到起点航点之前，航路完全是原航线。
    const int activeOrig = route.activeWpt;
    auto insertWpt = [&](int insertAt, const char* id, double lat, double lon) {
        lvnv::RouteWaypoint w;
        w.id = id;
        w.lat = lat;
        w.lon = lon;
        w.posValid = true;
        route.wpts.insert(route.wpts.begin() + insertAt, w);
        std::vector<lvnv::RouteLeg> legs;
        legs.reserve(route.legs.size() + 1);
        for (const lvnv::RouteLeg& src : route.legs) {
            lvnv::RouteLeg l = src;
            if (l.lastWpt < insertAt) {
                legs.push_back(l);
                continue;
            }
            if (l.firstWpt >= insertAt) {
                l.firstWpt += 1;
                l.lastWpt += 1;
                if (l.rfEntryWpt >= insertAt) l.rfEntryWpt += 1;
                legs.push_back(l);
                continue;
            }
            // 跨过插入点：拆成 前一航点 → 新航点 和 新航点 → 后一航点。
            lvnv::RouteLeg out = l;
            l.lastWpt = insertAt;
            if (l.rfEntryWpt >= insertAt) l.rfEntryWpt = -1;
            legs.push_back(l);
            out.firstWpt = insertAt;
            out.lastWpt += 1;
            if (out.rfEntryWpt >= insertAt) out.rfEntryWpt += 1;
            legs.push_back(out);
        }
        route.legs = legs;
        route.wptCount = static_cast<int>(route.wpts.size());
        route.legCount = static_cast<int>(route.legs.size());
        n = route.wptCount;
    };
    // 飞机是否已经越过 P（沿 inCourse 方向 kPposPassedNm），且 P 处的弯已改出。
    auto passedPoint = [&](double lat, double lon, double inCourse,
                           double outCourse) {
        double inLat = 0.0;
        double inLon = 0.0;
        double outLat = 0.0;
        double outLon = 0.0;
        lvnv::destinationPoint(lat, lon, inCourse, 10.0, inLat, inLon);
        lvnv::destinationPoint(lat, lon, outCourse, 10.0, outLat, outLon);
        const bool past =
            SignedAlongNm(pposLat, pposLon, lat, lon, inLat, inLon) > kPposPassedNm;
        const double outAlong =
            SignedAlongNm(pposLat, pposLon, lat, lon, outLat, outLon);
        return past && (!turnBusy || outAlong > kRejoinForceNm);
    };
    const int rIdx = rejoinPt ? endIdx : -1;
    if (rejoinPt) {
        insertWpt(endIdx, "REJN", rLat, rLon);
        res.rejoinPoint = true;
        res.rejoinDeg = std::fabs(lvnv::normalize180(rOutCourse - rCourse));
    }
    // 原下标 → 插入后的下标。
    auto remapIdx = [&](int idx) {
        if (idx < 0) return idx;
        return (rejoinPt && idx >= endIdx) ? idx + 1 : idx;
    };
    auto legInto = [&](int wpt) { return lvnv::findLegContaining(route, wpt); };
    auto legAfter = [&](int wpt) {
        const int into = legInto(wpt);
        if (into < 0) return -1;
        const int next = into + 1;
        if (next >= static_cast<int>(route.legs.size())) return -1;
        return route.legs[static_cast<size_t>(next)].firstWpt == wpt ? next : -1;
    };

    if (activeOrig > startIdx && !res.pposIntercept) {
        ppos.rejoinPassed = false;
        route.activeWpt = remapIdx(activeOrig);
        if (rejoinPt && activeOrig >= endIdx) {
            // 活动航点是终点航点：飞机已经过了终点前一航点的角点。没到 R 之前活动
            // 航点是 R（保持平行），过了 R（且 R 处的弯已改出）才换成终点航点。
            const bool beforeR = !passedPoint(rLat, rLon, rCourse, rOutCourse);
            ppos.rejoinPassed = !beforeR;
            if (beforeR) route.activeWpt = rIdx;
        }
        route.activeLeg = legInto(route.activeWpt);
        route.nextLeg = legAfter(route.activeWpt);
    } else {
        ppos.rejoinPassed = false;
    }
    res.effective = activeOrig > startIdx;

    // ---- PPOS 切入段：航点表变成 [S, T, 原航点 1..] ---------------------------
    if (res.pposIntercept) {
        // S/T 是普通航点（非 synthetic、非占位）：引擎才会按 S→T 的几何飞这一段。
        lvnv::RouteWaypoint s;
        s.id = "PPOS";
        s.lat = ppos.sLat;
        s.lon = ppos.sLon;
        s.posValid = true;
        lvnv::RouteWaypoint t;
        t.id = "OFST";
        t.lat = ppos.tLat;
        t.lon = ppos.tLon;
        t.posValid = true;
        std::vector<lvnv::RouteWaypoint> wpts;
        wpts.reserve(route.wpts.size() + 2);
        wpts.push_back(s);
        wpts.push_back(t);
        for (int i = 1; i < n; ++i) wpts.push_back(route.wpts[static_cast<size_t>(i)]);
        auto remap = [](int idx) { return idx >= 1 ? idx + 1 : 1; };
        std::vector<lvnv::RouteLeg> legs;
        legs.reserve(route.legs.size() + 1);
        lvnv::RouteLeg intercept;
        intercept.firstWpt = 0;
        intercept.lastWpt = 1;
        legs.push_back(intercept);
        for (lvnv::RouteLeg l : route.legs) {
            l.firstWpt = remap(l.firstWpt);
            l.lastWpt = remap(l.lastWpt);
            if (l.rfEntryWpt >= 0) l.rfEntryWpt = remap(l.rfEntryWpt);
            legs.push_back(l);
        }
        route.wpts = wpts;
        route.legs = legs;
        route.wptCount = static_cast<int>(wpts.size());
        route.legCount = static_cast<int>(legs.size());
        route.activeWpt = 1;
        route.activeLeg = 0;
        route.nextLeg = route.legCount > 1 ? 1 : -1;
    }

    res.shifted = shifted;
    res.status = OffsetRouteStatus::Applied;
    return res;
}

} // namespace a333
