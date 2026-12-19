#include <cmath>
#include <cstdio>
#include <string>

#include "ap_state.h"
#include "dir_geom.h"
#include "flyby_bank.h"
#include "fpln.h"
#include "guidance.h"
#include "hold_logic.h"
#include "offset.h"
#include "offset_geom.h"
#include "vnav.h"
#include "vnav_core.h"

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

a333::FplnItem ParseWaypoint(const std::string& row) {
    const a333::FplnPage page = a333::ParseFpln({" FROM  TEST", row});
    Check(page.items.size() == 1 && !page.items[0].leg,
          "test row must parse as one waypoint");
    return page.items.empty() ? a333::FplnItem{} : page.items[0];
}

void TestSplitLegAcrossPseudoWaypoint() {
    // Live 2026-12-15: the A330 CDU splits IDBON -> LS983 around (T/C) into a
    // 9 NM continuation row and a "TRK070 1" row.  Keeping them apart made the
    // 1 NM fragment the whole leg, the exit fix was projected 1 NM ahead, the
    // track "passed" it immediately and the aircraft turned to the next leg.
    auto page = a333::ParseFpln({
        " FROM  TEST",
        "IDBON   1046  .80/*FL324",
        "                  9",
        "(T/C)   1047  .80/ FL341",
        " DEP28R TRK070\xC2\xB0   1",
        "LS983   1047  .80/ FL3",
    });
    int legs = 0;
    int legDist = 0;
    int legCourse = 0;
    for (const auto& item : page.items) {
        if (!item.leg) continue;
        ++legs;
        legDist = item.dist;
        legCourse = item.course;
    }
    Check(legs == 1, "a leg split by (T/C) must become one leg item");
    Check(legDist == 10, "split IDBON->LS983 must add 9 + 1 NM");
    Check(legCourse == 70, "split leg must keep the printed TRK070");

    auto arcPage = a333::ParseFpln({
        " FROM  TEST",
        "LS821   1045 *297/ FL3",
        " 20 ARC BRG085\xC2\xB0   1",
        "IDBON   1046  .80/*FL324",
        "                  9",
        "(T/C)   1047  .80/ FL341",
        " DEP28R TRK070\xC2\xB0   1",
        "LS983   1047  .80/ FL3",
    });
    legs = 0;
    bool arc = false;
    double radius = 0.0;
    int arcDist = 0;
    int mergedDist = 0;
    int mergedCourse = 0;
    for (const auto& item : arcPage.items) {
        if (!item.leg) continue;
        ++legs;
        if (item.arc) {
            arc = true;
            radius = item.arcRadiusNm;
            arcDist = item.dist;
        } else {
            mergedDist = item.dist;
            mergedCourse = item.course;
        }
    }
    // The ARC row above IDBON prints the REMAINING arc distance (it is the
    // active leg), so it must stay its own leg; only the (T/C) split segment
    // (9 + 1 NM) joins.
    Check(legs == 2 && arc && radius == 20.0 && arcDist == 1,
          "an ARC row stays its own leg and keeps its radius");
    Check(mergedDist == 10 && mergedCourse == 70,
          "the (T/C) split below IDBON must still join into 10 NM / TRK070");

    // Descent legs are split at (T/D) the same way; it must join too.
    auto tdPage = a333::ParseFpln({
        " FROM  TEST",
        "ALPHA   0700  250/ 8000",
        " TRK200   3",
        "(T/D)   0701  250/ 3000",
        " TRK200   2",
        "BRAVO   0702  250/ 3000",
    });
    legs = 0;
    legDist = 0;
    for (const auto& item : tdPage.items) {
        if (!item.leg) continue;
        ++legs;
        legDist = item.dist;
    }
    Check(legs == 1 && legDist == 5,
          "a leg split by (T/D) must join into 3 + 2 NM");

    // A discontinuity is NOT a pseudo-waypoint split: two separate legs must
    // stay separate (normal approach procedures put one between STAR and APP).
    auto discPage = a333::ParseFpln({
        " FROM  TEST",
        " TRK180   4",
        "DISCONTINUITY - LNAV",
        " TRK090   5",
        "BRAVO   0702  180/ 2000",
    });
    legs = 0;
    for (const auto& item : discPage.items) {
        if (item.leg) ++legs;
    }
    Check(legs == 2, "a discontinuity between legs must not merge them");

    // Offset annotation rows ("<-NIVIK BRG118 15") print the marker bearing,
    // not the leg course; the route continues on the previous course.
    auto offsetPage = a333::ParseFpln({
        " FROM  TEST",
        "WY      0547  250/* 8000",
        " NIKE  TRK338\xC2\xB0   7",
        "HC602   0549  250/* 8000",
        " \xE2\x86\x90NIVIK BRG118\xC2\xB0  15",
        "HC212   0552  250/* 8000",
    });
    int firstCourse = 0;
    int secondCourse = 0;
    legs = 0;
    for (const auto& item : offsetPage.items) {
        if (!item.leg) continue;
        ++legs;
        if (legs == 1) firstCourse = item.course;
        if (legs == 2) secondCourse = item.course;
    }
    Check(legs == 2 && firstCourse == 338 && secondCourse == 338,
          "an offset marker row must keep the previous leg course");

    // (DECEL) is a vertical-profile annotation on approach: it must never
    // become a waypoint and a leg split around it must join.
    auto decelPage = a333::ParseFpln({
        " FROM  TEST",
        "ALPHA   0700  250/ 5000",
        " TRK250   2",
        "(DECEL) 0701  205/ 5546",
        " TRK250   3",
        "BRAVO   0702  205/ 3000",
    });
    legs = 0;
    legDist = 0;
    bool decelAsWaypoint = false;
    for (const auto& item : decelPage.items) {
        if (item.leg) {
            ++legs;
            legDist = item.dist;
        } else if (item.ident == "(DECEL)") {
            decelAsWaypoint = true;
        }
    }
    Check(!decelAsWaypoint, "(DECEL) must not enter the waypoint list");
    Check(legs == 1 && legDist == 5,
          "a leg split by (DECEL) must join into 2 + 3 NM");
}

void TestOffsetPage() {
    const a333::CduRows rows = {
        "                 OFFSET",
        "OFFSET                    INTC PT ANGLE",
        "  [ 5L ]                         45\xC2\xB0",
        "START WPT                 END WPT",
        "  HC212                             NIVIK",
        "                 F-PLN WPTS",
        "  HC212",
        "\xE2\x86\x90HC213                   HC213\xE2\x86\x92",
        "\xE2\x86\x90NIVIK                   NIVIK\xE2\x86\x92",
        "  \xE2\x86\x90" "ERASE                  INSERT*",
        "",
    };
    const a333::OffsetSpec spec =
        a333::OffsetParseLeftPage(rows, a333::OffsetSpec());
    Check(spec.pageSeen, "the OFFSET page must be recognised");
    Check(spec.insertShown && spec.armed,
          "INSERT with distance/start/end must arm the offset");
    Check(std::abs(spec.distNm - 5.0) < 0.01 && spec.side == 'L',
          "the [ 5L ] bracket must parse to 5 NM left");
    Check(spec.startWpt == "HC212" && spec.endWpt == "NIVIK",
          "START/END WPT must come from the two columns");
    Check(std::abs(spec.angleDeg - 45.0) < 0.1,
          "INTC PT ANGLE must parse 45 degrees");

    // The field format is "<distance><L|R>": 2L = 2 NM left, 2R = 2 NM right.
    double d = 0.0;
    char side = 'L';
    Check(a333::offset_detail::ParseOffsetValue("2R", d, side) &&
              std::abs(d - 2.0) < 0.01 && side == 'R',
          "2R must parse to 2 NM right");
    Check(a333::offset_detail::ParseOffsetValue(" 2 R ", d, side) &&
              std::abs(d - 2.0) < 0.01 && side == 'R',
          "a spaced 2 R must parse to 2 NM right");
    Check(a333::offset_detail::ParseOffsetValue("2L", d, side) &&
              std::abs(d - 2.0) < 0.01 && side == 'L',
          "2L must parse to 2 NM left");

    // Live 2026-12-16 20:00: once the value is entered the FMS prints it bare on
    // the angle row (no brackets), so the bracket scan alone left the offset
    // unarmed while the right FPLN already carried the markers.  The 24-byte
    // CDU line cuts the two-byte UTF-8 degree sign in half: the row ends with a
    // lone 0xC2 (raw log bytes "... 34 35 C2"), which is why "\xC2\xB0" never
    // matched and the distance stayed 0.
    const a333::CduRows live = {
        "         OFFSET",
        "OFFSET      INTCPT ANGLE",
        "2L                   45" "\xC2",
        "START WPT        END WPT",
        "HC602              HC213",
        "       F-PLN WPTS",
        "   HC602",
        "\xE2\x86\x90HC212            HC212\xE2\x86\x92",
        "\xE2\x86\x90HC213            HC213",
        "\xE2\x86\x90" "ERASE           INSER",
        "",
    };
    const a333::OffsetSpec liveSpec =
        a333::OffsetParseLeftPage(live, a333::OffsetSpec());
    Check(liveSpec.pageSeen && liveSpec.insertShown,
          "the live page must be recognised with INSERT");
    Check(std::abs(liveSpec.distNm - 2.0) < 0.01 && liveSpec.side == 'L',
          "a bare 2L on the angle row must parse to 2 NM left");
    Check(liveSpec.startWpt == "HC602" && liveSpec.endWpt == "HC213",
          "the live START/END WPT columns must parse");
    Check(liveSpec.armed, "a bare distance must arm the offset");
    Check(std::abs(liveSpec.angleDeg - 45.0) < 0.1,
          "the live angle must parse from a truncated degree sign");

    // An empty field with no brackets must not turn the angle into a distance.
    const a333::CduRows emptyField = {
        "         OFFSET",
        "OFFSET      INTCPT ANGLE",
        "                     45" "\xC2",
        "START WPT        END WPT",
        "HC602              HC213",
        "\xE2\x86\x90" "ERASE           INSER",
        "",
    };
    const a333::OffsetSpec emptySpec =
        a333::OffsetParseLeftPage(emptyField, a333::OffsetSpec());
    Check(emptySpec.distNm <= 0.0 && !emptySpec.armed,
          "an empty offset field must not parse the angle as a distance");

    // Right FPLN: "<-NIVIK" on the leg row above every offset waypoint.
    const std::vector<std::string> fpln = {
        " FROM  ZUUU",
        "  \xE2\x86\x90NIVIK                     15",
        "HC212   0008   \" / * \"",
        "  \xE2\x86\x90NIVIK                     12",
        "HC213   0010   \" / * \"",
        "  TRK250   10",
        "NIVIK   0012   \" / * \"",
    };
    Check(a333::OffsetMarkerCount(fpln, "NIVIK") == 2,
          "two <-NIVIK marker rows must be counted");
    Check(a333::OffsetMarkerCount(fpln, "HC212") == 0,
          "a marker for another fix must not match");
}

// ---- OFFSET 航路平移几何（offset_geom.h）------------------------------------
// 正东直线上四个航点，ALPHA 为当前航段起点、BRAVO 为活动点，三条航段。
lvnv::RouteSnapshot MakeOffsetRoute() {
    lvnv::RouteSnapshot r;
    r.valid = true;
    r.activeWpt = 1;
    r.activeLeg = 0;
    r.nextLeg = 1;
    const char* ids[4] = {"ALPHA", "BRAVO", "CHARL", "DELTA"};
    for (int i = 0; i < 4; ++i) {
        lvnv::RouteWaypoint w;
        w.id = ids[i];
        w.lat = 30.0;
        w.lon = 100.0 + 0.5 * i;
        w.posValid = true;
        r.wpts.push_back(w);
        if (i > 0) {
            lvnv::RouteLeg leg;
            leg.firstWpt = i - 1;
            leg.lastWpt = i;
            r.legs.push_back(leg);
        }
    }
    r.wptCount = static_cast<int>(r.wpts.size());
    r.legCount = static_cast<int>(r.legs.size());
    return r;
}

// 测试用的飞机位置：ALPHA 下游约 10 NM，在当前航段上。
constexpr double kTestLat = 30.0;
constexpr double kTestLon = 100.2;
// 几何用例用的飞机位置：已经在偏移线上（当前航段右/左侧 2 NM），此时不插切入段，
// 航点表就是纯平移后的航路。
constexpr double kOnOffsetLat = 30.0 - 2.0 / 60.0;
constexpr double kOnOffsetLeftLat = 30.0 + 2.0 / 60.0;

a333::OffsetRouteResult ApplyOffset(lvnv::RouteSnapshot& r, const a333::OffsetSpec& s,
                                    double lat = kTestLat, double lon = kTestLon,
                                    a333::OffsetPposState* st = nullptr) {
    static a333::OffsetPposState scratch;
    return a333::ApplyOffsetGeometry(r, s, lat, lon, st ? *st : scratch);
}

lvnv::RouteLeg MakeOffsetRfLeg(int firstWpt, int lastWpt) {
    lvnv::RouteLeg leg;
    leg.firstWpt = firstWpt;
    leg.lastWpt = lastWpt;
    leg.rfArc = true;
    leg.rfRadiusNm = 3.0;
    leg.rfCenterLat = 30.0;
    leg.rfCenterLon = 100.75;
    leg.rfTurn = 1;                   // 右转弧
    leg.rfRadialStartDeg = 0.0;
    leg.rfRadialEndDeg = 90.0;
    leg.rfTotalSweptDeg = 90.0;
    leg.rfEntryWpt = firstWpt;
    leg.rfEntryValid = true;
    return leg;
}

a333::OffsetSpec MakeOffsetSpec(const char* start, const char* end, char side) {
    a333::OffsetSpec s;
    s.active = true;
    s.armed = true;
    s.distNm = 2.0;
    s.side = side;
    s.startWpt = start;
    s.endWpt = end;
    s.angleDeg = 45.0;
    return s;
}

// 航点相对“原航点 fromIdx -> 原航点 toIdx”这条航段的横差，右为正。
// 不能拿 ALPHA -> DELTA 的大圆当基准：同一纬度上的四个点并不在同一条大圆上，
// 中点处大圆比纬线偏北约 0.15 NM。
double OffsetXtkToOrigLegNm(const lvnv::RouteWaypoint& w, int fromIdx, int toIdx) {
    const lvnv::RouteSnapshot orig = MakeOffsetRoute();
    const auto& a = orig.wpts[static_cast<size_t>(fromIdx)];
    const auto& b = orig.wpts[static_cast<size_t>(toIdx)];
    return lvnv::crossTrackNm(w.lat, w.lon, a.lat, a.lon, b.lat, b.lon);
}

// 被平移航点相对“它原来所在航段”（原航点 i-1 -> 原航点 i）的横差。
double OffsetLegXtkNm(const lvnv::RouteSnapshot& shifted, int idx) {
    return OffsetXtkToOrigLegNm(shifted.wpts[static_cast<size_t>(idx)], idx - 1, idx);
}

bool OnOriginalRoute(const lvnv::RouteWaypoint& w, int idx) {
    return w.lat == 30.0 && w.lon == 100.0 + 0.5 * idx && !w.synthetic;
}

// 航点沿当前航段（ALPHA -> BRAVO）方向比飞机超前多少 NM。
double AheadOfAircraftNm(const lvnv::RouteWaypoint& w, double lat, double lon) {
    return lvnv::alongTrackNm(w.lat, w.lon, 30.0, 100.0, 30.0, 100.5) -
           lvnv::alongTrackNm(lat, lon, 30.0, 100.0, 30.0, 100.5);
}

void TestOffsetGeometry() {
    // 起点固定 PPOS：当前航段及其后的航段全部平行平移；终点航点不动，最后一条航段
    // 保持平行到 R，R → 终点 才按拦截角归航。飞机给在偏移线上（不插切入段）。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        const a333::OffsetRouteResult res = ApplyOffset(
            r, MakeOffsetSpec("BRAVO", "CHARL", 'R'), kOnOffsetLat, kTestLon);
        Check(res.status == a333::OffsetRouteStatus::Applied && res.rejoin &&
                  res.rejoinPoint && res.startIdx == 0,
              "an END in the table must apply the offset with a rejoin point");
        Check(res.endIdx == 2 && res.lastShiftIdx == 1 && res.shifted == 2,
              "every waypoint up to the one before END is shifted");
        Check(r.wpts.size() == 5 && r.wptCount == 5 && r.legs.size() == 4 &&
                  r.legCount == 4,
              "the rejoin point is inserted in front of END");
        Check(r.wpts[1].id == "BRAVO" && r.wpts[2].id == "REJN" &&
                  r.wpts[3].id == "CHARL" && r.wpts[4].id == "DELTA",
              "the waypoint before END keeps its place, R sits in front of END");
        Near(OffsetXtkToOrigLegNm(r.wpts[0], 0, 1), 2.0, 0.05,
             "the leg start is shifted 2 NM right");
        Near(OffsetXtkToOrigLegNm(r.wpts[1], 0, 1), 2.0, 0.05,
             "the corner before END stays 2 NM right of the leg it is on");
        Near(OffsetXtkToOrigLegNm(r.wpts[1], 1, 2), 2.0, 0.05,
             "and 2 NM right of the END leg: it is the parallel offset corner");
        Near(OffsetXtkToOrigLegNm(r.wpts[2], 1, 2), 2.0, 0.05,
             "R sits on the offset line of the END leg");
        Near(lvnv::distanceNm(r.wpts[2].lat, r.wpts[2].lon, r.wpts[3].lat,
                              r.wpts[3].lon),
             2.83, 0.05, "R is d/tan(angle) before END at 2 NM lateral");
        Near(res.rejoinDeg, 45.0, 1.0, "the rejoin leg flies at the INTC PT ANGLE");
        Check(OnOriginalRoute(r.wpts[3], 2) && OnOriginalRoute(r.wpts[4], 3),
              "END and the tail stay on the original route");
        Check(!r.wpts[0].synthetic && !r.wpts[1].synthetic && !r.wpts[2].synthetic,
              "a shifted real fix and R stay ordinary fixes (the engine rebuilds "
              "synthetic leg starts from the FMS CDI, which would erase the offset)");
        Check(r.legs[1].firstWpt == 1 && r.legs[1].lastWpt == 2 &&
                  r.legs[2].firstWpt == 2 && r.legs[2].lastWpt == 3 &&
                  r.legs[3].firstWpt == 3 && r.legs[3].lastWpt == 4,
              "the leg into END is split at R and the tail legs are remapped");
    }

    // 终点不在航点表里（实飞 end=TAPEN(-1)、表里只有 4 个航点）：全部航段一直偏到
    // 航路末端，没有归航段。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        const a333::OffsetRouteResult res = ApplyOffset(
            r, MakeOffsetSpec("BRAVO", "TAPEN", 'R'), kOnOffsetLat, kTestLon);
        Check(res.status == a333::OffsetRouteStatus::Applied && !res.rejoin &&
                  res.endIdx == -1,
              "an END fix outside the table must not skip the offset");
        Check(res.lastShiftIdx == 3 && res.shifted == 4,
              "every waypoint is shifted to the route end");
        for (int i = 1; i <= 3; ++i) {
            Near(OffsetLegXtkNm(r, i), 2.0, 0.05,
                 "each shifted waypoint sits 2 NM right of its own leg");
        }
    }

    // 左侧偏移镜像。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        ApplyOffset(r, MakeOffsetSpec("BRAVO", "TAPEN", 'L'), kOnOffsetLeftLat,
                    kTestLon);
        Near(OffsetLegXtkNm(r, 1), -2.0, 0.05, "a left offset sits 2 NM left");
    }

    // 终点留空 = 到航路末端。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        const a333::OffsetRouteResult res =
            ApplyOffset(r, MakeOffsetSpec("BRAVO", "", 'R'));
        Check(res.status == a333::OffsetRouteStatus::Applied && !res.rejoin &&
                  res.lastShiftIdx == 3,
              "an empty END means the route end");
    }

    // 终点航点是当前航段的起点（已经飞过）：偏移范围为空，整段不偏移。
    {
        lvnv::RouteSnapshot b = MakeOffsetRoute();
        const a333::OffsetRouteResult back = ApplyOffset(
            b, MakeOffsetSpec("CHARL", "ALPHA", 'R'), kOnOffsetLat, kTestLon);
        Check(back.status == a333::OffsetRouteStatus::Skipped,
              "an END fix that is already behind the aircraft must not shift anything");
        Check(OnOriginalRoute(b.wpts[1], 1) && OnOriginalRoute(b.wpts[2], 2),
              "a skipped offset leaves the route untouched");
    }

    // 偏移未激活：航路不动。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        a333::OffsetSpec idle = MakeOffsetSpec("BRAVO", "DELTA", 'R');
        idle.active = false;
        const a333::OffsetRouteResult res = ApplyOffset(r, idle);
        Check(res.status == a333::OffsetRouteStatus::NotApplicable,
              "an inactive offset is not applicable");
        Check(OnOriginalRoute(r.wpts[1], 1) && OnOriginalRoute(r.wpts[2], 2),
              "an inactive offset leaves the route untouched");
    }

    // RF 弧：右转弧 + 右侧偏移 = 内侧，半径不变、圆心滑动；外侧半径加 d。
    {
        lvnv::RouteSnapshot inside = MakeOffsetRoute();
        inside.legs.push_back(MakeOffsetRfLeg(1, 2));
        const a333::OffsetRouteResult ri =
            ApplyOffset(inside, MakeOffsetSpec("BRAVO", "DELTA", 'R'));
        Check(ri.status == a333::OffsetRouteStatus::Applied,
              "an RF leg inside the offset range is shifted");
        Check(std::abs(inside.legs.back().rfRadiusNm - 3.0) < 1e-9,
              "an inside offset keeps the arc radius");
        Check(inside.legs.back().rfCenterLat != 30.0 ||
                  inside.legs.back().rfCenterLon != 100.75,
              "an inside offset slides the arc centre");

        lvnv::RouteSnapshot outside = MakeOffsetRoute();
        outside.legs.push_back(MakeOffsetRfLeg(1, 2));
        ApplyOffset(outside, MakeOffsetSpec("BRAVO", "DELTA", 'L'));
        Check(std::abs(outside.legs.back().rfRadiusNm - 5.0) < 1e-9,
              "an outside offset widens the arc to R + d");
        Check(outside.legs.back().rfCenterLat == 30.0 &&
                  outside.legs.back().rfCenterLon == 100.75,
              "an outside offset keeps the arc centre");
    }

    // RF 弧在偏移范围之外不动：归航段终点在 END 的弧不动，终点不在表里时一直
    // 偏到航路末端。
    {
        lvnv::RouteSnapshot rejoin = MakeOffsetRoute();
        rejoin.legs.push_back(MakeOffsetRfLeg(2, 3));
        ApplyOffset(rejoin, MakeOffsetSpec("BRAVO", "CHARL", 'L'));
        Check(std::abs(rejoin.legs.back().rfRadiusNm - 3.0) < 1e-9,
              "an arc ending at the END fix is not widened");

        lvnv::RouteSnapshot tail = MakeOffsetRoute();
        tail.legs.push_back(MakeOffsetRfLeg(2, 3));
        ApplyOffset(tail, MakeOffsetSpec("BRAVO", "TAPEN", 'L'));
        Check(std::abs(tail.legs.back().rfRadiusNm - 5.0) < 1e-9,
              "with END outside the table the arc to the route end is shifted");
    }
}

// ---- 引擎视角：交给引擎的偏移航段必须被照单全收 ------------------------------
// 0.6.37 实飞：偏移已提交（route=on），飞机却一直沿原航线飞。原因是引擎对"起点是
// synthetic / 占位、或者短于 0.5 NM"的航段不按几何飞，而是用 FMS 的 CDI 航向和横差
// 重建航段线。这里直接拿引擎跑一遍，确认它按偏移航段的几何给航向和横差。
// ---- OFFSET 起点：没到起点航点之前不偏 ---------------------------------------
// 0.7.1 实飞（2R / 起点 EKIMU）：偏移一提交就生效，飞机在起点之前就跟着插件的书本
// 几何偏出去了。现在起点航点不动、偏移在飞机过起点之前完全不生效（继续跟 FMS 的
// CDI），过了起点才按拦截角切入。
// 最后一条航段保持平行到 R，R → 终点 才按拦截角归航。
lvnv::RouteWaypoint MakeRejoinWpt(const char* id, double lat, double lon) {
    lvnv::RouteWaypoint w;
    w.id = id;
    w.lat = lat;
    w.lon = lon;
    w.posValid = true;
    return w;
}

lvnv::RouteSnapshot MakeRejoinRoute(const std::vector<lvnv::RouteWaypoint>& wpts,
                                    int activeWpt) {
    lvnv::RouteSnapshot r;
    r.valid = true;
    r.wpts = wpts;
    for (size_t i = 0; i + 1 < wpts.size(); ++i) {
        lvnv::RouteLeg leg;
        leg.firstWpt = static_cast<int>(i);
        leg.lastWpt = static_cast<int>(i + 1);
        r.legs.push_back(leg);
    }
    r.wptCount = static_cast<int>(r.wpts.size());
    r.legCount = static_cast<int>(r.legs.size());
    r.activeWpt = activeWpt;
    r.activeLeg = activeWpt - 1;
    r.nextLeg = r.legCount > activeWpt ? activeWpt : -1;
    return r;
}

void TestOffsetStart() {
    const lvnv::RouteWaypoint bravo = MakeRejoinWpt("BRAVO", 30.0, 100.5);
    const lvnv::RouteWaypoint charl = MakeRejoinWpt("CHARL", 30.0, 101.0);
    const lvnv::RouteWaypoint delta = MakeRejoinWpt("DELTA", 30.0, 101.5);
    // spec 里写了起点航点也不起作用：始终从当前位置（PPOS）切入。
    {
        a333::OffsetPposState st;
        lvnv::RouteSnapshot r = MakeRejoinRoute({bravo, charl, delta}, 1);
        const a333::OffsetRouteResult res =
            ApplyOffset(r, MakeOffsetSpec("BRAVO", "DELTA", 'R'), 30.0, 100.6, &st);
        Check(res.status == a333::OffsetRouteStatus::Applied && res.ppos &&
                  res.pposIntercept && res.effective && res.startIdx == 0,
              "a START fix in the spec is ignored: the offset begins at PPOS");
        Check(r.wpts.size() == 5 && r.wpts[0].id == "PPOS" &&
                  r.wpts[1].id == "OFST" && r.wpts[2].id == "CHARL" &&
                  r.wpts[3].id == "REJN",
              "the route starts with S -> T, then the parallel leg");
        Near(OffsetXtkToOrigLegNm(r.wpts[1], 1, 2), 2.0, 0.05,
             "T sits 2 NM right of the current leg");
        Check(lvnv::distanceNm(r.wpts[1].lat, r.wpts[1].lon, charl.lat, charl.lon) >
                  1.5,
              "T stays clear of the next turn point");
        Check(r.activeWpt == 1 && r.activeLeg == 0,
              "the active waypoint is T, the active leg is the intercept");
    }
    // 起点航点不在航点表里也不会把偏移跳过。
    {
        lvnv::RouteSnapshot r = MakeRejoinRoute({charl, delta}, 1);
        a333::OffsetPposState st;
        const a333::OffsetRouteResult res =
            ApplyOffset(r, MakeOffsetSpec("EKIMU", "DELTA", 'R'), 30.0, 100.8, &st);
        Check(res.status == a333::OffsetRouteStatus::Applied && res.ppos,
              "an unknown START fix no longer skips the offset");
    }
}

void TestOffsetEngineHandoff() {
    lvnv::AircraftState ac;
    ac.valid = true;
    ac.onGround = false;
    ac.apEngaged = true;
    ac.lnavModeDetected = true;
    ac.lat = kTestLat;
    ac.lon = kTestLon;
    ac.trackTrueDeg = 90.0;
    ac.magVarDeg = 0.0;
    ac.gsKts = 250.0;
    ac.altFt = 15000.0;
    ac.iasKts = 250.0;

    lvnv::CdiInput noCdi;  // 偏移生效期间 lnav.cpp 不把真 CDI 交给引擎
    lvnv::Config cfg;

    // 切入段 S->T（右侧 2 NM、45 度）：航段航向应是 90 + 45 = 135 度，而不是原航线的 90 度。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        r.sourceRoute = true;
        a333::OffsetPposState st;
        ApplyOffset(r, MakeOffsetSpec("PPOS", "TAPEN", 'R'), kTestLat, kTestLon, &st);
        lvnv::Guidance guidance;
        const auto out = guidance.computeLnav(ac, r, noCdi, cfg);
        Check(out.active && out.routeBased && out.source == "ROUTE",
              "the intercept leg must be flown from the route");
        Near(out.baseCourseMagDeg, 135.0, 1.0,
             "the engine must take the intercept course from the leg geometry");
        Near(out.xtkNm, 0.0, 0.05, "the aircraft is on the intercept line S->T");
    }

    // 已切入：飞机在原航线上，偏移航路在右侧 2 NM。引擎必须看到这 2 NM 横差并向右截获。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        r.sourceRoute = true;
        a333::OffsetPposState st;
        ApplyOffset(r, MakeOffsetSpec("PPOS", "TAPEN", 'R'), 30.0 - 2.0 / 60.0, kTestLon,
                    &st);
        lvnv::Guidance guidance;
        const auto out = guidance.computeLnav(ac, r, noCdi, cfg);
        Check(out.active && out.routeBased,
              "the offset route must be flown from the route");
        Near(std::abs(out.xtkNm), 2.0, 0.1,
             "the engine must see the aircraft 2 NM off the offset route");
        Near(out.baseCourseMagDeg, 90.0, 1.0, "the offset line is parallel to the route");
        Check(out.desiredCourseMagDeg > 92.0, "and command a right intercept");
    }
}

// ---- OFFSET 起点 = PPOS：从当前位置按拦截角切入偏移线 --------------------------
void TestOffsetPpos() {
    // 飞机在当前航段上（ALPHA 下游约 10 NM），右侧 2 NM、拦截角 45、终点不在表里。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        a333::OffsetPposState st;
        const a333::OffsetRouteResult res =
            ApplyOffset(r, MakeOffsetSpec("PPOS", "TAPEN", 'R'), kTestLat, kTestLon, &st);
        Check(res.status == a333::OffsetRouteStatus::Applied && res.ppos &&
                  res.pposIntercept && res.startIdx == 0,
              "PPOS shifts the leg being flown and inserts the intercept");
        Check(r.wpts.size() == 5 && r.wptCount == 5 && r.legs.size() == 4 &&
                  r.legCount == 4,
              "S and T go in front of the shifted route");
        Check(r.wpts[0].lat == kTestLat && r.wpts[0].lon == kTestLon &&
                  r.wpts[0].posValid && !r.wpts[0].synthetic && r.wpts[0].id == "PPOS" &&
                  r.wpts[1].id == "OFST" && !r.wpts[1].synthetic,
              "S and T are ordinary fixes: the engine flies the leg geometry only if "
              "its start is not synthetic");
        // T 落在当前航段的偏移线上（右侧 2 NM），在飞机前方 2 NM（45 度切入）。
        Near(OffsetXtkToOrigLegNm(r.wpts[1], 0, 1), 2.0, 0.05,
             "T must sit on the offset line of the leg being flown");
        Near(AheadOfAircraftNm(r.wpts[1], kTestLat, kTestLon), 2.0, 0.05,
             "T is 2 NM ahead of the aircraft");
        Near(res.interceptDeg, 45.0, 0.5, "the intercept flies at the INTC PT ANGLE");
        Check(r.legs[0].firstWpt == 0 && r.legs[0].lastWpt == 1 &&
                  r.legs[1].firstWpt == 1 && r.legs[1].lastWpt == 2 &&
                  r.legs[2].firstWpt == 2 && r.legs[2].lastWpt == 3 &&
                  r.legs[3].firstWpt == 3 && r.legs[3].lastWpt == 4,
              "the intercept leg is prepended and every leg index is remapped");
        Check(r.activeWpt == 1 && r.activeLeg == 0 && r.nextLeg == 1,
              "T is the active waypoint, S->T the active leg");
        for (int i = 2; i <= 4; ++i) {
            Near(OffsetLegXtkNm(r, i - 1), 2.0, 0.05,
                 "every route waypoint is on its own offset line");
        }

        // 第二帧：飞机沿切入线飞了 1 NM，S 和 T 都不动（否则引擎无法提前压坡度，
        // 而且航段会短于 0.5 NM 被引擎丢掉）。
        double lat2 = 0.0;
        double lon2 = 0.0;
        lvnv::destinationPoint(kTestLat, kTestLon,
                               lvnv::bearingTrue(r.wpts[0].lat, r.wpts[0].lon,
                                                 r.wpts[1].lat, r.wpts[1].lon),
                               1.0, lat2, lon2);
        const double tLat = r.wpts[1].lat;
        const double tLon = r.wpts[1].lon;
        lvnv::RouteSnapshot r2 = MakeOffsetRoute();
        const a333::OffsetRouteResult res2 =
            ApplyOffset(r2, MakeOffsetSpec("PPOS", "TAPEN", 'R'), lat2, lon2, &st);
        Check(res2.pposIntercept && r2.wpts[1].lat == tLat && r2.wpts[1].lon == tLon &&
                  r2.wpts[0].lat == kTestLat && r2.wpts[0].lon == kTestLon,
              "the intercept leg S->T is latched while the aircraft flies along it");

        // 过了 T（落在偏移线上）：不再插切入段，航点表回到纯偏移航路。
        double lat3 = 0.0;
        double lon3 = 0.0;
        lvnv::destinationPoint(tLat, tLon,
                               lvnv::bearingTrue(r.wpts[0].lat, r.wpts[0].lon,
                                                 r.wpts[2].lat, r.wpts[2].lon),
                               1.0, lat3, lon3);
        lvnv::RouteSnapshot after = MakeOffsetRoute();
        const a333::OffsetRouteResult res3 =
            ApplyOffset(after, MakeOffsetSpec("PPOS", "TAPEN", 'R'), lat3, lon3, &st);
        Check(res3.status == a333::OffsetRouteStatus::Applied && res3.ppos &&
                  !res3.pposIntercept,
              "past T the route is the plain offset route");
        Check(after.wpts.size() == 4 && after.legs.size() == 3 &&
                  after.activeWpt == 1 && after.activeLeg == 0 && after.nextLeg == 1,
              "past T no waypoint is inserted");
        for (int i = 1; i <= 3; ++i) {
            Near(OffsetLegXtkNm(after, i), 2.0, 0.05,
                 "the offset route stays parallel past T");
        }
        Near(OffsetXtkToOrigLegNm(after.wpts[0], 0, 1), 2.0, 0.05,
             "the leg start is shifted too: the offset covers the leg being flown");
    }

    // 飞机已经在偏移线外侧（右侧 3 NM，偏移 2 NM 右）：反向 45 度切回来。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        a333::OffsetPposState st;
        const a333::OffsetRouteResult res =
            ApplyOffset(r, MakeOffsetSpec("PPOS", "TAPEN", 'R'), 30.0 - 3.0 / 60.0,
                        kTestLon, &st);
        Check(res.pposIntercept, "an aircraft outside the offset line still intercepts");
        Near(OffsetXtkToOrigLegNm(r.wpts[1], 0, 1), 2.0, 0.05,
             "T is on the offset line");
        Near(AheadOfAircraftNm(r.wpts[1], 30.0 - 3.0 / 60.0, kTestLon), 1.0, 0.05,
             "1 NM of lateral error needs 1 NM ahead at 45 degrees");
        const double course =
            lvnv::bearingTrue(r.wpts[0].lat, r.wpts[0].lon, r.wpts[1].lat, r.wpts[1].lon);
        const double legCourse = lvnv::bearingTrue(30.0, 100.0, 30.0, 100.5);
        Check(std::abs(lvnv::normalize180(course - legCourse) + 45.0) < 0.5,
              "the intercept turns back towards the offset line");
    }

    // 切入阶段 FMS 换段：T 按新航段重算；已切入后换段不再插切入段。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        a333::OffsetPposState st;
        ApplyOffset(r, MakeOffsetSpec("PPOS", "TAPEN", 'R'), kTestLat, kTestLon, &st);
        const double tLat = r.wpts[1].lat;
        const double tLon = r.wpts[1].lon;
        lvnv::RouteSnapshot next = MakeOffsetRoute();
        next.wpts[1].id = "ECHO";
        next.wpts[1].lat = 30.3;   // 活动航点挪到北面：当前航段换成一条左转航段
        const a333::OffsetRouteResult res =
            ApplyOffset(next, MakeOffsetSpec("PPOS", "TAPEN", 'R'), kTestLat, kTestLon,
                        &st);
        Check(res.pposIntercept && (next.wpts[1].lat != tLat || next.wpts[1].lon != tLon),
              "a leg change during the intercept recomputes T");

        a333::OffsetPposState est;
        lvnv::RouteSnapshot onLine = MakeOffsetRoute();
        const a333::OffsetRouteResult first =
            ApplyOffset(onLine, MakeOffsetSpec("PPOS", "TAPEN", 'R'), 30.0 - 2.0 / 60.0,
                        kTestLon, &est);
        Check(first.ppos && !first.pposIntercept,
              "an aircraft already on the offset line needs no intercept");
        lvnv::RouteSnapshot later = MakeOffsetRoute();
        later.wpts[1].id = "ECHO";
        const a333::OffsetRouteResult second =
            ApplyOffset(later, MakeOffsetSpec("PPOS", "TAPEN", 'R'), 30.0 - 2.0 / 60.0,
                        kTestLon, &est);
        Check(second.ppos && !second.pposIntercept,
              "once established a leg change must not re-insert an intercept");
    }

    // 重新提交（改距离）：状态清零，按新的偏移重新切入。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        a333::OffsetPposState st;
        ApplyOffset(r, MakeOffsetSpec("PPOS", "TAPEN", 'R'), 30.0 - 2.0 / 60.0, kTestLon,
                    &st);
        a333::OffsetSpec wider = MakeOffsetSpec("PPOS", "TAPEN", 'R');
        wider.distNm = 6.0;
        lvnv::RouteSnapshot r2 = MakeOffsetRoute();
        const a333::OffsetRouteResult res =
            ApplyOffset(r2, wider, 30.0 - 2.0 / 60.0, kTestLon, &st);
        Check(res.pposIntercept && std::abs(res.interceptDeg - 45.0) < 0.5,
              "a new commit starts a new intercept from the present position");
        Near(OffsetXtkToOrigLegNm(r2.wpts[1], 0, 1), 6.0, 0.05,
             "T is on the new offset line");
    }

    // 离活动航点很近：T 被压在转弯点之前（切入角变陡），再近就不插 T。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        a333::OffsetPposState st;
        // BRAVO（lon 100.5）上游 3 NM：可用距离 = 3 - 1.5 = 1.5 NM。
        const a333::OffsetRouteResult res =
            ApplyOffset(r, MakeOffsetSpec("PPOS", "TAPEN", 'R'), kTestLat, 100.5 - 3.0 / 51.96,
                        &st);
        Check(res.pposIntercept && std::abs(res.interceptDeg - 53.1) < 1.0,
              "a short leg forces a steeper intercept");

        lvnv::RouteSnapshot close = MakeOffsetRoute();
        a333::OffsetPposState st2;
        const a333::OffsetRouteResult res2 =
            ApplyOffset(close, MakeOffsetSpec("PPOS", "TAPEN", 'R'), kTestLat,
                        100.5 - 1.0 / 51.96, &st2);
        Check(res2.ppos && !res2.pposIntercept,
              "with the corner less than 2 NM away no intercept is inserted");
    }

    // 当前航段是 RF 弧：不插切入段，弧本身按同心圆平移。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        r.legs[0] = MakeOffsetRfLeg(0, 1);
        a333::OffsetPposState st;
        const a333::OffsetRouteResult res =
            ApplyOffset(r, MakeOffsetSpec("PPOS", "TAPEN", 'L'), kTestLat, kTestLon, &st);
        Check(res.ppos && !res.pposIntercept && r.wpts.size() == 4,
              "an RF leg being flown gets no intercept waypoint");
        Check(std::abs(r.legs[0].rfRadiusNm - 5.0) < 1e-9,
              "the RF arc being flown is offset concentrically");
    }

    // 起点留空 = PPOS；终点在表里时末段仍保持平行到归航点 R，再按拦截角归航。
    {
        lvnv::RouteSnapshot r = MakeOffsetRoute();
        a333::OffsetPposState st;
        const a333::OffsetRouteResult res =
            ApplyOffset(r, MakeOffsetSpec("", "CHARL", 'R'), kTestLat, kTestLon, &st);
        Check(res.ppos && res.pposIntercept && res.rejoin && res.endIdx == 2 &&
                  res.rejoinPoint,
              "an empty START is PPOS");
        Check(r.wpts.size() == 6 && r.wpts[3].id == "REJN" &&
                  r.wpts[4].id == "CHARL" && r.wpts[5].id == "DELTA",
              "END and the tail stay on the original route, R sits in front of END");
        Check(OnOriginalRoute(r.wpts[4], 2) && OnOriginalRoute(r.wpts[5], 3),
              "END and the tail are not shifted");
    }
}

// ---- OFFSET 归航：过了终点前一航点之后才归航 ----------------------------------
// 0.7.0 实飞（2R / 终点 NIVIK）：归航点顶替了终点前一航点的角点，HC212 就开始右转
// 11°，2 NM 偏置一路涨到 3.1 NM。现在角点保持平行偏移，归航点 R 插在终点航点之前，
// 最后一条航段保持平行到 R，R → 终点 才按拦截角归航。
void TestOffsetRejoin() {
    // 最后一条航段 BRAVO -> CHARL 在 BRAVO 右转约 25°（实飞 HC213 -> NIVIK）。
    const lvnv::RouteWaypoint alpha = MakeRejoinWpt("ALPHA", 30.0, 100.0);
    const lvnv::RouteWaypoint bravo = MakeRejoinWpt("BRAVO", 30.0, 100.5);
    const lvnv::RouteWaypoint charl = MakeRejoinWpt("CHARL", 30.2, 101.0);
    const lvnv::RouteWaypoint delta = MakeRejoinWpt("DELTA", 30.2, 101.5);
    const double lastCourse =
        lvnv::bearingTrue(bravo.lat, bravo.lon, charl.lat, charl.lon);

    // 飞机正在飞 ALPHA -> BRAVO（已在偏移线上）：角点必须留在平行偏移线上，R 只是
    // BRAVO 后面的下一个航点。
    {
        lvnv::RouteSnapshot r = MakeRejoinRoute({alpha, bravo, charl, delta}, 1);
        a333::OffsetPposState st;
        const a333::OffsetRouteResult res =
            ApplyOffset(r, MakeOffsetSpec("PPOS", "CHARL", 'R'), 30.0 - 2.0 / 60.0,
                        100.2, &st);
        Check(res.status == a333::OffsetRouteStatus::Applied && res.rejoin &&
                  res.rejoinPoint && !res.pposIntercept,
              "the rejoin point is inserted in front of END");
        Check(r.wpts.size() == 5 && r.wpts[1].id == "BRAVO" && r.wpts[2].id == "REJN" &&
                  r.wpts[3].id == "CHARL" && r.wpts[4].id == "DELTA",
              "the waypoint before END keeps its place, R sits in front of END");
        Near(lvnv::crossTrackNm(r.wpts[1].lat, r.wpts[1].lon, alpha.lat, alpha.lon,
                                bravo.lat, bravo.lon),
             2.0, 0.05, "the corner stays 2 NM right of the leg being flown");
        Near(lvnv::crossTrackNm(r.wpts[1].lat, r.wpts[1].lon, bravo.lat, bravo.lon,
                                charl.lat, charl.lon),
             2.0, 0.05, "and 2 NM right of the last leg: it is the parallel corner");
        Near(lvnv::crossTrackNm(r.wpts[2].lat, r.wpts[2].lon, bravo.lat, bravo.lon,
                                charl.lat, charl.lon),
             2.0, 0.05, "R sits on the offset line of the last leg");
        Near(lvnv::distanceNm(r.wpts[2].lat, r.wpts[2].lon, charl.lat, charl.lon),
             2.83, 0.05, "R is d/tan(angle) before END at 2 NM lateral");
        Near(res.rejoinDeg, 45.0, 1.0, "the rejoin leg flies at the INTC PT ANGLE");
        Check(r.activeWpt == 1 && r.activeLeg == 0 && r.nextLeg == 1,
              "the corner is still the active waypoint, R is the next one");
        Check(r.legs[1].firstWpt == 1 && r.legs[1].lastWpt == 2 &&
                  r.legs[2].firstWpt == 2 && r.legs[2].lastWpt == 3,
              "the leg into END is split at R");
    }

    // 飞机已经过了 BRAVO 的角点、正在飞最后一条航段（活动航点是终点 CHARL）。
    {
        a333::OffsetPposState st;
        lvnv::RouteSnapshot probe = MakeRejoinRoute({bravo, charl, delta}, 1);
        ApplyOffset(probe, MakeOffsetSpec("PPOS", "CHARL", 'R'), 30.0 - 2.0 / 60.0,
                    100.6, &st);
        Check(probe.wpts.size() == 4 && probe.wpts[1].id == "REJN",
              "the route is BRAVO -> R -> CHARL -> DELTA");
        const double rLat = probe.wpts[1].lat;
        const double rLon = probe.wpts[1].lon;
        double beforeLat = 0.0;
        double beforeLon = 0.0;
        double pastLat = 0.0;
        double pastLon = 0.0;
        lvnv::destinationPoint(rLat, rLon, lastCourse + 180.0, 4.0, beforeLat,
                               beforeLon);
        lvnv::destinationPoint(rLat, rLon, lastCourse, 1.0, pastLat, pastLon);

        // 没到 R：活动航点是 R，引擎继续平行飞最后一条航段。
        lvnv::RouteSnapshot before = MakeRejoinRoute({bravo, charl, delta}, 1);
        const a333::OffsetRouteResult rb = ApplyOffset(
            before, MakeOffsetSpec("PPOS", "CHARL", 'R'), beforeLat, beforeLon, &st);
        Check(rb.rejoinPoint && !st.rejoinPassed,
              "before R the rejoin has not started");
        Check(before.activeWpt == 1 && before.wpts[1].id == "REJN" &&
                  before.activeLeg == 0 && before.nextLeg == 1,
              "before R the active waypoint is R, the active leg is the parallel leg");
        Near(lvnv::crossTrackNm(before.wpts[1].lat, before.wpts[1].lon, bravo.lat,
                                bravo.lon, charl.lat, charl.lon),
             2.0, 0.05, "the parallel leg to R keeps the 2 NM offset");

        // 过了 R 但弯还没改出：仍然是 R（引擎自己在飞 R 处的弯）。
        lvnv::RouteSnapshot busy = MakeRejoinRoute({bravo, charl, delta}, 1);
        a333::ApplyOffsetGeometry(busy, MakeOffsetSpec("PPOS", "CHARL", 'R'), pastLat,
                                  pastLon, st, true);
        Check(!st.rejoinPassed && busy.activeWpt == 1 && busy.wpts[1].id == "REJN",
              "past R but still in the turn: the parallel leg stays active");

        // 弯已改出：活动航段换成 R -> 终点。
        lvnv::RouteSnapshot after = MakeRejoinRoute({bravo, charl, delta}, 1);
        ApplyOffset(after, MakeOffsetSpec("PPOS", "CHARL", 'R'), pastLat, pastLon,
                    &st);
        Check(st.rejoinPassed && after.activeWpt == 2 &&
                  after.wpts[2].id == "CHARL" && after.activeLeg == 1 &&
                  after.nextLeg == 2,
              "past R the active leg becomes R -> END");

        // 重新提交（改距离）：状态清零，按新偏移重新来。
        a333::OffsetSpec wider = MakeOffsetSpec("PPOS", "CHARL", 'R');
        wider.distNm = 3.0;
        lvnv::RouteSnapshot again = MakeRejoinRoute({bravo, charl, delta}, 1);
        ApplyOffset(again, wider, beforeLat, beforeLon, &st);
        Check(!st.rejoinPassed && again.wpts[1].id == "REJN" &&
                  again.activeWpt == 1,
              "a new commit restarts the rejoin from the parallel leg");
    }

    // 最后一条航段太短（放不下平行段 + 归航段）：不插 R，角点直接飞终点。
    {
        const lvnv::RouteWaypoint nearCharl =
            MakeRejoinWpt("CHARL", 30.0, 100.5 + 2.4 / 51.96);
        const lvnv::RouteWaypoint nearDelta =
            MakeRejoinWpt("DELTA", 30.0, 100.5 + 12.0 / 51.96);
        lvnv::RouteSnapshot r = MakeRejoinRoute({bravo, nearCharl, nearDelta}, 1);
        a333::OffsetPposState st;
        const a333::OffsetRouteResult res =
            ApplyOffset(r, MakeOffsetSpec("PPOS", "CHARL", 'R'), 30.0 - 2.0 / 60.0,
                        100.52, &st);
        Check(res.rejoin && !res.rejoinPoint && r.wpts.size() == 3,
              "a last leg shorter than the rejoin does not get a rejoin point");
        Near(lvnv::crossTrackNm(r.wpts[0].lat, r.wpts[0].lon, bravo.lat, bravo.lon,
                                nearCharl.lat, nearCharl.lon),
             2.0, 0.05, "the corner still flies the parallel offset");
    }

    // 进入终点航点的航段是 RF 弧：不插 R（弧按同心圆平移，不能拆开）。
    {
        lvnv::RouteSnapshot r = MakeRejoinRoute({bravo, charl, delta}, 1);
        r.legs[0] = MakeOffsetRfLeg(0, 1);
        a333::OffsetPposState st;
        const a333::OffsetRouteResult res =
            ApplyOffset(r, MakeOffsetSpec("PPOS", "CHARL", 'R'), 30.0 - 2.0 / 60.0,
                        100.6, &st);
        Check(res.rejoin && !res.rejoinPoint && r.wpts.size() == 3,
              "an RF leg into END gets no rejoin point");
    }
}

void TestFplnVerticalFields() {
    auto w = ParseWaypoint("LS803\xE2\x86\x90  0001  200/ 143");
    Check(w.ident == "LS803" && w.altValid && w.altFt == 14300,
          "three-digit predicted altitude 143 means 14300 ft");
    Check(w.speedValid && w.estSpeedKt == 200 && !w.altIsConstraint,
          "ordinary integer speed is knots and prediction has no star");

    w = ParseWaypoint("LS610\xE2\x86\x92  0614  220/*192");
    Check(w.altValid && w.altFt == 19200 && w.altIsConstraint,
          "starred 192 is a 19200 ft constraint");
    Check(w.speedValid && w.estSpeedKt == 220, "constraint row keeps knot estimate");

    w = ParseWaypoint("DM435   0620  .74/*FL320");
    Check(w.altValid && w.altFt == 32000 && w.altIsConstraint,
          "explicit flight level is multiplied by 100");
    Check(!w.speedValid && w.estSpeedKt == 0, "Mach .74 is not 74 knots");

    w = ParseWaypoint("ZULS    ----  ---/ 11714");
    Check(w.altValid && w.altFt == 11714, "five-digit altitude remains literal");
    Check(!w.speedValid, "--- speed remains invalid");

    w = ParseWaypoint("PD311   0726  250/ 5910");
    Check(w.altValid && w.altFt == 5910 && w.estSpeedKt == 250,
          "four-digit altitude and ordinary speed parse literally");

    w = ParseWaypoint("DEP     0000  250/ 500");
    Check(w.altValid && w.altFt == 500, "known low-altitude example 500 is 500 ft");

    w = ParseWaypoint("LS803   ----    \"/   \"");
    Check(!w.altValid && !w.speedValid, "blank vertical fields stay invalid");
}

void TestVerticalProfilePseudoWaypoints() {
    // Live CDU format from the ZULS flight: (T/C) has UTC and SPD/ALT just like
    // a real fix.  It must disappear without removing DM/UGOVA or the legs.
    auto climb = a333::ParseFpln({
        " FROM  TEST",
        "DM      0233  .73/ FL295",
        " W9     TRK092  17",
        "(T/C)   0235  .73/ FL341",
        " W9     TRK092   6",
        "UGOVA   0236  .73/ FL341",
        " W9     TRK120  18",
        "DUMIX   0237  .73/ FL341",
    });
    int climbWpts = 0;
    for (const auto& item : climb.items) {
        if (item.leg) continue;
        ++climbWpts;
        Check(item.ident != "(T/C)" && item.ident != "(T/D)",
              "vertical profile annotation must not enter waypoint items");
    }
    Check(climbWpts == 3, "T/C filtering preserves the three real fixes");
    Check(a333::SelectActiveByLegCourse(climb, 92.0, 6.0) &&
              climb.activeIdent == "UGOVA" && climb.nextIdent == "DUMIX",
          "active/next selection skips T/C and keeps the surrounding route");

    auto descent = a333::ParseFpln({
        " FROM  TEST",
        "ALPHA   0600  .74/ FL320",
        " W9     TRK180  12",
        "(T/D)   0610  .74/ FL320",
        " W9     TRK180   8",
        "BRAVO   0620  250/ 10000",
        " W9     TRK240  20",
        "CHARL   0630  250/ 5000",
    });
    int descentWpts = 0;
    for (const auto& item : descent.items) {
        if (!item.leg) ++descentWpts;
        Check(item.leg || item.ident != "(T/D)",
              "T/D must not enter waypoint items");
    }
    Check(descentWpts == 3, "T/D filtering preserves the three real fixes");
    Check(a333::SelectActiveByLegCourse(descent, 180.0, 8.0) &&
              descent.activeIdent == "BRAVO" && descent.nextIdent == "CHARL",
          "active/next selection skips T/D and keeps the surrounding route");
}

lvnv::AircraftState DescentState() {
    lvnv::AircraftState s;
    s.valid = true;
    s.onGround = false;
    s.apEngaged = true;
    s.vnavMode = true;
    s.vnavSpeedMode = false;
    s.lat = 30.0;
    s.lon = 100.0;
    s.trackTrueDeg = 0.0;
    s.gsKts = 300.0;
    s.altFt = 25000.0;
    s.vsFpm = -1500.0;
    s.iasKts = 280.0;
    s.selectedAltFt = 30000.0;
    s.pitchDeg = 2.0;
    s.pitchDegValid = true;
    s.alphaDeg = 4.0;
    s.alphaDegValid = true;
    return s;
}

lvnv::RouteWaypoint Point(double lat, const char* id) {
    lvnv::RouteWaypoint w;
    w.lat = lat;
    w.lon = 100.0;
    w.posValid = true;
    w.id = id;
    return w;
}

lvnv::RouteSnapshot DescentRoute() {
    lvnv::RouteSnapshot r;
    r.valid = true;
    r.sourceRoute = true;
    r.activeWpt = 1;
    r.activeLeg = 0;
    r.nextLeg = 1;
    r.wpts = {Point(29.5, "PREV"), Point(30.5, "ACTIVE"), Point(31.0, "END")};
    r.wpts[2].altValid = true;
    r.wpts[2].altFt = 5000;
    lvnv::RouteLeg a, b;
    a.firstWpt = 0; a.lastWpt = 1;
    b.firstWpt = 1; b.lastWpt = 2;
    r.legs = {a, b};
    r.wptCount = 3;
    r.legCount = 2;
    r.activeId = "ACTIVE";
    return r;
}

void TestModeGates() {
    Check(a333::AnyAutopilotEngaged(1, 1, 0, 0), "AP1 with servos engages guidance");
    Check(a333::AnyAutopilotEngaged(0, 0, 1, 1), "AP2 alone engages guidance");
    Check(a333::AnyAutopilotEngaged(1, 1, 1, 1), "dual AP engagement is accepted");
    Check(a333::AnyAutopilotEngaged(1, 0, 1, 1), "valid AP2 does not depend on AP1 servos");
    Check(!a333::AnyAutopilotEngaged(0, 0, 0, 0), "no AP means no guidance");
    Check(!a333::AnyAutopilotEngaged(1, 0, 0, 0), "AP1 without servos stays released");
    Check(!a333::AnyAutopilotEngaged(0, 0, 1, 0), "AP2 without servos stays released");
    Check(!a333::AnyAutopilotEngaged(0, 0, 0, 1), "servos2 without AP2 stays released");
    Check(a333::Autopilot2OnlyEngaged(0, 0, 1, 1), "AP2-only selects the copilot FD seed");
    Check(!a333::Autopilot2OnlyEngaged(1, 1, 1, 1), "dual AP keeps the pilot FD seed");

    Check(!a333::kCustomVnavEnabled,
          "production must leave vertical guidance and A/THR to the native aircraft");
    Check(a333::VnavModeFromFms(20, 0, 0), "altitude mode 20 detects VNAV");
    Check(a333::VnavModeFromFms(9, 0, 0), "altitude mode 9 detects VNAV");
    Check(a333::VnavModeFromFms(0, 2, 0), "VNAV status 2 detects VNAV");
    Check(a333::VnavModeFromFms(0, 0, 1), "FMS VNAV detects VNAV");
    Check(!a333::VnavModeFromFms(0, 0, 0), "no VNAV flags means no mode");
    Check(a333::VnavSpeedModeFromFms(1, 0), "speed status 1 is VNAV SPD");
    Check(a333::VnavSpeedModeFromFms(2, 682), "established climb is speed mode");
    Check(!a333::VnavSpeedModeFromFms(2, -682), "descent is not speed mode");
}

void TestClimbAndBeforeTodPassThrough() {
    a333::VnavCore core;
    auto s = DescentState();
    const auto r = DescentRoute();
    s.vsFpm = 1000.0;
    s.vnavSpeedMode = a333::VnavSpeedModeFromFms(2, s.vsFpm);
    const auto& climb = core.update(s, r, 0.05, 2.0, true);
    Check(climb.passThrough && !climb.takeover && !core.pitchCommandValid(),
          "established climb must pass through without pitch authority");

    a333::VnavCore todCore;
    s = DescentState();
    s.vsFpm = 0.0;
    auto far = DescentRoute();
    far.wpts[2].lat = 32.0;  // path here is far above the aircraft: before TOD
    const auto& tod = todCore.update(s, far, 0.05, 2.0, true);
    Check(tod.passThrough && !tod.takeover && !todCore.pitchCommandValid(),
          "level flight before TOD must not start a descent");
    Check(tod.source == "ROUTE HOLD", "level flight before TOD reports ROUTE HOLD");

    // Live 12-13: the native A333 had already established a descent, but the
    // continuous-profile branch kept returning ROUTE HOLD because its path was
    // still above the aircraft.  The same route and core must leave the hold as
    // soon as a real descent exists; merely changing the displayed source is
    // not enough, absolute-pitch takeover must engage.
    s.vsFpm = -1500.0;
    const auto& established = todCore.update(s, far, 0.05, 2.0, true);
    Check(established.active && established.pathBased && established.takeover &&
              !established.passThrough && todCore.pitchCommandValid(),
          "established descent must escape the pre-TOD hold and take over pitch");
    Check(established.source != "ROUTE HOLD" && established.requiredVsFpm < 0.0,
          "established descent keeps a descending path command, not ROUTE HOLD");
    Check(established.requiredVsFpm > s.vsFpm,
          "aircraft below the extrapolated path recovers with a shallower descent");
}

void TestEstablishedDescentTakeoverAndSlew() {
    a333::VnavCore core;
    const auto s = DescentState();
    const auto r = DescentRoute();
    const auto& out = core.update(s, r, 0.05, 2.0, true);
    Check(out.active && out.pathBased && out.takeover && !out.passThrough,
          "valid established descent engages absolute-pitch takeover");
    Check(core.pitchCommandValid(), "takeover produces an absolute pitch command");
    Check(out.requiredVsFpm < 0.0 && out.pitchTargetDeg < 2.0,
          "descent path generates a descending VS/pitch target");
    Near(core.pitchOutDeg(), 1.85, 0.02,
         "first pitch output is seeded and rate-limited to 3 deg/s");
    Check(core.pitchOutDeg() <= 2.0 && core.pitchOutDeg() >= 1.8,
          "first takeover frame cannot step the FD pitch");

    core.release();
    Check(!core.pitchCommandValid(), "release immediately removes pitch authority");
}

void TestSelectedAltitudeLevelOff() {
    a333::VnavCore core;
    auto s = DescentState();
    auto r = DescentRoute();
    core.update(s, r, 0.05, 2.0, true);
    Check(core.pitchCommandValid(), "precondition: descent takeover engaged");

    // At 20050 ft with 20000 selected, the route would descend below the FCU.
    // Keep the established takeover for the smooth level-off, commanding 0 fpm.
    r.wpts[1].lat = 30.0 + 10.0 / 60.0;
    r.wpts[2].lat = 30.0 + 40.0 / 60.0;
    s.altFt = 20050.0;
    s.vsFpm = -50.0;
    s.selectedAltFt = 20000.0;
    auto out = core.update(s, r, 0.05, 2.0, true);
    Check(out.takeover && out.targetAltFt == 20000.0 && out.requiredVsFpm == 0.0,
          "FCU selected altitude clamps descent and commands level-off");

    core.update(s, r, 0.5, 2.0, true);
    out = core.update(s, r, 0.5, 2.0, true);
    Check(!out.takeover && out.passThrough && !core.pitchCommandValid(),
          "sustained FCU level-off releases takeover back to the model");
}

void TestInvalidProfilesAndReset() {
    a333::VnavCore noAltCore;
    auto s = DescentState();
    auto r = DescentRoute();
    r.wpts[2].altValid = false;
    const auto& noAlt = noAltCore.update(s, r, 0.05, 2.0, true);
    Check(noAlt.passThrough && !noAlt.takeover && !noAltCore.pitchCommandValid(),
          "route without a usable altitude target cannot take over");

    a333::VnavCore badCore;
    r = DescentRoute();
    r.wpts[1].lat = 30.1;
    r.wpts[2].lat = 30.2;
    r.wpts[2].altFt = 500;  // >1000 ft/NM from 25000 ft: implausible path
    const auto& bad = badCore.update(s, r, 0.05, 2.0, true);
    Check(bad.passThrough && !bad.takeover && !badCore.pitchCommandValid(),
          "absurd low-altitude short-distance path cannot take over");

    a333::VnavCore resetCore;
    r = DescentRoute();
    resetCore.update(s, r, 0.05, 2.0, true);
    Check(resetCore.pitchCommandValid(), "precondition: reset test had takeover");
    resetCore.reset();
    Check(!resetCore.pitchCommandValid() && resetCore.pitchOutDeg() == 0.0,
          "reset clears old absolute-pitch takeover state");
    const auto& off = resetCore.update(s, r, 0.05, 2.0, false, "AP off");
    Check(off.passThrough && !off.takeover && !resetCore.pitchCommandValid(),
          "external gate loss releases immediately and stays pass-through");
}

void TestCdiLegGate() {
    using a333::CdiMatchesRouteLeg;
    using a333::StraightHomingBankDeg;
    using a333::StraightLegXtkRightNm;

    // Healthy leg: TO, course on the route leg.
    Check(CdiMatchesRouteLeg(true, 1, 338.1, 338.0, 10.0),
          "CDI on the route leg is trusted");
    Check(CdiMatchesRouteLeg(true, 1, 359.0, 1.0, 10.0),
          "course comparison wraps at 360");
    Check(!CdiMatchesRouteLeg(true, 2, 338.1, 338.1, 10.0),
          "FROM state is never trusted");
    Check(!CdiMatchesRouteLeg(true, 1, 248.8, 338.1, 10.0),
          "flipped-back course is not trusted");
    Check(!CdiMatchesRouteLeg(false, 1, 338.1, 338.1, 10.0),
          "invalid CDI is not trusted");

    // Live 2026-12-16 0.6.28, t=591.1: FMS flipped the course 338.1 -> 248.8
    // (ft=2), CDI xtk -12.365 NM against a route xtk of 2.648 NM.
    const double cdiXtkNm = -12.365;
    const double routeXtkNm = -2.648;   // l.xtkNm, right-of-course convention
    const bool cdiOnLeg =
        CdiMatchesRouteLeg(true, 2, 248.8, 338.1, 10.0);
    Check(!cdiOnLeg, "live frame: the stale CDI is rejected");
    Check(StraightLegXtkRightNm(false, cdiOnLeg, cdiXtkNm, routeXtkNm) ==
              routeXtkNm,
          "stale CDI cross-track must not reach the homing law");
    const double bank = StraightHomingBankDeg(3.4, 330.0,
                                              StraightLegXtkRightNm(
                                                  false, cdiOnLeg, cdiXtkNm,
                                                  routeXtkNm),
                                              9.40, 1.4, 1.5, 25.0);
    Check(bank > 20.0, "route cross-track commands a real intercept");
    // Fallback proof: with the gate disabled the same frame reproduces the
    // logged 4.8 deg command, i.e. the aircraft pinned 30 deg off the route.
    const double staleBank = StraightHomingBankDeg(
        3.4, 330.0, StraightLegXtkRightNm(false, true, cdiXtkNm, routeXtkNm),
        9.40, 1.4, 1.5, 25.0);
    Near(staleBank, 4.8, 0.2, "gate disabled reproduces the logged 4.8 deg");

    // Unchanged behaviour while the CDI is healthy / the route is held.
    Check(StraightLegXtkRightNm(false, true, -0.19, 0.5) == 0.19,
          "healthy CDI cross-track still drives the law");
    Check(StraightLegXtkRightNm(true, true, -0.19, 0.5) == 0.5,
          "route hold keeps the route cross-track");
}

// ---- 过点判定（插件自己的航点判定，UpdateTrack / InitTrack 共用） --------------
void TestTrackLegPassed() {
    using a333::TrackLegPassed;
    Check(TrackLegPassed(10.0, 9.95),
          "projection 0.05 NM short of the fix is passed");
    Check(!TrackLegPassed(10.0, 9.80), "0.20 NM short is not passed yet");
    Check(TrackLegPassed(10.0, 11.0), "beyond the fix is passed");
    Check(!TrackLegPassed(0.4, 0.45),
          "a 0.4 NM leg is never passed by projection");
}

// ---- 直线段提前回正 -----------------------------------------------------------
// 实飞 0.6.38（t=347~359）：切入航向上 25° 坡度一直保持到航向已过 13°，随后滚平
// 又滑了 10°，航向总共过了 23°。新律要把"滚平期间还会转过的航向"从误差里扣掉。
void TestRollOutAnticipation() {
    using a333::RollOutHeadingDeg;
    using a333::StraightHomingBankDeg;
    Near(RollOutHeadingDeg(25.0, 269.0, 2.0), 11.8, 0.3,
         "25 deg of bank at 269 kt still turns ~12 deg while rolling out");
    // 实飞那一帧：航向 345.7，目标航迹 368.6（左侧 0.51 NM 的切入），坡度 +25。
    const double oldBank = StraightHomingBankDeg(340.6, 345.7, -0.507, 2.84,
                                                 1.4, 1.5, 25.0);
    const double newBank = StraightHomingBankDeg(340.6, 345.7, -0.507, 2.84,
                                                 1.4, 1.5, 25.0, 25.0, 269.0,
                                                 2.0);
    Near(oldBank, 25.0, 0.01, "the old law was still pinned at the limit");
    Check(newBank > 10.0 && newBank < 20.0,
          "the bank must already be coming off while 23 deg remain");
    // 误差正好等于滚平航向：现在就应当回正。
    Near(StraightHomingBankDeg(340.6, 356.77, -0.507, 2.84, 1.4, 1.5, 25.0,
                               25.0, 269.0, 2.0),
         0.0, 0.3, "roll out starts one roll-out heading before the target track");
    // 背向目标转（坡度与误差反向）不提前。
    Near(StraightHomingBankDeg(340.6, 345.7, -0.507, 2.84, 1.4, 1.5, 25.0,
                               -25.0, 269.0, 2.0),
         25.0, 0.01, "no anticipation while turning away from the target");
    // 小坡度几乎不受影响；不给坡度（默认参数）时与旧律完全一致。
    Near(StraightHomingBankDeg(340.6, 335.6, 0.0, 3.0, 1.4, 1.5, 25.0, 3.0,
                               269.0, 2.0),
         7.0, 0.3, "a 3 deg bank barely changes the command");
    Check(StraightHomingBankDeg(340.6, 335.6, 0.0, 3.0, 1.4, 1.5, 25.0) ==
              StraightHomingBankDeg(340.6, 335.6, 0.0, 3.0, 1.4, 1.5, 25.0, 0.0,
                                    269.0, 2.0),
          "bank 0 keeps the previous law");
}

// ---- 直线归航的参考航向：引导的 xtk 安全网已经加了拦截角，不能再算第二次 ----------
// 实飞 2026-12-19 HOLD→DIR（OMUDI）：错误的直飞线上 rx 涨到 15+ NM 后，引擎的
// straight-leg safety net 生效，desiredCourseMagDeg = base - 30°（日志 cur=282.9 而
// route course=312.86）。BankTarget 又把 3.059 NM 的 xtk 换算成 -30° 再减一次，
// 目标航迹变成 252.86°，正好等于当时航迹 → cmd=0，飞机保持平行偏航、航向"卡死"。
void TestStraightHomingSafetyNetOnce() {
    using a333::StraightHomingBankDeg;
    using a333::StraightLegHomingReferenceMagDeg;
    lvnv::LnavResult l;
    l.baseCourseMagDeg = 312.86;
    l.desiredCourseMagDeg = 282.86;   // base - 30: engine already intercepted
    l.xtkSafetyNetActive = true;
    l.xtkNm = 3.059;                  // log rx = -3.059 → right of route
    l.distanceNm = 45.24;
    const double trackMag = 252.86;   // log L trk=252.9
    Near(StraightLegHomingReferenceMagDeg(l), 312.86, 0.01,
         "with the safety net engaged the homing reference must be the pure leg course");
    const double fixedBank =
        StraightHomingBankDeg(StraightLegHomingReferenceMagDeg(l), trackMag,
                              l.xtkNm, l.distanceNm, 1.4, 1.5, 25.0, 0.11,
                              314.0, 2.0);
    Check(fixedBank > 20.0,
          "using the pure course must command a firm right turn back to the direct line");
    const double oldBank =
        StraightHomingBankDeg(l.desiredCourseMagDeg, trackMag, l.xtkNm,
                              l.distanceNm, 1.4, 1.5, 25.0, 0.11, 314.0, 2.0);
    Near(oldBank, 0.0, 0.5,
         "the old reference (desiredCourseMagDeg) reproduces the logged wings-level frame");
    // 安全网未生效时仍沿用引擎的 desiredCourse（例如日后重新启用的 CDI 收敛项）。
    l.xtkSafetyNetActive = false;
    l.desiredCourseMagDeg = 300.0;
    Near(StraightLegHomingReferenceMagDeg(l), 300.0, 0.01,
         "without the safety net the engine desired course is still the reference");
}

// 同一帧的引擎回归：正确的 OMUDI 直飞几何 + 实际 CDI 数据。引擎已经因为
// rx≈2.7 NM 触发安全网并弯了 desired course，此时归航必须仍给出明显右转，
// 而不是旧路线下的 cur=282.9 / trk=252.9 / cmd=0。
void TestHoldDirGuidanceSnapshot() {
    lvnv::RouteSnapshot r;
    r.valid = true;
    r.sourceRoute = true;
    lvnv::RouteWaypoint w0, w1, w2;
    w0.lat = 33.435769;
    w0.lon = 119.095008;
    w0.posValid = true;
    w1.lat = 33.970555556;
    w1.lon = 118.266666667;
    w1.posValid = true;
    w1.id = "OMUDI";
    w2.lat = 34.088888889;
    w2.lon = 118.163611111;
    w2.posValid = true;
    w2.id = "SAGIP";
    r.wpts = {w0, w1, w2};
    r.wptCount = 3;
    lvnv::RouteLeg leg0;
    leg0.firstWpt = 0;
    leg0.lastWpt = 1;
    leg0.inboundCourseValid = true;
    leg0.inboundCourseTrueDeg =
        lvnv::bearingTrue(w0.lat, w0.lon, w1.lat, w1.lon);
    lvnv::RouteLeg leg1;
    leg1.firstWpt = 1;
    leg1.lastWpt = 2;
    r.legs = {leg0, leg1};
    r.legCount = 2;
    r.activeWpt = 1;
    r.activeLeg = 0;
    r.nextLeg = 1;

    lvnv::AircraftState ac;
    ac.valid = true;
    ac.onGround = false;
    ac.apEngaged = true;
    ac.lnavModeDetected = true;
    ac.lat = 33.587883;
    ac.lon = 118.948998;
    ac.trackTrueDeg = 246.2;
    ac.magVarDeg = 6.63;
    ac.gsKts = 313.0;
    ac.bankDeg = 0.11;
    ac.altFt = 34116.0;
    ac.iasKts = 273.0;

    lvnv::CdiInput cdi;   // 实飞 t=3231.7 的 FMS CDI（该时刻的 course 仍是 299.4）
    cdi.valid = true;
    cdi.xtkValid = true;
    cdi.courseMagDeg = 299.4;
    cdi.distanceNm = 41.05;
    cdi.xtkNm = 8.143;
    cdi.fromTo = 1;

    lvnv::Config cfg;
    cfg.enableVnav = false;
    cfg.lnavTurnMode = 1.0;
    cfg.lnavTurnLatch = true;
    cfg.lnavTurnBankDeg = 22.0;
    cfg.lnavTurnBankHighDeg = 22.0;
    cfg.lnavTurnBankLowKts = 180.0;
    cfg.lnavTurnBankHighKts = 260.0;
    cfg.lnavTurnFdKTrack = 1.6;
    cfg.lnavTurnFdKTrackEntry = 0.5;
    cfg.lnavBankKTrack = 1.4;
    cfg.lnavBankKXtk = 1.5;
    cfg.lnavBankMaxDeg = 25.0;
    cfg.lnavMaxBankDeg = 25.0;
    cfg.lnavMaxCourseErrorDeg = 60.0;
    cfg.lnavXtkControlEnable = 0.0;
    cfg.lnavCdiConvergeEnable = 0.0;
    cfg.lnavAllowCdiFallback = false;

    lvnv::Guidance guidance;
    const lvnv::LnavResult out = guidance.computeLnav(ac, r, cdi, cfg);
    Check(out.active && out.routeBased && out.source == "ROUTE",
          "the corrected OMUDI direct route must stay the guidance source");
    Near(out.baseCourseMagDeg, 314.67, 0.4,
         "the route course must be the ac->OMUDI bearing, not the FMS 299.4");
    Check(out.xtkSafetyNetActive,
          "route xtk of about 2.7 NM engages the straight-leg safety net");
    Near(out.xtkNm, 2.70, 0.25,
         "the aircraft is about 2.7 NM right of the real OMUDI direct line");
    Check(out.desiredCourseMagDeg < out.baseCourseMagDeg - 10.0,
          "the engine has already bent desiredCourseMagDeg with its intercept");
    const double trackMag = lvnv::magneticFromTrue(ac.trackTrueDeg, ac.magVarDeg);
    const double bank = a333::StraightHomingBankDeg(
        a333::StraightLegHomingReferenceMagDeg(out), trackMag, out.xtkNm,
        out.distanceNm, cfg.lnavBankKTrack, cfg.lnavBankKXtk, cfg.lnavBankMaxDeg,
        ac.bankDeg, ac.gsKts, 2.0);
    Check(bank > 20.0,
          "the corrected reference must command a firm right turn from the logged stuck state");
}

// ---- DIR 后（T-P 还在）在 DIR 目标上插入 HOLD：必须照常移交 -------------------
// 实飞 2026-12-19 第二轮（build 1.0.2）：t=2160.4 DIR DALIM → t=2211 FPLN 第 1 页仍显示
// T-P，DALIM 下面插入 C349°/TRK187°/63 + HOLD R；t=2320.5 CDI 距离 1.67 NM 时插件仍
// src=ROUTE、从未输出 HOLD handover。原因：DIR 分支不跑 leg tracking（g_track 无效），
// 旧逻辑用 g_track.fixId 取 activeId，且 !dirPressed 又把 T-P 当作新 DIR 拒掉。
void TestHoldHandoverAfterDir() {
    using a333::HoldArmedUnderDir;
    using a333::HoldHandoverActiveFix;
    using a333::HoldReleasedByDir;

    // 实际日志页面（t=2320.5，CDU 第 1 页）：T-P 仍在，DALIM 后有 HOLD R。
    const a333::FplnPage page = a333::ParseFpln({
        " FROM            1145 \xE2\x86\x90",
        "         UTC  SPD/ALT",
        "T-P     ----  272/ FL341",
        "        BRG350\xC2\xB0   2",
        "DALIM   0356 *273/ FL341",
        " C349\xC2\xB0  TRK187\xC2\xB0  63",
        "HOLD R  0404 *273/   \"",
        " W157   TRK344\xC2\xB0  52",
        "TUMLO   0410    \"/   \"",
        " W157   TRK350\xC2\xB0  47NM",
        "AGOGU   0416    \"/   \"",
        "DEST     UTC  DIST  EFOB",
        "ZBAA    0441   295  -1.1",
    });
    Check(page.holds.size() == 1 && page.holds[0].fix == "DALIM",
          "the HOLD row below the C349/TRK187 data must belong to DALIM");
    int dalim = -1;
    for (int i = 0; i < static_cast<int>(page.items.size()); ++i) {
        if (!page.items[i].leg && page.items[i].ident == "DALIM") dalim = i;
    }
    Check(dalim >= 0, "DALIM must be in the parsed page");
    int afterHold = -1;
    for (int i = dalim + 1; i < static_cast<int>(page.items.size()); ++i) {
        if (page.items[i].leg) {
            afterHold = i;
            break;
        }
    }
    Check(afterHold >= 0 && page.items[afterHold].course == 344 &&
              page.items[afterHold].dist == 52,
          "the leg after the HOLD row (TRK344/52 to TUMLO) must become postCourse");
    bool fakeHoldLeg = false;
    for (const auto& item : page.items) {
        if (item.leg && item.course == 187) fakeHoldLeg = true;
    }
    Check(!fakeHoldLeg, "the hold pattern leg (C349/TRK187/63) must not remain as a route leg");

    // 活动航点：DIR 生效时取 DIR 目标，即使 g_track 无效/还是旧点。
    Check(HoldHandoverActiveFix(true, "DALIM", false, "") == "DALIM",
          "with DIR active the DIR target is the active fix (g_track invalid)");
    Check(HoldHandoverActiveFix(true, "DALIM", true, "ABTUB") == "DALIM",
          "the DIR target wins over a stale tracked fix");
    Check(HoldHandoverActiveFix(false, "DALIM", true, "PIMOL") == "PIMOL",
          "without DIR the tracked leg fix is still the active fix");
    Check(HoldHandoverActiveFix(false, "DALIM", false, "") == "",
          "without DIR or a tracked leg there is no active fix");

    // 新场景：HOLD 在 DIR 的 T-P 仍显示时插入；同一 T-P 不能下一帧又把移交撤掉。
    Check(HoldArmedUnderDir(true, true, "DALIM", "DALIM"),
          "a hold at the active DIR target is armed under DIR");
    Check(!HoldArmedUnderDir(true, false, "DALIM", "DALIM"),
          "a hold armed after T-P has gone is not under DIR");
    Check(!HoldArmedUnderDir(true, true, "DALIM", "AGOGU"),
          "a hold at another fix is not under this DIR");
    Check(!HoldReleasedByDir(true, "DALIM", true, "DALIM"),
          "the same T-P that armed the hold must not release it next frame");
    Check(HoldReleasedByDir(true, "DALIM", true, "TUMLO"),
          "a new DIR to another target still releases the hold handover");
    Check(HoldReleasedByDir(false, "", true, "DALIM"),
          "HOLD -> DIR (ordinary handover, fromDir=false) still releases at once");
    Check(HoldReleasedByDir(false, "", true, "PIMOL"),
          "a DIR to a fix near the old hold fix still releases");
    Check(!HoldReleasedByDir(true, "DALIM", false, ""),
          "no DIR marker does not release an active hold handover");
}

// ---- 离场 overfly：DE34L△ 不能当普通 fly-by 提前转弯 + 动态 BRG 不是换页 --------
// 实飞 2026-12-19 1.0.3 ZSPD RWY34L（build 1.0.2 之后的下一趟）：FPLN 页
//   ZSPD34L / PIKAS1 BRG350° 1 / DE34LΔ / H348° TRK348° 0 / 500 /
//   PIKAS1 TRK015° 13 / HSH← ...
// LNAV 于 t=222.4 在 868 ft、距 DE34L 0.53 NM 处接通；插件把 DE34L 的 Δ(overfly)
// 忽略成 fly-by，立刻压到 25° 右坡度提前转，过点后航迹冲到 35°（目标 15°）再
// 反打到 3.5° —— 用户：“离场时会突然大角度甩一下”。
// 同一时段（t=234~235.8）CDU 的 BRG 预测值每 0.3 s 都在变，扫描把同一页当作
// 6 个新页，提交了 rows=48（8 行 ×6），下一段被读成反向的 DE34L（outbound 194.7）。
void TestDepartureOverflyAndPageIdentity() {
    const a333::CduRows rowsA = {
        " FROM            1145 ",
        "         UTC  SPD/ALT",
        "ZSPD34L 0541  ---/ -----",
        " PIKAS1 BRG350\xC2\xB0   1",
        "DE34L\xCE\x94  0542  250/   51",
        " H348\xC2\xB0  TRK348\xC2\xB0   0",
        "500     0542  250/*  500",
        " PIKAS1 TRK015\xC2\xB0  13",
        "HSH\xE2\x86\x90    0545  250/  85",
        " (SPD)            3",
        "(LIM)   0546  250/ 10000",
    };
    const a333::FplnPage pa = a333::ParseFpln(rowsA);
    int de34 = -1, hsh = -1;
    for (int i = 0; i < static_cast<int>(pa.items.size()); ++i) {
        if (pa.items[i].ident == "DE34L") de34 = i;
        if (pa.items[i].ident == "HSH") hsh = i;
    }
    Check(de34 > 0 && pa.items[de34].overfly,
          "DE34L with U+0394 delta must be recorded as an overfly fix");
    Check(de34 > 0 && pa.items[de34 - 1].leg && pa.items[de34 - 1].course == 350,
          "the leg above DE34L must be the 350 deg leg ending at it");
    Check(hsh >= 0 && !pa.items[hsh].overfly,
          "HSH with a procedure arrow is marked but is not an overfly fix");
    Check(pa.items[hsh].marked, "the arrow still marks HSH as a procedure exit");

    // 同一页、仅活动腿的 BRG/rounded distance 随飞行变化：原始文本不同，但页身份必须相同。
    a333::CduRows rowsB = rowsA;
    rowsB[3] = " PIKAS1 BRG328\xC2\xB0   0";
    Check(a333::CduSignature(rowsA) != a333::CduSignature(rowsB),
          "raw CDU text really differs when the live BRG prediction moves");
    Check(a333::FplnPageIdentity(rowsA) == a333::FplnPageIdentity(rowsB),
          "the same page with a different live BRG/distance must keep one identity");
    a333::CduRows rowsC = rowsA;
    rowsC[8] = "HSI\xE2\x86\x90    0545  250/  85";
    Check(a333::FplnPageIdentity(rowsA) != a333::FplnPageIdentity(rowsC),
          "a real waypoint edit must change the page identity");
}

// 实飞 2026-12-19 1.0.4 (HSH HOLD AT HSH)：FMS 在 HSH 后自动显示 (LIM) 高度限制行，
//   500 / PIKAS1 BRG016 6 / HSH / (SPD) 2 / (LIM) 0626 250/10000 /
//   C014° TRK187° 27 / HOLD R ...
// 旧解析让带括号的 (LIM) 成为 "HOLD 上一行" 的航点 → hold.fix="(LIM)"。于是即使
// CDI 距离到 HSH 早已 <3 NM、g_track.fixId=HSH、g_holds 也有1条，activeId=HSH 永远
// 匹配不到 (LIM) → 没有 HOLD handover，插件继续自己飞完整条 HSH→PD507 转弯。
void TestHoldFixSkipsPlaceholderRows() {
    const a333::CduRows rows = {
        " FROM            1145 \xE2\x86\x92",
        "         UTC  SPD/ALT",
        "500     0623  250/*  500",
        " PIKAS1 BRG016\xC2\xB0   6",
        "HSH     0626  250/  8789",
        " (SPD)            2",
        "(LIM)   0626  250/ 10000",
        " C014\xC2\xB0  TRK187\xC2\xB0  27",
        "HOLD R  0628    \"/   \"",
        " PIKAS1 TRK266\xC2\xB0  12NM",
        "PD507   0631  250/*FL142",
    };
    const a333::FplnPage p = a333::ParseFpln(rows);
    Check(p.holds.size() == 1, "the committed HSH HOLD page has one hold");
    Check(p.holds[0].fix == "HSH",
          "HOLD fix must be the last real waypoint HSH, not the (LIM) annotation");
    bool hasLim = false;
    for (const a333::FplnItem& it : p.items) {
        if (it.ident == "(LIM)") hasLim = true;
    }
    Check(hasLim, "the (LIM) row is still kept as a vertical-constraint item");
    Check(a333::detail::IsPlaceholderPseudoWaypoint("(LIM)") &&
              a333::detail::IsPlaceholderPseudoWaypoint("(INTC)") &&
              !a333::detail::IsPlaceholderPseudoWaypoint("HSH"),
          "placeholder classification accepts parenthesized pseudo-fixes only");
    // HoldHandoverActiveFix returns HSH after track init; with the corrected
    // hold.fix the <3 NM handover comparison can now match.
    Check(a333::HoldHandoverActiveFix(false, "", true, "HSH") ==
              p.holds[0].fix,
          "active HSH matches the parsed hold fix for handover");
}

// 实飞 2026-12-19 1.0.4：DIR PD507 已过点（DIR exit），但 FPLN 还残留 T-P→PD507。
// 飞机关闭 DIR 后沿 SS200 飞，<3 NM 时 HOLD handover SS200 本应交给 native LNAV；
// 旧代码仍把残留 T-P 当新 DIR，于是下一帧 `HOLD release SS200 (DIR PD507)`，随后又
// handover……每帧来回（日志5秒内388对）。完成过的 DIR 标记必须只算 stale，不算新命令。
void TestHoldAfterCompletedDirNotReleasedByStaleMarker() {
    using a333::HoldDirMarkerIsStale;
    using a333::HoldReleasedByDir;
    Check(HoldDirMarkerIsStale(true, "PD507", "PD507"),
          "the completed DIR's leftover T-P marker is stale");
    Check(!HoldDirMarkerIsStale(true, "PD507", ""),
          "without a completed DIR the marker is live");
    Check(!HoldDirMarkerIsStale(true, "XUTGU", "PD507"),
          "a marker for another target is a new DIR command");
    Check(!HoldDirMarkerIsStale(false, "", "PD507"),
          "no T-P marker is not stale DIR");

    // Handover SS200 (fromDir=false because DIR already exited).  The visible
    // T-P still says PD507; with the stale suppression effective dirPressed is
    // false, so HoldReleasedByDir must not release it.
    const bool effectiveDirPressed =
        !HoldDirMarkerIsStale(true, "PD507", "PD507");
    Check(!HoldReleasedByDir(false, "", effectiveDirPressed, "PD507"),
          "stale T-P after DIR exit must not release the SS200 hold handover");
    Check(HoldReleasedByDir(false, "", true, "XUTGU"),
          "a genuinely new DIR to another target still releases the handover");
}

// 同一帧（t=222.4，870 ft，DE34L 前方 0.53 NM）：把下一段 HSH 交给引擎时，它会
// 把 DE34L 当 fly-by 立刻计划 24.5° 转弯（turnBankValid/flybyArcActive 且 >10° 坡度）；
// 对 Δ 终点隐藏 nextLeg 后必须继续直线飞向 DE34L，不得提前压坡度。
void TestDepartureOverflyGuidanceSnapshot() {
    const double deLat = 31.15895, deLon = 121.811772222;
    const double hshLat = 31.368333333, hshLon = 121.846666667;
    const double magVar = 6.54;
    const double courseTrue = lvnv::trueFromMagnetic(350.0, magVar);
    double startLat = 0.0, startLon = 0.0;
    lvnv::destinationPoint(deLat, deLon, courseTrue + 180.0, 40.0, startLat,
                           startLon);
    lvnv::RouteSnapshot r;
    r.valid = true;
    r.sourceRoute = true;
    lvnv::RouteWaypoint w0, w1, w2;
    w0.lat = startLat;
    w0.lon = startLon;
    w0.posValid = true;
    w1.lat = deLat;
    w1.lon = deLon;
    w1.posValid = true;
    w1.id = "DE34L";
    w2.lat = hshLat;
    w2.lon = hshLon;
    w2.posValid = true;
    w2.id = "HSH";
    r.wpts = {w0, w1, w2};
    r.wptCount = 3;
    lvnv::RouteLeg leg0;
    leg0.firstWpt = 0;
    leg0.lastWpt = 1;
    leg0.inboundCourseValid = true;
    leg0.inboundCourseTrueDeg = lvnv::bearingTrue(startLat, startLon, deLat, deLon);
    lvnv::RouteLeg leg1;
    leg1.firstWpt = 1;
    leg1.lastWpt = 2;
    r.legs = {leg0, leg1};
    r.legCount = 2;
    r.activeWpt = 1;
    r.activeLeg = 0;

    lvnv::AircraftState ac;
    ac.valid = true;
    ac.onGround = false;
    ac.apEngaged = true;
    ac.lnavModeDetected = true;
    ac.lat = 31.150486;
    ac.lon = 121.814779;
    ac.trackTrueDeg = 342.6;
    ac.magVarDeg = magVar;
    ac.gsKts = 124.0;
    ac.bankDeg = 0.10;
    ac.altFt = 870.0;
    ac.iasKts = 144.0;

    lvnv::CdiInput cdi;
    cdi.valid = true;
    cdi.xtkValid = true;
    cdi.courseMagDeg = 348.6;
    cdi.distanceNm = 0.53;
    cdi.xtkNm = 0.009;
    cdi.fromTo = 1;

    lvnv::Config cfg;
    cfg.enableVnav = false;
    cfg.lnavTurnMode = 1.0;
    cfg.lnavTurnLatch = true;
    cfg.lnavTurnBankDeg = 22.0;
    cfg.lnavTurnBankHighDeg = 22.0;
    cfg.lnavTurnBankLowKts = 180.0;
    cfg.lnavTurnBankHighKts = 260.0;
    cfg.lnavTurnFdKTrack = 1.6;
    cfg.lnavTurnFdKTrackEntry = 0.5;
    cfg.lnavBankKTrack = 1.4;
    cfg.lnavBankKXtk = 1.5;
    cfg.lnavBankMaxDeg = 25.0;
    cfg.lnavMaxBankDeg = 25.0;
    cfg.lnavMaxCourseErrorDeg = 60.0;
    cfg.lnavXtkControlEnable = 0.0;
    cfg.lnavCdiConvergeEnable = 0.0;
    cfg.lnavAllowCdiFallback = false;

    r.nextLeg = -1;   // what BuildRouteFromBook now does at an overfly endpoint (DE34L Δ)
    lvnv::Guidance off;
    const lvnv::LnavResult noNext = off.computeLnav(ac, r, cdi, cfg);
    Check(noNext.active && noNext.routeBased,
          "overfly route must stay on the parsed route to DE34L");
    Check(!noNext.turnBankValid && !noNext.flybyArcActive && noNext.turnArcTotalDeg == 0.0,
          "overfly endpoint must not open a fly-by arc before the fix is crossed");
    Near(noNext.desiredCourseMagDeg, 349.5, 1.5,
         "before the overfly fix the aircraft keeps flying the 350 deg runway course");

    r.nextLeg = 1;    // what the old route exposed: DE34L -> HSH crossed as an ordinary fly-by
    lvnv::Guidance on;
    const lvnv::LnavResult withNext = on.computeLnav(ac, r, cdi, cfg);
    Check(withNext.turnBankValid && withNext.flybyArcActive &&
              withNext.turnArcTotalDeg > 20.0 && std::abs(withNext.turnBankDeg) > 10.0,
          "exposing HSH as next at DE34L reproduces the early 25 deg bank before DER");
}

// ---- 大角度 HOLD→DIR：30° 拦截追不上固定线，需要 45° direct 截获 ----------------
// 实飞 1.0.3 2026-12-19（本轮）HOLD UNTAN 中打 DIR，最终 FPLN 插入的是 T-P→UNTAN
// （18.8 NM）。进入 DIR 时还带着右转、航迹约 95°，而起点到 UNTAN 的磁航向约 217.2°；
// 600 多节的转弯把飞机带到固定线左侧 11.9 NM。30° 拦截角在只剩 16 NM 时追不回来，
// 飞机跟着 247.1° 的拦截航迹一直飞：t=1800 起 cur=trk=247.1、err=0、cmd=0，到
// t=1893.7 离 UNTAN 直线 4.13 NM 时仍有 res.xtk=-4.07 NM，完全没有截获、也无法
// 触发 DIR exit（through 要 offTrack<2 NM、dToFix<3）→ 航向“卡死”。
// DIR 是点到点的 direct approach，用引擎的 lnavDirectInterceptDeg=45；普通航路仍用30。
void TestHoldDirLargeTurnCapture() {
    using a333::StraightHomingBankDeg;
    const double startLat = 32.474279, startLon = 120.472572;   // t=1595.2 D.start
    const double fixLat = 32.203888889, fixLon = 120.284444444; // UNTAN
    const double mv = 6.67;
    const double courseMag =
        lvnv::magneticFromTrue(lvnv::bearingTrue(startLat, startLon, fixLat, fixLon), mv);
    Near(courseMag, 217.2, 0.25, "UNTAN direct leg starts at 217.2 deg magnetic");

    // t=1893.7 实飞末帧：cur/trk=247.1，res.xtk=-4.072 NM (L rx=+4.072)，dist=4.13。
    const double trackMag = 247.1;
    const double xtkRight = -4.072;
    const double oldBank = StraightHomingBankDeg(courseMag, trackMag, xtkRight, 4.13,
                                                 1.4, 1.5, 25.0, 0.0, 321.0, 2.0,
                                                 30.0);
    const double dirBank = StraightHomingBankDeg(courseMag, trackMag, xtkRight, 4.13,
                                                 1.4, 1.5, 25.0, 0.0, 321.0, 2.0,
                                                 45.0);
    Check(std::abs(oldBank) < 1.0,
          "30 deg intercept at 4.07 NM xTK / 4.13 NM from fix gives ~0 bank: the stuck frame");
    Check(dirBank > 18.0 && dirBank <= 25.0,
          "45 deg DIR intercept turns right at the same stuck frame instead of freezing");
    Check(std::abs(oldBank - StraightHomingBankDeg(courseMag, trackMag, xtkRight, 4.13,
                                                   1.4, 1.5, 25.0, 0.0, 321.0, 2.0)) < 1e-9,
          "the default intercept cap for ordinary route legs remains 30 deg");
}

// ---- DIR 重锁几何 -----------------------------------------------------------
// 实飞 2026-12-18 LUPMI：FMS 的直飞线从按下 DIR 的位置出发，FMS 把 CDI 切到直飞
// 航段时飞机已经偏在线外 0.67 NM。重锁必须从飞机当前位置出发，把目标点放到 FMS
// 直飞线上；沿航向从飞机位置直接投影出来的目标点会平行偏在线外 0.67 NM。
void TestDirRelockGeometry() {
    using a333::DirRelockFromCdi;
    const double acLat = 29.261791;
    const double acLon = 91.697778;
    const double magVar = 0.16;
    const double courseMag = 80.5;
    const double courseTrue = lvnv::trueFromMagnetic(courseMag, magVar);
    const double dist = 68.9;
    const double xtkLeft = 0.67;

    // FMS 直飞线的参考线：过飞机垂足、沿 FMS 航向。xtkLeft > 0 = 飞机在线左侧。
    auto fmsLine = [&](double xtk, double& footLat, double& footLon,
                       double& aheadLat, double& aheadLon) {
        const double perp = xtk >= 0.0 ? courseTrue + 90.0 : courseTrue - 90.0;
        lvnv::destinationPoint(acLat, acLon, perp, std::abs(xtk), footLat, footLon);
        lvnv::destinationPoint(footLat, footLon, courseTrue, 100.0, aheadLat,
                               aheadLon);
    };

    const a333::DirRelockGeometry g =
        DirRelockFromCdi(acLat, acLon, courseMag, dist, xtkLeft, magVar, 3.5);
    Check(g.distPlausible, "a 68.9 NM FMS distance must be plausible");
    Near(g.legLenNm, std::sqrt(dist * dist - xtkLeft * xtkLeft), 0.05,
         "the relocked leg must be the FMS along-track distance, not the slant distance");
    double footLat = 0.0, footLon = 0.0, aheadLat = 0.0, aheadLon = 0.0;
    fmsLine(xtkLeft, footLat, footLon, aheadLat, aheadLon);
    Near(lvnv::distanceNm(g.startLat, g.startLon, footLat, footLon), 0.0, 0.01,
         "the relocked leg must start at the foot on the FMS line, not the aircraft");
    Near(lvnv::crossTrackNm(acLat, acLon, footLat, footLon, aheadLat, aheadLon),
         -xtkLeft, 0.01, "reference: the aircraft is xtk left of the FMS line");
    Near(lvnv::crossTrackNm(g.fixLat, g.fixLon, footLat, footLon, aheadLat,
                            aheadLon),
         0.0, 0.01, "the relocked target must sit on the FMS direct line");
    Near(lvnv::normalize180(lvnv::bearingTrue(g.startLat, g.startLon, g.fixLat,
                                              g.fixLon) - courseTrue),
         0.0, 0.05,
         "the relocked leg must run along the FMS course line itself");

    // 飞机在直线右侧：镜像。
    const a333::DirRelockGeometry gr =
        DirRelockFromCdi(acLat, acLon, courseMag, dist, -xtkLeft, magVar, 3.5);
    fmsLine(-xtkLeft, footLat, footLon, aheadLat, aheadLon);
    Near(lvnv::crossTrackNm(gr.fixLat, gr.fixLon, footLat, footLon, aheadLat,
                            aheadLon),
         0.0, 0.01,
         "a target projected for an aircraft right of the line must sit on it");
    Near(lvnv::normalize180(lvnv::bearingTrue(gr.startLat, gr.startLon,
                                              gr.fixLat, gr.fixLon) - courseTrue),
         0.0, 0.05,
         "the mirrored relocked leg must also run along the FMS course line");
    Near(lvnv::distanceNm(gr.startLat, gr.startLon, footLat, footLon), 0.0, 0.01,
         "the mirrored relock must start at its foot on the FMS line");

    // 按下 DIR 后 FMS 距离还是乱的（报过 472 NM）：只取航向，长度沿用进入时的投影。
    const a333::DirRelockGeometry gf =
        DirRelockFromCdi(acLat, acLon, courseMag, 472.0, xtkLeft, magVar, 3.5);
    Check(!gf.distPlausible, "a 472 NM FMS distance must not be plausible");
    Check(gf.startLat == acLat && gf.startLon == acLon,
          "an implausible distance fallback starts from the aircraft");
    Near(gf.legLenNm, 3.5, 0.01,
         "an implausible distance must keep the entry length");
    Near(lvnv::normalize180(lvnv::bearingTrue(gf.startLat, gf.startLon,
                                              gf.fixLat, gf.fixLon) - courseTrue),
         0.0, 0.01, "the fallback leg must follow the FMS course");

    // 实飞 2026-12-19 HOLD→DIR（SUBKU，DIR OMUDI）：CDI course=290.9、xtk=21.16 NM（左）、
    // gps_dme_distance_nm=52.33（到 OMUDI 的直线距离）。旧公式把 52.33 当成沿航迹距离，
    // 从垂足沿 290.9° 跑 52.33 NM，目标点落到 OMUDI 之外 4.4 NM。必须先用
    // sqrt(dist² - xtk²)=47.86 得到沿航迹距离，目标才落在真实的 OMUDI 上。
    const double holdAcLat = 33.435769, holdAcLon = 119.095008;
    const double omudiLat = 33.970555556, omudiLon = 118.266666667;
    const a333::DirRelockGeometry h =
        DirRelockFromCdi(holdAcLat, holdAcLon, 290.9, 52.33, 21.16, 6.63, 0.0);
    Check(h.distPlausible, "the OMUDI DME distance must stay plausible");
    Near(lvnv::distanceNm(h.fixLat, h.fixLon, omudiLat, omudiLon), 0.0, 0.1,
         "large xtk: along-track sqrt(dist^2-xtk^2) must land on OMUDI");
    Check(a333::DirRelockMatchesFix(h, omudiLat, omudiLon),
          "the corrected OMUDI relock target must match the nav-database fix");
    // 旧算法（垂足 + 整段 DME 距离）的落点确实偏 4.4 NM，应被导航库一致性检查拒绝。
    const double holdTrue = lvnv::trueFromMagnetic(290.9, 6.63);
    double oldFootLat = 0.0, oldFootLon = 0.0, oldFixLat = 0.0, oldFixLon = 0.0;
    lvnv::destinationPoint(holdAcLat, holdAcLon, holdTrue + 90.0, 21.16,
                           oldFootLat, oldFootLon);
    lvnv::destinationPoint(oldFootLat, oldFootLon, holdTrue, 52.33, oldFixLat,
                           oldFixLon);
    Near(lvnv::distanceNm(oldFixLat, oldFixLon, omudiLat, omudiLon), 4.4, 0.2,
         "the old foot+DME formula overshot OMUDI by about 4.4 NM");
    a333::DirRelockGeometry oldGeometry;
    oldGeometry.fixLat = oldFixLat;
    oldGeometry.fixLon = oldFixLon;
    oldGeometry.legLenNm = 56.4;
    Check(!a333::DirRelockMatchesFix(oldGeometry, omudiLat, omudiLon),
          "a relock target 4.4 NM from the real fix must be rejected");
    // 2026-12-18 LUPMI 正常重锁（xtk 只有 0.67 NM）仍须通过一致性检查，旧行为不回归。
    Check(a333::DirRelockMatchesFix(g, 29.4375, 92.998611111),
          "the consistent LUPMI relock target must still match its nav fix");
}

// 实飞 1.0.5 2026-12-19：HOLD HSH -> DIR SS200 -> 到达前在 SS200 插 HOLD。
// t=383.2 的 CDI course=251.7、dist=27.28、xtk=5.97（左）。FMS 画的直飞线过 SS200，
// 真方位 251.7−6.61≈245.1°，而飞机在该线左侧 5.97 NM。旧 DirRelock 把新腿 start
// 设成飞机位置 → 插件飞的是 ac→SS 的对角线（真方位257.8），和 FMS 画的线差12.7°，
// 飞机到 t≈480 仍离 FMS 线 6.3 NM。t=442.9 在 SS200 插 HOLD 后 FMS 课线又从
// 251.8→248.4（3.4°，旧10°触发不重锁），ND 显示“1.5L”而插件没反应。
void TestDirRelockFmsDrawnLineAfterHoldAndCourseEdit() {
    using a333::DirRelockFromCdi;
    using a333::DirCourseChangedForRelock;
    const double ssLat = 31.285, ssLon = 121.331666667;

    // t=383.2：刚点 DIR SS200，FMS CDI 已切到直飞线。
    const a333::DirRelockGeometry a =
        DirRelockFromCdi(31.382170, 121.851676, 251.7, 27.28, 5.97, 6.61, 27.3);
    Check(a.distPlausible, "t=383.2 SS200 CDI geometry must be plausible");
    Check(a333::DirRelockMatchesFix(a, ssLat, ssLon),
          "t=383.2 relock must reconstruct SS200");
    Near(a.legLenNm, std::sqrt(27.28 * 27.28 - 5.97 * 5.97), 0.05,
         "t=383.2 along-track FMS line length must be used");
    Near(lvnv::normalize180(
             lvnv::bearingTrue(a.startLat, a.startLon, a.fixLat, a.fixLon) -
             lvnv::trueFromMagnetic(251.7, 6.61)),
         0.0, 0.05, "t=383.2 relocked leg must have the FMS-drawn course 245.1 true");
    Near(lvnv::distanceNm(31.382170, 121.851676, a.startLat, a.startLon), 5.97,
         0.05, "t=383.2 leg starts at the foot 5.97 NM from the aircraft");
    Check(lvnv::distanceNm(a.startLat, a.startLon, 31.382170, 121.851676) > 5.0,
          "t=383.2 must not start the direct leg at the aircraft (old wrong diagonal)");

    // t=442.9：在 SS200 插 HOLD 后 FMS course 251.8→248.4，线整体转了3.4°。
    const a333::DirRelockGeometry b =
        DirRelockFromCdi(31.462647, 121.859647, 248.4, 29.07, 3.451, 6.63, 29.07);
    Check(b.distPlausible, "t=442.9 new FMS line must be plausible");
    Check(a333::DirRelockMatchesFix(b, ssLat, ssLon),
          "t=442.9 relock must still reconstruct SS200 after the HOLD edit");
    Near(lvnv::normalize180(
             lvnv::bearingTrue(b.startLat, b.startLon, b.fixLat, b.fixLon) -
             lvnv::trueFromMagnetic(248.4, 6.63)),
         0.0, 0.05, "t=442.9 relocked leg must have the new FMS course 241.8 true");
    Check(DirCourseChangedForRelock(251.7, 248.4),
          "the 3.4 deg HOLD-edit course change must trigger a DIR relock (old 10 deg did not)");
    Check(DirCourseChangedForRelock(251.7, 251.8) == false,
          "0.1 deg CDI rounding must not re-lock every frame");
    Check(DirCourseChangedForRelock(251.7, 253.0),
          "a >=0.5 deg course change is a recalculated FMS line");

    // 1.0.6 实飞 t=440.6：在 HOLD HSH 中先选 DIR PD507 又改成 SS200。目标变为SS200时
    // CDI 已经是 course249.0 / dist29.25≈navdb29.28 / xtk6.644（左）；旧 DIR entry 只看
    // navdb目标，直接设 start=飞机 → 又飞 ac→SS 的255.5°对角线，而FMS线真方位242.4°。
    // 这种“进入DIR时CDI已与新目标一致且能截获”的情形必须当场采用FMS线垂足。
    const a333::DirRelockGeometry c =
        DirRelockFromCdi(31.408067, 121.884040, 249.0, 29.25, 6.644, 6.61, 29.28);
    Check(a333::DirRelockMatchesFix(c, ssLat, ssLon),
          "t=440.6 DIR-entry CDI line must reconstruct SS200");
    Check(a333::DirRelockLineCapturable(c, 6.644),
          "t=440.6 entry line (xtk6.64 vs along28.49, ~13 deg) is capturable");
    Near(lvnv::normalize180(
             lvnv::bearingTrue(c.startLat, c.startLon, c.fixLat, c.fixLon) -
             lvnv::trueFromMagnetic(249.0, 6.61)),
         0.0, 0.05, "t=440.6 entry FMS line course must be 242.4 true");
    Near(lvnv::distanceNm(31.408067, 121.884040, c.startLat, c.startLon), 6.644,
         0.05, "t=440.6 entry leg must start at the FMS foot 6.64 NM away");
    Near(lvnv::normalize180(
             lvnv::bearingTrue(c.startLat, c.startLon, c.fixLat, c.fixLon) -
             lvnv::bearingTrue(31.408067, 121.884040, c.fixLat, c.fixLon)),
         -13.1, 0.3,
         "t=440.6 FMS line must differ from the old aircraft→target diagonal by ~13 deg");

    // HOLD→DIR UNTAN（1.0.3 t=1595.2）：CDI 的 xtk=17 NM、到目标斜距18.8、沿航迹仅8.07，
    // 需要约65°拦截，超过45°能力。虽然 relock 能重建 UNTAN，也不得在入口采用不可截获的线，
    // 否则1.0.4的45°直接截获修复会失效；保持 aircraft→nav-target 直飞。
    const a333::DirRelockGeometry u =
        DirRelockFromCdi(32.474279, 120.472572, 281.8, 18.82, -17.0, 6.67, 18.83);
    Check(u.distPlausible && a333::DirRelockMatchesFix(u, 32.203888889, 120.284444444),
          "UNTAN entry CDI line reconstructs UNTAN");
    Check(!a333::DirRelockLineCapturable(u, -17.0),
          "UNTAN entry line needs ~65 deg interception and must not be adopted at entry");
    Check(a333::DirRelockLineCapturable(a, 5.97) &&
              a333::DirRelockLineCapturable(b, 3.451),
          "the capturable FMS lines at t=383.2 and t=442.9 remain adoptable");
}

} // namespace

int main() {
    TestSplitLegAcrossPseudoWaypoint();
    TestOffsetPage();
    TestOffsetGeometry();
    TestOffsetPpos();
    TestOffsetRejoin();
    TestOffsetStart();
    TestOffsetEngineHandoff();
    TestFplnVerticalFields();
    TestVerticalProfilePseudoWaypoints();
    TestModeGates();
    TestClimbAndBeforeTodPassThrough();
    TestEstablishedDescentTakeoverAndSlew();
    TestSelectedAltitudeLevelOff();
    TestInvalidProfilesAndReset();
    TestCdiLegGate();
    TestRollOutAnticipation();
    TestStraightHomingSafetyNetOnce();
    TestHoldDirGuidanceSnapshot();
    TestHoldHandoverAfterDir();
    TestDepartureOverflyAndPageIdentity();
    TestHoldFixSkipsPlaceholderRows();
    TestHoldAfterCompletedDirNotReleasedByStaleMarker();
    TestDepartureOverflyGuidanceSnapshot();
    TestHoldDirLargeTurnCapture();
    TestTrackLegPassed();
    TestDirRelockGeometry();
    TestDirRelockFmsDrawnLineAfterHoldAndCourseEdit();
    if (failures != 0) {
        std::fprintf(stderr, "%d VNAV test(s) failed\n", failures);
        return 1;
    }
    std::puts("VNAV parser/core tests passed");
    return 0;
}
