#include <cstdio>
#include <string>
#include <vector>

#include "route_reanchor.h"

namespace {

using a333::RouteReanchorCandidate;
using a333::RouteReanchorContext;
using a333::SelectReanchorWaypoint;

int failures = 0;

void Check(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

RouteReanchorCandidate Candidate(const char* ident, int wptRow, int course,
                                 const char* nextId, bool arc = false,
                                 double radius = 0.0) {
    RouteReanchorCandidate candidate;
    candidate.ident = ident;
    candidate.wptRow = wptRow;
    candidate.legRow = wptRow - 1;
    candidate.course = course;
    candidate.nextId = nextId;
    candidate.arc = arc;
    candidate.arcRadiusNm = radius;
    return candidate;
}

RouteReanchorContext Context(int wptRow, const char* fixId, int course,
                             const char* nextId, bool arc = false,
                             double radius = 0.0) {
    RouteReanchorContext context;
    context.wptRow = wptRow;
    context.fixId = fixId;
    context.legCourse = course;
    context.nextId = nextId;
    context.arc = arc;
    context.arcRadiusNm = radius;
    return context;
}

void TestLaterDuplicateDoesNotJumpBackward() {
    const std::vector<RouteReanchorCandidate> candidates = {
        Candidate("UU901", 4, 179, "UU903"),
        Candidate("UU901", 12, 119, "UU903"),
    };
    Check(SelectReanchorWaypoint(candidates,
                                 Context(12, "UU901", 119, "UU903")) == 12,
          "a later UU901 occurrence must not re-anchor to the first book match");
}

void TestPrependKeepsCurrentOccurrence() {
    const std::vector<RouteReanchorCandidate> candidates = {
        Candidate("UU901", 5, 179, "UU903"),
        Candidate("UU901", 14, 119, "UU905"),
        Candidate("UU901", 22, 120, "UU903"),
    };
    Check(SelectReanchorWaypoint(candidates,
                                 Context(10, "UU901", 119, "UU905")) == 14,
          "an upstream prepend must follow the current occurrence to its new row");
}

void TestSuccessorOutranksCourse() {
    const std::vector<RouteReanchorCandidate> candidates = {
        Candidate("CZH", 5, 119, "UU901"),
        Candidate("CZH", 13, 176, "UU905"),
    };
    Check(SelectReanchorWaypoint(candidates,
                                 Context(9, "CZH", 119, "UU905")) == 13,
          "the old successor must disambiguate before course matching");
}

void TestLoggedCzhCourses() {
    const std::vector<RouteReanchorCandidate> candidates = {
        Candidate("CZH", 6, 179, "UU901"),
        Candidate("CZH", 24, 119, "UU901"),
    };
    Check(SelectReanchorWaypoint(candidates,
                                 Context(20, "CZH", 119, "UU901")) == 24,
          "the logged 119 degree CZH must not jump to the old 179 degree leg");
}

void TestGenuineEditAtOldRowWins() {
    const std::vector<RouteReanchorCandidate> candidates = {
        Candidate("UU901", 3, 100, "UU903"),
        Candidate("UU901", 8, 140, "UU905"),
    };
    Check(SelectReanchorWaypoint(candidates,
                                 Context(8, "UU901", 100, "UU903")) == 8,
          "a real edit at the old physical row must not select an older signature");
}

void TestMissingFixRejectsCourseOnlyFallback() {
    const std::vector<RouteReanchorCandidate> candidates = {
        Candidate("REMOTE", 40, 119, "UU901"),
    };
    Check(SelectReanchorWaypoint(candidates,
                                 Context(8, "CZH", 119, "UU901")) == -1,
          "a missing fix must rebuild from CDI instead of using a remote course match");
}

void TestRepeatedCommitsAreStable() {
    const std::vector<RouteReanchorCandidate> candidates = {
        Candidate("UU901", 4, 179, "UU903"),
        Candidate("UU901", 13, 119, "UU903"),
    };
    RouteReanchorContext context = Context(10, "UU901", 119, "UU903");
    const int first = SelectReanchorWaypoint(candidates, context);
    context.wptRow = first;
    const int second = SelectReanchorWaypoint(candidates, context);
    Check(first == 13 && second == first,
          "repeated book commits must retain the selected occurrence");
}

void TestCourseWraparound() {
    const std::vector<RouteReanchorCandidate> candidates = {
        Candidate("CZH", 5, 10, "UU901"),
        Candidate("CZH", 15, 1, "UU901"),
    };
    Check(SelectReanchorWaypoint(candidates,
                                 Context(11, "CZH", 359, "UU901")) == 15,
          "359 and 1 degrees must be treated as a two degree course match");
}

void TestArcSignatureBreaksTie() {
    const std::vector<RouteReanchorCandidate> candidates = {
        Candidate("LS606", 6, 268, "LS608", true, 5.7),
        Candidate("LS606", 10, 268, "LS608"),
        Candidate("LS606", 16, 268, "LS608", true, 2.7),
    };
    Check(SelectReanchorWaypoint(candidates,
                                 Context(12, "LS606", 268, "LS608", true, 2.7)) == 16,
          "equal successor and course candidates must retain the matching RF radius");
    Check(SelectReanchorWaypoint(candidates,
                                 Context(12, "LS606", 268, "LS608")) == 10,
          "a straight leg must not be treated as an RF arc with the same course");
}

// Live 1.0.7 t=4334.1: after the FMS sequenced AA146→AA145 the fresh FPLN page
// starts at AA146, which therefore has no inbound leg and cannot be chosen by
// SelectReanchorWaypoint.  AA145 is now the proper next waypoint with inbound
// leg AVBO8Y BRG351 21; the existing nextId must be found so the track can
// advance onto that new leg instead of freezing ACTIVE on AA146 until DIR.
void TestFreshBookAtOldFixFindsNextActiveLeg() {
    struct Row {
        bool leg = false;
        std::string ident;
        int course = 0;
    };
    const std::vector<Row> rows = {
        {false, "AA146", 0},
        {true, "", 351},   // AVBO8Y BRG351° 21
        {false, "AA145", 0},
        {true, "", 351},   // AVBO8Y 14
        {false, "AA144", 0},
        {false, "(LIM)", 0},
        {true, "", 1},
        {false, "AA143", 0},
    };
    int lr = -1, w = -1, course = 0;
    Check(a333::FindInboundLegForWaypoint(rows, "AA146", lr, w, course) == false,
          "the old active fix AA146 is now the first row and has no inbound leg");
    Check(a333::FindInboundLegForWaypoint(rows, "AA145", lr, w, course),
          "the tracked next fix AA145 must be found with its new inbound leg");
    Check(lr == 1 && w == 2 && course == 351,
          "AA145 must map to the new book's row2/inbound-leg1/course351");
    Check(!a333::FindInboundLegForWaypoint(rows, "NOT_THERE", lr, w, course),
          "an absent next fix must not produce a reattach");
    Check(!a333::FindInboundLegForWaypoint(rows, "", lr, w, course),
          "an empty next fix must not produce a reattach");
}

} // namespace

int main() {
    TestLaterDuplicateDoesNotJumpBackward();
    TestPrependKeepsCurrentOccurrence();
    TestSuccessorOutranksCourse();
    TestLoggedCzhCourses();
    TestGenuineEditAtOldRowWins();
    TestMissingFixRejectsCourseOnlyFallback();
    TestRepeatedCommitsAreStable();
    TestCourseWraparound();
    TestArcSignatureBreaksTie();
    TestFreshBookAtOldFixFindsNextActiveLeg();
    if (failures != 0) {
        std::fprintf(stderr, "%d route re-anchor test(s) failed\n", failures);
        return 1;
    }
    std::puts("route_reanchor_test: all tests passed");
    return 0;
}
