// Standalone planner test: hand-built grids, no robot, no SLAM, no threads.
//   c++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Icommon -Irobot
//       tests/test_planner.cpp robot/control/auto/planner.cpp -o /tmp/t && /tmp/t
//
// Checks the four properties the two autonomous modes rest on: that A* returns
// the cheapest route and agrees with the sweep about what that costs, that no
// route squeezes diagonally between two obstacles the hull does not fit past,
// that unknown space is drivable but priced so a known detour wins, and that a
// target inside a wall slides out to somewhere the robot can stand.
#include "control/auto/planner.h"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

int failures = 0;

void check(bool condition, const std::string& what) {
    if (condition) return;
    std::fprintf(stderr, "FAIL: %s\n", what.c_str());
    ++failures;
}

// Cell coordinates throughout, offset from the grid centre, because a planner
// test is about the grid and going via metres would only add rounding to argue
// with. `at(0, 0)` is where the robot starts.
int at(int cx, int cy) {
    return planner::CostGrid::node(OccupancyGrid::centre() + cx, OccupancyGrid::centre() + cy);
}

// Twice, because one observation is not always enough to change a cell mind:
// evidence saturates at +-127, so a single +127 on top of a settled free cell
// lands on 0, which is Unknown rather than Occupied. Painting a wall over floor
// is exactly what these fixtures do.
void paint(OccupancyGrid& grid, int x0, int y0, int x1, int y1, Cell what) {
    if (what == Cell::Unknown) return;  // the initial state; nothing to write
    const int delta = what == Cell::Occupied ? 127 : -127;
    for (int cy = y0; cy <= y1; ++cy) {
        for (int cx = x0; cx <= x1; ++cx) {
            const int gx = OccupancyGrid::centre() + cx;
            const int gy = OccupancyGrid::centre() + cy;
            if (!OccupancyGrid::inside(gx, gy)) continue;
            grid.observe(gx, gy, delta);
            grid.observe(gx, gy, delta);
        }
    }
}

constexpr int kEdge = OccupancyGrid::kCells;

// Independent restatement of the cost rule, so that comparing A* against the
// sweep compares two implementations rather than one implementation twice.
float routeCost(const planner::CostGrid& cost, const std::vector<int>& route, float extra) {
    float total = 0.0f;
    for (size_t i = 1; i < route.size(); ++i) {
        const int dx = planner::CostGrid::cellX(route[i]) - planner::CostGrid::cellX(route[i - 1]);
        const int dy = planner::CostGrid::cellY(route[i]) - planner::CostGrid::cellY(route[i - 1]);
        const float length =
            (dx != 0 && dy != 0) ? 1.41421356f : 1.0f;
        float step = length * OccupancyGrid::kResolution;
        if (cost.unknown(route[i])) step *= 1.0f + extra;
        total += step;
    }
    return total;
}

bool anyUnknown(const planner::CostGrid& cost, const std::vector<int>& route) {
    for (int node : route)
        if (cost.unknown(node)) return true;
    return false;
}

bool anyBlocked(const planner::CostGrid& cost, const std::vector<int>& route) {
    for (int node : route)
        if (cost.blocked(node)) return true;
    return false;
}

// A 12 x 12 m room of known floor with a wall down the middle and a gap in it.
OccupancyGrid roomWithGap() {
    OccupancyGrid grid;
    paint(grid, -60, -60, 60, 60, Cell::Free);
    paint(grid, 0, -kEdge, 0, 4, Cell::Occupied);  // wall from the south edge up to y = +4
    paint(grid, 0, 8, 0, kEdge, Cell::Occupied);   // and on from y = +8: a gap at y = 5..7
    return grid;
}

}  // namespace

int main() {
    // --- a route exists round a wall, and it is the one the sweep priced -----
    {
        const OccupancyGrid grid = roomWithGap();
        planner::CostGrid cost;
        cost.build(grid, 0.0f);  // no inflation: this test is about the search

        std::vector<int> route;
        const bool found = planner::findPath(cost, at(-20, 0), at(20, 0), 1.0f, route);
        check(found, "A* must find the way through the gap");
        check(!anyBlocked(cost, route), "no cell of the route may be a wall");
        check(route.front() == at(-20, 0) && route.back() == at(20, 0),
              "the route must run from the start to the goal");

        planner::DistanceField field;
        planner::sweep(cost, at(-20, 0), 1.0f, 100.0f, field);
        check(field.reached(at(20, 0)), "the sweep must reach the far side too");
        const float walked = routeCost(cost, route, 1.0f);
        check(std::fabs(walked - field.travel(at(20, 0))) < 1e-3f,
              "A* and the sweep must agree on what the cheapest route costs");

        // Going round the wall is at least the detour up to the gap and back.
        check(walked > 40 * OccupancyGrid::kResolution, "the route must actually go round, not through");
    }

    // --- inflation closes a gap narrower than the robot ---------------------
    {
        OccupancyGrid grid;
        paint(grid, -60, -60, 60, 60, Cell::Free);
        paint(grid, 0, -kEdge, 0, 1, Cell::Occupied);
        paint(grid, 0, 4, 0, kEdge, Cell::Occupied);  // a 0.2 m gap at y = 2..3

        planner::CostGrid wide;
        wide.build(grid, 0.0f);
        std::vector<int> route;
        check(planner::findPath(wide, at(-20, 0), at(20, 0), 1.0f, route),
              "a point-sized robot fits through a 0.2 m gap");

        planner::CostGrid real;
        real.build(grid, 0.20f);  // 20 cm hull radius: the gap is not passable
        check(!planner::findPath(real, at(-20, 0), at(20, 0), 1.0f, route),
              "a 0.2 m gap must be closed once the hull radius is inflated");
    }

    // --- no squeezing diagonally between two obstacles -----------------------
    {
        OccupancyGrid grid;
        paint(grid, -20, -20, 20, 20, Cell::Free);
        paint(grid, 0, 0, 0, 0, Cell::Occupied);
        paint(grid, 1, 1, 1, 1, Cell::Occupied);

        planner::CostGrid cost;
        cost.build(grid, 0.0f);
        std::vector<int> route;
        check(planner::findPath(cost, at(0, 1), at(1, 0), 1.0f, route),
              "there is still a way round two blocks touching at a corner");
        // Start and goal only would mean the single diagonal step was taken.
        check(route.size() > 2, "the route must not cut between the two corners");
        check(!anyBlocked(cost, route), "and it must not go through them either");
    }

    // --- unknown is drivable, but a known detour is preferred ---------------
    {
        // Floor above and below, and a band between them left as it was born:
        // unknown. Cells cannot be un-observed, so the gap is made by painting
        // around it rather than over it.
        OccupancyGrid grid;
        paint(grid, -60, 3, 60, 60, Cell::Free);
        paint(grid, -60, -60, 60, -3, Cell::Free);
        paint(grid, -60, -2, -21, 2, Cell::Free);
        paint(grid, 21, -2, 60, 2, Cell::Free);

        planner::CostGrid cost;
        cost.build(grid, 0.0f);
        std::vector<int> route;

        check(planner::findPath(cost, at(-40, 0), at(40, 0), 1.0f, route),
              "unknown space must not make a goal unreachable");
        check(!anyUnknown(cost, route),
              "with a surcharge, a route over known floor beats one through the unknown");

        check(planner::findPath(cost, at(-40, 0), at(40, 0), 0.0f, route),
              "and with no surcharge there is still a route");
        check(anyUnknown(cost, route),
              "priced the same as floor, the straight line through the unknown wins");
    }

    // --- a goal the operator tapped inside a wall slides out ----------------
    {
        OccupancyGrid grid;
        paint(grid, -60, -60, 60, 60, Cell::Free);
        paint(grid, -4, -4, 4, 4, Cell::Occupied);  // a pillar the operator tapped

        planner::CostGrid cost;
        cost.build(grid, 0.0f);
        const int snapped = planner::nearestOpen(cost, at(0, 0), planner::kDefaultSearchRadius,
                                                 nullptr);
        check(snapped >= 0, "a tap inside a pillar must slide out to open ground");
        check(!cost.blocked(snapped), "and what it slid to must be drivable");

        // Told only the left half is allowed, it must come out on the left --
        // this is what puts an explore goal on the side of a wall the robot can
        // actually drive to.
        std::vector<uint8_t> allowed(static_cast<size_t>(planner::CostGrid::count()), 0);
        for (int cy = -60; cy <= 60; ++cy)
            for (int cx = -60; cx < 0; ++cx)
                allowed[static_cast<size_t>(at(cx, cy))] = 1;
        const int left = planner::nearestOpen(cost, at(0, 0), planner::kDefaultSearchRadius,
                                              &allowed);
        check(left >= 0, "there is open ground on the allowed side");
        check(planner::CostGrid::cellX(left) < OccupancyGrid::centre(),
              "the goal must move to the side the robot is allowed on");

        // Nothing open within reach is an honest answer, not a nearby lie.
        OccupancyGrid solid;
        paint(solid, -60, -60, 60, 60, Cell::Occupied);
        planner::CostGrid nowhere;
        nowhere.build(solid, 0.0f);
        check(planner::nearestOpen(nowhere, at(0, 0), 8, nullptr) < 0,
              "boxed in on every side, nearestOpen must give up");
    }

    // --- the sweep stops at its bound ---------------------------------------
    {
        OccupancyGrid grid;
        paint(grid, -60, -60, 60, 60, Cell::Free);
        planner::CostGrid cost;
        cost.build(grid, 0.0f);

        planner::DistanceField field;
        planner::sweep(cost, at(0, 0), 1.0f, 15 * OccupancyGrid::kResolution, field);
        check(field.reached(at(5, 0)), "half a metre away is inside a 1.5 m bound");
        check(!field.reached(at(30, 0)), "three metres away is outside it");
        check(std::abs(field.travel(at(10, 0)) - 10 * OccupancyGrid::kResolution) < 1e-4f,
              "open floor must cost the distance walked");
    }

    // --- a box shoved in front of a driving robot must not strand it ---------
    //
    // The failure this reproduces: inflation erases the robot's own cell AND
    // every neighbour, because with 0.20 m of clearance a wall one cell away
    // leaves the cell behind the robot only two cells out -- still inside the
    // band. A search that refuses every blocked cell then expands nowhere, and
    // the robot reports the whole map unreachable while standing on open floor.
    {
        OccupancyGrid grid;
        paint(grid, -60, -60, 60, 60, Cell::Free);
        paint(grid, 1, -6, 2, 6, Cell::Occupied);  // a box one cell ahead of the robot

        planner::CostGrid cost;
        cost.build(grid, 2 * OccupancyGrid::kResolution);

        // The premise: the robot really is standing inside inflated ground, and
        // so is the cell right behind it. Without both, this fixture would not be
        // reproducing the bug it was written for.
        check(cost.blocked(at(0, 0)), "the robot's own cell is erased by inflation");
        check(cost.blocked(at(-1, 0)), "so is the cell immediately behind it");
        check(!cost.blocked(at(-3, 0)), "three cells back is clear again");

        planner::DistanceField field;
        planner::sweep(cost, at(0, 0), 1.0f, 100.0f, field);
        check(field.reached(at(-20, 0)), "the sweep must escape the band, not stall on one cell");

        std::vector<int> escape;
        check(planner::tracePath(field, at(-20, 0), escape), "and it must yield a route out");
        check(escape.size() >= 2, "a route out is more than the cell it starts on");
        // Away from the box is the only way out, and therefore the shortest one:
        // the first step must put more distance between the two. Guarded, so a
        // regression reports the failure above instead of reading past the end
        // of a one-cell route and taking the whole suite down with it.
        if (escape.size() >= 2) {
            check(planner::CostGrid::cellX(escape[1]) < planner::CostGrid::cellX(escape[0]),
                  "the first step of the escape backs away from the box");
        }
        // Having left the band, the route may never dip back into it.
        bool left_band = false;
        for (int node : escape) {
            if (!cost.blocked(node)) left_band = true;
            check(!(left_band && cost.blocked(node)),
                  "the escape never re-enters inflated ground once it is out");
        }

        std::vector<int> route;
        check(planner::findPath(cost, at(0, 0), at(-20, 0), 1.0f, route),
              "A* must escape the band too -- a tap can arrive while the robot is pinned");

        // The regression that matters: this must buy nothing for a robot that is
        // NOT pinned. From open floor, inflated ground stays off limits.
        std::vector<int> around;
        check(planner::findPath(cost, at(-20, 0), at(20, 0), 1.0f, around),
              "a robot on open floor still finds its way round the box");
        check(!anyBlocked(cost, around), "and its route keeps out of the inflation entirely");
    }

    // A target directly behind a wall used to draw the escape through it.
    {
        OccupancyGrid grid;
        paint(grid, 1, -6, 1, 6, Cell::Occupied);
        planner::CostGrid cost;
        cost.build(grid, 2 * OccupancyGrid::kResolution);
        const int start = at(0, 0);
        const int goal = at(10, 0);
        std::vector<int> route;
        check(planner::findPath(cost, start, goal, 0.0f, route), "finite wall has a detour");
        check(route.size() > 1 && route[1] == at(-1, 0), "escape away from the wall first");
        for (int n : route) {
            if (planner::CostGrid::cellX(n) == planner::CostGrid::cellX(at(1, 0)))
                check(std::abs(planner::CostGrid::cellY(n) - OccupancyGrid::centre()) >= 9,
                      "cross the wall line beyond its end with clearance");
        }
        paint(grid, 1, -kEdge, 1, kEdge, Cell::Occupied);
        cost.build(grid, 2 * OccupancyGrid::kResolution);
        check(!planner::findPath(cost, start, goal, 0.0f, route), "a sealed wall has no detour");
        planner::DistanceField field;
        planner::sweep(cost, start, 0.0f, 4.0f, field);
        check(!field.reached(goal), "the sweep cannot escape through a wall either");
    }

    if (failures != 0) {
        std::fprintf(stderr, "Planner test failed: %d check(s)\n", failures);
        return 1;
    }
    std::printf("Planner tests passed\n");
    return 0;
}
