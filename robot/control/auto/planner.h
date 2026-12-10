#pragma once
// Path planning over the SLAM grid: what is drivable, how far away everything
// is, and the route to one particular place.
//
// Two searches, because the two autonomous modes ask different questions.
//
//  - Exploring needs the travel cost to EVERY candidate at once. There are
//    dozens of frontiers and choosing between them means comparing how far each
//    one is, so one Dijkstra sweep from the robot answers the whole question and
//    leaves behind a parent tree that yields the route to whichever candidate
//    wins. Running A* once per candidate would redo the same work dozens of
//    times to learn less.
//  - Driving to a point the operator tapped has exactly one destination, and A*
//    with an octile heuristic reaches it without walking the rest of the map.
//
// Unknown cells are DRIVABLE, at a surcharge, and that is the substantive
// difference from the first version of this planner. Restricting the search to
// known-free cells means a point the operator taps can never be planned to --
// the whole reason to tap somewhere is that the robot has not been there. The
// surcharge is what keeps the robot preferring ground it has already seen when
// a known route of similar length exists. Safety does not rest on this: every
// command still goes through the same drive gate an operator command does.
//
// Costs are in metres of weighted travel, never in cells, so changing the grid
// resolution does not silently rescale a threshold someone tuned.

#include <cstdint>
#include <limits>
#include <vector>

#include "control/auto/map_types.h"
#include "tuning.h"

namespace planner {

// Travel cost of a cell the search never reached.
inline constexpr float kUnreachable = std::numeric_limits<float>::infinity();

// How far to look around a target that landed inside an obstacle before giving
// up on it. 12 cells is 1.2 m: enough to step out of an inflated wall, not so
// far that the goal silently becomes a different place than the one asked for.
inline constexpr int kDefaultSearchRadius = tuning::planner::goal_search_cells;

// Where the robot may go. Built once per re-plan and then only read, so both
// searches and the "is my path still valid" check all see the same map.
class CostGrid {
public:
    // `robot_radius_m` erases every cell that close to a wall. Doing it on the
    // map rather than inside the search means a path is safe by construction --
    // there is no "did we remember to check clearance" question at a later step.
    void build(const OccupancyGrid& grid, float clearance_m);

    // Round the requested clearance up to whole grid cells.
    static int inflationCells(float clearance_m) noexcept;
    static float inflationM(float clearance_m) noexcept;

    bool blocked(int node) const noexcept { return blocked_[static_cast<size_t>(node)] != 0; }
    bool occupied(int node) const noexcept { return wall_distance_sq_[node] == 0; }
    bool canEnter(int from, int to) const noexcept {
        return !occupied(from) && (!blocked(to) ||
               (blocked(from) && wall_distance_sq_[to] > wall_distance_sq_[from]));
    }
    bool clearSegment(const WorldPoint& from, const WorldPoint& to) const noexcept;
    bool unknown(int node) const noexcept { return unknown_[static_cast<size_t>(node)] != 0; }

    // The `allowed` argument of nearestOpen() is a mask over these indices.
    const std::vector<uint8_t>& blockedMask() const noexcept { return blocked_; }

    static constexpr int side() noexcept { return OccupancyGrid::kCells; }
    static constexpr int count() noexcept { return OccupancyGrid::kCells * OccupancyGrid::kCells; }
    static int node(int cx, int cy) noexcept { return cy * side() + cx; }
    static int cellX(int node) noexcept { return node % side(); }
    static int cellY(int node) noexcept { return node / side(); }
    static WorldPoint world(int node) noexcept {
        WorldPoint point;
        OccupancyGrid::toWorld(cellX(node), cellY(node), point.x, point.y);
        return point;
    }

private:
    std::vector<int> wall_distance_sq_;  // nearest wall centre within the inflation band
    std::vector<uint8_t> blocked_;
    std::vector<uint8_t> unknown_;
};

// Result of one sweep from the robot: what everything costs to reach, and how.
struct DistanceField {
    std::vector<float> cost;   // metres of weighted travel; kUnreachable if not reached
    std::vector<int> parent;   // -1 where not reached; the start points at itself
    int start = -1;

    bool reached(int node) const noexcept { return parent[static_cast<size_t>(node)] >= 0; }
    float travel(int node) const noexcept { return cost[static_cast<size_t>(node)]; }
};

// Dijkstra from `start` over every drivable cell. `unknown_extra` is the
// surcharge on a step INTO an unknown cell, as a multiple of the step length:
// 0 makes unknown as cheap as open floor, 1 makes it twice the price.
//
// `max_travel_m` bounds the sweep. With unknown drivable the frontier of the
// search is the whole grid, and the far half of a 40 m map is of no interest to
// a robot choosing where to go next -- it will re-plan a dozen times before it
// gets there. Cells past the bound come back unreached, which is also exactly
// what the explorer wants to hear about them.
void sweep(const CostGrid& grid, int start, float unknown_extra, float max_travel_m,
           DistanceField& out);

// A* from `start` to `goal` with an octile heuristic. Returns false when no
// route exists. `cells` comes back start-first, goal-last, the start included.
bool findPath(const CostGrid& grid, int start, int goal, float unknown_extra,
              std::vector<int>& cells);

// Walk the parent tree back from `goal`. False when the sweep never got there.
bool tracePath(const DistanceField& field, int goal, std::vector<int>& cells);

// Nearest drivable cell to `node`, searched outward in square rings. Used both
// for the robot's own cell -- which inflation erases whenever it hugs a wall --
// and for a target that landed inside an obstacle.
//
// `allowed` narrows the search when given (pass the sweep's reachable set): if
// the centre of a frontier cluster lands in a wall and the cluster straddles it,
// the goal moves to the side the robot can actually drive to, instead of the
// side that merely happens to be nearer.
//
// Returns -1 when nothing open lies within `max_radius_cells`.
int nearestOpen(const CostGrid& grid, int node, int max_radius_cells,
                const std::vector<uint8_t>* allowed);

// Does this route now cross a cell the map has since decided is a wall? A path
// is planned against one map and driven against the next, and the point of
// re-planning early is that the robot stops before scraping what it just saw.
bool pathBlocked(const CostGrid& grid, const std::vector<WorldPoint>& path);

// Cell indices -> the world centres of those cells.
void toWorld(const std::vector<int>& cells, std::vector<WorldPoint>& out);

}  // namespace planner
