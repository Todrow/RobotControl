#include "control/auto/planner.h"

#include <algorithm>
#include <cmath>
#include <queue>
#include <utility>

namespace planner {
namespace {

constexpr float kSqrt2 = 1.41421356f;

struct Neighbour {
    int dx;
    int dy;
    float steps;  // in cells: 1 straight, sqrt(2) diagonal
};

// Straight moves first so that, at equal cost, the cheaper-to-drive step is the
// one that gets settled and ends up in the parent tree.
constexpr Neighbour kNeighbours[8] = {
    {1, 0, 1.0f},   {-1, 0, 1.0f},   {0, 1, 1.0f},    {0, -1, 1.0f},
    {1, 1, kSqrt2}, {1, -1, kSqrt2}, {-1, 1, kSqrt2}, {-1, -1, kSqrt2},
};

// A diagonal step must not squeeze between two obstacles that touch at a
// corner. The hull is wider than a point, and a route through a gap only a
// mathematical point fits through is a route into a wall.
inline bool cornerCut(const CostGrid& grid, int cx, int cy, const Neighbour& step) {
    if (step.dx == 0 || step.dy == 0) return false;
    return grid.blocked(CostGrid::node(cx + step.dx, cy)) ||
           grid.blocked(CostGrid::node(cx, cy + step.dy));
}

// Cost of entering `next`, in metres. The surcharge is on the destination cell,
// not the source, so crossing from known floor into the unknown is charged once
// at the boundary rather than again on the way back out.
inline float stepCost(const CostGrid& grid, int next, const Neighbour& step,
                      float unknown_extra) {
    const float metres = step.steps * OccupancyGrid::kResolution;
    return grid.unknown(next) ? metres * (1.0f + unknown_extra) : metres;
}

using Entry = std::pair<float, int>;  // (cost so far, or estimate; node)
using Heap = std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry> >;

// Octile distance in metres: the exact cost of an 8-connected walk over open
// floor. Admissible because no step is ever cheaper than its length, so A*
// cannot be talked past the shortest route.
inline float octile(int ax, int ay, int bx, int by) {
    const int dx = std::abs(ax - bx);
    const int dy = std::abs(ay - by);
    const int lo = std::min(dx, dy);
    return (static_cast<float>(dx + dy) + (kSqrt2 - 2.0f) * static_cast<float>(lo)) *
           OccupancyGrid::kResolution;
}

}  // namespace

int CostGrid::inflationCells(float clearance_m) noexcept {
    return static_cast<int>(std::ceil(clearance_m / OccupancyGrid::kResolution - 1e-6f));
}

float CostGrid::inflationM(float clearance_m) noexcept {
    return static_cast<float>(inflationCells(clearance_m)) * OccupancyGrid::kResolution;
}

void CostGrid::build(const OccupancyGrid& grid, float clearance_m) {
    const int cells = side();
    blocked_.assign(static_cast<size_t>(count()), 0);
    wall_distance_sq_.assign(static_cast<size_t>(count()), std::numeric_limits<int>::max());
    unknown_.assign(static_cast<size_t>(count()), 0);

    for (int cy = 0; cy < cells; ++cy) {
        for (int cx = 0; cx < cells; ++cx) {
            const size_t at = static_cast<size_t>(node(cx, cy));
            switch (grid.cell(cx, cy)) {
                case Cell::Occupied:
                    blocked_[at] = 1;
                    wall_distance_sq_[at] = 0;
                    break;
                case Cell::Unknown: unknown_[at] = 1; break;
                case Cell::Free: break;
            }
        }
    }

    const int margin = inflationCells(clearance_m);
    if (margin <= 0) return;

    // Grow from the occupied cells recorded above, not from `blocked_` as it is
    // being written, or the inflation would feed on itself and swallow the map.
    const std::vector<uint8_t> walls = blocked_;
    for (int cy = 0; cy < cells; ++cy) {
        for (int cx = 0; cx < cells; ++cx) {
            if (!walls[static_cast<size_t>(node(cx, cy))]) continue;
            for (int oy = -margin; oy <= margin; ++oy) {
                for (int ox = -margin; ox <= margin; ++ox) {
                    // Measure between cell edges so even the near corner of an
                    // open cell has the requested clearance.
                    const int dx = std::max(0, std::abs(ox) - 1);
                    const int dy = std::max(0, std::abs(oy) - 1);
                    if (dx * dx + dy * dy >= margin * margin) continue;
                    const int nx = cx + ox;
                    const int ny = cy + oy;
                    if (!OccupancyGrid::inside(nx, ny)) continue;
                    const int next = node(nx, ny);
                    blocked_[next] = 1;
                    wall_distance_sq_[next] = std::min(wall_distance_sq_[next], ox * ox + oy * oy);
                }
            }
        }
    }
}

void sweep(const CostGrid& grid, int start, float unknown_extra, float max_travel_m,
           DistanceField& out) {
    const int cells = CostGrid::side();
    out.cost.assign(static_cast<size_t>(CostGrid::count()), kUnreachable);
    out.parent.assign(static_cast<size_t>(CostGrid::count()), -1);
    out.start = start;
    if (start < 0 || start >= CostGrid::count() || grid.occupied(start)) return;

    // The robot sits where it sits. If inflation erased its own cell -- which it
    // does every time the robot hugs a wall -- refusing to start would strand it,
    // so the sweep begins there anyway and the gate keeps it safe on the way out.
    out.cost[static_cast<size_t>(start)] = 0.0f;
    out.parent[static_cast<size_t>(start)] = start;

    Heap heap;
    heap.emplace(0.0f, start);
    std::vector<uint8_t> settled(static_cast<size_t>(CostGrid::count()), 0);

    while (!heap.empty()) {
        const Entry entry = heap.top();
        heap.pop();
        const int current = entry.second;
        if (settled[static_cast<size_t>(current)]) continue;
        settled[static_cast<size_t>(current)] = 1;

        const int cx = CostGrid::cellX(current);
        const int cy = CostGrid::cellY(current);
        for (const Neighbour& step : kNeighbours) {
            const int nx = cx + step.dx;
            const int ny = cy + step.dy;
            if (nx < 0 || nx >= cells || ny < 0 || ny >= cells) continue;
            const int next = CostGrid::node(nx, ny);
            if (settled[static_cast<size_t>(next)] || !grid.canEnter(current, next)) continue;
            if (cornerCut(grid, cx, cy, step)) continue;

            const float candidate = entry.first + stepCost(grid, next, step, unknown_extra);
            // The bound is what keeps this affordable. With unknown drivable the
            // search front is the whole 400x400 grid, and the far half of a 40 m
            // map is of no use to a robot that will re-plan a dozen times before
            // it could get there.
            if (candidate > max_travel_m) continue;
            if (candidate >= out.cost[static_cast<size_t>(next)]) continue;
            out.cost[static_cast<size_t>(next)] = candidate;
            out.parent[static_cast<size_t>(next)] = current;
            heap.emplace(candidate, next);
        }
    }
}

bool findPath(const CostGrid& grid, int start, int goal, float unknown_extra,
              std::vector<int>& cells_out) {
    cells_out.clear();
    const int cells = CostGrid::side();
    if (start < 0 || goal < 0 || start >= CostGrid::count() || goal >= CostGrid::count())
        return false;
    if (grid.occupied(start)) return false;
    if (start == goal) {
        cells_out.push_back(start);
        return true;
    }
    if (grid.blocked(goal)) return false;

    std::vector<float> cost(static_cast<size_t>(CostGrid::count()), kUnreachable);
    std::vector<int> parent(static_cast<size_t>(CostGrid::count()), -1);
    std::vector<uint8_t> settled(static_cast<size_t>(CostGrid::count()), 0);

    const int gx = CostGrid::cellX(goal);
    const int gy = CostGrid::cellY(goal);

    cost[static_cast<size_t>(start)] = 0.0f;
    parent[static_cast<size_t>(start)] = start;
    Heap heap;
    heap.emplace(octile(CostGrid::cellX(start), CostGrid::cellY(start), gx, gy), start);

    bool found = false;
    while (!heap.empty()) {
        const int current = heap.top().second;
        heap.pop();
        if (settled[static_cast<size_t>(current)]) continue;
        settled[static_cast<size_t>(current)] = 1;
        if (current == goal) {
            found = true;
            break;
        }

        const int cx = CostGrid::cellX(current);
        const int cy = CostGrid::cellY(current);
        const float here = cost[static_cast<size_t>(current)];
        for (const Neighbour& step : kNeighbours) {
            const int nx = cx + step.dx;
            const int ny = cy + step.dy;
            if (nx < 0 || nx >= cells || ny < 0 || ny >= cells) continue;
            const int next = CostGrid::node(nx, ny);
            if (settled[static_cast<size_t>(next)] || !grid.canEnter(current, next)) continue;
            if (cornerCut(grid, cx, cy, step)) continue;

            const float candidate = here + stepCost(grid, next, step, unknown_extra);
            if (candidate >= cost[static_cast<size_t>(next)]) continue;
            cost[static_cast<size_t>(next)] = candidate;
            parent[static_cast<size_t>(next)] = current;
            heap.emplace(candidate + octile(nx, ny, gx, gy), next);
        }
    }
    if (!found) return false;

    for (int node = goal;; node = parent[static_cast<size_t>(node)]) {
        cells_out.push_back(node);
        if (node == start) break;
    }
    std::reverse(cells_out.begin(), cells_out.end());
    return true;
}

bool tracePath(const DistanceField& field, int goal, std::vector<int>& cells_out) {
    cells_out.clear();
    if (goal < 0 || goal >= CostGrid::count() || field.start < 0) return false;
    if (!field.reached(goal)) return false;
    for (int node = goal;; node = field.parent[static_cast<size_t>(node)]) {
        cells_out.push_back(node);
        if (node == field.start) break;
    }
    std::reverse(cells_out.begin(), cells_out.end());
    return true;
}

int nearestOpen(const CostGrid& grid, int node, int max_radius_cells,
                const std::vector<uint8_t>* allowed) {
    if (node < 0 || node >= CostGrid::count()) return -1;
    const auto open = [&](int candidate) {
        if (grid.blocked(candidate)) return false;
        return allowed == nullptr || (*allowed)[static_cast<size_t>(candidate)] != 0;
    };
    if (open(node)) return node;

    const int cells = CostGrid::side();
    const int cx = CostGrid::cellX(node);
    const int cy = CostGrid::cellY(node);
    for (int radius = 1; radius <= max_radius_cells; ++radius) {
        int best = -1;
        int best_distance = 0;
        // Only the ring at this radius: everything inside it was looked at on an
        // earlier pass, so the nearest hit on this ring is the nearest there is.
        for (int oy = -radius; oy <= radius; ++oy) {
            for (int ox = -radius; ox <= radius; ++ox) {
                if (std::max(std::abs(ox), std::abs(oy)) != radius) continue;
                const int nx = cx + ox;
                const int ny = cy + oy;
                if (nx < 0 || nx >= cells || ny < 0 || ny >= cells) continue;
                const int candidate = CostGrid::node(nx, ny);
                if (!open(candidate)) continue;
                const int distance = std::abs(ox) + std::abs(oy);
                if (best < 0 || distance < best_distance) {
                    best = candidate;
                    best_distance = distance;
                }
            }
        }
        if (best >= 0) return best;
    }
    return -1;
}

// Walk the cells intersected by the actual steering segment. At a grid
// vertex both side cells must be clear, just as for a diagonal search step.
bool CostGrid::clearSegment(const WorldPoint& from, const WorldPoint& to) const noexcept {
    int x, y, end_x, end_y;
    if (!OccupancyGrid::toCell(from.x, from.y, x, y) ||
        !OccupancyGrid::toCell(to.x, to.y, end_x, end_y) || occupied(node(x, y))) return false;
    const int sx = end_x > x ? 1 : -1;
    const int sy = end_y > y ? 1 : -1;
    const double dx = std::abs(to.x - from.x);
    const double dy = std::abs(to.y - from.y);
    while (x != end_x || y != end_y) {
        const double edge_x = (x - OccupancyGrid::centre() + 0.5 * sx) * OccupancyGrid::kResolution;
        const double edge_y = (y - OccupancyGrid::centre() + 0.5 * sy) * OccupancyGrid::kResolution;
        // Compare crossing times without dividing by a zero direction.
        const double tx = std::abs(edge_x - from.x) * dy;
        const double ty = std::abs(edge_y - from.y) * dx;
        const bool move_x = x != end_x && (y == end_y || tx <= ty + 1e-8);
        const bool move_y = y != end_y && (x == end_x || ty <= tx + 1e-8);
        if (move_x && move_y && (blocked(node(x + sx, y)) || blocked(node(x, y + sy))))
            return false;
        const int previous = node(x, y);
        if (move_x) x += sx;
        if (move_y) y += sy;
        if (!canEnter(previous, node(x, y))) return false;
    }
    return true;
}

bool pathBlocked(const CostGrid& grid, const std::vector<WorldPoint>& path) {
    for (const WorldPoint& point : path) {
        int cx = 0;
        int cy = 0;
        // Off the grid entirely is as good as blocked: there is no map out there
        // to promise the route is clear.
        if (!OccupancyGrid::toCell(point.x, point.y, cx, cy)) return true;
        if (grid.blocked(CostGrid::node(cx, cy))) return true;
    }
    return false;
}

void toWorld(const std::vector<int>& cells, std::vector<WorldPoint>& out) {
    out.clear();
    out.reserve(cells.size());
    for (int node : cells) out.push_back(CostGrid::world(node));
}

}  // namespace planner
