#include "control/auto/explore.h"
#include "tuning.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>

namespace {

constexpr float kPi = 3.14159265358979f;
constexpr float kCellArea = OccupancyGrid::kResolution * OccupancyGrid::kResolution;

float wrapAngle(float radians) noexcept {
    while (radians > kPi) radians -= 2.0f * kPi;
    while (radians < -kPi) radians += 2.0f * kPi;
    return radians;
}

proto::DriveCommand stop() noexcept { return {proto::Direction::STOP, 0.0f}; }

// One frontier group that survived every filter, ready to be compared.
struct Candidate {
    float value = 0.0f;
    int goal = -1;    // where the robot would stand
    int centre = -1;  // the group centre, which is what gets blacklisted
    float travel = 0.0f;
    float area = 0.0f;
};

}  // namespace

void Explorer::reset() {
    follower_.clear();
    have_goal_ = false;
    finished_ = false;
    planned_at_ = {};
    goal_distance_at_choice_ = 0.0f;
    goal_chosen_at_ = {};
    paused_at_choice_ = std::chrono::milliseconds(0);
    rejected_.clear();
}

void Explorer::markFrontiers(const OccupancyGrid& grid) {
    const int cells = planner::CostGrid::side();
    frontier_.assign(static_cast<size_t>(planner::CostGrid::count()), 0);

    for (int cy = 0; cy < cells; ++cy) {
        for (int cx = 0; cx < cells; ++cx) {
            const int node = planner::CostGrid::node(cx, cy);
            if (grid.cell(cx, cy) != Cell::Unknown) continue;
            if (cost_.blocked(node) || !field_.reached(node)) continue;

            // Touching known floor is what makes an unknown cell a frontier
            // rather than just somewhere nobody has been. The floor cell has to
            // be reachable too: unknown space on the far side of a wall in a
            // sealed room borders floor the robot cannot get to, and chasing it
            // would send the robot at the wall.
            for (int oy = -1; oy <= 1 && !frontier_[static_cast<size_t>(node)]; ++oy) {
                for (int ox = -1; ox <= 1; ++ox) {
                    const int nx = cx + ox;
                    const int ny = cy + oy;
                    if (!OccupancyGrid::inside(nx, ny)) continue;
                    if (grid.cell(nx, ny) != Cell::Free) continue;
                    const int neighbour = planner::CostGrid::node(nx, ny);
                    if (cost_.blocked(neighbour) || !field_.reached(neighbour)) continue;
                    frontier_[static_cast<size_t>(node)] = 1;
                    break;
                }
            }
        }
    }
}

float Explorer::revealedArea(const OccupancyGrid& grid, const std::vector<int>& group) {
    const int cap = static_cast<int>(kRevealedCapArea / kCellArea);
    ++generation_;

    std::deque<int> queue;
    int counted = 0;
    for (int node : group) {
        if (visited_[static_cast<size_t>(node)] == generation_) continue;
        visited_[static_cast<size_t>(node)] = generation_;
        queue.push_back(node);
        ++counted;
    }

    while (!queue.empty() && counted < cap) {
        const int node = queue.front();
        queue.pop_front();
        const int cx = planner::CostGrid::cellX(node);
        const int cy = planner::CostGrid::cellY(node);
        for (int oy = -1; oy <= 1; ++oy) {
            for (int ox = -1; ox <= 1; ++ox) {
                const int nx = cx + ox;
                const int ny = cy + oy;
                if (!OccupancyGrid::inside(nx, ny)) continue;
                if (grid.cell(nx, ny) != Cell::Unknown) continue;
                const int next = planner::CostGrid::node(nx, ny);
                // Not through the band inflation has cleared around every wall:
                // that band is unknown at its outer edge all along the room, and
                // a flood that used it would creep round the walls and report
                // every gap as opening onto the whole map.
                if (cost_.blocked(next)) continue;
                if (visited_[static_cast<size_t>(next)] == generation_) continue;
                visited_[static_cast<size_t>(next)] = generation_;
                queue.push_back(next);
                ++counted;
            }
        }
    }
    return static_cast<float>(counted) * kCellArea;
}

bool Explorer::planPath(const MapSnapshot& snapshot) {
    const int cells = planner::CostGrid::side();
    visited_.assign(static_cast<size_t>(planner::CostGrid::count()), 0);
    generation_ = 0;

    int start_x = 0;
    int start_y = 0;
    if (!OccupancyGrid::toCell(snapshot.pose.x, snapshot.pose.y, start_x, start_y)) return false;
    const int start = planner::CostGrid::node(start_x, start_y);

    planner::sweep(cost_, start, options_.unknown_extra, options_.max_travel_m, field_);
    markFrontiers(snapshot.grid);

    // nearestOpen() is told to stay inside this, so a group centre that landed
    // in a wall moves to the side of it the robot can actually drive to rather
    // than whichever side happens to be nearer.
    std::vector<uint8_t> reachable(static_cast<size_t>(planner::CostGrid::count()), 0);
    for (int node = 0; node < planner::CostGrid::count(); ++node)
        reachable[static_cast<size_t>(node)] = field_.reached(node) ? 1 : 0;

    // Is there still unexplored space next to this cell? The goal is a place to
    // STAND near a frontier, not the frontier cell itself, so asking whether the
    // goal is a frontier is the wrong question -- it never is, and asking it
    // threw the goal away on the very next cycle.
    const auto stillWorthGoing = [&](int node) {
        const int cx = planner::CostGrid::cellX(node);
        const int cy = planner::CostGrid::cellY(node);
        for (int oy = -kGoalSearchCells; oy <= kGoalSearchCells; ++oy) {
            for (int ox = -kGoalSearchCells; ox <= kGoalSearchCells; ++ox) {
                const int nx = cx + ox;
                const int ny = cy + oy;
                if (!OccupancyGrid::inside(nx, ny)) continue;
                if (frontier_[static_cast<size_t>(planner::CostGrid::node(nx, ny))]) return true;
            }
        }
        return false;
    };

    int goal = -1;

    // Commit: do not reconsider the goal until half the distance to it has been
    // covered. Choosing afresh every cycle is what makes a frontier explorer
    // turn one way, then the other, and never arrive -- two candidates of
    // similar value keep swapping places as the map updates. Half-way is the
    // usual compromise: long enough to make real progress, short enough to
    // abandon a target that turned out to be behind a wall.
    if (have_goal_) {
        int gx = 0;
        int gy = 0;
        // Elapsed time minus the time stop-and-scan held the robot still, so
        // the deadline measures driving that got nowhere rather than pauses
        // that were doing their job. Without the crutch paused_total_ stays
        // zero and this is plain wall-clock time.
        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - goal_chosen_at_);
        const bool timed_out =
            elapsed - (paused_total_ - paused_at_choice_) >
            std::chrono::milliseconds(options_.goal_timeout_ms);
        if (!timed_out && OccupancyGrid::toCell(goal_.x, goal_.y, gx, gy)) {
            const int node = planner::CostGrid::node(gx, gy);
            if (field_.reached(node) && stillWorthGoing(node) &&
                field_.travel(node) > options_.goal_tolerance_m &&
                field_.travel(node) > tuning::explore::goal_progress_ratio * goal_distance_at_choice_)
                goal = node;
        }
    }

    if (goal < 0) {
        std::vector<uint8_t> grouped(static_cast<size_t>(planner::CostGrid::count()), 0);
        std::vector<Candidate> candidates;
        std::vector<int> group;

        for (int seed = 0; seed < planner::CostGrid::count(); ++seed) {
            if (!frontier_[static_cast<size_t>(seed)]) continue;
            if (grouped[static_cast<size_t>(seed)]) continue;

            // Connected component over the frontier cells themselves. The border
            // of one opening is one group; the border of the next is another.
            group.clear();
            std::deque<int> queue{seed};
            grouped[static_cast<size_t>(seed)] = 1;
            long long sum_x = 0;
            long long sum_y = 0;
            while (!queue.empty()) {
                const int node = queue.front();
                queue.pop_front();
                group.push_back(node);
                const int cx = planner::CostGrid::cellX(node);
                const int cy = planner::CostGrid::cellY(node);
                sum_x += cx;
                sum_y += cy;
                for (int oy = -1; oy <= 1; ++oy) {
                    for (int ox = -1; ox <= 1; ++ox) {
                        const int nx = cx + ox;
                        const int ny = cy + oy;
                        if (nx < 0 || nx >= cells || ny < 0 || ny >= cells) continue;
                        const int next = planner::CostGrid::node(nx, ny);
                        if (!frontier_[static_cast<size_t>(next)]) continue;
                        if (grouped[static_cast<size_t>(next)]) continue;
                        grouped[static_cast<size_t>(next)] = 1;
                        queue.push_back(next);
                    }
                }
            }

            const int size = static_cast<int>(group.size());
            const int centre_x = static_cast<int>(sum_x / size);
            const int centre_y = static_cast<int>(sum_y / size);
            const int centre = planner::CostGrid::node(centre_x, centre_y);
            if (std::find(rejected_.begin(), rejected_.end(), centre) != rejected_.end()) continue;

            // The centre of a group is usually NOT somewhere the robot can stand
            // -- it is unknown space, and inflation has cleared a robot radius
            // around every wall near it. So the goal is the nearest reachable
            // cell beside it.
            const int target = planner::nearestOpen(cost_, centre, kGoalSearchCells, &reachable);
            if (target < 0 || !field_.reached(target)) continue;

            const float travel = field_.travel(target);
            // A goal under the robot would be counted as reached the instant it
            // was chosen, and exploring would spin picking targets at its feet.
            if (travel < kMinGoalTravelFactor * options_.goal_tolerance_m) continue;

            const float area = revealedArea(snapshot.grid, group);
            if (area < kMinRevealedArea) continue;

            const WorldPoint at = planner::CostGrid::world(target);
            const float turn = std::fabs(wrapAngle(
                std::atan2(at.y - snapshot.pose.y, at.x - snapshot.pose.x) - snapshot.pose.theta));
            // Two discounts on the area a target would reveal: one for how far
            // it is, one for how far the robot has to turn to face it. See
            // AutonomyOptions for why these multiply rather than subtract.
            const float value = area *
                                std::exp(-travel / options_.distance_decay_m) *
                                std::exp(-options_.turn_penalty * turn);
            candidates.push_back({value, target, centre, travel, area});
        }

        std::sort(candidates.begin(), candidates.end(),
                  [](const Candidate& a, const Candidate& b) { return a.value > b.value; });

        std::vector<int> route;
        for (const Candidate& candidate : candidates) {
            if (!planner::tracePath(field_, candidate.goal, route)) {
                rejected_.push_back(candidate.centre);
                continue;
            }
            goal = candidate.goal;
            goal_ = planner::CostGrid::world(goal);
            have_goal_ = true;
            goal_distance_at_choice_ = candidate.travel;
            goal_chosen_at_ = std::chrono::steady_clock::now();
            paused_at_choice_ = paused_total_;
            std::printf("[explore] goal (%+.2f, %+.2f)  %.1f m  %.2f m2  value %.3f  of %d\n",
                        static_cast<double>(goal_.x), static_cast<double>(goal_.y),
                        static_cast<double>(candidate.travel),
                        static_cast<double>(candidate.area),
                        static_cast<double>(candidate.value),
                        static_cast<int>(candidates.size()));
            break;
        }
    }

    if (goal < 0) {
        have_goal_ = false;
        follower_.clear();
        return false;
    }

    std::vector<int> route;
    if (!planner::tracePath(field_, goal, route)) {
        have_goal_ = false;
        follower_.clear();
        return false;
    }
    // The first cell of the route is the one the robot is standing in; steering
    // at it would mean aiming at itself.
    if (route.size() > 1) route.erase(route.begin());

    std::vector<WorldPoint> points;
    planner::toWorld(route, points);
    follower_.setPath(std::move(points), goal_);
    return true;
}

proto::DriveCommand Explorer::step(const MapSnapshot& snapshot) {
    if (snapshot.match_score < min_match_score_) {
        // SLAM does not trust its own pose, so neither do we. Stop and let it
        // re-acquire rather than plan against a position that may be wrong.
        follower_.clear();
        return stop();
    }

    // Rebuilt every cycle, not only on a re-plan: it is the cheap half of
    // planning (one pass plus the inflation), and it is what makes the
    // "has my route just become a wall" check below mean anything.
    cost_.build(snapshot.grid, options_.clearanceM());

    if (follower_.arrived()) {
        // Arrived. Drop the goal AND the blacklist: the map has changed on the
        // way here, so a group that could not be routed to before may be
        // reachable now.
        have_goal_ = false;
        rejected_.clear();
        follower_.clear();
    }

    const auto now = std::chrono::steady_clock::now();
    const bool stale =
        now - planned_at_ >= std::chrono::milliseconds(options_.replan_period_ms);
    const bool may_replan =
        now - planned_at_ >= std::chrono::milliseconds(options_.min_replan_period_ms);
    // A route that now crosses a wall is worth re-planning immediately, but only
    // down to min_replan_period_ms: the robot drives into unknown space by
    // design, and every cell that turns out to be a wall would otherwise trigger
    // a full sweep on the very next cycle.
    const bool due = follower_.empty() || stale ||
                     (may_replan && planner::pathBlocked(cost_, follower_.path()));
    if (due) {
        planned_at_ = now;
        if (!planPath(snapshot)) {
            // Nothing reachable left worth seeing.
            finished_ = true;
            return stop();
        }
        finished_ = false;
    }
    return follower_.step(snapshot.pose, options_, cost_);
}
