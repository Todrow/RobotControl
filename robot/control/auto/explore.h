#pragma once
// Exploration: drive to the place that opens up the most unseen space for the
// least effort.
//
// A frontier is an unknown cell that touches known free space -- the edge of
// what the robot has looked at. Driving to one and looking around turns unknown
// into known, which creates new frontiers further out. Repeat until none are
// left and the room is mapped. That is the whole idea; everything below is
// bookkeeping around it.
//
// Choosing between frontiers is where a naive explorer falls over, and it falls
// over in a specific way: it spins on the spot. Three things prevent that here.
//
//  - Frontier cells are grouped, and a group is judged by how much unseen space
//    lies BEHIND it, not by how many cells its border is made of. Isolated
//    unknown cells are almost always artefacts -- a gap between two lidar beams,
//    a cell the robot has not looked at twice yet -- and a single such cell has
//    an eight-cell border, which sails past any threshold counted the naive way.
//    A doorway opens onto a whole room; a beam gap opens onto two cells.
//  - Value decays with distance AND with how far the robot has to turn to face
//    the target. Plain "nearest" treats a target behind the robot as being just
//    as good as one straight ahead. It is not: reaching it costs a pivot, during
//    which the robot maps nothing and the map slides under it. Paying for
//    rotation is what makes the robot pick a direction and keep it.
//  - Once a goal is chosen it is kept until it is reached, becomes unreachable,
//    or stops being a frontier. Re-deciding every cycle means the robot turns
//    towards a new target before it has made any progress towards the last one,
//    and it never actually goes anywhere.
//
// The search itself lives in planner.h; the steering in path_follower.h. What is
// left here is only the question this class exists to answer: of everywhere the
// robot could go, which place is worth going to.

#include <chrono>
#include <cstdint>
#include <vector>

#include "control/auto/map_types.h"
#include "tuning.h"
#include "control/auto/path_follower.h"
#include "control/auto/planner.h"
#include "options.h"
#include "protocol.h"
#include "state.h"

class Explorer {
public:
    // `min_match_score` is the SLAM threshold: the explorer refuses to drive on
    // a pose SLAM itself would not accept. Passed in rather than hard-coded so
    // there is exactly one number, not two that can drift apart.
    Explorer(const AutonomyOptions& options, float min_match_score)
        : options_(options), min_match_score_(min_match_score) {}

    // How much unseen space a frontier group has to open up before it is worth
    // driving to, in SQUARE METRES. This is the unknown area flooded from behind
    // the group, not the group own size.
    //
    // In metres rather than cells so that changing the grid resolution does not
    // silently change what counts as worth exploring.
    static constexpr float kMinRevealedArea = tuning::explore::min_revealed_area_m2;
    // Stop measuring once this much has been found: past here it is plainly a
    // real place to go, and flooding an entire unexplored floor to learn that
    // would be wasted work. It also puts a ceiling on the score, so a group that
    // opens onto the whole outdoors cannot outbid every doorway in the building.
    static constexpr float kRevealedCapArea = tuning::explore::revealed_cap_area_m2;
    // There is deliberately NO minimum on the number of cells in a frontier
    // group, which is where this departs from the reference implementation.
    // Group size cannot tell a doorway from an artefact at 10 cm cells: once
    // inflation has cleared a robot radius around both jambs, a 0.5 m doorway
    // can present a SINGLE unblocked frontier cell, while a stray unknown cell
    // in the middle of the floor presents one too. What separates them is what
    // lies behind, which is what kMinRevealedArea measures.
    // A goal nearer than this many tolerances would be counted as reached the
    // moment it was chosen, and exploring would spin in place picking targets
    // under the robot. Three is enough to guarantee the robot has to drive
    // somewhere to claim one.
    static constexpr float kMinGoalTravelFactor = tuning::explore::min_goal_travel_factor;
    // How far from a frontier group centre to look for somewhere the robot can
    // actually stand. Has to cover the inflation radius, or every doorway looks
    // unreachable.
    static constexpr int kGoalSearchCells = tuning::planner::goal_search_cells;

    // One cycle against the latest map. Returns what the robot should do now:
    // STOP when there is nowhere left to go, when the map is not trustworthy, or
    // when no route to any frontier exists.
    proto::DriveCommand step(const MapSnapshot& snapshot);

    // True once a full search found no reachable frontier worth going to: the
    // reachable area is mapped. Not the same as "no unknown cells exist" -- a
    // room behind a closed door stays unknown forever, and that is correct.
    bool finished() const noexcept { return finished_; }

    const std::vector<WorldPoint>& path() const noexcept { return follower_.path(); }
    bool haveGoal() const noexcept { return have_goal_; }
    WorldPoint goal() const noexcept { return goal_; }

    // Total time the stop-and-scan crutch has spent holding the robot still.
    // goal_timeout_ms is a wall-clock deadline, but with the crutch on, most of
    // the wall clock is pauses: a goal the robot is making steady progress
    // towards would time out purely because it spent the budget standing still
    // collecting scans. Subtracting the pauses keeps the deadline measuring what
    // it was written to measure -- time spent failing to get somewhere.
    //
    // Remove with the crutch: delete this, the member, and the subtraction in
    // step(), and the deadline goes back to plain wall-clock time.
    void setPausedTotal(std::chrono::milliseconds paused) noexcept { paused_total_ = paused; }

    void reset();

private:
    // Rebuild the cost grid, sweep from the robot, choose a goal and a route to
    // it. False when nowhere reachable is worth going to.
    bool planPath(const MapSnapshot& snapshot);

    // Mark every frontier cell of the current snapshot: unknown, drivable, and
    // touching a reachable free cell.
    void markFrontiers(const OccupancyGrid& grid);

    // Unknown area, in square metres, reachable through unknown space from this
    // group -- capped, because the answer past the cap does not change anything.
    float revealedArea(const OccupancyGrid& grid, const std::vector<int>& group);

    const AutonomyOptions options_;
    const float min_match_score_;

    planner::CostGrid cost_;
    planner::DistanceField field_;
    PathFollower follower_;

    std::vector<uint8_t> frontier_;
    // Generation stamps instead of a cleared array: every group floods the
    // unknown behind it, and memsetting 160 000 cells per group would cost more
    // than the flood. Two groups opening onto the same room BOTH get to claim
    // it, which is right -- either one leads there.
    std::vector<int32_t> visited_;
    int32_t generation_ = 0;

    // The goal survives between re-plans; see the header comment.
    WorldPoint goal_;
    bool have_goal_ = false;
    // How far the goal was when it was chosen. The goal is not reconsidered
    // until half of that has been covered -- the standard cure for a frontier
    // explorer that swaps targets before it has made progress on either.
    float goal_distance_at_choice_ = 0.0f;
    std::chrono::steady_clock::time_point goal_chosen_at_{};
    // Pauses already spent when the current goal was chosen, and the running
    // total. Their difference is how much of this goal's wall clock went on
    // standing still. See setPausedTotal.
    std::chrono::milliseconds paused_total_{0};
    std::chrono::milliseconds paused_at_choice_{0};

    // Group centres no route could be built to. Cleared on arrival, because by
    // then the map has changed and an old refusal says nothing about the new one.
    std::vector<int> rejected_;

    std::chrono::steady_clock::time_point planned_at_{};
    bool finished_ = false;
};
