#pragma once
// Stop-and-scan: drive in short bursts, then stand still and let the lidar work.
//
// A CRUTCH, and it is meant to be thrown away. This robot has no odometry, so
// the only thing that knows it moved is the scan matcher, and the matcher only
// works on scans that were taken while the robot was holding still. Drive
// continuously and every revolution is smeared across the motion that happened
// during it; the matcher scores them worse and worse until it rejects them all,
// and the pose stops tracking reality. When odometry lands, delete this file,
// its one call site in autonomy.cpp and the paused-clock line in explore.cpp.
//
// Why bursts of MOTION and not simply a lower speed: below roughly 31% the
// wheels slip instead of turning, so the drive has a floor it cannot go under.
// The quantity that has to come down is therefore not speed but how much
// movement happens between two scans, and the only remaining way to lower that
// is to move for less of the time.
//
// The number that matters is the turn. The matcher searches a window of
// +-SlamOptions::search_radius_deg around the pose it had last; a burst that
// rotates the robot further than that window puts the true heading outside the
// set of poses the search can even consider, and no amount of standing still
// afterwards recovers it -- the seed is wrong and the window around the wrong
// seed does not contain the answer. That is exactly the failure where the score
// collapses and never comes back. kTurnPulse exists to keep one burst well
// inside the window.
//
// No sockets, no clock of its own, no knowledge of the drive: the caller passes
// the time in and gets back the command it should publish, the same shape as
// supervisor/recovery.h and for the same reason -- it is what makes the timing
// testable without a robot. The safety gate still runs downstream, untouched.

#include <chrono>
#include <memory>

#include "control/auto/map_types.h"
#include "tuning.h"
#include "protocol.h"

// THE SWITCH. false restores continuous driving exactly as it was before this
// file existed -- gate() becomes a pass-through and nothing else changes.
inline constexpr bool kStopAndScan = tuning::autonomy::stop_and_scan;

class StopAndScan {
public:
    explicit StopAndScan(bool enabled = kStopAndScan) : enabled_(enabled) {}
    using Clock = std::chrono::steady_clock;

    // How long one burst of motion may last, per kind of motion.
    //
    // Measured on the robot: at the autonomy speed it pivots a full turn in
    // 0.8-1.0 s, so 360-450 deg/s. Held against the +-60 degree search window,
    // the margin this leaves is what the whole crutch rests on, and raising it
    // is the first thing that will break it.
    //
    // READ THIS BEFORE CHANGING IT. The budget is enforced at the resolution the
    // autonomy thread publishes at, which is kCycle = 50 ms, so what reaches the
    // wheels is the budget rounded UP to the next multiple of 50 ms. At 65 ms a
    // burst is published at 0 ms and again at 50 ms and only stops at 100 ms, so
    // the motors run for 100 ms -- about 40 degrees, and only 1.5 times inside
    // the window rather than the 3 times a single-tick burst gives. Anything in
    // (50, 100] costs the same 100 ms; the budget only buys what the publish
    // rate can deliver. To make the number mean what it says, autonomy would
    // have to wake on the burst deadline instead of on its own period.
    //
    // Driving straight is far cheaper, and not for the reason it first looks.
    // How badly one revolution smears depends on SPEED, not on how long the
    // burst lasts: at 31% the robot covers about 155 mm/s, so every scan is
    // smeared over some 1.5 cm whether the burst is 200 ms or 400. What a longer
    // straight burst really costs is displacement accumulated between clean
    // fixes -- 400 ms is about 6 cm, against a 0.60 m translation window. Ten
    // times the margin, where the pivot has three. So the straight burst is
    // where the robot is allowed to actually make progress, and shortening it
    // buys map quality that is not for sale.
    static constexpr auto kTurnPulse = std::chrono::milliseconds(tuning::autonomy::turn_pulse_ms);
    static constexpr auto kDrivePulse = std::chrono::milliseconds(tuning::autonomy::drive_pulse_ms);

    // How many revolutions to collect before moving again. Counted as scans SLAM
    // actually accepted, not as elapsed time: a revolution takes ~100 ms and the
    // lidar module publishes whatever it has when the period is up, so the first
    // scan to arrive after the wheels stop is still half smeared. Waiting for
    // whole accepted scans is the honest test that clean data landed.
    static constexpr int kCleanScans = tuning::autonomy::clean_scans;
    // A floor under the pause even if scans arrive suspiciously fast, and a
    // ceiling for the case SLAM is rejecting everything -- with nothing being
    // accepted the counter never moves, and without the ceiling the robot would
    // stand there forever waiting for a scan that is never going to come.
    static constexpr auto kMinSettle = std::chrono::milliseconds(tuning::autonomy::min_settle_ms);
    static constexpr auto kMaxSettle = std::chrono::milliseconds(tuning::autonomy::max_settle_ms);

    // One autonomy cycle. `wanted` is what the planner decided; the return value
    // is what to publish. `snapshot` is the latest SLAM revision -- SLAM
    // publishes a fresh shared_ptr per accepted scan, so pointer identity is all
    // the pause needs to count them. `now` comes from the caller; this class
    // never reads the clock itself.
    //
    // A STOP passes through untouched and re-arms the burst: the robot is
    // already still, the scans are already clean, and there is nothing to pause
    // for.
    proto::DriveCommand gate(Clock::time_point now, const proto::DriveCommand& wanted,
                             const std::shared_ptr<const MapSnapshot>& snapshot);

    // Total time spent standing still in pauses, since the last reset. Deadlines
    // measured in wall-clock time have to subtract this or they spend most of
    // their budget on pauses -- see Explorer::setPausedTotal.
    std::chrono::milliseconds pausedTotal() const noexcept { return paused_total_; }

    // A mode change starts a fresh burst; the pause clock starts over with it.
    void reset() noexcept;

private:
    const bool enabled_;
    enum class Phase { Driving, Settling };

    // How long the burst in progress is allowed to last, given what the planner
    // is asking for right now. Re-derived every cycle rather than fixed when the
    // burst opened: a burst that starts out driving forward and switches to a
    // pivot half way through must be judged as a pivot from that moment, or it
    // would spend the long straight-line budget on rotation.
    Clock::duration budgetFor(proto::Direction direction) const noexcept;

    Phase phase_ = Phase::Driving;
    Clock::time_point phase_started_{};
    bool pulse_open_ = false;
    // The snapshot the current pause started from, and how many distinct ones
    // have arrived since. Held as a raw pointer only to compare identity: the
    // shared_ptr the caller owns keeps the object alive for as long as this
    // matters, and a dangling value could only ever compare unequal, which reads
    // as "a new scan arrived" and ends the pause a little early.
    const MapSnapshot* settle_from_ = nullptr;
    int scans_seen_ = 0;
    std::chrono::milliseconds paused_total_{0};
};
