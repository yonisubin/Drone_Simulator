// Drones that keep a minimum distance by talking to each other (3D ORCA).
//
// Five times a second every drone broadcasts a beacon: its own position and velocity estimate, the velocity
// it is aiming for, the spot it is heading to, and how much right of way it has. Each drone then picks its
// own velocity from the beacons it hears. Nobody decides for the others.
//
// The rule is optimal reciprocal collision avoidance (van den Berg et al., 2011). For every other drone, the
// velocities that would bring the two closer than the minimum distance within kHorizon seconds form a cone. A
// plane next to that cone separates the allowed velocities from the rest, and each of the two drones takes
// its share of the change. Of all allowed velocities the drone flies the one closest to what its task wants:
// the smallest possible deviation at that moment. That is a local optimum, not a search over whole routes.
//
// Added to the published method:
// - Drones can't change their velocity at once, so everything is judged from where they will be after their
//   reaction time (kLag), or at their closest moment before that. Big changes take longer.
// - A drone about to stop at its goal is also avoided there, not only on its present course.
// - Right of way (Rank): a drone that can't dodge (take-off, landing, flip) has priority over one that waits
//   too long, over one that works on the spot, over one that is passing by. It covers only what the drone has
//   announced.
// - Two drones that want the same spot take turns: the one with the lower number goes first.
#pragma once

#include "flight_controller.hpp"

namespace fw {

constexpr double kMargin = 0.7;     // m kept on top of the minimum distance: position noise and braking lag
constexpr double kHorizon = 4.0;    // s; conflicts further ahead than this are left alone
constexpr int kMaxPeers = 12;       // nearest conflicts considered at once
constexpr int kMaxPlanes = 2 * kMaxPeers + 6;   // two per peer, climb, sink and up to four on the speed

// Right of way. The higher rank keeps its course and the lower one makes the whole detour.
enum class Rank {
    Moving = 0,
    Working = 1,    // busy at one spot
    Urgent = 2,     // has been held up for too long
    Fixed = 3,      // follows its own course whatever happens
};

// One radio message. All positions are in the frame that the fleet shares.
struct Beacon {
    Vec3 position, velocity;
    Vec3 aim;               // velocity it is steering for
    Vec3 goal;              // spot it is heading to
    Rank rank = Rank::Fixed;
    bool stops = false;     // it will stop there (a circling drone doesn't)
};

// A velocity v is allowed if dot(normal, v) >= bound.
struct Plane {
    Vec3 normal;
    double bound = 0.0;
    double softness = 0.0;  // how readily it gives when the planes can't all be met
};

// How much of the change drone `own_id` makes for the other, 0..1. Both sides get it from the same two beacons,
// so the shares always add up to 1 (or 0 if neither can dodge).
double share_of_detour(const Beacon& own, int own_id, const Beacon& other, int other_id, double distance);

// The velocity closest to `wanted` that all planes allow. If they leave nothing over, each gives way in
// proportion to its softness squared, so there is always an answer. count: at most kMaxPlanes.
Vec3 nearest_allowed(Vec3 wanted, const Plane* planes, int count);

// One decision: tell it who is flying what, `hear` every beacon, then `solve`.
class SafeVelocity {
public:
    // own: our last beacon; age: s since the beacons were sent; the rest is our present state and wish.
    // Our own aim comes from our last beacon too, not from the latest decision: both sides split the room
    // between them from the same two messages, so together they can't use more than there is.
    SafeVelocity(int own_id, const Beacon& own, double age, Vec3 position, Vec3 velocity, Vec3 wanted, double min_distance);

    void hear(int id, const Beacon& beacon);
    Vec3 solve();                                       // the allowed velocity closest to `wanted`
    int in_the_way_count() const { return in_the_way_count_; }
    int in_the_way(int k) const { return in_the_way_[k]; }  // the drones that made it differ from `wanted`

private:
    struct Peer {
        int id = 0;
        Beacon beacon;
        Vec3 offset;        // from us to it, by now
        double gap = 0.0;
    };

    int own_id_;
    Beacon own_;
    double age_;
    Vec3 position_, velocity_, wanted_;
    double min_distance_, distance_;
    Peer peers_[kMaxPeers];     // the nearest, sorted by distance
    int peer_count_ = 0;
    int in_the_way_[kMaxPeers] = {};
    int in_the_way_count_ = 0;
};

// Sits between a drone's mission and its flight controller. The mission knows nothing about it: its setpoint
// is only replaced while it would lead too close to somebody.
//
// At each control tick, after the estimator and the mission have run:
//     if (avoider.due(t, dt, fc, may_dodge)) { decision = avoider.begin(t - beacons_sent_at, fc);
//                                              for each beacon heard: decision.hear(id, beacon);
//                                              avoider.finish(decision, fc, step); }
//     command = avoider.control(fc, dt);
class Avoider {
public:
    // home: where this drone's own (0, 0, 0) is in the shared frame
    Avoider(int id, Vec3 home, double min_distance) : id_(id), home_(home), min_distance_(min_distance) {}

    void reset();
    // The message to send now. may_dodge: false while the drone does something it can't dodge in.
    Beacon broadcast(const FlightController& fc, bool may_dodge);

    bool due(double t, double dt, const FlightController& fc, bool may_dodge);
    SafeVelocity begin(double beacon_age, const FlightController& fc) const;
    // step: number of the mission step, to notice when it makes no progress because of the others
    void finish(SafeVelocity& decision, const FlightController& fc, int step);
    const MotorCommand& control(FlightController& fc, double dt) const;

    int avoiding_count() const { return avoiding_count_; }
    int avoiding(int k) const { return avoiding_[k]; }      // the drones being avoided right now
    int times_avoided() const { return times_avoided_; }

private:
    void stop_dodging(Vec3 aim);

    int id_;
    Vec3 home_;
    double min_distance_;
    Beacon sent_;
    int avoiding_[kMaxPeers] = {};
    int avoiding_count_ = 0, times_avoided_ = 0, held_step_ = -1;
    double held_up_ = 0.0;          // s without progress in the current step because of others
    double next_decision_ = 0.0;
    bool dodging_ = false;
    Vec3 dodge_;
    Vec3 aim_;                      // velocity last decided on, whether dodging or not
};

}  // namespace fw
