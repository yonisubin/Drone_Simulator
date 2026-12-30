#include "avoidance.hpp"

namespace fw {

namespace {
constexpr double kLag = 0.4;            // s a drone takes to reach a newly chosen velocity
constexpr double kAcceleration = 3.0;   // m/s^2; a big change of velocity takes longer than kLag
constexpr double kCreep = 0.2;          // m/s; how far a drone with right of way may go beyond what it last announced
constexpr double kRecovery = 1.0;       // s to restore the distance if it is ever undercut
constexpr double kMaxClimb = 2.5, kMaxSink = 1.8;   // m/s while dodging, a little inside the controller's limits
constexpr double kMaxDodgeSpeed = 4.0;  // m/s horizontally
constexpr double kFloor = 2.0;          // m; dodging never goes lower than this
constexpr double kHeadOn = 0.1;         // sideways part of an approach below which the drones just pick a side
constexpr double kSoftness = 1.0 / 30.0;    // of the planes that keep the distance
constexpr double kLimitSoftness = 1e-3;     // of the drone's own limits

constexpr double kDecisionInterval = 0.1;   // s between decisions
constexpr double kWorkingSpeed = 0.6;   // m/s; a drone that wants to move slower than this is busy at one spot
constexpr double kHeldUpAfter = 10.0;   // s of standing still because of others before it asks for right of way

// The offset, turned a little if the drones are exactly in line. Otherwise both would brake and wait for
// ever: braking is the smallest change as long as no side is better than the other. They keep to the side
// they already pass on, or else each to its own right.
Vec3 pick_a_side(Vec3 offset, Vec3 relative) {
    const double d = norm(offset);
    if (d < 1e-6) return {1e-3, 0.0, 0.0};
    const Vec3 ahead = offset / d;
    const double speed = norm(relative);
    Vec3 side = relative - dot(relative, ahead) * ahead;
    const double sideways = norm(side);
    if (speed > 0.5 && sideways > 0.02 * speed) {
        if (sideways > kHeadOn * speed) return offset;
        side = side / sideways;
    } else {
        side = {ahead.y, -ahead.x, 0.0};
        if (norm(ahead.xy()) < 0.1) side = {std::copysign(1.0, ahead.z), 0.0, 0.0};     // one above the other
        side = side / norm(side);
    }
    return offset - (kHeadOn * d) * side;       // as if the other were slightly to the opposite side
}

double part(double share, double change, double creep) {
    if (change <= 0.0) return 0.5 * change;
    return share > 0.0 ? share * change : -creep;
}

// How much further a drone gets while changing from velocity to aim than kLag accounts for.
Vec3 overshoot(Vec3 velocity, Vec3 aim) {
    const Vec3 change = velocity - aim;
    return std::max(0.0, norm(change) / (2.0 * kAcceleration) - kLag) * change;
}

// offset: from us to the other drone; own, other: the velocities both announced. If they need to change, `share`
// of the change is ours. If there is room to spare, each may use half of it, whoever has right of way. Right of
// way also covers only what was announced: without a share we may still not turn towards the other faster than
// it can react (kCreep per decision).
Plane orca_plane(Vec3 offset, Vec3 own, Vec3 other, double distance, double share) {
    const Vec3 relative = own - other;
    offset = pick_a_side(offset, relative);
    const double d2 = dot(offset, offset), r2 = distance * distance;
    if (d2 <= r2) {     // already too close: open the gap again, never narrow it
        const double d = std::sqrt(d2);
        const Vec3 n = -1.0 / d * offset;
        return {n, dot(n, own) + part(share, (distance - d) / kRecovery - dot(n, relative), 0.0), kSoftness};
    }
    Vec3 w = relative - offset / kHorizon;
    const double along = dot(w, offset);
    double radius;
    if (along < 0.0 && along * along > r2 * dot(w, w)) {
        radius = distance / kHorizon;           // the rounded tip of the cone
    } else {
        const Vec3 turn = cross(offset, relative);
        const double b = dot(offset, relative), c = dot(relative, relative) - dot(turn, turn) / (d2 - r2);
        const double t = (b + std::sqrt(std::max(0.0, b * b - d2 * c))) / d2;
        w = relative - t * offset;
        radius = distance * t;                  // its side
    }
    const double length = norm(w);
    const Vec3 n = length > 1e-6 ? w / length : -1.0 / std::sqrt(d2) * offset;
    return {n, dot(n, own) + part(share, radius - length, kCreep), kSoftness};
}

// Solves gram * x = need for the active rows and columns (Cholesky; the softness keeps it positive definite).
// Rows that are not active get 0.
void solve_active(const double (&gram)[kMaxPlanes][kMaxPlanes], const double* need, const bool* active, int count, double* x) {
    int index[kMaxPlanes], n = 0;
    for (int i = 0; i < count; ++i) {
        x[i] = 0.0;
        if (active[i]) index[n++] = i;
    }
    double l[kMaxPlanes][kMaxPlanes], y[kMaxPlanes];
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j <= i; ++j) {
            double sum = gram[index[i]][index[j]];
            for (int k = 0; k < j; ++k) sum -= l[i][k] * l[j][k];
            l[i][j] = i == j ? std::sqrt(std::max(sum, 1e-18)) : sum / l[j][j];
        }
        y[i] = need[index[i]];
        for (int k = 0; k < i; ++k) y[i] -= l[i][k] * y[k];
        y[i] /= l[i][i];
    }
    for (int i = n - 1; i >= 0; --i) {
        for (int k = i + 1; k < n; ++k) y[i] -= l[k][i] * y[k];
        y[i] /= l[i][i];
        x[index[i]] = y[i];
    }
}

}  // namespace

double share_of_detour(const Beacon& own, int own_id, const Beacon& other, int other_id, double distance) {
    if (own.rank == Rank::Fixed) return 0.0;
    if (own.rank != other.rank) return own.rank < other.rank ? 1.0 : 0.0;
    const Vec3 gap = own.goal - other.goal;
    if (dot(gap, gap) < distance * distance) return own_id > other_id ? 1.0 : 0.0;  // both want the same spot
    return 0.5;
}

// Exact active-set solution (Lawson-Hanson) of the dual problem.
Vec3 nearest_allowed(Vec3 wanted, const Plane* planes, int count) {
    double gram[kMaxPlanes][kMaxPlanes], need[kMaxPlanes], force[kMaxPlanes] = {};
    bool active[kMaxPlanes] = {};
    for (int i = 0; i < count; ++i) {
        for (int j = 0; j < count; ++j) gram[i][j] = dot(planes[i].normal, planes[j].normal);
        gram[i][i] += planes[i].softness * planes[i].softness;
        need[i] = planes[i].bound - dot(planes[i].normal, wanted);
    }
    for (int round = 0; round < 4 * count; ++round) {
        int worst = -1;
        double most = 1e-9;
        for (int i = 0; i < count; ++i) {
            if (active[i]) continue;
            double missing = need[i];
            for (int j = 0; j < count; ++j) missing -= gram[i][j] * force[j];
            if (missing > most) {
                most = missing;
                worst = i;
            }
        }
        if (worst < 0) break;
        active[worst] = true;
        while (true) {
            double trial[kMaxPlanes], step = 1.0;
            solve_active(gram, need, active, count, trial);
            bool negative = false;
            for (int i = 0; i < count; ++i)
                if (active[i] && trial[i] <= 0.0) {
                    const double fall = force[i] - trial[i];
                    step = std::min(step, fall > 0.0 ? force[i] / fall : 0.0);
                    negative = true;
                }
            for (int i = 0; i < count; ++i) force[i] = negative ? force[i] + step * (trial[i] - force[i]) : trial[i];
            if (!negative) break;
            for (int i = 0; i < count; ++i) active[i] = active[i] && force[i] > 1e-12;
        }
    }
    for (int i = 0; i < count; ++i) wanted = wanted + force[i] * planes[i].normal;
    return wanted;
}

SafeVelocity::SafeVelocity(int own_id, const Beacon& own, double age, Vec3 position, Vec3 velocity, Vec3 wanted,
                           double min_distance)
    : own_id_(own_id), own_(own), age_(age), position_(position), velocity_(velocity), wanted_(wanted),
      min_distance_(min_distance), distance_(min_distance + kMargin) {}

void SafeVelocity::hear(int id, const Beacon& b) {
    const Vec3 offset = b.position + age_ * b.velocity - position_;     // where it is by now
    const double gap = norm(offset);
    const double fastest = std::max(norm(b.aim), norm(b.velocity)) + std::max(norm(velocity_), norm(wanted_));
    if (gap >= distance_ + kHorizon * fastest) return;
    int place = peer_count_;
    while (place > 0 && peers_[place - 1].gap > gap) --place;
    if (place >= kMaxPeers) return;
    if (peer_count_ < kMaxPeers) ++peer_count_;
    for (int k = peer_count_ - 1; k > place; --k) peers_[k] = peers_[k - 1];
    Peer& peer = peers_[place];
    peer.id = id;
    peer.beacon = b;
    peer.offset = offset;
    peer.gap = gap;
}

Vec3 SafeVelocity::solve() {
    Plane planes[kMaxPlanes];
    int count = 0;
    in_the_way_count_ = 0;
    const Vec3 own_overshoot = overshoot(velocity_, own_.aim);
    for (int k = 0; k < peer_count_; ++k) {
        const Peer& peer = peers_[k];
        const Beacon& other = peer.beacon;
        const int first = count;
        double share = share_of_detour(own_, own_id_, other, peer.id, distance_);
        // Right of way or not, never sit still inside the minimum distance.
        if (share == 0.0 && peer.gap < min_distance_ && own_.rank != Rank::Fixed) share = 0.5;
        // Judged after both have reacted, or when they pass each other if that is sooner: a fast pair would
        // otherwise look safely past each other while its closest moment is still to come.
        const Vec3 closing = other.velocity - velocity_;
        const double passing = -dot(peer.offset, closing) / std::max(dot(closing, closing), 1e-9);
        const Vec3 then = peer.offset + clamp(passing, 0.0, kLag) * closing + overshoot(other.velocity, other.aim) - own_overshoot;
        planes[count++] = orca_plane(then, own_.aim, other.aim, distance_, share);
        if (share > 0.0 && other.stops) {
            const double to_goal = norm(other.goal - other.position), speed = norm(other.aim);
            if (0.5 < to_goal && to_goal < kHorizon * speed) {
                const Vec3 parked = other.goal - position_ - kLag * velocity_;
                const double we_pass_at = norm(parked) + distance_;
                if (we_pass_at * speed > to_goal * norm(wanted_))       // not long before it arrives
                    planes[count++] = orca_plane(parked, own_.aim, {}, distance_, 1.0);
            }
        }
        bool blocks = false;
        for (int i = first; i < count; ++i) blocks = blocks || dot(planes[i].normal, wanted_) < planes[i].bound - 1e-3;
        if (blocks) in_the_way_[in_the_way_count_++] = peer.id;
    }
    if (in_the_way_count_ == 0) return wanted_;

    planes[count++] = {{0.0, 0.0, 1.0}, std::max(-kMaxSink, std::min(0.0, kFloor - position_.z)), kLimitSoftness};
    planes[count++] = {{0.0, 0.0, -1.0}, -kMaxClimb, kLimitSoftness};
    const double top_speed = std::max(kMaxDodgeSpeed, norm(wanted_.xy()));
    Vec3 v;
    for (int round = 0; round < 4; ++round) {
        v = nearest_allowed(wanted_, planes, count);
        const double speed = norm(v.xy());
        if (speed <= 1.02 * top_speed) break;
        planes[count++] = {{-v.x / speed, -v.y / speed, 0.0}, -top_speed, kLimitSoftness};
    }
    return v;
}

// --- Avoider ----------------------------------------------------------------------------------------

void Avoider::reset() { *this = Avoider(id_, home_, min_distance_); }

void Avoider::stop_dodging(Vec3 aim) {
    avoiding_count_ = 0;
    dodging_ = false;
    aim_ = aim;
}

Beacon Avoider::broadcast(const FlightController& fc, bool may_dodge) {
    const Estimate& est = fc.estimator.estimate;
    const Setpoint& sp = fc.setpoint;
    sent_.position = sent_.goal = est.position + home_;
    sent_.velocity = sent_.aim = est.velocity;
    sent_.rank = Rank::Fixed;
    sent_.stops = false;
    if (may_dodge) {
        sent_.aim = aim_;
        sent_.goal = Vec3{sp.position_xy.x, sp.position_xy.y, sp.altitude} + home_;
        sent_.stops = sp.feedforward_xy.x == 0.0 && sp.feedforward_xy.y == 0.0;
        sent_.rank = held_up_ > kHeldUpAfter                        ? Rank::Urgent
                     : norm(fc.wanted_velocity()) < kWorkingSpeed   ? Rank::Working
                                                                    : Rank::Moving;
    }
    return sent_;
}

bool Avoider::due(double t, double dt, const FlightController& fc, bool may_dodge) {
    if (!may_dodge) {
        stop_dodging(fc.estimator.estimate.velocity);
        return false;
    }
    if (t < next_decision_) return false;
    next_decision_ = t + kDecisionInterval - 0.5 * dt;
    if (sent_.rank == Rank::Fixed) {
        // Just finished something it couldn't dodge in, and the others still believe that. Nobody expects it to
        // move or to share a detour yet, so it waits for its next beacon (0.2 s).
        stop_dodging({});
        dodging_ = true;
        dodge_ = {};
        return false;
    }
    return true;
}

SafeVelocity Avoider::begin(double beacon_age, const FlightController& fc) const {
    const Estimate& est = fc.estimator.estimate;
    return {id_, sent_, beacon_age, est.position + home_, est.velocity, fc.wanted_velocity(), min_distance_};
}

void Avoider::finish(SafeVelocity& decision, const FlightController& fc, int step) {
    const Vec3 wanted = fc.wanted_velocity(), velocity = fc.estimator.estimate.velocity;
    aim_ = dodge_ = decision.solve();
    const int count = decision.in_the_way_count();
    if (count > 0 && avoiding_count_ == 0) ++times_avoided_;
    avoiding_count_ = count;
    for (int k = 0; k < count; ++k) avoiding_[k] = decision.in_the_way(k);
    dodging_ = count > 0;
    if (held_step_ != step) {
        held_step_ = step;
        held_up_ = 0.0;
    }
    const double speed = norm(wanted);
    if (dodging_ && speed > kWorkingSpeed && dot(velocity, wanted) / speed < 0.3) held_up_ += kDecisionInterval;
}

const MotorCommand& Avoider::control(FlightController& fc, double dt) const {
    if (!dodging_) return fc.control(dt);
    const Setpoint mission = fc.setpoint;
    const Vec3 position = fc.estimator.estimate.position;
    // Position targets that make the controller aim for exactly this velocity.
    Setpoint sp;
    sp.horizontal = Horizontal::Position;
    sp.position_xy = position.xy() + (1.0 / fc.params().position_p_xy) * dodge_.xy();
    sp.vertical = Vertical::Altitude;
    sp.altitude = position.z + dodge_.z / fc.params().position_p_z;
    sp.heading = mission.heading;
    sp.yaw = mission.yaw;
    fc.setpoint = sp;
    const MotorCommand& command = fc.control(dt);
    fc.setpoint = mission;
    return command;
}

}  // namespace fw
