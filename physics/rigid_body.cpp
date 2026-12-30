#include "rigid_body.hpp"

#include <algorithm>
#include <cmath>

namespace sim {
namespace {

Quat operator+(Quat a, Quat b) { return {a.w + b.w, a.x + b.x, a.y + b.y, a.z + b.z}; }
Quat operator*(double s, Quat q) { return {s * q.w, s * q.x, s * q.y, s * q.z}; }

State operator+(const State& a, const State& b) {
    return {a.position + b.position, a.velocity + b.velocity, a.quat + b.quat, a.omega + b.omega};
}
State operator*(double s, const State& x) { return {s * x.position, s * x.velocity, s * x.quat, s * x.omega}; }

}  // namespace

double tilt_angle(Quat q) { return std::acos(fw::clamp(1 - 2 * (q.x * q.x + q.y * q.y), -1.0, 1.0)); }

RigidBody::RigidBody(const Frame& frame, const Ground& ground, double gravity_, const State& start)
    : gravity(gravity_), frame_(frame), ground_(ground) {
    reset(start);
}

void RigidBody::reset(const State& start) {
    state = start;
    on_ground = state.position.z <= 0.0;
    crashed = false;
    last_impact_speed = 0.0;
}

State RigidBody::derivative(const State& s, Vec3 force_body, Vec3 torque_body, Vec3 force_world) const {
    const Vec3 i = frame_.inertia, w = s.omega;
    Vec3 accel = (fw::rotation(s.quat) * force_body + force_world) / frame_.mass;
    accel.z -= gravity;
    return {s.velocity, accel,
            0.5 * (s.quat * Quat{0.0, w.x, w.y, w.z}),
            // Euler's rotation equation with diagonal inertia: I w' = tau - w x (I w)
            {(torque_body.x - (i.z - i.y) * w.y * w.z) / i.x, (torque_body.y - (i.x - i.z) * w.z * w.x) / i.y,
             (torque_body.z - (i.y - i.x) * w.x * w.y) / i.z}};
}

void RigidBody::step(double dt, Vec3 force_body, Vec3 torque_body, Vec3 force_world) {
    if (crashed) return;
    const auto slope = [&](const State& s) { return derivative(s, force_body, torque_body, force_world); };
    const State start = state;
    const State k1 = slope(start);
    const State k2 = slope(start + 0.5 * dt * k1);
    const State k3 = slope(start + 0.5 * dt * k2);
    const State k4 = slope(start + dt * k3);
    state = start + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
    state.quat = fw::normalized(state.quat);
    resolve_ground(dt, force_body, force_world, start.position.xy());
}

void RigidBody::resolve_ground(double dt, Vec3 force_body, Vec3 force_world, fw::Vec2 previous_xy) {
    State& s = state;
    if (s.position.z > 0.0) {
        on_ground = false;
        return;
    }
    const bool was_on_ground = on_ground;
    if (!was_on_ground) {
        last_impact_speed = std::max(0.0, -s.velocity.z);
        if (last_impact_speed > ground_.crash_speed) return crash();
    }
    if (tilt_angle(s.quat) > ground_.crash_tilt) return crash();

    on_ground = true;
    s.position.z = 0.0;
    s.velocity.z = std::max(0.0, s.velocity.z);

    // Coulomb friction against sliding, proportional to the normal force
    const double applied_up = (fw::rotation(s.quat) * force_body + force_world).z;
    const double normal = std::max(0.0, frame_.mass * gravity - applied_up);
    const double speed = fw::norm(s.velocity.xy());
    const double max_change = ground_.friction * normal / frame_.mass * dt;
    if (speed <= max_change) {
        // Static friction holds: no sliding in this step, and undo the tiny creep of the integration.
        s.velocity.x = s.velocity.y = 0.0;
        if (was_on_ground) s.position.x = previous_xy.x, s.position.y = previous_xy.y;
    } else {
        const double kept = 1.0 - max_change / speed;
        s.velocity.x *= kept, s.velocity.y *= kept;
    }
    s.omega = std::exp(-ground_.angular_damping * dt) * s.omega;
}

void RigidBody::crash() {
    crashed = on_ground = true;
    state.position.z = 0.0;
    state.velocity = state.omega = Vec3{};
}

}  // namespace sim
