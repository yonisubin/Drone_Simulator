// 6-DOF motion of the airframe, with a simple ground.
//
// The body is integrated with RK4 at the physics rate. Forces and torques passed to step() are held
// constant over the step, like motor commands from a real controller.
//
// Ground is the plane z = 0 and the drone touches it at its centre of mass (point contact).
// position.z is height above ground; the environment adds the altitude above sea level.
#pragma once

#include "math3d.hpp"   // from /firmware: vectors and quaternions are the only thing both sides share

namespace sim {

using fw::Mat3;
using fw::Quat;
using fw::Vec3;

struct State {
    Vec3 position;      // world, m
    Vec3 velocity;      // world, m/s
    Quat quat;          // body to world
    Vec3 omega;         // body, rad/s
};

struct Frame {
    double mass;        // kg
    Vec3 inertia;       // kg m^2, about the body axes
};

struct Ground {
    double crash_speed;         // m/s
    double crash_tilt;          // rad
    double friction;
    double angular_damping;     // 1/s
};

class RigidBody {
public:
    RigidBody(const Frame& frame, const Ground& ground, double gravity, const State& state);

    void reset(const State& state);

    // force_body: N, e.g. rotor thrust along +z; torque_body: N m; force_world: N, e.g. drag. Gravity is added here.
    void step(double dt, Vec3 force_body, Vec3 torque_body, Vec3 force_world);

    // d/dt of every component of the state
    State derivative(const State& s, Vec3 force_body, Vec3 torque_body, Vec3 force_world) const;

    State state;
    double gravity;                 // m/s^2
    bool on_ground = false;
    bool crashed = false;           // stays where it is until reset()
    double last_impact_speed = 0.0; // m/s

private:
    void resolve_ground(double dt, Vec3 force_body, Vec3 force_world, fw::Vec2 previous_xy);
    void crash();

    Frame frame_;
    Ground ground_;
};

double tilt_angle(Quat q);          // rad between the body z axis and up

}  // namespace sim
