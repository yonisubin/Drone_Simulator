// One drone flying through its environment.
#pragma once

#include "drone.hpp"
#include "environment.hpp"

namespace sim {

class World {
public:
    World(double dt, Drone drone, Environment environment);

    void reset(const State& state);

    // `steps` physics steps with the same motor commands: gusts evolve, the height decides air density, gravity
    // and ground effect, the airspeed decides the drag, and the drone moves.
    void step(const PerMotor& commands, int steps = 1);

    void sample_environment();          // the values below, at the drone's present height
    double hover_command() const { return drone.motors.hover_command(drone.mass * gravity, density_ratio); }
    double airspeed() const { return fw::norm(drone.body.state.velocity - wind); }

    const double dt;                    // s
    Drone drone;
    Environment env;
    double time = 0.0;                  // s
    double density = 0.0, density_ratio = 0.0;
    double gravity = 0.0;
    double ground_effect = 1.0;
    Vec3 wind;
};

}  // namespace sim
