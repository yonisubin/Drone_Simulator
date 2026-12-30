#include "world.hpp"

#include <utility>

namespace sim {

World::World(double dt, Drone drone_, Environment environment)
    : dt(dt), drone(std::move(drone_)), env(std::move(environment)) {
    env.wind.reset();
    sample_environment();
}

void World::reset(const State& state) {
    drone.reset(state);
    env.wind.reset();
    time = 0.0;
    sample_environment();
}

void World::sample_environment() {
    const double height = drone.body.state.position.z;
    density = env.density(height);
    density_ratio = density / kSeaLevelDensity;
    gravity = env.gravity(height);
    wind = env.wind.velocity(height);
    ground_effect = env.ground_effect(height);
}

void World::step(const PerMotor& commands, int steps) {
    for (int k = 0; k < steps; ++k) {
        env.wind.update(dt);
        sample_environment();
        const State& s = drone.body.state;
        const Vec3 drag = env.drag_force(s.velocity, wind, density);
        const Vec3 damping = env.damping_torque(s.omega, density_ratio);
        drone.body.gravity = gravity;
        drone.step(dt, commands, density_ratio, drag, damping, ground_effect);
        time += dt;
    }
}

}  // namespace sim
