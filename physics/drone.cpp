#include "drone.hpp"

#include <algorithm>
#include <cmath>

namespace sim {

void MotorArray::step(double dt, const PerMotor& commands) {
    const double approach = 1.0 - std::exp(-dt / config.time_constant);
    for (int i = 0; i < kMotors; ++i) {
        command[i] = fw::clamp(commands[i], 0.0, 1.0);
        const double target = command[i] * config.omega_max * health[i] * speed_factor;
        omega[i] += (target - omega[i]) * approach;
    }
}

Wrench MotorArray::wrench(double density_ratio, double thrust_factor) const {
    Wrench out;
    for (int i = 0; i < kMotors; ++i) {
        const double squared = omega[i] * omega[i];
        const double thrust = thrust_factor * density_ratio * config.k_thrust * squared;
        out.force.z += thrust;
        // lever arm x (0, 0, thrust)
        out.torque.x += config.position[i].y * thrust;
        out.torque.y -= config.position[i].x * thrust;
        // A rotor spinning CCW pushes the airframe CW.
        out.torque.z -= config.spin[i] * density_ratio * config.k_torque * squared;
    }
    return out;
}

double MotorArray::mechanical_power(double density_ratio) const {
    double sum = 0.0;
    for (const double w : omega) sum += density_ratio * config.k_torque * w * w * w;
    return sum;
}

double MotorArray::hover_command(double weight, double density_ratio) const {
    return std::sqrt(weight / (kMotors * density_ratio * config.k_thrust)) / config.omega_max;
}

void Battery::reset(double new_charge) {
    charge = new_charge;
    current = 0.0;
    voltage = open_circuit_voltage();
}

double Battery::open_circuit_voltage() const {
    return config_.cells * (config_.cell_empty_v + (config_.cell_full_v - config_.cell_empty_v) * charge);
}

double Battery::speed_factor() const { return fw::clamp(voltage / (config_.cells * config_.cell_full_v), 0.0, 1.0); }

void Battery::step(double dt, double mechanical_power) {
    const double open = open_circuit_voltage(), r = config_.internal_resistance;
    const double power = std::max(0.0, mechanical_power) / config_.efficiency;
    // P = V I with V = open - I R gives R I^2 - open I + P = 0; the smaller root.
    const double under_root = open * open - 4.0 * r * power;
    current = (open - (under_root > 0 ? std::sqrt(under_root) : 0.0)) / (2.0 * r);
    voltage = open - current * r;
    charge = std::max(0.0, charge - current * dt / config_.capacity);
}

Drone::Drone(const DroneConfig& config, const State& state)
    : mass(config.frame.mass), weight(config.frame.mass * config.gravity),
      body(config.frame, config.ground, config.gravity, state), motors(config.motor) {
    if (config.battery) battery.emplace(*config.battery);
}

void Drone::reset(const State& state) {
    body.reset(state);
    motors.reset();
    if (battery) {
        battery->reset();
        motors.speed_factor = battery->speed_factor();
    }
}

void Drone::step(double dt, const PerMotor& commands, double density_ratio, Vec3 force_world, Vec3 torque_body_extra,
                 double thrust_factor) {
    motors.step(dt, body.crashed ? PerMotor{} : commands);  // prop strike: the rotors stop on impact
    if (battery) {
        battery->step(dt, motors.mechanical_power(density_ratio));
        motors.speed_factor = battery->speed_factor();
    }
    const Wrench rotors = motors.wrench(density_ratio, thrust_factor);
    body.step(dt, rotors.force, rotors.torque + torque_body_extra, force_world);
}

}  // namespace sim
