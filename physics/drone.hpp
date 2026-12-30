// The physical quadcopter: airframe, motors with propellers, and optionally a battery.
//
// Each motor gets a command u in [0, 1], what a microcontroller sends to the ESC as PWM or DShot, and turns
// towards u * omega_max with a first-order lag. Each rotor makes, scaled by the air density relative to sea level:
//     thrust          T = k_thrust * omega^2      along body +z
//     reaction torque Q = k_torque * omega^2      about body z, against the rotor's spin
#pragma once

#include <array>
#include <optional>

#include "rigid_body.hpp"

namespace sim {

constexpr int kMotors = 4;
using PerMotor = std::array<double, kMotors>;

struct MotorConfig {
    std::array<fw::Vec2, kMotors> position; // m from the centre, body frame
    PerMotor spin;                          // +1 = CCW seen from above
    double omega_max;                       // rad/s
    double time_constant;                   // s
    double k_thrust, k_torque;
};

struct Wrench {
    Vec3 force, torque;                     // on the airframe, body frame
};

class MotorArray {
public:
    explicit MotorArray(const MotorConfig& config) : config(config) {}

    void reset(const PerMotor& speeds = {}) { omega = speeds, command = {}; }
    void step(double dt, const PerMotor& commands);     // exact first-order solution

    // thrust_factor: extra multiplier such as ground effect
    Wrench wrench(double density_ratio = 1.0, double thrust_factor = 1.0) const;
    double mechanical_power(double density_ratio = 1.0) const;                  // W, all shafts
    double hover_command(double weight, double density_ratio = 1.0) const;      // the same for all motors

    MotorConfig config;
    PerMotor omega{};                       // rad/s
    PerMotor command{};
    PerMotor health{1.0, 1.0, 1.0, 1.0};    // fraction of the top speed a motor still reaches; survives reset()
    double speed_factor = 1.0;              // limit by the supply voltage, set by the battery
};

struct BatteryConfig {
    double cells, cell_full_v, cell_empty_v;
    double capacity;                        // C
    double internal_resistance;             // ohm
    double efficiency;                      // rotor power / electrical power
};

// LiPo pack: V = open-circuit voltage(charge) - I R. The top speed of the motors follows the voltage, so with a
// draining pack or under heavy load the same command gives less thrust.
class Battery {
public:
    explicit Battery(const BatteryConfig& config) : config_(config) { reset(); }

    void reset(double new_charge = 1.0);
    void step(double dt, double mechanical_power);
    double open_circuit_voltage() const;
    double speed_factor() const;            // fraction of the rated top speed at the present voltage

    double charge = 1.0;                    // 0..1
    double current = 0.0;                   // A
    double voltage = 0.0;                   // V

private:
    BatteryConfig config_;
};

struct DroneConfig {
    Frame frame;
    Ground ground;
    MotorConfig motor;
    std::optional<BatteryConfig> battery;
    double gravity;                         // m/s^2 at sea level
};

class Drone {
public:
    Drone(const DroneConfig& config, const State& state);

    void reset(const State& state);

    // One physics step. torque_body_extra: e.g. aerodynamic damping
    void step(double dt, const PerMotor& commands, double density_ratio = 1.0, Vec3 force_world = {},
              Vec3 torque_body_extra = {}, double thrust_factor = 1.0);

    double mass, weight;                    // kg, N at sea level
    RigidBody body;
    MotorArray motors;
    std::optional<Battery> battery;
};

}  // namespace sim
