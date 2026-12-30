// Mixer: desired total thrust and body torques -> one command per motor.
//
// Works in physical units. The allocation matrix maps the thrust of each motor to
// [total thrust, roll torque, pitch torque, yaw torque]; its inverse gives the motor thrusts. Thrust
// becomes a command with the motor's static curve T = T_max * u^2.
//
// When the motors can't deliver everything, the priorities are (highest first): roll/pitch torque, yaw
// torque, total thrust. Staying upright matters more than climbing or turning.
#pragma once

#include "params.hpp"

namespace fw {

struct MotorCommand {
    double u[kMotors] = {};     // 0..1
};

class Mixer {
public:
    Mixer() = default;
    explicit Mixer(const Airframe& airframe, double idle_command = 0.0);

    // total thrust in N, torque in N m
    MotorCommand commands(double collective, Vec3 torque);
    bool saturated() const { return saturated_; }   // the last request could not be met in full
    bool valid() const { return valid_; }           // false: this motor layout can't make every torque

private:
    double inverse_[kMotors][4] = {};
    double t_min_ = 0.0, t_max_ = 0.0;
    bool saturated_ = false, valid_ = false;
};

}  // namespace fw
