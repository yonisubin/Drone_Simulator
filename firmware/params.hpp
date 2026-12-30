// What is configured into the flight controller, as in a ground-station app: its beliefs about the
// drone, its gains and its limits. The values come from config/drone_default.yaml.
#pragma once

#include "math3d.hpp"

namespace fw {

constexpr int kMotors = 4;

struct Airframe {
    double mass = 0.0;                  // kg
    double gravity = 0.0;               // m/s^2
    Vec3 inertia;                       // kg m^2, diagonal
    Vec2 motor_xy[kMotors];             // m, body FLU
    double motor_spin[kMotors] = {};    // +1 CCW, -1 CW (seen from above)
    double max_thrust_per_motor = 0.0;  // N at command 1.0, sea level
    double torque_per_thrust = 0.0;     // m, rotor reaction torque per newton of thrust

    double hover_thrust() const { return mass * gravity; }
};

struct PidGains {
    double kp = 0.0, ki = 0.0, kd = 0.0, i_limit = 0.0;
};

struct Limits {
    double max_tilt_deg = 0.0, max_rate_deg = 0.0, max_yaw_rate_deg = 0.0;
    double max_speed = 0.0, max_climb_rate = 0.0, max_descent_rate = 0.0;  // m/s
    double max_accel = 0.0;                                                // m/s^2, horizontal
};

struct EstimatorGains {
    double attitude_kp = 0.0, attitude_ki = 0.0, heading_kp = 0.0, accel_gate = 0.0;
    double accel_process_noise = 0.0, accel_bias_process_noise = 0.0;
    double baro_noise = 0.0, gps_position_noise = 0.0, gps_velocity_noise = 0.0;
};

struct Params {
    Airframe airframe;
    double idle_command = 0.0;
    Limits limits;
    PidGains rate_pid[3];               // roll, pitch, yaw
    double angle_p[3] = {};
    PidGains velocity_pid_xy, velocity_pid_z;
    double position_p_xy = 0.0, position_p_z = 0.0;
    double d_filter_hz = 0.0;
    EstimatorGains estimator;
};

}  // namespace fw
