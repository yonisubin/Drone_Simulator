// Simulated sensor hardware: turns the true state into what the flight controller's sensors report.
//
// - IMU (gyro and accelerometer), at every control tick. The accelerometer measures everything except gravity, in the
//   body frame, so it reads +g "up" at rest. The acceleration is the average since the last sample, like after a real
//   IMU's anti-alias filter. Both have white noise plus a bias drawn at power-up.
// - Barometer: altitude above sea level + noise, at its own rate.
// - Magnetometer: heading + noise (a simplification of a 3-axis one after tilt compensation).
// - GPS: local ENU position and velocity + noise, at its own slow rate.
//
// Sensors are physics because they need the truth. The firmware only gets the readings.
#pragma once

#include <memory>
#include <utility>

#include "noise.hpp"
#include "sensors.hpp"      // from /firmware: the format of the readings
#include "world.hpp"

namespace sim {

struct SensorConfig {
    double gyro_noise, gyro_bias, accel_noise, accel_bias;      // standard deviations: rad/s, m/s^2
    double baro_noise, baro_rate;                               // m, Hz
    double mag_noise, mag_rate;                                 // rad, Hz
    double gps_position_noise, gps_velocity_noise, gps_rate;    // m, m/s, Hz
};

class SensorSuite {
public:
    SensorSuite(const SensorConfig& config, std::unique_ptr<Normals> normals);

    void reset();                   // power up again: the same biases and noise
    fw::SensorReadings sample(const World& world);

    Vec3 gyro_bias, accel_bias;

private:
    bool due(double t, double& next, double rate) const;

    SensorConfig config_;
    std::unique_ptr<Normals> normals_;
    bool first_ = true;
    Vec3 previous_velocity_;
    double previous_time_ = 0.0;
    double next_baro_ = 0.0, next_mag_ = 0.0, next_gps_ = 0.0;
};

}  // namespace sim
