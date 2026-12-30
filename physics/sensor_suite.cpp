#include "sensor_suite.hpp"

namespace sim {

SensorSuite::SensorSuite(const SensorConfig& config, std::unique_ptr<Normals> normals)
    : config_(config), normals_(std::move(normals)) {
    reset();
}

void SensorSuite::reset() {
    normals_->restart();
    gyro_bias = config_.gyro_bias * normals_->next3();
    accel_bias = config_.accel_bias * normals_->next3();
    first_ = true;
    next_baro_ = next_mag_ = next_gps_ = 0.0;
}

bool SensorSuite::due(double t, double& next, double rate) const {
    if (t + 1e-9 < next) return false;
    next += 1.0 / rate;
    return true;
}

fw::SensorReadings SensorSuite::sample(const World& world) {
    const State& s = world.drone.body.state;
    const double t = world.time;
    Vec3 accel;                     // first sample: assume steady
    if (!first_ && t > previous_time_) accel = (s.velocity - previous_velocity_) / (t - previous_time_);
    first_ = false;
    previous_velocity_ = s.velocity;
    previous_time_ = t;

    // The order of the random numbers is part of what a seed means: keep it.
    fw::SensorReadings r;
    r.t = t;
    r.gyro = s.omega + gyro_bias + config_.gyro_noise * normals_->next3();
    const Vec3 felt = fw::transposed_times(fw::rotation(s.quat), {accel.x, accel.y, accel.z + world.gravity});
    r.accel = felt + accel_bias + config_.accel_noise * normals_->next3();
    if ((r.has_baro = due(t, next_baro_, config_.baro_rate)))
        r.baro_altitude = world.env.altitude(s.position.z) + config_.baro_noise * normals_->next();
    if ((r.has_mag = due(t, next_mag_, config_.mag_rate)))
        r.mag_heading = fw::wrap_angle(fw::to_euler(s.quat).yaw + config_.mag_noise * normals_->next());
    if ((r.has_gps_position = r.has_gps_velocity = due(t, next_gps_, config_.gps_rate))) {
        r.gps_position = s.position + config_.gps_position_noise * normals_->next3();
        r.gps_velocity = s.velocity + config_.gps_velocity_noise * normals_->next3();
    }
    return r;
}

}  // namespace sim
