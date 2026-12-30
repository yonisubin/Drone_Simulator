#include "estimator.hpp"

namespace fw {

namespace {
constexpr int kHomeBaroSamples = 25;            // averaged to set the home altitude (~0.5 s at 50 Hz)
constexpr int kHomeGpsSamples = 20;             // averaged to set the home position (~2 s at 10 Hz)
constexpr double kGpsAccelTimeConstant = 0.2;   // s, low-pass on acceleration derived from GPS velocity
}  // namespace

void AxisKalman::reset() {
    for (int i = 0; i < 3; ++i) {
        x_[i] = 0.0;
        for (int j = 0; j < 3; ++j) p_[i][j] = 0.0;
    }
    p_[0][0] = p_[1][1] = 1.0;
    p_[2][2] = 0.1;
}

void AxisKalman::predict(double accel, double dt) {
    const double a = accel - x_[2], half = 0.5 * dt * dt;
    x_[0] += x_[1] * dt + half * a;
    x_[1] += a * dt;
    // P = F P F' + Q
    const double f[3][3] = {{1.0, dt, -half}, {0.0, 1.0, -dt}, {0.0, 0.0, 1.0}};
    double fp[3][3] = {};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = i; k < 3; ++k) fp[i][j] += f[i][k] * p_[k][j];
    const double g[3] = {half, dt, 0.0}, q = accel_noise_ * accel_noise_;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            p_[i][j] = g[i] * g[j] * q;
            for (int k = j; k < 3; ++k) p_[i][j] += fp[i][k] * f[j][k];
        }
    p_[2][2] += bias_noise_ * bias_noise_ * dt;
}

void AxisKalman::correct(int index, double measurement, double noise) {
    const double innovation = measurement - x_[index];
    const double s = p_[index][index] + noise * noise;
    double k[3], row[3];
    for (int i = 0; i < 3; ++i) {
        k[i] = p_[i][index] / s;
        row[i] = p_[index][i];
    }
    for (int i = 0; i < 3; ++i) {
        x_[i] += k[i] * innovation;
        for (int j = 0; j < 3; ++j) p_[i][j] -= k[i] * row[j];
    }
}

Estimator::Estimator(const EstimatorGains& gains, double gravity) : gains_(gains), gravity_(gravity) {
    for (AxisKalman& axis : axes_) axis = AxisKalman(gains.accel_process_noise, gains.accel_bias_process_noise);
}

void Estimator::reset() {
    estimate = Estimate();
    gyro_bias_ = gps_accel_ = previous_gps_velocity_ = home_gps_ = Vec3();
    previous_gps_time_ = last_heading_ = home_altitude_ = 0.0;
    home_baro_samples_ = home_gps_samples_ = 0;
    initialized_ = has_heading_ = has_gps_velocity_ = false;
    for (AxisKalman& axis : axes_) axis.reset();
}

bool Estimator::home_ready() const {
    return home_baro_samples_ >= kHomeBaroSamples && home_gps_samples_ >= kHomeGpsSamples;
}

// First attitude from gravity (accelerometer) and heading (magnetometer, if it has a sample).
void Estimator::align(const SensorReadings& r) {
    const double roll = std::atan2(r.accel.y, r.accel.z);
    const double pitch = std::atan2(-r.accel.x, std::hypot(r.accel.y, r.accel.z));
    estimate.quat = from_euler(roll, pitch, r.has_mag ? r.mag_heading : 0.0);
    initialized_ = true;
}

void Estimator::update_gps_accel(double t, Vec3 velocity) {
    if (has_gps_velocity_ && t > previous_gps_time_) {
        const double interval = t - previous_gps_time_;
        const Vec3 raw = (velocity - previous_gps_velocity_) / interval;
        gps_accel_ = gps_accel_ + (1.0 - std::exp(-interval / kGpsAccelTimeConstant)) * (raw - gps_accel_);
    }
    previous_gps_velocity_ = velocity;
    previous_gps_time_ = t;
    has_gps_velocity_ = true;
}

const Estimate& Estimator::update(const SensorReadings& r, double dt) {
    if (r.has_mag) {
        last_heading_ = r.mag_heading;
        has_heading_ = true;
    }
    if (r.has_gps_velocity && use_gps_accel) update_gps_accel(r.t, r.gps_velocity);
    if (!initialized_) align(r);
    Estimate& est = estimate;
    const Vec3 gravity{0.0, 0.0, gravity_};

    // --- attitude (Mahony)
    const Mat3 rot = rotation(est.quat);
    Vec3 tilt_error;
    const Vec3 reference = gps_accel_ + gravity;
    const double measured = norm(r.accel), expected = norm(reference);
    if (measured > 1e-6 && std::fabs(measured - expected) < gains_.accel_gate)
        tilt_error = cross(r.accel / measured, transposed_times(rot, reference / expected));
    // the latest magnetometer sample, applied at every tick
    const double yaw_error = has_heading_ ? wrap_angle(last_heading_ - to_euler(est.quat).yaw) : 0.0;
    const Vec3 heading_error = transposed_times(rot, {0.0, 0.0, yaw_error});
    const Vec3 correction = gains_.attitude_kp * tilt_error + gains_.heading_kp * heading_error;
    // The bias is learned only once converged; a large initial error would wind it up.
    if (norm(tilt_error) < bias_learn_max_error && std::fabs(yaw_error) < bias_learn_max_error) {
        const Vec3 error = tilt_error + (gains_.heading_kp / gains_.attitude_kp) * heading_error;
        gyro_bias_ = gyro_bias_ - (gains_.attitude_ki * dt) * error;
    }
    est.rates = r.gyro - gyro_bias_;
    est.quat = integrated(est.quat, est.rates + correction, dt);

    // --- position and velocity (one Kalman filter per axis)
    est.accel_world = rotation(est.quat) * r.accel - gravity;
    axes_[0].predict(est.accel_world.x, dt);
    axes_[1].predict(est.accel_world.y, dt);
    axes_[2].predict(est.accel_world.z, dt);
    if (r.has_baro) {
        if (home_baro_samples_ < kHomeBaroSamples)
            home_altitude_ += (r.baro_altitude - home_altitude_) / ++home_baro_samples_;
        axes_[2].correct(0, r.baro_altitude - home_altitude_, gains_.baro_noise);
    }
    if (r.has_gps_position) {
        if (home_gps_samples_ < kHomeGpsSamples)
            home_gps_ = home_gps_ + (r.gps_position - home_gps_) / ++home_gps_samples_;
        axes_[0].correct(0, r.gps_position.x - home_gps_.x, gains_.gps_position_noise);
        axes_[1].correct(0, r.gps_position.y - home_gps_.y, gains_.gps_position_noise);
    }
    if (r.has_gps_velocity) {
        axes_[0].correct(1, r.gps_velocity.x, gains_.gps_velocity_noise);
        axes_[1].correct(1, r.gps_velocity.y, gains_.gps_velocity_noise);
        axes_[2].correct(1, r.gps_velocity.z, gains_.gps_velocity_noise);
    }
    est.position = {axes_[0].position(), axes_[1].position(), axes_[2].position()};
    est.velocity = {axes_[0].velocity(), axes_[1].velocity(), axes_[2].velocity()};
    return est;
}

}  // namespace fw
