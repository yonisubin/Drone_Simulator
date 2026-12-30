// State estimation from sensor readings only.
//
// Attitude: Mahony complementary filter. The gyro is integrated; the accelerometer slowly corrects
// roll/pitch by comparing the measured specific force with the expected one, (acceleration according to
// GPS + g). Without that GPS term, a quad accelerating sideways would believe it is level. The
// magnetometer corrects yaw. An integral term learns the gyro bias.
//
// Position and velocity: one small Kalman filter per world axis with state [p, v, accel bias], driven by
// the accelerometer turned into the world frame and corrected by the barometer (z) and GPS (x, y position
// and velocity). Positions are relative to "home", the average of the first baro and GPS samples.
#pragma once

#include "params.hpp"
#include "sensors.hpp"

namespace fw {

class AxisKalman {
public:
    AxisKalman() { reset(); }
    AxisKalman(double accel_noise, double bias_noise) : accel_noise_(accel_noise), bias_noise_(bias_noise) { reset(); }

    void reset();
    void predict(double accel, double dt);
    void correct(int index, double measurement, double noise);  // index: 0 = position, 1 = velocity
    double position() const { return x_[0]; }
    double velocity() const { return x_[1]; }

private:
    double accel_noise_ = 0.0, bias_noise_ = 0.0;
    double x_[3];
    double p_[3][3];
};

struct Estimate {
    Quat quat;
    Vec3 rates;         // rad/s, body frame, without the gyro bias
    Vec3 position;      // m, ENU relative to home
    Vec3 velocity;      // m/s
    Vec3 accel_world;   // m/s^2, without gravity
};

class Estimator {
public:
    Estimate estimate;
    bool use_gps_accel = true;              // false: assume that the drone never accelerates (to show the error)
    double bias_learn_max_error = 0.05;     // rad; the gyro bias is learned only below this attitude error

    Estimator() = default;
    Estimator(const EstimatorGains& gains, double gravity);

    void reset();
    const Estimate& update(const SensorReadings& r, double dt);
    bool home_ready() const;                // home is calibrated (a check before take-off)
    Vec3 gyro_bias() const { return gyro_bias_; }

private:
    void align(const SensorReadings& r);
    void update_gps_accel(double t, Vec3 velocity);

    EstimatorGains gains_;
    double gravity_ = 0.0;
    AxisKalman axes_[3];
    Vec3 gyro_bias_, gps_accel_, previous_gps_velocity_, home_gps_;
    double previous_gps_time_ = 0.0, last_heading_ = 0.0, home_altitude_ = 0.0;
    int home_baro_samples_ = 0, home_gps_samples_ = 0;
    bool initialized_ = false, has_heading_ = false, has_gps_velocity_ = false;
};

}  // namespace fw
