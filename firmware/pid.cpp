#include "pid.hpp"

namespace fw {

void Pid::reset(double integral) {
    integral_ = integral;
    has_previous_ = false;
    d_filtered_ = 0.0;
}

double Pid::update(double setpoint, double measurement, double dt, double feedforward) {
    const double error = setpoint - measurement;
    const double d_raw = has_previous_ ? -(measurement - previous_) / dt : 0.0;
    previous_ = measurement;
    has_previous_ = true;
    const double alpha = dt / (dt + 1.0 / (2.0 * kPi * d_filter_hz_));
    d_filtered_ += alpha * (d_raw - d_filtered_);

    const double unclamped = feedforward + gains.kp * error + integral_ + gains.kd * d_filtered_;
    const double output = clamp(unclamped, -output_limit_, output_limit_);
    const bool winding_up = output != unclamped && error * unclamped > 0;
    if (!winding_up) integral_ = clamp(integral_ + gains.ki * error * dt, -gains.i_limit, gains.i_limit);
    return output;
}

}  // namespace fw
