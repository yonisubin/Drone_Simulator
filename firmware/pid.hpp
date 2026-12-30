// PID controller.
// - Derivative on measurement (no kick on setpoint steps), low-pass filtered.
// - Integrator clamped to +/- i_limit (in output units) and frozen while the output is saturated in the
//   direction that would wind it up further.
#pragma once

#include <limits>

#include "params.hpp"

namespace fw {

class Pid {
public:
    PidGains gains;         // may be changed in flight

    Pid() = default;
    Pid(const PidGains& g, double d_filter_hz, double output_limit = std::numeric_limits<double>::infinity())
        : gains(g), d_filter_hz_(d_filter_hz), output_limit_(output_limit) {}

    void reset(double integral = 0.0);
    double update(double setpoint, double measurement, double dt, double feedforward = 0.0);
    double integral() const { return integral_; }

private:
    double d_filter_hz_ = 40.0;
    double output_limit_ = std::numeric_limits<double>::infinity();
    double integral_ = 0.0, previous_ = 0.0, d_filtered_ = 0.0;
    bool has_previous_ = false;
};

}  // namespace fw
