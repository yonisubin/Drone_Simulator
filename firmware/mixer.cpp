#include "mixer.hpp"

namespace fw {

namespace {

// Gauss-Jordan with row pivoting. False if the matrix is singular.
bool invert(double a[kMotors][kMotors], double inverse[kMotors][kMotors]) {
    for (int i = 0; i < kMotors; ++i)
        for (int j = 0; j < kMotors; ++j) inverse[i][j] = i == j ? 1.0 : 0.0;
    double scale[kMotors];      // rows have different units, so pivots are judged relative to their row
    for (int i = 0; i < kMotors; ++i) {
        scale[i] = 0.0;
        for (int j = 0; j < kMotors; ++j) scale[i] = std::max(scale[i], std::fabs(a[i][j]));
        if (scale[i] == 0.0) return false;
    }
    for (int col = 0; col < kMotors; ++col) {
        int pivot = col;
        for (int i = col + 1; i < kMotors; ++i)
            if (std::fabs(a[i][col]) / scale[i] > std::fabs(a[pivot][col]) / scale[pivot]) pivot = i;
        if (std::fabs(a[pivot][col]) < 1e-9 * scale[pivot]) return false;
        std::swap(scale[col], scale[pivot]);
        for (int j = 0; j < kMotors; ++j) {
            std::swap(a[col][j], a[pivot][j]);
            std::swap(inverse[col][j], inverse[pivot][j]);
        }
        const double p = a[col][col];
        for (int j = 0; j < kMotors; ++j) {
            a[col][j] /= p;
            inverse[col][j] /= p;
        }
        for (int i = 0; i < kMotors; ++i) {
            if (i == col) continue;
            const double factor = a[i][col];
            for (int j = 0; j < kMotors; ++j) {
                a[i][j] -= factor * a[col][j];
                inverse[i][j] -= factor * inverse[col][j];
            }
        }
    }
    return true;
}

double spread(const double (&v)[kMotors]) {
    double low = v[0], high = v[0];
    for (double x : v) {
        low = std::min(low, x);
        high = std::max(high, x);
    }
    return high - low;
}

double spread_with_yaw(const double (&rp)[kMotors], const double (&yaw)[kMotors], double scale) {
    double sum[kMotors];
    for (int i = 0; i < kMotors; ++i) sum[i] = rp[i] + scale * yaw[i];
    return spread(sum);
}

}  // namespace

Mixer::Mixer(const Airframe& af, double idle_command)
    : t_min_(af.max_thrust_per_motor * idle_command * idle_command), t_max_(af.max_thrust_per_motor) {
    double allocation[4][kMotors];
    for (int i = 0; i < kMotors; ++i) {
        allocation[0][i] = 1.0;
        allocation[1][i] = af.motor_xy[i].y;
        allocation[2][i] = -af.motor_xy[i].x;
        allocation[3][i] = -af.motor_spin[i] * af.torque_per_thrust;
    }
    valid_ = invert(allocation, inverse_);
}

MotorCommand Mixer::commands(double collective, Vec3 torque) {
    double rp[kMotors], yaw[kMotors];
    for (int i = 0; i < kMotors; ++i) {
        rp[i] = inverse_[i][1] * torque.x + inverse_[i][2] * torque.y;
        yaw[i] = inverse_[i][3] * torque.z;
    }
    const double span = t_max_ - t_min_;
    saturated_ = false;

    double rp_scale = 1.0, yaw_scale = 1.0;
    if (spread(rp) > span) {        // 1) roll/pitch alone is too much: scale it down, drop yaw
        rp_scale = span / spread(rp);
        yaw_scale = 0.0;
        saturated_ = true;
    } else if (spread_with_yaw(rp, yaw, 1.0) > span) {  // 2) as much yaw as still fits (bisection)
        double low = 0.0, high = 1.0;
        for (int k = 0; k < 20; ++k) {
            const double middle = 0.5 * (low + high);
            (spread_with_yaw(rp, yaw, middle) <= span ? low : high) = middle;
        }
        yaw_scale = low;
        saturated_ = true;
    }

    double thrust[kMotors];
    double lowest = 0.0, highest = 0.0;
    for (int i = 0; i < kMotors; ++i) {
        thrust[i] = inverse_[i][0] * collective + rp_scale * rp[i] + yaw_scale * yaw[i];
        lowest = i == 0 ? thrust[i] : std::min(lowest, thrust[i]);
        highest = i == 0 ? thrust[i] : std::max(highest, thrust[i]);
    }
    // 3) shift the total thrust so that every motor stays within its range
    const double offset_low = t_min_ - lowest, offset_high = t_max_ - highest;
    const double offset = offset_low <= offset_high ? std::min(std::max(0.0, offset_low), offset_high) : offset_low;
    if (offset != 0.0) saturated_ = true;

    MotorCommand out;
    for (int i = 0; i < kMotors; ++i) out.u[i] = std::sqrt(clamp(thrust[i] + offset, t_min_, t_max_) / t_max_);
    return out;
}

}  // namespace fw
