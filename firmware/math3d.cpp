#include "math3d.hpp"

namespace fw {

Mat3 rotation(Quat q) {
    const double w = q.w, x = q.x, y = q.y, z = q.z;
    return {{{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
             {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
             {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}}};
}

Quat integrated(Quat q, Vec3 r, double dt) {
    const double h = 0.5 * dt;
    return normalized({q.w + h * (-q.x * r.x - q.y * r.y - q.z * r.z), q.x + h * (q.w * r.x + q.y * r.z - q.z * r.y),
                       q.y + h * (q.w * r.y - q.x * r.z + q.z * r.x), q.z + h * (q.w * r.z + q.x * r.y - q.y * r.x)});
}

Quat from_euler(double roll, double pitch, double yaw) {
    const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
    const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
    const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
    return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy};
}

Euler to_euler(Quat q) {
    const double w = q.w, x = q.x, y = q.y, z = q.z;
    return {std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), std::asin(clamp(2 * (w * y - z * x), -1.0, 1.0)),
            std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))};
}

// Shepperd's method: divide by the largest component, so it never comes near 0.
Quat from_axes(Vec3 x, Vec3 y, Vec3 z) {
    const double trace = x.x + y.y + z.z;
    Quat q;
    if (trace > 0) {
        const double s = 2.0 * std::sqrt(trace + 1.0);
        q = {0.25 * s, (y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s};
    } else if (x.x > y.y && x.x > z.z) {
        const double s = 2.0 * std::sqrt(1.0 + x.x - y.y - z.z);
        q = {(y.z - z.y) / s, 0.25 * s, (y.x + x.y) / s, (z.x + x.z) / s};
    } else if (y.y > z.z) {
        const double s = 2.0 * std::sqrt(1.0 + y.y - x.x - z.z);
        q = {(z.x - x.z) / s, (y.x + x.y) / s, 0.25 * s, (z.y + y.z) / s};
    } else {
        const double s = 2.0 * std::sqrt(1.0 + z.z - x.x - y.y);
        q = {(x.y - y.x) / s, (z.x + x.z) / s, (z.y + y.z) / s, 0.25 * s};
    }
    q = normalized(q);
    return q.w >= 0 ? q : Quat{-q.w, -q.x, -q.y, -q.z};
}

double wrap_angle(double a) {
    double r = std::fmod(a + kPi, 2 * kPi);
    if (r < 0) r += 2 * kPi;
    return r - kPi;
}

}  // namespace fw
