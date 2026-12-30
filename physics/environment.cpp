#include "environment.hpp"

#include <algorithm>
#include <cmath>

namespace sim {
namespace {

constexpr double kSeaLevelTemperature = 288.15;     // K
constexpr double kSeaLevelPressure = 101325.0;      // Pa
constexpr double kLapseRate = 0.0065;               // K/m, troposphere
constexpr double kTropopause = 11000.0;             // m
constexpr double kGasConstant = 287.05287;          // J/(kg K), air
constexpr double kIsaGravity = 9.80665;             // m/s^2, only for the pressure
constexpr double kEarthRadius = 6371000.0;          // m
constexpr double kExponent = kIsaGravity / (kGasConstant * kLapseRate);

}  // namespace

double isa_density(double altitude, double temperature_offset) {
    const double h = std::min(altitude, kTropopause);
    const double standard = kSeaLevelTemperature - kLapseRate * h;
    double pressure = kSeaLevelPressure * std::pow(1.0 - kLapseRate * h / kSeaLevelTemperature, kExponent);
    if (altitude > kTropopause)     // constant temperature above
        pressure *= std::exp(-kIsaGravity * (altitude - kTropopause) / (kGasConstant * standard));
    return pressure / (kGasConstant * (standard + temperature_offset));
}

void Wind::reset() {
    normals_->restart();
    gust = {};
}

void Wind::update(double dt) {
    const double decay = std::exp(-dt / config.gust_timescale);
    const double sigma = config.gust_intensity, renewal = std::sqrt(1.0 - decay * decay);
    const Vec3 noise = normals_->next3();
    gust = {gust.x * decay + sigma * renewal * noise.x, gust.y * decay + sigma * renewal * noise.y,
            gust.z * decay + sigma * config.gust_vertical_ratio * renewal * noise.z};
}

double Wind::shear_factor(double height) const {
    if (config.shear_exponent == 0.0) return 1.0;
    // Not below half a metre, or there would be no wind at all at the ground.
    return std::pow(std::max(height, 0.5) / config.reference_height, config.shear_exponent);
}

double Environment::gravity(double height) const {
    if (!config_.gravity_varies) return config_.sea_level_gravity;
    const double r = kEarthRadius / (kEarthRadius + altitude(height));
    return config_.sea_level_gravity * r * r;
}

double Environment::ground_effect(double height) const {
    if (!config_.ground_effect) return 1.0;
    const double h = height + config_.rotor_height, part = config_.rotor_radius / (4.0 * h);
    if (h <= 0 || part >= 1.0) return config_.ground_effect_max;
    return std::min(config_.ground_effect_max, 1.0 / (1.0 - part * part));
}

Vec3 Environment::drag_force(Vec3 velocity, Vec3 wind_velocity, double density) const {
    const Vec3 airspeed = velocity - wind_velocity;
    return -0.5 * density * config_.drag_coefficient * config_.reference_area * fw::norm(airspeed) * airspeed;
}

Vec3 Environment::damping_torque(Vec3 omega, double density_ratio) const {
    return -config_.rotational_damping * density_ratio * omega;
}

}  // namespace sim
