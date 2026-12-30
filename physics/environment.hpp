// The world around the drone: atmosphere, gravity, wind and drag.
//
// - Atmosphere: International Standard Atmosphere (troposphere and lower stratosphere). Air gets thinner with
//   altitude, which weakens both rotor thrust and drag.
// - Gravity: constant, or inverse-square with altitude.
// - Wind: steady, with a power-law height profile, plus gusts as an Ornstein-Uhlenbeck process (exponentially
//   correlated noise with a fixed standard deviation).
// - Drag: quadratic in airspeed, plus damping of rotation.
#pragma once

#include <memory>
#include <utility>

#include "noise.hpp"
#include "rigid_body.hpp"

namespace sim {

constexpr double kSeaLevelDensity = 1.225;      // kg/m^3

double isa_density(double altitude, double temperature_offset = 0.0);

struct WindConfig {
    Vec3 steady;                    // m/s
    double gust_intensity;          // m/s standard deviation
    double gust_vertical_ratio;
    double gust_timescale;          // s
    double shear_exponent;
    double reference_height;        // m, where the steady wind is what the config says
};

class Wind {
public:
    Wind(const WindConfig& config, std::unique_ptr<Normals> normals) : config(config), normals_(std::move(normals)) {}

    void reset();                   // the same gusts from the start; keeps settings that were changed live
    void update(double dt);         // exact discretisation of the gust process
    double shear_factor(double height) const;
    Vec3 velocity(double height) const { return shear_factor(height) * config.steady + gust; }

    WindConfig config;
    Vec3 gust;                      // m/s

private:
    std::unique_ptr<Normals> normals_;
};

struct AirConfig {
    double ground_altitude;         // m above sea level
    double temperature_offset;      // K
    bool gravity_varies;
    double sea_level_gravity;       // m/s^2
    double drag_coefficient, reference_area, rotational_damping;
    bool ground_effect;
    double ground_effect_max, rotor_radius, rotor_height;
};

// Heights are above the ground.
class Environment {
public:
    Environment(const AirConfig& config, Wind wind) : wind(std::move(wind)), config_(config) {}

    double altitude(double height) const { return config_.ground_altitude + height; }
    double density(double height) const { return isa_density(altitude(height), config_.temperature_offset); }
    double gravity(double height) const;
    double ground_effect(double height) const;      // factor on the thrust (Cheeseman-Bennett, capped)
    Vec3 drag_force(Vec3 velocity, Vec3 wind_velocity, double density) const;   // world frame
    Vec3 damping_torque(Vec3 omega, double density_ratio) const;                // body frame

    Wind wind;

private:
    AirConfig config_;
};

}  // namespace sim
