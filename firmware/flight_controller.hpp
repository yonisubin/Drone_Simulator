// Cascaded flight controller, run at the control loop rate.
//
//   position --P--> velocity --PID--> acceleration --> thrust vector (tilt + total thrust)
//                                                         |
//                             attitude --P--> body rates --PID--> angular acceleration --> torque
//                                                                                            |
//                                                                          mixer --> 4 motor commands
//
// The pilot (keyboard, mission or avoidance) provides a Setpoint and picks a command type per channel.
// Rate-type commands move an internal *hold* target, so releasing the sticks holds the current altitude,
// position and heading.
//
// The controller sees only SensorReadings (through its estimator) and outputs motor commands.
#pragma once

#include <limits>

#include "estimator.hpp"
#include "mixer.hpp"
#include "params.hpp"
#include "pid.hpp"
#include "sensors.hpp"

namespace fw {

enum class Horizontal { Attitude, Velocity, Position, Rates };  // Rates: acro, the attitude is not held (flips)
enum class Vertical { ClimbRate, Altitude, Thrust };            // Thrust: open loop
enum class Heading { YawRate, Yaw };                            // ignored with Horizontal::Rates

constexpr double kNoLimit = std::numeric_limits<double>::infinity();

struct Setpoint {
    Horizontal horizontal = Horizontal::Attitude;
    double roll = 0.0, pitch = 0.0;     // rad
    Vec2 velocity_xy;                   // m/s, world
    Vec2 position_xy;                   // m from home
    Vec2 feedforward_xy;                // position mode: velocity of the moving target, m/s
    Vec2 accel_feedforward_xy;          // position mode: its acceleration, m/s^2
    double max_speed = kNoLimit;        // m/s, on top of the configured limit
    Vec3 body_rates;                    // rad/s
    Vertical vertical = Vertical::ClimbRate;
    double climb_rate = 0.0;            // m/s
    double altitude = 0.0;              // m above home
    double thrust = 1.0;                // x hover thrust
    Heading heading = Heading::YawRate;
    double yaw_rate = 0.0;              // rad/s
    double yaw = 0.0;                   // rad

    // Open-loop thrust can't hold a position or a velocity.
    bool valid() const {
        return vertical != Vertical::Thrust || horizontal == Horizontal::Attitude || horizontal == Horizontal::Rates;
    }
};

class FlightController {
public:
    Setpoint setpoint;
    Estimator estimator;
    MotorCommand motor_command;         // the last output
    Pid rate_pids[3], velocity_pids[3];
    double angle_p[3];

    explicit FlightController(const Params& params);

    void reset();
    void arm();
    void disarm();
    void engage();      // take over, e.g. from raw motor control: hold whatever the drone is doing now

    const Estimate& update_estimate(const SensorReadings& r, double dt) { return estimator.update(r, dt); }
    const MotorCommand& control(double dt);     // from the estimate; an invalid setpoint is flown as level flight
    const MotorCommand& tick(const SensorReadings& r, double dt);   // both: one loop iteration

    // The velocity that a position + altitude setpoint asks for at this moment, within the limits.
    Vec3 wanted_velocity() const;

    const Params& params() const { return params_; }
    const Mixer& mixer() const { return mixer_; }
    bool armed() const { return armed_; }
    bool landed() const { return landed_; }
    double collective() const { return collective_; }   // N
    Vec2 hold_xy() const { return hold_xy_; }
    double hold_z() const { return hold_z_; }
    double hold_yaw() const { return hold_yaw_; }

private:
    void reset_controllers();
    void capture_holds();
    bool wants_takeoff(const Setpoint& sp) const;
    double open_loop_collective(const Setpoint& sp, double az) const;
    double vertical(const Setpoint& sp, double dt);
    Vec2 horizontal_accel(const Setpoint& sp, double dt);
    Quat thrust_and_attitude(const Setpoint& sp, double az, double dt, double& collective);
    Vec3 attitude_to_rates(const Setpoint& sp, Quat wanted) const;
    Vec3 rates_to_torque(Vec3 wanted, double dt);
    void detect_landing(const Setpoint& sp, double dt);

    Params params_;
    Mixer mixer_;
    double max_tilt_;
    bool armed_ = false, landed_ = true;
    double collective_ = 0.0, land_timer_ = 0.0;
    Vec2 hold_xy_;
    double hold_z_ = 0.0, hold_yaw_ = 0.0;
};

}  // namespace fw
