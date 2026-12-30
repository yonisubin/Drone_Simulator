#include "flight_controller.hpp"

namespace fw {

namespace {
constexpr double kTakeoffClimbRate = 0.2;       // m/s of commanded climb that counts as "take off"
constexpr double kTakeoffAltitudeMargin = 0.3;  // m above the current estimate, for altitude setpoints
constexpr double kHoldLeash = 2.0;              // m that hold targets may run ahead of the estimate
constexpr double kLandDetectTime = 0.5;         // s of "can't get any lower" before it counts as landed
constexpr double kMaxAcroRate = radians(1000.0);

MotorCommand all_motors(double u) {
    MotorCommand out;
    for (double& motor : out.u) motor = u;
    return out;
}
}  // namespace

FlightController::FlightController(const Params& p)
    : estimator(p.estimator, p.airframe.gravity),
      rate_pids{{p.rate_pid[0], p.d_filter_hz}, {p.rate_pid[1], p.d_filter_hz}, {p.rate_pid[2], p.d_filter_hz}},
      velocity_pids{{p.velocity_pid_xy, p.d_filter_hz, p.limits.max_accel},
                    {p.velocity_pid_xy, p.d_filter_hz, p.limits.max_accel},
                    {p.velocity_pid_z, p.d_filter_hz, p.airframe.gravity}},
      angle_p{p.angle_p[0], p.angle_p[1], p.angle_p[2]},
      params_(p),
      mixer_(p.airframe, p.idle_command),
      max_tilt_(radians(p.limits.max_tilt_deg)) {
    reset();
}

// --- state ------------------------------------------------------------------------------------------

void FlightController::reset() {
    estimator.reset();
    armed_ = false;
    landed_ = true;
    setpoint = Setpoint();
    motor_command = MotorCommand();
    collective_ = land_timer_ = 0.0;
    reset_controllers();
    capture_holds();
}

void FlightController::reset_controllers() {
    for (Pid& pid : rate_pids) pid.reset();
    for (Pid& pid : velocity_pids) pid.reset();
}

void FlightController::capture_holds() {
    const Estimate& est = estimator.estimate;
    hold_xy_ = est.position.xy();
    hold_z_ = est.position.z;
    hold_yaw_ = to_euler(est.quat).yaw;
}

void FlightController::arm() {
    armed_ = landed_ = true;
    reset_controllers();
    capture_holds();
}

void FlightController::disarm() {
    armed_ = false;
    motor_command = MotorCommand();
}

void FlightController::engage() {
    const Estimate& est = estimator.estimate;
    armed_ = true;
    landed_ = est.position.z < 0.2 && std::fabs(est.velocity.z) < 0.3;
    reset_controllers();
    capture_holds();
}

// --- main loop --------------------------------------------------------------------------------------

const MotorCommand& FlightController::tick(const SensorReadings& r, double dt) {
    update_estimate(r, dt);
    return control(dt);
}

const MotorCommand& FlightController::control(double dt) {
    if (!armed_) {
        reset_controllers();
        capture_holds();
        return motor_command = MotorCommand();
    }
    const Setpoint sp = setpoint.valid() ? setpoint : Setpoint();
    const Estimate& est = estimator.estimate;

    if (landed_) {
        capture_holds();
        if (!(estimator.home_ready() && wants_takeoff(sp))) {
            reset_controllers();
            collective_ = 0.0;
            return motor_command = all_motors(params_.idle_command);
        }
        landed_ = false;
        land_timer_ = 0.0;
    }

    double az = 0.0;
    if (sp.vertical == Vertical::Thrust) {
        hold_z_ = est.position.z;
        velocity_pids[2].reset();
    } else {
        az = vertical(sp, dt);
    }
    double collective = 0.0;
    Vec3 rates;
    if (sp.horizontal == Horizontal::Rates) {
        hold_xy_ = est.position.xy();
        hold_yaw_ = to_euler(est.quat).yaw;
        collective = open_loop_collective(sp, az);
        rates = {clamp(sp.body_rates.x, -kMaxAcroRate, kMaxAcroRate), clamp(sp.body_rates.y, -kMaxAcroRate, kMaxAcroRate),
                 clamp(sp.body_rates.z, -kMaxAcroRate, kMaxAcroRate)};
    } else {
        const Quat wanted = thrust_and_attitude(sp, az, dt, collective);
        if (sp.vertical == Vertical::Thrust) collective = open_loop_collective(sp, az);
        rates = attitude_to_rates(sp, wanted);
    }
    const Vec3 torque = rates_to_torque(rates, dt);

    collective_ = collective;
    motor_command = mixer_.commands(collective, torque);
    for (double& u : motor_command.u) u = std::max(u, params_.idle_command);
    detect_landing(sp, dt);
    return motor_command;
}

// --- loops ------------------------------------------------------------------------------------------

double FlightController::open_loop_collective(const Setpoint& sp, double az) const {
    const Airframe& af = params_.airframe;
    if (sp.vertical == Vertical::Thrust) return std::max(0.0, sp.thrust) * af.hover_thrust();
    return af.mass * (af.gravity + az);
}

bool FlightController::wants_takeoff(const Setpoint& sp) const {
    if (sp.vertical == Vertical::ClimbRate) return sp.climb_rate > kTakeoffClimbRate;
    return sp.altitude > estimator.estimate.position.z + kTakeoffAltitudeMargin;
}

double FlightController::vertical(const Setpoint& sp, double dt) {
    const Limits& lim = params_.limits;
    const double z = estimator.estimate.position.z;
    double feedforward = 0.0;
    if (sp.vertical == Vertical::ClimbRate) {
        feedforward = clamp(sp.climb_rate, -lim.max_descent_rate, lim.max_climb_rate);
        hold_z_ = clamp(hold_z_ + feedforward * dt, z - kHoldLeash, z + kHoldLeash);
    } else {
        hold_z_ = sp.altitude;
    }
    const double wanted = clamp(params_.position_p_z * (hold_z_ - z) + feedforward, -lim.max_descent_rate, lim.max_climb_rate);
    return velocity_pids[2].update(wanted, estimator.estimate.velocity.z, dt);
}

Vec2 FlightController::horizontal_accel(const Setpoint& sp, double dt) {
    const Limits& lim = params_.limits;
    const Estimate& est = estimator.estimate;
    const Vec2 xy = est.position.xy();
    Vec2 feedforward, accel_feedforward;
    if (sp.horizontal == Horizontal::Velocity) {
        hold_xy_ = hold_xy_ + dt * sp.velocity_xy;
        const Vec2 offset = hold_xy_ - xy;
        const double distance = norm(offset);
        if (distance > kHoldLeash) hold_xy_ = xy + (kHoldLeash / distance) * offset;
        feedforward = sp.velocity_xy;
    } else {
        hold_xy_ = sp.position_xy;
        feedforward = sp.feedforward_xy;
        accel_feedforward = sp.accel_feedforward_xy;
    }
    Vec2 wanted = params_.position_p_xy * (hold_xy_ - xy) + feedforward;
    const double max_speed = std::min(lim.max_speed, sp.max_speed), speed = norm(wanted);
    if (speed > max_speed) wanted = (max_speed / speed) * wanted;
    const Vec2 a{velocity_pids[0].update(wanted.x, est.velocity.x, dt, accel_feedforward.x),
                 velocity_pids[1].update(wanted.y, est.velocity.y, dt, accel_feedforward.y)};
    const double size = norm(a);
    return size > lim.max_accel ? (lim.max_accel / size) * a : a;
}

Quat FlightController::thrust_and_attitude(const Setpoint& sp, double az, double dt, double& collective) {
    const Airframe& af = params_.airframe;
    const Estimate& est = estimator.estimate;
    hold_yaw_ = sp.heading == Heading::YawRate ? wrap_angle(hold_yaw_ + sp.yaw_rate * dt) : sp.yaw;

    if (sp.horizontal == Horizontal::Attitude) {
        hold_xy_ = est.position.xy();
        velocity_pids[0].reset();
        velocity_pids[1].reset();
        const Euler now = to_euler(est.quat);
        collective = af.mass * (af.gravity + az) / std::max(std::cos(now.roll) * std::cos(now.pitch), 0.5);
        return from_euler(clamp(sp.roll, -max_tilt_, max_tilt_), clamp(sp.pitch, -max_tilt_, max_tilt_), hold_yaw_);
    }

    const Vec2 a = horizontal_accel(sp, dt);
    Vec3 force{af.mass * a.x, af.mass * a.y, std::max(af.mass * (af.gravity + az), 0.1 * af.hover_thrust())};
    const double horizontal = norm(force.xy()), max_horizontal = force.z * std::tan(max_tilt_);
    if (horizontal > max_horizontal) {
        force.x *= max_horizontal / horizontal;
        force.y *= max_horizontal / horizontal;
    }
    // Body z along the force, body x as close to the heading as that allows.
    const Vec3 z_body = force / norm(force);
    const Vec3 ahead{std::cos(hold_yaw_), std::sin(hold_yaw_), 0.0};
    Vec3 y_body = cross(z_body, ahead);
    y_body = y_body / norm(y_body);
    collective = std::max(0.0, dot(force, rotation(est.quat) * Vec3{0.0, 0.0, 1.0}));
    return from_axes(cross(y_body, z_body), y_body, z_body);
}

Vec3 FlightController::attitude_to_rates(const Setpoint& sp, Quat wanted) const {
    const Quat now = estimator.estimate.quat;
    const Quat error = conjugate(now) * wanted;
    const double sign = error.w < 0 ? -2.0 : 2.0;   // the shorter way round
    Vec3 rates{sign * angle_p[0] * error.x, sign * angle_p[1] * error.y, sign * angle_p[2] * error.z};
    if (sp.heading == Heading::YawRate)     // feed the commanded turn forward (world z, seen from the body)
        rates = rates + transposed_times(rotation(now), {0.0, 0.0, sp.yaw_rate});
    const double tilt = radians(params_.limits.max_rate_deg), yaw = radians(params_.limits.max_yaw_rate_deg);
    return {clamp(rates.x, -tilt, tilt), clamp(rates.y, -tilt, tilt), clamp(rates.z, -yaw, yaw)};
}

Vec3 FlightController::rates_to_torque(Vec3 wanted, double dt) {
    const Vec3 inertia = params_.airframe.inertia, w = estimator.estimate.rates;
    const Vec3 torque{inertia.x * rate_pids[0].update(wanted.x, w.x, dt), inertia.y * rate_pids[1].update(wanted.y, w.y, dt),
                      inertia.z * rate_pids[2].update(wanted.z, w.z, dt)};
    return torque + cross(w, {inertia.x * w.x, inertia.y * w.y, inertia.z * w.z});
}

void FlightController::detect_landing(const Setpoint& sp, double dt) {
    if (sp.vertical == Vertical::Thrust || sp.horizontal == Horizontal::Rates) {
        land_timer_ = 0.0;      // open-loop manoeuvres can look like "stuck low" for a moment
        return;
    }
    const Estimate& est = estimator.estimate;
    const bool wants_down = hold_z_ < est.position.z - 0.1 || (sp.vertical == Vertical::ClimbRate && sp.climb_rate < 0);
    const bool stuck = std::fabs(est.velocity.z) < 0.25 && collective_ < 0.6 * params_.airframe.hover_thrust();
    land_timer_ = wants_down && stuck ? land_timer_ + dt : 0.0;
    if (land_timer_ >= kLandDetectTime) {
        landed_ = true;
        land_timer_ = 0.0;
    }
}

Vec3 FlightController::wanted_velocity() const {
    const Limits& lim = params_.limits;
    const Vec3 position = estimator.estimate.position;
    Vec2 v = params_.position_p_xy * (setpoint.position_xy - position.xy()) + setpoint.feedforward_xy;
    const double top = std::min(lim.max_speed, setpoint.max_speed), speed = norm(v);
    if (speed > top) v = (top / speed) * v;
    return {v.x, v.y, clamp(params_.position_p_z * (setpoint.altitude - position.z), -lim.max_descent_rate, lim.max_climb_rate)};
}

}  // namespace fw
