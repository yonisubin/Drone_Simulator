// Python bindings of the C++ physics in /physics. Only conversions happen here, nothing that moves the drone.
//
// Results (position, wind, ...) come out as read-only copies, so an attempt to change the simulation through one
// fails loudly instead of doing nothing: assign to the attribute. What is meant to be tuned in flight
// (motors.health, wind.steady) is a view into the C++ object and can also be changed element by element.
#include <pybind11/stl.h>

#include <memory>
#include <utility>

#include "../numpy_vectors.hpp"
#include "sensor_suite.hpp"

using namespace pybind11::literals;
using namespace sim;

template <> inline PerMotor from_py(py::handle value) {
    const Array a = numbers(value, kMotors);
    return {a.data()[0], a.data()[1], a.data()[2], a.data()[3]};
}
inline Array to_py(const PerMotor& m) { return to_array({m[0], m[1], m[2], m[3]}); }

namespace {

Array read_only(Array a) {
    py::detail::array_proxy(a.ptr())->flags &= ~py::detail::npy_api::NPY_ARRAY_WRITEABLE_;
    return a;
}

// attribute of `cls` for the vector that `where` finds in it
template <class T, class C, class... Options, class Where>
void value_of(py::class_<C, Options...>& cls, const char* name, Where where) {
    cls.def_property(name, [where](C& c) { return read_only(to_py(where(c))); },
                     [where](C& c, py::handle value) { where(c) = from_py<T>(value); });
}
template <class T, int Count, class C, class... Options, class Where>
void view_of(py::class_<C, Options...>& cls, const char* name, Where where) {
    cls.def_property(name, [where](py::object self) {
                         return py::array_t<double>(Count, reinterpret_cast<double*>(&where(self.cast<C&>())), self);
                     },
                     [where](C& c, py::handle value) { where(c) = from_py<T>(value); });
}
static_assert(sizeof(Vec3) == 3 * sizeof(double) && sizeof(PerMotor) == kMotors * sizeof(double));

Vec3 or_zero(py::handle value) { return value.is_none() ? Vec3{} : from_py<Vec3>(value); }

// --- random numbers: numpy's generator, so a seed means the same as it always did

class NumpyNormals : public Normals {
public:
    explicit NumpyNormals(py::object seed) : seed_(std::move(seed)) {}

protected:
    void seed() override { draw_ = py::module_::import("numpy.random").attr("default_rng")(seed_).attr("standard_normal"); }
    void fill(double* out, int count) override {
        const Array block = draw_(count);
        std::copy(block.data(), block.data() + count, out);
    }

private:
    py::object seed_, draw_;
};

std::unique_ptr<Normals> normals(py::handle seed, py::handle default_seed) {
    return std::make_unique<NumpyNormals>(py::reinterpret_borrow<py::object>(seed.is_none() ? default_seed : seed));
}

// --- configuration: read from the dataclasses in config.py

Frame frame(py::handle o) { return {number(o, "mass"), from_py<Vec3>(o.attr("inertia"))}; }

Ground ground(py::handle o) {
    return {number(o, "crash_speed"), fw::radians(number(o, "crash_tilt_deg")), number(o, "friction"), number(o, "angular_damping")};
}

MotorConfig motors(py::handle o, double arm_length) {
    MotorConfig m{};
    const py::sequence layout = o.attr("layout");
    if (layout.size() != kMotors) throw py::value_error("expected " + std::to_string(kMotors) + " motors");
    for (int i = 0; i < kMotors; ++i) {
        const double angle = fw::radians(number(layout[i], "angle_deg"));
        m.position[i] = {arm_length * std::cos(angle), arm_length * std::sin(angle)};
        m.spin[i] = layout[i].attr("spin").cast<std::string>() == "ccw" ? 1.0 : -1.0;
    }
    m.omega_max = number(o, "omega_max");
    m.time_constant = number(o, "time_constant");
    m.k_thrust = number(o, "k_thrust");
    m.k_torque = number(o, "k_torque");
    return m;
}

BatteryConfig battery(py::handle o) {
    constexpr double kCoulombPerMah = 3.6;
    return {number(o, "cells"), number(o, "cell_full_v"), number(o, "cell_empty_v"), number(o, "capacity_mah") * kCoulombPerMah,
            number(o, "internal_resistance"), number(o, "efficiency")};
}

Drone drone(py::handle cfg, const State& state) {
    const py::object f = cfg.attr("frame"), b = cfg.attr("battery");
    DroneConfig d{frame(f), ground(cfg.attr("ground")), motors(cfg.attr("motor"), number(f, "arm_length")), std::nullopt,
                  number(cfg.attr("sim"), "gravity")};
    if (b.attr("enabled").cast<bool>()) d.battery = battery(b);
    return Drone(d, state);
}

Environment environment(py::handle cfg, py::handle aero, double gravity, py::handle seed) {
    const py::object w = cfg.attr("wind");
    Wind wind({from_py<Vec3>(w.attr("steady")), number(w, "gust_intensity"), number(w, "gust_vertical_ratio"),
               number(w, "gust_timescale"), number(w, "shear_exponent"), number(w, "reference_height")},
              normals(seed, w.attr("seed")));
    wind.reset();
    return Environment({number(cfg, "ground_altitude"), number(cfg, "temperature_offset"),
                        cfg.attr("gravity_varies_with_altitude").cast<bool>(), gravity, number(aero, "drag_coefficient"),
                        number(aero, "reference_area"), number(aero, "rotational_damping"), aero.attr("ground_effect").cast<bool>(),
                        number(aero, "ground_effect_max"), number(aero, "rotor_radius"), number(aero, "rotor_height")},
                       std::move(wind));
}

SensorConfig sensors(py::handle o) {
    return {number(o, "gyro_noise"), number(o, "gyro_bias"), number(o, "accel_noise"), number(o, "accel_bias"),
            number(o, "baro_noise"), number(o, "baro_rate_hz"), number(o, "mag_noise"), number(o, "mag_rate_hz"),
            number(o, "gps_position_noise"), number(o, "gps_velocity_noise"), number(o, "gps_rate_hz")};
}

State state_or_default(const State* s) { return s ? *s : State{}; }

}  // namespace

PYBIND11_MODULE(_core, m) {
    m.doc() = "The physics: airframe, motors, battery, environment and sensors (C++, see /physics)";
    constexpr auto inside = py::return_value_policy::reference_internal;

    py::class_<State> state(m, "RigidBodyState", "position (m, world), velocity (m/s, world), quat (body to world), omega (rad/s, body)");
    state.def(py::init([](py::handle position, py::handle velocity, py::handle quat, py::handle omega) {
                  return State{or_zero(position), or_zero(velocity), quat.is_none() ? Quat{} : from_py<Quat>(quat), or_zero(omega)};
              }), "position"_a = py::none(), "velocity"_a = py::none(), "quat"_a = py::none(), "omega"_a = py::none())
        .def("copy", [](const State& s) { return s; });
    value_of<Vec3>(state, "position", [](State& s) -> Vec3& { return s.position; });
    value_of<Vec3>(state, "velocity", [](State& s) -> Vec3& { return s.velocity; });
    value_of<Quat>(state, "quat", [](State& s) -> Quat& { return s.quat; });
    value_of<Vec3>(state, "omega", [](State& s) -> Vec3& { return s.omega; });

    py::class_<RigidBody>(m, "RigidBody", "The airframe: RK4 integration and the ground")
        .def(py::init([](py::handle f, py::handle g, double gravity, const State* s) {
                 return RigidBody(frame(f), ground(g), gravity, state_or_default(s));
             }), "frame"_a, "ground"_a, "gravity"_a, "state"_a = py::none())
        .def("reset", [](RigidBody& b, const State* s) { b.reset(state_or_default(s)); }, "state"_a = py::none())
        .def("step", [](RigidBody& b, double dt, py::handle force_body, py::handle torque_body, py::handle force_world) {
                 b.step(dt, or_zero(force_body), or_zero(torque_body), or_zero(force_world));
             }, "dt"_a, "force_body"_a = py::none(), "torque_body"_a = py::none(), "force_world"_a = py::none(),
             "One step with constant forces (N) and torque (N m). Gravity is added.")
        .def("derivative", [](const RigidBody& b, const State& s, py::handle force_body, py::handle torque_body, py::handle force_world) {
                 return b.derivative(s, or_zero(force_body), or_zero(torque_body), or_zero(force_world));
             }, "state"_a, "force_body"_a = py::none(), "torque_body"_a = py::none(), "force_world"_a = py::none(),
             "The rates of change of all components, in a RigidBodyState")
        .def_readwrite("state", &RigidBody::state, "The live state: it moves on with the simulation; assigning copies")
        .def_readwrite("gravity", &RigidBody::gravity)
        .def_readwrite("on_ground", &RigidBody::on_ground)
        .def_readwrite("crashed", &RigidBody::crashed)
        .def_readonly("last_impact_speed", &RigidBody::last_impact_speed);

    py::class_<MotorArray> motor_array(m, "MotorArray", "All motors with their propellers");
    motor_array.def(py::init([](py::handle cfg, double arm_length) { return MotorArray(motors(cfg, arm_length)); }), "cfg"_a, "arm_length"_a)
        .def("reset", [](MotorArray& a, py::handle omega) { a.reset(omega.is_none() ? PerMotor{} : from_py<PerMotor>(omega)); }, "omega"_a = py::none())
        .def("step", [](MotorArray& a, double dt, py::handle command) { a.step(dt, from_py<PerMotor>(command)); }, "dt"_a, "command"_a)
        .def("wrench", [](const MotorArray& a, double density_ratio, double thrust_factor) {
                 const Wrench w = a.wrench(density_ratio, thrust_factor);
                 return py::make_tuple(to_py(w.force), to_py(w.torque));
             }, "density_ratio"_a = 1.0, "thrust_factor"_a = 1.0, "Total (force, torque) on the airframe, body frame")
        .def("hover_command", &MotorArray::hover_command, "weight"_a, "density_ratio"_a = 1.0,
             "The command for all motors whose thrust balances `weight` (N)")
        .def_property_readonly("positions", [](const MotorArray& a) {
            py::array_t<double> out({kMotors, 2});
            for (int i = 0; i < kMotors; ++i) out.mutable_at(i, 0) = a.config.position[i].x, out.mutable_at(i, 1) = a.config.position[i].y;
            return out;
        })
        .def_property_readonly("rpm", [](const MotorArray& a) {
            PerMotor rpm = a.omega;
            for (double& w : rpm) w = w * 60.0 / (2.0 * fw::kPi);
            return read_only(to_py(rpm));
        })
        .def_property_readonly("omega_max", [](const MotorArray& a) { return a.config.omega_max; })
        .def_readwrite("speed_factor", &MotorArray::speed_factor)
        .def_readonly_static("count", &kMotors);
    value_of<PerMotor>(motor_array, "omega", [](MotorArray& a) -> PerMotor& { return a.omega; });
    value_of<PerMotor>(motor_array, "command", [](MotorArray& a) -> PerMotor& { return a.command; });
    view_of<PerMotor, kMotors>(motor_array, "health", [](MotorArray& a) -> PerMotor& { return a.health; });

    py::class_<Battery>(m, "Battery")
        .def(py::init([](py::handle cfg) { return Battery(battery(cfg)); }), "cfg"_a)
        .def("reset", &Battery::reset, "charge"_a = 1.0)
        .def("step", &Battery::step, "dt"_a, "mechanical_power"_a)
        .def("open_circuit_voltage", &Battery::open_circuit_voltage)
        .def_property_readonly("speed_factor", &Battery::speed_factor)
        .def_readonly("charge", &Battery::charge, "0..1")
        .def_readonly("current", &Battery::current, "A")
        .def_readonly("voltage", &Battery::voltage, "V");

    py::class_<Drone>(m, "DronePhysics", "Airframe, motors and battery")
        .def(py::init([](py::handle cfg, const State* s) { return drone(cfg, state_or_default(s)); }), "cfg"_a, "state"_a = py::none())
        .def("reset", [](Drone& d, const State* s) { d.reset(state_or_default(s)); }, "state"_a = py::none())
        .def("step", [](Drone& d, double dt, py::handle command) { d.step(dt, from_py<PerMotor>(command)); }, "dt"_a, "motor_command"_a,
             "One step in still air at sea level")
        .def_readonly("body", &Drone::body)
        .def_readonly("motors", &Drone::motors)
        .def_property_readonly("battery", [](Drone& d) { return d.battery ? &*d.battery : nullptr; }, inside)
        .def_property_readonly("state", [](Drone& d) -> State& { return d.body.state; }, inside)
        .def_readonly("weight", &Drone::weight, "N");

    py::class_<Wind> wind(m, "Wind");
    wind.def("update", &Wind::update, "dt"_a)
        .def("shear_factor", &Wind::shear_factor, "height"_a)
        .def("velocity", [](const Wind& w, double height) { return to_py(w.velocity(height)); }, "height"_a)
        .def_property("gust_intensity", [](const Wind& w) { return w.config.gust_intensity; },
                      [](Wind& w, double v) { w.config.gust_intensity = v; });
    view_of<Vec3, 3>(wind, "steady", [](Wind& w) -> Vec3& { return w.config.steady; });
    value_of<Vec3>(wind, "gust", [](Wind& w) -> Vec3& { return w.gust; });

    py::class_<Environment>(m, "Environment", "Atmosphere, gravity, wind and drag. Heights are above the ground.")
        .def(py::init(&environment), "cfg"_a, "aero"_a, "gravity"_a, "seed"_a = py::none())
        .def("altitude", &Environment::altitude, "height"_a, "m above sea level")
        .def("density", &Environment::density, "height"_a)
        .def("gravity", &Environment::gravity, "height"_a)
        .def("ground_effect", &Environment::ground_effect, "height"_a, "Factor on the thrust")
        .def("drag_force", [](const Environment& e, py::handle velocity, py::handle wind_velocity, double density) {
                 return to_py(e.drag_force(from_py<Vec3>(velocity), from_py<Vec3>(wind_velocity), density));
             }, "velocity"_a, "wind"_a, "density"_a)
        .def_readonly("wind", &Environment::wind);
    m.def("isa_density", &isa_density, "altitude"_a, "temperature_offset"_a = 0.0, "Standard atmosphere, kg/m^3");

    py::class_<World> world(m, "PhysicsWorld", "One drone in its environment");
    world.def(py::init([](py::handle cfg, const State* s, py::handle seed) {
                  const py::object sim = cfg.attr("sim");
                  return std::make_unique<World>(number(sim, "dt"), drone(cfg, state_or_default(s)),
                                                 environment(cfg.attr("environment"), cfg.attr("aero"), number(sim, "gravity"), seed));
              }), "cfg"_a, "state"_a = py::none(), "seed"_a = py::none())
        .def("reset", [](World& w, const State* s) { w.reset(state_or_default(s)); }, "state"_a = py::none())
        .def("step", [](World& w, py::handle command, int steps) { w.step(from_py<PerMotor>(command), steps); },
             "motor_command"_a, "steps"_a = 1, "Physics steps of `dt` with the motor commands held")
        .def("sample_environment", &World::sample_environment, "Air, gravity and wind at the drone's present height")
        .def("hover_command", &World::hover_command, "The command for all motors that balances the weight here")
        .def_readonly("dt", &World::dt)
        .def_readonly("drone", &World::drone)
        .def_readonly("env", &World::env)
        .def_readwrite("time", &World::time)
        .def_readonly("density", &World::density)
        .def_readonly("density_ratio", &World::density_ratio)
        .def_readonly("gravity", &World::gravity)
        .def_readonly("ground_effect", &World::ground_effect)
        .def_property_readonly("airspeed", &World::airspeed);
    value_of<Vec3>(world, "wind", [](World& w) -> Vec3& { return w.wind; });

    const py::object readings = py::module_::import("dronesim.hal").attr("SensorReadings");
    py::class_<SensorSuite> suite(m, "SensorSuite", "IMU, barometer, magnetometer and GPS");
    suite.def(py::init([](py::handle cfg, py::handle seed) {
                  return SensorSuite(sensors(cfg), normals(seed, cfg.attr("seed")));
              }), "cfg"_a, "seed"_a = py::none())
        .def("reset", &SensorSuite::reset)
        .def("sample", [readings](SensorSuite& s, const World& w) {
                 const fw::SensorReadings r = s.sample(w);
                 const auto maybe = [](bool has, auto value) { return has ? py::object(std::move(value)) : py::none(); };
                 return readings(r.t, to_py(r.gyro), to_py(r.accel), maybe(r.has_baro, py::float_(r.baro_altitude)),
                                 maybe(r.has_mag, py::float_(r.mag_heading)), maybe(r.has_gps_position, to_py(r.gps_position)),
                                 maybe(r.has_gps_velocity, to_py(r.gps_velocity)));
             }, "world"_a, "Read every sensor that has something new (hal.SensorReadings)");
    value_of<Vec3>(suite, "gyro_bias", [](SensorSuite& s) -> Vec3& { return s.gyro_bias; });
    value_of<Vec3>(suite, "accel_bias", [](SensorSuite& s) -> Vec3& { return s.accel_bias; });
}
