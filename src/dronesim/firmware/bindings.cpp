// Python bindings of the C++ firmware in /firmware. Only conversions happen here, nothing that flies the drone.
#include <pybind11/native_enum.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

#include "avoidance.hpp"
#include "flight_controller.hpp"

namespace py = pybind11;
using namespace pybind11::literals;
using namespace fw;

namespace {

using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;

// --- vectors <-> numpy (always copies, so what Python holds never changes behind its back)

Array to_array(std::initializer_list<double> values) {
    Array out(static_cast<py::ssize_t>(values.size()));
    std::copy(values.begin(), values.end(), out.mutable_data());
    return out;
}
Array to_py(Vec2 v) { return to_array({v.x, v.y}); }
Array to_py(Vec3 v) { return to_array({v.x, v.y, v.z}); }
Array to_py(Quat q) { return to_array({q.w, q.x, q.y, q.z}); }
Array to_py(const MotorCommand& c) { return to_array({c.u[0], c.u[1], c.u[2], c.u[3]}); }

Array numbers(py::handle value, py::ssize_t count) {
    Array a = Array::ensure(value);
    if (!a) throw py::error_already_set();
    if (a.ndim() != 1 || a.shape(0) != count) throw py::value_error("expected " + std::to_string(count) + " numbers");
    return a;
}
template <class T> T from_py(py::handle value);
template <> Vec2 from_py(py::handle value) {
    const Array a = numbers(value, 2);
    return {a.data()[0], a.data()[1]};
}
template <> Vec3 from_py(py::handle value) {
    const Array a = numbers(value, 3);
    return {a.data()[0], a.data()[1], a.data()[2]};
}
template <> Quat from_py(py::handle value) {
    const Array a = numbers(value, 4);
    return {a.data()[0], a.data()[1], a.data()[2], a.data()[3]};
}
template <> MotorCommand from_py(py::handle value) {
    const Array a = numbers(value, kMotors);
    MotorCommand c;
    std::copy(a.data(), a.data() + kMotors, c.u);
    return c;
}
template <> double from_py(py::handle value) { return value.cast<double>(); }

// --- enums as the strings that the rest of the simulator uses

template <class E> using Names = std::initializer_list<std::pair<E, const char*>>;
const Names<Horizontal> kHorizontals = {{Horizontal::Attitude, "attitude"}, {Horizontal::Velocity, "velocity"},
                                        {Horizontal::Position, "position"}, {Horizontal::Rates, "rates"}};
const Names<Vertical> kVerticals = {{Vertical::ClimbRate, "climb_rate"}, {Vertical::Altitude, "altitude"}, {Vertical::Thrust, "thrust"}};
const Names<Heading> kHeadings = {{Heading::YawRate, "yaw_rate"}, {Heading::Yaw, "yaw"}};

template <class E> std::string name_of(const Names<E>& names, E value) {
    for (const auto& [e, name] : names)
        if (e == value) return name;
    return "?";
}
template <class E> E named(const Names<E>& names, const std::string& name) {
    for (const auto& [e, known] : names)
        if (name == known) return e;
    throw py::value_error("unknown setpoint type '" + name + "'");
}

// --- configuration: read from the dataclasses in config.py and params.py

double number(py::handle o, const char* name) { return o.attr(name).cast<double>(); }

PidGains gains(py::handle o) { return {number(o, "kp"), number(o, "ki"), number(o, "kd"), number(o, "i_limit")}; }

EstimatorGains estimator_gains(py::handle o) {
    return {number(o, "attitude_kp"), number(o, "attitude_ki"), number(o, "heading_kp"), number(o, "accel_gate"),
            number(o, "accel_process_noise"), number(o, "accel_bias_process_noise"), number(o, "baro_noise"),
            number(o, "gps_position_noise"), number(o, "gps_velocity_noise")};
}

Airframe airframe(py::handle o) {
    Airframe af;
    af.mass = number(o, "mass");
    af.gravity = number(o, "gravity");
    af.inertia = from_py<Vec3>(o.attr("inertia"));
    const Array xy = Array::ensure(o.attr("motor_xy")), spin = numbers(o.attr("motor_spin"), kMotors);
    if (!xy || xy.ndim() != 2 || xy.shape(0) != kMotors || xy.shape(1) != 2) throw py::value_error("motor_xy must be 4 x 2");
    for (int i = 0; i < kMotors; ++i) {
        af.motor_xy[i] = {xy.at(i, 0), xy.at(i, 1)};
        af.motor_spin[i] = spin.at(i);
    }
    af.max_thrust_per_motor = number(o, "max_thrust_per_motor");
    af.torque_per_thrust = number(o, "torque_per_thrust");
    return af;
}

Mixer mixer(py::handle af, double idle_command) {
    const Mixer m(airframe(af), idle_command);
    if (!m.valid()) throw py::value_error("this motor layout can't control roll, pitch and yaw independently");
    return m;
}

Params params(py::handle o) {
    const py::object cfg = o.attr("fw"), lim = cfg.attr("limits"), rate = cfg.attr("rate_pid"), vel = cfg.attr("velocity_pid");
    Params p;
    p.airframe = airframe(o.attr("airframe"));
    p.idle_command = number(cfg, "idle_command");
    mixer(o.attr("airframe"), p.idle_command);      // refuses impossible layouts
    p.limits = {number(lim, "max_tilt_deg"), number(lim, "max_rate_deg"), number(lim, "max_yaw_rate_deg"), number(lim, "max_speed"),
                number(lim, "max_climb_rate"), number(lim, "max_descent_rate"), number(lim, "max_accel")};
    p.rate_pid[0] = gains(rate.attr("roll"));
    p.rate_pid[1] = gains(rate.attr("pitch"));
    p.rate_pid[2] = gains(rate.attr("yaw"));
    const Vec3 angle_p = from_py<Vec3>(cfg.attr("angle_p"));
    p.angle_p[0] = angle_p.x, p.angle_p[1] = angle_p.y, p.angle_p[2] = angle_p.z;
    p.velocity_pid_xy = gains(vel.attr("xy"));
    p.velocity_pid_z = gains(vel.attr("z"));
    p.position_p_xy = number(cfg.attr("position_p"), "xy");
    p.position_p_z = number(cfg.attr("position_p"), "z");
    p.d_filter_hz = number(cfg, "d_filter_hz");
    p.estimator = estimator_gains(cfg.attr("estimator"));
    return p;
}

// --- the hardware boundary (hal.SensorReadings)

SensorReadings readings(py::handle o) {
    SensorReadings r;
    r.t = number(o, "t");
    r.gyro = from_py<Vec3>(o.attr("gyro"));
    r.accel = from_py<Vec3>(o.attr("accel"));
    auto slow = [&](const char* name, bool& has, auto& value) {
        const py::object sample = o.attr(name);
        has = !sample.is_none();
        if (has) value = from_py<std::decay_t<decltype(value)>>(sample);
    };
    slow("baro_altitude", r.has_baro, r.baro_altitude);
    slow("mag_heading", r.has_mag, r.mag_heading);
    slow("gps_position", r.has_gps_position, r.gps_position);
    slow("gps_velocity", r.has_gps_velocity, r.gps_velocity);
    return r;
}

const FlightController& checked(const FlightController& fc) {
    if (!fc.setpoint.valid()) throw py::value_error("vertical 'thrust' only combines with 'attitude' or 'rates'");
    return fc;
}

// --- the radio (dronesim.fleet.avoidance.Beacons: one array per field, one row per drone)

struct Radio {
    Array position, velocity, aim, goal;
    py::array_t<bool, py::array::c_style | py::array::forcecast> stops, heard;
    py::array_t<int, py::array::c_style | py::array::forcecast> rank;
    double t;
    int count;

    explicit Radio(py::handle o)
        : position(o.attr("position")), velocity(o.attr("velocity")), aim(o.attr("aim")), goal(o.attr("goal")),
          stops(o.attr("stops")), heard(o.attr("heard")), rank(o.attr("rank")), t(number(o, "t")),
          count(static_cast<int>(position.shape(0))) {
        for (const Array* a : {&position, &velocity, &aim, &goal})
            if (a->ndim() != 2 || a->shape(0) != count || a->shape(1) != 3) throw py::value_error("beacons: expected n x 3 arrays");
        if (stops.size() != count || rank.size() != count || heard.ndim() != 2 || heard.shape(0) != count || heard.shape(1) != count)
            throw py::value_error("beacons: sizes differ");
    }
    static Vec3 row(const Array& a, int i) { return {a.at(i, 0), a.at(i, 1), a.at(i, 2)}; }
    Beacon beacon(int i) const {
        return {row(position, i), row(velocity, i), row(aim, i), row(goal, i), static_cast<Rank>(rank.data()[i]), stops.data()[i]};
    }
    void all_heard_by(int i, SafeVelocity& decision) const {
        for (int j = 0; j < count; ++j)
            if (heard.at(i, j)) decision.hear(j, beacon(j));
    }
    void check(int i) const {
        if (i < 0 || i >= count) throw py::index_error("no such drone");
    }
};

template <class C, class T> void vector_property(py::class_<C>& cls, const char* name, T C::*member) {
    cls.def_property(name, [member](const C& c) { return to_py(c.*member); },
                     [member](C& c, py::handle value) { c.*member = from_py<T>(value); });
}

py::list pids(py::object self, Pid* first) {
    py::list out;
    for (int i = 0; i < 3; ++i) out.append(py::cast(first + i, py::return_value_policy::reference_internal, self));
    return out;
}

}  // namespace

PYBIND11_MODULE(_core, m) {
    m.doc() = "The flight-controller firmware (C++, see /firmware)";

    py::class_<PidGains>(m, "PidGains")
        .def_readwrite("kp", &PidGains::kp).def_readwrite("ki", &PidGains::ki)
        .def_readwrite("kd", &PidGains::kd).def_readwrite("i_limit", &PidGains::i_limit);

    py::class_<Pid>(m, "Pid")
        .def(py::init([](py::handle g, double hz, double limit) { return Pid(gains(g), hz, limit); }),
             "gains"_a, "d_filter_hz"_a = 40.0, "output_limit"_a = kNoLimit)
        .def_readonly("gains", &Pid::gains, "Can be changed in flight: pid.gains.kp = 3")
        .def_property_readonly("integral", &Pid::integral)
        .def("reset", &Pid::reset, "integral"_a = 0.0)
        .def("update", &Pid::update, "setpoint"_a, "measurement"_a, "dt"_a, "feedforward"_a = 0.0);

    py::class_<Mixer>(m, "Mixer")
        .def(py::init(&mixer), "airframe"_a, "idle_command"_a = 0.0)
        .def_property_readonly("saturated", &Mixer::saturated)
        .def("commands", [](Mixer& mix, double collective, py::handle torque) { return to_py(mix.commands(collective, from_py<Vec3>(torque))); },
             "collective"_a, "torque"_a, "Motor commands in [0, 1] for a total thrust (N) and body torque (N m).");

    py::class_<Estimate> estimate(m, "Estimate");
    vector_property(estimate, "quat", &Estimate::quat);
    vector_property(estimate, "rates", &Estimate::rates);
    vector_property(estimate, "position", &Estimate::position);
    vector_property(estimate, "velocity", &Estimate::velocity);
    vector_property(estimate, "accel_world", &Estimate::accel_world);
    estimate.def_property_readonly("euler", [](const Estimate& e) {
        const Euler a = to_euler(e.quat);
        return py::make_tuple(a.roll, a.pitch, a.yaw);
    });

    py::class_<Estimator>(m, "Estimator")
        .def(py::init([](py::handle cfg, double gravity) { return Estimator(estimator_gains(cfg), gravity); }), "cfg"_a, "gravity"_a)
        .def_readonly("estimate", &Estimator::estimate)
        .def_readwrite("use_gps_accel", &Estimator::use_gps_accel)
        .def_readwrite("bias_learn_max_error", &Estimator::bias_learn_max_error)
        .def_property_readonly("home_ready", &Estimator::home_ready)
        .def_property_readonly("gyro_bias", [](const Estimator& e) { return to_py(e.gyro_bias()); })
        .def("reset", &Estimator::reset)
        .def("update", [](Estimator& e, py::handle r, double dt) -> const Estimate& { return e.update(readings(r), dt); },
             py::return_value_policy::reference_internal, "readings"_a, "dt"_a);

    py::class_<Setpoint> setpoint(m, "Setpoint", "What the pilot wants, one command type per channel (see firmware/flight_controller.hpp)");
    setpoint.def(py::init([](const py::kwargs& kwargs) {
        auto sp = std::make_unique<Setpoint>();
        py::object self = py::cast(sp.get(), py::return_value_policy::reference);
        for (const auto& [name, value] : kwargs) {
            if (!py::hasattr(self, name)) throw py::type_error("Setpoint has no '" + name.cast<std::string>() + "'");
            py::setattr(self, name, value);
        }
        return sp;
    }));
    setpoint
        .def_property("horizontal", [](const Setpoint& s) { return name_of(kHorizontals, s.horizontal); },
                      [](Setpoint& s, const std::string& v) { s.horizontal = named(kHorizontals, v); })
        .def_property("vertical", [](const Setpoint& s) { return name_of(kVerticals, s.vertical); },
                      [](Setpoint& s, const std::string& v) { s.vertical = named(kVerticals, v); })
        .def_property("heading", [](const Setpoint& s) { return name_of(kHeadings, s.heading); },
                      [](Setpoint& s, const std::string& v) { s.heading = named(kHeadings, v); })
        .def_property("max_speed", [](const Setpoint& s) { return s.max_speed == kNoLimit ? py::object(py::none()) : py::float_(s.max_speed); },
                      [](Setpoint& s, py::object v) { s.max_speed = v.is_none() ? kNoLimit : v.cast<double>(); })
        .def_readwrite("roll", &Setpoint::roll).def_readwrite("pitch", &Setpoint::pitch)
        .def_readwrite("climb_rate", &Setpoint::climb_rate).def_readwrite("altitude", &Setpoint::altitude)
        .def_readwrite("thrust", &Setpoint::thrust)
        .def_readwrite("yaw_rate", &Setpoint::yaw_rate).def_readwrite("yaw", &Setpoint::yaw);
    vector_property(setpoint, "velocity_xy", &Setpoint::velocity_xy);
    vector_property(setpoint, "position_xy", &Setpoint::position_xy);
    vector_property(setpoint, "feedforward_xy", &Setpoint::feedforward_xy);
    vector_property(setpoint, "accel_feedforward_xy", &Setpoint::accel_feedforward_xy);
    vector_property(setpoint, "body_rates", &Setpoint::body_rates);

    py::class_<FlightController> fc(m, "FlightController");
    fc.def(py::init([](py::handle p) { return FlightController(params(p)); }), "params"_a)
        .def_readwrite("setpoint", &FlightController::setpoint, "Assigning copies; fc.setpoint.altitude = 3 changes it in place")
        .def_readonly("estimator", &FlightController::estimator)
        .def_property_readonly("estimate", [](const FlightController& c) -> const Estimate& { return c.estimator.estimate; },
                               py::return_value_policy::reference_internal)
        .def_property_readonly("rate_pids", [](py::object self) { return pids(self, self.cast<FlightController&>().rate_pids); })
        .def_property_readonly("vel_pids", [](py::object self) { return pids(self, self.cast<FlightController&>().velocity_pids); })
        .def_property("angle_p", [](const FlightController& c) { return to_array({c.angle_p[0], c.angle_p[1], c.angle_p[2]}); },
                      [](FlightController& c, py::handle v) {
                          const Array a = numbers(v, 3);
                          std::copy(a.data(), a.data() + 3, c.angle_p);
                      })
        .def_property_readonly("armed", &FlightController::armed)
        .def_property_readonly("landed", &FlightController::landed)
        .def_property_readonly("collective", &FlightController::collective)
        .def_property_readonly("hold_xy", [](const FlightController& c) { return to_py(c.hold_xy()); })
        .def_property_readonly("hold_z", &FlightController::hold_z)
        .def_property_readonly("hold_yaw", &FlightController::hold_yaw)
        .def("reset", &FlightController::reset)
        .def("arm", &FlightController::arm)
        .def("disarm", &FlightController::disarm)
        .def("engage", &FlightController::engage, "Take over from raw motor control: hold whatever the drone is doing now.")
        .def("update_estimate", [](FlightController& c, py::handle r, double dt) -> const Estimate& { return c.update_estimate(readings(r), dt); },
             py::return_value_policy::reference_internal, "readings"_a, "dt"_a)
        .def("control", [](FlightController& c, double dt) { checked(c); return to_py(c.control(dt)); }, "dt"_a)
        .def("tick", [](FlightController& c, double, double dt, py::handle r) { checked(c); return to_py(c.tick(readings(r), dt)); },
             "t"_a, "dt"_a, "sensors"_a, "CommandSource interface: one firmware loop iteration.");
    vector_property(fc, "motor_command", &FlightController::motor_command);

    // --- avoidance

    py::native_enum<Rank>(m, "Rank", "enum.IntEnum", "Right of way. The higher rank keeps its course.")
        .value("MOVING", Rank::Moving).value("WORKING", Rank::Working).value("URGENT", Rank::Urgent).value("FIXED", Rank::Fixed)
        .finalize();
    m.attr("MARGIN") = kMargin;
    m.attr("HORIZON") = kHorizon;
    m.attr("MAX_PLANES") = kMaxPlanes;

    m.def("share_of_detour", [](py::handle beacons, int i, int j, double distance) {
        const Radio radio(beacons);
        radio.check(i), radio.check(j);
        return share_of_detour(radio.beacon(i), i, radio.beacon(j), j, distance);
    }, "beacons"_a, "i"_a, "j"_a, "distance"_a, "How much of the change drone i makes for drone j, 0..1.");

    m.def("nearest_allowed", [](py::handle wanted, const Array& normals, const Array& bounds, const Array& softness) {
        const py::ssize_t n = bounds.size();
        if (n > kMaxPlanes || normals.ndim() != 2 || normals.shape(0) != n || normals.shape(1) != 3 || softness.size() != n)
            throw py::value_error("expected n normals, bounds and softnesses, n <= " + std::to_string(kMaxPlanes));
        Plane planes[kMaxPlanes];
        for (py::ssize_t i = 0; i < n; ++i) planes[i] = {Radio::row(normals, static_cast<int>(i)), bounds.data()[i], softness.data()[i]};
        return to_py(nearest_allowed(from_py<Vec3>(wanted), planes, static_cast<int>(n)));
    }, "wanted"_a, "normals"_a, "bounds"_a, "softness"_a, "The v closest to `wanted` with normals @ v >= bounds.");

    m.def("safe_velocity", [](py::handle beacons, int i, double now, py::handle position, py::handle velocity, py::handle wanted, double min_distance) {
        const Radio radio(beacons);
        radio.check(i);
        SafeVelocity decision(i, radio.beacon(i), now - radio.t, from_py<Vec3>(position), from_py<Vec3>(velocity), from_py<Vec3>(wanted), min_distance);
        radio.all_heard_by(i, decision);
        const Vec3 v = decision.solve();
        std::vector<int> peers;
        for (int k = 0; k < decision.in_the_way_count(); ++k) peers.push_back(decision.in_the_way(k));
        return py::make_tuple(to_py(v), peers);
    }, "beacons"_a, "i"_a, "now"_a, "position"_a, "velocity"_a, "wanted"_a, "min_distance"_a,
       "The allowed velocity closest to `wanted`, and the drones that made it differ from `wanted`.");

    py::class_<Avoider>(m, "Avoider", "Keeps one drone clear of the others (see firmware/avoidance.hpp)")
        .def(py::init([](int id, py::handle home, double min_distance) { return Avoider(id, from_py<Vec3>(home), min_distance); }),
             "id"_a, "home"_a, "min_distance"_a)
        .def("reset", &Avoider::reset)
        .def("broadcast", [](Avoider& a, const FlightController& c, bool may_dodge) {
            const Beacon b = a.broadcast(c, may_dodge);
            return py::make_tuple(to_py(b.position), to_py(b.velocity), to_py(b.aim), to_py(b.goal), b.rank, b.stops);
        }, "fc"_a, "may_dodge"_a, "The message to send now: position, velocity, aim, goal, rank, stops.")
        .def("control", [](Avoider& a, double t, double dt, FlightController& c, py::handle beacons, int i, bool may_dodge, int step) {
            if (a.due(t, dt, c, may_dodge)) {
                const Radio radio(beacons);
                radio.check(i);
                SafeVelocity decision = a.begin(t - radio.t, c);
                radio.all_heard_by(i, decision);
                a.finish(decision, c, step);
            }
            checked(c);
            return to_py(a.control(c, dt));
        }, "t"_a, "dt"_a, "fc"_a, "beacons"_a, "i"_a, "may_dodge"_a, "step"_a,
           "Instead of fc.control(dt): the same, but dodging where the setpoint leads too close to somebody.")
        .def_property_readonly("avoiding", [](const Avoider& a) {
            std::vector<int> out;
            for (int k = 0; k < a.avoiding_count(); ++k) out.push_back(a.avoiding(k));
            return out;
        }, "The drones being avoided right now")
        .def_property_readonly("times_avoided", &Avoider::times_avoided);
}
