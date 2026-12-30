"""Generate every figure in the project report from real simulator runs.

Run from the repository root:
    .venv/Scripts/python docs/report/figures/make_figures.py

Writes PDF figures next to this script and `results.json` with the key numbers quoted in the
report text, so the prose and the plots always come from the same runs.
"""

from __future__ import annotations

import json
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tests"))
OUT = Path(__file__).resolve().parent

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from conftest import HOME_WAIT, flight_config, hold_position  # noqa: E402
from dronesim.config import load_config  # noqa: E402
from dronesim.control.mission import Circle, MissionRunner, load_mission, mission_from_dict  # noqa: E402
from dronesim.firmware import estimator as estimator_module  # noqa: E402
from dronesim.firmware.estimator import Estimator  # noqa: E402
from dronesim.firmware.flight_controller import FlightController, Setpoint  # noqa: E402
from dronesim.firmware.params import firmware_params  # noqa: E402
from dronesim.headless import fly_mission_headless  # noqa: E402
from dronesim.math3d import quat_from_euler, quat_to_euler, quat_to_rotmat, tilt_angle  # noqa: E402
from dronesim.physics.environment import Environment, isa_density  # noqa: E402
from dronesim.physics.motor import MotorArray  # noqa: E402
from dronesim.physics.rigid_body import RigidBody, RigidBodyState  # noqa: E402
from dronesim.physics.sensors import SensorSuite  # noqa: E402
from dronesim.physics.world import PhysicsWorld  # noqa: E402
from dronesim.sim import Simulation  # noqa: E402
from dronesim.telemetry import TelemetryRecorder  # noqa: E402

CFG = load_config()
G = CFG.sim.gravity
RESULTS: dict[str, float] = {}

# Validated categorical palette (slots 1-4), chart chrome.
C = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100"]
INK, MUTED, GRID = "#0b0b0b", "#52514e", "#e1e0d9"
WIDTH = 6.2  # inches, A4 text width

plt.rcParams.update({
    "font.family": "serif", "mathtext.fontset": "cm", "font.size": 9,
    "axes.titlesize": 9.5, "axes.labelsize": 9, "legend.fontsize": 8,
    "xtick.labelsize": 8, "ytick.labelsize": 8, "axes.edgecolor": "#c3c2b7",
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "axes.spines.top": False, "axes.spines.right": False,
    "legend.frameon": False, "lines.linewidth": 1.5, "savefig.bbox": "tight",
    "pdf.fonttype": 42,  # embed TrueType, not Type 3: renders reliably in every PDF viewer
})


def save(fig, name: str) -> None:
    fig.savefig(OUT / f"{name}.pdf")
    plt.close(fig)
    print(f"  {name}.pdf")


def fc_sim(cfg=None, state=None):
    cfg = cfg or flight_config()
    fc = FlightController(firmware_params(cfg))
    return Simulation(cfg, fc, state or RigidBodyState()), fc


def record(sim, seconds, every, fn):
    out = []
    for _ in range(round(seconds / every)):
        sim.run_for(every)
        out.append(fn(sim))
    return np.array(out)


def airborne(cfg=None, z=5.0, settle=8.0):
    sim, fc = fc_sim(cfg)
    fc.arm()
    fc.setpoint = hold_position(z=z)
    sim.run_for(HOME_WAIT + settle)
    return sim, fc


# ------------------------------------------------------------------------------------------------
def fig_motor():
    m = MotorArray(CFG.motor, CFG.frame.arm_length)
    dt, tau = CFG.sim.dt, CFG.motor.time_constant
    u_hover = m.hover_command(CFG.frame.mass * G)
    t = np.arange(0, 0.25, dt)
    omega = []
    for k in range(len(t)):
        m.step(dt, [u_hover if k * dt < 0.125 else 1.0] * 4)
        omega.append(m.omega[0])
    omega = np.array(omega)
    theory = np.where(t < 0.125, u_hover * 1000 * (1 - np.exp(-(t + dt) / tau)),
                      1000 - (1000 - u_hover * 1000 * (1 - np.exp(-0.125 / tau))) * np.exp(-(t + dt - 0.125) / tau))

    fig, (a, b) = plt.subplots(1, 2, figsize=(WIDTH, 2.4))
    a.plot(t * 1000, omega, color=C[0], label="simulated rotor")
    a.plot(t * 1000, theory, ls=(0, (4, 2)), color=INK, lw=1.0, label=r"$\omega_t(1-e^{-t/\tau})$")
    a.set_xlabel("time (ms)")
    a.set_ylabel(r"rotor speed $\omega$ (rad/s)")
    a.set_title("Step response (hover, then full)", loc="left")
    a.legend(loc="lower right")
    u = np.linspace(0, 1, 101)
    thrust = 4 * CFG.motor.k_thrust * (u * CFG.motor.omega_max) ** 2
    b.plot(u * 100, thrust, color=C[0], label="total thrust")
    b.axhline(CFG.frame.mass * G, color=MUTED, lw=1, ls=(0, (1, 1.5)), label="weight $mg$")
    b.plot([u_hover * 100], [CFG.frame.mass * G], "o", color=C[1], ms=6, mec="white", mew=1.5,
           label=f"hover: {u_hover * 100:.1f} %")
    b.set_xlabel("motor command (%)")
    b.set_ylabel("thrust (N)")
    b.set_title(r"Static curve $T \propto \omega^2 \propto u^2$", loc="left")
    b.legend(loc="upper left")
    fig.tight_layout()
    save(fig, "motor")
    RESULTS["hover_command"] = u_hover
    RESULTS["hover_rpm"] = u_hover * CFG.motor.omega_max * 60 / (2 * np.pi)
    RESULTS["max_thrust_total"] = 4 * CFG.motor.k_thrust * CFG.motor.omega_max**2


def fig_atmosphere():
    h = np.linspace(0, 15000, 300)
    rho = np.array([isa_density(x) for x in h])
    table = {0: 1.2250, 2000: 1.0066, 5000: 0.7364, 11000: 0.3639, 15000: 0.1937}
    fig, (a, b) = plt.subplots(1, 2, figsize=(WIDTH, 2.4))
    a.plot(rho, h / 1000, color=C[0], label="ISA model")
    a.plot(list(table.values()), [k / 1000 for k in table], "o", color=C[1], ms=5, mec="white", mew=1.2,
           label="standard table")
    a.axhline(11, color=MUTED, lw=0.8, ls=(0, (1, 1.5)))
    a.text(0.75, 11.3, "tropopause", fontsize=7.5, color=MUTED)
    a.set_xlabel(r"air density $\rho$ (kg/m$^3$)")
    a.set_ylabel("altitude (km)")
    a.set_title("International Standard Atmosphere", loc="left")
    a.legend(loc="lower left")  # the profile runs top-left to bottom-right; this corner is empty
    hh = np.linspace(0, 5000, 100)
    m = MotorArray(CFG.motor, CFG.frame.arm_length)
    hover = [m.hover_command(CFG.frame.mass * G, isa_density(x) / 1.225) * 100 for x in hh]
    b.plot(hh / 1000, hover, color=C[0])
    b.set_xlabel("altitude above sea level (km)")
    b.set_ylabel("hover command (%)")
    b.set_title("Hover throttle rises in thin air", loc="left")
    fig.tight_layout()
    save(fig, "atmosphere")
    RESULTS["rho_2000"] = isa_density(2000)
    RESULTS["hover_2000_ratio"] = m.hover_command(9.81, isa_density(2000) / 1.225) / m.hover_command(9.81)


def fig_ground_effect():
    w = PhysicsWorld(CFG)
    z = np.linspace(0, 1.0, 400)
    k = []
    for zi in z:
        k.append(w._ground_effect(zi))
    r, hr = CFG.aero.rotor_radius, CFG.aero.rotor_height
    hrot = z + hr
    raw = 1 / (1 - (r / (4 * hrot)) ** 2)
    fig, a = plt.subplots(figsize=(WIDTH * 0.6, 2.3))
    a.plot(z * 100, np.where(hrot > r / 4, raw, np.nan), ls=(0, (4, 2)), color=MUTED, lw=1.0,
           label="Cheeseman–Bennett (uncapped)")
    a.plot(z * 100, k, color=C[0], label=f"model (capped at {CFG.aero.ground_effect_max:g})")
    a.set_ylim(0.98, 1.45)
    a.set_xlabel("centre-of-mass height above ground (cm)")
    a.set_ylabel(r"thrust multiplier $T_{IGE}/T_{OGE}$")
    a.set_title("Ground effect", loc="left")
    a.legend()
    fig.tight_layout()
    save(fig, "ground_effect")
    RESULTS["ground_effect_10cm"] = w._ground_effect(0.10)


def fig_gusts():
    cfg = flight_config(gusts=2.0)
    env = Environment(cfg.environment, cfg.aero, G)
    dt, n = 0.01, 60000
    g = np.empty((n, 3))
    for i in range(n):
        env.wind.update(dt)
        g[i] = env.wind.gust
    t = np.arange(n) * dt
    fig, (a, b) = plt.subplots(1, 2, figsize=(WIDTH, 2.4), gridspec_kw={"width_ratios": [1.6, 1]})
    show = t < 60
    for i, name in enumerate(("east", "north", "up")):
        a.plot(t[show], g[show, i], color=C[i], lw=0.9, label=name)
    a.set_xlabel("time (s)")
    a.set_ylabel("gust velocity (m/s)")
    a.set_title(r"Gust components, $\sigma = 2$ m/s", loc="left")
    a.legend(ncol=3, loc="upper right")
    lags = np.arange(0, 800)
    x = g[:, 0] - g[:, 0].mean()
    ac = np.array([np.dot(x[:n - k], x[k:]) / ((n - k) * x.var()) for k in lags])
    b.plot(lags * dt, ac, color=C[0], label="measured")
    tg = cfg.environment.wind.gust_timescale
    b.plot(lags * dt, np.exp(-lags * dt / tg), ls=(0, (4, 2)), color=INK, lw=1.0, label=rf"$e^{{-\tau/{tg:g}}}$")
    b.set_xlabel(r"lag $\tau$ (s)")
    b.set_ylabel("autocorrelation")
    b.set_title("Correlation time", loc="left")
    b.legend()
    fig.tight_layout()
    save(fig, "gusts")
    RESULTS["gust_std_east"] = float(g[:, 0].std())
    RESULTS["gust_std_up"] = float(g[:, 2].std())


def fig_free_fall():
    w = PhysicsWorld(CFG, RigidBodyState(position=np.array([0, 0, 1500.0])))
    t, v = [], []
    for k in range(round(25 / w.dt)):
        w.step([0] * 4)
        if k % 20 == 0:
            t.append(w.time)
            v.append(-w.drone.state.velocity[2])
    t, v = np.array(t), np.array(v)
    cda = CFG.aero.drag_coefficient * CFG.aero.reference_area
    rho0 = isa_density(1500)
    vt = np.sqrt(2 * CFG.frame.mass * G / (rho0 * cda))
    fig, a = plt.subplots(figsize=(WIDTH * 0.6, 2.3))
    a.plot(t, v, color=C[0], label="simulated")
    a.plot(t, vt * np.tanh(G * t / vt), ls=(0, (4, 2)), color=INK, lw=1.0, label=r"$v_t\tanh(gt/v_t)$")
    a.plot(t, G * t, ls=(0, (1, 1.5)), color=MUTED, lw=1.0, label="no drag: $gt$")
    a.set_ylim(0, 25)
    a.set_xlabel("time (s)")
    a.set_ylabel("fall speed (m/s)")
    a.set_title("Unpowered fall with quadratic drag", loc="left")
    a.legend(loc="lower right")
    fig.tight_layout()
    save(fig, "free_fall")
    RESULTS["terminal_velocity_sim"] = float(v[-1])
    RESULTS["terminal_velocity_theory_start_density"] = float(vt)


def fig_integrators():
    """Energy drift of a torque-free tumble: RK4 vs explicit Euler at the same 1 ms step."""
    inertia = np.array(CFG.frame.inertia)
    body = RigidBody(CFG.frame, CFG.ground, G, RigidBodyState(position=np.array([0, 0, 1e6]),
                                                             omega=np.array([3.0, -2.0, 5.0])))
    dt, steps = 1e-3, 20000
    f_cancel = np.array([0, 0, CFG.frame.mass * G])

    def energy(s):
        return 0.5 * s.omega @ (inertia * s.omega)

    e0 = energy(body.state)
    x_euler = body.state.pack()
    t, err_rk4, err_euler = [], [], []
    for k in range(steps):
        body.step(dt, force_world=f_cancel)
        d = body._derivative(x_euler, np.zeros(3), np.zeros(3), f_cancel)
        x_euler = x_euler + dt * d
        x_euler[6:10] /= np.linalg.norm(x_euler[6:10])
        if k % 50 == 0:
            t.append((k + 1) * dt)
            err_rk4.append(abs(energy(body.state) / e0 - 1))
            w = x_euler[10:13]
            err_euler.append(abs(0.5 * w @ (inertia * w) / e0 - 1))
    fig, a = plt.subplots(figsize=(WIDTH * 0.6, 2.3))
    a.semilogy(t, np.maximum(err_euler, 1e-16), color=C[1], label="explicit Euler")
    a.semilogy(t, np.maximum(err_rk4, 1e-16), color=C[0], label="RK4 (used)")
    a.set_xlabel("time (s)")
    a.set_ylabel("relative energy error")
    a.set_title(r"Torque-free tumble, $\Delta t = 1$ ms", loc="left")
    a.legend()
    fig.tight_layout()
    save(fig, "integrators")
    RESULTS["energy_error_rk4_20s"] = float(err_rk4[-1])
    RESULTS["energy_error_euler_20s"] = float(err_euler[-1])


def fig_raw_instability():
    w = PhysicsWorld(CFG, RigidBodyState(position=np.array([0, 0, 50.0])))
    u = w.hover_command()
    w.drone.motors.reset(np.full(4, u * CFG.motor.omega_max))
    cmd = np.full(4, u)
    cmd[[0, 3]] += 0.02  # right side (FR, RR) 2 % higher
    t, tilt, y = [], [], []
    for k in range(1000):  # 1 s: beyond this the vehicle tips past 180 deg and tilt_angle folds back
        w.step(cmd)
        if k % 10 == 0:
            t.append(w.time)
            tilt.append(np.degrees(tilt_angle(w.drone.state.quat)))
            y.append(w.drone.state.position[1])
    fig, (a, b) = plt.subplots(1, 2, figsize=(WIDTH, 2.3))
    a.plot(t, tilt, color=C[0])
    a.set_xlabel("time (s)")
    a.set_ylabel("tilt (deg)")
    a.set_title("RAW: right motors +2 %, no feedback", loc="left")
    b.plot(t, y, color=C[1])
    b.set_xlabel("time (s)")
    b.set_ylabel("sideways drift $y$ (m)")
    b.set_title("Thrust vector tilts, drone slides", loc="left")
    fig.tight_layout()
    save(fig, "raw_instability")
    RESULTS["raw_tilt_0p5s"] = float(tilt[50])
    RESULTS.pop("raw_tilt_1p5s", None)  # superseded: tilt folds back after passing 180 deg
    RESULTS["raw_tilt_1s"] = float(tilt[-1])


def roll_step(compensate: bool):
    original = Estimator._update_gps_accel
    if not compensate:
        Estimator._update_gps_accel = lambda self, t, v: None
    try:
        sim, fc = airborne()
        fc.setpoint = Setpoint(horizontal="attitude", roll=np.radians(20), heading="yaw_rate")
        data = record(sim, 1.5, 0.01, lambda s: (np.degrees(quat_to_euler(s.world.drone.state.quat)[0]),
                                                  np.degrees(fc.estimate.euler[0])))
    finally:
        Estimator._update_gps_accel = original
    return np.arange(1, len(data) + 1) * 0.01, data


def fig_roll_step():
    t, with_comp = roll_step(True)
    _, without = roll_step(False)
    fig, a = plt.subplots(figsize=(WIDTH, 2.5))
    a.axhline(20, color=MUTED, lw=1, ls=(0, (1, 1.5)), label="command 20°")
    a.plot(t, without[:, 0], color=C[1], label="true roll, naive accelerometer reference")
    a.plot(t, without[:, 1], color=C[1], lw=1.0, ls=(0, (4, 2)), label="its estimate")
    a.plot(t, with_comp[:, 0], color=C[0], label="true roll, GPS-acceleration compensated (used)")
    a.plot(t, with_comp[:, 1], color=C[0], lw=1.0, ls=(0, (4, 2)), label="its estimate")
    a.set_xlabel("time after command (s)")
    a.set_ylabel("roll (deg)")
    a.set_title("ANGLE-mode roll step: estimator reference matters", loc="left")
    a.legend(loc="lower right", fontsize=7.5)
    a.set_ylim(-1, 30)
    fig.tight_layout()
    save(fig, "roll_step")
    RESULTS["roll_final_naive"] = float(without[-1, 0])
    RESULTS["roll_final_compensated"] = float(with_comp[-1, 0])
    RESULTS["roll_time_to_2deg"] = float(t[np.argmax(np.abs(with_comp[:, 0] - 20) < 2)])
    RESULTS["roll_peak"] = float(with_comp[:, 0].max())


def bias_run(ki: float, gated: bool):
    readings = []
    world = PhysicsWorld(CFG, RigidBodyState())
    sensors = SensorSuite(CFG.sensors)
    for _ in range(20000):  # 40 s at rest
        world.step([0] * 4)
        world.step([0] * 4)
        readings.append(sensors.sample(world))
    est_cfg = replace(CFG.firmware.estimator, attitude_ki=ki)
    original = estimator_module.BIAS_LEARN_MAX_ERROR
    estimator_module.BIAS_LEARN_MAX_ERROR = estimator_module.BIAS_LEARN_MAX_ERROR if gated else np.inf
    try:
        est = Estimator(est_cfg, G)
        est.update(readings[0], 0.002)
        est.estimate.quat = quat_from_euler(np.radians(15), np.radians(-10), np.radians(30))
        err, att = [], []
        for r in readings[1:]:
            est.update(r, 0.002)
            err.append(np.linalg.norm(est.gyro_bias - sensors.gyro_bias))
            att.append(np.degrees(tilt_angle(est.estimate.quat)))
    finally:
        estimator_module.BIAS_LEARN_MAX_ERROR = original
    return np.arange(1, len(err) + 1) * 0.002, np.array(err), np.array(att), sensors


def fig_bias():
    t, e_old, a_old, sensors = bias_run(0.02, gated=False)
    _, e_new, a_new, _ = bias_run(CFG.firmware.estimator.attitude_ki, gated=True)
    floor = np.degrees(np.linalg.norm(sensors.accel_bias[:2]) / G)
    fig, (a, b) = plt.subplots(1, 2, figsize=(WIDTH, 2.4))
    a.plot(t, np.degrees(e_old), color=C[1], label=r"$k_I=0.02$, always learning")
    a.plot(t, np.degrees(e_new), color=C[0], label=r"$k_I=0.1$, gated below $3^\circ$ (used)")
    a.set_xlabel("time (s)")
    a.set_ylabel("gyro-bias error (deg/s)")
    a.set_title("Bias learning after a 15° knock", loc="left")
    a.set_ylim(0, 1.7)
    a.legend(loc="upper right")
    b.plot(t, a_old, color=C[1], label=r"$k_I=0.02$, always learning")
    b.plot(t, a_new, color=C[0], label=r"$k_I=0.1$, gated (used)")
    b.axhline(floor, color=MUTED, lw=1, ls=(0, (1, 1.5)), label=r"floor $|b_{xy}|/g$")
    b.set_ylim(0, 4)
    b.set_xlabel("time (s)")
    b.set_ylabel("estimated tilt (deg)")
    b.set_title("Tilt estimate of a level drone", loc="left")
    b.legend()
    fig.tight_layout()
    save(fig, "bias_learning")
    RESULTS["tilt_floor_deg"] = float(floor)
    RESULTS["tilt_err_10s_old"] = float(a_old[np.searchsorted(t, 10)])
    RESULTS["tilt_err_10s_new"] = float(a_new[np.searchsorted(t, 10)])


def fig_hover():
    sim, fc = airborne(settle=10.0)

    def sample(s):
        p, e = s.world.drone.state.position, fc.estimate.position
        return [*p, *e]
    d = record(sim, 20.0, 0.02, sample)
    t = np.arange(1, len(d) + 1) * 0.02
    fig, (a, b) = plt.subplots(1, 2, figsize=(WIDTH, 2.4))
    a.plot(t, (d[:, 0]) * 100, color=C[0], lw=1.0, label="$x$")
    a.plot(t, (d[:, 1]) * 100, color=C[1], lw=1.0, label="$y$")
    a.plot(t, (d[:, 2] - 5) * 100, color=C[2], lw=1.0, label=r"$z-5$ m")
    a.set_xlabel("time (s)")
    a.set_ylabel("position error (cm)")
    a.set_title("Position hold, still air, noisy sensors", loc="left")
    a.legend(ncol=3, loc="upper right")
    a.set_ylim(-20, 20)
    b.plot(t, d[:, 2], color=C[2], lw=1.2, label="true height")
    b.plot(t, d[:, 5], color=C[2], lw=1.0, ls=(0, (4, 2)), label="FC estimate")
    b.set_xlabel("time (s)")
    b.set_ylabel("height (m)")
    b.set_title("Truth vs estimate", loc="left")
    b.legend()
    fig.tight_layout()
    save(fig, "hover")
    RESULTS["hover_z_max_err_cm"] = float(np.abs(d[:, 2] - 5).max() * 100)
    RESULTS["hover_xy_max_err_cm"] = float(np.hypot(d[:, 0], d[:, 1]).max() * 100)


def fig_wind_step():
    sim, fc = airborne(settle=6.0)
    wind = sim.world.env.wind
    rows = []
    for k in range(int(25 / 0.02)):
        if abs(k * 0.02 - 3.0) < 1e-9:
            wind.steady[:] = [5.0, 0, 0]
        sim.run_for(0.02)
        s = sim.world.drone.state
        rows.append([k * 0.02 + 0.02, s.position[0], np.degrees(quat_to_euler(s.quat)[1]), sim.world.wind[0]])
    d = np.array(rows)
    fig, (a, b) = plt.subplots(1, 2, figsize=(WIDTH, 2.4))
    a.plot(d[:, 0], d[:, 1] * 100, color=C[0])
    a.axvline(3, color=MUTED, lw=0.8, ls=(0, (1, 1.5)))
    a.set_xlabel("time (s)")
    a.set_ylabel("downwind displacement $x$ (cm)")
    a.set_title("5 m/s wind switched on at t = 3 s", loc="left")
    b.plot(d[:, 0], d[:, 2], color=C[1])
    b.axvline(3, color=MUTED, lw=0.8, ls=(0, (1, 1.5)))
    b.set_xlabel("time (s)")
    b.set_ylabel("pitch (deg)")
    b.set_title("Leaning into the wind (nose up < 0)", loc="left")
    fig.tight_layout()
    save(fig, "wind_step")
    RESULTS["wind_step_max_displacement_cm"] = float(d[:, 1].max() * 100)
    RESULTS["wind_step_final_pitch"] = float(d[-50:, 2].mean())
    RESULTS["wind_step_wind_at_drone"] = float(d[-50:, 3].mean())
    v = RESULTS["wind_step_wind_at_drone"]
    drag = 0.5 * 1.225 * CFG.aero.drag_coefficient * CFG.aero.reference_area * v * v
    RESULTS["wind_step_pitch_theory"] = float(-np.degrees(np.arctan(drag / (CFG.frame.mass * G))))


class CircleNoAccelFF(Circle):
    def update(self, run, dt):
        done = super().update(run, dt)
        run.fc.setpoint.accel_feedforward_xy = np.zeros(2)
        return done


def circle_track(accel_ff: bool):
    steps = ["arm", {"takeoff": {"altitude": 5}}]
    mission = mission_from_dict({"steps": steps + [{"hover": {"duration": 1}}]})
    circle = (Circle if accel_ff else CircleNoAccelFF)(center=[0, 0, 5], radius=5, laps=1, speed=2.5)
    mission.steps.insert(2, circle)
    cfg = flight_config()
    runner = MissionRunner(FlightController(firmware_params(cfg)), mission)
    sim = Simulation(cfg, runner, RigidBodyState())
    pts = []
    while runner.status != "complete" and sim.time < 60:
        sim.run_for(0.02)
        if runner.current is circle and getattr(circle, "on_circle", False):
            pts.append(sim.world.drone.state.position[:2].copy())
    return np.array(pts)


def fig_circle():
    with_ff, without_ff = circle_track(True), circle_track(False)
    fig, a = plt.subplots(figsize=(WIDTH * 0.62, 3.4))
    th = np.linspace(0, 2 * np.pi, 200)
    a.plot(5 * np.cos(th), 5 * np.sin(th), color=MUTED, lw=1.0, ls=(0, (1, 1.5)), label="commanded, r = 5 m")
    a.plot(without_ff[:, 0], without_ff[:, 1], color=C[1], label="velocity feed-forward only")
    a.plot(with_ff[:, 0], with_ff[:, 1], color=C[0], label="+ centripetal accel. feed-forward")
    a.set_aspect("equal")
    a.set_xlabel("$x$ east (m)")
    a.set_ylabel("$y$ north (m)")
    a.set_title("Circle at 2.5 m/s, still air", loc="left")
    a.legend(loc="upper center", bbox_to_anchor=(0.5, -0.2), fontsize=7.5, ncol=1)
    fig.tight_layout()
    save(fig, "circle")
    RESULTS["circle_radius_ff"] = float(np.hypot(*with_ff.T).mean())
    RESULTS["circle_radius_noff"] = float(np.hypot(*without_ff.T).mean())


def fig_mission():
    from dronesim.plotting import plot_flight

    mission = load_mission(ROOT / "missions" / "demo.yaml")
    cfg = load_config()
    from dronesim.config import with_environment
    cfg = with_environment(cfg, **mission.environment)
    runner = MissionRunner(FlightController(firmware_params(cfg)), mission)
    sim = Simulation(cfg, runner, RigidBodyState())
    rec = TelemetryRecorder(sim, runner.fc, lambda: runner.current.kind if runner.current else "end")
    result = fly_mission_headless(sim, runner, rec)
    csv = rec.write_csv(OUT / "demo_mission.csv")
    plot_flight(csv, OUT / "mission_demo.pdf")
    csv.unlink()
    print("  mission_demo.pdf")
    RESULTS["demo_mission_time"] = result.sim_time
    RESULTS["demo_mission_outcome"] = result.outcome
    RESULTS["demo_final_xy_err"] = float(np.linalg.norm(sim.world.drone.state.position[:2]))
    roll = np.unwrap(np.radians([r[COL["roll"]] for r in rec.rows if r[1] == "flip"]))
    z = [r[COL["z"]] for r in rec.rows if r[1] == "flip"]
    RESULTS["flip_swept_deg"] = float(np.degrees(roll.max() - roll.min()))
    RESULTS["flip_height_loss"] = float(z[0] - min(z))


def fig_fault():
    def run(i_limit):
        fw = CFG.firmware
        rp = replace(fw.rate_pid, roll=replace(fw.rate_pid.roll, i_limit=i_limit),
                     pitch=replace(fw.rate_pid.pitch, i_limit=i_limit))
        cfg = replace(flight_config(), firmware=replace(fw, rate_pid=rp))
        sim, fc = airborne(cfg, z=8.0)
        fc.setpoint = Setpoint(horizontal="attitude", heading="yaw_rate")
        sim.run_for(1.0)
        sim.world.drone.motors.health[1] = 0.8
        return record(sim, 12.0, 0.05, lambda s: np.degrees(tilt_angle(s.world.drone.state.quat)))
    old, new = run(20.0), run(CFG.firmware.rate_pid.roll.i_limit)
    t = np.arange(1, len(old) + 1) * 0.05
    fig, a = plt.subplots(figsize=(WIDTH * 0.6, 2.3))
    a.plot(t, old, color=C[1], label="integrator limit 20 rad/s²")
    a.plot(t, new, color=C[0], label=f"integrator limit {CFG.firmware.rate_pid.roll.i_limit:g} rad/s² (used)")
    a.set_xlabel("time after M2 drops to 80 % (s)")
    a.set_ylabel("tilt (deg)")
    a.set_title("ANGLE mode with a weak motor", loc="left")
    a.legend()
    fig.tight_layout()
    save(fig, "motor_fault")
    RESULTS["fault_tilt_final_old"] = float(old[-20:].mean())
    RESULTS["fault_tilt_final_new"] = float(new[-20:].mean())


def fig_battery():
    cfg = replace(flight_config(), battery=replace(CFG.battery, enabled=True, capacity_mah=300))
    sim, fc = fc_sim(cfg)
    fc.arm()
    fc.setpoint = hold_position(z=3.0)
    rows = []
    while sim.time < 130 and not sim.world.drone.body.on_ground or sim.time < 10:
        sim.run_for(0.5)
        b = sim.world.drone.battery
        rows.append([sim.time, b.voltage, b.charge * 100, fc.motor_command.mean() * 100,
                     sim.world.drone.state.position[2], b.current])
        if sim.time > 120:
            break
    d = np.array(rows)
    d = d[d[:, 0] >= 8.0]  # from steady hover on (skip arm, home wait and take-off transient)
    fig, (a, b) = plt.subplots(1, 2, figsize=(WIDTH, 2.4))
    a.plot(d[:, 0], d[:, 1], color=C[0], label="terminal voltage")
    a.set_xlabel("time (s)")
    a.set_ylabel("pack voltage (V)")
    a.set_title("300 mAh pack at hover", loc="left")
    b.plot(d[:, 0], d[:, 3], color=C[1], label="mean motor command")
    b.set_xlabel("time (s)")
    b.set_ylabel("motor command (%)")
    b.set_title("FC raises throttle as voltage sags", loc="left")
    fig.tight_layout()
    save(fig, "battery")
    RESULTS["battery_hover_current"] = float(np.median(d[:20, 5]))
    RESULTS["battery_cmd_start"] = float(d[0, 3])
    RESULTS["battery_empty_time"] = float(d[np.argmax(d[:, 2] <= 0.0), 0]) if (d[:, 2] <= 0).any() else float("nan")
    RESULTS["battery_cmd_end"] = float(d[-1, 3])


COL = {}


def fig_formations():
    from dronesim.fleet.formations import FORMATIONS, slot_offsets

    fig, axes = plt.subplots(2, 3, figsize=(WIDTH, 4.3), sharex=True, sharey=True)
    for ax, kind in zip(axes.flat, FORMATIONS):
        p = slot_offsets(kind, 8, 1.0, np.pi / 2)  # facing north, up the page
        ax.plot(p[:, 0], p[:, 1], "o", color=C[0], ms=10)
        for i, (x, y) in enumerate(p):
            ax.text(x, y - 0.03, str(i + 1), color="white", fontsize=6.5, ha="center", va="center")
        ax.plot(0, 0, "+", color=C[1], ms=7, mew=1.4)
        ax.set_title(kind, loc="left")
        ax.set_aspect("equal")
        ax.set_xlim(-4.2, 4.2)
        ax.set_ylim(-4.2, 4.2)
        ax.set_xticks(range(-4, 5, 2))
        ax.set_yticks(range(-4, 5, 2))
    axes[0, 0].annotate("", xy=(0, 3.4), xytext=(0, 1.4), arrowprops={"arrowstyle": "->", "color": MUTED})
    axes[0, 0].text(0.35, 2.3, "heading", color=MUTED, fontsize=8, va="center")
    for ax in axes[1]:
        ax.set_xlabel("spacings")
    for ax in axes[:, 0]:
        ax.set_ylabel("spacings")
    fig.tight_layout()
    save(fig, "formations")


def fig_fleet():
    """The four-drone demonstration fleet: ground tracks, heights, and what each role achieved."""
    from dronesim.fleet.config import load_fleet
    from dronesim.fleet.coordinator import FormationMove, build_fleet
    from dronesim.fleet.roles import Patrol, Relay, Search, Survey

    fleet = load_fleet(ROOT / "fleets" / "survey_demo.yaml")
    sim, coordinator = build_fleet(fleet, CFG)
    t, tracks, slot_errors = [], [], []
    while not coordinator.finished and not coordinator.lost and sim.time < fleet.max_time:
        sim.run_for(0.1)
        t.append(sim.time)
        tracks.append(sim.positions)
        for i, runner in enumerate(coordinator.runners):
            if isinstance(runner.current, FormationMove):  # truth against the commanded moving slot
                slot = coordinator.pads[i] + runner.fc.setpoint.position_xy
                slot_errors.append(np.linalg.norm(sim.positions[i][:2] - slot))
    t, tracks = np.array(t), np.array(tracks)
    released = coordinator._released

    fig, (a, b) = plt.subplots(2, 1, figsize=(WIDTH, 7.2), height_ratios=(1.75, 1))
    for i, d in enumerate(fleet.drones):
        outline = d.role.outline()
        if len(outline) > 1:
            a.plot(*outline.T, color=C[i], lw=5, alpha=0.18, solid_capstyle="butt")
        else:
            a.plot(*outline.T, "o", color=C[i], ms=13, alpha=0.25)
        label = f"{d.name} {d.role.kind}"
        a.plot(tracks[:, i, 0], tracks[:, i, 1], color=C[i], lw=1.2, label=label)
        b.plot(t, tracks[:, i, 2], color=C[i], lw=1.3, label=label)
    a.plot(*coordinator.pads.T, "s", color=INK, ms=4, label="pads")
    for m in fleet.markers:
        x, y = m.path[0]
        a.plot(x, y, "*", color=INK, ms=10, mec="white", mew=0.7, label=f"marker ({m.name})")
    a.set_aspect("equal")
    a.set_xlabel("east (m)")
    a.set_ylabel("north (m)")
    a.set_title("Ground tracks (true positions)", loc="left")
    a.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0))
    top = float(tracks[:, :, 2].max())
    marks = [("form\nup", 0.0, released["formed up"]),
             ("transit", released["formed up"], released["deployed"]),
             ("split, roles, regroup", released["deployed"], released["reformed"]),
             ("return", released["reformed"], released["returned"]),
             ("split and\nland", released["returned"], float(t[-1]))]
    for k, (name, start, end) in enumerate(marks):
        if k % 2:
            b.axvspan(start, end, color=GRID, alpha=0.45, lw=0)
        b.text((start + end) / 2, top + 1.0, name, ha="center", va="bottom", fontsize=7.5, color=MUTED)
    b.set_xlim(0, t[-1])
    b.set_ylim(0, top + 4.2)
    b.set_xlabel("time (s)")
    b.set_ylabel("height (m)")
    b.set_title("Heights", loc="left")
    fig.tight_layout()
    save(fig, "fleet")

    roles = {type(d.role): d.role for d in fleet.drones}
    (found_at, _), = roles[Search].found.values()
    relay = roles[Relay]
    RESULTS["fleet_outcome"] = "complete" if coordinator.finished and not coordinator.lost else "incomplete"
    RESULTS["fleet_time"] = sim.time
    RESULTS["fleet_min_separation"] = sim.min_separation
    RESULTS["fleet_slot_error_max"] = float(max(slot_errors))
    RESULTS["fleet_slot_error_rms"] = float(np.sqrt(np.mean(np.square(slot_errors))))
    RESULTS["fleet_survey_coverage"] = roles[Survey].coverage * 100
    RESULTS["fleet_marker_found_time"] = found_at
    RESULTS["fleet_patrol_laps"] = (roles[Patrol].reached - 1) // len(roles[Patrol].corners)
    RESULTS["fleet_relay_link"] = relay.in_range / relay.samples * 100
    RESULTS["fleet_landing_error_max"] = float(np.linalg.norm(tracks[-1, :, :2] - coordinator.pads, axis=1).max())
    RESULTS["fleet_transit_time"] = released["deployed"] - released["formed up"]


def fig_crossing():
    """Five scripted drones that cross each other's paths: tracks, distance kept, and what dodging costs."""
    from dronesim.fleet.config import load_fleet
    from dronesim.fleet.coordinator import build_fleet

    fleet = load_fleet(ROOT / "fleets" / "crossing_scripts.yaml")

    def fly(which):
        """(times, tracks, time each drone lands, metres each flew, simulation, coordinator)"""
        sim, coordinator = build_fleet(which, CFG)
        n = len(which.drones)
        t, tracks, landed = [0.0], [sim.positions], [None] * n
        while not coordinator.finished and sim.time < which.max_time:
            sim.run_for(0.1)
            t.append(sim.time)
            tracks.append(sim.positions)
            for i, runner in enumerate(coordinator.runners):
                if landed[i] is None and runner.status == "complete":
                    landed[i] = sim.time
        tracks = np.array(tracks)
        flown = np.linalg.norm(np.diff(tracks, axis=0), axis=2).sum(axis=0)
        return np.array(t), tracks, np.array(landed), flown, sim, coordinator

    t, tracks, landed, flown, sim, coordinator = fly(fleet)
    alone = [fly(replace(fleet, drones=(d,))) for d in fleet.drones]
    n = len(fleet.drones)
    distance = np.linalg.norm(tracks[:, :, None] - tracks[:, None], axis=3)
    airborne = tracks[:, :, 2] > 0.3
    distance[~(airborne[:, :, None] & airborne[:, None])] = np.nan
    a_, b_ = np.triu_indices(n, k=1)
    nearest = np.nanmin(np.where(np.isnan(distance[:, a_, b_]), np.inf, distance[:, a_, b_]), axis=1)
    colors = [*C, "#7a5cc2"]

    fig, (a, b) = plt.subplots(2, 1, figsize=(WIDTH, 6.6), height_ratios=(2.1, 1))
    for i, d in enumerate(fleet.drones):
        solo = alone[i][1][:, 0]
        a.plot(solo[:, 0], solo[:, 1], color=colors[i], lw=4, alpha=0.2, solid_capstyle="butt")
        a.plot(tracks[:, i, 0], tracks[:, i, 1], color=colors[i], lw=1.1, label=d.name)
    a.plot(*coordinator.pads.T, "s", color=INK, ms=4, label="pads")
    a.set_aspect("equal")
    a.set_xlabel("east (m)")
    a.set_ylabel("north (m)")
    a.set_title("Ground tracks: with the others (thin) and flying alone (pale)", loc="left")
    a.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0))
    b.plot(t[np.isfinite(nearest)], nearest[np.isfinite(nearest)], color=C[0])
    b.axhline(fleet.min_distance, color=C[1], ls="--", lw=1.2)
    b.text(t[-1], fleet.min_distance - 0.25, "minimum distance", ha="right", va="top", color=C[1], fontsize=8)
    b.set_xlim(0, t[-1])
    b.set_ylim(0, 15)
    b.set_xlabel("time (s)")
    b.set_ylabel("distance (m)")
    b.set_title("Distance between the two closest drones", loc="left")
    fig.tight_layout()
    save(fig, "crossing")

    solo_time, solo_flown = sum(x[2][0] for x in alone), sum(x[3][0] for x in alone)
    RESULTS["crossing_outcome"] = "complete" if coordinator.finished and not coordinator.lost else "incomplete"
    RESULTS["crossing_min_distance"] = fleet.min_distance
    RESULTS["crossing_closest"] = sim.min_separation
    RESULTS["crossing_time"] = sim.time
    RESULTS["crossing_dodges"] = sum(r.times_avoided for r in coordinator.runners)
    RESULTS["crossing_extra_time"] = (landed.sum() / solo_time - 1) * 100
    RESULTS["crossing_extra_distance"] = (flown.sum() / solo_flown - 1) * 100
    RESULTS["crossing_worst_delay"] = float(max(landed[i] - alone[i][2][0] for i in range(n)))


def fig_takeover():
    """Who flies whose task in takeover_demo, and the ground tracks of tracking_demo."""
    from dronesim.fleet.config import load_fleet
    from dronesim.fleet.coordinator import build_fleet

    def fly(name):
        fleet = load_fleet(ROOT / "fleets" / f"{name}.yaml")
        sim, coordinator = build_fleet(fleet, CFG)
        t, tracks, doing, before = [], [], [], {}
        while not coordinator.finished and sim.time < fleet.max_time:
            sim.run_for(0.1)
            t.append(sim.time)
            tracks.append(sim.positions)
            doing.append([None if i in coordinator.lost else owner for i, owner in enumerate(coordinator.doing)])
            for owner in coordinator.handovers:     # as it was when its drone was lost
                role = fleet.drones[owner].role
                before.setdefault(owner, (getattr(role, "coverage", 0.0), getattr(role, "followed", 0.0)))
        return fleet, sim, coordinator, np.array(t), np.array(tracks), doing, before

    fleet, sim, coordinator, t, _, doing, before = fly("takeover_demo")
    fig, (a, b) = plt.subplots(2, 1, figsize=(WIDTH, 6.6), height_ratios=(1, 1.5))
    colors = [*C, MUTED]
    for i, d in enumerate(fleet.drones):
        row = [step[i] for step in doing]
        cuts = [0, *(k for k in range(1, len(row)) if row[k] != row[k - 1]), len(row)]
        for start, end in zip(cuts, cuts[1:]):
            if (owner := row[start]) is None:
                continue
            a.barh(i, t[end - 1] - t[start], left=t[start], height=0.6, color=colors[owner], alpha=0.8)
            kind = fleet.drones[owner].role.kind
            if t[end - 1] - t[start] > 12:
                a.text((t[start] + t[end - 1]) / 2, i, kind if owner == i else f"{kind} for {fleet.drones[owner].name}",
                       ha="center", va="center", fontsize=7.5, color=INK)
        if i in coordinator.lost:
            a.plot(fleet.failure_times[i], i, "x", color=INK, ms=8, mew=2)
    a.set_yticks(range(len(fleet.drones)), [d.name for d in fleet.drones])
    a.invert_yaxis()
    a.set_xlim(0, t[-1])
    a.set_xlabel("time (s)")
    a.set_title("Two motor failures (crosses): which task each drone flies", loc="left")
    survey = fleet.drones[0].role
    RESULTS["takeover_outcome"] = "finished" if coordinator.finished else "unfinished"
    RESULTS["takeover_time"] = sim.time
    RESULTS["takeover_closest"] = sim.min_separation
    RESULTS["takeover_coverage_before"], RESULTS["takeover_coverage_after"] = before[0][0] * 100, survey.coverage * 100
    RESULTS["takeover_tasks_finished"] = sum(h.ended is not None for h in coordinator.handovers.values())
    RESULTS["takeover_tasks_dropped"] = len(coordinator.handovers)

    fleet, sim, coordinator, t, tracks, _, before = fly("tracking_demo")
    hiker, track = fleet.markers[0], fleet.drones[0].role
    b.plot(*np.array(hiker.path).T, color=INK, lw=4, alpha=0.15, label="hiker's path")
    fail = int(np.searchsorted(t, fleet.failure_times[0]))
    for i, d in enumerate(fleet.drones):
        b.plot(tracks[:, i, 0], tracks[:, i, 1], color=C[i], lw=1.2, label=f"{d.name}")
    b.plot(*tracks[fail, 0, :2], "x", color=INK, ms=8, mew=2, label="T1 fails")
    b.plot(*coordinator.pads.T, "s", color=INK, ms=4, label="pads")
    b.set_aspect("equal")
    b.set_xlabel("east (m)")
    b.set_ylabel("north (m)")
    b.set_title("Following a walking hiker (true positions)", loc="left")
    b.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0))
    fig.tight_layout()
    save(fig, "takeover")
    RESULTS["tracking_before"], RESULTS["tracking_total"] = before[0][1], track.followed
    RESULTS["tracking_time"] = sim.time
    RESULTS["tracking_distance"] = float(np.mean(track._distances))
    RESULTS["tracking_closest"] = sim.min_separation


def fig_targets():
    """Ground tracks of targets_demo: circling, two targets at once, and one that hides."""
    from dronesim.fleet.config import load_fleet
    from dronesim.fleet.coordinator import build_fleet

    fleet = load_fleet(ROOT / "fleets" / "targets_demo.yaml")
    sim, coordinator = build_fleet(fleet, CFG)
    tracks = [d.role for d in fleet.drones]
    at, places, circling = [[] for _ in tracks], [[] for _ in tracks], []
    while not coordinator.finished and sim.time < fleet.max_time:
        sim.run_for(0.1)
        where = {m.name: m.position for m in sim.targets}
        for i, role in enumerate(tracks):
            if role.following:
                at[i].append(sim.positions[i])
                places[i].append([where[name] for name in role.targets])
        if coordinator.step_text(0) == "circle tent":
            circling.append(np.hypot(*(sim.positions[0][:2] - where["tent"])))
    fig, axes = plt.subplots(1, 3, figsize=(WIDTH, 3.0))
    for i, (ax, title) in enumerate(zip(axes, ("T1 circles a tent", "T2 between two hikers", "T3 and one who hides"))):
        for target in np.array(places[i]).transpose(1, 0, 2):
            ax.plot(*target.T, color=INK, lw=4, alpha=0.2, solid_capstyle="round")
            if i == 0:
                ax.plot(*target[0], "^", color=INK, ms=7)
        ax.plot(*np.array(at[i])[:, :2].T, color=C[i], lw=1.2)
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("east (m)")
        ax.set_title(title, loc="left")
    axes[0].set_ylabel("north (m)")
    axes[2].plot(*np.array(fleet.markers[3].hides).T, "x", color=INK, ms=7, mew=2)
    fig.tight_layout()
    save(fig, "targets")
    off = np.abs(np.array(circling[50:]) - tracks[0].circle)     # the first 5 s are the way out to the circle
    RESULTS["targets_circle_mean"], RESULTS["targets_circle_max"] = off.mean(), off.max()
    RESULTS["targets_pair_height"] = np.array(at[1])[:, 2].max()
    RESULTS["targets_pair_together"] = np.mean(np.array(tracks[1]._in_view) == 2) * 100
    RESULTS["targets_hide_spent"], RESULTS["targets_hide_followed"] = len(at[2]) * 0.1, tracks[2].followed


CROWD_DISTANCE = 3.0  # m, minimum distance in the random crowds


def crowd_fleet(seed: int, n: int, box: float, goals: int, low: float):
    """n drones that each fly to random points in the same small box, in wind and gusts."""
    from dronesim.fleet.config import fleet_from_dict

    rng = np.random.default_rng(seed)
    columns = 4 if n <= 8 else 5
    drones = [{"pad": [4 * (i % columns), 4 * (i // columns)], "role": {"script": {"altitude": 8, "steps": [
        {"goto": [float(rng.uniform(-box, box)), float(rng.uniform(-box, box)), float(rng.uniform(low, 14))]}
        for _ in range(goals)]}}} for i in range(n)]
    return fleet_from_dict({"formation": {"type": "none"}, "min_distance": CROWD_DISTANCE, "radio_range": 80,
                            "environment": {"wind": [4, 0, 0], "gusts": 1.0}, "drones": drones})


def fly_crowd(job):
    """(closest approach, landing time per drone, all complete without a step given up); only: fly one drone alone."""
    from dronesim.fleet.coordinator import build_fleet

    *crowd, only = job
    fleet = crowd_fleet(*crowd)
    if only is not None:
        fleet = replace(fleet, drones=(fleet.drones[only],))
    sim, coordinator = build_fleet(fleet, CFG)
    landed = [np.nan] * len(fleet.drones)
    while not coordinator.finished and sim.time < 400:
        sim.run_for(0.1)
        for i, runner in enumerate(coordinator.runners):
            if np.isnan(landed[i]) and runner.status == "complete":
                landed[i] = sim.time
    good = coordinator.finished and not coordinator.lost and not any(r.notes for r in coordinator.runners)
    return sim.min_separation, landed, good


def fig_crowds():
    """Random crowds: is the minimum distance kept, and what does it cost? Uses several processes."""
    from multiprocessing import Pool

    loose = [(seed, 8, 18.0, 4, 7.0) for seed in range(100, 108)]
    tight = [(seed, 10, 20.0, 6, 8.0) for seed in (1, 2, 3)]
    packed = [(seed, 10, 10.0, 4, 8.0) for seed in range(41, 53)]
    jobs = [(*c, None) for c in packed + tight + loose] + [(*c, i) for c in tight for i in range(c[1])]
    with Pool(4) as pool:
        results = dict(zip(jobs, pool.map(fly_crowd, jobs, chunksize=1)))
    extra = [(sum(results[*c, None][1]) / sum(results[*c, i][1][0] for i in range(c[1])) - 1) * 100 for c in tight]
    RESULTS["crowd_loose_closest"] = min(results[*c, None][0] for c in loose)
    RESULTS["crowd_tight_closest"] = min(results[*c, None][0] for c in tight)
    RESULTS["crowd_packed_closest"] = min(results[*c, None][0] for c in packed)
    RESULTS["crowd_tight_extra_min"], RESULTS["crowd_tight_extra_max"] = min(extra), max(extra)
    RESULTS["crowd_complete"] = sum(results[*c, None][2] for c in loose + tight + packed)
    RESULTS["crowd_count"] = len(loose + tight + packed)
    print("  (numbers only)", [(c[0], round(results[*c, None][0], 2), results[*c, None][2]) for c in packed + tight + loose])


def fig_open_loop():
    """How far a drone strays if the power of one motor in its motor log is off by one part in ten million."""
    from dronesim.fleet.config import fleet_from_dict
    from dronesim.fleet.coordinator import build_fleet
    from dronesim.fleet.motor_log import MotorLogRecorder, PositionRun

    seconds = 60.0
    fleet = fleet_from_dict({"drones": [{"pad": [0, 0], "role": {"relay": {"position": [0, 0], "duration": 120}}}]})
    sim, coordinator = build_fleet(fleet, CFG)
    recorder = MotorLogRecorder(sim, coordinator)
    sim.run_for(seconds)
    repeat = PositionRun(recorder.log())
    drone = repeat.sim.sims[0]
    drone.command_steps = None  # or the error would be rounded away
    drone.source.commands = drone.source.commands * (1 + np.array([1e-7, 0, 0, 0]))
    repeat.work()
    RESULTS["open_loop_drift"] = repeat.end_error
    print("  (one number)")


def fig_fleet_cost():
    """Wall time per simulated second; machine dependent, so run it with nothing else running."""
    from time import perf_counter

    from dronesim.fleet.config import fleet_from_dict, load_fleet
    from dronesim.fleet.coordinator import build_fleet
    from dronesim.fleet.motor_log import MotorLogRecorder, PositionRun

    def cost(sim, seconds=20.0) -> float:
        sim.run_for(5.0)  # past the start-up transients
        start = perf_counter()
        sim.run_for(seconds)
        return (perf_counter() - start) / seconds

    fleet = load_fleet(ROOT / "fleets" / "box_of_eight.yaml")
    RESULTS["cost_one_drone"] = cost(airborne(load_config(), settle=0.0)[0])
    RESULTS["cost_eight_drones"] = cost(build_fleet(fleet, load_config())[0])
    RESULTS["speed_one_drone"] = 1.0 / RESULTS["cost_one_drone"]
    RESULTS["speed_eight_drones"] = 1.0 / RESULTS["cost_eight_drones"]

    fifty = fleet_from_dict({"formation": {"type": "box"},
                             "drones": [{"pad": [3 * (i % 8), 3 * (i // 8)]} for i in range(50)]})
    sim, coordinator = build_fleet(fifty, load_config())
    recorder = MotorLogRecorder(sim, coordinator)
    RESULTS["cost_fifty_drones"] = cost(sim, seconds=5.0)
    stage_2 = PositionRun(recorder.log())
    stage_2.work()
    assert stage_2.end_error == 0.0
    RESULTS["cost_fifty_positions"] = stage_2.wall_time / sim.time
    RESULTS["speed_fifty_drones"] = 1.0 / RESULTS["cost_fifty_drones"]
    RESULTS["fifty_drones_wait"] = (RESULTS["cost_fifty_drones"] + RESULTS["cost_fifty_positions"]) * 300.0 / 60.0  # min, for a 5 min flight
    print("  (timings only)")


def main():
    from dronesim.telemetry import COLUMNS
    COL.update({name: i for i, name in enumerate(COLUMNS)})
    results_path = OUT / "results.json"
    if results_path.exists():  # keep numbers from figures not regenerated this run
        RESULTS.update(json.loads(results_path.read_text()))
    figures = (fig_motor, fig_atmosphere, fig_ground_effect, fig_gusts, fig_free_fall, fig_integrators,
               fig_raw_instability, fig_roll_step, fig_bias, fig_hover, fig_wind_step, fig_circle,
               fig_mission, fig_fault, fig_battery, fig_formations, fig_fleet, fig_crossing, fig_takeover, fig_targets,
               fig_crowds, fig_open_loop,
               fig_fleet_cost)
    wanted = set(sys.argv[1:])  # optional: names like "circle battery" to regenerate only those
    print("generating figures...")
    for f in figures:
        if not wanted or f.__name__.removeprefix("fig_") in wanted:
            f()
    m = MotorArray(CFG.motor, CFG.frame.arm_length)
    RESULTS["battery_hover_current_check"] = RESULTS.get("battery_hover_current", 0.0)
    RESULTS["rho_ratio_2000"] = isa_density(2000) / 1.225
    RESULTS["arm_moment"] = float(abs(m.positions[0, 1]))
    rot = quat_to_rotmat(quat_from_euler(0, 0, 0))
    assert np.allclose(rot, np.eye(3))
    (OUT / "results.json").write_text(json.dumps(RESULTS, indent=2, default=float))
    write_latex_macros()
    print(json.dumps(RESULTS, indent=2, default=float))


# Display precision for numbers quoted in the report prose (key -> format); default 3 sig. figs.
FORMATS = {
    "hover_command": "{:.3f}", "hover_rpm": "{:.0f}", "max_thrust_total": "{:.1f}",
    "rho_2000": "{:.4f}", "rho_ratio_2000": "{:.3f}", "hover_2000_ratio": "{:.3f}",
    "ground_effect_10cm": "{:.3f}", "gust_std_east": "{:.2f}", "gust_std_up": "{:.2f}",
    "terminal_velocity_sim": "{:.1f}", "terminal_velocity_theory_start_density": "{:.1f}",
    "energy_error_rk4_20s": "{:.1e}", "energy_error_euler_20s": "{:.1e}",
    "raw_tilt_0p5s": "{:.1f}", "raw_tilt_1s": "{:.0f}",
    "roll_final_naive": "{:.1f}", "roll_final_compensated": "{:.1f}", "roll_time_to_2deg": "{:.2f}",
    "roll_peak": "{:.1f}", "tilt_floor_deg": "{:.2f}", "tilt_err_10s_old": "{:.2f}",
    "tilt_err_10s_new": "{:.2f}", "hover_z_max_err_cm": "{:.1f}", "hover_xy_max_err_cm": "{:.1f}",
    "wind_step_max_displacement_cm": "{:.0f}", "wind_step_final_pitch": "{:.1f}",
    "wind_step_wind_at_drone": "{:.1f}", "wind_step_pitch_theory": "{:.1f}",
    "circle_radius_ff": "{:.2f}", "circle_radius_noff": "{:.2f}", "demo_mission_time": "{:.1f}",
    "demo_final_xy_err": "{:.2f}", "flip_swept_deg": "{:.0f}", "flip_height_loss": "{:.1f}",
    "fault_tilt_final_old": "{:.1f}", "fault_tilt_final_new": "{:.1f}",
    "battery_hover_current": "{:.1f}", "battery_cmd_start": "{:.0f}", "battery_cmd_end": "{:.0f}",
    "battery_empty_time": "{:.0f}", "arm_moment": "{:.3f}",
    "fleet_time": "{:.0f}", "fleet_min_separation": "{:.2f}", "fleet_slot_error_max": "{:.2f}",
    "fleet_slot_error_rms": "{:.2f}", "fleet_survey_coverage": "{:.0f}", "fleet_marker_found_time": "{:.0f}",
    "fleet_patrol_laps": "{:.0f}", "fleet_relay_link": "{:.0f}", "fleet_landing_error_max": "{:.2f}",
    "fleet_transit_time": "{:.0f}", "cost_one_drone": "{:.2f}", "cost_eight_drones": "{:.2f}",
    "speed_one_drone": "{:.1f}", "speed_eight_drones": "{:.1f}", "cost_fifty_drones": "{:.1f}",
    "crossing_min_distance": "{:.0f}", "crossing_closest": "{:.2f}", "crossing_time": "{:.0f}",
    "crossing_dodges": "{:.0f}", "crossing_extra_time": "{:.1f}", "crossing_extra_distance": "{:.1f}",
    "crossing_worst_delay": "{:.1f}", "crowd_loose_closest": "{:.2f}", "crowd_tight_closest": "{:.2f}",
    "crowd_packed_closest": "{:.2f}",
    "crowd_tight_extra_min": "{:.0f}", "crowd_tight_extra_max": "{:.0f}", "crowd_complete": "{:.0f}",
    "crowd_count": "{:.0f}",
    "takeover_time": "{:.0f}", "takeover_closest": "{:.2f}", "takeover_coverage_before": "{:.0f}",
    "takeover_coverage_after": "{:.0f}", "takeover_tasks_finished": "{:.0f}", "takeover_tasks_dropped": "{:.0f}",
    "tracking_before": "{:.0f}", "tracking_total": "{:.0f}", "tracking_time": "{:.0f}",
    "tracking_distance": "{:.1f}", "tracking_closest": "{:.2f}",
    "targets_circle_mean": "{:.2f}", "targets_circle_max": "{:.2f}", "targets_pair_height": "{:.1f}",
    "targets_pair_together": "{:.0f}", "targets_hide_spent": "{:.0f}", "targets_hide_followed": "{:.0f}",
    "cost_fifty_positions": "{:.1f}", "open_loop_drift": "{:.1f}",
    "speed_fifty_drones": "{:.2f}", "fifty_drones_wait": "{:.0f}",
}


def write_latex_macros() -> None:
    """results.tex: one \\Res<CamelCase> macro per number, e.g. \\ResHoverCommand."""
    lines = ["% Generated by make_figures.py from simulator runs. Do not edit."]
    digits = str.maketrans({d: w for d, w in zip("0123456789", ["Zero", "One", "Two", "Three", "Four",
                                                                  "Five", "Six", "Seven", "Eight", "Nine"])})
    seen = set()
    for key, value in sorted(RESULTS.items()):
        name = "Res" + "".join(part.capitalize() for part in key.split("_"))
        name = "".join(ch for ch in name.translate(digits) if ch.isalpha())  # TeX names: letters only
        assert name not in seen, name
        seen.add(name)
        if isinstance(value, (int, float)):
            text = FORMATS.get(key, "{:.3g}").format(value)
            if "e" in text:  # 2.9e-13 -> 2.9\times10^{-13}
                mantissa, exponent = text.split("e")
                text = f"{mantissa}\\times10^{{{int(exponent)}}}"
            text = f"\\ensuremath{{{text}}}"  # proper minus signs, works in text and math
        else:
            text = str(value)
        lines.append(f"\\newcommand{{\\{name}}}{{{text}}}")
    (OUT / "results.tex").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
