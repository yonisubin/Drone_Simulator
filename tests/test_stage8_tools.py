"""Live tuning, replay, plotting, and the related CLI options."""

import re
from pathlib import Path

import numpy as np
import pytest

import main
import motors_to_positions
import plot_flight
from conftest import flight_config
from dronesim.config import load_config
from dronesim.control.mission import MissionRunner, mission_from_dict
from dronesim.control.tuning import TuningPanel, build_tuning_params
from dronesim.firmware.flight_controller import FlightController
from dronesim.firmware.params import firmware_params
from dronesim.headless import fly_mission_headless
from dronesim.math3d import quat_conjugate, quat_multiply
from dronesim.physics.rigid_body import RigidBodyState
from dronesim.physics.world import PhysicsWorld
from dronesim.sim import Simulation
from dronesim.telemetry import TelemetryRecorder, load_telemetry

CFG = load_config()


# --- tuning --------------------------------------------------------------------------------------

def panel_with_fc():
    world = PhysicsWorld(CFG, RigidBodyState(position=np.array([0, 0, 10.0])))
    fc = FlightController(firmware_params(CFG))
    return world, fc, TuningPanel(build_tuning_params(world, fc))


def test_tuning_changes_wind_live():
    world, _, panel = panel_with_fc()
    assert panel.selected.name == "wind east"
    for _ in range(3):
        panel.adjust(+1)
    world.step([0] * 4)
    assert world.wind[0] == pytest.approx(3.0 * world.env.wind.shear_factor(world.drone.state.position[2]))


def test_tuning_clamps_and_cycles():
    world, _, panel = panel_with_fc()
    panel.select_next()
    panel.select_next()  # gusts
    assert panel.selected.name == "gusts"
    for _ in range(50):
        panel.adjust(+1)
    assert world.env.wind.gust_intensity == 5.0
    panel.select_next(-3)
    assert panel.selected.name == panel.params[-1].name  # wrapped backwards


def test_tuning_motor_health_and_fc_gains():
    world, fc, panel = panel_with_fc()
    names = [p.name for p in panel.params]
    panel.index = names.index("M3 health")
    panel.adjust(-1)
    assert world.drone.motors.health[2] == pytest.approx(0.95)
    panel.index = names.index("rate P (r/p)")
    panel.adjust(+1)
    assert fc.rate_pids[0].gains.kp == fc.rate_pids[1].gains.kp == pytest.approx(22.0)
    assert fc.rate_pids[2].gains.kp == CFG.firmware.rate_pid.yaw.kp  # yaw untouched
    panel.index = names.index("angle P (r/p)")
    panel.adjust(-1)
    assert fc.angle_p[:2] == pytest.approx([5.5, 5.5])


def test_tuning_without_flight_controller_has_no_gain_params():
    world = PhysicsWorld(CFG)
    names = [p.name for p in build_tuning_params(world)]
    assert "rate P (r/p)" not in names and "wind east" in names
    lines = TuningPanel(build_tuning_params(world)).lines()
    assert lines[0].startswith(">") and "wind east" in lines[0]


# --- replay --------------------------------------------------------------------------------------

@pytest.fixture(scope="module")
def flip_recording(tmp_path_factory) -> Path:
    mission = mission_from_dict({"steps": ["arm", {"takeoff": {"altitude": 7}}, {"flip": {"axis": "roll"}},
                                           {"hover": {"duration": 1}}, "land"]})
    cfg = flight_config()
    runner = MissionRunner(FlightController(firmware_params(cfg)), mission)
    sim = Simulation(cfg, runner, RigidBodyState())
    rec = TelemetryRecorder(sim, runner.fc, lambda: runner.current.kind if runner.current else "end")
    assert fly_mission_headless(sim, runner, rec).outcome == "complete"
    return rec.write_csv(tmp_path_factory.mktemp("rec") / "flip.csv")


@pytest.mark.flight
def test_replay_reproduces_recorded_positions(flip_recording):
    from dronesim.replay import ReplaySimulation

    data = load_telemetry(flip_recording)
    sim = ReplaySimulation(CFG, flip_recording)
    for k in (100, 400, len(data["t"]) - 2):
        sim.reset()
        sim.run_for(float(data["t"][k]))
        assert sim.world.drone.state.position == pytest.approx([data["x"][k], data["y"][k], data["z"][k]], abs=0.02)


@pytest.mark.flight
def test_replay_attitude_never_jumps_through_a_flip(flip_recording):
    from dronesim.replay import ReplaySimulation

    sim = ReplaySimulation(CFG, flip_recording)
    prev, worst = sim.world.drone.state.quat.copy(), 0.0
    while not sim.finished:
        sim.run_for(0.01)
        q = sim.world.drone.state.quat
        d = quat_multiply(quat_conjugate(prev), q)
        worst = max(worst, 2 * np.arccos(min(1.0, abs(d[0]))))
        prev = q.copy()
    # 720 deg/s flip -> ~7 deg per 10 ms; an Euler-wrap glitch would show up as a ~180+ deg jump
    assert np.degrees(worst) < 20


@pytest.mark.flight
def test_replay_pauses_at_end_and_reports_steps(flip_recording):
    from dronesim.replay import ReplayPilotUI, ReplaySimulation

    sim = ReplaySimulation(CFG, flip_recording)
    ui = ReplayPilotUI(sim)
    labels = set()
    for _ in range(int(sim.duration / 0.1) + 20):  # viewer-style frames of 0.1 s
        sim.advance(0.1)
        labels.add(sim.step_label())
    assert sim.finished and sim.paused and "end" in ui.mode_name
    assert {"takeoff", "flip", "land"} <= labels


# --- plotting ------------------------------------------------------------------------------------

@pytest.mark.flight
def test_plot_flight_writes_png(flip_recording, tmp_path):
    from dronesim.plotting import plot_flight

    out = plot_flight(flip_recording, tmp_path / "flip.png")
    assert out.exists() and out.stat().st_size > 50_000


def test_plot_flight_without_fc_columns(tmp_path):
    from dronesim.plotting import plot_flight
    from dronesim.sim import TimedCommandSequence

    sim = Simulation(CFG, TimedCommandSequence([(1.0, [0.6] * 4)]), RigidBodyState(position=np.array([0, 0, 20.0])))
    rec = TelemetryRecorder(sim)
    for _ in range(50):
        sim.run_for(0.02)
        rec.maybe_record()
    csv_path = rec.write_csv(tmp_path / "open_loop.csv")
    assert plot_flight(csv_path, tmp_path / "open_loop.png").exists()


# --- CLI -----------------------------------------------------------------------------------------

def test_cli_option_validation(capsys):

    for argv, message in [(["--mode", "replay"], "--replay"),
                          (["--telemetry", "x.csv"], "--telemetry records")]:
        with pytest.raises(SystemExit):
            main.parse_args(argv)
        assert message in capsys.readouterr().err


def test_battery_flag_enables_battery_model():

    cfg = main.apply_overrides(load_config(), main.parse_args(["--battery"]))
    assert cfg.battery.enabled
    assert not main.apply_overrides(load_config(), main.parse_args([])).battery.enabled


def test_replay_cli_reports_bad_file(tmp_path, capsys):

    missing = tmp_path / "nope.csv"
    assert main.main(["--mode", "replay", "--replay", str(missing)]) == 2
    assert "error loading telemetry" in capsys.readouterr().out


def test_usage_guide_names_every_command_line_option(capsys):
    for program in (main, motors_to_positions, plot_flight):
        with pytest.raises(SystemExit):
            program.main(["--help"])
    options = set(re.findall(r"--[a-z][a-z-]+", capsys.readouterr().out))
    guide = (Path(main.__file__).parent / "docs" / "USAGE.md").read_text(encoding="utf-8")
    assert set(re.findall(r"--[a-z][a-z-]+", guide)) == options
