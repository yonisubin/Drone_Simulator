import csv
from pathlib import Path

import numpy as np
import pytest

import main
from conftest import flight_config
from dronesim.config import load_config, with_environment
from dronesim.control.mission import (
    Mission,
    MissionError,
    MissionRunner,
    load_mission,
    mission_from_dict,
)
from dronesim.firmware.flight_controller import FlightController
from dronesim.firmware.params import firmware_params
from dronesim.headless import fly_mission_headless
from dronesim.physics.rigid_body import RigidBodyState
from dronesim.sim import Simulation
from dronesim.telemetry import COLUMNS, TelemetryRecorder

MISSIONS = Path(__file__).resolve().parents[1] / "missions"


def build(steps, name="t", environment=None) -> Mission:
    return mission_from_dict({"name": name, "steps": steps, "environment": environment or {}})


def fly(mission: Mission, max_time=None, **env):
    cfg = with_environment(flight_config(), **{**mission.environment, **env})
    runner = MissionRunner(FlightController(firmware_params(cfg)), mission)
    sim = Simulation(cfg, runner, RigidBodyState())
    result = fly_mission_headless(sim, runner, max_time=max_time)
    return sim, runner, result


# --- parsing -----------------------------------------------------------------------------------

def test_yaml_style_steps_parse():
    m = build(["arm", {"takeoff": {"altitude": 4}}, {"goto": {"position": [1, 2, 3], "speed": 2}}, "land"])
    assert [s.kind for s in m.steps] == ["arm", "takeoff", "goto", "land"]
    assert m.steps[2].position == pytest.approx([1, 2, 3])


@pytest.mark.parametrize("steps, message", [
    (["arm", "jump"], "step 2: unknown step 'jump'"),
    ([{"takeoff": {"height": 3}}], "step 1 (takeoff)"),
    ([{"goto": {"position": [1, 2]}}], "goto position must be [x, y, z]"),
    ([{"flip": {"axis": "yaw"}}], "flip axis"),
    ([{"circle": {"center": [0, 0], "radius": 2, "direction": "up"}}], "direction"),
    ([["arm"]], "expected 'name'"),
    ([], "no steps"),
])
def test_bad_missions_give_clear_errors(steps, message):
    with pytest.raises(MissionError, match=message.replace("[", r"\[").replace("]", r"\]").replace("(", r"\(").replace(")", r"\)")):
        build(steps)


@pytest.mark.parametrize("step", [
    {"goto": {"position": [5, 0, 3], "speed": -2}},     # used to fly away from the target
    {"goto": {"position": [5, 0, 3], "speed": 0}},
    {"goto": {"position": [5, 0, float("nan")]}},
    {"goto": {"position": [5, 0, 3], "speed": "fast"}},
    {"goto": {"position": [5, [0], 3]}},
    {"circle": {"center": [0, 0], "radius": 0}},
    {"circle": {"center": [0, 0], "radius": 5, "speed": 0}},
    {"land": {"speed": -1}},                            # used to climb
    {"hover": {"duration": "long"}},
    {"motors": {"cmd": [0.5, 0.5], "duration": 1}},     # used to fail only once in the air
])
def test_values_that_cannot_be_flown_are_rejected_at_load(step):
    with pytest.raises(MissionError, match=r"step 2"):
        build(["arm", step])


@pytest.mark.parametrize("text", ["- arm", "steps: 5", "steps: [{hover: ", "steps: [arm]\nenvironment: {wind: 5}",
                                  "steps: [arm]\nenvironment: {gusts: strong}", "steps: [arm]\nname: 2026-13-45"])
def test_broken_mission_files_exit_with_an_error(tmp_path, text, capsys):
    f = tmp_path / "bad.yaml"
    f.write_text(text)
    assert main.main(["--mode", "mission", "--headless", "--mission", str(f)]) == 2
    assert "error loading mission" in capsys.readouterr().out


def test_unknown_environment_key_rejected():
    with pytest.raises(MissionError, match="environment"):
        build(["arm"], environment={"rain": 3})


def test_example_missions_load():
    for path in sorted(MISSIONS.glob("*.yaml")) + sorted(MISSIONS.glob("*.py")):
        mission = load_mission(path)
        assert mission.steps and mission.steps[0].kind == "arm", path


def test_python_mission_api(tmp_path):
    f = tmp_path / "loop.py"
    f.write_text("NAME = 'loop'\n"
                 "def mission(m):\n"
                 "    m.environment(wind=[1, 0, 0])\n"
                 "    m.arm(); m.takeoff(3)\n"
                 "    for x in range(3):\n"
                 "        m.goto([x, 0, 3])\n"
                 "    m.land()\n")
    mission = load_mission(f)
    assert mission.name == "loop" and mission.environment == {"wind": [1, 0, 0]}
    assert [s.kind for s in mission.steps] == ["arm", "takeoff", "goto", "goto", "goto", "land"]


def test_python_mission_errors(tmp_path):
    f = tmp_path / "bad.py"
    f.write_text("def mission(m):\n    m.teleport([0, 0, 0])\n")
    with pytest.raises(AttributeError, match="unknown step 'teleport'"):
        load_mission(f)


def test_environment_precedence_helper():
    cfg = with_environment(load_config(), wind=[1, 2, 3], gusts=0.5, altitude=800)
    assert cfg.environment.wind.steady == (1, 2, 3)
    assert cfg.environment.wind.gust_intensity == 0.5 and cfg.environment.ground_altitude == 800


# --- flying ------------------------------------------------------------------------------------

@pytest.mark.flight
@pytest.mark.parametrize("name", ["demo.yaml", "square.py", "windy_survey.yaml"])
def test_example_missions_complete_and_land_home(name):
    sim, runner, result = fly(load_mission(MISSIONS / name))
    assert result.outcome == "complete", runner.notes
    assert all(rec.outcome == "done" for rec in runner.records), runner.notes
    body = sim.world.drone.body
    assert body.on_ground and not body.crashed and not runner.fc.armed
    assert np.linalg.norm(sim.world.drone.state.position[:2]) < 1.0


@pytest.mark.flight
def test_goto_arrives_and_timeout_moves_on():
    mission = build(["arm", {"takeoff": {"altitude": 3}},
                     {"goto": {"position": [50, 0, 3], "speed": 2, "timeout": 2}},  # can't make it
                     {"goto": {"position": [2, 2, 4]}}])
    sim, runner, result = fly(mission)
    assert result.outcome == "complete"
    assert [r.outcome for r in runner.records] == ["done", "done", "timeout", "done"]
    assert any("timed out" in n for n in runner.notes)
    assert sim.world.drone.state.position == pytest.approx([2, 2, 4], abs=0.4)


@pytest.mark.flight
def test_flip_rotates_a_full_turn_and_recovers():
    mission = build(["arm", {"takeoff": {"altitude": 8}}, {"flip": {"axis": "pitch"}}, {"hover": {"duration": 1}}])
    cfg = flight_config()
    runner = MissionRunner(FlightController(firmware_params(cfg)), mission)
    sim = Simulation(cfg, runner, RigidBodyState())
    pitch_rate_integral, min_z = 0.0, np.inf
    while runner.status != "complete" and sim.time < 40:
        sim.run_for(0.002)
        if runner.current is not None and runner.current.kind == "flip":
            pitch_rate_integral += sim.world.drone.state.omega[1] * 0.002
            min_z = min(min_z, sim.world.drone.state.position[2])
    assert runner.status == "complete" and not sim.world.drone.body.crashed
    assert np.degrees(abs(pitch_rate_integral)) == pytest.approx(360, abs=30)
    assert min_z > 8 - 2.5


@pytest.mark.flight
def test_flip_too_low_is_skipped():
    _, runner, result = fly(build(["arm", {"takeoff": {"altitude": 2}}, "flip"]))
    assert result.outcome == "complete"
    assert any("flip skipped" in n for n in runner.notes)


@pytest.mark.flight
def test_motors_step_bypasses_the_flight_controller():
    mission = build(["arm", {"takeoff": {"altitude": 5}},
                     {"motors": {"cmd": [0.75, 0.75, 0.65, 0.65], "duration": 0.4}}, {"hover": {"duration": 2}}])
    cfg = flight_config()
    runner = MissionRunner(FlightController(firmware_params(cfg)), mission)
    sim = Simulation(cfg, runner, RigidBodyState())
    seen = []
    while runner.status != "complete" and sim.time < 30:
        sim.run_for(0.01)
        if runner.current is not None and runner.current.kind == "motors":
            seen.append(sim.motor_command.copy())
    assert seen and all(c == pytest.approx([0.75, 0.75, 0.65, 0.65]) for c in seen[1:])
    assert not sim.world.drone.body.crashed  # FC took back over afterwards


@pytest.mark.flight
def test_restart_mid_raw_step_clears_raw_output():
    mission = build(["arm", {"takeoff": {"altitude": 3}}, {"motors": {"cmd": [1, 1, 1, 1], "duration": 5}}])
    cfg = flight_config()
    runner = MissionRunner(FlightController(firmware_params(cfg)), mission)
    sim = Simulation(cfg, runner, RigidBodyState())
    while runner.current is None or runner.current.kind != "motors" or runner.step_time < 0.1:
        sim.run_for(0.01)
    sim.reset()
    sim.run_for(0.1)
    # The restarted mission re-arms (step 1) and idles on the ground - not the raw full throttle.
    assert sim.motor_command == pytest.approx(np.full(4, cfg.firmware.idle_command))


@pytest.mark.flight
def test_headless_cli_writes_telemetry(tmp_path):
    import main

    out = tmp_path / "t.csv"
    mission_file = tmp_path / "short.yaml"
    mission_file.write_text("steps: [arm, {takeoff: {altitude: 2}}, land, disarm]\n")
    assert main.main(["--mode", "mission", "--mission", str(mission_file), "--headless",
                      "--telemetry", str(out), "--wind", "1,0,0"]) == 0
    rows = list(csv.reader(open(out)))
    assert rows[0] == COLUMNS and len(rows) > 100
    z = [float(r[COLUMNS.index("z")]) for r in rows[1:]]
    assert max(z) == pytest.approx(2.0, abs=0.3)


def test_cli_reports_bad_mission(tmp_path, capsys):
    import main

    bad = tmp_path / "bad.yaml"
    bad.write_text("steps: [arm, fly_to_moon]\n")
    assert main.main(["--mode", "mission", "--mission", str(bad), "--headless"]) == 2
    assert "unknown step 'fly_to_moon'" in capsys.readouterr().out


def test_telemetry_without_flight_controller():
    from dronesim.sim import TimedCommandSequence

    sim = Simulation(load_config(), TimedCommandSequence([(1.0, [0.5] * 4)]), RigidBodyState(position=np.array([0, 0, 10.0])))
    rec = TelemetryRecorder(sim, rate_hz=10)
    for _ in range(50):
        sim.run_for(0.02)
        rec.maybe_record()
    assert len(rec.rows) == 10 and len(rec.rows[0]) == len(COLUMNS)
