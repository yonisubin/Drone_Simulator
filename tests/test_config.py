import pytest
import yaml

import main
from dronesim.config import load_config


def test_default_config_loads():
    cfg = load_config()
    assert cfg.frame.mass > 0
    assert len(cfg.motor.layout) == 4
    assert cfg.sim.dt == pytest.approx(1.0 / cfg.sim.physics_hz)


def test_default_motors_can_lift_drone():
    cfg = load_config()
    max_thrust = len(cfg.motor.layout) * cfg.motor.k_thrust * cfg.motor.omega_max**2
    assert max_thrust > cfg.frame.mass * cfg.sim.gravity * 1.5


def test_default_layout_is_yaw_balanced():
    spins = [m.spin for m in load_config().motor.layout]
    assert spins.count("cw") == spins.count("ccw")


@pytest.mark.parametrize("section, key, value, message", [
    ("motor", "layout", [{"angle_deg": 60 * k, "spin": "cw"} for k in range(6)], "4 motors"),  # recordings hold 4
    ("sim", "firmware_hz", 0, "at least 1"),
    ("ground", "colour", 1, "unknown"),
    ("frame", "mass", [1], "float"),
])
def test_a_bad_config_file_exits_with_an_error(tmp_path, capsys, section, key, value, message):
    raw = yaml.safe_load(main.DEFAULT_CONFIG_PATH.read_text(encoding="utf-8"))
    raw[section][key] = value
    f = tmp_path / "drone.yaml"
    f.write_text(yaml.safe_dump(raw))
    assert main.main(["--mode", "mission", "--headless", "--mission", "missions/demo.yaml", "--config", str(f)]) == 2
    assert message in capsys.readouterr().out
