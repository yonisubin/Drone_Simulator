"""The viewer needs a window, so it isn't exercised here; just make sure it imports and that the
pieces that don't need a window behave."""

import importlib

import pytest

from dronesim.config import load_config
from dronesim.control.keyboard import RawKeyboardControl
from dronesim.control.manual import ManualPilot
from dronesim.firmware.flight_controller import FlightController
from dronesim.firmware.params import firmware_params


@pytest.mark.parametrize("module", ["dronesim.viz.app", "dronesim.viz.hud", "dronesim.viz.drone_model",
                                    "dronesim.viz.fleet_app", "dronesim.viz.setup_screen"])
def test_viz_modules_import(module):
    importlib.import_module(module)


def test_key_script_parsing_and_timing():
    from dronesim.viz.app import KeyScript

    ks = KeyScript("2:-space 0.5:x 1:+space 1:h")
    assert ks.due(0.4) == []
    assert ks.due(0.5) == ["x"]
    assert ks.due(1.0) == ["h"] and ks.held == {"space"}
    assert ks.due(5.0) == [] and ks.held == set()


def test_keyboard_control_satisfies_pilot_ui():
    from dronesim.viz.app import PassivePilotUI, PilotUI

    manual = ManualPilot(FlightController(firmware_params(load_config())), ["FR", "RL", "FL", "RR"])
    for pilot in (RawKeyboardControl(["FR", "RL", "FL", "RR"]), PassivePilotUI("demo"), manual):
        for name in PilotUI.__annotations__ | {k: None for k in vars(PilotUI) if not k.startswith("_")}:
            assert hasattr(pilot, name), f"{type(pilot).__name__} lacks {name}"
