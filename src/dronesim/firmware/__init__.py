"""The flight-controller firmware. It is written in C++ (folder `firmware/` of the repository, bound in
`bindings.cpp`); `params.py` turns the drone config into its parameters."""

try:
    from dronesim.firmware._core import (
        Avoider,
        Estimate,
        Estimator,
        FlightController,
        Mixer,
        Pid,
        PidGains,
        Setpoint,
    )
except ModuleNotFoundError as e:
    raise ModuleNotFoundError("the C++ firmware has not been built for this Python: run `pip install -e .` in the "
                              "project folder (it needs a C++ compiler, see README.md)", name=e.name) from None

from dronesim.firmware.params import AirframeParams, FirmwareParams, firmware_params

__all__ = ["AirframeParams", "Avoider", "Estimate", "Estimator", "FirmwareParams", "FlightController", "Mixer",
           "Pid", "PidGains", "Setpoint", "firmware_params"]
