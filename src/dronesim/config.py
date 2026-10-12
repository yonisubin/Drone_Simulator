"""Load drone/sim parameters from YAML into typed, immutable dataclasses."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import yaml

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parents[2] / "config" / "drone_default.yaml"


@dataclass(frozen=True)
class FrameConfig:
    mass: float
    arm_length: float
    inertia: tuple[float, float, float]


@dataclass(frozen=True)
class MotorSlot:
    angle_deg: float
    spin: str  # "cw" or "ccw", viewed from above

    def __post_init__(self) -> None:
        if self.spin not in ("cw", "ccw"):
            raise ValueError(f"motor spin must be 'cw' or 'ccw', got {self.spin!r}")

    @property
    def position_label(self) -> str:
        """'FR', 'RL', ... from the arm angle (FLU body frame: +x front, +y left)."""
        rad = math.radians(self.angle_deg)
        fore_aft = "F" if math.cos(rad) > 1e-9 else "R" if math.cos(rad) < -1e-9 else ""
        side = "L" if math.sin(rad) > 1e-9 else "R" if math.sin(rad) < -1e-9 else ""
        return fore_aft + side


@dataclass(frozen=True)
class MotorConfig:
    omega_max: float
    time_constant: float
    k_thrust: float
    k_torque: float
    layout: tuple[MotorSlot, ...]


@dataclass(frozen=True)
class AeroConfig:
    drag_coefficient: float
    reference_area: float
    rotational_damping: float


@dataclass(frozen=True)
class GroundConfig:
    friction: float
    angular_damping: float
    crash_speed: float
    crash_tilt_deg: float


@dataclass(frozen=True)
class WindConfig:
    steady: tuple[float, float, float]
    gust_intensity: float
    gust_vertical_ratio: float
    gust_timescale: float
    shear_exponent: float
    reference_height: float
    seed: int


@dataclass(frozen=True)
class EnvironmentConfig:
    ground_altitude: float
    temperature_offset: float
    gravity_varies_with_altitude: bool
    wind: WindConfig


@dataclass(frozen=True)
class SimConfig:
    physics_hz: int
    firmware_hz: int
    gravity: float

    def __post_init__(self) -> None:
        if self.physics_hz % self.firmware_hz != 0:
            raise ValueError("firmware_hz must evenly divide physics_hz")

    @property
    def dt(self) -> float:
        return 1.0 / self.physics_hz

    @property
    def firmware_divider(self) -> int:
        return self.physics_hz // self.firmware_hz


@dataclass(frozen=True)
class DroneConfig:
    frame: FrameConfig
    motor: MotorConfig
    aero: AeroConfig
    ground: GroundConfig
    environment: EnvironmentConfig
    sim: SimConfig


def load_config(path: str | Path = DEFAULT_CONFIG_PATH) -> DroneConfig:
    with open(path, encoding="utf-8") as f:
        raw = yaml.safe_load(f)

    frame = raw["frame"]
    motor = raw["motor"]
    env = raw["environment"]
    wind = env["wind"]
    return DroneConfig(
        frame=FrameConfig(
            mass=float(frame["mass"]),
            arm_length=float(frame["arm_length"]),
            inertia=tuple(float(v) for v in frame["inertia"]),
        ),
        motor=MotorConfig(
            omega_max=float(motor["omega_max"]),
            time_constant=float(motor["time_constant"]),
            k_thrust=float(motor["k_thrust"]),
            k_torque=float(motor["k_torque"]),
            layout=tuple(MotorSlot(float(m["angle_deg"]), m["spin"]) for m in motor["layout"]),
        ),
        aero=AeroConfig(**{k: float(v) for k, v in raw["aero"].items()}),
        ground=GroundConfig(**{k: float(v) for k, v in raw["ground"].items()}),
        environment=EnvironmentConfig(
            ground_altitude=float(env["ground_altitude"]),
            temperature_offset=float(env["temperature_offset"]),
            gravity_varies_with_altitude=bool(env["gravity_varies_with_altitude"]),
            wind=WindConfig(
                steady=tuple(float(v) for v in wind["steady"]),
                gust_intensity=float(wind["gust_intensity"]),
                gust_vertical_ratio=float(wind["gust_vertical_ratio"]),
                gust_timescale=float(wind["gust_timescale"]),
                shear_exponent=float(wind["shear_exponent"]),
                reference_height=float(wind["reference_height"]),
                seed=int(wind["seed"]),
            ),
        ),
        sim=SimConfig(
            physics_hz=int(raw["sim"]["physics_hz"]),
            firmware_hz=int(raw["sim"]["firmware_hz"]),
            gravity=float(raw["sim"]["gravity"]),
        ),
    )
