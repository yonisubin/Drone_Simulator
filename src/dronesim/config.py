"""Load drone/sim parameters from YAML into typed, immutable dataclasses."""

from __future__ import annotations

import math
import typing
from dataclasses import dataclass, fields, is_dataclass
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
    ground_effect: bool
    rotor_radius: float
    rotor_height: float
    ground_effect_max: float


@dataclass(frozen=True)
class BatteryConfig:
    enabled: bool
    cells: int
    capacity_mah: float
    cell_full_v: float
    cell_empty_v: float
    internal_resistance: float
    efficiency: float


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
class SensorConfig:
    seed: int
    gyro_noise: float
    gyro_bias: float
    accel_noise: float
    accel_bias: float
    baro_rate_hz: float
    baro_noise: float
    mag_rate_hz: float
    mag_noise: float
    gps_rate_hz: float
    gps_position_noise: float
    gps_velocity_noise: float


@dataclass(frozen=True)
class PidGains:
    kp: float
    ki: float
    kd: float
    i_limit: float


@dataclass(frozen=True)
class RatePidConfig:
    roll: PidGains
    pitch: PidGains
    yaw: PidGains


@dataclass(frozen=True)
class AxisPairPid:
    xy: PidGains
    z: PidGains


@dataclass(frozen=True)
class AxisPairGain:
    xy: float
    z: float


@dataclass(frozen=True)
class LimitsConfig:
    max_tilt_deg: float
    max_rate_deg: float
    max_yaw_rate_deg: float
    max_speed: float
    max_climb_rate: float
    max_descent_rate: float
    max_accel: float


@dataclass(frozen=True)
class EstimatorConfig:
    attitude_kp: float
    attitude_ki: float
    heading_kp: float
    accel_gate: float
    accel_process_noise: float
    accel_bias_process_noise: float
    baro_noise: float
    gps_position_noise: float
    gps_velocity_noise: float


@dataclass(frozen=True)
class FirmwareConfig:
    idle_command: float
    limits: LimitsConfig
    rate_pid: RatePidConfig
    angle_p: tuple[float, float, float]
    velocity_pid: AxisPairPid
    position_p: AxisPairGain
    d_filter_hz: float
    estimator: EstimatorConfig


@dataclass(frozen=True)
class DroneConfig:
    frame: FrameConfig
    motor: MotorConfig
    aero: AeroConfig
    battery: BatteryConfig
    ground: GroundConfig
    environment: EnvironmentConfig
    sensors: SensorConfig
    firmware: FirmwareConfig
    sim: SimConfig


def _build(cls, data):
    """Recursively build a (frozen) dataclass from a YAML dict, casting leaves to the annotated type."""
    hints = typing.get_type_hints(cls)
    missing = {f.name for f in fields(cls)} - set(data)
    unknown = set(data) - {f.name for f in fields(cls)}
    if missing or unknown:
        raise ValueError(f"{cls.__name__}: missing {sorted(missing)}, unknown {sorted(unknown)}")
    kwargs = {}
    for f in fields(cls):
        t, v = hints[f.name], data[f.name]
        if is_dataclass(t):
            kwargs[f.name] = _build(t, v)
        elif typing.get_origin(t) is tuple:
            item = typing.get_args(t)[0]
            kwargs[f.name] = tuple(_build(item, x) if is_dataclass(item) else item(x) for x in v)
        else:
            kwargs[f.name] = t(v)
    return cls(**kwargs)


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
        aero=_build(AeroConfig, raw["aero"]),
        battery=_build(BatteryConfig, raw["battery"]),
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
        sensors=_build(SensorConfig, raw["sensors"]),
        firmware=_build(FirmwareConfig, raw["firmware"]),
        sim=SimConfig(
            physics_hz=int(raw["sim"]["physics_hz"]),
            firmware_hz=int(raw["sim"]["firmware_hz"]),
            gravity=float(raw["sim"]["gravity"]),
        ),
    )


def config_from_dict(data: dict) -> DroneConfig:
    """The reverse of `dataclasses.asdict`, also after a trip through JSON."""
    return _build(DroneConfig, data)


def with_environment(cfg: DroneConfig, wind=None, gusts: float | None = None,
                     altitude: float | None = None) -> DroneConfig:
    """Copy of cfg with steady wind [e, n, u] (m/s), gust intensity (m/s) and/or ground altitude (m)."""
    from dataclasses import replace

    env, w = cfg.environment, cfg.environment.wind
    if wind is not None:
        if len(wind) != 3:
            raise ValueError("wind must be [east, north, up] in m/s")
        w = replace(w, steady=tuple(float(v) for v in wind))
    if gusts is not None:
        w = replace(w, gust_intensity=float(gusts))
    if altitude is not None:
        env = replace(env, ground_altitude=float(altitude))
    return replace(cfg, environment=replace(env, wind=w))
