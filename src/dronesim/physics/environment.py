"""The world around the drone: atmosphere, gravity, wind and aerodynamic drag.

- Atmosphere: International Standard Atmosphere (troposphere + lower stratosphere). Air gets
  thinner with altitude, which weakens both rotor thrust and drag.
- Gravity: constant, or optionally inverse-square with altitude.
- Wind: steady wind with a power-law height profile (shear) plus turbulent gusts modelled as
  an Ornstein-Uhlenbeck process (exponentially-correlated noise with a fixed std dev).
- Drag: quadratic in airspeed (velocity relative to the moving air), plus rotational damping.
"""

from __future__ import annotations

import numpy as np

from dronesim.config import AeroConfig, EnvironmentConfig

# ISA standard-atmosphere constants.
SEA_LEVEL_TEMPERATURE = 288.15     # K
SEA_LEVEL_PRESSURE = 101325.0      # Pa
SEA_LEVEL_DENSITY = 1.225          # kg/m^3
LAPSE_RATE = 0.0065                # K/m, troposphere
TROPOPAUSE_ALTITUDE = 11000.0      # m
GAS_CONSTANT_AIR = 287.05287       # J/(kg*K)
ISA_GRAVITY = 9.80665              # m/s^2, used only inside the pressure formula
EARTH_RADIUS = 6371000.0           # m

_TROPO_EXPONENT = ISA_GRAVITY / (GAS_CONSTANT_AIR * LAPSE_RATE)


def isa_temperature(altitude: float, temperature_offset: float = 0.0) -> float:
    h = min(altitude, TROPOPAUSE_ALTITUDE)
    return SEA_LEVEL_TEMPERATURE - LAPSE_RATE * h + temperature_offset


def isa_pressure(altitude: float) -> float:
    h = min(altitude, TROPOPAUSE_ALTITUDE)
    p = SEA_LEVEL_PRESSURE * (1.0 - LAPSE_RATE * h / SEA_LEVEL_TEMPERATURE) ** _TROPO_EXPONENT
    if altitude > TROPOPAUSE_ALTITUDE:  # isothermal layer above 11 km
        t = isa_temperature(TROPOPAUSE_ALTITUDE)
        p *= np.exp(-ISA_GRAVITY * (altitude - TROPOPAUSE_ALTITUDE) / (GAS_CONSTANT_AIR * t))
    return float(p)


def isa_density(altitude: float, temperature_offset: float = 0.0) -> float:
    return isa_pressure(altitude) / (GAS_CONSTANT_AIR * isa_temperature(altitude, temperature_offset))


class Wind:
    """Wind velocity field (world frame) as a function of height above ground and time."""

    def __init__(self, cfg, seed: int) -> None:
        self.steady = np.array(cfg.steady, dtype=float)
        self.gust_intensity = cfg.gust_intensity
        self.gust_vertical_ratio = cfg.gust_vertical_ratio
        self.gust_timescale = cfg.gust_timescale
        self.shear_exponent = cfg.shear_exponent
        self.reference_height = cfg.reference_height
        self.seed = seed
        self.reset()

    def reset(self) -> None:
        """Start the gusts over, so a restarted flight meets the same air. Keeps live-tuned settings."""
        self.rng = np.random.default_rng(self.seed)
        self.gust = np.zeros(3)

    def update(self, dt: float) -> None:
        """Advance the gust process by dt (exact OU discretisation, stationary std = intensity)."""
        sigma = self.gust_intensity * np.array([1.0, 1.0, self.gust_vertical_ratio])
        decay = np.exp(-dt / self.gust_timescale)
        self.gust = self.gust * decay + sigma * np.sqrt(1.0 - decay**2) * self.rng.standard_normal(3)

    def shear_factor(self, height: float) -> float:
        if self.shear_exponent == 0.0:
            return 1.0
        # Clamp near the ground so the profile doesn't collapse to exactly zero.
        return (max(height, 0.5) / self.reference_height) ** self.shear_exponent

    def velocity(self, height: float) -> np.ndarray:
        return self.steady * self.shear_factor(height) + self.gust


class Environment:
    def __init__(self, cfg: EnvironmentConfig, aero: AeroConfig, gravity: float,
                 seed: int | None = None) -> None:
        self.cfg = cfg
        self.aero = aero
        self.sea_level_gravity = gravity
        self.ground_altitude = cfg.ground_altitude
        self.temperature_offset = cfg.temperature_offset
        self.wind = Wind(cfg.wind, cfg.wind.seed if seed is None else seed)

    def altitude(self, height_above_ground: float) -> float:
        return self.ground_altitude + height_above_ground

    def density(self, height_above_ground: float) -> float:
        return isa_density(self.altitude(height_above_ground), self.temperature_offset)

    def density_ratio(self, height_above_ground: float) -> float:
        return self.density(height_above_ground) / SEA_LEVEL_DENSITY

    def gravity(self, height_above_ground: float) -> float:
        if not self.cfg.gravity_varies_with_altitude:
            return self.sea_level_gravity
        r = EARTH_RADIUS / (EARTH_RADIUS + self.altitude(height_above_ground))
        return self.sea_level_gravity * r * r

    def drag_force(self, velocity: np.ndarray, wind: np.ndarray, density: float) -> np.ndarray:
        """Quadratic drag on the airframe, world frame: -0.5 * rho * Cd * A * |v_rel| * v_rel."""
        v_rel = velocity - wind
        return -0.5 * density * self.aero.drag_coefficient * self.aero.reference_area \
            * np.linalg.norm(v_rel) * v_rel

    def damping_torque(self, omega_body: np.ndarray, density_ratio: float) -> np.ndarray:
        return -self.aero.rotational_damping * density_ratio * omega_body
