"""LiPo battery pack: state of charge, open-circuit voltage, and sag under load.

Electrical power drawn = rotor mechanical power (sum of Q * omega) / efficiency. The terminal
voltage V = OCV(charge) - I * R limits motor speed: a motor's top speed scales with V / V_full,
so as the pack drains (and under heavy load) the same command gives less thrust - the
flight controller has to command more to hover, until it runs out of headroom.
"""

from __future__ import annotations

import numpy as np

from dronesim.config import BatteryConfig


class Battery:
    def __init__(self, cfg: BatteryConfig) -> None:
        self.cfg = cfg
        self.full_voltage = cfg.cells * cfg.cell_full_v
        self.capacity_coulomb = cfg.capacity_mah * 3.6  # mAh -> C
        self.reset()

    def reset(self, charge: float = 1.0) -> None:
        self.charge = float(charge)       # state of charge, 0..1
        self.current = 0.0                # A
        self.voltage = self.open_circuit_voltage()

    def open_circuit_voltage(self) -> float:
        c = self.cfg
        return c.cells * (c.cell_empty_v + (c.cell_full_v - c.cell_empty_v) * self.charge)

    def step(self, dt: float, mechanical_power: float) -> None:
        ocv = self.open_circuit_voltage()
        power = max(0.0, mechanical_power) / self.cfg.efficiency
        r = self.cfg.internal_resistance
        # Solve P = V * I with V = OCV - I R  ->  R I^2 - OCV I + P = 0 (smaller root).
        disc = ocv * ocv - 4.0 * r * power
        self.current = (ocv - np.sqrt(disc)) / (2.0 * r) if disc > 0 else ocv / (2.0 * r)
        self.voltage = ocv - self.current * r
        self.charge = max(0.0, self.charge - self.current * dt / self.capacity_coulomb)

    @property
    def speed_factor(self) -> float:
        """Fraction of the rated top motor speed available at the present voltage."""
        return float(np.clip(self.voltage / self.full_voltage, 0.0, 1.0))
