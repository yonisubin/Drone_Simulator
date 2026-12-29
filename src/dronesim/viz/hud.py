"""On-screen readouts: flight data, environment, and per-motor command/RPM bars."""

from __future__ import annotations

import numpy as np
from ursina import Entity, Text, camera, color

from dronesim.math3d import quat_to_euler
from dronesim.sim import Simulation

BAR_WIDTH = 0.025
BAR_HEIGHT = 0.18
MOTOR_LABELS = ["M1", "M2", "M3", "M4"]


class MotorBars(Entity):
    """Vertical bar per motor: dim = commanded speed, bright = actual speed (shows spin-up lag)."""

    def __init__(self, count: int, names: list[str], **kwargs) -> None:
        super().__init__(parent=camera.ui, **kwargs)
        self.cmd_bars, self.rpm_bars, self.rpm_texts = [], [], []
        for i in range(count):
            x = i * (BAR_WIDTH + 0.03)
            Entity(parent=self, model="quad", origin=(-0.5, -0.5), position=(x, 0),
                   scale=(BAR_WIDTH, BAR_HEIGHT), color=color.rgba32(0, 0, 0, 120))
            self.cmd_bars.append(Entity(parent=self, model="quad", origin=(-0.5, -0.5),
                                        position=(x, 0, -0.01), scale=(BAR_WIDTH, 0),
                                        color=color.rgba32(255, 255, 255, 90)))
            self.rpm_bars.append(Entity(parent=self, model="quad", origin=(-0.5, -0.5),
                                        position=(x + BAR_WIDTH * 0.25, 0, -0.02),
                                        scale=(BAR_WIDTH * 0.5, 0), color=color.lime))
            Text(parent=self, text=names[i], position=(x - 0.003, -0.012), scale=0.8,
                 origin=(-0.5, 0.5))
            self.rpm_texts.append(Text(parent=self, text="", position=(x - 0.012, BAR_HEIGHT + 0.03),
                                       scale=0.7, origin=(-0.5, 0.5)))

    def sync(self, command: np.ndarray, omega: np.ndarray, omega_max: float, rpm: np.ndarray) -> None:
        for i in range(len(self.cmd_bars)):
            self.cmd_bars[i].scale_y = max(1e-4, BAR_HEIGHT * float(command[i]))
            frac = float(min(1.0, omega[i] / omega_max))
            self.rpm_bars[i].scale_y = max(1e-4, BAR_HEIGHT * frac)
            self.rpm_bars[i].color = color.lime if frac < 0.95 else color.orange
            self.rpm_texts[i].text = f"{rpm[i]:5.0f}"


class Backdrop(Entity):
    """Dark, see-through panel behind a text, so it can be read against a bright sky."""

    LINE, CHAR, PAD = 0.0245, 0.0151, 0.012  # sizes of the HUD font at scale 1, and the border

    def __init__(self, text: Text) -> None:
        super().__init__(parent=camera.ui, model="quad", color=color.rgba32(12, 18, 26, 105), z=0.1)
        self.target = text
        self.shown: str | None = None

    def sync(self) -> None:
        if self.target.text == self.shown:
            return
        self.shown = self.target.text
        lines = self.shown.split("\n") if self.shown else []
        self.enabled = bool(lines)
        if not lines:
            return
        size = self.target.scale_x
        width, height = max(map(len, lines)) * self.CHAR * size, len(lines) * self.LINE * size
        right, up = self.target.origin[:2]  # where in the text its position is: -0.5 = left or bottom edge
        self.scale = (width + 2 * self.PAD, height + 2 * self.PAD)
        self.position = (self.target.x - right * width, self.target.y - up * height, 0.1)


class Hud:
    def __init__(self, sim: Simulation, motor_names: list[str]) -> None:
        Text.default_font = "VeraMono.ttf"
        left = -0.5 * camera.aspect_ratio + 0.02
        self.flight = Text(parent=camera.ui, position=(left, 0.48), scale=0.9, origin=(-0.5, 0.5))
        self.status = Text(parent=camera.ui, position=(0, 0.47), scale=1.6, origin=(0, 0.5))
        self.help = Text(parent=camera.ui, position=(left, -0.48), scale=0.75, origin=(-0.5, -0.5),
                         color=color.light_gray)
        self.bars = MotorBars(len(motor_names), motor_names,
                              position=(0.5 * camera.aspect_ratio - 0.27, -0.42))
        self.backdrops = [Backdrop(self.flight), Backdrop(self.help)]
        self.sim = sim      # the drone being shown
        self.clock = sim    # whose time scale and pause state apply (the fleet, in fleet mode)
        self.mode_name = ""
        self.extra_lines: list[str] = []
        self.help_text = ""

    def sync(self, camera_mode: str) -> None:
        sim, world = self.sim, self.sim.world
        s = world.drone.state
        roll, pitch, yaw = np.degrees(quat_to_euler(s.quat))
        wind = world.wind
        wind_heading = (90 - np.degrees(np.arctan2(wind[1], wind[0]))) % 360  # compass, 0 = north
        h = s.position[2]
        lines = [
            f"t       {sim.time:7.2f} s   x{self.clock.time_scale:g}{'  PAUSED' if self.clock.paused else ''}",
            f"mode    {self.mode_name}",
            *self.extra_lines,
            "",
            f"height  {h:7.2f} m AGL",
            f"alt     {world.env.altitude(h):7.1f} m ASL",
            f"v_z     {s.velocity[2]:+7.2f} m/s",
            f"ground  {np.linalg.norm(s.velocity[:2]):7.2f} m/s",
            f"air     {world.airspeed:7.2f} m/s",
            f"roll    {roll:+7.1f} deg",
            f"pitch   {pitch:+7.1f} deg",
            f"yaw     {yaw:+7.1f} deg",
            "",
            f"wind    {np.linalg.norm(wind[:2]):5.1f} m/s from {(wind_heading + 180) % 360:03.0f} deg"
            if np.linalg.norm(wind[:2]) > 0.05 else "wind    calm",
            f"wind_z  {wind[2]:+5.1f} m/s",
            f"rho     {world.density:6.3f} kg/m3 ({world.density_ratio * 100:3.0f}%)",
            f"g       {world.gravity:6.3f} m/s2",
            f"hover   {world.hover_command() * 100:5.1f}% cmd",
            f"camera  {camera_mode}",
        ]
        battery = world.drone.battery
        if battery is not None:
            lines.insert(-1, f"battery {battery.voltage:5.2f} V {battery.charge * 100:4.0f}%  {battery.current:4.1f} A")
        health = world.drone.motors.health
        if (health < 1.0).any():
            lines.insert(-1, "faults  " + " ".join(f"M{i + 1} {h * 100:.0f}%" for i, h in enumerate(health) if h < 1.0))
        self.flight.text = "\n".join(lines)

        body = world.drone.body
        if body.crashed:
            self.status.text, self.status.color = "CRASHED  (Backspace to reset)", color.red
        elif body.on_ground:
            self.status.text, self.status.color = "LANDED", color.yellow
        else:
            self.status.text = ""
        self.help.text = self.help_text

        motors = world.drone.motors
        self.bars.sync(sim.motor_command, motors.omega, motors.cfg.omega_max, motors.rpm)
        for backdrop in self.backdrops:
            backdrop.sync()
