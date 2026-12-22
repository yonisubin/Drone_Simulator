"""Every Panda3D shot in the video. Names start with the chapter number they belong to."""

import numpy as np

from common import load_timing
from render3d.panda import Flight, Shot, orbit, watch

T = {}


def beat(chapter: str, *ids: str) -> float:
    """Total narrated length of one or more consecutive beats, plus a little slack."""
    if chapter not in T:
        T[chapter] = load_timing(chapter)["beats"]
    return sum(T[chapter][i]["duration"] for i in ids) + 0.2


# Chapter 1: hover until the voice says "leave them alone", then the tumble in slow motion.
TUMBLE_SLOW = 0.45
TUMBLE_START = beat("01", "unstable") - 1.2


def tumble_time(tau):
    return 2.0 * tau / TUMBLE_START if tau < TUMBLE_START else 2.0 + TUMBLE_SLOW * (tau - TUMBLE_START)


def fall_loop(tau):
    """The same tumble, real time, for the graph: one second of imbalance, then hold the frame."""
    return 2.0 + min(max(0.0, tau - 1.0) * 0.2, 1.0)


HALF = (1200, 1080)  # right-hand panel; text goes to its left

SHOTS = {
    "00_bars": Shot("demo", beat("00", "four_numbers"), orbit(2.3, az=-120, el=14, rate=2.5), t0=17.0, size=HALF, fov=40, wind=True),
    "00_mission": Shot("demo", beat("00", "project", "roadmap"), orbit(7.5, az=-65, el=17, rate=1.2, offset=(0, 0, 0.5), width=1.5), t0=1.5, speed=1.3,
                       fov=42, trail=14),
    "01_top": Shot("raw_tumble", beat("01", "parts", "reaction"), orbit(2.0, az=-90, el=89.9, width=2), speed=0.04, size=(1100, 1000), fov=32, ground=False),
    "01_climb": Shot("climb", beat("01", "climb"), orbit(3.3, az=-75, el=8, width=0.9), size=HALF, fov=42, arrows=("thrust",), arrow_scale=.13),
    "01_roll": Shot("roll", beat("01", "roll"), orbit(2.4, az=180, el=9, width=1.5), speed=0.2, size=HALF, fov=42, arrows=("thrust",), gain=6, arrow_scale=.13),
    "01_pitch": Shot("pitch", beat("01", "pitch"), orbit(2.4, az=-90, el=9, width=1.5), speed=0.22, size=HALF, fov=42, arrows=("thrust",), gain=6, arrow_scale=.13),
    "01_yaw": Shot("yaw", beat("01", "yaw"), orbit(2.4, az=-140, el=32), speed=0.3, size=HALF, fov=42, arrows=("thrust",), gain=2, arrow_scale=.13),
    "01_under": Shot("tilt", beat("01", "underactuated"), orbit(2.9, az=-90, el=3), t0=0.85, speed=0.08, size=HALF, fov=42,
                     arrows=("sum", "weight"), arrow_scale=.07),
    "01_tumble": Shot("raw_tumble", beat("01", "unstable", "tumble"), orbit(3.6, az=180, el=22, offset=(0, 0.7, 0), width=0.4), speed=tumble_time, fov=48,
                      arrows=("thrust",), arrow_scale=.13, trail=1.5),
    "01_fall": Shot("raw_tumble", beat("01", "verdict"), orbit(2.6, az=180, el=6), speed=fall_loop, size=(900, 1080), fov=36, arrows=("sum",), arrow_scale=.07),
}
