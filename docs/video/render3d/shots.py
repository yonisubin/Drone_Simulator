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

FULL = (1920, 1080)
FRAMES = ("body_x", "body_y", "body_z", "world_x", "world_y", "world_z")


def wrap_time(tau):
    """0.2 s of the flip, stretched so that one recorded sample lasts about a second."""
    return min(max(0.0, tau - 0.5) * 0.024, 0.239)


def drop_time(tau):
    """Hold, drop in slow motion, hold."""
    return max(0.0, tau - 1.5) * 0.4


def crash_time(tau):
    return max(0.0, tau - 0.6) * 0.45


SHOTS |= {
    # 2 architecture
    "02_world": Shot("hover", beat("02", "two_worlds", "boundary", "truth", "sensors_side", "inputs_viewer"), orbit(2.0, az=-125, el=16, rate=1.2), size=(900, 720), fov=40),
    # 3 orientation (the poses are illustrations, not flights)
    "03_frames": Shot("pose_frames", beat("03", "two_frames"), orbit(2.7, az=-62, el=22, width=.01), size=HALF, fov=40, vectors=FRAMES),
    "03_matrix": Shot("pose_frames", beat("03", "matrix"), orbit(2.7, az=-62, el=22, width=.01), t0=18, size=HALF, fov=40, vectors=FRAMES),
    "03_euler": Shot("pose_euler", beat("03", "euler"), orbit(2.3, az=-62, el=20, width=.01), size=HALF, fov=40, vectors=("body_x", "body_y", "body_z")),
    "03_gimbal": Shot("pose_gimbal", beat("03", "gimbal"), orbit(2.3, az=-50, el=24, width=.01), size=HALF, fov=40, vectors=("body_x", "body_z")),
    "03_wrong": Shot("flip_euler", 11.0, orbit(1.9, az=-90, el=6, width=.01), speed=wrap_time, size=(960, 820), fov=40),
    "03_right": Shot("flip_quat", 11.0, orbit(1.9, az=-90, el=6, width=.01), speed=wrap_time, size=(960, 820), fov=40),
    "03_axis": Shot("pose_axis", beat("03", "axis_angle", "quaternion"), orbit(2.4, az=-62, el=18, width=.01), size=HALF, fov=40, vectors=("axis",)),
    # 4 rigid body
    "04_forces": Shot("wind_step", beat("04", "newton"), orbit(2.7, az=-90, el=4), t0=9, speed=0.5, size=HALF, fov=42, wind=True,
                      arrows=("sum", "weight", "drag"), arrow_scale=.065, drag_gain=12),
    "04_tumble": Shot("torque_free", beat("04", "tumble"), orbit(2.1, az=-62, el=16), speed=0.45, size=HALF, fov=40, ground=False, vectors=("omega", "momentum")),
    "04_touch": Shot("touch", beat("04", "ground"), orbit(2.2, az=-65, el=9, target=(0, 0, .15)), speed=drop_time, size=HALF, fov=40),
    "04_crash": Shot("crash", beat("04", "crash"), orbit(3.4, az=-160, el=9, target=(0, 0, .9)), speed=crash_time, size=HALF, fov=48, trail=.4),
    # 5 motors
    "05_command": Shot("climb", beat("05", "command"), orbit(1.5, az=-75, el=26), speed=0.1, size=HALF, fov=40, ground=False),
    "05_hover": Shot("hover", beat("05", "health"), orbit(2.0, az=-110, el=18, rate=1), size=HALF, fov=40, arrows=("thrust",), arrow_scale=.13),
    # 6 air
    "06_drag": Shot("wind_step", beat("06", "drag"), orbit(3.0, az=-90, el=5), t0=6, size=HALF, fov=42, wind=True, arrows=("drag",), arrow_scale=.065, drag_gain=16),
    "06_fall": Shot("free_fall", beat("06", "terminal"), orbit(2.6, az=-70, el=12, width=.05), speed=1.1, size=(760, 1080), fov=32, ground=False, air=True),
    "06_lean": Shot("wind_step", beat("06", "lean"), orbit(2.7, az=-90, el=4), t0=14, speed=0.7, size=HALF, fov=42, wind=True,
                    arrows=("sum", "weight", "drag"), arrow_scale=.065, drag_gain=12),
    "06_low": Shot("low_hover", beat("06", "ground_effect"), orbit(2.6, az=-70, el=7, target=(0, 0, .75)), t0=1.5, speed=0.45, size=HALF, fov=46),
    # 7 sensors
    "07_drone": Shot("hover", beat("07", "cross"), orbit(1.7, az=-120, el=18, rate=1.5), t0=2, size=HALF, fov=40),
}


def lie_time(tau):
    """Hover until the voice gives the command, then slow motion."""
    return min(max(0.0, tau - 4.5) * 0.15, 1.5)


SHOTS |= {
    # 8 estimation: the ghost is the firmware's estimate
    "08_goal": Shot("hover", beat("08", "goal"), orbit(1.6, az=-115, el=16, rate=1.5), size=HALF, fov=42, ghost="est"),
    "08_naive": Shot("roll_naive", beat("08", "lie"), orbit(2.0, az=180, el=5, width=.3), speed=lie_time, size=HALF, fov=42, ghost="est"),
    "08_fixed": Shot("roll_fixed", 11.0, orbit(2.0, az=180, el=5, width=.3), speed=lambda tau: min(tau * .19, 1.5), size=HALF, fov=42, ghost="est"),
    # 9 control
    "09_roll": Shot("roll_fixed", beat("09", "roll_step"), orbit(2.0, az=180, el=5, width=.3), speed=lambda tau: min(tau * .12, 1.5), size=HALF, fov=42),
    "09_wind": Shot("wind_step", beat("09", "wind_step"), orbit(2.7, az=-90, el=6, target=(.1, 0, 5)), t0=1.0, speed=.8, size=HALF, fov=42, wind=True),
    "09_circle": Shot("circle_noff", beat("09", "circle_problem"), orbit(13.5, az=-90, el=42, target=(0, 0, 4.4)), t0=.2, speed=.62, size=HALF, fov=52, trail=14),
    # 10 mixer
    "10_knock": Shot("knock", beat("10", "knock"), orbit(2.9, az=-70, el=14, width=.9), t0=.2, speed=.4, size=HALF, fov=46, arrows=("thrust",), arrow_scale=.11),
}

FLIP = 28.65                                       # flight time at which the demo mission starts its flip
SHOTS |= {
    # 11 flying it
    "11_mission": Shot("demo", beat("11", "mission_fly"), orbit(8.5, az=-70, el=20, rate=1.5, offset=(0, 0, .3), width=.8), t0=.8, speed=28.0 / beat("11", "mission_fly"),
                       fov=44, trail=14, wind=True),
    "11_flip_slow": Shot("demo", beat("11", "flip_intro"), orbit(2.5, az=-97, el=6, width=.3), t0=FLIP - .1, speed=1.05 / beat("11", "flip_intro"), size=HALF, fov=46,
                         arrows=("thrust",), arrow_scale=.09),
    "11_land": Shot("demo", beat("11", "mission_end"), orbit(4.6, az=-75, el=13, rate=2, width=.6), t0=34.0, speed=8.4 / beat("11", "mission_end"), fov=44, trail=6, wind=True),
    # 12 evidence
    "12_hover": Shot("hover", beat("12", "hover"), orbit(1.8, az=-60, el=15, rate=1.5), t0=4, size=HALF, fov=40),
    "12_fault": Shot("weak_new", beat("12", "fault"), orbit(2.4, az=-125, el=14, width=.8), t0=.2, speed=12.6 / beat("12", "fault"), size=HALF, fov=44, arrows=("thrust",), arrow_scale=.11),
    "12_close": Shot("circle_ff", beat("12", "close"), orbit(7.0, az=-60, el=16, rate=3, width=.8, zoom=.75), speed=12.4 / beat("12", "close"), fov=44, trail=10),
}
