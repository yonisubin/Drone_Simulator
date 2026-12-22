"""Quadcopter geometry in the physics body frame (FLU, metres), shared by Panda3D and Blender.

Arm angles, spin directions and rotor size come from the simulator's config, like the project's own
viewer; colours follow it too (front arms and nose red, CCW rotors orange, CW rotors blue).
Every part is a flat-shaded triangle soup: (name, colour, rotor index or None, triangles[n, 3, 3]).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

CCW, CW = (1.0, 0.50, 0.13), (0.16, 0.68, 1.0)
DARK, MID, LIGHT = (0.10, 0.11, 0.13), (0.22, 0.24, 0.28), (0.72, 0.75, 0.80)
RED, GOLD, LENS = (0.86, 0.13, 0.12), (0.80, 0.60, 0.25), (0.03, 0.05, 0.10)


@dataclass
class Part:
    name: str
    color: tuple
    rotor: int | None      # moves with this rotor (geometry then centred on its hub)
    tris: np.ndarray


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def loft(rings) -> np.ndarray:
    """Close a stack of equal-length vertex rings (CCW seen from the last ring's side) into a solid."""
    rings = [np.asarray(r, float) for r in rings]
    out = []
    for a, b in zip(rings, rings[1:]):
        for i in range(len(a)):
            j = (i + 1) % len(a)
            out += [(a[i], a[j], b[j]), (a[i], b[j], b[i])]
    for ring, flip in ((rings[0], True), (rings[-1], False)):
        c = ring.mean(0)
        for i in range(len(ring)):
            j = (i + 1) % len(ring)
            out.append((c, ring[j], ring[i]) if flip else (c, ring[i], ring[j]))
    return np.array(out)


def round_rect(sx, sy, z, r=0.3, n=5):
    r *= min(sx, sy)
    pts = []
    for k, (cx, cy) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)]):
        for a in np.linspace(0, np.pi / 2, n) + k * np.pi / 2:
            pts.append((cx * (sx / 2 - r) + r * np.cos(a), cy * (sy / 2 - r) + r * np.sin(a), z))
    return np.array(pts)


def circle(r, z, n=24):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.column_stack([r * np.cos(a), r * np.sin(a), np.full(n, z)])


def cyl(profile, n=24, at=(0, 0, 0)):
    return loft([circle(r, z, n) for r, z in profile]) + np.asarray(at, float)


def box(size, at=(0, 0, 0), rot=np.eye(3)):
    sx, sy, sz = size
    b = min(size) * 0.2
    t = loft([round_rect(sx - b, sy - b, -sz / 2, 0.15, 2), round_rect(sx, sy, -sz / 2 + b / 2, 0.15, 2),
              round_rect(sx, sy, sz / 2 - b / 2, 0.15, 2), round_rect(sx - b, sy - b, sz / 2, 0.15, 2)])
    return t @ rot.T + np.asarray(at, float)


def blade(radius, spin):
    """One twisted, tapered blade from hub to tip along +x, cambered for its spin direction."""
    rings = []
    for f in np.linspace(0.08, 1.0, 14):
        chord = radius * (0.10 + 0.17 * np.sin(np.pi * min(1, f * 0.95 + 0.05)) ** 0.8) * (1 if f < 0.97 else 0.55)
        pitch = np.radians(26 - 17 * f) * spin
        th = 0.0016 + 0.002 * (1 - f)
        y = np.array([-0.5, -0.2, 0.2, 0.5, 0.2, -0.2]) * chord
        z = np.array([0, -0.4, -0.4, 0, 0.6, 0.6]) * th
        c, s = np.cos(pitch), np.sin(pitch)
        rings.append(np.column_stack([np.full(6, f * radius), y * c - z * s, y * s + z * c]))
    return loft(rings)


def build(cfg) -> tuple[list[Part], np.ndarray, np.ndarray]:
    """Returns (parts, rotor hub positions, spin signs)."""
    arm, radius, height = cfg.frame.arm_length, cfg.aero.rotor_radius, cfg.aero.rotor_height
    ang = np.radians([s.angle_deg for s in cfg.motor.layout])
    spin = np.array([1.0 if s.spin == "ccw" else -1.0 for s in cfg.motor.layout])
    hubs = np.column_stack([arm * np.cos(ang), arm * np.sin(ang), np.full(len(ang), height)])
    parts = [
        Part("belly", MID, None, loft([round_rect(0.13, 0.075, -0.022, .35), round_rect(0.165, 0.10, -0.010, .3),
                                       round_rect(0.17, 0.105, 0.008, .3)])),
        Part("canopy", DARK, None, loft([round_rect(0.17, 0.105, 0.008, .3), round_rect(0.155, 0.092, 0.024, .35),
                                         round_rect(0.10, 0.055, 0.036, .45)])),
        Part("nose", RED, None, box((0.030, 0.055, 0.020), (0.088, 0, 0.002))),
        Part("stripe", RED, None, box((0.055, 0.012, 0.004), (0.012, 0, 0.0365))),
        Part("camera", LENS, None, box((0.024, 0.028, 0.024), (0.080, 0, -0.022))),
        Part("battery", (0.16, 0.20, 0.30), None, box((0.10, 0.045, 0.020), (-0.012, 0, -0.030))),
        Part("tail", (0.25, 0.9, 0.45), None, box((0.006, 0.030, 0.006), (-0.086, 0, 0.0))),
    ]
    for side in (1, -1):
        parts.append(Part("skid", LIGHT, None, box((0.17, 0.007, 0.007), (0, side * 0.068, -0.062))))
        for x in (0.05, -0.05):
            parts.append(Part("leg", LIGHT, None, box((0.007, 0.007, 0.052), (x, side * 0.058, -0.037),
                                                      rot=np.array([[1, 0, 0], [0, .94, side * -.34], [0, side * .34, .94]]))))
    for i, a in enumerate(ang):
        front, xy = np.cos(a) > 0, np.append(hubs[i, :2], 0)
        t = loft([np.column_stack([np.full(8, x), w * np.cos(q), h * np.sin(q) + 0.002])
                  for x, w, h in ((0.05, 0.014, 0.009), (arm * 0.5, 0.010, 0.007), (arm, 0.009, 0.006))
                  for q in [np.linspace(0, 2 * np.pi, 8, endpoint=False)]])
        parts.append(Part("arm", RED if front else MID, None, t @ rot_z(a).T))
        parts.append(Part("mount", MID, None, cyl([(0.019, -0.008), (0.021, 0.006)], at=xy)))
        parts.append(Part("bell", LIGHT, None, cyl([(0.0175, 0.006), (0.0185, 0.010), (0.0185, 0.024),
                                                    (0.013, height - 0.005)], at=xy)))
        parts.append(Part("ring", GOLD, None, cyl([(0.0189, 0.013), (0.0189, 0.016)], at=xy)))
        col = CCW if spin[i] > 0 else CW
        b = blade(radius, spin[i])
        parts.append(Part("prop", col, i, np.concatenate([b, b @ rot_z(np.pi).T, cyl([(0.010, -.004), (0.010, .005), (0.004, .010)])])))
    return parts, hubs, spin
