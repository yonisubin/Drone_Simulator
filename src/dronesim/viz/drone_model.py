"""3D model of the quadcopter, built from the same config geometry the physics uses."""

from __future__ import annotations

import numpy as np
from panda3d.core import Mat4
from ursina import Entity, Mesh, color

from dronesim.config import DroneConfig
from dronesim.math3d import quat_to_rotmat
from dronesim.viz.transforms import panda_matrix_rows, rot_z, to_ursina

# Real props spin at ~150 rev/s; scale it down so the spin is visible on screen.
VISUAL_SPIN_SCALE = 0.02

CCW_COLOR = color.rgb32(255, 150, 40)  # orange
CW_COLOR = color.rgb32(40, 200, 255)   # cyan


def set_local_transform(entity: Entity, rot=np.eye(3), translation=(0, 0, 0), scale=(1, 1, 1)) -> None:
    """Set an entity's transform relative to its parent, all in physics (FLU/ENU) coordinates."""
    entity.setMat(Mat4(*panda_matrix_rows(rot, translation, scale)))


def disc_mesh(radius: float, segments: int = 32) -> Mesh:
    """Flat disc in the physics x-y plane (horizontal), converted to Ursina coordinates."""
    angles = np.linspace(0, 2 * np.pi, segments, endpoint=False)
    verts = [to_ursina((0, 0, 0))] + [to_ursina((radius * np.cos(a), radius * np.sin(a), 0)) for a in angles]
    tris = []
    for i in range(segments):
        tris += [0, 1 + i, 1 + (i + 1) % segments]
    return Mesh(vertices=verts, triangles=tris)


class SimpleDroneModel(Entity):
    """The same airframe as one still mesh, for crowds: about 18 times fewer objects to draw and move."""

    def __init__(self, cfg: DroneConfig, body_color=color.dark_gray, **kwargs) -> None:
        arm, radius = cfg.frame.arm_length, cfg.aero.rotor_radius
        verts: list[tuple] = []
        tris: list[int] = []
        colors: list = []

        def add(points, triangles, part_color) -> None:
            tris.extend(len(verts) + k for k in triangles)
            verts.extend(to_ursina(p) for p in points)
            colors.extend([part_color] * len(points))

        def box(center, size, part_color, rot=np.eye(3)) -> None:
            corners = [np.array([x, y, z]) for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)]
            add([rot @ (c * size) + center for c in corners],
                [0, 1, 3, 0, 3, 2, 4, 6, 7, 4, 7, 5, 0, 4, 5, 0, 5, 1, 2, 3, 7, 2, 7, 6,
                 0, 2, 6, 0, 6, 4, 1, 5, 7, 1, 7, 3], part_color)

        box((0, 0, 0), (0.16, 0.10, 0.05), body_color)
        box((0.09, 0, 0), (0.03, 0.05, 0.03), color.red)
        for slot in cfg.motor.layout:
            a = np.radians(slot.angle_deg)
            hub = arm * np.array([np.cos(a), np.sin(a), 0.0])
            box(hub / 2, (arm, 0.02, 0.015), color.rgb32(200, 60, 60) if np.cos(a) > 0 else color.rgb32(80, 80, 90),
                rot_z(a))
            rim = np.linspace(0, 2 * np.pi, 12, endpoint=False)
            top = hub + [0, 0, 0.034]
            add([top, *(top + [radius * np.cos(r), radius * np.sin(r), 0] for r in rim)],
                [k for i in range(12) for k in (0, 1 + i, 1 + (i + 1) % 12)],
                CCW_COLOR if slot.spin == "ccw" else CW_COLOR)
        super().__init__(model=Mesh(vertices=verts, triangles=tris, colors=colors), double_sided=True, **kwargs)

    def sync(self, position, quat, motor_omega, omega_max: float, dt: float) -> None:
        set_local_transform(self, quat_to_rotmat(quat), position)


class DroneModel(Entity):
    def __init__(self, cfg: DroneConfig, body_color=color.dark_gray, **kwargs) -> None:
        super().__init__(**kwargs)
        arm = cfg.frame.arm_length
        angles = np.radians([slot.angle_deg for slot in cfg.motor.layout])
        self.spin_dirs = [1.0 if slot.spin == "ccw" else -1.0 for slot in cfg.motor.layout]
        self.prop_angles = np.zeros(len(angles))
        self.prop_radius = cfg.aero.rotor_radius

        body = Entity(parent=self, model="cube", color=body_color)
        set_local_transform(body, scale=(0.16, 0.10, 0.05))
        nose = Entity(parent=self, model="cube", color=color.red)  # marks the front (+x)
        set_local_transform(nose, translation=(0.09, 0, 0.0), scale=(0.03, 0.05, 0.03))

        self.blades: list[Entity] = []
        self.discs: list[Entity] = []
        for i, a in enumerate(angles):
            front = np.cos(a) > 0
            hub = arm * np.array([np.cos(a), np.sin(a), 0.0])
            arm_ent = Entity(parent=self, model="cube",
                             color=color.rgb32(200, 60, 60) if front else color.rgb32(80, 80, 90))
            set_local_transform(arm_ent, rot_z(a), hub / 2, scale=(arm, 0.02, 0.015))

            motor = Entity(parent=self, model="cube", color=color.black)
            set_local_transform(motor, translation=hub + [0, 0, 0.015], scale=(0.035, 0.035, 0.03))

            prop_color = CCW_COLOR if self.spin_dirs[i] > 0 else CW_COLOR
            disc = Entity(parent=self, model=disc_mesh(self.prop_radius), color=prop_color,
                          double_sided=True)
            set_local_transform(disc, translation=hub + [0, 0, 0.034])
            disc.alpha = 0.0
            self.discs.append(disc)

            blade = Entity(parent=self, model="cube", color=prop_color)
            blade.hub = hub + [0, 0, 0.035]
            set_local_transform(blade, translation=blade.hub, scale=(2 * self.prop_radius, 0.015, 0.004))
            self.blades.append(blade)

    def sync(self, position, quat, motor_omega, omega_max: float, dt: float) -> None:
        set_local_transform(self, quat_to_rotmat(quat), position)
        for i, blade in enumerate(self.blades):
            self.prop_angles[i] += self.spin_dirs[i] * motor_omega[i] * VISUAL_SPIN_SCALE * dt
            set_local_transform(blade, rot_z(self.prop_angles[i]), blade.hub,
                                scale=(2 * self.prop_radius, 0.015, 0.004))
            # Translucent "motion blur" disc that gets more visible as the rotor speeds up.
            self.discs[i].alpha = 0.45 * min(1.0, motor_omega[i] / omega_max)
