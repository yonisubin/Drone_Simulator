"""The landscape: a flat meadow to fly over, hills and mountains around it, trees, grass and sky.

It is scenery only. The physics ground is the plane z = 0, so the land is exactly flat and free of
trees wherever drones are expected (`clear_radius`), and everything else starts beyond that.

All of it is generated from a fixed seed. Sunlight and haze are baked into vertex colours, so no
shaders are needed and it draws fast on weak graphics. Positions here are physics coordinates
(ENU metres); they are converted when a mesh is made.
"""

from __future__ import annotations

from array import array

import numpy as np
from PIL import Image
from ursina import Entity, Mesh, Texture, camera

SEED = 7
FLAT_MARGIN = 120.0        # m of flat ground beyond the clear area before the hills start
EDGE = 7000.0              # m, radius of the whole landscape
SUN = np.array([-0.45, -0.55, 0.70]) / np.linalg.norm([-0.45, -0.55, 0.70])  # towards the sun
HAZE = np.array([0.76, 0.84, 0.91])      # what distant land and the horizon fade to
HAZE_DISTANCE = 2600.0     # m at which land is about 63 % haze
GROUND_TILE = 5.0          # m covered by one copy of the ground texture
TREES = 1300
DETAIL_DISTANCE = 110.0    # m beyond the clear area where trees get fewer faces
TUFTS = 9000
TUFT_RADIUS = 70.0         # m; grass blades further out would be too small to see
GRID_SPACING = 2.0         # m


# --- noise ---------------------------------------------------------------------------------------

def value_noise(x: np.ndarray, y: np.ndarray, seed: int) -> np.ndarray:
    """Smooth random values in 0..1 with a feature size of about 1."""
    table = np.random.default_rng(seed).random((256, 256))
    xi, yi = np.floor(x).astype(int), np.floor(y).astype(int)
    fx, fy = x - xi, y - yi
    fx, fy = fx * fx * (3 - 2 * fx), fy * fy * (3 - 2 * fy)

    def at(i, j):
        return table[(xi + i) % 256, (yi + j) % 256]

    return ((at(0, 0) * (1 - fx) + at(1, 0) * fx) * (1 - fy) + (at(0, 1) * (1 - fx) + at(1, 1) * fx) * fy)


def fractal_noise(x, y, octaves: int, seed: int) -> np.ndarray:
    """Noise with detail at `octaves` scales, 0..1."""
    total = np.zeros(np.broadcast(x, y).shape)
    for k in range(octaves):
        total += value_noise(np.asarray(x) * 2.0**k + 17 * k, np.asarray(y) * 2.0**k, seed + k) * 0.5**k
    return total / (2.0 - 2.0 ** (1 - octaves))


def smoothstep(x, low, high) -> np.ndarray:
    t = np.clip((np.asarray(x) - low) / (high - low), 0.0, 1.0)
    return t * t * (3 - 2 * t)


# --- land ----------------------------------------------------------------------------------------

def land_height(x, y, center, clear_radius: float) -> np.ndarray:
    """Height of the scenery, m. Exactly 0 within `clear_radius` + FLAT_MARGIN of the centre."""
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    r = np.hypot(x - center[0], y - center[1])
    start = clear_radius + FLAT_MARGIN
    hills = 70.0 * fractal_noise(x / 420, y / 420, 5, SEED) ** 1.5
    ridges = 1.0 - np.abs(2.0 * fractal_noise(x / 1500, y / 1500, 6, SEED + 20) - 1.0)
    mountains = 480.0 * ridges**2.5
    return hills * smoothstep(r, start, start + 500) + mountains * smoothstep(r, start + 900, start + 5200)


def haze(colors: np.ndarray, distance: np.ndarray) -> np.ndarray:
    amount = (1.0 - np.exp(-((distance / HAZE_DISTANCE) ** 1.3)))[..., None]
    return colors * (1 - amount) + HAZE * amount


def land_colors(x, y, z, normals, distance) -> np.ndarray:
    """Grass that varies in patches, rock where it is steep, snow high up; then sunlight and haze."""
    lush, dry = np.array([0.36, 0.47, 0.20]), np.array([0.58, 0.56, 0.31])
    rock, snow = np.array([0.48, 0.45, 0.41]), np.array([0.95, 0.96, 0.98])
    patches = smoothstep(fractal_noise(x / 45, y / 45, 4, SEED + 40), 0.35, 0.70)[..., None]
    colors = lush * (1 - patches) + dry * patches
    wobble = fractal_noise(x / 90, y / 90, 3, SEED + 50)
    steep = smoothstep(1.0 - normals[..., 2] + 0.10 * (wobble - 0.5), 0.10, 0.24)[..., None]
    colors = colors * (1 - steep) + rock * steep
    white = (smoothstep(z + 120 * (wobble - 0.5), 300, 380) * smoothstep(normals[..., 2], 0.55, 0.8))[..., None]
    colors = colors * (1 - white) + snow * white
    light = 0.42 + 0.83 * np.clip(normals @ SUN, 0, None)
    return haze(np.clip(colors * light[..., None], 0, 1), distance)


def land_grid(center, clear_radius: float, sectors: int = 216):
    """Rings around the centre, finer close by. Returns (points, colors), each (rings, sectors + 1, 3)."""
    near = np.linspace(0.0, 60.0, 16)
    far = np.geomspace(60.0, EDGE, 125)[1:]
    radius = np.concatenate([near, far])[:, None]
    angle = np.linspace(0, 2 * np.pi, sectors + 1)[None, :]
    x, y = center[0] + radius * np.cos(angle), center[1] + radius * np.sin(angle)

    def height(px, py):
        return land_height(px, py, center, clear_radius)

    z = height(x, y)
    step = 6.0
    normals = np.stack([height(x - step, y) - height(x + step, y), height(x, y - step) - height(x, y + step),
                        np.full_like(x, 2 * step)], axis=-1)
    normals /= np.linalg.norm(normals, axis=-1, keepdims=True)
    return np.stack([x, y, z], axis=-1), land_colors(x, y, z, normals, np.broadcast_to(radius, x.shape))


# --- plants --------------------------------------------------------------------------------------

def _cone(bottom: float, top: float, radius: float, sides: int):
    a = np.arange(sides) * 2 * np.pi / sides
    rim = np.stack([radius * np.cos(a), radius * np.sin(a), np.full(sides, bottom)], axis=-1)
    tip = np.tile([0.0, 0.0, top], (sides, 1))
    return np.stack([rim, np.roll(rim, -1, axis=0), tip], axis=1)  # (sides, 3 corners, xyz)


def _blob(center, radius: float, seed: int, fine: bool):
    """A lumpy ball of 80 faces, or 20."""
    g = (1 + 5**0.5) / 2
    v = np.array([(-1, g, 0), (1, g, 0), (-1, -g, 0), (1, -g, 0), (0, -1, g), (0, 1, g), (0, -1, -g), (0, 1, -g),
                  (g, 0, -1), (g, 0, 1), (-g, 0, -1), (-g, 0, 1)], dtype=float)
    f = np.array([(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2),
                  (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5),
                  (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)])
    faces = v[f]
    if fine:
        a, b, c = faces[:, 0], faces[:, 1], faces[:, 2]
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        faces = np.concatenate([np.stack(t, axis=1) for t in ((a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca))])
    unit = faces / np.linalg.norm(faces, axis=2, keepdims=True)
    lumps = 0.80 + 0.40 * value_noise(unit[..., 0] * 2 + 9, unit[..., 1] * 2 + unit[..., 2] * 3 + 9, seed)
    return unit * radius * lumps[..., None] * [1, 1, 0.85] + center


def _tree_shapes(fine: bool) -> list[tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """(faces, normal of each corner, colour of each face) for a tree 1 m high: two conifers and two
    broadleaved ones. Normals point away from the middle of each part, which hides its flat faces."""
    bark = np.array([0.34, 0.25, 0.17])
    sides = 9 if fine else 5
    shapes = []
    for width, green in ((0.22, (0.13, 0.27, 0.13)), (0.17, (0.17, 0.31, 0.15))):
        parts = [_cone(0.0, 0.5, 0.03, 4), _cone(0.14, 0.58, width, sides), _cone(0.36, 0.80, 0.75 * width, sides),
                 _cone(0.58, 1.0, 0.5 * width, sides)]
        shapes.append((parts, green, bark))
    for seed, green in ((1, (0.25, 0.37, 0.13)), (2, (0.33, 0.41, 0.15))):
        parts = [_cone(0.0, 0.7, 0.045, 4), _blob((0, 0, 0.66), 0.32, seed, fine),
                 _blob((0.17, 0.08, 0.52), 0.21, seed + 5, fine), _blob((-0.16, 0.10, 0.55), 0.22, seed + 9, fine)]
        shapes.append((parts, green, bark))
    out = []
    for parts, green, trunk in shapes:
        colors = [np.tile(trunk if k == 0 else np.array(green), (len(p), 1)) for k, p in enumerate(parts)]
        normals = []
        for k, p in enumerate(parts):
            middle = p.reshape(-1, 3).mean(axis=0)
            away = p - (middle if k and green[0] > 0.2 else [0, 0, p[..., 2].min()])
            if green[0] < 0.2 or k == 0:  # cones and trunks: outwards, a little up
                away = away * [1, 1, 0] + [0, 0, 0.3 * np.abs(p[..., :2]).max()]
            normals.append(away / (np.linalg.norm(away, axis=-1, keepdims=True) + 1e-12))
        out.append((np.concatenate(parts), np.concatenate(normals), np.concatenate(colors)))
    return out


def tree_positions(center, clear_radius: float, count: int = TREES) -> np.ndarray:
    """(x, y) of trees: in woods and loose groups, never inside the clear area."""
    rng = np.random.default_rng(SEED)
    n = 14 * count
    r = clear_radius + 5.0 + 900.0 * rng.random(n) ** 1.6
    a = rng.uniform(0, 2 * np.pi, n)
    x, y = center[0] + r * np.cos(a), center[1] + r * np.sin(a)
    woods = fractal_noise(x / 110, y / 110, 3, SEED + 60)
    keep = rng.random(n) < 0.015 + smoothstep(woods, 0.52, 0.66)
    return np.stack([x[keep], y[keep]], axis=-1)[:count]


def tree_faces(center, clear_radius: float):
    """All trees with their shadows as one list of triangles: (faces (n, 3, xyz), colours (n, 3, rgb))."""
    rng = np.random.default_rng(SEED + 1)
    places = tree_positions(center, clear_radius)
    kinds = (fractal_noise(places[:, 0] / 160, places[:, 1] / 160, 2, SEED + 70) > 0.5) * 2 + rng.integers(0, 2, len(places))
    far = np.linalg.norm(places - np.asarray(center), axis=1) > clear_radius + DETAIL_DISTANCE
    faces, colors = [], []
    for k, (shape, normals, tint) in enumerate(_tree_shapes(fine=True) + _tree_shapes(fine=False)):
        kind = k % 4
        p = places[(kinds == kind) & (far == (k >= 4))]
        if not len(p):
            continue
        size = rng.uniform(5.0, 13.0, len(p)) * (1.0 if kind < 2 else 0.8)
        turn = rng.uniform(0, 2 * np.pi, len(p))
        c, s = np.cos(turn), np.sin(turn)
        rot = np.zeros((len(p), 3, 3))
        rot[:, 0, 0], rot[:, 0, 1], rot[:, 1, 0], rot[:, 1, 1], rot[:, 2, 2] = c, -s, s, c, 1
        base = np.column_stack([p, land_height(p[:, 0], p[:, 1], center, clear_radius) - 0.05])
        f = np.einsum("nij,fkj->nfki", rot, shape) * size[:, None, None, None] + base[:, None, None, :]
        light = 0.55 + 0.45 * (np.einsum("nij,fkj->nfki", rot, normals) @ SUN)  # soft: leaves let light through
        shade = 0.72 + 0.38 * shape[:, :, 2]  # darker low down, where light rarely gets
        col = (tint[None] * rng.uniform(0.82, 1.18, (len(p), 1, 1)))[:, :, None] * (light * shade * 1.6)[..., None]
        distance = np.linalg.norm(p - np.asarray(center), axis=1)
        faces.append(f.reshape(-1, 3, 3))
        colors.append(haze(np.clip(col, 0, 1), np.broadcast_to(distance[:, None, None], col.shape[:3])).reshape(-1, 3, 3))
    return np.concatenate(faces), np.concatenate(colors)


def tree_shadows(center, clear_radius: float) -> np.ndarray:
    """Ellipses on the ground, stretched away from the sun, as triangles. Only on flat land."""
    places = tree_positions(center, clear_radius)
    r = np.linalg.norm(places - np.asarray(center), axis=1)
    places = places[r < clear_radius + FLAT_MARGIN - 10]
    away = -SUN[:2] / np.linalg.norm(SUN[:2])
    side = np.array([-away[1], away[0]])
    a = np.arange(13) * 2 * np.pi / 12
    ring = 2.0 * np.sin(a)[:, None] * side + (3.6 * np.cos(a)[:, None] + 3.0) * away
    tri = np.stack([np.tile(3.0 * away, (12, 1)), ring[:-1], ring[1:]], axis=1)
    flat = (tri[None] + places[:, None, None, :]).reshape(-1, 3, 2)
    return np.concatenate([flat, np.full((*flat.shape[:2], 1), 0.03)], axis=-1)


def grass_faces(center):
    """Tufts of three blades, up to 14 cm high, thinning out with distance."""
    rng = np.random.default_rng(SEED + 2)
    r = TUFT_RADIUS * rng.random(TUFTS) ** 0.75
    a = rng.uniform(0, 2 * np.pi, TUFTS)
    root = np.stack([center[0] + r * np.cos(a), center[1] + r * np.sin(a), np.zeros(TUFTS)], axis=-1)
    root = np.repeat(root, 3, axis=0) + np.append(rng.normal(0, 0.03, (3 * TUFTS, 2)), np.zeros((3 * TUFTS, 1)), axis=1)
    turn = rng.uniform(0, np.pi, 3 * TUFTS)
    across = 0.012 * np.stack([np.cos(turn), np.sin(turn), np.zeros_like(turn)], axis=-1)
    tip = np.column_stack([rng.normal(0, 0.035, (3 * TUFTS, 2)), rng.uniform(0.05, 0.14, 3 * TUFTS)])
    faces = np.stack([root - across, root + across, root + tip], axis=1)
    tint = np.array([0.40, 0.50, 0.20]) * rng.uniform(0.7, 1.25, (3 * TUFTS, 1)) + rng.uniform(0, 0.10, (3 * TUFTS, 1)) * [1, 0.7, 0]
    return faces, np.clip(tint[:, None] * np.array([0.75, 0.75, 1.15])[None, :, None], 0, 1)


# --- textures ------------------------------------------------------------------------------------

def ground_image(size: int = 1024) -> Image.Image:
    """Seamless fine detail that multiplies the land colours: blades, soil and small stones."""
    rng = np.random.default_rng(SEED + 3)
    freq = np.hypot(np.fft.fftfreq(size)[:, None], np.fft.rfftfreq(size)[None, :]) * size  # cycles per tile

    def grain(low, high):  # filtering in the frequency domain makes the edges match
        spectrum = np.fft.rfft2(rng.normal(size=(size, size))) * np.exp(-((freq / high) ** 2)) * (freq > low)
        field = np.fft.irfft2(spectrum, s=(size, size))
        return field / field.std()

    # No coarse features: repeated every few metres, the eye would see them as a pattern.
    value = 0.86 + 0.045 * grain(8, 30) + 0.065 * grain(40, 140) + 0.055 * grain(150, 400)
    warm = 0.025 * grain(8, 40)
    rgb = np.stack([value + warm, value, value - 1.5 * warm], axis=-1)
    return Image.fromarray((255 * np.clip(rgb, 0, 1)).astype(np.uint8))


def leaf_image(size: int = 256) -> Image.Image:
    """Seamless clumps of leaves with dark gaps, to multiply the tree colours."""
    rng = np.random.default_rng(SEED + 4)
    freq = np.hypot(np.fft.fftfreq(size)[:, None], np.fft.rfftfreq(size)[None, :]) * size
    value = np.zeros((size, size))
    for high, weight in ((14, 0.14), (45, 0.13)):
        field = np.fft.irfft2(np.fft.rfft2(rng.normal(size=(size, size))) * np.exp(-((freq / high) ** 2)) * (freq > 3),
                              s=(size, size))
        value += weight * field / field.std()
    return Image.fromarray((255 * np.clip(0.80 + value, 0.25, 1.0)).astype(np.uint8)).convert("RGB")


def sky_image(width: int = 1536) -> Image.Image:
    """Panorama, horizon to zenith and a strip below: gradient, sun glow and clouds."""
    height = width // 2
    elevation = np.linspace(np.pi / 2, -np.pi / 2, height)[:, None]
    azimuth = np.linspace(-np.pi, np.pi, width)[None, :]
    up = np.sin(elevation)
    d = np.stack(np.broadcast_arrays(np.cos(elevation) * np.cos(azimuth), np.cos(elevation) * np.sin(azimuth), up), axis=-1)
    blend = (np.clip(up, 0, 1) ** 0.5)[..., None]
    sky = HAZE * (1 - blend) + np.array([0.24, 0.47, 0.78]) * blend
    toward_sun = np.clip(d @ SUN, 0, 1)[..., None]
    # Clouds lie on a flat layer, so they shrink towards the horizon.
    above = d[:height // 2]
    distance = 1.0 / np.clip(above[..., 2], 0.03, None)
    cx, cy = above[..., 0] * distance * 1.1 + 40, above[..., 1] * distance * 1.1 + 40
    density = fractal_noise(cx, cy, 5, SEED + 80)
    lit = fractal_noise(cx + 0.10 * SUN[0], cy + 0.10 * SUN[1], 5, SEED + 80)  # thinner towards the sun = bright side
    cover = (0.9 * smoothstep(density, 0.52, 0.72) * smoothstep(above[..., 2], 0.03, 0.22))[..., None]
    white = np.clip(0.93 + 1.6 * (density - lit) - 0.35 * smoothstep(density, 0.62, 0.9), 0.62, 1.0)[..., None]
    sky = sky + 0.35 * toward_sun**24
    sky[:height // 2] = sky[:height // 2] * (1 - cover) + white * np.array([1.0, 1.0, 1.02]) * cover
    sky = sky + 1.0 * smoothstep(toward_sun, 0.9993, 0.9997)
    return Image.fromarray((255 * np.clip(sky, 0, 1)).astype(np.uint8))


# --- drawing -------------------------------------------------------------------------------------

def _flat(values: np.ndarray, kind: str = "f") -> array:
    """The form Ursina copies fastest; lists of tuples take seconds at this size."""
    return array(kind, np.ascontiguousarray(values, dtype=np.float32 if kind == "f" else np.uint32).tobytes())


def _mesh(points: np.ndarray, colors=None, triangles=None, uvs=None) -> Mesh:
    vertices = points.reshape(-1, 3)[:, [0, 2, 1]]  # physics to Ursina axes, see transforms.py
    rgba = None if colors is None else _flat(np.column_stack([colors.reshape(-1, 3), np.ones(len(vertices))]))
    return Mesh(vertices=_flat(vertices), colors=rgba, uvs=None if uvs is None else _flat(uvs),
                triangles=_flat(np.arange(len(vertices)) if triangles is None else triangles, "I"))


def _grid_triangles(rows: int, columns: int) -> np.ndarray:
    i = (np.arange(rows - 1)[:, None] * columns + np.arange(columns - 1)[None, :]).ravel()
    return np.stack([i, i + 1, i + columns, i + 1, i + columns + 1, i + columns], axis=-1).ravel()


class Sky(Entity):
    """A dome that moves with the camera, so it always looks infinitely far away."""

    def __init__(self) -> None:
        rows, columns = 25, 49
        elevation = np.linspace(np.pi / 2, -np.pi / 2, rows)[:, None]
        azimuth = np.linspace(-np.pi, np.pi, columns)[None, :]
        points = np.stack(np.broadcast_arrays(np.cos(elevation) * np.cos(azimuth), np.cos(elevation) * np.sin(azimuth),
                                              np.sin(elevation)), axis=-1)
        u, v = np.broadcast_arrays(np.linspace(0, 1, columns)[None, :], np.linspace(1, 0, rows)[:, None])
        super().__init__(model=_mesh(points, triangles=_grid_triangles(rows, columns), uvs=np.stack([u, v], axis=-1)),
                         texture=Texture(sky_image(), filtering="bilinear"), scale=9000, double_sided=True)
        self.setBin("background", 0)
        self.setDepthWrite(False)

    def update(self) -> None:
        self.world_position = camera.world_position


class Terrain:
    """Builds the whole landscape. `clear_radius`: how far around `center` drones may come."""

    def __init__(self, center=(0.0, 0.0), clear_radius: float = 100.0) -> None:
        self.sky = Sky()
        points, colors = land_grid(center, clear_radius)
        texture = Texture(ground_image(), filtering="mipmap")
        texture._texture.setAnisotropicDegree(4)
        self.land = Entity(model=_mesh(points, colors, _grid_triangles(*points.shape[:2]), points[..., :2] / GROUND_TILE),
                           texture=texture, double_sided=True)
        faces, tints = tree_faces(center, clear_radius)
        # Around the trunk and up it; the pattern is too busy for the stretching to show.
        leaves = np.stack([(faces[..., 0] + faces[..., 1]) / 2.5, (faces[..., 2] + 0.5 * faces[..., 0]) / 2.5], axis=-1)
        self.trees = Entity(model=_mesh(faces, tints, uvs=leaves), double_sided=True,
                            texture=Texture(leaf_image(), filtering="mipmap"))
        shadows = tree_shadows(center, clear_radius)
        self.tree_shadows = Entity(model=_mesh(shadows), color=(0.05, 0.09, 0.03, 0.40), double_sided=True)
        self.grass = Entity(model=_mesh(*grass_faces(center)), double_sided=True)
        self.grid = self._make_grid(center, clear_radius + FLAT_MARGIN)

    @staticmethod
    def _make_grid(center, radius: float) -> Entity:
        """Lines every 2 m, for judging distance and speed. Hidden until asked for."""
        image = np.zeros((128, 128, 4), dtype=np.uint8)
        image[..., :3] = 255
        image[:2, :, 3] = image[:, :2, 3] = 130
        low = np.floor((np.asarray(center) - radius) / GRID_SPACING) * GRID_SPACING
        high = low + np.ceil(2 * radius / GRID_SPACING) * GRID_SPACING
        x, y = np.meshgrid([low[0], high[0]], [low[1], high[1]])
        points = np.stack([x, y, np.full_like(x, 0.02)], axis=-1)
        texture = Texture(Image.fromarray(image), filtering="mipmap")
        texture._texture.setAnisotropicDegree(4)
        return Entity(model=_mesh(points, triangles=_grid_triangles(2, 2), uvs=points[..., :2] / GRID_SPACING),
                      texture=texture, double_sided=True, enabled=False)

    def toggle_grid(self) -> None:
        self.grid.enabled = not self.grid.enabled
