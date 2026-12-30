"""Draws the fleet setup form and a top-down map of what it describes.

All behaviour is in `control/fleet_setup.py`; this file only turns rows into text and boxes,
and passes keys and clicks on.
"""

from __future__ import annotations

import numpy as np
from ursina import Entity, Mesh, Text, camera, color, destroy, mouse

from dronesim.control.fleet_setup import Row, SetupForm

ROW_HEIGHT = 0.045
LABEL_WIDTH = 0.17
FIELD_WIDTH = 0.27
COLUMNS = {"fleet": (-0.86, 0.37), "drone": (-0.38, 0.37), "actions": (-0.38, -0.27)}  # x, top y
MAP_CENTER, MAP_SIZE = (0.49, 0.02), (0.72, 0.76)
MAX_MAP_LABELS = 12         # beyond this only the drone being edited is named on the map
MAX_FIELD_CHARS = 21        # what fits in a field; longer text shows its end while being edited

DRONE_COLORS = [color.rgb32(*c) for c in (
    (255, 150, 40), (40, 200, 255), (120, 230, 90), (255, 110, 160),
    (190, 140, 255), (255, 225, 70), (70, 230, 190), (235, 235, 235))]

HELP = ("Tab / up / down: move   |   type to edit, Backspace deletes, Delete clears   |   "
        "left / right or click: change a < choice >   |   Enter: press a button   |   Esc quit")


class _RowView(Entity):
    """One label with its field; clicking it goes to the form."""

    def __init__(self, screen: SetupScreen) -> None:
        super().__init__(parent=screen.root)
        self.screen = screen
        self.key = ""
        self.label = Text(parent=self, scale=0.78, origin=(-0.5, 0), color=color.light_gray)
        self.box = Entity(parent=self, model="quad", origin=(-0.5, 0), collider="box")
        self.box.on_click = self._clicked
        self.value = Text(parent=self, scale=0.78, origin=(-0.5, 0), z=-0.02, use_tags=False)

    def _clicked(self) -> None:
        # The left part of a choice steps back, the rest forward.
        left = mouse.point is not None and mouse.point[0] < 0.25
        self.screen.form.click(self.key, -1 if left else +1)
        self.screen.redraw()

    def show(self, row: Row, x: float, y: float, focused: bool) -> None:
        self.key, self.enabled, self.position = row.key, True, (x, y)
        button = row.kind == "button"
        self.label.text = "" if button else row.label
        field_x = 0.0 if button else LABEL_WIDTH
        self.box.position, self.box.scale = (field_x, 0, 0), (FIELD_WIDTH, ROW_HEIGHT * 0.86)
        text = row.label if button else row.get()
        room = MAX_FIELD_CHARS - (3 if row.kind == "choice" else 0)
        if len(text) > room:
            text = ".." + text[2 - room:] if focused else text[:room - 2] + ".."
        if row.kind == "choice":
            text = f"< {text} >"
        elif row.kind == "text" and focused:
            text += "_"
        self.value.text = text
        self.value.position = (field_x + 0.01, 0, -0.02)
        self.value.color = color.white if row.enabled else color.gray
        if button and row.enabled:
            fill = color.rgb32(40, 130, 70) if row.key == "start" else color.rgb32(60, 90, 130)
        else:
            fill = color.rgb32(38, 44, 54)
        self.box.color = fill.tint(0.18) if focused else fill


class SetupScreen(Entity):
    def __init__(self, form: SetupForm) -> None:
        super().__init__()
        Text.default_font = "VeraMono.ttf"
        self.form = form
        self.root = Entity(parent=camera.ui)
        Entity(parent=self.root, model="quad", scale=(4, 2), z=1, color=color.rgb32(22, 26, 33))
        Text(parent=self.root, text="FLEET SETUP", position=(-0.86, 0.46), scale=1.5, origin=(-0.5, 0))
        for key, title in (("fleet", "fleet"), ("drone", "drones")):
            Text(parent=self.root, text=title, position=(COLUMNS[key][0], 0.41), scale=0.9,
                 origin=(-0.5, 0), color=color.azure)
        self.status = Text(parent=self.root, use_tags=False, position=(-0.86, -0.40), scale=0.95, origin=(-0.5, 0))
        Text(parent=self.root, use_tags=False, text=HELP, position=(-0.86, -0.46), scale=0.65, origin=(-0.5, 0),
             color=color.gray)
        self.views: list[_RowView] = []
        self.map = Entity(parent=self.root, position=(*MAP_CENTER, 0))
        Entity(parent=self.map, model="quad", scale=MAP_SIZE, z=0.5, color=color.rgb32(48, 62, 50))
        self.map_items: list[Entity] = []
        self.redraw()

    def close(self) -> None:
        destroy(self.root)
        destroy(self)

    # --- input ----------------------------------------------------------------------------------

    def input(self, key: str) -> None:
        if "mouse" in key or key.endswith(" up") and key != "up":
            return
        self.form.on_key(key)
        self.redraw()

    def text_input(self, char: str) -> None:
        self.form.on_text(char)
        self.redraw()

    # --- drawing --------------------------------------------------------------------------------

    def redraw(self) -> None:
        rows = self.form.rows()
        while len(self.views) < len(rows):
            self.views.append(_RowView(self))
        used = dict.fromkeys(COLUMNS, 0)
        for view, row in zip(self.views, rows):
            x, top = COLUMNS[row.column]
            view.show(row, x, top - used[row.column] * ROW_HEIGHT, row.key == self.form.focus)
            used[row.column] += 1
        for view in self.views[len(rows):]:
            view.enabled = False
        self.status.text = self.form.message or self.form.error or "Ready to start"
        self.status.color = (color.orange if self.form.error and not self.form.message
                             else color.white if self.form.message else color.lime)
        self._draw_map()

    def _line(self, points, line_color, thickness: float = 2.0) -> None:
        self.map_items.append(Entity(parent=self.map, color=line_color, model=Mesh(
            vertices=[(x, y, 0) for x, y in points], mode="line", thickness=thickness)))

    def _draw_map(self) -> None:
        data = self.form.map_data()
        if data is None:
            return  # keep the last valid map while the user is typing
        for e in self.map_items:
            destroy(e)
        self.map_items = []
        shapes = [data["pads"], data["slots"], *(p for p in data["paths"] if p is not None),
                  *(p for p in data["outlines"] if p is not None)]
        if data["markers"]:
            shapes.append(np.array([p for m in data["markers"] for p in (*m.path, *m.hides)]))
        everything = np.vstack(shapes)
        low, high = everything.min(axis=0), everything.max(axis=0)
        scale = 0.8 * min(np.array(MAP_SIZE) / np.maximum(high - low, 10.0))
        middle = (low + high) / 2

        def place(points) -> np.ndarray:
            return (np.atleast_2d(points) - middle) * scale + [0.0, 0.03]  # room for the scale bar

        def dot(p, size, dot_color, model="quad") -> None:
            x, y = place(p)[0]
            self.map_items.append(Entity(parent=self.map, model=model, position=(x, y, -0.02),
                                         scale=size, color=dot_color))

        def label(p, text, text_color) -> None:
            x, y = place(p)[0]
            self.map_items.append(Text(parent=self.map, text=text, position=(x + 0.008, y + 0.018, -0.03),
                                       scale=0.6, origin=(-0.5, 0), color=text_color))

        self._line(place(data["route"]), color.rgba32(255, 255, 255, 90), 1)
        for i, name in enumerate(data["names"]):
            c = DRONE_COLORS[i % len(DRONE_COLORS)]
            if data["outlines"][i] is not None:
                if len(data["outlines"][i]) > 1:
                    self._line(place(data["outlines"][i]), c, 3 if i == self.form.selected else 1.5)
                    self._line(place(data["paths"][i]), color.rgba(c[0], c[1], c[2], 0.35), 1)
                else:
                    dot(data["outlines"][i][0], 0.022, c, "circle")
                    label(data["outlines"][i][0], name, c)
            dot(data["pads"][i], 0.012, c)
            dot(data["slots"][i], 0.012, c, "circle")
            if len(data["names"]) <= MAX_MAP_LABELS or i == self.form.selected:
                label(data["slots"][i], name, c)
        for m in data["markers"]:
            if m.speed:
                self._line(place(m.path), color.red, 1)
            for hide in m.hides:
                dot(hide, 0.02, color.rgba32(20, 90, 20), "circle")
            dot(m.path[0], 0.014, color.red)
            label(m.path[0], m.name, color.white)
        bar = 10 ** np.floor(np.log10(0.4 * MAP_SIZE[0] / scale))
        y = -MAP_SIZE[1] / 2 + 0.02
        x = -MAP_SIZE[0] / 2 + 0.02
        self._line([(x, y), (x + bar * scale, y)], color.white, 3)
        self.map_items.append(Text(parent=self.map, text=f"{bar:g} m    north is up    square = pad, dot = slot",
                                   position=(x, y + 0.022, -0.03), scale=0.6, origin=(-0.5, 0)))
