# Drone Sim

A 3D quadcopter simulator in Python. The drone is flown like a real flight-controller board flies it: by setting the speed of its 4 brushless motors. You can drive the motors directly from the keyboard, fly through a simulated flight controller, or script whole missions.

The physics covers:
- gravity
- air that thins with altitude, so there's less thrust higher up
- wind with gusts
- drag
- ground effect
- motor spin-up delay
- an optional battery that sags as it drains

The flight controller sees only noisy simulated sensors (gyro, accelerometer, barometer, compass, GPS), the same as real hardware.

## Setup

```bash
python -m venv .venv
.venv/Scripts/python -m pip install -e ".[viz,plot,dev]"     # Windows (use .venv/bin/python elsewhere)
```

## Fly it yourself

```bash
.venv/Scripts/python main.py --mode manual                       # starts in RAW mode
.venv/Scripts/python main.py --mode manual --flight-mode angle   # start self-levelling
```

Press **X** to arm. Then press **M** to cycle through the flight modes:

| Mode | What the keys do |
|---|---|
| **RAW** | Each key drives one motor directly. Very unstable, which is the point. |
| **ANGLE** | The controller keeps it level and holds altitude. Keys tilt it. |
| **POSITION** | GPS-style: keys move it, and releasing them stops it in place, even in wind. |

**RAW keys**

| Key | Action |
|---|---|
| `Q`/`A`, `W`/`S`, `E`/`D`, `R`/`F` | Motor 1 / 2 / 3 / 4 up and down (front-right, rear-left, front-left, rear-right) |
| `Space` / `Shift` | All motors up / down |
| `H` | Jump all motors to hover throttle |
| `Z` | Set all motors to zero |
| `1`–`4` then `↑`/`↓` | Select a motor, then adjust it |
| hold `Ctrl` | Finer adjustments |

**ANGLE and POSITION keys**

| Key | Action |
|---|---|
| `W`/`S`/`A`/`D` (or arrows) | Forward / back / left / right |
| `Q`/`E` | Turn left / right |
| `Space` / `Shift` | Climb / descend; descending onto the ground lands |

The stabilized modes wait about 2 s after arming for the GPS "home" fix before they'll take off.

**Everywhere**

| Key | Action |
|---|---|
| `C` | Switch between chase and orbit camera; right-drag to orbit, scroll to zoom |
| `P` | Pause |
| `+` / `-` | Speed up / slow down simulated time |
| `Backspace` | Reset |
| `Esc` | Quit |
| `F1` | Live tuning panel: wind, gusts, per-motor health (simulate a failing motor), controller gains. `Tab` selects a setting; `[` `]` or `,` `.` change it. |

## Environment options

These work with any mode:

| Option | Effect |
|---|---|
| `--wind 4,2,0` | Steady wind: east, north, up in m/s |
| `--gusts 1.5` | Turbulence strength, m/s |
| `--altitude 2500` | Take off from 2500 m above sea level |
| `--battery` | Turn on the battery model |

## Scripted missions

```bash
.venv/Scripts/python main.py --mode mission --mission missions/demo.yaml            # watch in 3D
.venv/Scripts/python main.py --mode mission --mission missions/demo.yaml --headless # fast, no graphics
```

**YAML missions** (`missions/demo.yaml`) are a list of steps:
- `arm`, `disarm`
- `takeoff: {altitude}`
- `hover: {duration}`
- `goto: {position: [x, y, z], speed, heading}`
- `yaw: {heading}`
- `circle: {center, radius, laps, speed}`
- `flip: {axis: roll|pitch}`
- `motors: {cmd: [m1, m2, m3, m4], duration}` sends raw motor commands
- `land`

Coordinates are metres from the take-off point: x = east, y = north, z = up. Headings are degrees, with 0 = east and 90 = north. An optional `environment:` block sets `wind`, `gusts` and `altitude` for that mission.

**Python missions** (`missions/square.py`) define `mission(m)` and call the same steps, `m.takeoff(5)`, `m.goto([5, 0, 5], speed=2)` and so on, so you can use loops.

## Flight data

Every headless mission writes `telemetry_<mission>.csv`. Add `--telemetry flight.csv` to record a manual or mission flight in the viewer; the file is written when you close the window. Then:

```bash
.venv/Scripts/python plot_flight.py telemetry_demo.csv          # -> telemetry_demo.png
.venv/Scripts/python main.py --mode replay --replay telemetry_demo.csv
```

The plot shows truth against the flight controller's estimate against its setpoint for height, path, position, tilt and heading, plus motor commands, wind and estimation error, with the mission steps along the top. Replay plays the recording back in the 3D viewer.

## Tests

```bash
.venv/Scripts/python -m pytest                    # everything (~4.5 min)
.venv/Scripts/python -m pytest -m "not flight"    # skip the slow closed-loop flights (~1 min)
```

## Further reading

| Document | What's in it |
|---|---|
| `docs/Drone_Sim_Report.pdf` | Full project report (LaTeX source in `docs/report/`): theory, models, derivations, results, citations |
| `docs/DESIGN.md` | The architecture, the engineering decisions behind it, and the physics and control theory the code implements |
| `docs/PLAN.md` | The staged development plan |
| `docs/video/` | Source of the narrated 30-minute explainer video (Manim, Panda3D, Blender); its README has the build steps |
| `CLAUDE.md` | Conventions for contributors |

## License

MIT. See [LICENSE](LICENSE).
