# Drone Sim

A 3D quadcopter simulator in Python. The drone is flown like a real flight-controller board flies it: by setting the speed of its 4 brushless motors. You can drive the motors directly from the keyboard, fly through a simulated flight controller, script whole missions, or fly a fleet in formation: up to 8 drones live, or any number computed first and watched afterwards.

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

## Fleets: several drones, one controller

```bash
.venv/Scripts/python main.py --mode fleet                                          # setup screen, then fly
.venv/Scripts/python main.py --mode fleet --fleet fleets/survey_demo.yaml          # fly a file directly
.venv/Scripts/python main.py --mode fleet --fleet fleets/survey_demo.yaml --setup  # edit it first
.venv/Scripts/python main.py --mode fleet --fleet fleets/survey_demo.yaml --headless
```

One coordinator flies the whole fleet. The drones take off, form up, fly to `deploy_at` together, split up to do their roles, regroup, fly back and land on their own pads.

**The setup screen** edits everything a fleet file can hold, next to a map of the result, except the radio range, camera angle, time limit and loop rates, which are kept from the file. `Tab` or the up/down arrows move between fields, typing edits, left/right or a click changes a choice, `Enter` presses a button. The number of drones, and which drone you are editing, can also be typed. The start buttons stay grey, with the reason shown, while something is invalid. FLY LIVE simulates while you watch; SIMULATE, THEN WATCH computes the whole flight first (next section). Save writes `fleets/<name>.yaml`.

**Fleet files** (`fleets/*.yaml`):

```yaml
name: survey_demo
environment: {wind: [2, 0, 0], gusts: 0.5}
formation: {type: wedge, spacing: 4, altitude: 10, heading: 90, speed: 3}
deploy_at: [0, 40]
markers: {hiker: [22, 72]}
drones:
  - {name: A1, pad: [0, 0], role: {survey: {area: [[-30, 45], [0, 65]], lane: 8}}}
  - {name: A2, pad: [3, 0], role: {search: {center: [15, 60], radius: 16, expected: 1}}}
```

Coordinates are world metres (x = east, y = north). Formations are `line`, `column`, `wedge`, `echelon`, `box` and `circle`.

| Role | What the drone does | What it reports |
|---|---|---|
| `survey: {area, lane, speed}` | Back-and-forth lanes over a rectangle | Percent of the ground its camera covered |
| `search: {center, radius, lane, speed, expected}` | Expanding square, looking for the stationary `markers`; stops early once `expected` are found (0 = never) | What it found, when and where |
| `patrol: {perimeter, laps, speed}` | Laps around a polygon | Laps flown |
| `relay: {position, speed, duration}` | Holds a point as a radio relay; duration 0 = until the others finish | Share of the time the others were in radio range |
| none | Waits at its slot | |

While split up, each drone works at its own altitude (`layer_spacing` apart), so paths can cross safely. Two drones that do touch both fall. If a drone is lost, the rest carry on without it. Rotor wash between drones is not simulated.

| Key in the fleet view | Action |
|---|---|
| `N` | Select the next drone |
| `V` | Whole-fleet camera / follow the selected drone |
| `C`, `P`, `+`/`-`, `Backspace`, `Esc` | As everywhere else (the F1 panel is single-drone only) |

The panel at the top right shows how fast the simulation really runs. If it drops below x1.0 your computer can't keep up with that many drones; the flight stays correct, just slower. Lowering `physics_hz: 400` and `firmware_hz: 200` in the fleet file helps.

### Simulate first, watch later: any number of drones

Live flight is limited to 8 drones, because the simulation has to keep up with the clock. Computed in advance there is no limit:

```bash
.venv/Scripts/python main.py --mode fleet                                                # setup screen: SIMULATE, THEN WATCH
.venv/Scripts/python main.py --mode fleet --fleet fleets/survey_demo.yaml --simulate-first   # compute with a progress screen, then watch
.venv/Scripts/python main.py --mode fleet --fleet fleets/survey_demo.yaml --headless     # compute without any window
.venv/Scripts/python main.py --mode replay --replay fleetlog_survey_demo.npz             # watch it, now or any time later
```

- Fleets over 8 drones use this automatically, even without `--simulate-first`.
- The flight is saved as `fleetlog_<fleet>.npz`; `--log FILE` picks another name.
- While it computes, `Enter` stops early and shows what is done so far, and `Esc` goes back to the setup screen (or quits).
- Playback has the normal fleet view keys, plus the left/right arrows to skip 10 s back or forward. Nothing is simulated during playback, so it runs smoothly and `+` really speeds it up.

Computing takes time in proportion to the number of drones: roughly 0.1 s per drone for every second of flight on one core, so a five-minute flight with 50 drones takes about 25 minutes. Every drone also gets its own altitude layer, so big fleets fly tall stacks: 50 drones at the default 2 m layers reach 108 m. A smaller `layer_spacing` (1.5 at least) keeps flights shorter. For more than 8 drones, a headless run writes the per-drone telemetry CSVs only if you ask for them with `--telemetry`.

## Flight data

Every headless mission writes `telemetry_<mission>.csv`. Add `--telemetry flight.csv` to record a manual or mission flight in the viewer; the file is written when you close the window. Fleets write one file per drone (`flight_A1.csv`, ...), and each can be plotted or replayed on its own. Then:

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
| `CLAUDE.md` | Conventions for contributors |

## License

MIT. See [LICENSE](LICENSE).
