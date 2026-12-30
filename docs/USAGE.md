# Using the simulator

Every way to run the simulator, with the command, the keys and the files it reads and writes. For how it works inside, see [DESIGN.md](DESIGN.md).

Commands are written for Windows and run from the project folder. On Linux or macOS, replace `.venv/Scripts/python` with `.venv/bin/python`. Installation is in the [README](../README.md#setup).

## Which one do I want?

| I want to... | Run `.venv/Scripts/python main.py` with | Section |
|---|---|---|
| Check that it works | (nothing) | |
| Fly a drone from the keyboard | `--mode manual --flight-mode position` | [1](#1-fly-it-yourself) |
| Watch a scripted flight | `--mode mission --mission missions/demo.yaml` | [2](#2-scripted-missions) |
| Plan and fly several drones | `--mode fleet` | [3](#3-fleets) |
| Know where each drone was at some second | (use `motors_to_positions.py` instead) | [3](#the-two-logs) |
| Watch a recorded flight again | `--mode replay --replay FILE` | [4](#4-recordings-replay-and-plots) |
| See graphs of a flight | (use `plot_flight.py` instead) | [4](#4-recordings-replay-and-plots) |
| Change the wind or the altitude | any mode, plus `--wind`, `--gusts`, `--altitude` | [5](#5-weather-battery-and-the-drone-itself) |

New here? Start with POSITION mode, then the demo mission, then plan a fleet. RAW mode is meant to be nearly unflyable.

With no options, it runs a 3-second demo: the drone falls from 30 m, brakes at full power, then drifts at hover throttle.

### Keys that work in the 3D window

Fleets are shown in the browser instead, with [their own keys](#watching).

| Key | Action |
|---|---|
| `C` | Switch between chase and orbit camera; right-drag to orbit, scroll to zoom |
| `G` | Show or hide a 2 m ground grid, useful for judging speed and distance |
| `P` | Pause |
| `+` / `-` | Speed up / slow down simulated time |
| `Backspace` | Restart |
| `Esc` | Quit |

The landscape is scenery. The ground is flat and clear for 100 m around the start. Trees begin beyond that and hills another 120 m further out, but nothing there is solid: the physics only knows flat ground, so a drone flies straight through them.

## 1. Fly it yourself

```bash
.venv/Scripts/python main.py --mode manual --flight-mode position
```

`--flight-mode` is `raw` (the default), `angle` or `position`. Press **X** to arm. Then press **M** to cycle through the flight modes:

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

**Live tuning (`F1`)** opens a panel for the wind, the gusts, the health of each motor (to simulate one failing) and the controller gains. `Tab` selects a setting; `[` `]` or `,` `.` change it. It works in single-drone modes, not in fleets or replays.

## 2. Scripted missions

```bash
.venv/Scripts/python main.py --mode mission --mission missions/demo.yaml             # watch in 3D
.venv/Scripts/python main.py --mode mission --mission missions/demo.yaml --headless  # fast, no window
```

Three examples are included: `demo.yaml` uses every step type, `windy_survey.yaml` flies in strong wind at 1500 m, and `square.py` is written in Python. A headless run prints each step and the outcome.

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

Values that can't be flown, such as a speed of 0 or a negative one, are refused before take-off, and the message names the step.

## 3. Fleets

There are two ways to fly a fleet. In both, everything is decided before take-off:
- **In formation.** The drones take off, form up, fly to the deployment point together, split up to do their roles, regroup, fly back and land on their own pads.
- **Each on its own** (`formation: type: none`). Every drone takes off, flies its own script or role, and lands, without waiting for anyone. The drones talk to each other to keep a [minimum distance](#keeping-a-minimum-distance).

| Command | What happens |
|---|---|
| `.venv/Scripts/python main.py --mode fleet` | Opens the Plan page in your browser |
| `... --fleet fleets/survey_demo.yaml --setup` | The same, with that file loaded |
| `... --fleet fleets/survey_demo.yaml` | Computes the flight, then shows it |
| `... --fleet fleets/crossing_scripts.yaml` | The same for five drones with a script each, whose paths cross |
| `... --fleet fleets/takeover_demo.yaml` | Two of five drones fail and the others take over their tasks |
| `... --fleet fleets/tracking_demo.yaml` | A drone follows a walking hiker, fails, and another continues |
| `... --fleet fleets/targets_demo.yaml` | One drone circles a tent, one stays between two hikers, one follows a hiker who hides |
| `... --fleet fleets/survey_demo.yaml --headless` | Computes the flight without the browser and saves it for later |

(`...` stands for `.venv/Scripts/python main.py --mode fleet`.)

The page is served by `main.py` on your own computer, and only to it. Leave the program running while you use the page, and stop it with `Ctrl+C`. It works without an internet connection.

### Planning

The left side holds the fleet's settings and the drones, and the map on the right shows the result. Every edit is checked at once: next to **Simulate and watch** you see either that the fleet is ready or what is wrong with it.

- Click a drone in the list or on the map to edit it. Type the number of drones (up to 999), or use + and −.
- On the map, dots are pads, rings are places in the formation, dotted lines are the paths to be flown and squares are markers.
- **Things to find** are [markers](#markers-that-walk) and **Failures** are [failures](#when-a-drone-fails), one per line, written as in a fleet file.
- With the role `script`, each line is a [step](#a-script-for-each-drone). **Add a step** puts in an example to edit.
- **Save** writes `fleets/<name>.yaml`. **Open** reads any file in that folder.
- Reloading the page brings back the last fleet you simulated. Save anything else you want to keep.

### Computed first, then played back

A fleet is never simulated while you watch. The flight is computed first, so playback is smooth whatever the number of drones, and you can skip forward and back. You see how far it is meanwhile. **End the flight here and watch** shows that much; **Cancel** drops it. You can close the page while it computes and open it again later.

Expect a wait of roughly 0.006 s per drone for each second of flight, more on a slow computer: a few seconds for the demo fleet, and a minute or two for a five-minute flight with 50 drones. It uses one processor core. In a formation, every drone also gets its own altitude layer, so 50 drones at the default 2 m gap reach 108 m; a layer gap of 1.5 m, the smallest allowed, makes flights shorter.

### Watching

Drag to look around and scroll to zoom. Click a drone, or its line in the list, to select it. The panel shows what each drone is doing and the result so far, with height, speed and motor power of the selected one. Red marks above the time slider are losses; click one to jump there.

| Key | Action |
|---|---|
| `Space` or `P` | Play / pause |
| left/right arrows | Skip 10 s back / forward |
| `Backspace` | Back to the start |
| `+` / `-` | Faster / slower |
| `N` | Select the next drone |
| `V` | Whole-fleet camera / follow the selected drone |
| `C` | Chase the selected drone from behind / follow it |
| `G` | Show or hide the 10 m ground grid |

Drones that are far away are drawn up to 8 times larger, or you couldn't see them. **True size** turns that off. The hills and trees are scenery and begin outside the area the drones use.

### The two logs

The computing has two stages, and each saves a file in the current folder (replacing an earlier one of the same name; the Watch page lists them all):

| Stage | File | Holds |
|---|---|---|
| 1. Fly the fleet | `fleetlog_<fleet name>_motors.npz` | The power of all four motors of every drone, 250 times per second |
| 2. Turn power into movement | `fleetlog_<fleet name>.npz` | Where every drone was, 25 times per second; this is what you watch |

`--log FILE` picks another name for the second; the first gets the same name plus `_motors`. Watch a flight again at any time:

```bash
.venv/Scripts/python main.py --mode replay --replay fleetlog_survey_demo.npz
```

Stage 2 runs by itself, but it is also a separate script. This turns a motor log into positions:

```bash
.venv/Scripts/python motors_to_positions.py fleetlog_survey_demo_motors.npz
```

This prints where every drone was, and its motor power, 30 and 62.5 seconds into the flight:

```bash
.venv/Scripts/python motors_to_positions.py fleetlog_survey_demo.npz --at 30 62.5
```

This writes a table with every drone at every whole second, for a spreadsheet:

```bash
.venv/Scripts/python motors_to_positions.py fleetlog_survey_demo.npz --csv positions.csv
```

`--at` and `--csv` accept either log, but with the motor log they compute the positions first. `--out FILE` picks where the positions are saved.

You can't edit a motor log to try "what if". Stage 2 has no flight controller to correct anything, so a drone given even slightly different power, wind or weight drifts off and crashes.

### Fleet files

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
| `search: {center, radius, lane, speed, expected}` | Expanding square, looking for `markers`; stops early once `expected` are found (0 = never) | What it found, when and where |
| `track: {target, center, radius, lane, speed, duration, circle, ceiling}` | Searches like `search`, then [follows or circles](#following-and-circling) one or more markers for `duration` seconds in view | Seconds followed, how far away it was on average, and how often it saw all its targets |
| `patrol: {perimeter, laps, speed}` | Laps around a polygon | Laps flown |
| `relay: {position, speed, duration}` | Holds a point as a radio relay; duration 0 = until the others finish | Share of the time the others were in radio range |
| `script: {steps, speed, altitude}` | Its own list of steps, [see below](#a-script-for-each-drone) | Steps done, and the result of each task |
| none | Waits at its slot. Without a formation: stays on its pad as a spare | |

While split up, the drones of a formation work at different altitudes (`layer_spacing` apart), so paths can cross safely. Two drones that do touch both fall. If a drone of a formation is lost, the rest carry on without it; without a formation, they [take over its task](#when-a-drone-fails). Rotor wash between drones is not simulated.

The roles are for observation and communication only.

#### Markers that walk

```yaml
markers:
  tent: [12, 40]
  hiker: {path: [[25, 35], [-20, 45], [-25, 20]], speed: 1.2}
```

A marker with a `path` walks along it and back again, for as long as the flight lasts. `speed` is 0.1 to 3 m/s, 1 if you leave it out. A marker has no height.

It can also be less predictable, and react to the drones. All of these are optional:

```yaml
  carl: {path: [[45, 20], [30, 40]], speed: 1.2, vary: 0.4, pause: 5, notices: 14, runs: 2.5, hides: [[36, 26]]}
```

| Setting | Meaning |
|---|---|
| `vary` | How much the speed goes up and down, as a share of `speed`, 0 to 0.9. A new speed every 4 s |
| `pause` | Seconds it stands still at every corner and at both ends |
| `notices` | Distance in m at which it notices a flying drone and runs. The drone's height counts, so a drone higher than this is never noticed |
| `runs` | Its running speed, up to 3 m/s. Twice `speed` if left out |
| `hides` | Places it runs to, always the nearest. Once there, no camera can see it. Without any, it runs about in the open, within 10 m of its path |

It walks on when no drone has been near for 5 s. After 30 s it comes out even with a drone overhead, and then ignores drones for 15 s. `runs` and `hides` need `notices`.

#### Following and circling

```yaml
role: {track: {target: tent, center: [-30, 22], radius: 10, circle: 4.5, duration: 60}}   # circle something that stands still
role: {track: {target: [anna, ben], center: [0, 25], radius: 16, ceiling: 30}}            # stay close to both
```

- `target` is one name or up to six. Left out, it is the first marker the drone sees.
- `circle` is the radius of a circle around targets that stand still, flown with the nose towards the middle. While they walk, the drone stays above them. 0 means never circle. The camera has to keep the target in view, so from 10 m up the radius can be at most 4.8 m. A bigger one is refused, and the message names the limit.
- With two targets the drone stays in the middle between them, and with more, where the farthest one is as near as possible.
- If they don't fit into the view, it climbs, up to `ceiling` (default 30 m). In a formation it can't climb, because the height belongs to its layer.
- If they don't fit even then, it flies back and forth between them.
- `duration` counts seconds in view, averaged over the targets: seeing one of two for 10 s counts as 5 s.

- A tracking drone only knows what cameras have seen. Any drone that has the target in view reports it to all trackers.
- If the target gets out of view, the drone flies to where it should be by now, then looks around in a widening spiral, there and around `center` in turn.
- With several targets it looks for a lost one for 20 s, then follows the others and tries again later.
- It gives up after flying its search pattern three times without finding the target.
- A target that hides at every approach is hard to follow: the drone can only wait for it to come out. Fly higher than `notices` to stay unnoticed.
- `fleets/tracking_demo.yaml` and `fleets/targets_demo.yaml` are complete examples.

#### When a drone fails

```yaml
failures: {A1: 28, A4: 45}      # A1's motors stop 28 s into the flight, A4's at 45 s
```

or

```yaml
failures: {random: 2, seed: 7}  # two drones, at random moments while they work
```

All four motors stop and the drone falls. The same `seed` always gives the same failures. A drone that is on the ground at its time fails as soon as it is in the air.

Without a formation (`type: none`), the controller then gives what is left of the task to the drone that can finish it soonest:
- A survey continues at the lane where it stopped, a patrol at the next corner, a search or tracking where the target was last seen.
- A drone without a role is a spare: it takes off when it is needed. Others take the task on after their own.
- A lost relay comes first. If no drone is idle, one drops its own task at once to replace it, and that task is given to someone else in turn. The last working drone never does this.
- Collisions count too: the tasks of drones lost that way are also taken over.
- In a script, tasks and the points flown to continue where they stopped. A circle, flip, turn or hover that was interrupted starts again.

The result says, for each dropped task, how far it was, who finished it and how long that took. The last line counts them. A flight that lost a drone still ends as `CRASHED` (exit code 1), even if every task was finished.

- Batteries are not considered when choosing who takes over.
- Drones falling, or lying on the ground, are not avoided.
- In a formation, failures happen but nobody takes over.
- `fleets/takeover_demo.yaml` is a complete example.

#### A script for each drone

```yaml
name: crossing
formation: {type: none, altitude: 10}
min_distance: 3
radio_range: 80
drones:
  - name: C1
    pad: [0, 0]
    role:
      script:
        steps:
          - goto: [-20, 40, 10]
          - survey: {area: [[-20, 25], [0, 45]], lane: 8}
          - hover: 4
  - name: C2
    pad: [5, 0]
    role:
      script:
        speed: 4
        altitude: 12
        steps:
          - goto: {position: [20, 30, 12], heading: 90}
          - flip: roll
          - circle: {center: [12, 40], radius: 6, laps: 2}
```

| Step | What it does |
|---|---|
| `goto: [x, y, z]` | Flies to a point, 3 to 100 m high. Long form: `{position, speed, heading}` |
| `hover: seconds` | Holds the position |
| `yaw: degrees` | Turns to a heading (0 = east, 90 = north) |
| `circle: {center, radius, laps, speed, direction, face_center}` | Circles around `[x, y]` at the present height |
| `flip: roll` or `flip: pitch` | Waits until nobody is near, then flips. Needs 4 m of height |
| `survey`, `search`, `track`, `patrol`, `relay` | A role from the table above, at the present height. `relay` needs a `duration` here |

- Unlike in single-drone missions, coordinates are world metres, not relative to the drone's own start.
- Take-off, the flight home and landing are added by themselves.
- `speed` (default 3 m/s) applies to every step that doesn't set its own. `altitude` is the take-off height.
- Scripts also work inside a formation: they then run between the split and the regrouping.
- `fleets/crossing_scripts.yaml` is a complete example.

#### Keeping a minimum distance

`min_distance` is how close two drones may come, centre to centre: 1 to 20 m, 2 m if you leave it out. Five times a second each drone tells all others in radio range where it is, how fast it is going and where it is heading. A drone that would come too close changes its velocity by the least that keeps the distance, and returns to its task as soon as it can.

- Drones on equal terms each make half the detour. One that is working on the spot stays, and the one passing goes around. One that is taking off, landing or flipping can't dodge, so all others keep clear of it.
- If two drones want the same spot, one waits for the other. After 10 s of waiting it asks for right of way.
- The result lists how often each drone avoided others, and the closest approach of the whole flight. The selected drone's step shows whom it is avoiding.
- Pads, and slots of a formation, must be 0.7 m further apart than `min_distance`. The radio must reach at least 32.7 m plus `min_distance`. Otherwise the fleet is refused.
- A formation without scripts doesn't need it, because of the altitude layers. Set `min_distance` to switch it on there too, for the part of the flight where the drones are split up.
- Each dodge is the smallest possible at that moment; whole routes are not planned to be optimal. The time lost against flying alone is 1.3% in `crossing_scripts.yaml`, and 6–10% for 10 drones in 40 × 40 m.
- The simulated radio is perfect: within range no message is lost or late. Real ones are not.
- A drone dodges and then carries on with its script. Its plan only changes when it takes over a task. If it is held up for too long, it gives up that step, and the result notes it.
- It held in every test: 23 random crowds with a 3 m minimum in wind and gusts, the tightest with 10 drones in 20 × 20 m, never came closer than 3.16 m. It can't be promised for every possible case, because a space can always be too small for the drones in it. Check the closest approach in the result.

#### Settings

Settings you leave out get a default; the ones you may want to change:

| Setting | Meaning | Default |
|---|---|---|
| `formation: type` | One of the shapes above, or `none` | `wedge` |
| `formation: spacing` | Distance between neighbours, 2 to 50 m | 4 |
| `formation: altitude` | Formation height and lowest layer, 3 to 100 m | 10 |
| `formation: heading` | Direction the formation faces, degrees | 90 (north) |
| `formation: speed` | 0.5 to 4 m/s | 3 |
| `formation: layer_spacing` | Height between drones once split up, 1.5 to 20 m | 2 |
| `min_distance` | Distance the drones keep by avoiding each other, 1 to 20 m | off in formations without scripts, otherwise 2 |
| `deploy_at` | Where the formation splits up | above the pads |
| `markers` | Things to find: `name: [x, y]`, or [walking](#markers-that-walk) | none |
| `failures` | [Which drones fail](#when-a-drone-fails), and when | none |
| `radio_range`, `camera_fov` | Radio reach in m; camera angle in degrees | 60, 60 |
| `time_limit` | Longest flight, in simulated seconds | 600 or more, by height |
| `physics_hz`, `firmware_hz` | Simulation rates | 500, 250 |

Pads must be at least 2 m apart.

## 4. Recordings, replay and plots

There are two kinds of recording to watch (fleets also keep a [motor log](#the-two-logs)):

| | Telemetry CSV | Fleet position log |
|---|---|---|
| File | `telemetry_<name>.csv` | `fleetlog_<name>.npz` |
| Holds | One drone in detail: truth, estimates, setpoints, motors | Every drone's movement and what it was doing |
| Good for | Graphs, spreadsheets, replaying one drone | Watching a whole fleet |
| Made by | Headless missions, headless fleets of up to 8, or `--telemetry FILE` | Every fleet flight, from its motor log |

Add `--telemetry flight.csv` to record a manual, mission or fleet flight. It is written when you close the window, or for fleets as soon as the flight is computed. Fleets write one file per drone, such as `flight_A1.csv`. If you restart a flight with `Backspace`, only the last attempt is recorded.

```bash
.venv/Scripts/python main.py --mode replay --replay telemetry_demo.csv
```

```bash
.venv/Scripts/python plot_flight.py telemetry_demo.csv --show
```

The plot is saved next to the CSV as a PNG; `--out FILE` picks another name and `--show` also opens it. It compares the true flight (solid) with the flight controller's estimate (dashed) and its target (dotted).

## 5. Weather, battery and the drone itself

| Option | Effect | Works with |
|---|---|---|
| `--wind 4,2,0` | Steady wind towards the east, north and up, m/s. Write `--wind=-4,0,0` if it starts with a minus | everything but replay |
| `--gusts 1.5` | Turbulence strength, m/s | everything but replay |
| `--altitude 2500` | Take off from 2500 m above sea level, where thinner air gives less thrust | everything but replay |
| `--battery` | Turn on the battery model, so the drone weakens as it drains | everything but replay |
| `--config FILE` | Use another drone description | everything |

These win over the `environment:` block in a mission or fleet file, which in turn wins over the config file.

`config/drone_default.yaml` describes the drone: mass, motors, drag, sensor noise, controller gains. To try a different drone, copy it, edit the copy and pass it with `--config`. It must have 4 motors.

## 6. All options

| Option | Use |
|---|---|
| `--mode demo\|manual\|mission\|fleet\|replay` | What to run |
| `--flight-mode raw\|angle\|position` | Starting mode for `manual` |
| `--mission FILE` | Mission file, `.yaml` or `.py` |
| `--fleet FILE`, `--setup` | Fleet file; open it on the Plan page instead of computing it at once |
| `--port N`, `--no-browser` | Port of the fleet page (8000 if left out); only print its address, don't open it |
| `--log FILE` | Where to save a fleet's position log; the motor log goes next to it |
| `--replay FILE` | Recording to watch, `.csv` or `.npz` |
| `--telemetry FILE` | Record CSV data |
| `--headless` | No graphics (missions and fleets) |
| `--wind`, `--gusts`, `--altitude`, `--battery`, `--config` | See section 5 |
| `--auto-exit S`, `--screenshot FILE`, `--keys SCRIPT` | Unattended runs of the 3D window with scripted keys, for testing |
| `--help` | Short version of this list |

Headless runs exit with 0 if the flight was completed, 1 if a drone crashed or time ran out, and 2 if a file could not be loaded.

## 7. When something looks wrong

| What you see | Why, and what to do |
|---|---|
| The drone doesn't react | Press `X` to arm. In ANGLE and POSITION, then wait about 2 s for the GPS fix |
| "The C++ firmware (or physics) has not been built" at the start | Run the [installation](../README.md#setup) again. It needs a C++ compiler |
| The fleet page doesn't open, or its port is in use | Open the address that is printed. If the app is already running, close it with `Ctrl+C`, or add `--port 8001` |
| It flips over at once | You are in RAW mode. Press `Backspace`, then `M` for ANGLE |
| It stays frozen after a crash | Crashed drones don't recover. Press `Backspace` |
| A replay is refused because it "holds motor power" | You picked the `_motors` file. Replay the one without `_motors`, or make it with `motors_to_positions.py` |
| `motors_to_positions.py` warns that drones end elsewhere | The physics or an included package changed since the motor log was made. Simulate the fleet again |
| A fleet or mission file is refused | The message names the setting and what it should be |
