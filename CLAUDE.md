# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

3D quadcopter simulator: flight-controller firmware and physics in C++, missions, fleets and the apps in Python. The drone is flown the way a microcontroller flies it: by commanding its 4 brushless motors (0..1, like PWM/DShot). The physics covers gravity, altitude-dependent air density, and wind. There are two ways to fly it:
- **Manual keyboard control.** `M` cycles between three flight modes:
  - **RAW**: each key drives one motor directly.
  - **ANGLE**: self-levelling, with altitude and heading hold.
  - **POSITION**: GPS-style hold; releasing the keys stops the drone where it is.
- Scripted **missions** from YAML files in `missions/`, or from a Python file defining `mission(m)`.
- **Fleets** flown by one coordinator, from `fleets/*.yaml` or the browser app: any number, always computed first and then played back in the browser.

The project is built in stages, following the plan in `docs/PLAN.md`.
- All stages 0–8 are done. Stage 8 added: telemetry plots, telemetry recording from the viewer, the F1 live-tuning panel, replay, motor-failure injection, ground effect, and an optional battery model.
- Deliberately not done: gamepad input (untestable here).
- `docs/USAGE.md` is the user-facing guide to every mode, key, option and file format. Keep it in sync when adding any of them; a test checks that it names every command-line option. `README.md` only introduces the project and links there.
- `docs/report/` holds the LaTeX project report; the built copy is `docs/Drone_Sim_Report.pdf`.
  - Every figure and every measured number in it comes from `docs/report/figures/make_figures.py`, which writes the PDFs plus `results.tex`: `\Res...` macros used in the prose. Never type a measured number into the `.tex` by hand.
  - Regenerate one figure with `python docs/report/figures/make_figures.py circle`, or only the macros with `... none`. Then run `cd docs/report && latexmk -pdf main.tex`, using MiKTeX with biber.
  - The screenshots (`shot_*.png`) are not made by the script. `shot_setup`, `shot_fleet` and `shot_crowd` show the browser pages (Playwright, 1280x720 at scale 1.5).
  - `siunitx` is broken on this MiKTeX, so use the report's `\unit{}` macro.
  - On Linux: `apt-get install --no-install-recommends texlive-latex-extra texlive-pictures texlive-bibtex-extra texlive-fonts-recommended texlive-science lmodern latexmk biber`, then `latexmk -pdf main.tex` as above.
  - `make_figures.py crowds` flies random crowds on 4 processes (about 15 s). Rerun it after changing the avoidance; `docs/DESIGN.md` and `docs/USAGE.md` quote its numbers too.
  - `make_figures.py fleet_cost` measures wall time, so run it with nothing else running. Its numbers belong to whichever machine ran it, and the Performance section names that machine.
  - The report quotes test counts per module and in total (Results chapter, abstract, conclusion, appendix); recount them with `pytest --collect-only -q` when tests are added.
  - Copy `main.pdf` to `docs/Drone_Sim_Report.pdf` after rebuilding.
- `docs/REPO_MAP.md` holds Mermaid diagrams of the modules, classes and functions and who uses whom. It is generated: after changing the code run `python docs/repo_map/build.py` (needs `pip install jedi`, about 20 s). Its docstring explains the arrows and `traced.json`. New modules go into `PARTS`. It reads Python only: the C++ and the page's JavaScript are not in it.
- `docs/DESIGN.md` explains the architecture, the design decisions and the physics and control equations.
  - Update it when you change a model, a loop structure, or a default that it quotes; it cites config values and measured results.
  - Its mermaid diagrams can be checked with `npx @mermaid-js/mermaid-cli -i docs/DESIGN.md -o .scratch/x.md`.

## Commands

Use the venv in `.venv/`. The commands are written for Windows; on Linux and macOS the interpreter is `.venv/bin/python`. `README.md` and `docs/USAGE.md` assume an activated venv instead (`python main.py ...`), so that they fit every system.

```bash
python -m venv .venv && .venv/Scripts/python -m pip install -e ".[viz,plot,dev]"   # setup; compiles the firmware and the physics (needs a C++ compiler). Repeat after every C++ change
.venv/Scripts/python -m pytest                                     # all tests (~30 s; faster with pytest-xdist and -n4)
.venv/Scripts/python -m pytest -m "not flight"                     # skip slow closed-loop flights
.venv/Scripts/python -m pytest tests/test_mixer.py::test_idle_floor   # one test
.venv/Scripts/python main.py                                       # 3D demo: fall, brake, open-loop hover
.venv/Scripts/python main.py --mode manual [--flight-mode raw|angle|position]
.venv/Scripts/python main.py --wind 4,2,0 --gusts 1 --altitude 2500   # environment overrides (any mode)
.venv/Scripts/python main.py --mode mission --mission missions/demo.yaml            # watch it in 3D
.venv/Scripts/python main.py --mode mission --mission missions/square.py --headless [--telemetry out.csv]
```

```bash
.venv/Scripts/python main.py --mode manual --telemetry flight.csv     # record from the viewer (written on close)
.venv/Scripts/python plot_flight.py telemetry_demo.csv [--out x.png] [--show]
.venv/Scripts/python main.py --mode replay --replay telemetry_demo.csv
.venv/Scripts/python main.py --mode manual --flight-mode angle --battery   # battery model on
.venv/Scripts/python main.py --mode fleet [--fleet fleets/survey_demo.yaml [--setup | --headless]]   # in the browser; no file = Plan page
.venv/Scripts/python main.py --mode replay --replay fleetlog_survey_demo.npz   # watch a fleet computed earlier
.venv/Scripts/python motors_to_positions.py fleetlog_survey_demo_motors.npz [--at 30 62.5] [--csv positions.csv]   # stage 2 by itself
```

A headless mission prints a step log and its outcome, and writes `telemetry_<mission>.csv` (gitignored). The exit code is 0 for complete, 1 for crashed or timeout, 2 for a mission file or telemetry load error.

Recording rates:
- Headless runs sample telemetry at 50 Hz of sim time.
- The viewer samples once per frame, which is about 30–60 Hz.

To check visuals without a human, run with `--auto-exit SECONDS --screenshot .scratch/x.png` and then open the PNG.
- Add `--keys "1:x 4.5:+space 6.5:-space"` to script key input: `T:KEY` taps, `T:+KEY` holds, `T:-KEY` releases.
- Keys with a space in their name take an underscore: `5:right_arrow`, `6:scroll_up`.
- Times are wall-clock seconds. Expect a few seconds of startup lag while the landscape is generated.
- Stabilized modes wait about 2.5 s of sim time for GPS home before they will take off.
- `.scratch/` is gitignored. Put throwaway debug scripts there too.

## Architecture rules (must hold)

There are three layers, mirroring real hardware. `hal.py` defines what crosses between them.

1. **Physics** (`physics/`, C++17) covers the rigid body, motors, battery, environment, and the **sensor models** (`sensor_suite.cpp`).
   - `src/dronesim/physics/bindings.cpp` makes it the module `dronesim.physics._core`; import from `dronesim.physics`. `payload.py` there (cameras, radio, markers) is Python.
   - It is C++ only for speed, so heap and the standard library are fine. No Python in `physics/`: numpy's random numbers come in through `noise.hpp`.
   - `tests/physics_reference.npz` holds flights of the original Python physics. A deliberate change of the model makes that test fail: record new answers and say so. Motor logs made before such a change no longer replay.
   - Results reach Python as read-only copies: assign to change them (`body.state.omega = ...`). Only `motors.health` and `wind.steady` are live views. `drone.state` itself is live: `copy()` it to keep it.
   - Sensors live here because they need the true state. They turn it into a `hal.SensorReadings`, adding noise, power-up biases, and per-sensor rates: IMU every control tick, baro and mag at 50 Hz, GPS at 10 Hz.
   - Physics never imports `viz` or `firmware`. Its C++ shares only `firmware/math3d.hpp` and the format of the readings (`firmware/sensors.hpp`), never the other way round.
2. **Firmware** (`firmware/`, C++17) covers the estimator, PID, mixer, flight controller, and collision avoidance.
   - It has to stay portable to a microcontroller: fixed-size storage, no heap, exceptions, RTTI or Python in there.
   - `src/dronesim/firmware/bindings.cpp` (pybind11) makes it the module `dronesim.firmware._core`; import from `dronesim.firmware`.
   - `tests/firmware_reference.npz` holds answers of the original Python firmware. A deliberate change of behaviour makes that test fail: record new answers and say so.
   - It sees only `SensorReadings` and outputs motor commands in [0, 1].
   - It never imports `physics`. Its airframe knowledge comes from `firmware/params.py`, built from the config the way an FC is configured from spec sheets.
   - No rendering and no wall-clock time.
3. **Viz** (`src/dronesim/viz/`, Ursina, one drone; `src/dronesim/web/`, browser, fleets). It reads state for display only and never drives the physics timing.

The simulation loop (`sim.py`):
- Physics steps at `sim.physics_hz` (1 kHz). Every `firmware_divider` steps, the sensors are sampled and handed to the `CommandSource`. That source implements `tick(t, dt, sensors) -> commands` and `reset()`. Its commands are clamped and held until the next control tick.
- `Simulation.advance(real_dt)` is the viewer's entry point. It uses an accumulator capped at `MAX_FRAME_TIME`, scaled by `time_scale`, and does nothing while `paused`.
- `run_for(seconds)` is the headless entry point. With the full flight stack one drone costs roughly 0.002 to 0.005 s of wall time per sim second at 1000/500 Hz and 0.004 s at the fleet rates of 500/250 Hz (Linux container; slower on the Windows PC).
- Everything that advances time does so through `run(ticks)`, which goes to C++ for all physics ticks up to the next control tick (fleets: or the next collision check or observation). Don't add Python work per physics tick: fleets depend on that speed.

Command sources:
- `FlightController` (firmware) is itself a `CommandSource`. Pilots set `fc.setpoint` (a `Setpoint`). Each channel picks its own command type:
  - horizontal: `attitude`, `velocity`, `position` (with optional `feedforward_xy` velocity and `accel_feedforward_xy`), or `rates` (acro body rates, used for flips)
  - vertical: `climb_rate`, `altitude`, or `thrust` (open loop, as a multiple of hover thrust)
  - heading: `yaw_rate` or `yaw`
- Moving targets need both feed-forwards. Without the acceleration term, a 5 m circle at 2.5 m/s drifts about 0.35 m outward.
- Rate-type commands move internal hold targets (`hold_xy`, `hold_z`, `hold_yaw`). These are leashed to 2 m from the estimate.
- `control/manual.py` `ManualPilot` wraps a `RawKeyboardControl` and a `FlightController`.
  - The FC's estimator runs in every mode, so mode switches work mid-flight.
  - RAW → stabilized calls `fc.engage()`.
  - Stabilized → RAW copies `fc.motor_command` into RAW so nothing jumps.
- `control/mission.py` `MissionRunner` (both a `CommandSource` and a `PilotUI`) flies a `Mission`, which is a list of `Step` objects.
  - Each step has `start`, `update -> done`, `finish` and a `timeout`. On timeout the runner adds a note and moves on.
  - Completion is judged from `fc.estimate`, never from the true state.
  - A step can set `raw_command` to bypass the FC (`Motors`). Its `finish()` calls `fc.engage()`.
  - Coordinates are metres from home, ENU. Headings are degrees with 0 = east, CCW positive.
  - Constructors check every number with `_number`, so a bad mission is refused at load and never in the air.
  - To add a step type, subclass `Step`, set `kind`, and add it to `STEP_TYPES`. YAML and `MissionBuilder` (the Python API) pick it up automatically.
  - Environment precedence: config file < mission `environment:` block (`wind`, `gusts`, `altitude`) < CLI flags. The helper is `config.with_environment`.
  - `headless.fly_mission_headless` drives a mission without graphics.
- The viewer takes a `PilotUI` (`viz/app.py` protocol). `ManualPilot`, `MissionRunner`, `RawKeyboardControl`, `PassivePilotUI` and `replay.ReplayPilotUI` implement it.
- `run_viewer(..., tuning=True, telemetry_path=None)`:
  - The F1 panel comes from `control/tuning.py` (`build_tuning_params`). It mutates the live objects directly: `world.env.wind`, `motors.health`, and the gains of the C++ PIDs (`fc.rate_pids[0].gains.kp`).
  - To add a tunable, add a `Param` there. Keep that module free of Ursina imports.
  - Viewer recording uses `atexit`, so the CSV is written however the window closes.
- `replay.ReplaySimulation` subclasses `Simulation`. Its `run()` writes recorded states into the world instead of integrating, and attitude is interpolated as quaternions (Euler interpolation glitches through ±180° during flips).
- Telemetry CSV schema: `telemetry.COLUMNS`. `load_telemetry()` is the reader; it has no matplotlib dependency. `plotting.py` does the plotting.
  - Plot styling: palette slots in fixed order; solid = truth, dashed = estimate, dotted = setpoint; one unit per panel.
- Physics extras:
  - `motors.health` (0..1 per motor) is fault injection. It survives `reset()` on purpose.
  - Ground effect (`aero.ground_effect`) is on by default and capped at 1.25× thrust. `world.hover_command()` stays the free-air value.
  - `Battery` (`physics/drone.cpp`) is off by default (`battery.enabled` or `--battery`). It sets `motors.speed_factor` from the sagging pack voltage.
- The rate-PID roll/pitch `i_limit` (40 rad/s²) is sized so the integrator can trim out a motor that is 20% weak. At 20, ANGLE mode kept a standing 3.5° tilt. A regression test covers this.
  - Keyboard pilots poll held keys every frame (`set_held`) because Ursina mangles modifier events.
  - Keep `control/` free of Ursina imports so it stays unit-testable.

Flight controller cascade (`firmware/flight_controller.cpp`):
- Position P → velocity PID → acceleration → thrust vector (tilt limit) → attitude quaternion P → rate PID → torque (`I·α + ω×Iω`) → `Mixer`.
- The mixer works in physical units: allocation pseudo-inverse, then `u = sqrt(T/T_max)`. When saturated it gives priority to roll/pitch, then yaw, then collective.

FC states:
- Arming starts in `landed`, with motors at idle.
- Takeoff requires `estimator.home_ready`: the first 25 baro and 20 GPS samples are averaged into home.
- Landing is detected when the drone wants to go down but is stuck with collective < 60% of hover for 0.5 s.

Estimator (`firmware/estimator.cpp`):
- Attitude uses a Mahony filter.
  - The tilt reference is the accelerometer vs. (GPS-derived acceleration + g). Without the GPS term, a tilted, accelerating quad believes it's level and over-tilts by about 5°.
  - Gyro bias is learned only when the attitude error is under 3°, which prevents windup.
- Position, velocity and accel bias use one 3-state Kalman filter per world axis. Baro corrects z; GPS corrects x/y position and all velocities.
- Horizontal accelerometer bias is unobservable. It limits tilt accuracy to about |bias_xy|/g (0.3–0.5° with default noise), and tests assert against that floor.

Fleets (`src/dronesim/fleet/`):
- `FleetSimulation` steps one `Simulation` per drone in lockstep (both share `sim.FixedStepLoop`). Gust seed is shared, sensor seed differs per drone. It checks mid-air collisions and calls its `FleetListener` with losses and 5 Hz payload observations.
- `Coordinator` is that listener, and the only controller. It builds one `Mission` per drone and flies it with a normal `MissionRunner`.
  - It knows only `fc.estimate` plus pad positions, never the true state. What a camera or radio would report comes from `physics/payload.py` through `FleetObservation`.
  - In formation, separation is by construction: slot spacing in formation, one altitude layer per drone otherwise, and a `Sync` before every switch between the two. Keep that when adding phases.
  - With `min_distance` set (always for `formation: type: none` and for scripts), each drone's `FleetRunner` also avoids the others by radio beacons while its `Phase(avoid=True)` is on. `firmware/avoidance.cpp` holds the rule (3D ORCA). Both drones of a pair must compute from the same two beacons, including their own; using fresher own data breaks the distance. A drone with right of way may only do what its last beacon announced (`CREEP`), and distances are judged at the closest moment within `LAG`, not after it. Steps in `FleetRunner.CANT_DODGE` have right of way, so precede them with a `WaitClear`.
  - After changing anything there, test random crowds in the full physics, not only pairs: `tests/test_avoidance.py`.
  - Lost drones are dropped from every `Sync`.
  - Without a formation, a lost drone's task goes to another drone (`Coordinator._hand_out`; `Phase(task=owner)` says whose task is being flown). Roles hold the state of the task, not of the drone: `steps(ctx)` must return only what is left, and `leave_off(position)` must record where it stopped. Test with `tests/test_takeover.py`.
- Fleets are never flown live. Nothing in `fleet/` may assume a maximum size: keep algorithms polynomial and give timeouts that grow with the layer height. `SMALL_FLEET` only decides drawing detail and default CSVs.
- A fleet flight has two stages (`fleet/motor_log.py`), run by both the browser app's `Job` and the headless CLI:
  1. `headless.FleetRun` flies it in slices (`work(wall_seconds)`) while `MotorLogRecorder` logs every motor command at every control tick.
  2. `PositionRun` feeds that log to the same physics, without sensors, firmware or coordinator, and gives the position log (`fleet/flight_log.py`).
  - Stage 2 is open loop, so it must be bit-exact: fleet commands are rounded to `COMMAND_STEPS` (16 bits) in the simulation itself, and the log stores the full config. Anything new that changes the physics during a flight (payload drops) must be logged too, or follow from the fleet config as `failure_times` does, or stage 2 diverges; `end_error` checks for that.
  - The browser app reads them. If it needs something new, record it in the logs (bump their versions).
- Roles live in `fleet/roles.py`. To add one, subclass `Role`, set `kind`, `defaults`, `setup`, `reset`, `path`, `report` and, if it isn't just a path, `steps`, `leave_off` and `time_left`, and add it to `ROLES`; the loader and the Plan page pick it up. Roles are non-weapon by decision.
- Markers that react (`physics/payload.MovingMarker`) depend only on the seed and the drones' true positions at each step, so stage 2 repeats them exactly. Keep it so: no other source of randomness or state. `FlightLog.targets` stores where they were for the replay (log version 2; version 1 still loads). Test with `tests/test_takeover.py`. `Script` chains steps and other roles; add new script steps in `Script._item`, `path` and `steps`.
- `FleetConfig` validates everything on construction and raises `FleetConfigError`; `fleet_to_dict` is its inverse.
- The browser app is `src/dronesim/web/`, with no dependencies besides the included `static/vendor/three.min.js` (three.js r188 and OrbitControls, bundled with esbuild).
  - `form.py` turns a fleet into text fields and back; validation stays in `FleetConfig`. A new role or setting appears in the form by itself if it is in the role's `defaults`; add a label in `plan.js`. A new fleet-wide setting goes into `PLAIN_FIELDS` and `plan.js`.
  - `app.py` holds everything the page can do, without HTTP. `server.py` only listens on this computer; keep its `Host` and JSON checks, they keep other web sites out.
  - `static/playback.js` is free of page code so that `tests/test_web.py` can run it in Node.js. World coordinates are used unchanged in three.js (`camera.up` is z).
  - No build step for the JavaScript: reload the page. Check it with Playwright (Chromium needs `--use-gl=swiftshader` without a GPU).
- On Linux without a display, run the viewer under `xvfb-run -a -s "-screen 0 1280x720x24"`.

## Conventions

- SI units everywhere.
- World frame is ENU with z up. Body frame is FLU (x forward, y left, z up). Angular rates are in the body frame.
- Attitude is a quaternion `[w, x, y, z]` rotating body to world. Euler angles are ZYX `(roll, pitch, yaw)`.
  - Positive pitch is nose **down**, because of the FLU axes.
  - Positive roll puts the right side down.
  - Positive yaw turns left (CCW from above).
- Quaternion and rotation helpers live in `src/dronesim/math3d.py` for Python and `firmware/math3d.hpp` for C++.
- `RigidBody.step()` adds gravity itself. Callers pass thrust as `force_body` and drag or other world forces as `force_world`.
- `PhysicsWorld` (`physics/world.cpp`) is the physics entry point. `step(motor_command, steps=1)` does the following:
  - evolves the gusts
  - samples density, gravity and wind at the drone's height
  - applies drag based on airspeed
  - steps `DronePhysics` (motors + rigid body)
- `world.wind`, `world.density`, `world.density_ratio` and `world.hover_command()` serve the HUD and tests.
- Altitude above sea level = `environment.ground_altitude` + `position[2]`. The ISA atmosphere uses geopotential altitude.
- Firmware positions are relative to **home** (where it powered up). The firmware never knows the absolute altitude.
- Randomness is seeded and reproducible: `environment.wind.seed` for gusts, `sensors.seed` for sensor noise and biases.
- Default motor order: 0 = front-right (CCW), 1 = rear-left (CCW), 2 = front-left (CW), 3 = rear-right (CW). A CCW rotor yaws the frame CW, and vice versa. The mixer, physics and HUD labels (`MotorSlot.position_label`) all derive from `motor.layout`.
- `position[2]` is height above ground, and the ground is the plane z = 0. A crashed body stays frozen until `reset()`, and its rotors are forced to stop (prop strike).
- All tunable parameters live in `config/drone_default.yaml`: airframe, motors, aero, ground, environment, sensor noise, firmware gains and limits.
  - `config.py` loads them into frozen dataclasses with the generic `_build`, which rejects missing or unknown keys. Exactly `MOTOR_COUNT` = 4 motors: recordings, logs and the keyboard count on it.
  - Don't hardcode physical constants or gains in modules.
- The landscape (`viz/terrain.py`) is scenery and must not contradict the flat physics ground: keep it flat and empty within `clear_radius`. Pass large meshes to Ursina as `array`s (`_mesh`), never as lists.
- Viz never uses Ursina's Euler `rotation` or `position` for physics objects. Convert through `viz/transforms.py` (`to_ursina`, `panda_matrix_rows`) and `drone_model.set_local_transform`.
  - Ursina is y-up and left-handed. Physics (x, y, z) maps to Ursina (x, z, y).
  - Ursina's `camera.fov` is horizontal.
- Every physics, firmware, or controller feature gets a headless pytest that checks physically meaningful behavior.
  - Closed-loop flight tests use the helpers in `tests/conftest.py` (`airborne`, `flight_sim`, `hold_position`, `sample`) and are marked `flight`.
- Use the Edit tool for any change to code that contains backslash escapes such as `"\n"`. Scripted find/replace patches (Python heredocs) have turned `"\n"` into a real line break three times here, even with doubled backslashes. After any scripted patch, `python -c "import ast; ast.parse(open(f).read())"` the file.
