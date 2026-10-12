# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

3D quadcopter simulator in Python. The drone is flown the way a microcontroller flies it: by commanding its 4 brushless motors (0..1, like PWM/DShot). The physics covers gravity, altitude-dependent air density, and wind. There are two ways to fly it:
- Manual keyboard control, in **RAW** mode (per-motor commands) or **STABILIZED** mode (stick commands go through the flight controller). Toggle between them with `M`.
- Scripted **missions** from YAML files in `missions/`, or from a Python mission API.

The project is built in stages, following the plan in `docs/PLAN.md`. Stages 0–3 are done: the skeleton, the rigid-body physics, the motor/propeller model, and the environment (atmosphere, gravity, wind, drag).

## Commands

Windows. Use the venv in `.venv/`.

```bash
python -m venv .venv && .venv/Scripts/python -m pip install -e ".[viz,plot,dev]"   # setup
.venv/Scripts/python -m pytest                                     # all tests
.venv/Scripts/python -m pytest tests/test_config.py::test_default_config_loads   # one test
.venv/Scripts/python main.py                                       # 3D demo: fall, brake, open-loop hover
.venv/Scripts/python main.py --wind 4,2,0 --gusts 1 --altitude 2500   # environment overrides (any mode)
.venv/Scripts/python main.py --mode manual                         # keyboard: RAW motor control
.venv/Scripts/python main.py --mode mission --mission missions/demo.yaml [--headless]   # (Stage 7+)
```

To check visuals without a human, run with `--auto-exit SECONDS --screenshot .scratch/x.png` and then open the PNG.
- Add `--keys "1.5:x 1.6:h 1.7:+space 2:-space"` to script key input: `T:KEY` taps, `T:+KEY` holds, `T:-KEY` releases.
- Times are wall-clock seconds. `.scratch/` is gitignored. The run prints real time vs. sim time. Expect about 1 s of startup lag; after that the sim keeps real time.

## Architecture rules (must hold)

The code has three layers. They mirror real hardware, so keep them strictly separate:

1. **Physics** (`src/dronesim/physics/`) covers the rigid body, motors, and environment (atmosphere, wind).
   - It never imports `viz`, so it must run headless.
2. **Firmware** (`src/dronesim/firmware/`) covers sensors, estimator, PID, mixer, and flight controller.
   - It reads **only** simulated sensor outputs (noisy IMU/baro), never the true physics state.
   - It outputs 4 motor commands in [0,1].
   - Write it as if it will be ported to C for an MCU: no rendering and no wall-clock time.
3. **Viz** (`src/dronesim/viz/`) uses Ursina.
   - It reads state for display only and never drives the physics timing.

Supporting modules:
- The viewer takes a `PilotUI` object (`viz/app.py` protocol): `mode_name`, `help_text()`, `info_lines()`, `on_key()`, `watched_keys()`, `set_held()`. `RawKeyboardControl` is both a `CommandSource` and a `PilotUI`. `PassivePilotUI` is for non-interactive runs.
  - Keyboard controls poll held keys every frame (`set_held`) rather than tracking press/release events, because Ursina mangles modifier combinations.
  - Continuous adjustments are integrated in `tick()` in sim time.
  - Keep `control/` free of Ursina imports so it stays unit-testable.
- `control/` holds the input sources (keyboard, mission runner). They produce either setpoints for the firmware or raw motor commands, the latter for RAW mode and `motors:` mission steps.
- `sim.py` owns the fixed-step loop:
  - Physics steps at `sim.physics_hz` (1 kHz).
  - Firmware ticks every `sim.firmware_divider` physics steps.
  - Rendering pulls from an accumulator: `Simulation.advance(real_dt)`, capped at `MAX_FRAME_TIME`, scaled by `time_scale`, and does nothing while `paused`.
  - The command source implements `tick(t, dt) -> 4 commands` and `reset()` (`CommandSource` protocol). Its output is clamped and then held between control ticks.

## Conventions

- SI units everywhere.
- World frame is ENU with z up. Body frame is FLU (x forward, y left, z up). Angular rates are in the body frame.
- Attitude is a quaternion `[w, x, y, z]` rotating body to world. Euler angles are ZYX `(roll, pitch, yaw)`. Positive pitch is nose **down** because of the FLU axes.
- Quaternion and rotation helpers live in `src/dronesim/math3d.py`, shared by physics and firmware. Don't duplicate them.
- `RigidBody.step()` adds gravity itself. Callers pass thrust as `force_body` and drag or other world forces as `force_world`.
- `physics/world.py` `PhysicsWorld` is the physics entry point for the rest of the sim.
  - `step(motor_command)` advances one tick. It evolves the gusts, samples density, gravity and wind at the drone's height, applies drag based on airspeed, then steps `DronePhysics`, which is the motors plus the rigid body.
  - `world.wind`, `world.density` and `world.density_ratio` hold the latest samples, for the HUD and telemetry.
  - `world.hover_command()` gives the hover throttle at the current altitude.
- Altitude above sea level = `environment.ground_altitude` + `position[2]`. The ISA atmosphere uses geopotential altitude.
- Gusts are seeded by `environment.wind.seed`, so runs are reproducible. Pass `seed=` to `PhysicsWorld` to vary them.
- Default motor order: 0 = front-right (CCW), 1 = rear-left (CCW), 2 = front-left (CW), 3 = rear-right (CW). A CCW rotor yaws the frame CW, and vice versa.
- `position[2]` is height above ground, and the ground is the plane z = 0. A crashed body stays frozen until `reset()`, and its rotors are forced to stop (prop strike).
- All tunable parameters (mass, inertia, motor constants, layout, aero, rates) live in `config/drone_default.yaml`. `src/dronesim/config.py` loads them into frozen dataclasses. Don't hardcode physical constants in modules.
- Motor numbering and spin directions are defined by `motor.layout` in the config (X-frame). The mixer and the physics must both derive geometry from it.
- Viz never uses Ursina's Euler `rotation` or `position` for physics objects. Convert through `viz/transforms.py` (`to_ursina`, `panda_matrix_rows`) and `drone_model.set_local_transform`.
  - Ursina is y-up and left-handed. Physics (x, y, z) maps to Ursina (x, z, y).
  - Ursina's `camera.fov` is horizontal.
  - A color with alpha passed to an `Entity` constructor renders translucent without anything else needed.
- Every physics, firmware, or controller feature gets a headless pytest that checks physically meaningful behavior, for example free fall matching ½gt², or hover thrust equal to weight.
