# Drone Simulator — Staged Development Plan

## Context
The `Drone_Sim` folder is currently empty, so this is a new project. The goal is a **3D quadcopter simulator in Python** with visuals. The drone is controlled the way a real microcontroller controls it: by sending commands to its 4 brushless motors. The physics covers gravity, altitude effects and wind. There are two ways to fly it:
1. **Scripted maneuvers:** a mission file describes what the drone should do.
2. **Manual keyboard control**, switchable between:
   - **Raw mode:** keys set each motor's speed directly.
   - **Stabilized mode:** keys give throttle, roll, pitch and yaw commands, and the flight controller turns them into motor speeds.

Decisions made: Python, full 3D, both manual modes.

## Core design principle
Keep three layers strictly separate, like real hardware:

```
 [Inputs: keyboard / mission script]
              │ setpoints or raw motor cmds
              ▼
 [Firmware]  flight_controller  ── runs at fixed MCU rate (e.g. 500 Hz)
   reads ONLY simulated sensors (noisy IMU, baro), outputs motor cmds 0..1
              │ motor commands (like PWM/DShot)
              ▼
 [Physics]   motors → rigid body ← environment (gravity, air density, wind)
   fixed step (1 kHz), no knowledge of rendering
              │ state
              ▼
 [Visuals]   renderer + HUD (reads state only, ~60 FPS)
```

- The physics never imports the renderer, so it can run headless for tests and fast simulation.
- The firmware never reads the true state, only the sensor outputs. This keeps it realistic, and the code could later be ported to C for a real MCU.
- The simulation loop uses a fixed timestep with an accumulator. Physics steps at 1 kHz, firmware ticks every N physics steps, and rendering is decoupled from both.

## Tech stack
- Python 3.11+ with `numpy` for the math.
- `ursina` (built on Panda3D) for the 3D view and keyboard input. It's simple and needs little boilerplate.
- `pyyaml` for mission files.
- `pytest` for tests.
- `matplotlib` for plotting telemetry after a flight.

## Project layout
```
Drone_Sim/
  pyproject.toml / requirements.txt
  config/drone_default.yaml      # mass, arm length, inertia, motor/prop constants, PID gains
  missions/*.yaml                # scripted maneuvers
  src/dronesim/
    physics/  rigid_body.py  motor.py  environment.py  (atmosphere, wind)
    firmware/ sensors.py  estimator.py  pid.py  mixer.py  flight_controller.py
    control/  keyboard.py  mission.py
    viz/      app.py  hud.py
    sim.py           # fixed-step loop wiring everything together
    telemetry.py     # CSV logging
  main.py            # CLI: --mode manual|mission --mission file --headless
  tests/
```

---

## Stage 0: Project skeleton
- Set up `pyproject.toml`, the venv, dependencies, the package layout, `pytest` config and `git init`.
- Add a config loader that reads `drone_default.yaml` into a dataclass.
- Write a **CLAUDE.md** containing the run and test commands and the layering rules above.
- **Done when:** `pytest` runs (with 0 tests) and `python main.py --help` works.

## Stage 1: Rigid-body physics (headless)
- 6-DOF state: position, velocity (world frame), attitude quaternion, and angular rate (body frame).
- Equations of motion:
  - Linear: `m·a = R·F_body + m·g + F_drag`
  - Rotational: `I·ω̇ = τ − ω × Iω`
- Integrate with RK4, or semi-implicit Euler at 1 kHz. Normalize the quaternion after each step.
- Ground contact: z ≥ 0 with a simple ground model (velocity clamped plus friction), and a landed/crashed flag.
- **Tests:** free fall matches `½gt²`. A constant torque gives the expected angular acceleration. Energy stays bounded when there is no input.

## Stage 2: Brushless motor and propeller model
- Each motor takes a command `u ∈ [0,1]` and turns it into a target RPM: `ω_target = u·ω_max`. The real RPM follows with a first-order lag `τ_m ≈ 20–50 ms` to model spin-up delay.
- Thrust is `T = k_T·ρ/ρ0·ω²`. Reaction torque is `Q = k_Q·ρ/ρ0·ω²`, and its sign depends on spin direction (CW or CCW).
- Use an X-quad geometry. Motor thrusts produce the total thrust plus roll and pitch torques through the arm length. Reaction torques produce yaw.
- Optional: battery voltage sag that scales `ω_max`.
- **Tests:**
  - At hover command, thrust balances weight.
  - Differential commands produce a torque with the correct sign on each axis.

## Stage 3: Environment (gravity, altitude, wind)
- Gravity is a constant 9.81 m/s². Optionally make it vary slightly with altitude.
- Atmosphere uses the ISA model: air density `ρ(h)` drops with altitude. That reduces thrust and drag, so the drone needs more throttle to hover at high altitude.
- Wind is a steady vector plus gusts, with the gusts modeled as Ornstein–Uhlenbeck noise (a simple stand-in for Dryden turbulence). Wind can optionally get stronger with height.
- Drag uses airspeed, meaning the drone's velocity relative to the wind: `F_drag = −½ρ·C_d·A·|v_rel|·v_rel`. There is also a small rotational damping term.
- **Tests:**
  - The hover throttle at 2000 m is higher than at sea level.
  - Wind with zero thrust makes the drone drift with the wind.

## Stage 4: 3D visualization
- Ursina scene with:
  - a ground grid and sky
  - a quad model made of 4 arms and 4 props, with the props spinning at a speed scaled to their RPM
  - a follow camera, plus a free/orbit camera toggle
  - a trail line behind the drone
  - an arrow showing wind direction
- The sim loop runs physics at a fixed rate inside Ursina's `update()`, using an accumulator.
- HUD readouts:
  - altitude, speed and attitude (roll, pitch, yaw)
  - 4 motor bars (command vs. actual RPM)
  - wind speed, air density and mode
- **Done when:** a demo flight of free fall, then hover from a fixed command, displays correctly.

## Stage 5: Manual RAW motor control
- Keyboard mapping (configurable):
  - `1/2/3/4` + `↑/↓` adjust individual motors.
  - `Q/A, W/S, E/D, R/F` act as per-motor up/down keys.
  - `Space/Shift` raise or lower all motors together.
  - `X` cuts all motors (arm/disarm).
  - `Backspace` resets the drone.
- Motor commands go **straight to the motors**, bypassing the flight controller, so the user feels how unstable an uncontrolled quad is.
- **Done when:** the user can lift off and see the drone tip and fall when the motors are mismatched.

## Stage 6: Firmware (sensors, estimator, flight controller)
- **Sensors** (`sensors.py`), each sampled at its own rate:
  - IMU gyro and accelerometer with noise and bias
  - barometer altitude with noise
  - optional magnetometer for yaw
- **Estimator:** a complementary filter (or Mahony filter) for attitude, and a baro/accelerometer fusion for altitude and vertical speed. It sees only sensor data.
- **Cascaded PID** (`pid.py`) with anti-windup and derivative filtering:
  - Rate loop (inner, 500 Hz): roll, pitch and yaw rate.
  - Angle loop: roll and pitch angle.
  - Altitude/velocity loop (outer): converts altitude setpoints into collective thrust.
  - Position loop (outer, for missions): converts x, y position setpoints into angle setpoints.
- **Mixer** (`mixer.py`): turns thrust + roll/pitch/yaw torques into 4 motor commands, with saturation handling that gives priority to attitude.
- **STABILIZED keyboard mode:**
  - `W/S` pitch, `A/D` roll, `Q/E` yaw, `Space/Shift` climb/descend (altitude hold).
  - `M` toggles between RAW and STABILIZED in flight.
- **Tests:**
  - The drone hovers at a setpoint within ±0.1 m in still air.
  - A step response in roll settles within a set time.
  - In a 5 m/s wind, the drone holds position by tilting into the wind.

## Stage 7: Scripted maneuvers (missions)
- YAML mission format: a list of timed or condition-based steps.
  ```yaml
  wind: {steady: [3, 0, 0], gust_intensity: 1.0}
  steps:
    - arm
    - takeoff: {altitude: 5}
    - hover: {duration: 3}
    - goto: {position: [10, 0, 5], speed: 2}
    - yaw: {heading: 90}
    - circle: {center: [0,0,5], radius: 5, laps: 1}
    - flip: {axis: roll}          # open-loop rate maneuver
    - motors: {cmd: [0.6,0.6,0.5,0.5], duration: 0.5}   # raw MCU-style override
    - land
  ```
- `mission.py` is a step state machine. It sends setpoints to the flight controller, or raw motor commands in the case of `motors:` steps, and moves to the next step when the current one completes (reached position, timeout, and so on).
- Also allow a **Python mission API** for complex scripts: `def mission(drone): drone.takeoff(5); ...`.
- `--headless` mode runs a mission faster than real time and saves the telemetry.
- **Tests:** each example mission finishes headless with no crash and ends near its expected final position.

## Stage 8: Telemetry, tuning and polish
- Log to CSV each tick: true state, estimated state, setpoints, motor commands and RPMs, and wind.
- `plot_flight.py` plots one flight's results (setpoints vs. actual values, motor outputs).
- Live tuning: change PID gains, wind and altitude while the sim runs, via a debug panel or hotkeys.
- Pause, slow motion, replay and recording.
- Optional extras:
  - motor failure injection
  - ground effect
  - a battery model
  - gamepad support
  - exporting the firmware loop as a C-like module

---

## After the plan
Added once all stages were done:
- **Fleets:** one coordinator flies any number of drones in formation, with observation and radio-relay roles. A flight is always computed first, in two stages (motor power, then positions from it), and then played back.
- **A script for every drone:** with or without a formation, each drone can fly its own list of places, manoeuvres and tasks.
- **Avoidance by radio:** drones on their own scripts tell each other where they are and where they are going, and keep a minimum distance chosen before the flight with the smallest possible dodge.
- **Fleets in the browser:** planning, computing and watching them on a local web page.
- **Firmware in C++:** the flight controller and the avoidance rule, compiled and called by the Python simulation.
- **Physics in C++:** the same equations, about ten times faster.
- **A generated landscape** in the 3D view.

`docs/USAGE.md` describes how to use them and `docs/DESIGN.md` how they work.

---

## Verification (end to end)
- `pytest` passes after every stage: the physics, motor, environment and controller tests listed above.
- `python main.py --mode manual` opens the 3D window. Flying in RAW mode is unstable. Pressing `M` switches to STABILIZED mode, where the drone holds attitude and altitude.
- `python main.py --mode mission --mission missions/demo.yaml` runs the scripted flight visually.
- Adding `--headless` runs it without graphics, writes `telemetry.csv`, and `plot_flight.py` shows altitude and position tracking.
- Wind check: set a strong steady wind. The drone drifts in RAW mode and compensates in STABILIZED/mission mode.
- Altitude check: start the drone at 3000 m. Hover throttle visibly increases in the HUD.
