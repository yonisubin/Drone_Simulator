# Drone Sim: Design and Physics

This document explains how the simulator is built:

- how the code is split into parts, and why;
- the main engineering decisions and the trade-offs behind them;
- the physics and control theory the code implements.

It is written for someone who wants to understand or extend the sim. For running it, see `README.md`; for the staged build history, see `docs/PLAN.md`.

All numbers quoted below are the defaults from `config/drone_default.yaml`: a 1 kg quadcopter on a 450 mm X-frame with 9-inch props.

---

## 1. What the simulator is trying to be

The goal is a drone you fly the way a microcontroller flies one: by deciding, hundreds of times a second, how fast each of 4 brushless motors should spin.

Everything else follows from taking that seriously:

- **The thing being controlled is motor speed, not "the drone".** No part of the sim lets you push the drone directly. Every force comes from rotors, gravity, air, or the ground.
- **The controller must not cheat.** A real flight controller (FC) never knows the drone's true position or tilt. It infers them from noisy, biased, slow sensors. So the simulated FC only ever sees simulated sensor readings.
- **The physical world must be rich enough that control is hard.** That means gravity, air that thins with altitude, wind with gusts, drag, motors that take time to spin up, ground contact, ground effect, and a battery that sags. Each of these exists because it changes how the drone has to be flown.

The sim offers three ways to fly. Each is a different layer of the same stack:

| Mode | Who decides motor speeds | What it teaches |
|---|---|---|
| RAW keyboard | You, per motor | How unstable an uncontrolled quad really is |
| ANGLE / POSITION keyboard | The simulated FC, from your stick inputs | What a flight controller does for you |
| Missions (YAML / Python) | The FC, from a scripted plan | Autonomy: goals, completion checks, timeouts |

---

## 2. Architecture

### 2.1 Three layers, one boundary

```mermaid
flowchart LR
    subgraph inputs["Inputs (control/)"]
        direction TB
        KB["Keyboard<br/>ManualPilot"]
        MIS["Missions<br/>MissionRunner"]
    end
    subgraph fw["Firmware (firmware/, C++)"]
        direction TB
        EST["Estimator<br/>Mahony + Kalman"] --> FC["Flight controller<br/>cascaded PID"] --> MIX["Mixer"]
    end
    subgraph phys["Physics (physics/) - the only place the true state exists"]
        direction TB
        MOT["Motors + battery"] --> RB["Rigid body + ground<br/>(gravity, air, wind, drag,<br/>ground effect)"] --> SENS["Sensor models"]
    end
    VIZ["Display (viz/, web/)"]

    inputs -- "setpoints" --> FC
    inputs -. "raw commands<br/>(RAW mode, motors: step)" .-> MOT
    MIX -- "4 commands, 0..1" --> MOT
    SENS -- "hal.SensorReadings" --> EST
    RB -. "state, read-only" .-> VIZ
```

The solid arrows form a closed loop, like the real thing: motors move the body, sensors observe it, the estimator interprets the readings, and the controller decides the next motor commands. The dashed RAW path skips the firmware entirely; that's what makes RAW mode so hard to fly.

The code is split into three layers that mirror real hardware.

**Physics** (`physics/`, C++) is the real world: the airframe as a rigid body, the motors and props, the atmosphere and wind, the ground, the battery, and the **sensor hardware**. It is the only place where the "true" state of the drone exists. `src/dronesim/physics/` makes it available to Python.

**Firmware** (`firmware/`, C++) is the code that would run on the flight-controller chip: the state estimator, the PID controllers, the mixer, the flight-mode logic, and the rule by which drones avoid each other. `src/dronesim/firmware/` makes it available to Python.

**Display:** `src/dronesim/viz/` is the 3D window and HUD for one drone, and `src/dronesim/web/` the browser app for fleets. They only read state; they never drive the simulation.

The two halves meet at one narrow boundary, `hal.py` (hardware abstraction layer):

- **Into the firmware:** a `SensorReadings` record of gyro, accelerometer, and (when a fresh sample is ready) barometer, compass heading, and GPS.
- **Out of the firmware:** 4 numbers in [0, 1], one command per motor.

These import rules are enforced by convention and covered by tests:

- physics never imports firmware or viz (the C++ of both shares only `firmware/math3d` and the format of the sensor readings);
- firmware never imports physics;
- `control/` never imports the UI toolkit.

### 2.2 Why the sensors live on the physics side

The original plan put sensors in `firmware/`. They ended up in `physics/sensor_suite.cpp`.

The reason is that **a sensor model needs the truth to produce a reading**. A gyro model takes the true angular rate and adds bias and noise. If that code sat in the firmware package, the firmware package would hold the true state, and the "firmware never sees the truth" rule would depend on discipline instead of structure.

With sensors on the physics side, the rule is structural: the firmware package has no access to physics objects at all.

### 2.3 The simulation loop and its two clocks

`sim.py` owns time. It runs two fixed-rate loops nested inside each other, like real hardware:

```
every physics tick (1 kHz, dt = 1 ms):
    if this tick is a control tick (every 2nd tick → 500 Hz):
        readings = sensors.sample(world)              # IMU every tick; baro/mag 50 Hz; GPS 10 Hz
        commands = command_source.tick(t, dt, readings)
        commands = clip(commands, 0, 1)               # held until the next control tick
    world.step(commands)                              # gusts, air, drag, motors, rigid body
```

Python only runs the control tick. All physics ticks up to the next one are a single call into C++, `world.step(commands, n)`.

**Why 1 kHz physics?** The fastest dynamics in the model are the motors (30 ms time constant) and the attitude rate loop (about 20 rad/s bandwidth). A 1 ms step resolves both with large margin. The integrator (§4.1) then holds energy and momentum to about 1 part in a million over 10 s of tumbling.

**Why 500 Hz control?** Hobby flight controllers run their inner loop at 0.5–8 kHz. 500 Hz is realistic and keeps the cost low (§8).

**Why a fixed step?** Results must not depend on the frame rate. The viewer calls `advance(real_dt)` once per frame. An accumulator turns wall-clock time (times `time_scale`) into a whole number of 1 ms ticks.

Two consequences follow:

- Pause, slow motion and fast-forward come for free, because they only change how much time the accumulator is fed.
- A headless run executes the identical tick sequence as fast as the CPU allows.

Frames longer than 100 ms are capped (`MAX_FRAME_TIME`). If the computer can't keep up, the sim slows down instead of trying to catch up and falling further behind (the "spiral of death").

### 2.4 Command sources: one interface for everything that flies

Anything that can fly the drone implements the same small protocol:

```python
class CommandSource(Protocol):
    def tick(self, t: float, dt: float, sensors: SensorReadings) -> np.ndarray: ...  # 4 commands
    def reset(self) -> None: ...
```

| Source | What it is |
|---|---|
| `TimedCommandSequence` | Open-loop timeline (the demo) |
| `RawKeyboardControl` | Keys → per-motor commands |
| `FlightController` | The firmware itself |
| `ManualPilot` | Wraps RAW + FC, switches with `M` |
| `MissionRunner` | Steps → FC setpoints or raw commands |
| `ReplaySimulation` | Overrides `run()` itself to play back a log |

Because they share an interface, the viewer, the headless runner, the telemetry recorder and the tests never care *who* is flying.

A second small protocol, `PilotUI`, covers what the viewer needs from a pilot: a mode name, help text, extra HUD lines, and key handling. Keyboard pilots **poll held keys every frame** instead of tracking press and release events. Ursina rewrites key names when modifiers like Shift are held, which made event tracking leave keys "stuck".

### 2.5 Configuration

Every tunable number lives in `config/drone_default.yaml` and is loaded into **frozen dataclasses** (`config.py`). That covers mass, inertia, motor constants, aero coefficients, sensor noise, controller gains, and loop rates.

- *Frozen*, so nothing mutates shared configuration by accident.
- The generic `_build` loader rejects missing or unknown keys, so a typo in the YAML fails loudly instead of silently using a default.

The firmware deliberately gets its own copy of the airframe numbers through `firmware/params.py`, built from the config the way a real FC is configured from spec sheets. The FC's *beliefs* about the drone (mass, motor thrust) are separate from the physics' *truth*. You can make them disagree to study robustness; the motor-health fault injection (§4.2) is exactly that.

### 2.6 Module map

```
src/dronesim/
  config.py          YAML → frozen dataclasses (+ with_environment overrides)
  hal.py             SensorReadings: the physics ↔ firmware boundary
  math3d.py          quaternions, rotations, Euler conversions
  sim.py             fixed-step loop, CommandSource protocol
  telemetry.py       CSV flight recorder + loader
  headless.py        run a mission or a fleet without graphics
  replay.py          play a CSV back through the viewer
  plotting.py        telemetry → multi-panel PNG
  physics/
    bindings.cpp     the C++ physics as Python classes (pybind11)
    payload.py       camera footprint and radio range (fleets)
  firmware/
    params.py        what the FC believes about the airframe
    bindings.cpp     the C++ firmware as Python classes (pybind11)
  fleet/
    config.py        fleet files → validated dataclasses, and back
    formations.py    slot geometry and slot assignment
    roles.py         survey, search, track (follow, circle), patrol, relay, script
    simulation.py    FleetSimulation: drones in lockstep, collisions
    avoidance.py     the beacons drones send each other; the rule itself is firmware
    coordinator.py   the one controller: missions, syncs, supervision
    motor_log.py     stage 1 log (motor power) and stage 2 (positions from it)
    flight_log.py    position log
  control/
    keyboard.py      RAW per-motor keyboard control
    manual.py        ManualPilot: RAW / ANGLE / POSITION
    mission.py       Mission, Steps, MissionRunner, YAML/Python loaders
    tuning.py        live-tuning parameters (UI-independent)
  viz/
    transforms.py    physics frame → Ursina frame
    drone_model.py   3D quad built from the config geometry
    hud.py           readouts and motor bars
    app.py           the viewer: scene, camera, input, panels
  web/
    form.py          a fleet as text fields, and back
    app.py           what the page can do: edit, compute, hand out recordings
    flight.py        a recording in the shape the page plays
    server.py        HTTP on this computer only
    static/          the page: plan.js + map.js, watch.js + playback.js + viewer.js + scenery.js
firmware/            C++17, no Python in it
  math3d             vectors, quaternions
  estimator          Mahony attitude filter + per-axis Kalman filters
  pid                PID with anti-windup, filtered derivative
  mixer              wrench → motor commands, with saturation priorities
  flight_controller  cascaded control, flight states, Setpoint
  avoidance          drones keep a minimum distance by radio (ORCA)
```

---

## 3. Coordinate frames and conventions

Getting frames wrong is the most common bug in flight software, so the conventions are fixed in one place and tested.

- **World frame: ENU.** x = east, y = north, z = up, origin on the ground at the start point. `position[2]` is height above ground.
- **Body frame: FLU.** x = forward, y = left, z = up, origin at the centre of mass. Thrust acts along body +z.
- **Attitude:** a unit quaternion `[w, x, y, z]` rotating body → world. Euler angles, used for display and for pilot inputs, follow the ZYX (yaw, pitch, roll) sequence.
- **Sign consequences of FLU:**
  - positive pitch = **nose down**
  - positive roll = right side down
  - positive yaw = turn left (counter-clockwise seen from above)

  These read oddly to people used to the aircraft NED convention, but they follow directly from a right-handed, z-up frame. Using one frame everywhere avoids conversion bugs.
- **Motor order:** 0 = front-right (CCW), 1 = rear-left (CCW), 2 = front-left (CW), 3 = rear-right (CW). Diagonal pairs spin the same way, so their reaction torques cancel in hover.

**Why quaternions?** Euler angles have a singularity at ±90° pitch (gimbal lock) and wrap at ±180°. Both happen routinely in a flip. Quaternions represent every attitude smoothly. The sim uses them for integration, estimation, control errors, and replay interpolation, and converts to Euler only for humans.

**The viewer's frame:** Ursina (on Panda3D) is y-up and *left-handed*. Physics (x, y, z) maps to Ursina (x, z, y). That single axis swap is exactly the handedness flip needed, so physical geometry is preserved.

- Rotations are converted as R′ = P·R·P, with P the swap matrix.
- They are handed to Panda3D as matrices, never as Euler angles, which sidesteps any handedness ambiguity in rotation conventions.

---

## 4. The physics

**Why C++.** For speed only. In Python, the physics took most of the time of every simulation: it runs at every tick, on vectors too short for numpy to help. In C++ a tick takes about 0.4 µs. C++ rather than Rust, which would be as fast, because the firmware already needs a C++ compiler and a binding layer, and because the two can share the vector and quaternion code.

**Random numbers still come from numpy.** `Normals` (`physics/noise.hpp`) fetches them in blocks from the same generator the Python physics used, so a seed still means the same gusts and the same sensor noise.

**How the translation was checked.** As with the firmware (§5): `tests/physics_reference.npz` holds five flights and their sensor readings, recorded with the Python physics before it was deleted, and the C++ repeats them within 10⁻⁸. Of the six example fleets, five flew to the bit the same motor commands before and after; in the sixth, 253 control ticks differ by the smallest step a command has, and no drone was more than about 4 µm from where it had been.

### 4.1 Rigid-body dynamics (`physics/rigid_body.cpp`)

The airframe is a single rigid body with 13 state variables: position **p** (3), velocity **v** (3), attitude quaternion **q** (4), and body angular rate **ω** (3).

Translational motion is Newton's second law in the world frame:

$$ m\,\dot{\mathbf v} = R(\mathbf q)\,\mathbf F_{body} + \mathbf F_{world} + m\,\mathbf g $$

- R(q) rotates the body-frame rotor thrust into the world frame.
- **F**_world collects drag.
- **g** = (0, 0, −9.81) m/s².

Rotational motion is Euler's equation for a rigid body, in the body frame:

$$ I\,\dot{\boldsymbol\omega} = \boldsymbol\tau - \boldsymbol\omega \times (I\boldsymbol\omega) $$

The inertia I is diagonal: (0.0082, 0.0082, 0.0149) kg·m² for the 1 kg quad. The ω × Iω term is the gyroscopic coupling that makes a spinning, asymmetric body precess and tumble. It matters in fast manoeuvres such as flips.

The attitude evolves as

$$ \dot{\mathbf q} = \tfrac12\,\mathbf q \otimes (0, \boldsymbol\omega) $$

**Integration: classical RK4 at 1 kHz.** Forces and torques are held constant across each step (zero-order hold), as they would be between motor updates. The quaternion is renormalized after every step to stop numerical drift.

The tests show:

- free fall matches ½gt² to 10⁻⁹ m;
- a torque-free tumble conserves rotational energy and world-frame angular momentum to 10⁻⁶ relative error over 10 s.

**Why RK4, not semi-implicit Euler?** Energy conservation in the tumble test, at negligible cost (4 derivative evaluations of 13 numbers).

**Ground contact.** The ground is the plane z = 0 and the drone touches it at a single point, its centre of mass. That is enough for takeoff and landing; legs and bouncing are out of scope. On contact:

- Vertical penetration and downward velocity are removed.
- **Coulomb friction** decelerates horizontal sliding by up to μ·N/m per second, where N is the normal force (weight minus any upward thrust), and μ = 0.6.
- **Static friction:** if friction can absorb the whole horizontal velocity in a step, the drone sticks. Its position is also restored, because RK4 had already moved it a hair. Without this, a landed drone crept about 2 mm per 2 s in wind.
- Body rates decay quickly (rate 20 s⁻¹), approximating legs that resist rolling.
- **Crashes:**
  - a touchdown faster than 3 m/s, or with more than 60° of tilt, counts as a crash;
  - a crashed body freezes until reset, and its rotors are forced to stop ("prop strike").

### 4.2 Brushless motors and propellers (`physics/drone.cpp`)

**Commands and speed.** The firmware sends each motor a command u ∈ [0, 1], like a PWM or DShot throttle value to an ESC. The ESC and motor spin toward a target speed

$$ \omega_{target} = u \cdot \omega_{max} \cdot h_i \cdot s_V $$

- ω_max = 1000 rad/s (about 9,550 RPM).
- h_i ∈ [0, 1] is the motor's **health**, used for fault injection.
- s_V is the **supply-voltage factor** from the battery model (1 without a battery).

**Spin-up lag.** The rotor reaches that target through a first-order lag with time constant τ = 30 ms. That is the inertia of rotor and prop against motor torque. The sim uses the exact discrete solution, so it is stable at any step size:

$$ \omega \leftarrow \omega + (\omega_{target} - \omega)\,(1 - e^{-\Delta t/\tau}) $$

This lag is why a quad can't react instantly. It is also the main thing that limits how aggressive the controller's inner loop can be.

**Thrust and reaction torque.** Momentum theory and blade-element theory both give thrust and drag torque proportional to the square of rotor speed, scaled by air density:

$$ T_i = k_T\,\frac{\rho}{\rho_0}\,\omega_i^2 \qquad Q_i = k_Q\,\frac{\rho}{\rho_0}\,\omega_i^2 $$

With k_T = 4.9·10⁻⁶ N·s² and k_Q = 7.8·10⁻⁸ N·m·s²:

| Quantity | Value |
|---|---|
| Max thrust per motor | 4.9 N |
| Max total thrust | 19.6 N (2:1 thrust-to-weight) |
| Hover command (sea level) | 0.708 (about 6,760 RPM) |

Because thrust grows with ω², hover sits at 71% command, not 50%.

**From thrusts to the body wrench.** Each motor sits at r_i = (x_i, y_i, 0) on its arm, 0.225 m from the centre at 45° to the axes. That gives a 0.159 m lever arm on both roll and pitch. The total force and torque on the body are:

$$ F_z = \sum T_i,\qquad \tau_x = \sum y_i T_i,\qquad \tau_y = -\sum x_i T_i,\qquad \tau_z = -\sum s_i Q_i $$

where s_i = +1 for a CCW rotor. A rotor spinning counter-clockwise drags the frame clockwise. That reaction torque is the *only* way a quad can yaw: speed up the CCW pair and slow the CW pair, keeping total thrust constant.

Yaw authority is weak. The torque-to-thrust ratio is only k_Q/k_T = 1.6 cm, against 15.9 cm of lever arm for roll and pitch. That asymmetry shapes the mixer priorities (§5.4).

**Why RAW mode is so hard.** Raising the commands on one side by 2% tips the drone about 33° in half a second (measured), and nothing corrects it. The test suite verifies the instability: a single 0.2 s nudge of one motor flips the drone and crashes it.

**Fault injection.** `motors.health` caps a motor's top speed. It deliberately survives `reset()`, so a failure scenario can be retried. With 85% health on one motor the FC trims it out and holds position. A dead motor (0%) brings the quad down; that's realistic for a standard controller without a dedicated three-motor recovery mode.

### 4.3 The atmosphere (`physics/environment.cpp`)

Air density sets both rotor thrust and drag. The sim uses the **International Standard Atmosphere (ISA)**.

In the troposphere (up to 11 km), temperature falls linearly with altitude h:

$$ T(h) = T_0 - L\,h,\qquad p(h) = p_0\left(1 - \frac{L h}{T_0}\right)^{g/(R L)},\qquad \rho = \frac{p}{R\,T} $$

- T₀ = 288.15 K, L = 6.5 K/km, p₀ = 101,325 Pa, R = 287.05 J/(kg·K).
- Above 11 km the model switches to the isothermal stratosphere (pressure decays exponentially).
- Tests match the standard tables (geopotential altitude) to 0.2% at 0, 2, 5, 11 and 15 km.
- A `temperature_offset` models hot or cold days.

**Effect on flying.** Thrust scales with ρ/ρ₀ (§4.2), so at 2,000 m (ρ/ρ₀ = 0.82) the same command gives 18% less thrust. Hover command rises by √(1/0.82): about 10% higher, a visible change on the HUD. At 3,000 m the sea-level hover throttle makes the drone sink.

The FC is never told its altitude above sea level. Its altitude controller's integrator discovers the extra throttle needed by itself, the same way a real one does.

**Gravity.** Constant 9.81 m/s² by default. An option scales it with altitude by the inverse-square law, g·(R⊕/(R⊕+h))². That is a 0.3% effect at 10 km: included for completeness, off by default because it's negligible.

### 4.4 Wind and gusts

Wind is the sum of three parts:

1. **A steady wind vector**, given at a 10 m reference height.
2. **A height profile.** Steady wind grows with height by the standard power law (exponent 0.14, open terrain):

   $$ \mathbf w_{steady}(h) = \mathbf w_{ref}\,(h/h_{ref})^{0.14} $$

   It is clamped near the ground so it never quite reaches zero.
3. **Turbulent gusts**, each axis an Ornstein–Uhlenbeck process: noise with a fixed standard deviation σ that is correlated over a time scale T_g = 2 s. The sim uses the exact discrete update,

   $$ g_{k+1} = g_k\,e^{-\Delta t/T_g} + \sigma\sqrt{1 - e^{-2\Delta t/T_g}}\;\mathcal N(0,1) $$

   so σ is the true long-run standard deviation at any step size. Vertical gusts use 0.3σ.

**Why Ornstein–Uhlenbeck and not the Dryden model?** Dryden turbulence filters are the aerospace standard, but they need airspeed-dependent shaping filters per axis. Ornstein–Uhlenbeck gives the two properties that matter for flying a small quad: realistic magnitude and realistic smoothness (gusts that build and fade over seconds, not white noise). It is also trivially testable; the tests check the measured σ and mean over 200,000 samples.

Gusts are **seeded** (`environment.wind.seed`), so every run is reproducible, also after a restart with `Backspace`. That's essential for tests and for comparing controller tunings.

### 4.5 Drag and damping

Translational drag uses the quadratic law on **airspeed**, the drone's velocity relative to the moving air, not to the ground:

$$ \mathbf F_{drag} = -\tfrac12\,\rho\,C_d A\,\lVert\mathbf v - \mathbf w\rVert\,(\mathbf v - \mathbf w) $$

with C_d·A = 0.05 m². Using airspeed is what makes wind push the drone:

- a drone hovering at zero ground speed in a 5 m/s wind feels 5 m/s of airspeed and gets pushed downwind;
- to hold position, the controller must tilt into the wind until the horizontal component of thrust cancels the drag.

The simulation reproduces this exactly. In 5.3 m/s of wind the FC holds position leaning 4.9°, and the expected angle atan(0.86 N / 9.81 N) is 5.0°.

Other checks on the drag model:

- With motors off, the drone reaches terminal velocity at √(2mg/(ρC_dA)) ≈ 18 m/s. A test checks this to 1%.
- Drag acts at the centre of mass, so it pushes but doesn't twist. That's why a hovering drone drifting with the wind stays perfectly level.

A small rotational damping torque (−0.002·ω N·m, scaled by density) represents air resistance to spinning.

### 4.6 Ground effect

Near the ground, the rotor wake can't develop fully, and each rotor produces more thrust for the same speed. The sim uses the classic **Cheeseman–Bennett** result:

$$ \frac{T_{IGE}}{T_{OGE}} = \frac{1}{1 - \left(\frac{R}{4z}\right)^2} $$

- R = 0.11 m is the rotor radius.
- z is the rotor's height above ground (CoM height + 3.5 cm).
- The formula diverges as z → R/4, so the multiplier is capped at 1.25.
- It is about 1.04 at 10 cm and negligible above a metre.

The effect is a cushion of air on takeoff and landing. A drone at free-air hover throttle 10 cm off the ground floats upward. The FC's integrators absorb it without being told.

### 4.7 The battery (`physics/drone.cpp`, optional)

A 4S LiPo (2,200 mAh) is modelled as an open-circuit voltage (OCV) that falls linearly with state of charge, from 16.8 V full to 13.2 V empty, in series with an internal resistance R = 0.025 Ω.

**Current draw.** The electrical power drawn is the rotors' mechanical power divided by an efficiency (0.7):

$$ P = \frac{1}{\eta}\sum_i Q_i\,\omega_i $$

The current I that delivers that power satisfies P = V·I with V = OCV − I·R, a quadratic in I. The model takes the physical (smaller) root.

**Voltage sag.** Terminal voltage V = OCV − I·R sets the motors' top speed: s_V = V / V_full. Two consequences:

- As the pack drains, or under a heavy load, the same command gives less thrust.
- The FC compensates by commanding more, until it runs out of headroom.

Hover draws about 9.5 A, which gives roughly 13 minutes of flight, typical for this class of quad. Charge is tracked by counting coulombs.

### 4.8 Sensors (`physics/sensor_suite.cpp`)

Each sensor turns the truth into what real hardware would report.

| Sensor | Rate | Model |
|---|---|---|
| Gyroscope | 500 Hz (every control tick) | true body rate + constant bias (σ = 0.01 rad/s, drawn at power-up) + white noise (σ = 0.003 rad/s) |
| Accelerometer | 500 Hz | **specific force** in body frame + bias (σ = 0.05 m/s²) + noise (σ = 0.05 m/s²) |
| Barometer | 50 Hz | altitude above sea level + noise (σ = 0.1 m) |
| Magnetometer | 50 Hz | heading + noise (σ = 0.02 rad), standing in for a tilt-compensated 3-axis mag |
| GPS | 10 Hz | local ENU position (σ = 0.2 m) and velocity (σ = 0.05 m/s) |

The accelerometer needs the most care. An accelerometer measures **specific force**: everything acting on the body *except* gravity. In body coordinates that is

$$ \mathbf f = R^T(\mathbf a - \mathbf g) $$

so a drone resting on the ground reads +9.81 m/s² *upward* (the ground pushing it), and a drone in free fall reads zero.

The sim gets the world acceleration **a** by differencing the true velocity over the sample interval. This is effectively an average, like the anti-alias filtering inside a real IMU. Ground impacts therefore show up as genuine spikes.

Sensor noise and biases are seeded (`sensors.seed`), so they're reproducible.

---

## 5. The flight-controller firmware

**Why C++, and what kind.** Flight controllers run compiled code without an operating system, so the firmware is written the way it would be there: C++17 with fixed-size storage, no heap, no exceptions, no run-time type information, and nothing but the maths library. It compiles with `-fno-exceptions -fno-rtti` to about 31 KB. What it lacks to run on a board is what every board has its own version of: drivers for sensors, radio and motors, and the 500 Hz timer that calls `FlightController::tick`. It computes in `double`; most flight-controller chips are only fast in `float`, so that would be the first thing to change.

**How Python reaches it.** `setup.py` compiles it with the binding into the module `dronesim.firmware._core` when the project is installed. Missions and the coordinator stay in Python and call `tick` at every control step. A mission step sets the C++ `Setpoint` directly.

**How the translation was checked.** The original was Python. Before it was deleted, its answers to recorded inputs were saved in `tests/firmware_reference.npz`, and `tests/test_firmware_reference.py` holds the C++ to them within 10⁻⁸. All six example fleets also flew to the bit the same motor commands before and after.

### 5.1 State estimation (`firmware/estimator.cpp`)

The FC must answer "where am I, how fast am I moving, which way is up?" from the readings in §4.8. Two cooperating filters do this.

**Attitude: a Mahony complementary filter.** The gyroscope is integrated to propagate the attitude quaternion. Gyros are precise over short times but drift as their bias accumulates. Two slow corrections pull the estimate back:

1. **Tilt (roll and pitch) from the accelerometer.** The filter compares the measured specific-force direction with the direction it expects for its current attitude estimate. The cross product of the two gives a rotation error, fed back with gain k_P = 0.5 s⁻¹.
2. **Heading from the magnetometer.** The heading error is fed back with gain 0.5 s⁻¹.

An integral term (k_I = 0.1) learns the gyro bias, so the gyro stops drifting once calibrated. The bias time constant is k_P/k_I = 5 s, with damping ζ ≈ 0.8.

Three engineering problems surfaced in testing and shaped this filter.

**a. A quad that accelerates sideways believes it's level.** A tilted quad accelerates horizontally, and its accelerometer then reads mostly along the thrust axis, not along gravity. A naive Mahony filter treats that as "up" and decides the drone is more level than it is. The controller then tilts further: a 20° command produced 25.4°.

The fix (the same approach as ArduPilot's DCM): the *expected* specific force is computed as GPS-derived acceleration plus g, not g alone. GPS velocity is differentiated at 10 Hz and low-pass filtered (τ = 0.2 s). The error dropped to 1.4°, limited by GPS lag.

**b. Gyro-bias windup.** A large initial attitude error got absorbed into the bias integrator, which then took about 25 s to unlearn it. The fix: learn the bias only while the attitude error is below 3°. Large errors are corrected by the proportional term alone.

**c. Low-rate sensors applied too rarely.** The magnetometer arrives at 50 Hz but the filter runs at 500 Hz. Applying the correction only on fresh samples made it 10× too weak to cancel gyro bias, and the heading drifted. The latest sample is now applied every tick.

The accelerometer correction is also *gated*: it's skipped when |accel| differs from the expected magnitude by more than 1.5 m/s², for example during a hard manoeuvre or a ground impact.

There is one fundamental limit no filter can overcome. A horizontal accelerometer bias is indistinguishable from a small tilt; it is unobservable. With the default noise this puts a 0.3–0.5° floor on tilt accuracy. Real FCs remove it with a one-time level calibration; the tests assert against this floor rather than pretending it doesn't exist.

**Position and velocity: one 3-state Kalman filter per world axis.** The state on each axis is [position, velocity, accelerometer bias].

- **Prediction** uses the accelerometer rotated into the world frame with gravity removed: the "input" in a constant-acceleration model.
- **Corrections:**
  - the barometer corrects z position;
  - GPS corrects x and y position and all three velocities.
- The bias state lets the filter learn the accelerometer offset along each world axis.

Three independent 3-state filters stand in for one 9-state filter. This is cheap, numerically benign, and accurate enough for a quad, where the axes are only weakly coupled in this formulation.

**Home.** Positions are relative to home, where the drone powered up. The first 25 barometer and 20 GPS samples are averaged to set it. The FC refuses to take off until this is done, the equivalent of a real FC's "waiting for GPS lock".

This rule came from testing. With home taken from a single noisy sample, the drone hovered with a permanent offset of up to 0.2 m. And when a test took off before home was set, the drone was climbing while home was being averaged, so home came out too high.

In flight the estimate tracks the truth within about 1.5° of attitude, 0.1 m of height, 0.25 m horizontally, and 0.2 m/s of velocity.

### 5.2 PID controllers (`firmware/pid.cpp`)

All loops use one PID implementation with the details that matter on real hardware:

- **Derivative on measurement, not error.** A setpoint step causes no derivative "kick".
- **Low-pass filtered derivative** (40 Hz), so sensor noise isn't amplified.
- **Integrator clamp** (`i_limit`), plus **conditional integration**: the integrator freezes while the output is saturated in the direction that would wind it further. When the error reverses, the controller responds immediately instead of first unwinding.
- An optional **feed-forward** input.

### 5.3 The control cascade (`firmware/flight_controller.cpp`)

Control is a cascade of nested loops. Each outer loop produces the setpoint for the next one inward, and each inner loop is faster than the loop outside it.

```mermaid
flowchart LR
    P["position<br/>setpoint"] -- "P 1.0/s" --> V["velocity<br/>setpoint"]
    V -- "PID" --> A["acceleration"]
    A --> TV["thrust vector:<br/>tilt + collective"]
    TV --> Q["attitude<br/>quaternion setpoint"]
    Q -- "P 6/s" --> W["body-rate<br/>setpoint"]
    W -- "PID 20/s" --> AL["angular<br/>acceleration"]
    AL -- "× inertia" --> TQ["torque"]
    TQ --> M["mixer"]
    TV -- "collective thrust" --> M
    M --> CMD["4 motor commands"]
```

**From acceleration to attitude.** This step is the geometric heart of quad control. A quad can only push along its own z axis, so to accelerate sideways it must tilt. The desired thrust vector is

$$ \mathbf F = m\,(\mathbf a_{desired} + g\,\hat{\mathbf z}) $$

limited to 30° of tilt. Its direction *is* the desired body z axis. Together with the desired heading, that defines the whole desired attitude, built as a rotation matrix and then converted to a quaternion. The collective thrust is F projected onto the *current* body z axis, so a drone that hasn't finished tilting doesn't thrust in the wrong direction.

**Attitude control** uses the quaternion error q_err = q̂⁻¹ ⊗ q_desired. Twice its vector part, times a gain per axis (6, 6, 3 s⁻¹), gives the body-rate setpoint. The sign is chosen so the drone always takes the short way round.

**Rate control** is a PID per axis. Its output is an *angular acceleration*, multiplied by the inertia and plus the gyroscopic term ω × Iω to give torque. Working in angular acceleration makes the gains independent of the airframe's inertia.

**Why these gains? Each loop is several times slower than the one inside it.**

- The motors respond in about 30 ms.
- The rate loop's crossover sits near 20 rad/s. There, the motor lag costs about 31° of phase, which leaves about 59° of margin.
- The attitude loop runs at 6 s⁻¹, inside that.
- Velocity (2 s⁻¹) and position (1 s⁻¹) come next.

That separation keeps each loop stable in the presence of the ones around it.

**What the pilot commands.** A `Setpoint` chooses, independently for each channel, what is being commanded:

| Channel | Options |
|---|---|
| horizontal | `attitude` (roll/pitch angles: ANGLE mode), `velocity`, `position` (with optional velocity and acceleration feed-forward), `rates` (acro, for flips) |
| vertical | `climb_rate`, `altitude`, `thrust` (open loop) |
| heading | `yaw_rate`, `yaw` |

**Hold targets.** Rate-type commands (velocity, climb rate, yaw rate) move internal *hold* targets. Releasing the keys freezes the target, so the drone holds its altitude, position and heading with no extra logic. Each hold target is leashed to 2 m from the estimate, so it can't run away while something blocks the drone, such as the ground.

**Feed-forward for moving targets.** When a mission flies a circle, the position setpoint moves. Without feed-forward the controller can only react to errors, and the drone trails behind. Velocity feed-forward fixes the lag.

Circling also needs a constant centripetal acceleration, v²/r toward the centre. Without acceleration feed-forward, the only way to produce it is a standing outward error. The measured result: a 5 m circle at 2.5 m/s came out at 5.36 m. With it, 4.89 m.

**Flight states.**

1. **Disarmed:** motors off.
2. **Armed and landed:** motors idle at 5%, integrators held at zero, and takeoff refused until home is set.
3. **Takeoff:** when the pilot commands a climb.
4. **Landing detection:** the drone wants to descend, but its vertical speed is near zero and its collective is below 60% of hover for 0.5 s. That signature only happens when something solid is underneath.

### 5.4 The mixer (`firmware/mixer.cpp`)

The mixer converts "this much total thrust, this much torque on each axis" into 4 motor commands. It works in physical units. The allocation matrix B maps the 4 motor thrusts to [F_z, τ_x, τ_y, τ_z] using the same geometry as §4.2. Its pseudo-inverse gives the motor thrusts for a desired wrench, and each thrust converts to a command through the inverse static curve, u = √(T / T_max).

**Why physical units?** Many hobby FCs mix linearly in command space. Mixing physically makes the plant linear from the controller's point of view: torque in, torque out. A test checks that the mixer's commands, fed through the *physics* motor model, reproduce the requested thrust to a relative 10⁻⁶ and the torques to 10⁻⁹ N·m.

**Saturation priorities.** Real motors can't make negative thrust or exceed their maximum, and in aggressive flight the request often doesn't fit. The mixer gives up things in a deliberate order:

1. **Roll and pitch torque are protected first.** Losing them means losing the drone. If they alone don't fit in the motor range, they are scaled down and yaw is dropped entirely.
2. **Yaw comes next.** The largest yaw torque that still fits is found by bisection.
3. **Collective thrust is sacrificed last.** The whole set is shifted up or down to fit within [idle, max]. Climbing or descending a bit slower is harmless.

This ordering is why a full-throttle climb still holds attitude, and why the drone recovers from being knocked past 30° of tilt.

### 5.5 Manual modes and hand-over (`control/manual.py`)

`ManualPilot` wraps a RAW keyboard controller and a flight controller. The FC's estimator runs in every mode, including RAW: it's the same chip, and the estimate must be ready the instant you switch.

- **RAW → ANGLE or POSITION:** `fc.engage()` captures the current estimate as the hold targets, resets the integrators, and takes over from whatever the drone is doing. A tested scenario: tip the drone in RAW, press M, and the FC levels it.
- **ANGLE or POSITION → RAW:** the RAW motor commands start from the FC's last output, so nothing jumps.

### 5.6 Missions (`control/mission.py`)

A mission is a list of `Step` objects. Each has `start`, `update → done`, `finish`, and a timeout. Steps either set FC setpoints, or, for the `motors` step, provide raw commands that bypass the FC entirely.

Completion is judged from the FC's **estimate**, never from the true state. A mission runner is the companion computer, and it can't see the truth either.

When a step times out, the runner records a note and moves on rather than aborting, which mirrors how real autopilots handle an unreachable waypoint.

**The flip, as pilots do it in acro mode:**

1. Punch up at 1.6× hover thrust for 0.3 s to gain height.
2. Command 720°/s of roll or pitch rate with thrust cut to 0.3× hover.
3. Hand back to the stabilized controller 40° before a full turn, and let it finish the rotation and recover the lost altitude.

A flip loses about 0.8 m, so it is refused below 4 m.

YAML and Python missions build the same step list. Python adds loops, but steps can't react to live data mid-flight. This is a deliberate simplicity trade-off.

---

### 5.7 Fleets (`fleet/`)

A fleet is several complete single-drone simulations sharing a clock, not a simplified swarm model. `FleetSimulation` steps one `Simulation` per drone in lockstep; each keeps its own rigid body, motors, sensors, estimator and flight controller. All drones share the gust seed, so they fly in the same air, but have different sensor seeds, because identical noise would make their errors cancel and formation keeping look better than it is.

**One controller.** The `Coordinator` acts as a ground station. It gives every drone an ordinary mission and flies it with an ordinary `MissionRunner`, so fleets reuse the step machinery of section 5.6. It never sees the true state: a drone's world position is its own estimate plus its known pad position. That leaves the home-averaging error of a few centimetres between drones, which is part of the measured formation error.

**Separation in formation** is guaranteed by the plan instead of by avoidance logic:
- In formation, slots are at least `spacing` apart horizontally.
- At all other times each drone has its own altitude layer, `layer_spacing` apart, so horizontal paths may cross freely.
- Drones change between the two only vertically, over their own slot, and only after a `Sync` step has confirmed that everyone has arrived.

Drones that still come within one airframe width of each other lose their rotors and fall. Rotor wash is not modelled, so flying one drone right below another is more benign here than in reality.

**Moving in formation.** The formation centre follows a trapezoidal speed profile along a straight line. Every drone tracks `centre(t) + slot offset` with velocity and acceleration feed-forward, timed from the moment the shared `Sync` opened. Slots are assigned with the Hungarian algorithm, which finds the least total travel exactly in about n³ steps. Trying every permutation, as the first version did, stops being possible at around ten drones.

**Scripts and no formation.** The `script` role chains places, manoeuvres and other roles into one list of ordinary mission steps. With formation type `none` there are no slots, layers or `Sync` steps: each drone's mission is take-off, task, return, landing. Paths then cross at any height, so the drones have to keep apart themselves.

**Avoidance by radio** (`firmware/avoidance.cpp`) runs on each drone, not in a central planner. With the 5 Hz observations every drone broadcasts a beacon: position and velocity estimate, the velocity it is steering for, its goal, and its right of way. Ten times a second the firmware's `Avoider` computes the velocity the mission step would ask for and corrects it. The mission steps themselves know nothing about it.
- The rule is ORCA (optimal reciprocal collision avoidance, van den Berg et al. 2011) in 3D. For each other drone it gives a plane in velocity space; the allowed side keeps the pair `min_distance + 0.7 m` apart for the next 4 s if both do their share. The drone takes the allowed velocity closest to the wanted one. That small projection problem is solved exactly, with soft constraints so that an answer exists even when a drone is boxed in.
- "Optimal" means the smallest change at each moment, not the best route overall. Flying alone is a lower bound for any avoidance method, so the time lost against it (measured in the report's results chapter) is also the most a perfect planner could still gain.
- Shares are ½ each between equals. Otherwise the lower rank does everything: moving < working on the spot < held up for more than 10 s < can't dodge (take-off, landing, flip). Two drones with the same goal go in order of their number.

Six things had to be added before the distance really held; each was found by random crowds that undercut it:
- **Both sides must use the same data.** Each drone may use up half the room between the two velocities. If one works from a newer own velocity than the one it broadcast, the two together use more than there is. So a drone also reads its *own* last beacon.
- **Too close means "never narrow the gap".** The usual rule for this case only looks at where both will be a moment later, so two fast drones could cut past each other. Now the gap itself must grow.
- **Reaction time.** A drone needs about 0.4 s to reach a new velocity, so everything is judged from where both will be by then. A drone about to stop at its goal is also avoided there.
- **The closest moment counts.** Two drones passing each other fast are already apart again after the reaction time, so looking only at that moment missed how close they came on the way. The gap is now judged at its smallest point within the reaction time. Large changes of velocity also count as slower than small ones.
- **Right of way covers only what was announced.** A drone that others steer around may not speed up towards them beyond what its last beacon said (0.2 m/s of slack), and one that has just stopped being unable to dodge holds still until its next beacon. Before, neighbours that had just taken off could fly at each other for up to 0.2 s with neither giving way.
- **Exactly head-on, braking is the smallest change**, and both would wait for ever. Within about 6° of head-on they pick a side.

Measured with a 3 m minimum in 4 m/s wind and 1 m/s gusts (`make_figures.py crowds`, all scripts completed):

| Test | Closest approach | Time lost against flying alone |
|---|---|---|
| `crossing_scripts.yaml`, 5 drones | 3.41 m (2 m/s wind, 0.5 m/s gusts) | 1.3% |
| 8 random crowds, 8 drones in 36 × 36 m | 3.29 m | not measured |
| 3 random crowds, 10 drones in 40 × 40 m | 3.32 m | 6–10% |
| 12 random crowds, 10 drones in 20 × 20 m | 3.16 m | not measured |

So the 0.7 m of padding was enough every time, with at least 0.16 m to spare.

A drone also waits for clear air above its pad before it takes off or lands, because it can't dodge on the way.

**Roles** turn parameters into waypoints and keep score from 5 Hz observations. The camera footprint is a circle of radius `h tan(fov/2)` and the radio has a fixed range. Both are evaluated on the physics side (`physics/payload.py`), because they depend on where the drone really is.

**Taking over tasks.** Fleet files can make drones fail (`failures`): the simulation stops all four motors of that drone, so it falls like after a collision. The failure times are fixed by the file, so stage 2 repeats them exactly. Without a formation, the coordinator then hands the task on:
- A role holds the state of its *task*, not of the drone flying it. `steps(ctx)` returns only what is left, and `leave_off(position)` records where it was dropped. The same object can therefore be flown by one drone after another, and the score carries over.
- The new drone is the one with the lowest estimated finishing time: what is left of its own tasks, plus the way there, plus what is left of the dropped task. This is a greedy choice for one task at a time, made again whenever something changes. It is not an optimal schedule.
- Relays come first, because the others may depend on them. If no drone is idle, one drops its own task for it, and that task is then handed out like any other. An open-ended relay isn't replaced when nobody is left to relay for, and the last drone never leaves its task to relay.
- The task is inserted into the drone's list of steps before its flight home, or as a new take-off and landing if it is on its pad. Avoidance needs no change, because it doesn't depend on the plan.
- In a formation nobody takes over. Separation there comes from a plan fixed before take-off, and a drone that changes its task would break it.

It was tested with 25 random fleets with two or three failures each. All finished, no two drones came closer than 3.34 m with a 3 m minimum, and stage 2 matched exactly. The only tasks left unfinished were relays in two fleets where no drone could be spared.

**Tracking.** Markers may walk along a path (`physics/payload.py`). The camera reports an offset from the drone, so what the coordinator knows about the target includes the drone's own position error. `Track` smooths these sightings into a position and velocity (an alpha-beta filter) and flies with both as target and feed-forward. For 10 s without a sighting it flies on to where the target should be, then searches in a widening spiral. Sightings by any drone reach all trackers, so a new drone starts from the last known position instead of searching again.

**Several targets, and circling.** The drone aims for the centre of the smallest circle around all targets (`roles._middle`), which is the point whose farthest target is nearest: the midpoint for two. The circle's radius also gives the height it needs to see them all, `h = r · 1.2 / tan(fov/2)`; it climbs up to `ceiling`. Beyond that it flies to whichever target it hasn't seen for longest. When all targets have stood still in view for a few seconds, it circles that point with velocity and centripetal acceleration as feed-forward, nose inwards. The point on the circle waits while the drone is more than 1 m from it.

**Targets that react.** `physics/payload.MovingMarker` moves a marker step by step, because it can depend on where the drones are: it runs from a near drone, hides, and comes out again. Its randomness is seeded by the fleet, so stage 2, which has the same drone positions, repeats the same walk without logging anything extra. The position log does store where every marker was, since the replay only jumps between positions. The coordinator never learns that a target hides; it only stops getting sightings.

**Speed.** Python code runs only where something is decided: at control ticks (missions, roles), collision checks (100 Hz) and observations (5 Hz). In between, `FleetSimulation.run` lets each drone's C++ physics run on alone. On top of that, fleets default to 500 Hz physics with a 250 Hz control loop, while single-drone modes keep 1000/500 Hz. What is left is mostly the Python code of missions and roles, and conversions between numpy and C++.

**Two stages, then playback.** Fleets are never simulated while someone watches, so their size and the computer's speed don't affect what is shown. Computing has two stages:
1. **Motor power.** `headless.FleetRun` flies the fleet with everything in the loop: sensors, estimators, controllers, coordinator. `MotorLogRecorder` stores each motor command at each control tick, plus phases, steps and role reports whenever they change.
2. **Positions.** `PositionRun` gives those commands to the same physics with nothing else in the loop, and samples every drone's state at 25 Hz into a `FlightLog`. `motors_to_positions.py` does the same from the command line.

Stage 1 already has to compute the positions, because the sensors measure them; there is no way to know the motor power without them. So stage 2 repeats the physics, which takes about half as long as stage 1. In return the motor log is a complete record of what was commanded, and any later question about the movement can be answered from it.

Stage 2 is open loop, and a quadcopter without feedback turns any imbalance between its motors into rotation, tilt and drift: an error of 10⁻⁷ in the power of one motor moved the demo fleet's drones 4 m off within a minute. So the repeat has to be exact:
- Fleet simulations round commands to 16 bits before using them, as a digital ESC link would, and the log stores those same integers.
- The log holds the full configuration with the gust seed, so stage 2 needs no other file.
- Collisions stop rotors regardless of the command. Stage 2 detects them again by the same rule.
- The log also stores where stage 1 ended. If stage 2 ends more than 1 cm away, the physics code has changed since, and it says so.

In the browser app, a thread computes either stage in slices of 0.2 s (`web/app.py`, `Job`) and looks in between whether the flight was cancelled or cut short. The page asks for its progress. Both logs are compressed `.npz` files without pickled objects, so opening one can't run code.

The page downloads a whole recording and interpolates between two samples (attitude as quaternions, `playback.js`), so the cost per frame doesn't depend on playback speed, and skipping is free.

**The browser app** uses Python's own web server and three.js, which is included, so it needs no further packages and no internet.
- The page holds the form as plain text and sends all of it after each edit. Python answers with the map or with the reason why that fleet can't fly, so every rule exists once, in `fleet/config.py`.
- The scene uses the simulator's coordinates unchanged: three.js is right-handed and doesn't mind z being up.
- All drones are drawn with one draw call per part (instancing), so 200 of them cost about 7 ms of script per frame.
- Other web sites open in the same browser must not reach the server: it listens only on this computer, checks the `Host` header, and takes changes only as JSON, which browsers don't let other sites send.

Two parts of the plan depend on fleet size. Every drone has its own layer, so the top one of 50 works at 108 m: timeouts and the default time limit grow with the layer height, and a drone above 20 m descends to 20 m at full speed before the slow final landing.

## 6. Tools around the core

- **Landscape** (`viz/terrain.py`): meadow, hills, mountains, trees, grass and sky, generated from a fixed seed, so there are no image files to ship.
  - It is scenery only. The physics ground is the plane z = 0, so the land is exactly flat and treeless within a clear radius (100 m), and tests check that.
  - Sunlight and haze are baked into vertex colours instead of being computed by shaders. That is right because the sun never moves and flights stay near the middle, and it keeps drawing cheap.
- **Telemetry** (`telemetry.py`): truth, estimate, hold targets, motor commands and RPM, wind, density, crash flag, and battery voltage, written as CSV.
  - Headless runs sample at 50 Hz of sim time.
  - The viewer samples once per frame and writes the file on exit through `atexit`, however the window closes.
- **Plotting** (`plotting.py`) produces small multiples with one unit per panel and no dual axes.
  - Colour identifies the entity (x or y, roll or pitch, motor number) in a fixed palette order.
  - Line style identifies the source: solid = truth, dashed = estimate, dotted = setpoint.
  - Mission steps appear as a timeline strip along the top.
- **Replay** (`replay.py`): `ReplaySimulation` is a `Simulation` whose `run()` writes recorded states into the world instead of integrating physics, so pause, speed control and the HUD all work unchanged. Attitude is interpolated as quaternions (normalized lerp, sign-aligned). Interpolating Euler angles made the drone swing the wrong way through ±180° mid-flip.
- **Live tuning** (`control/tuning.py` + the F1 panel): wind, gusts, motor health and FC gains, mutated on the live objects. Gains are frozen dataclasses, so they're replaced, not edited.

---

## 7. How correctness is established

There are more than 400 tests. They check **physically meaningful outcomes**, not implementation details: free fall matches ½gt², hover thrust equals weight, ISA density matches the standard tables, a 20° roll command settles to 20°, a hovering drone in a 5 m/s wind holds position by leaning into it.

Every physics or firmware feature got such a test when it was written. Many of the design decisions above were *discovered* by a test failing, then traced to a real cause:

- the static-friction creep
- the accelerometer tilt bias
- the gyro-bias windup
- the home-averaging offset
- the circle's outward drift
- the integrator limit too small to trim out a 20%-weak motor

Closed-loop flight tests are marked `flight`, so the fast subset runs in a few seconds (`pytest -m "not flight"`).

Visual correctness, which no unit test can check, was verified by running the viewer unattended:
- `--keys` scripts key presses;
- `--auto-exit --screenshot` captures a frame;
- the screenshots were then inspected. The browser app was checked the same way with Playwright. Its playback maths is tested against Python's by running it in Node.js.

---

## 8. Known limitations and simplifications

- **Point ground contact** at the centre of mass: no landing legs, bounce, or tip-over dynamics on the ground.
- **No rotor aerodynamics beyond the static ω² curves:** no blade flapping, no translational lift, no vortex-ring state in fast descents, and no rotor inertia torque on the frame during spin-up.
- **Drag is isotropic:** the same C_d·A in every direction, applied at the centre of mass, so it never produces a moment.
- **Sensors:** GPS noise is white rather than slowly wandering. There is no sensor latency, no magnetic interference, and no vibration coupling into the IMU.
- **The FC can't fly on three motors.** That needs a dedicated failure mode that gives up yaw control.
- **The battery** has a linear voltage curve and no temperature effects. Battery voltage isn't one of the sensor readings, so the FC can't compensate for sag directly.
- **Computing uses one core.** One drone costs 0.002 to 0.005 s of wall time per simulated second (1 kHz physics, 500 Hz control). Eight drones (500/250 Hz) cost 0.03 s for the motor power and another 0.016 s for the positions, measured in a Linux container; with the physics in Python it was 0.06, 0.26 and 0.22 s. The wait still grows with drones × flight time.
- **Avoidance is local.** It looks 4 s ahead and doesn't plan routes, so it isn't globally optimal, and in a space too small for all drones the minimum distance could still be undercut, although no tested crowd did. Radio messages arrive instantly and are never lost within range. Falling drones are not avoided.
- **Taking over ignores the battery** of the drone it picks, and doesn't work in a formation. Interrupted circles, flips and hovers of a script start again.
- **Markers** react to drones by a few fixed rules and don't learn. They know nothing about drones they haven't noticed. A camera never confuses two of them, and terrain never blocks its view. A target that hides at every approach defeats the tracker for most of the time, since the drone doesn't try to stay out of its sight.
- **Python missions are fixed lists**, built before takeoff; they can't make decisions mid-flight.
