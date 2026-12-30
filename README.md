# Drone Sim

A 3D quadcopter simulator. The flight controller is C++, as on a real drone, and so is the physics, for speed; missions, fleets and the apps are Python. The drone is flown like a real flight-controller board flies it: by setting the speed of its 4 brushless motors. You can drive the motors directly from the keyboard, fly through a simulated flight controller, script whole missions, or fly a fleet of any size, in formation or with a script for each drone, computed first and watched afterwards in the browser. Drones on their own scripts talk to each other to keep a minimum distance, and take over the tasks of drones that fail.

The physics covers:
- gravity
- air that thins with altitude, so there's less thrust higher up
- wind with gusts
- drag
- ground effect
- motor spin-up delay
- an optional battery that sags as it drains

The flight controller sees only noisy simulated sensors (gyro, accelerometer, barometer, compass, GPS), the same as real hardware. It is plain C++17 in `firmware/`, without heap memory or exceptions, so it could also be compiled for a microcontroller.

## Setup

You need Python 3.11 or newer and a C++ compiler, because the installation compiles the firmware and the physics:
- Windows: [Visual Studio Build Tools](https://visualstudio.microsoft.com/visual-cpp-build-tools/) with "Desktop development with C++".
- macOS: `xcode-select --install`. Linux: `g++` and the Python headers, such as `apt install g++ python3-dev`.

```bash
python -m venv .venv
.venv/Scripts/python -m pip install -e ".[viz,plot,dev]"     # Windows (use .venv/bin/python elsewhere)
```

Run the second line again after changing any `.cpp` or `.hpp` file.

## Quick start

```bash
.venv/Scripts/python main.py --mode manual --flight-mode position                # fly it: X arms, Space climbs, W/A/S/D move
.venv/Scripts/python main.py --mode mission --mission missions/demo.yaml         # watch a scripted flight
.venv/Scripts/python main.py --mode fleet                                        # plan a fleet in the browser, then watch it
.venv/Scripts/python main.py --mode fleet --fleet fleets/crossing_scripts.yaml   # five drones, five scripts, avoiding each other
.venv/Scripts/python main.py --mode fleet --fleet fleets/takeover_demo.yaml      # two drones fail, the others finish their tasks
.venv/Scripts/python main.py --mode fleet --fleet fleets/targets_demo.yaml       # circling, following two targets, one that hides
```

**[docs/USAGE.md](docs/USAGE.md) is the full guide:** every mode, key, option and file format.

## Tests

```bash
.venv/Scripts/python -m pytest                    # everything (under a minute)
.venv/Scripts/python -m pytest -m "not flight"    # skip the closed-loop flights (a few seconds)
```

## Further reading

| Document | What's in it |
|---|---|
| `docs/USAGE.md` | How to use everything: modes, keys, options, file formats, troubleshooting |
| `docs/Drone_Sim_Report.pdf` | Full project report (LaTeX source in `docs/report/`): theory, models, derivations, results, citations |
| `docs/DESIGN.md` | The architecture, the engineering decisions behind it, and the physics and control theory the code implements |
| [`docs/REPO_MAP.md`](docs/REPO_MAP.md) | Diagrams of the modules, classes and functions, and who uses whom |
| `docs/PLAN.md` | The staged development plan |
| `CLAUDE.md` | Conventions for contributors |

## License

MIT. See [LICENSE](LICENSE).
