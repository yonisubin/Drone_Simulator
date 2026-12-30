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

You need Python 3.11 or newer, git and a C++ compiler, because the installation compiles the firmware and the physics.

**1. Install the tools**

| System | How |
|---|---|
| Ubuntu 24.04, Debian 12 or newer | `sudo apt install git g++ python3-dev python3-venv` |
| Fedora | `sudo dnf install git gcc-c++ python3-devel` |
| Arch | `sudo pacman -S git gcc python` |
| macOS | `xcode-select --install`, and Python from [python.org](https://www.python.org/downloads/) |
| Windows | [git](https://git-scm.com), [Python](https://www.python.org/downloads/) and the [Visual Studio Build Tools](https://visualstudio.microsoft.com/visual-cpp-build-tools/) with "Desktop development with C++" |

Check the version with `python3 --version`. Ubuntu 22.04 comes with 3.10, which is too old.

**2. Download and install** (about a minute)

Linux and macOS:

```bash
git clone -b web-fleet https://github.com/yonisubin/Drone_Simulator.git
cd Drone_Simulator
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[viz,plot,dev]"
```

Windows (PowerShell):

```powershell
git clone -b web-fleet https://github.com/yonisubin/Drone_Simulator.git
cd Drone_Simulator
python -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install -e ".[viz,plot,dev]"
```

`-b web-fleet` picks the branch with the C++ firmware and the browser app; `main` doesn't have them yet.

**In every new terminal**, go to the project folder and run the activate line again before using the commands below.

**To update:** `git pull`, then the `pip install` line again. Also run that line after changing any `.cpp` or `.hpp` file.

## Quick start

```bash
python main.py --mode manual --flight-mode position                # fly it: X arms, Space climbs, W/A/S/D move
python main.py --mode mission --mission missions/demo.yaml         # watch a scripted flight
python main.py --mode fleet                                        # plan a fleet in the browser, then watch it (Ctrl+C in the terminal stops it)
python main.py --mode fleet --fleet fleets/crossing_scripts.yaml   # five drones, five scripts, avoiding each other
python main.py --mode fleet --fleet fleets/takeover_demo.yaml      # two drones fail, the others finish their tasks
python main.py --mode fleet --fleet fleets/targets_demo.yaml       # circling, following two targets, one that hides
```

**[docs/USAGE.md](docs/USAGE.md) is the full guide:** every mode, key, option and file format.

## Tests

```bash
python -m pytest                   # everything (under a minute)
python -m pytest -m "not flight"   # skip the closed-loop flights (a few seconds)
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
