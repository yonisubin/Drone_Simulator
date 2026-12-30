# Drone Sim

A 3D quadcopter simulator in Python. The drone is flown like a real flight-controller board flies it: by setting the speed of its 4 brushless motors. You can drive the motors directly from the keyboard, fly through a simulated flight controller, script whole missions, or fly a fleet of any size, in formation or with a script for each drone, computed first and watched afterwards. Drones on their own scripts talk to each other to keep a minimum distance, and take over the tasks of drones that fail.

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

## Quick start

```bash
.venv/Scripts/python main.py --mode manual --flight-mode position                # fly it: X arms, Space climbs, W/A/S/D move
.venv/Scripts/python main.py --mode mission --mission missions/demo.yaml         # watch a scripted flight
.venv/Scripts/python main.py --mode fleet                                        # plan a fleet on the setup screen, then watch it
.venv/Scripts/python main.py --mode fleet --fleet fleets/crossing_scripts.yaml   # five drones, five scripts, avoiding each other
.venv/Scripts/python main.py --mode fleet --fleet fleets/takeover_demo.yaml      # two drones fail, the others finish their tasks
.venv/Scripts/python main.py --mode fleet --fleet fleets/targets_demo.yaml       # circling, following two targets, one that hides
```

**[docs/USAGE.md](docs/USAGE.md) is the full guide:** every mode, key, option and file format.

## Tests

```bash
.venv/Scripts/python -m pytest                    # everything (~4.5 min)
.venv/Scripts/python -m pytest -m "not flight"    # skip the slow closed-loop flights (~1 min)
```

## Further reading

| Document | What's in it |
|---|---|
| `docs/USAGE.md` | How to use everything: modes, keys, options, file formats, troubleshooting |
| `docs/Drone_Sim_Report.pdf` | Full project report (LaTeX source in `docs/report/`): theory, models, derivations, results, citations |
| `docs/DESIGN.md` | The architecture, the engineering decisions behind it, and the physics and control theory the code implements |
| [`docs/repo_map.html`](docs/repo_map.html) | A clickable map of every module, class and function, and who uses whom. Download it and open it in a browser |
| `docs/PLAN.md` | The staged development plan |
| `CLAUDE.md` | Conventions for contributors |

## License

MIT. See [LICENSE](LICENSE).
