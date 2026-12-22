"""Re-fly the report's scenarios and compare with the numbers the video quotes.

Usage: python docs/video/check_results.py [--jobs N]      (fails if a displayed number differs)
Reuses docs/report/figures/make_figures.py with its output folder redirected, so the report's own
files are never touched.
"""

import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
FIGURES = HERE.parent / "report" / "figures"
WORK = HERE / "build" / "results"
GROUPS = ["motor atmosphere ground_effect gusts raw_instability integrators free_fall", "roll_step circle hover",
          "bias mission wind_step", "fault battery"]


def run_group(index: int) -> None:
    sys.path.insert(0, str(FIGURES))
    import make_figures as mf
    mf.OUT = WORK / str(index)
    mf.OUT.mkdir(parents=True, exist_ok=True)
    (mf.OUT / "results.json").unlink(missing_ok=True)
    sys.argv = ["make_figures.py", *GROUPS[index].split()]
    mf.main()


def main() -> int:
    if len(sys.argv) == 3 and sys.argv[1] == "--group":
        run_group(int(sys.argv[2]))
        return 0
    procs = [subprocess.Popen([sys.executable, __file__, "--group", str(i)], stdout=subprocess.DEVNULL)
             for i in range(len(GROUPS))]
    if any([p.wait() for p in procs]):
        print("a scenario failed to run")
        return 1
    sys.path.insert(0, str(FIGURES))
    from make_figures import FORMATS
    report = json.loads((FIGURES / "results.json").read_text())
    fresh = {}
    for i in range(len(GROUPS)):
        fresh.update({k: v for k, v in json.loads((WORK / str(i) / "results.json").read_text()).items()
                      if k != "battery_hover_current_check"})
    bad = 0
    for key, value in fresh.items():
        fmt = FORMATS.get(key, "{:.3g}") if isinstance(value, (int, float)) else "{}"
        a, b = fmt.format(report[key]), fmt.format(value)
        same = a == b
        bad += not same
        print(f"{'ok ' if same else 'DIFF'} {key:42s} report {a:>10s}  now {b:>10s}")
    print(f"{len(fresh)} numbers, {bad} differ at displayed precision")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
