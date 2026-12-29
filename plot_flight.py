"""Plot a telemetry CSV: python plot_flight.py telemetry_demo.csv [--out demo.png] [--show]"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from dronesim.plotting import plot_flight  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Plot a flight telemetry CSV")
    p.add_argument("csv", type=Path)
    p.add_argument("--out", type=Path, help="PNG path (default: next to the CSV)")
    p.add_argument("--show", action="store_true", help="open an interactive window too")
    args = p.parse_args(argv)
    out = args.out or args.csv.with_suffix(".png")
    try:
        plot_flight(args.csv, out, show=args.show)
    except (OSError, ValueError, KeyError) as e:
        print(f"error plotting {args.csv}: {e}")
        return 2
    print(f"saved {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
