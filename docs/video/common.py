"""Shared paths, script loading and timing for the explainer video build."""

from __future__ import annotations

import json
import re
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
BUILD = HERE / "build"
AUDIO, FLIGHTS, CLIPS, CHAPTERS = (BUILD / d for d in ("audio", "flights", "clips", "chapters"))
for _d in (AUDIO, FLIGHTS, CLIPS, CHAPTERS):
    _d.mkdir(parents=True, exist_ok=True)

FPS, WIDTH, HEIGHT = 30, 1920, 1080
RESULTS = json.loads((ROOT / "docs/report/figures/results.json").read_text())
RESULTS |= {"wind_lean": -RESULTS["wind_step_final_pitch"], "wind_lean_theory": -RESULTS["wind_step_pitch_theory"]}  # spoken without the sign

# [[written|spoken]] lets the captions show "3.7°" while the voice says "three point seven degrees".
_DUAL = re.compile(r"\[\[(.+?)\|(.+?)\]\]")


def chapter_files() -> list[Path]:
    return sorted((HERE / "script").glob("*.yaml"))


def load_chapter(name: str) -> dict:
    """name: file stem or two-digit number. Adds `caption` and `spoken` to every beat."""
    path = next(p for p in chapter_files() if p.stem == name or p.stem[:2] == name)
    data = yaml.safe_load(path.read_text())
    data["name"] = path.stem
    for beat in data["beats"]:
        text = " ".join(beat["say"].split()).format(**RESULTS)
        beat["caption"] = _DUAL.sub(r"\1", text)
        beat["spoken"] = _DUAL.sub(r"\2", text)
    return data


def load_timing(name: str) -> dict:
    """{'total': s, 'beats': {id: (start, duration)}} measured from the synthesized narration."""
    return json.loads((AUDIO / f"{load_chapter(name)['name']}.json").read_text())
