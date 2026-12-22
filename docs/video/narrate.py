"""Synthesize the narration with Kokoro and measure how long every beat takes.

python narrate.py [chapter ...] [--voice af_heart] [--speed 0.95]
Writes build/audio/<chapter>.wav and .json (beat start times). Each beat is cached by its text.
"""

import argparse
import hashlib
import json

import numpy as np
import soundfile as sf

from common import AUDIO, BUILD, chapter_files, load_chapter

RATE = 24000
LEAD, GAP, TAIL = 0.6, 0.45, 1.0  # s of silence: before a chapter, between beats, after a chapter


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("chapters", nargs="*")
    ap.add_argument("--voice", default="af_heart")
    ap.add_argument("--speed", type=float, default=0.95)
    args = ap.parse_args()
    cache = AUDIO / "beats"
    cache.mkdir(exist_ok=True)
    engine = None
    grand = 0.0
    for name in args.chapters or [p.stem for p in chapter_files()]:
        ch = load_chapter(name)
        parts, beats, n = [np.zeros(round(LEAD * RATE), np.float32)], {}, round(LEAD * RATE)
        start = 0
        for i, beat in enumerate(ch["beats"]):
            key = hashlib.sha1(f"{args.voice}|{args.speed}|{beat['spoken']}".encode()).hexdigest()[:16]
            wav = cache / f"{key}.wav"
            if not wav.exists():
                if engine is None:
                    from kokoro_onnx import Kokoro
                    engine = Kokoro(str(BUILD / "models/kokoro-v1.0.onnx"), str(BUILD / "models/voices-v1.0.bin"))
                audio, rate = engine.create(beat["spoken"], voice=args.voice, speed=args.speed, lang="en-us")
                assert rate == RATE
                sf.write(wav, audio, RATE)
            audio, _ = sf.read(wav, dtype="float32")
            pause = TAIL if i == len(ch["beats"]) - 1 else GAP
            speech_start = n
            parts += [audio, np.zeros(round((pause + beat.get("hold", 0)) * RATE), np.float32)]
            n += len(parts[-2]) + len(parts[-1])
            beats[beat["id"]] = {"start": start / RATE, "duration": (n - start) / RATE,
                                 "speech_start": speech_start / RATE, "speech": len(audio) / RATE}
            start = n
        sf.write(AUDIO / f"{ch['name']}.wav", np.concatenate(parts), RATE)
        (AUDIO / f"{ch['name']}.json").write_text(json.dumps({"total": n / RATE, "beats": beats}, indent=1))
        grand += n / RATE
        print(f"{ch['name']:20s} {n / RATE:7.1f} s", flush=True)
    print(f"total {grand / 60:.1f} min")


if __name__ == "__main__":
    main()
