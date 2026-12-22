#!/bin/bash
# Quick layout check: prev.sh NN [step] -> contact sheets of the 2 fps preview in build/logs/pNN_*.png
cd "$(dirname "$0")"; n=$1; step=${2:-5}
build/venv/bin/python build.py preview $n > build/logs/prev$n.log 2>&1; f=$(grep -a mp4 build/logs/prev$n.log | tail -1); grep -a "LATE\|Error\|error" build/logs/prev$n.log
[ -f "$f" ] || { tail -5 build/logs/prev$n.log; exit 1; }
rm -f build/logs/p${n}_*.png; ffmpeg -loglevel error -y -i "$f" -vf "select='not(mod(n+$step\,$((step*2))))',scale=640:-1,tile=4x5:padding=4" -vsync vfr build/logs/p${n}_%d.png; ls build/logs/p${n}_*.png
