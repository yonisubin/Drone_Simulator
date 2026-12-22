#!/bin/bash
# Contact sheet of single frames from unrendered shots: stills.sh out.png [columns] shot:t1,t2 ...
out=$1; cols=$2; shift 2; d=$(mktemp -d); export LP_NUM_THREADS=1
printf "%s\n" "$@" | nl -w2 -nrz -s: | xargs -P 4 -I{} python "$(dirname "$0")/render3d/stills.py" {} "$d" 2>/dev/null
ffmpeg -loglevel error -y -pattern_type glob -i "$d/*.png" -vf "tile=${cols}x$(( ($(ls "$d" | wc -l) + cols - 1) / cols )):padding=4" -frames:v 1 "$out"; rm -r "$d"
