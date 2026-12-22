#!/bin/bash
# Contact sheet of a video: sheet.sh in.mp4 out.png "t1 t2 ..." [columns]
i=0; d=$(mktemp -d); for t in $3; do ffmpeg -loglevel error -ss $t -i "$1" -frames:v 1 -vf scale=640:-1 $d/$(printf %03d $i).png; i=$((i+1)); done
ffmpeg -loglevel error -y -i $d/%03d.png -vf "tile=${4:-3}x$(( (i + ${4:-3} - 1) / ${4:-3} )):padding=4" -frames:v 1 "$2"; rm -r "$d"
