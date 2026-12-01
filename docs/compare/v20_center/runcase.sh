#!/bin/bash
d=$1; w=$2
U="uv run -q --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python"
cd $d/scripts; mkdir -p $d/out
export MONITOR_ARM_NOWALL=$w
for s in check_scene check_cameras video_motion "sim_safety --no-video" sim_motion cushion_check load_sweep spring_check estop_sweep; do
  n=${s%% *}; timeout 7200 $U $n.py ${s#$n} > $d/out/$n.txt 2>&1; echo "EXIT $?" >> $d/out/$n.txt
done
