#!/usr/bin/env bash
# Full 1065 s 1x validation for fixed / projection P1 / P2 + mode1 smoother.
# Usage: ./uwb_fg/run_dp_proj_full.sh p0|p1|p2
set -u
MODE="${1:-p1}"
ROOT="/home/whysad/实验数据处理/nav_ekf_dis-main/20260323nav_kf"
BAG="/home/whysad/实验数据处理/prepared_bags/l3_mems_0611_2_nav_kf_input_with_156_3_range.bag"
source /opt/ros/noetic/setup.bash
source "$ROOT/devel/setup.bash"

case "$MODE" in
  p0)
    CFG="$ROOT/src/kfnav_gi/config/gi_config_dp_p0.yaml"
    DP_PROJ=false; TAU=0.2; OUT=/tmp/uwb_dp_proj/p0 ;;
  p1)
    CFG="$ROOT/src/kfnav_gi/config/gi_config_dp_proj_p1.yaml"
    DP_PROJ=true; TAU=0.2; OUT=/tmp/uwb_dp_proj/p1 ;;
  p2)
    CFG="$ROOT/src/kfnav_gi/config/gi_config_dp_proj_p2.yaml"
    DP_PROJ=true; TAU=0.1; OUT=/tmp/uwb_dp_proj/p2 ;;
  *) echo "unknown mode $MODE"; exit 1 ;;
esac
mkdir -p "$OUT/debug"
rm -f "$OUT"/*nav.txt "$OUT"/mode1.csv /tmp/uwb_smoothed.csv
roscore > "$OUT/roscore.log" 2>&1 &
MP=$!
sleep 4
roslaunch kfnav_gi rt_kf_dp_smoother.launch \
  config:="$CFG" dump_root:="$OUT/" \
  dp_proj:=$DP_PROJ dp_proj_threshold:=$TAU dp_proj_window:=5.0 \
  > "$OUT/launch.log" 2>&1 &
LP=$!
sleep 8
rosbag play "$BAG" --start 500 --duration 1065 > "$OUT/play.log" 2>&1
RC=$?
sleep 5
rosnode kill /FIX2 /uwb_smoother >/dev/null 2>&1 || true
sleep 3
kill "$LP" 2>/dev/null || true
kill "$MP" 2>/dev/null || true
sleep 2
[ -f /tmp/uwb_smoothed.csv ] && cp /tmp/uwb_smoothed.csv "$OUT/mode1.csv"
echo "RC=$RC lines=$(wc -l < /tmp/uwb_smoothed.csv 2>/dev/null || echo 0)"
ls -lt "$OUT"/*nav.txt 2>/dev/null | head -2
echo DONE
