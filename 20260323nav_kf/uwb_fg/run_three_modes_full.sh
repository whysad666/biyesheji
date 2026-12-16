#!/usr/bin/env bash
# Run the three-way comparison over the full 1065 s bag at 1x:
#   EKF only (FIX2 output) + FG mode 0 (start prior) + FG mode 1 (weak prior).
# Outputs:
#   /tmp/uwb_modes/mode0.csv
#   /tmp/uwb_modes/mode1.csv
#   /tmp/uwb_modes/<timestamp>nav.txt  (EKF)
set -u

WORKSPACE="/home/whysad/实验数据处理/nav_ekf_dis-main/20260323nav_kf"
BAG="/home/whysad/实验数据处理/prepared_bags/l3_mems_0611_2_nav_kf_input_with_156_3_range.bag"
OUT="/tmp/uwb_modes"

source /opt/ros/noetic/setup.bash
source "${WORKSPACE}/devel/setup.bash"
mkdir -p "${OUT}"
rm -f "${OUT}/mode0.csv" "${OUT}/mode1.csv" "${OUT}"/*nav.txt

MASTER_PID=""
if ! rostopic list >/dev/null 2>&1; then
  roscore > "${OUT}/roscore.log" 2>&1 &
  MASTER_PID=$!
  sleep 4
fi

roslaunch kfnav_gi uwb_modes.launch dump_root:="${OUT}/" > "${OUT}/launch.log" 2>&1 &
LPID=$!
sleep 10

rosbag play "${BAG}" --start 500 --duration 1065 > "${OUT}/play.log" 2>&1
PLAY_RC=$?
sleep 5

rosnode kill /FIX2 /sm_mode0 /sm_mode1 >/dev/null 2>&1 || true
sleep 3
kill "${LPID}" 2>/dev/null || true
if [ -n "${MASTER_PID}" ]; then kill "${MASTER_PID}" 2>/dev/null || true; fi
sleep 2

echo "PLAY_RC=${PLAY_RC}"
echo "mode0_lines=$(wc -l < "${OUT}/mode0.csv" 2>/dev/null || echo 0)"
echo "mode1_lines=$(wc -l < "${OUT}/mode1.csv" 2>/dev/null || echo 0)"
ls -lt "${OUT}"/*nav.txt 2>/dev/null | head -2
echo "DONE"

# Evaluate after the run:
# python3 "${WORKSPACE}/uwb_fg/eval_online.py" --smoothed "${OUT}/mode0.csv" --dump-root "${OUT}"
# python3 "${WORKSPACE}/uwb_fg/eval_online.py" --smoothed "${OUT}/mode1.csv" --dump-root "${OUT}"
