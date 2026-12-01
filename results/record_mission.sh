#!/usr/bin/env bash
# Fresh PX4 SITL + Gazebo + DDS agent, then the mission in THIS terminal, then the scorer.
# Run it from an Ubuntu terminal placed next to the Gazebo window while screen recording.

REPO=~/uav-ugv
OUT=$REPO/results/recording_run
mkdir -p "$OUT"

echo "[setup] stopping any previous simulation..."
tmux kill-session -t mission 2>/dev/null
tmux send-keys -t px4 "shutdown" Enter 2>/dev/null; sleep 4
tmux kill-session -t px4 2>/dev/null
pkill -x px4 2>/dev/null
pkill -f "gz sim -" 2>/dev/null
sleep 2

source /opt/ros/humble/setup.bash
source $REPO/ros2_ws/install/setup.bash

if ! pgrep -x MicroXRCEAgent >/dev/null; then
  echo "[setup] starting DDS agent"
  nohup MicroXRCEAgent udp4 -p 8888 > "$OUT/dds_agent.log" 2>&1 &
fi

echo "[setup] starting PX4 SITL + Gazebo (window opens shortly)..."
cd ~/PX4-Autopilot
tmux new-session -d -s px4 -x 200 -y 50 "make px4_sitl gz_x500 2>&1 | tee $OUT/px4_sitl.log"
for i in $(seq 1 90); do grep -q "Ready for takeoff" "$OUT/px4_sitl.log" 2>/dev/null && break; sleep 2; done
for p in "NAV_DLL_ACT 0" "COM_RCL_EXCEPT 4" "COM_OF_LOSS_T 3"; do tmux send-keys -t px4 "param set $p" Enter; sleep 1; done
grep -q "Ready for takeoff" "$OUT/px4_sitl.log" || { echo "PX4 did not become ready; see $OUT/px4_sitl.log"; exit 1; }

echo
echo "=== PX4 ready. Arrange Gazebo next to this terminal, start recording, then press Enter. ==="
read -r _

cd $REPO
rm -f "$OUT/tracker_log.csv"
timeout 150 ros2 launch uav_ugv_tracker tracker.launch.py csv_path:=$OUT/tracker_log.csv 2>&1 \
  | tee "$OUT/tracker_launch.log" \
  | grep --line-buffered -E "state |ABORT|ERROR" &
LP=$!
until grep -qE "[-]> (DONE|ABORTED)" "$OUT/tracker_launch.log" 2>/dev/null; do sleep 1; kill -0 $LP 2>/dev/null || break; done
sleep 2; pkill -f "ros2 launch uav_ugv_tracker" 2>/dev/null; wait $LP 2>/dev/null

echo
echo "=== Scorer ==="
ros2 run uav_ugv_tracker evaluate_log "$OUT/tracker_log.csv" | tee "$OUT/evaluation.txt"
