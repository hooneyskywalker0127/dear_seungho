#!/usr/bin/env bash
# Run FAST-LIO on a recorded bag, record its /Odometry (+ /cloud_registered) and print ATE vs /gt/odom.
# Usage: scripts/run_fast_lio_bag.sh [BAG] [OUT_DIR] [RATE] [CONFIG]
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export DS_DATA=${DS_DATA:-$REPO/data}
BAG="${1:-$DS_DATA/bags/selftest1}"
OUT="${2:-$DS_DATA/runs/fast_lio_$(date +%Y%m%d_%H%M%S)}"
RATE="${3:-3}"
CONFIG="${4:-$REPO/ros2_ws/src/seungho/config/fast_lio.yaml}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"   # keep away from the live simulator's domain
source /opt/ros/jazzy/setup.bash
source "$REPO/ros2_ws/install/setup.bash"

mkdir -p "$OUT"
export ROS_LOG_DIR="$OUT/ros_log"
rm -rf "$OUT/est"
PIDS=()
# background jobs of a non-interactive bash ignore SIGINT, so also send SIGTERM (rosbag2 finalises on it)
cleanup() { for s in INT TERM; do for p in "${PIDS[@]}"; do kill -$s -- "-$p" 2>/dev/null || true; done; done; sleep 4
            for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null || true; done; }
trap cleanup EXIT

setsid ros2 launch "$REPO/ros2_ws/src/seungho/launch/fast_lio.launch.py" config:="$CONFIG" \
    > "$OUT/fast_lio.log" 2>&1 &
PIDS+=($!)
setsid ros2 bag record -s mcap -o "$OUT/est" --use-sim-time /Odometry /cloud_registered \
    > "$OUT/record.log" 2>&1 &
PIDS+=($!)
sleep 4

# the bag already contains /clock, so no --clock
ros2 bag play "$BAG" --rate "$RATE" --topics /points /imu /clock > "$OUT/play.log" 2>&1
sleep 2
cleanup
trap - EXIT
sleep 1

python3 "$REPO/scripts/eval_ate.py" --est-bag "$OUT/est" --est-topic /Odometry \
    --gt-bag "$BAG" --gt-topic /gt/odom --csv "$OUT/traj.csv" | tee "$OUT/ate.txt"
