#!/usr/bin/env bash
# 시뮬이 도는 동안 센서·정답 토픽을 rosbag으로 녹화한다. 사용: scripts/record_bag.sh <이름>
# 저장 위치: $DS_DATA/bags/<이름>  (Ctrl+C 또는 SIGINT로 종료)
DS_DATA=${DS_DATA:-$(cd "$(dirname "$0")/.." && pwd)/data}
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
exec ros2 bag record -s mcap -o "${BAG_DIR:-$DS_DATA/bags}/$1" \
  /points /imu /image_raw /camera_info /tf_static /clock /gt/odom
