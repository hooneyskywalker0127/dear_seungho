#!/usr/bin/env bash
# ROS2 쪽 자율 스택 실행. 인자는 bringup.launch.py 로 전달 (예: source:=gt max_step:=0.03).
# 시뮬(scripts/sim.sh)과는 다른 셸에서 실행한다.
export DS_DATA=${DS_DATA:-$(cd "$(dirname "$0")/.." && pwd)/data}
cd "$(dirname "$0")/../ros2_ws"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
exec ros2 launch seungho bringup.launch.py "$@"
