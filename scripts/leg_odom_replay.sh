#!/usr/bin/env bash
# 녹화한 관절·접촉·IMU 를 다시 틀어 다리 오도메트리 노드 + EKF 를 돌리고, 결과를 새 bag 으로 남긴다.
#   scripts/leg_odom_replay.sh <입력 bag> <출력 bag> [slip_weighting: true|false]
# 그 뒤 scripts/leg_odom_eval.py <출력 bag> 으로 위치 오차를 본다.
cd "$(dirname "$0")/../ros2_ws"
source /opt/ros/jazzy/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=7 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
rm -rf "$2"
ros2 run seungho leg_odom_node --ros-args -p use_sim_time:=true -p slip_weighting:=${3:-true} > /dev/null 2>&1 &
ros2 run robot_localization ekf_node --ros-args -r __node:=leg_ekf --params-file src/seungho/config/ekf.yaml \
  -p use_sim_time:=true -r odometry/filtered:=leg_odom/odom > /dev/null 2>&1 &
ros2 bag record -s mcap -o "$2" /leg_odom/odom /leg_odom/slip /speed_limit /gt/odom /joint_states /foot_forces /imu > /dev/null 2>&1 &
REC=$!
sleep 3
ros2 bag play "$1" --topics /clock /imu /joint_states /foot_forces /gt/odom > /dev/null 2>&1
kill -TERM $REC; wait $REC 2>/dev/null   # 백그라운드 프로세스는 SIGINT 를 무시한다
pkill -TERM -f "[l]eg_odom_node"; pkill -TERM -f "__node:=[l]eg_ekf"
