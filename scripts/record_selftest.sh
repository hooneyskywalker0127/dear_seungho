#!/usr/bin/env bash
# 정답 위치로 정해진 경로를 걷는 시험(--selftest)을 돌리면서 토픽을 녹화한다. 자율 스택은 띄우지 않는다.
#   scripts/record_selftest.sh <bag 이름> [시뮬 인자...]
#   예: scripts/record_selftest.sh slick1 --slick 0.25 --route "8.5,7;8.5,-1.5"
# 녹화 토픽은 환경변수 TOPICS 로 바꿀 수 있다. 저장: $DS_DATA/bags/<이름>
cd "$(dirname "$0")/.."
export DS_DATA=${DS_DATA:-$PWD/data}   # 큰 파일(rosbag, 실행 기록, 가중치, venv) 폴더
NAME=$1; shift
BAG=$DS_DATA/bags/$NAME
scripts/kill_all.sh > /dev/null
rm -rf "$BAG"
( source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  exec ros2 bag record -s mcap -o "$BAG" ${TOPICS:-/clock /imu /joint_states /foot_forces /gt/odom /gt/info /gt/event /tf_static /points /image_raw /camera_info} ) > /dev/null 2>&1 &
REC=$!
timeout ${DUR:-600} scripts/sim.sh --headless --selftest "$@" 2>&1 | grep -E "RESULT|넘어짐|셔터|걸림|Traceback|Error:"
kill -TERM $REC; wait $REC 2>/dev/null
scripts/kill_all.sh > /dev/null
du -sh "$BAG" | cut -f1
