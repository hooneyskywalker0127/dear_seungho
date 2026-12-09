#!/usr/bin/env bash
# Isaac 쪽 실행. 인자는 sim/run_sim.py 로 그대로 전달된다.
# Isaac(Python 3.11)은 시스템 ROS(Python 3.12)와 섞이면 안 되므로, ROS를 source 한 셸에서 불러도
# 되도록 여기서 ROS 환경변수를 걷어내고 Isaac Sim 내장 ROS2 라이브러리만 쓰게 한다.
ENV=${ISAACLAB_ENV:-$HOME/miniconda3/envs/env_isaaclab}
BRIDGE=$ENV/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/jazzy
unset PYTHONPATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH ROS_PYTHON_VERSION ROS_VERSION
CLEAN_LD=$(echo "${LD_LIBRARY_PATH:-}" | tr ':' '\n' | grep -v -e '^/opt/ros' -e 'ros2_ws/install' | paste -sd: -)
export LD_LIBRARY_PATH=$BRIDGE/lib${CLEAN_LD:+:$CLEAN_LD}
export OMNI_KIT_ACCEPT_EULA=YES ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
exec "$ENV/bin/python" "$(dirname "$0")/../sim/run_sim.py" "$@"
