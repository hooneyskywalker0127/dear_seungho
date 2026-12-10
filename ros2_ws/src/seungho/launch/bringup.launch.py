"""전체 자율 스택 실행 (Isaac 시뮬은 scripts/sim.sh 로 따로 띄운다).

  ros2 launch seungho bringup.launch.py                 # SLAM(FAST-LIO2) 사용
  ros2 launch seungho bringup.launch.py source:=gt      # 디버그: 시뮬 정답 위치 사용
  ros2 launch seungho bringup.launch.py max_step:=0.03  # 바퀴 로봇 가정 (비교 실험)
  ros2 launch seungho bringup.launch.py mission:=false  # 지도·주행만 (탐사·미션 끔)
  ros2 launch seungho bringup.launch.py detect:=false   # 검출기 없이 (탐사만 끝까지)
  ros2 launch seungho bringup.launch.py team:=true      # 이종 협업: Go2 정찰 + ANYmal 지원 (sim.sh --second anymal_d)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("seungho")
    nav2_yaml = os.path.join(share, "config", "nav2.yaml")
    sim_time = {"use_sim_time": True}
    source, max_step, mission, team = (LaunchConfiguration(n) for n in ("source", "max_step", "mission", "team"))

    nav2 = [
        Node(package=pkg, executable=exe, name=name, output="screen", parameters=[nav2_yaml, sim_time])
        for pkg, exe, name in [
            ("nav2_controller", "controller_server", "controller_server"),
            ("nav2_planner", "planner_server", "planner_server"),
            ("nav2_behaviors", "behavior_server", "behavior_server"),
            ("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
        ]
    ]
    nav2.append(Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager", output="screen",
        parameters=[sim_time, {"autostart": True, "bond_timeout": 20.0,
                               "node_names": ["controller_server", "planner_server", "behavior_server", "bt_navigator"]}]))

    def ours(exe, extra=None, **kw):
        return Node(package="seungho", executable=exe, output="screen", parameters=[sim_time, extra or {}], **kw)

    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="slam", description="slam | gt(디버그)"),
        DeclareLaunchArgument("max_step", default_value="0.20", description="넘을 수 있는 단차 [m]. Go2 0.20, 바퀴 0.03"),
        DeclareLaunchArgument("mission", default_value="true"),
        DeclareLaunchArgument("team", default_value="false", description="두 번째 로봇(지원, /b)과 협업. 시뮬은 --second 로 띄울 것"),
        DeclareLaunchArgument("detect", default_value="true", description="검출·퓨전 노드 실행 여부"),
        DeclareLaunchArgument("target", default_value="red bag", description="찾을 물체 (영어 문구)"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "fast_lio.launch.py")),
            condition=LaunchConfigurationEquals("source", "slam")),
        ours("odom_tf_node", {"source": source}),
        ours("terrain_node", {"max_step": max_step}),
        *nav2,
        ours("explore_node", condition=IfCondition(mission)),
        # 검출기는 torch 가 필요해 별도 파이썬 환경으로 실행한다 (docs/open_source.md 참고)
        ours("detect_fuse_node", {"target": LaunchConfiguration("target")},
             prefix=os.environ.get("DS_VENV", os.environ.get("DS_DATA", "data") + "/venv") + "/bin/python",
             condition=IfCondition(LaunchConfiguration("detect"))),
        # 협업(team:=true)이면 정찰 로봇은 목표 보고 뒤 지원 로봇이 도착할 때까지 현장에서 기다린다
        ours("mission_node", {"wait_for": PythonExpression(["'/b/mission/state' if '", team, "' == 'true' else ''"])},
             condition=IfCondition(mission)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "responder.launch.py")),
            condition=IfCondition(team)),
        # 다리 오도메트리(관절 + 발 접촉) + 미끄러짐 감지 -> robot_localization EKF 로 IMU 와 융합 (/leg_odom/odom)
        ours("leg_odom_node"),
        Node(package="robot_localization", executable="ekf_node", name="leg_ekf", output="screen",
             parameters=[os.path.join(share, "config", "ekf.yaml"), sim_time],
             remappings=[("odometry/filtered", "leg_odom/odom")]),
        ours("eval_node"),
    ])
