"""두 번째 로봇(지원 로봇, 이름공간 /b)의 자율 스택. bringup.launch.py 가 team:=true 일 때 포함한다.

지원 로봇은 탐사하지 않는다. 자기 LiDAR·IMU 로 자기 위치를 추정하고(FAST-LIO2) 자기 지형 지도를 만들면서,
정찰 로봇이 보고한 목표 좌표(/target/pose)로 간다. 두 로봇이 공유하는 것은 map 좌표계와 목표 좌표다.
map 좌표계 = 정찰 로봇의 출발 자세. 지원 로봇의 출발 위치는 배치할 때 아는 값(start_in_map)으로 준다.

설정은 첫 로봇용 nav2.yaml / fast_lio.yaml 을 읽어 이 로봇에 맞게 고쳐 쓴다 (좌표계 이름, 토픽, 몸 크기, 단차 한계).
"""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

NS = "b"
START_IN_MAP = [-1.3, 0.0, 0.0]   # sim/run_sim.py 의 SECOND_OFFSET 과 같아야 한다
LIDAR_IN_BASE = [0.25, 0.0, 0.22]  # sim/run_sim.py 의 ROBOTS["anymal_d"]["lidar"] 와 같아야 한다
MAX_STEP = 0.25                    # ANYmal 이 넘을 수 있는 단차 [m]
RADIUS = 0.45


def nav2_params(src):
    p = yaml.safe_load(open(src))
    base, odom = f"{NS}/base_link", f"{NS}/odom"
    p["bt_navigator"]["ros__parameters"].update(robot_base_frame=base, odom_topic=f"/{NS}/odom")
    p["behavior_server"]["ros__parameters"].update(robot_base_frame=base, local_frame=odom)
    for name, frame in (("local_costmap", odom), ("global_costmap", "map")):
        c = p[name][name]["ros__parameters"]
        c.update(robot_base_frame=base, global_frame=frame, robot_radius=RADIUS)
        c["static_layer"]["map_topic"] = f"/{NS}/map"
        c["inflation_layer"]["inflation_radius"] = 0.8
    p["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"] = True  # 아직 안 본 곳을 지나 목표로 간다
    p["controller_server"]["ros__parameters"]["FollowPath"]["vx_max"] = 0.7
    f = tempfile.NamedTemporaryFile("w", suffix=".yaml", prefix="nav2_b_", delete=False)
    yaml.safe_dump({NS: p}, f)  # 이름공간 아래로 한 단 내려 쓴다
    return f.name


def generate_launch_description():
    share = get_package_share_directory("seungho")
    nav2_yaml = nav2_params(os.path.join(share, "config", "nav2.yaml"))
    sim_time = {"use_sim_time": True}
    nav_nodes = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]
    pkgs = {"controller_server": "nav2_controller", "planner_server": "nav2_planner",
            "behavior_server": "nav2_behaviors", "bt_navigator": "nav2_bt_navigator"}

    def ours(exe, params, **kw):
        return Node(package="seungho", executable=exe, namespace=NS, output="screen", parameters=[sim_time, params], **kw)

    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="slam"),
        Node(package="fast_lio", executable="fastlio_mapping", namespace=NS, output="screen",
             parameters=[os.path.join(share, "config", "fast_lio.yaml"), sim_time,
                         {"common.lid_topic": f"/{NS}/points", "common.imu_topic": f"/{NS}/imu",
                          "mapping.extrinsic_T": LIDAR_IN_BASE}],
             # FAST-LIO 가 내는 TF(camera_init->body)는 쓰지 않는다. 첫 로봇 것과 섞이지 않게 다른 토픽으로 보낸다
             remappings=[("/tf", f"/{NS}/tf_fastlio"), ("/Odometry", f"/{NS}/Odometry"), ("/path", f"/{NS}/path"),
                         ("/cloud_registered", f"/{NS}/cloud_registered"),
                         ("/cloud_registered_body", f"/{NS}/cloud_registered_body"),
                         ("/Laser_map", f"/{NS}/Laser_map"), ("/cloud_effected", f"/{NS}/cloud_effected")]),
        ours("odom_tf_node", {"prefix": f"{NS}/", "odom_topic": f"/{NS}/Odometry", "start_in_map": START_IN_MAP}),
        ours("terrain_node", {"cloud_topic": f"/{NS}/points", "map_topic": f"/{NS}/map", "max_step": MAX_STEP}),
        *[Node(package=pkgs[n], executable=n, name=n, namespace=NS, output="screen", parameters=[nav2_yaml, sim_time])
          for n in nav_nodes],
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager", namespace=NS,
             output="screen", parameters=[sim_time, {"autostart": True, "bond_timeout": 20.0, "node_names": nav_nodes}]),
        ours("mission_node", {"role": "responder", "base_frame": f"{NS}/base_link", "standoff": 2.6}),
    ])
