#!/usr/bin/env python3
"""SLAM 비교: 같은 rosbag에서 FAST-LIO2(녹화된 /Odometry)와 KISS-ICP(LiDAR만, 여기서 다시 계산)의 궤적을
시뮬 정답과 비교한다. 구간(미로 / 턱·잔해 / 계단)별 오차도 낸다.

    source /opt/ros/jazzy/setup.bash
    /mnt/data2/dear_seungho/venv/bin/python scripts/slam_compare.py <bag> [--out docs/results/slam.json]

오차 = 궤적 전체를 정답에 강체 정렬(회전+이동)한 뒤의 위치 오차 RMSE (표준 ATE).
"""
import argparse
import json
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "../ros2_ws/src/seungho/seungho"))
from eval_node import rigid_align  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("bag")
p.add_argument("--out", default=None)
p.add_argument("--lidar", type=float, nargs=3, default=[0.20, 0.0, 0.12], help="base 기준 LiDAR 위치")
args = p.parse_args()

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
want = ["/points", "/Odometry", "/gt/odom"]
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in want}
reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
clouds, fl, gt = [], [], []
while reader.has_next():
    topic, data, _ = reader.read_next()
    m = deserialize_message(data, types[topic])
    if topic == "/points":
        raw = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)
        clouds.append((st(m.header), raw[:, :12].copy().view(np.float32).reshape(-1, 3).astype(np.float64)))
    elif topic == "/Odometry":
        q = m.pose.pose.position
        fl.append((st(m.header), q.x, q.y, q.z))
    else:
        q = m.pose.pose.position
        gt.append((st(m.header), q.x, q.y, q.z))
fl, gt = np.array(fl), np.array(gt)
print(f"스캔 {len(clouds)}장, FAST-LIO 자세 {len(fl)}개, 정답 {len(gt)}개")

# ---- KISS-ICP: LiDAR 스캔만으로 위치 추정 (IMU 안 씀) ----
from kiss_icp.config import KISSConfig  # noqa: E402
from kiss_icp.kiss_icp import KissICP  # noqa: E402

cfg = KISSConfig()
cfg.data.max_range, cfg.data.min_range, cfg.data.deskew = 30.0, 0.5, False  # 시뮬 스캔은 순간 촬영: 왜곡 보정 불필요
cfg.mapping.voxel_size = 0.3
odom = KissICP(cfg)
ki = []
for t, pts in clouds:
    odom.register_frame(pts, np.zeros(len(pts)))
    T = odom.last_pose
    ki.append((t, *(T[:3, :3] @ -np.array(args.lidar) + T[:3, 3])))  # LiDAR 자세 -> base 위치
ki = np.array(ki)


def gt_at(t):
    return np.stack([np.interp(t, gt[:, 0], gt[:, i]) for i in (1, 2, 3)], axis=1)


def zone(x, y, z):  # world 좌표 -> 구간
    if x < -0.3:
        return "maze"
    if z > 1.2 or (1.2 < x < 5.4 and y < -7.3):
        return "stairs_and_upper"
    return "curb_rubble_hall"


res = {}
for name, traj in (("FAST-LIO2 (LiDAR + IMU)", fl), ("KISS-ICP (LiDAR only)", ki)):
    g = gt_at(traj[:, 0])
    R, t = rigid_align(traj[:, 1:], g)
    err = np.linalg.norm(traj[:, 1:] @ R.T + t - g, axis=1)
    zones = np.array([zone(*q) for q in g])
    path = float(np.sum(np.linalg.norm(np.diff(g, axis=0), axis=1)))
    row = {"ate_rmse_m": round(float(np.sqrt(np.mean(err ** 2))), 3), "max_m": round(float(err.max()), 3),
           "path_m": round(path, 1), "poses": len(traj)}
    for z in ("maze", "curb_rubble_hall", "stairs_and_upper"):
        if (zones == z).any():
            row[f"rmse_{z}_m"] = round(float(np.sqrt(np.mean(err[zones == z] ** 2))), 3)
    res[name] = row
    print(name, row)
if args.out:
    with open(os.path.join(HERE, "..", args.out), "w") as f:
        json.dump({"bag": args.bag, "results": res}, f, indent=2)
