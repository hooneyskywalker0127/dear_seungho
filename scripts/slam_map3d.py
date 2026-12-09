#!/usr/bin/env python3
"""FAST-LIO2 가 만든 3D 점 지도를 그림으로 (층이 구분되는지 보여주기).

    source /opt/ros/jazzy/setup.bash
    scripts/slam_map3d.py <bag 폴더> <출력.png>

왼쪽: 비스듬히 본 3D 지도 (색 = 높이) + SLAM 궤적.  오른쪽: 계단을 옆에서 본 단면 (x-z).
좌표는 SLAM 지도 좌표(출발지가 원점)다.
"""

import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag, out = sys.argv[1], sys.argv[2]
VOXEL = 0.08
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in ("/cloud_registered", "/Odometry")}
reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
voxels, traj, n = set(), [], 0
while reader.has_next():
    topic, data, _ = reader.read_next()
    m = deserialize_message(data, types[topic])
    if topic == "/Odometry":
        p = m.pose.pose.position
        traj.append((p.x, p.y, p.z))
        continue
    n += 1
    if n % 5:
        continue
    pts = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)[:, :12].copy().view(np.float32).reshape(-1, 3)
    voxels.update(map(tuple, np.unique(np.round(pts / VOXEL).astype(np.int32), axis=0)))
P = np.array(sorted(voxels), np.float32) * VOXEL
traj = np.array(traj)
P = P[(P[:, 2] < 2.6) & (P[:, 2] > -0.3)]   # 외벽 윗부분은 잘라 안이 보이게, 바닥 아래 잡점 제거
print(f"스캔 {n}장 -> 점 {len(P)}개 ({VOXEL} m 격자), 궤적 {len(traj)}점, 높이 {P[:, 2].min():.2f} ~ {P[:, 2].max():.2f} m")

fig = plt.figure(figsize=(19.2, 8.4), facecolor="black")
ax = fig.add_axes([0.0, 0.0, 0.62, 1.0], projection="3d", facecolor="black")
ax.scatter(P[:, 0], P[:, 1], P[:, 2], c=P[:, 2], cmap="turbo", s=2.5, vmin=-0.4, vmax=2.4, linewidths=0)
ax.plot(traj[:, 0], traj[:, 1], traj[:, 2] + 0.1, color="white", lw=1.2)
ax.set_box_aspect((np.ptp(P[:, 0]), np.ptp(P[:, 1]), np.ptp(P[:, 2]) * 1.6), zoom=1.3)
ax.view_init(elev=40, azim=-62)
ax.set_axis_off()
fig.text(0.02, 0.94, "3D map built by FAST-LIO2 while the Go2 walked the mission (colour = height, white = SLAM trajectory)",
         color="white", fontsize=14)

# 계단 단면: 계단은 월드 y -9.9 ~ -7.5 = 지도 y -1.9 ~ 0.5, 월드 x 1.5 ~ 5.1 = 지도 x 9.5 ~ 13.1
ax2 = fig.add_axes([0.64, 0.12, 0.34, 0.7], facecolor="black")
s = P[(P[:, 1] > -1.7) & (P[:, 1] < 0.2) & (P[:, 0] > 6.5) & (P[:, 0] < 18.2)]
ax2.scatter(s[:, 0], s[:, 2], c=s[:, 2], cmap="turbo", s=1.5, vmin=-0.4, vmax=2.4, linewidths=0)
t = traj[(traj[:, 1] > -1.7) & (traj[:, 1] < 0.2) & (traj[:, 0] > 6.5)]
ax2.scatter(t[:, 0], t[:, 2], color="white", s=1.0)
ax2.set_aspect("equal")
ax2.set_xlabel("map x [m]", color="white")
ax2.set_ylabel("height [m]", color="white")
ax2.tick_params(colors="white")
for sp in ax2.spines.values():
    sp.set_color("#666")
ax2.set_title("Side view of the staircase slice: floor 1, 12 steps, floor 2 (white = body trajectory)", color="white", fontsize=12)
fig.savefig(out, dpi=100, facecolor="black")
print("saved", out)
