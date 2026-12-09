#!/usr/bin/env python3
"""rosbag에서 속도 명령(/cmd_vel)과 실제 움직임(/odom)을 나란히 출력. 사용: scripts/cmd_vs_motion.py <bag 폴더>"""
import sys

import numpy as np
import rosbag2_py
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
cmd, od, clk, simt = [], [], [], 0.0
while r.has_next():
    topic, data, t = r.read_next()
    if topic == "/clock":
        c = deserialize_message(data, Clock).clock
        simt = c.sec + c.nanosec * 1e-9
        clk.append((t * 1e-9, simt))
    elif topic == "/cmd_vel":
        m = deserialize_message(data, Twist)
        cmd.append((simt, m.linear.x, m.angular.z))
    elif topic == "/odom":
        m = deserialize_message(data, Odometry)
        od.append((simt, m.twist.twist.linear.x, m.pose.pose.position.x, m.pose.pose.position.y))
cmd, od, clk = map(np.array, (cmd, od, clk))
wall, sim = clk[-1, 0] - clk[0, 0], clk[-1, 1] - clk[0, 1]
print(f"시계: 실제 {wall:.0f}s, 시뮬 {sim:.0f}s, 실시간 대비 {sim / wall:.2f}배")
print(f"cmd {len(cmd)}개, odom {len(od)}개")
if len(cmd):
    print(f"cmd 주기: 시뮬 1초당 {len(cmd) / (cmd[-1, 0] - cmd[0, 0] + 1e-9):.1f}개")
    for a in range(0, len(cmd), max(1, len(cmd) // 16)):
        k = np.argmin(abs(od[:, 0] - cmd[a, 0]))
        print(f"t={cmd[a, 0]:6.1f} 명령 vx={cmd[a, 1]:5.2f} wz={cmd[a, 2]:5.2f} | 실제 vx={od[k, 1]:5.2f} 위치=({od[k, 2]:.2f}, {od[k, 3]:.2f})")
