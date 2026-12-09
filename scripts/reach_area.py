#!/usr/bin/env python3
"""주행 가능 지도에서 "출발지에서 실제로 걸어서 닿을 수 있는 면적"을 구하고 그림으로 저장한다.

    scripts/reach_area.py <출력.png> [지도 토픽=/map] [--target x,y]   (지도 좌표)
초록 = 출발지에서 도달 가능, 흰색 = 통과 가능하지만 길이 끊겨 못 감, 검정 = 통과 불가, 회색 = 미지.
--target 을 주면 그 지점(반경 1 m 안)에 닿을 수 있는지도 알려 준다.
4족(max_step 0.20)과 바퀴(max_step 0.03) 지도를 각각 넣어 비교하는 데 쓴다.
"""
import os
import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from PIL import Image
from rclpy.qos import DurabilityPolicy, QoSProfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../ros2_ws/src/seungho/seungho"))
from explore_node import reach_distance  # noqa: E402

out = sys.argv[1]
topic = sys.argv[2] if len(sys.argv) > 2 and not sys.argv[2].startswith("--") else "/map"
target = [float(v) for v in sys.argv[sys.argv.index("--target") + 1].split(",")] if "--target" in sys.argv else None

rclpy.init()
node = rclpy.create_node("reach_area")
got = []
node.create_subscription(OccupancyGrid, topic, got.append, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
while not got:
    rclpy.spin_once(node, timeout_sec=1.0)
m = got[0]
res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
occ = np.array(m.data, np.int8).reshape(m.info.height, m.info.width).T  # [x칸, y칸]
cell = lambda x, y: (int((x - ox) / res), int((y - oy) / res))
dist = reach_distance(occ, cell(0.0, 0.0), clearance=2)
reach = dist >= 0
img = np.full(occ.shape + (3,), 110, np.uint8)
img[occ == 0] = 255
img[occ == 100] = 0
img[reach] = (90, 200, 110)
xs, ys = np.nonzero(occ != -1)
crop = img[xs.min():xs.max() + 1, ys.min():ys.max() + 1].transpose(1, 0, 2)[::-1]  # 북쪽(+y)이 위
Image.fromarray(crop).resize((crop.shape[1] * 4, crop.shape[0] * 4), Image.NEAREST).save(out)
line = f"{topic}: 도달 가능 {reach.sum() * res * res:.1f} m2, 통과 가능 전체 {np.sum(occ == 0) * res * res:.1f} m2"
if target:
    ci, cj = cell(*target)
    r = int(1.0 / res)
    line += f", 목표 도달 {'가능' if reach[max(ci - r, 0):ci + r + 1, max(cj - r, 0):cj + r + 1].any() else '불가'}"
print(line)
