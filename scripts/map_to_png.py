#!/usr/bin/env python3
"""/map (OccupancyGrid) 한 장을 PNG로 저장. 사용: scripts/map_to_png.py <출력.png> [토픽]
회색=미지, 흰색=통과 가능, 검정=통과 불가. 관측된 영역만 잘라서 저장한다."""
import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from PIL import Image
from rclpy.qos import DurabilityPolicy, QoSProfile

rclpy.init()
node = rclpy.create_node("map_to_png")
got = []
node.create_subscription(OccupancyGrid, sys.argv[2] if len(sys.argv) > 2 else "/map", got.append,
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
while not got:
    rclpy.spin_once(node, timeout_sec=1.0)
m = got[0]
occ = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
img = np.full(occ.shape, 128, np.uint8)
img[occ == 0], img[occ == 100] = 255, 0
ys, xs = np.nonzero(occ != -1)
img = img[ys.min():ys.max() + 1, xs.min():xs.max() + 1][::-1]  # 북쪽(+y)이 위
Image.fromarray(img).resize((img.shape[1] * 4, img.shape[0] * 4), Image.NEAREST).save(sys.argv[1])
print(f"saved {sys.argv[1]}  free={np.sum(occ == 0) * m.info.resolution ** 2:.1f} m2  "
      f"blocked={np.sum(occ == 100) * m.info.resolution ** 2:.1f} m2")
