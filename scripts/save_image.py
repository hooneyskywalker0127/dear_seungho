#!/usr/bin/env python3
"""이미지 토픽에서 N번째 프레임마다 PNG로 저장. 사용: scripts/save_image.py <토픽> <출력 접두어> [간격=20] [장수=6]"""
import sys

import numpy as np
import rclpy
from PIL import Image as PILImage
from sensor_msgs.msg import Image

topic, prefix = sys.argv[1], sys.argv[2]
every, count = int(sys.argv[3]) if len(sys.argv) > 3 else 20, int(sys.argv[4]) if len(sys.argv) > 4 else 6
rclpy.init()
node = rclpy.create_node("save_image")
n = saved = 0


def cb(m):
    global n, saved
    n += 1
    if n % every:
        return
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    PILImage.fromarray(a[..., ::-1] if m.encoding == "bgr8" else a).save(f"{prefix}{saved:02d}.png")
    saved += 1


node.create_subscription(Image, topic, cb, 5)
while saved < count:
    rclpy.spin_once(node, timeout_sec=1.0)
