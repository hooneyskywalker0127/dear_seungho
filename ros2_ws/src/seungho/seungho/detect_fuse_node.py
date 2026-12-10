"""카메라 검출 + LiDAR 거리 = 물체의 3D 위치 (라이다-카메라 센서퓨전).

  1. 카메라 영상에서 오픈 어휘 검출기(YOLO-World)로 물체 상자를 찾는다. 찾을 물체는 문장으로 준다("red bag").
  2. LiDAR 점들을 카메라 영상 위로 투영해, 상자 안에 떨어지는 점만 고른다.
  3. 그중 가장 앞쪽 덩어리(물체 표면)의 평균이 물체의 3D 위치다. 지도 좌표로 바꾼다.
  4. 같은 자리에서 여러 번 보이면 하나의 물체로 묶고, 충분히 쌓이면 확정한다.
  5. 색은 상자 안 픽셀로 따로 확인한다. "빨간 가방"이면 종류=가방 그리고 색=빨강 둘 다 맞아야 목표다.
     빨갛지만 가방이 아닌 것, 가방이지만 빨갛지 않은 것은 이유와 함께 기각한다.

검출기는 torch 가 필요하므로 별도 파이썬 환경에서 실행한다 (launch 파일 참고).
자가 점검(검출기 없이 투영·군집·색 판정만):  python3 detect_fuse_node.py
"""

import numpy as np

# 색 이름 -> HSV 색상 범위 (OpenCV 기준 H: 0~179). 빨강은 양 끝에 걸친다.
COLOR_HUE = {"red": [(0, 10), (170, 180)], "orange": [(8, 22)], "yellow": [(22, 35)], "green": [(35, 85)],
             "blue": [(95, 130)]}
# 목표 외에 같이 물어볼 종류. 경쟁 후보가 있어야 오픈 어휘 검출기가 덜 헷갈린다.
OTHER_CLASSES = ["fire extinguisher", "traffic cone", "briefcase", "cardboard box", "barrel", "pallet"]


def parse_target(text):
    """'red bag' -> ('red', 'bag').  색 단어가 없으면 (None, 전체 문구)."""
    words = text.lower().split()
    color = next((w for w in words if w in COLOR_HUE), None)
    return color, " ".join(w for w in words if w != color)


def color_fraction(hsv_patch, color):
    """HSV 조각에서 해당 색(충분히 진하고 밝은 픽셀)의 비율."""
    h, s, v = hsv_patch[..., 0], hsv_patch[..., 1], hsv_patch[..., 2]
    hue = np.zeros(h.shape, bool)
    for lo, hi in COLOR_HUE[color]:
        hue |= (h >= lo) & (h < hi)
    return float(np.mean(hue & (s > 90) & (v > 50)))


def project(pts_cam, K):
    """카메라 좌표 점 (N,3) -> 픽셀 (N,2), 앞쪽 여부 (N,)."""
    z = pts_cam[:, 2]
    front = z > 0.2
    zz = np.where(front, z, 1.0)
    uv = np.stack([K[0, 0] * pts_cam[:, 0] / zz + K[0, 2], K[1, 1] * pts_cam[:, 1] / zz + K[1, 2]], axis=1)
    return uv, front


def box_to_point(pts_cam, uv, front, box, shrink=0.1, min_points=4, depth_band=0.4, n_center=5):
    """상자 안 LiDAR 점들 중 물체 표면에 해당하는 덩어리의 평균 (카메라 좌표). 못 정하면 None.

    검출 상자의 한가운데에는 물체가 있다. 그래서 상자 중심에 가장 가까이 투영된 점 몇 개의 거리를
    물체까지의 거리로 보고, 그 거리에서 depth_band 이내인 점들만 평균한다.
    (가장 가까운 점을 믿으면 상자 가장자리에 걸친 앞쪽 벽 모서리에 끌려가고, 가장 많은 점을 믿으면
     낮은 물체를 내려다볼 때 뒤 배경에 끌려간다. 둘 다 실제로 겪었다.)
    """
    x0, y0, x1, y1 = box
    dx, dy = (x1 - x0) * shrink, (y1 - y0) * shrink
    inside = front & (uv[:, 0] > x0 + dx) & (uv[:, 0] < x1 - dx) & (uv[:, 1] > y0 + dy) & (uv[:, 1] < y1 - dy)
    p, q = pts_cam[inside], uv[inside]
    if len(p) < min_points:
        return None
    r = np.linalg.norm(p, axis=1)
    off = np.hypot((q[:, 0] - (x0 + x1) / 2) / (x1 - x0), (q[:, 1] - (y0 + y1) / 2) / (y1 - y0))  # 상자 크기로 정규화
    depth = np.median(r[np.argsort(off)[:n_center]])
    near = np.abs(r - depth) < depth_band
    return p[near].mean(axis=0) if near.sum() >= min_points else None


class Tracks:
    """지도 좌표에서 가까운 관측끼리 하나의 물체로 묶는다."""

    def __init__(self, radius=0.7, confirm=5):
        self.radius, self.confirm, self.items = radius, confirm, []

    def add(self, pos, label, conf, color_ok):
        for t in self.items:
            if np.linalg.norm(t["pos"] - pos) < self.radius:
                t["n"] += 1
                t["pos"] += (pos - t["pos"]) / t["n"]  # 누적 평균
                t["labels"][label] = t["labels"].get(label, 0.0) + conf
                t["color_n"] += int(color_ok)
                return t
        t = {"pos": np.array(pos, float), "n": 1, "labels": {label: conf}, "color_n": int(color_ok)}
        self.items.append(t)
        return t

    @staticmethod
    def label(t):
        return max(t["labels"], key=t["labels"].get)

    def verdict(self, t, noun, color):
        """('target' | 'rejected' | 'pending', 이유)."""
        if t["n"] < self.confirm:
            return "pending", f"seen {t['n']}/{self.confirm}"
        is_noun = self.label(t) == noun
        is_color = color is None or t["color_n"] > 0.5 * t["n"]
        if is_noun and is_color:
            return "target", "class and color match"
        if is_noun:
            return "rejected", f"a {noun}, but not {color}"
        if color and is_color:
            return "rejected", f"{color}, but it is a {self.label(t)}"
        return "rejected", f"it is a {self.label(t)}"


def main():
    import os
    from collections import deque

    import cv2
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener
    from ultralytics import YOLOWorld
    from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
    from visualization_msgs.msg import Marker, MarkerArray

    def tf_matrix(tf):
        q, t = tf.transform.rotation, tf.transform.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        return R, np.array([t.x, t.y, t.z])

    class DetectFuse(Node):
        def __init__(self):
            super().__init__("detect_fuse")
            self.target_text = self.declare_parameter("target", "red bag").value
            self.color, self.noun = parse_target(self.target_text)
            self.conf = self.declare_parameter("conf", 0.15).value
            self.max_dist = self.declare_parameter("max_dist", 6.0).value
            self.min_box = self.declare_parameter("min_box_px", 16).value
            weights = self.declare_parameter("weights", "yolov8s-worldv2.pt").value
            wdir = self.declare_parameter("weights_dir", os.path.join(os.environ.get("DS_DATA", os.path.join(os.path.dirname(os.path.realpath(__file__)), "../../../../data")), "weights")).value
            os.makedirs(wdir, exist_ok=True)
            os.chdir(wdir)  # 가중치는 여기로 내려받는다
            self.classes = [self.noun] + [c for c in OTHER_CLASSES if c != self.noun]
            self.model = YOLOWorld(weights)
            self.model.set_classes(self.classes)
            self.get_logger().info(f"목표 '{self.target_text}' -> 종류 '{self.noun}', 색 '{self.color}'. 후보 종류: {self.classes}")

            self.tracks = Tracks(confirm=self.declare_parameter("confirm", 5).value)
            self.K, self.clouds, self.reported = None, {}, False
            self.tf_buf = Buffer()
            TransformListener(self.tf_buf, self, spin_thread=True)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.pub_det = self.create_publisher(Detection3DArray, "/detections", 5)
            self.pub_target = self.create_publisher(PoseStamped, "/target/pose", latched)
            self.pub_marker = self.create_publisher(MarkerArray, "/detections/markers", 5)
            self.pub_image = self.create_publisher(Image, "/detections/image", 2)
            self.pub_log = self.create_publisher(String, "/detections/log", 10)
            self.create_subscription(CameraInfo, "/camera_info", self.on_info, 2)
            self.create_subscription(PointCloud2, "/points", self.on_cloud, 5)
            # 영상은 잠깐 쌓아 두고, 그 시각의 위치(TF)가 도착하면 처리한다. SLAM 위치는 영상보다 늦게 나온다.
            self.pending = deque(maxlen=4)
            self.create_subscription(Image, "/image_raw", lambda m: self.pending.append(m), 2)
            self.create_timer(0.03, self.process)

        def on_info(self, msg):
            self.K = np.array(msg.k).reshape(3, 3)

        def on_cloud(self, msg):
            raw = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)
            key = Time.from_msg(msg.header.stamp).nanoseconds
            self.clouds[key] = (msg.header.frame_id, raw[:, :12].copy().view(np.float32).reshape(-1, 3))
            for k in sorted(self.clouds)[:-10]:
                del self.clouds[k]

        def process(self):
            if self.K is None or not self.clouds or not self.pending:
                return
            msg = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            if not self.tf_buf.can_transform("map", msg.header.frame_id, stamp):
                if len(self.pending) == self.pending.maxlen:
                    self.pending.popleft()  # 너무 오래 기다렸다: 버림
                return
            self.pending.popleft()
            key = min(self.clouds, key=lambda k: abs(k - stamp.nanoseconds))
            if abs(key - stamp.nanoseconds) > 0.15e9:
                return  # 같은 순간의 LiDAR 스캔이 없다
            frame, pts = self.clouds[key]
            try:
                R_cl, t_cl = tf_matrix(self.tf_buf.lookup_transform(msg.header.frame_id, frame, Time()))
                R_mc, t_mc = tf_matrix(self.tf_buf.lookup_transform("map", msg.header.frame_id, stamp))
            except TransformException as e:
                self.get_logger().warn(f"TF 없음: {e}", throttle_duration_sec=5.0)
                return
            rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
            pts_cam = pts @ R_cl.T + t_cl
            uv, front = project(pts_cam, self.K)
            hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
            vis = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

            res = self.model.predict(rgb[..., ::-1], conf=self.conf, verbose=False)[0]
            for box, cls, conf in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.cls.cpu().numpy(), res.boxes.conf.cpu().numpy()):
                label = self.classes[int(cls)]
                x0, y0, x1, y1 = box.astype(int)
                big = min(x1 - x0, y1 - y0) >= self.min_box  # 너무 작은(먼) 상자는 LiDAR 점이 몇 개 안 걸려 믿을 수 없다
                p_cam = box_to_point(pts_cam, uv, front, box) if big else None
                color_ok = bool(self.color) and color_fraction(
                    hsv[y0 + (y1 - y0) // 4:y1 - (y1 - y0) // 4, x0 + (x1 - x0) // 4:x1 - (x1 - x0) // 4], self.color) > 0.25
                text = f"{label} {conf:.2f}"
                if p_cam is not None:
                    # LiDAR가 준 것은 보이는 쪽 표면이다. 상자의 짧은 변만큼의 두께를 가정해 시선 방향으로 반만 밀어 중심을 추정한다.
                    r = np.linalg.norm(p_cam)
                    half = 0.5 * min(x1 - x0, y1 - y0) / self.K[0, 0] * r
                    p_cam = p_cam * (1.0 + min(half, 0.4) / r)
                if p_cam is not None and np.linalg.norm(p_cam) < self.max_dist:
                    track = self.tracks.add(R_mc @ p_cam + t_mc, label, float(conf), color_ok)
                    text += f" {np.linalg.norm(p_cam):.1f}m"
                    state = self.tracks.verdict(track, self.noun, self.color)[0]
                else:
                    state = "no-depth"
                col = {"target": (0, 255, 0), "rejected": (0, 0, 255)}.get(state, (0, 255, 255))
                cv2.rectangle(vis, (x0, y0), (x1, y1), col, 2)
                cv2.putText(vis, text, (x0, max(12, y0 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
            inb = front & (uv[:, 0] >= 0) & (uv[:, 0] < msg.width) & (uv[:, 1] >= 0) & (uv[:, 1] < msg.height)
            for (u, v) in uv[inb][::4].astype(int):  # 투영된 LiDAR 점 (퓨전 정합 확인용)
                vis[v, u] = (255, 200, 0)
            out = Image()
            out.header, out.height, out.width, out.encoding, out.step = msg.header, msg.height, msg.width, "bgr8", 3 * msg.width
            out.data = vis.tobytes()
            self.pub_image.publish(out)
            self.publish_tracks(msg.header.stamp)

        def publish_tracks(self, stamp):
            arr, markers = Detection3DArray(), MarkerArray()
            arr.header.stamp, arr.header.frame_id = stamp, "map"
            for i, t in enumerate(self.tracks.items):
                state, why = self.tracks.verdict(t, self.noun, self.color)
                det = Detection3D()
                det.header, det.id = arr.header, f"{state}:{why}"
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id, hyp.hypothesis.score = Tracks.label(t), float(t["n"])
                hyp.pose.pose.position.x, hyp.pose.pose.position.y, hyp.pose.pose.position.z = map(float, t["pos"])
                det.results.append(hyp)
                det.bbox.center.position = hyp.pose.pose.position
                arr.detections.append(det)
                m = Marker()
                m.header, m.ns, m.id, m.type = arr.header, "objects", i, Marker.SPHERE
                m.pose.position, m.pose.orientation.w = hyp.pose.pose.position, 1.0
                m.scale.x = m.scale.y = m.scale.z = 0.3
                m.color.a = 0.9
                m.color.r, m.color.g = (0.0, 1.0) if state == "target" else (1.0, 0.0) if state == "rejected" else (1.0, 1.0)
                markers.markers.append(m)
                if state != "pending" and not t.get("logged"):
                    t["logged"] = True
                    line = f"{state.upper()} {Tracks.label(t)} at ({t['pos'][0]:.2f}, {t['pos'][1]:.2f}, {t['pos'][2]:.2f}): {why}"
                    self.get_logger().info(line)
                    self.pub_log.publish(String(data=line))
                if state == "target":
                    ps = PoseStamped()
                    ps.header, ps.pose.position, ps.pose.orientation.w = arr.header, hyp.pose.pose.position, 1.0
                    self.pub_target.publish(ps)  # 관측이 쌓일수록 위치가 정밀해지므로 계속 갱신
            self.pub_det.publish(arr)
            self.pub_marker.publish(markers)

    rclpy.init()
    rclpy.spin(DetectFuse())


if __name__ == "__main__":
    assert parse_target("red bag") == ("red", "bag") and parse_target("Fire Extinguisher") == (None, "fire extinguisher")
    K = np.array([[366.0, 0, 320], [0, 366.0, 240], [0, 0, 1]])
    # 2 m 앞의 0.4 m 물체 + 5 m 뒤의 벽 (물체에 가려진 벽 부분은 LiDAR에 안 보인다).
    g = np.stack(np.meshgrid(np.arange(-1, 1, 0.05), np.arange(-0.5, 0.5, 0.05)), -1).reshape(-1, 2)
    wall = np.c_[g, np.full(len(g), 5.0)]
    wall = wall[~(np.abs(wall[:, :2] / 5.0) < 0.2 / 2.0).all(axis=1)]
    og = g[(np.abs(g) < 0.2).all(axis=1)]
    obj = np.c_[og, np.full(len(og), 2.0)]
    box = (320 - 45, 240 - 45, 320 + 45, 240 + 45)
    pts = np.vstack([wall, obj])
    uv, front = project(pts, K)
    p = box_to_point(pts, uv, front, box)
    assert abs(p[2] - 2.0) < 0.05 and np.abs(p[:2]).max() < 0.05, p
    # 상자가 물체보다 넉넉하고 LiDAR 점이 물체에는 드문드문, 배경에는 촘촘히 맞는 경우 (배경 점이 훨씬 많다).
    # 그래도 상자 한가운데의 물체를 골라야 한다.
    few = np.vstack([wall, obj[::4]])
    uvf, frf = project(few, K)
    big_box = (320 - 110, 240 - 80, 320 + 110, 240 + 80)
    n_in = lambda pts_: int(((np.abs(project(pts_, K)[0] - [320, 240]) < [110 * 0.8, 80 * 0.8]).all(axis=1)).sum())
    assert n_in(wall) > 3 * n_in(obj[::4]), "이 점검은 배경 점이 더 많아야 의미가 있다"
    pf = box_to_point(few, uvf, frf, big_box)
    assert abs(pf[2] - 2.0) < 0.05, pf
    # 상자 한쪽에 1 m 앞의 벽 모서리가 살짝 걸쳐도(점 몇 개) 물체 위치는 그대로여야 한다
    edge = np.c_[np.full(3, 0.05), np.array([-0.02, 0.0, 0.02]), np.full(3, 1.0)]
    pts2 = np.vstack([pts, edge])
    uv2, front2 = project(pts2, K)
    p2 = box_to_point(pts2, uv2, front2, box)
    assert abs(p2[2] - 2.0) < 0.05, p2
    assert box_to_point(pts, uv, front, (0, 0, 10, 10)) is None, "점이 없는 상자"
    hsv = np.zeros((10, 10, 3), np.uint8)
    hsv[..., 0], hsv[..., 1], hsv[..., 2] = 175, 200, 200
    assert color_fraction(hsv, "red") == 1.0 and color_fraction(hsv, "blue") == 0.0
    tr = Tracks(confirm=3)
    for _ in range(3):
        a = tr.add(np.array([1.0, 1, 0]), "bag", 0.5, True)             # 빨간 가방
        b = tr.add(np.array([5.0, 1, 0]), "fire extinguisher", 0.5, True)  # 빨갛지만 가방 아님
        c = tr.add(np.array([9.0, 1, 0]), "bag", 0.5, False)            # 가방이지만 빨갛지 않음
    assert len(tr.items) == 3
    assert tr.verdict(a, "bag", "red")[0] == "target"
    assert tr.verdict(b, "bag", "red") == ("rejected", "red, but it is a fire extinguisher")
    assert tr.verdict(c, "bag", "red") == ("rejected", "a bag, but not red")
    print("OK")
