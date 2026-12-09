"""Isaac 프로세스 안에서 도는 ROS2 발행기 (Isaac Sim 내장 Jazzy rclpy, Python 3.11).

발행: /clock /points /image_raw /camera_info /imu /joint_states /foot_forces /tf_static /gt/odom /gt/info /gt/event /chase/image_raw
구독: /cmd_vel
/gt/* 는 평가 전용 정답이다. 자율주행 노드는 구독하면 안 된다.
"""

import json

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2, PointField
from std_msgs.msg import Float32MultiArray, String
from tf2_msgs.msg import TFMessage

# Velodyne 형식 (FAST-LIO 등이 기대하는 필드). 시뮬 스캔은 순간 촬영이라 time=0.
POINT_DTYPE = np.dtype(
    {"names": ["x", "y", "z", "intensity", "ring", "time"],
     "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"], "offsets": [0, 4, 8, 12, 16, 18], "itemsize": 22}
)
POINT_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    PointField(name="ring", offset=16, datatype=PointField.UINT16, count=1),
    PointField(name="time", offset=18, datatype=PointField.FLOAT32, count=1),
]


IMU_GYRO_NOISE = 0.003  # [rad/s] 표준편차
IMU_ACC_NOISE = 0.03    # [m/s^2] 표준편차


def _stamp(t):
    return Time(sec=int(t), nanosec=int((t - int(t)) * 1e9))


def _static_tf(parent, child, pos, quat_xyzw):
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = parent, child
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, pos)
    q = tf.transform.rotation
    q.x, q.y, q.z, q.w = map(float, quat_xyzw)
    return tf


class RosBridge:
    def __init__(self, lidar_pos, cam_pos, cam_quat_xyzw, lidar_vfov, lidar_channels, ns=""):
        """ns: 두 번째 로봇이면 "b" 처럼 준다. 토픽은 /b/..., 좌표계는 b/base_link 식으로 앞에 붙는다."""
        if not rclpy.ok():
            rclpy.init()
        self.ns = ns
        self.rng = np.random.default_rng()
        self.prefix = f"{ns}/" if ns else ""          # 좌표계 이름 앞에 붙는 것
        T = (lambda name: f"/{ns}{name}") if ns else (lambda name: name)
        self.node = rclpy.create_node("isaac_sim" + (f"_{ns}" if ns else ""))
        n = self.node
        self.pub_clock = n.create_publisher(Clock, "/clock", 10)
        self.pub_points = n.create_publisher(PointCloud2, T("/points"), 5)
        self.pub_image = n.create_publisher(Image, T("/image_raw"), 5)
        self.pub_info = n.create_publisher(CameraInfo, T("/camera_info"), 5)
        self.pub_imu = n.create_publisher(Imu, T("/imu"), 50)
        self.pub_gt = n.create_publisher(Odometry, T("/gt/odom"), 50)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_tf_static = n.create_publisher(TFMessage, "/tf_static", latched)
        P = self.prefix
        self.pub_tf_static.publish(TFMessage(transforms=[
            _static_tf(P + "base_link", P + "lidar_link", lidar_pos, (0, 0, 0, 1)),
            _static_tf(P + "base_link", P + "camera_optical", cam_pos, cam_quat_xyzw),
        ]))
        self.pub_chase = n.create_publisher(Image, T("/chase/image_raw"), 5)   # 촬영용 (영상 제작)
        self.pub_info_gt = n.create_publisher(String, T("/gt/info"), latched)   # 평가용 정답 (물체 위치 등)
        self.pub_joints = n.create_publisher(JointState, T("/joint_states"), 50)
        self.pub_feet = n.create_publisher(Float32MultiArray, T("/foot_forces"), 50)   # FL, FR, RL, RR 접촉력 크기 [N]
        self.pub_event = n.create_publisher(String, "/gt/event", 10)                    # 시뮬이 일으킨 돌발 상황 (평가·영상용)
        n.create_subscription(Twist, T("/cmd_vel"), self._on_cmd, 10)
        self.cmd = np.zeros(3)      # vx, vy, wz
        self.cmd_time = -1e9        # 마지막 수신 시각 (시뮬 시간)
        self.now = 0.0
        self.vfov, self.channels = lidar_vfov, lidar_channels

    def _on_cmd(self, msg):
        self.cmd[:] = msg.linear.x, msg.linear.y, msg.angular.z
        self.cmd_time = self.now

    def spin(self, t):
        """수신 처리 + /clock. 반환: 현재 유효한 속도 명령 (0.5초 넘게 안 오면 정지)."""
        self.now = t
        rclpy.spin_once(self.node, timeout_sec=0.0)
        if not self.ns:  # 시계는 첫 로봇 쪽에서만 낸다
            self.pub_clock.publish(Clock(clock=_stamp(t)))
        return self.cmd if t - self.cmd_time < 0.5 else np.zeros(3)

    def publish_state(self, t, pos, quat_wxyz, lin_vel_b, ang_vel_b, imu_ang_vel, imu_lin_acc):
        stamp = _stamp(t)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, self.prefix + "base_link"
        o = imu.orientation
        o.w, o.x, o.y, o.z = map(float, quat_wxyz)
        # 센서 잡음 (보급형 MEMS IMU 수준). 실제 센서는 가만히 있어도 값이 흔들린다. 잡음이 0 이면
        # 로봇이 정지해 있을 때 값이 완전히 같아져 FAST-LIO 의 IMU 초기화(분산 추정)가 발산한다.
        imu_ang_vel = np.asarray(imu_ang_vel) + self.rng.normal(0.0, IMU_GYRO_NOISE, 3)
        imu_lin_acc = np.asarray(imu_lin_acc) + self.rng.normal(0.0, IMU_ACC_NOISE, 3)
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = map(float, imu_ang_vel)
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = map(float, imu_lin_acc)
        self.pub_imu.publish(imu)

        gt = Odometry()
        gt.header.stamp, gt.header.frame_id, gt.child_frame_id = stamp, "world", self.prefix + "base_link"
        p = gt.pose.pose.position
        p.x, p.y, p.z = map(float, pos)
        o = gt.pose.pose.orientation
        o.w, o.x, o.y, o.z = map(float, quat_wxyz)
        gt.twist.twist.linear.x, gt.twist.twist.linear.y, gt.twist.twist.linear.z = map(float, lin_vel_b)
        gt.twist.twist.angular.x, gt.twist.twist.angular.y, gt.twist.twist.angular.z = map(float, ang_vel_b)
        self.pub_gt.publish(gt)

    def publish_legs(self, t, names, q, dq, foot_forces):
        js = JointState()
        js.header.stamp = _stamp(t)
        js.name, js.position, js.velocity = list(names), [float(v) for v in q], [float(v) for v in dq]
        self.pub_joints.publish(js)
        self.pub_feet.publish(Float32MultiArray(data=[float(v) for v in foot_forces]))

    def publish_event(self, text):
        self.pub_event.publish(String(data=text))

    def publish_points(self, t, pts):
        """pts: (N, 3) LiDAR 좌표계의 유효 점."""
        cloud = np.zeros(len(pts), dtype=POINT_DTYPE)
        cloud["x"], cloud["y"], cloud["z"] = pts[:, 0], pts[:, 1], pts[:, 2]
        elev = np.degrees(np.arctan2(pts[:, 2], np.hypot(pts[:, 0], pts[:, 1])))
        ring = (elev - self.vfov[0]) / (self.vfov[1] - self.vfov[0]) * (self.channels - 1)
        cloud["ring"] = np.clip(np.rint(ring), 0, self.channels - 1)
        msg = PointCloud2()
        msg.header.stamp, msg.header.frame_id = _stamp(t), self.prefix + "lidar_link"
        msg.height, msg.width = 1, len(pts)
        msg.fields, msg.is_bigendian, msg.is_dense = POINT_FIELDS, False, True
        msg.point_step, msg.row_step = POINT_DTYPE.itemsize, POINT_DTYPE.itemsize * len(pts)
        msg.data = cloud.tobytes()
        self.pub_points.publish(msg)

    def publish_image(self, t, rgb, K):
        """rgb: (H, W, 3) uint8, K: (3, 3) 내부 파라미터."""
        h, w = rgb.shape[:2]
        img = Image()
        img.header.stamp, img.header.frame_id = _stamp(t), self.prefix + "camera_optical"
        img.height, img.width, img.encoding, img.step = h, w, "rgb8", 3 * w
        img.data = rgb.tobytes()
        self.pub_image.publish(img)
        info = CameraInfo()
        info.header = img.header
        info.height, info.width, info.distortion_model = h, w, "plumb_bob"
        info.d = [0.0] * 5
        info.k = [float(v) for v in K.ravel()]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [float(v) for v in np.hstack([K, np.zeros((3, 1))]).ravel()]
        self.pub_info.publish(info)

    def publish_chase(self, t, rgb):
        h, w = rgb.shape[:2]
        img = Image()
        img.header.stamp, img.header.frame_id = _stamp(t), "chase_cam"
        img.height, img.width, img.encoding, img.step = h, w, "rgb8", 3 * w
        img.data = rgb.tobytes()
        self.pub_chase.publish(img)

    def publish_gt_info(self, info):
        self.pub_info_gt.publish(String(data=json.dumps(info)))

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()
