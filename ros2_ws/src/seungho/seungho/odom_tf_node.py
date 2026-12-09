"""Odometry 토픽 -> TF(map->odom->base_link) + /odom.

SLAM(FAST-LIO2)이 내는 /Odometry 를 Nav2가 쓰는 TF로 바꾼다.
첫 메시지의 자세를 원점으로 삼으므로 map 원점 = 로봇 출발 자세.

source 파라미터:
  slam (기본): SLAM 출력 사용. 실제 동작 모드.
  gt         : 시뮬 정답(/gt/odom) 사용. SLAM 없이 뒤쪽 노드를 개발·디버그할 때만. 결과 보고에 쓰면 안 된다.
"""

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def quat_mul(a, b):  # x, y, z, w
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz])


def quat_rot(q, v):
    return quat_mul(quat_mul(q, np.append(v, 0.0)), q * [-1, -1, -1, 1])[:3]


class OdomTf(Node):
    def __init__(self):
        super().__init__("odom_tf")
        source = self.declare_parameter("source", "slam").value
        topic = self.declare_parameter("odom_topic", "/gt/odom" if source == "gt" else "/Odometry").value
        if source == "gt":
            self.get_logger().warn("정답 위치(/gt/odom)를 쓰는 디버그 모드. 성능 보고에 쓰지 말 것.")
        # 여러 대일 때: 좌표계 이름 앞에 prefix 를 붙이고(b/odom, b/base_link), 이 로봇의 출발 자세를
        # 공용 map 좌표로 준다 (배치할 때 아는 값). map 원점은 첫 로봇의 출발 자세다.
        prefix = self.declare_parameter("prefix", "").value
        sx, sy, syaw = self.declare_parameter("start_in_map", [0.0, 0.0, 0.0]).value
        self.odom_frame, self.base_frame = prefix + "odom", prefix + "base_link"
        self.origin = None  # 첫 자세 (p, q)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        ident = TransformStamped()
        ident.header.frame_id, ident.child_frame_id = "map", self.odom_frame
        ident.transform.translation.x, ident.transform.translation.y = float(sx), float(sy)
        ident.transform.rotation.z, ident.transform.rotation.w = float(np.sin(syaw / 2)), float(np.cos(syaw / 2))
        self.static_tf.sendTransform(ident)
        self.pub = self.create_publisher(Odometry, "odom", 20)  # 이름공간 안이면 /b/odom
        self.create_subscription(Odometry, topic, self.on_odom, 50)

    def on_odom(self, msg):
        p = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z])
        o = msg.pose.pose.orientation
        q = np.array([o.x, o.y, o.z, o.w])
        if self.origin is None:
            self.origin = (p, q)
        p0, q0 = self.origin
        q0_inv = q0 * [-1, -1, -1, 1]
        p_rel, q_rel = quat_rot(q0_inv, p - p0), quat_mul(q0_inv, q)

        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = msg.header.stamp, self.odom_frame, self.base_frame
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, p_rel)
        r = t.transform.rotation
        r.x, r.y, r.z, r.w = map(float, q_rel)
        self.tf.sendTransform(t)

        out = Odometry()
        out.header.stamp, out.header.frame_id, out.child_frame_id = msg.header.stamp, self.odom_frame, self.base_frame
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = map(float, p_rel)
        out.pose.pose.orientation = r
        out.twist = msg.twist
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(OdomTf())


if __name__ == "__main__":
    q = np.array([0, 0, np.sin(np.pi / 4), np.cos(np.pi / 4)])  # z축 90도
    assert np.allclose(quat_rot(q, np.array([1.0, 0, 0])), [0, 1, 0], atol=1e-9)
    assert np.allclose(quat_mul(q * [-1, -1, -1, 1], q), [0, 0, 0, 1], atol=1e-9)
    print("OK")
