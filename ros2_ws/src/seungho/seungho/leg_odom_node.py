"""다리 오도메트리 + 미끄러짐 감지 (Go2).

땅을 딛고 있는 발은 땅에 대해 움직이지 않는다. 그러면 관절 각도·각속도만으로 몸통 속도가 나온다:
    몸통 속도 = -(발의 몸통 기준 속도 + 각속도 x 발 위치)
딛고 있는 발마다 이 값을 하나씩 얻는다. 발이 미끄러지면 "발이 땅에 고정"이라는 가정이 깨져서
그 발이 말하는 몸통 속도만 다른 발들과 달라진다. 그래서
  - 다른 발들과 많이 다른 발은 미끄러진 것으로 보고 뺀다 (딛는 발이 셋 이상일 때)
  - 딛는 발들끼리 값이 벌어진 만큼 속도의 공분산을 키운다 (누가 미끄러졌는지 모를 때도 통한다)
이렇게 낸 속도(/leg_odom/twist, 공분산 포함)를 robot_localization 의 EKF 가 IMU 와 융합한다.
공분산이 커진 순간에는 EKF 가 다리 속도를 덜 믿고 IMU 예측으로 버틴다.
발을 딛고 떼는 순간에도 판정이 잠깐씩 나오므로(마른 바닥에서 약 10 %), 최근 1초 동안의 판정 비율이
SLIP_RATE 를 넘을 때만 "미끄러운 바닥"으로 보고 /speed_limit 로 Nav2 의 속도 상한을 낮춘다 (대처).

입력: /joint_states (엔코더), /foot_forces (발 접촉력 FL FR RL RR), /imu (각속도)
자가 점검:  python3 leg_odom_node.py
"""

import numpy as np

LEGS = ("FL", "FR", "RL", "RR")
# Go2 치수 [m] (Unitree 공개 URDF): 몸통 중심 -> 엉덩이 관절, 엉덩이 -> 허벅지 관절(옆으로), 허벅지 길이, 종아리 길이
HIP_XY = np.array([[0.1934, 0.0465], [0.1934, -0.0465], [-0.1934, 0.0465], [-0.1934, -0.0465]])
SIDE = np.array([1.0, -1.0, 1.0, -1.0])
L_HIP, L_THIGH, L_CALF = 0.0955, 0.213, 0.213
CONTACT_N = 40.0       # 접촉력이 이보다 크면 딛고 있는 발. 걸을 때 딛는 발 하나에 45~85 N. 20~40 N 은 발을 떼거나 딛는 순간이라 발이 아직 움직인다
SLIP_SPREAD = 0.25     # 딛는 발들이 말하는 몸통 속도가 이만큼[m/s] 벌어지면 미끄러짐
SIGMA0 = 0.05          # 미끄러지지 않을 때 다리 속도의 표준편차 [m/s]
SLIP_RATE = 0.25       # 최근 1초(50개) 판정 중 미끄러짐 비율이 이보다 크면 미끄러운 바닥. 마른 바닥 약 0.10, 마찰 0.25 에서 약 0.20


class SlipMonitor:
    """미끄러짐 판정의 최근 1초 비율로 "지금 미끄러운 바닥 위인가"를 낸다."""

    def __init__(self, window=50):
        self.flags = [False] * window
        self.i = 0

    def __call__(self, slip):
        self.flags[self.i] = slip
        self.i = (self.i + 1) % len(self.flags)
        return sum(self.flags) / len(self.flags) > SLIP_RATE


def foot_positions(q):
    """q: (4, 3) 다리별 (엉덩이, 허벅지, 종아리) 관절 각도 -> (4, 3) 몸통 기준 발 위치."""
    h, t, c = q[:, 0], q[:, 1], q[:, 2]
    x = -L_THIGH * np.sin(t) - L_CALF * np.sin(t + c)      # 다리 평면 안에서 앞뒤
    z = -L_THIGH * np.cos(t) - L_CALF * np.cos(t + c)      # 다리 평면 안에서 아래
    y = SIDE * L_HIP
    return np.stack([HIP_XY[:, 0] + x, HIP_XY[:, 1] + y * np.cos(h) - z * np.sin(h), y * np.sin(h) + z * np.cos(h)], axis=1)


def body_velocity(q, dq, gyro, forces, slip_weighting=True):
    """-> (몸통 속도 (3,), 표준편차, 미끄러짐 여부, 딛는 발 수). 딛는 발이 없으면 속도는 None."""
    eps = 1e-4
    foot = foot_positions(q)
    foot_vel = (foot_positions(q + eps * dq) - foot_positions(q - eps * dq)) / (2 * eps)   # 관절 속도 방향의 미분
    v = -(foot_vel + np.cross(gyro, foot))
    stance = np.asarray(forces) > CONTACT_N
    n = int(stance.sum())
    if n == 0:
        return None, 1e3, False, 0
    vs = v[stance]
    if not slip_weighting:
        return vs.mean(axis=0), SIGMA0, False, n
    dev = np.linalg.norm(vs - np.median(vs, axis=0), axis=1)
    slip = bool(dev.max() > SLIP_SPREAD / 2) if n > 1 else False
    keep = dev <= SLIP_SPREAD / 2 if n >= 3 and (dev <= SLIP_SPREAD / 2).any() else np.ones(n, bool)
    spread = float(np.linalg.norm(vs[keep].max(axis=0) - vs[keep].min(axis=0))) if keep.sum() > 1 else 0.0
    if slip and keep.all():   # 누가 미끄러졌는지 가릴 수 없다 (딛는 발이 둘): 전체를 덜 믿는다
        spread = max(spread, float(2 * dev.max()))
    return vs[keep].mean(axis=0), float(np.hypot(SIGMA0, spread)), slip, n


def main():
    import rclpy
    from geometry_msgs.msg import TwistWithCovarianceStamped
    from nav2_msgs.msg import SpeedLimit
    from rclpy.node import Node
    from sensor_msgs.msg import Imu, JointState
    from std_msgs.msg import Bool, Float32MultiArray

    class LegOdom(Node):
        def __init__(self):
            super().__init__("leg_odom")
            self.slip_weighting = self.declare_parameter("slip_weighting", True).value
            self.gyro, self.forces, self.order = np.zeros(3), np.zeros(4), None
            self.monitor, self.slow_until, self.limited, self.slips = SlipMonitor(), -1.0, False, 0
            self.pub = self.create_publisher(TwistWithCovarianceStamped, "leg_odom/twist", 50)
            self.pub_slip = self.create_publisher(Bool, "leg_odom/slip", 50)
            self.pub_limit = self.create_publisher(SpeedLimit, "speed_limit", 5)
            self.create_subscription(Imu, "imu", self.on_imu, 50)
            self.create_subscription(Float32MultiArray, "foot_forces", lambda m: self.forces.__setitem__(slice(None), m.data), 50)
            self.create_subscription(JointState, "joint_states", self.on_joints, 50)

        def on_imu(self, m):
            self.gyro[:] = m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z

        def on_joints(self, m):
            if self.order is None:  # 이름으로 (다리, 관절) 순서를 맞춘다
                self.order = [m.name.index(f"{leg}_{j}_joint") for leg in LEGS for j in ("hip", "thigh", "calf")]
            q = np.array(m.position)[self.order].reshape(4, 3)
            dq = np.array(m.velocity)[self.order].reshape(4, 3)
            v, sigma, slip, _ = body_velocity(q, dq, self.gyro, self.forces, self.slip_weighting)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if v is not None:
                out = TwistWithCovarianceStamped()
                out.header.stamp, out.header.frame_id = m.header.stamp, "base_link"
                out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = map(float, v)
                cov = np.zeros((6, 6))
                cov[:3, :3] = np.eye(3) * sigma ** 2
                out.twist.covariance = cov.ravel().tolist()
                self.pub.publish(out)
            slippery = self.monitor(slip)
            self.pub_slip.publish(Bool(data=slippery))
            # 대처: 미끄러운 바닥이면 3초 동안 Nav2 속도 상한을 60 %로 (계속 미끄러우면 연장)
            if slippery:
                if t > self.slow_until:
                    self.slips += 1
                    self.get_logger().info(f"미끄러짐 #{self.slips}: 속도 상한을 낮춘다")
                self.slow_until = t + 3.0
            want = t < self.slow_until
            if want != self.limited:
                self.limited = want
                self.pub_limit.publish(SpeedLimit(percentage=True, speed_limit=60.0 if want else 100.0))

    rclpy.init()
    rclpy.spin(LegOdom())


if __name__ == "__main__":
    q0 = np.tile([0.0, 0.8, -1.5], (4, 1))                 # 기본 자세
    p = foot_positions(q0)
    assert np.allclose(p[:, 1], HIP_XY[:, 1] + SIDE * L_HIP) and (p[:, 2] < -0.25).all() and (p[:, 2] > -0.35).all(), p
    # 몸통이 (0.4, 0.1, 0) 으로 움직이고 yaw 0.5 rad/s 로 돈다. 발이 땅에 고정이려면 발의 몸통 기준 속도는 -(v + w x p).
    v_true, w = np.array([0.4, 0.1, 0.0]), np.array([0.0, 0.0, 0.5])
    foot_vel = -(v_true + np.cross(w, p))
    eps = 1e-6
    dq = np.zeros((4, 3))
    for i in range(4):                                      # 다리별 자코비안(수치 미분)으로 관절 속도를 역산
        J = np.stack([(foot_positions(q0 + eps * np.eye(12)[3 * i + k].reshape(4, 3))[i] - p[i]) / eps for k in range(3)], axis=1)
        dq[i] = np.linalg.solve(J, foot_vel[i])
    v, sigma, slip, n = body_velocity(q0, dq, w, [60, 60, 60, 60])
    assert np.allclose(v, v_true, atol=1e-3) and not slip and sigma < 0.06 and n == 4, (v, sigma)
    # 발 하나(FL)가 0.6 m/s 로 뒤로 미끄러진다: 그 발만 빼고 답은 그대로여야 한다
    J = np.stack([(foot_positions(q0 + eps * np.eye(12)[k].reshape(4, 3))[0] - p[0]) / eps for k in range(3)], axis=1)
    dq_slip = dq.copy()
    dq_slip[0] = np.linalg.solve(J, foot_vel[0] + [-0.6, 0, 0])
    v, sigma, slip, _ = body_velocity(q0, dq_slip, w, [60, 60, 60, 60])
    assert slip and np.allclose(v, v_true, atol=1e-3), (v, slip)
    # 딛는 발이 둘(FL, RR)뿐이면 누가 미끄러졌는지 모른다: 공분산이 커져야 한다
    v, sigma, slip, n = body_velocity(q0, dq_slip, w, [60, 0, 0, 60])
    assert slip and n == 2 and sigma > 0.5, sigma
    v_off = body_velocity(q0, dq_slip, w, [60, 60, 60, 60], slip_weighting=False)[0]
    assert abs(v_off[0] - v_true[0]) > 0.1, "미끄러짐 처리를 끄면 답이 틀어져야 한다"
    assert body_velocity(q0, dq, w, [0, 0, 0, 0])[0] is None
    mon = SlipMonitor()
    assert not any(mon(i % 10 == 0) for i in range(200)), "딛는 순간의 짧은 판정(10 %)은 미끄러운 바닥이 아니다"
    assert any(mon(i % 3 == 0) for i in range(60)), "판정이 33 % 면 미끄러운 바닥"
    print("OK")
