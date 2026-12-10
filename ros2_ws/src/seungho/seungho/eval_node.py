"""성능 검증: 추정값을 시뮬 정답과 비교해 기록한다. (정답을 쓰는 유일한 노드)

기록 (out_dir/<실행 시각>/):
  traj.csv     매초 한 줄: 시각, 정답 위치, 추정 위치(SLAM), 미션 상태
  summary.json 끝날 때: 성공 여부, 소요 시간, 이동 거리, 궤적 오차(ATE RMSE), 목표 위치 오차, 넘어진 횟수
               오차는 두 가지로 적는다: 궤적 전체로 정렬한 값(표준 ATE)과 출발 자세만 맞춘 값

좌표계: SLAM 지도(map)의 원점은 로봇의 출발 자세다. 정답은 시뮬 world 좌표이므로,
첫 정답 자세로 world -> map 변환을 만들어 같은 좌표에서 비교한다.

자가 점검:  python3 eval_node.py
"""

import json
import os
import time

import numpy as np


def world_to_map(p_world, origin_xy, origin_yaw, origin_z=0.0):
    """world 좌표 점을, origin 자세를 원점으로 하는 map 좌표로."""
    c, s = np.cos(-origin_yaw), np.sin(-origin_yaw)
    d = np.asarray(p_world, float) - [origin_xy[0], origin_xy[1], origin_z]
    return np.array([c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]])


def ate_rmse(est, gt):
    """같은 좌표계의 두 궤적 (N,3) 사이 위치 오차 RMSE."""
    return float(np.sqrt(np.mean(np.sum((np.asarray(est) - np.asarray(gt)) ** 2, axis=1))))


def rigid_align(est, gt):
    """est 를 gt 에 가장 잘 맞추는 회전 R, 이동 t (스케일 없음, Kabsch/Umeyama). gt ≈ est @ R.T + t.
    SLAM 평가의 표준 절차: SLAM 지도의 원점·기울기는 임의이므로, 궤적 전체로 정렬한 뒤 오차를 잰다."""
    est, gt = np.asarray(est, float), np.asarray(gt, float)
    ce, cg = est.mean(axis=0), gt.mean(axis=0)
    U, _, Vt = np.linalg.svd((gt - cg).T @ (est - ce))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt
    return R, cg - R @ ce


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time
    from std_msgs.msg import Bool, String
    from tf2_ros import Buffer, TransformException, TransformListener

    class Eval(Node):
        def __init__(self):
            super().__init__("eval")
            root = self.declare_parameter("out_dir", os.path.join(os.environ.get("DS_DATA", os.path.join(os.path.dirname(os.path.realpath(__file__)), "../../../../data")), "runs")).value
            self.dir = os.path.join(root, time.strftime("%Y%m%d_%H%M%S"))
            os.makedirs(self.dir, exist_ok=True)
            self.csv = open(os.path.join(self.dir, "traj.csv"), "w")
            self.csv.write("t,gt_x,gt_y,gt_z,est_x,est_y,est_z,state\n")
            self.origin = None            # 첫 정답 자세 (xy, yaw, z)
            self.gt = self.gt_prev = None
            self.t0 = self.t_found = None
            self.state, self.report, self.target_est, self.info = "WAIT", "", None, {}
            self.falls, self.fallen, self.path_len = 0, False, 0.0
            self.est_pts, self.gt_pts = [], []
            self.tf_buf = Buffer()
            TransformListener(self.tf_buf, self, spin_thread=True)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(Odometry, "/gt/odom", self.on_gt, 50)
            self.create_subscription(String, "/gt/info", lambda m: setattr(self, "info", json.loads(m.data)), latched)
            self.create_subscription(String, "/mission/state", self.on_state, latched)
            self.create_subscription(String, "/mission/report", lambda m: setattr(self, "report", m.data), latched)
            self.create_subscription(PoseStamped, "/target/pose", self.on_target, latched)
            # 협업일 때: 지원 로봇(/b)의 도착 시각과 정답 위치
            self.b_state, self.b_gt, self.b_arrived_t, self.b_falls, self.b_fallen = "", None, None, 0, False
            self.create_subscription(String, "/b/mission/state", self.on_b_state, latched)
            self.create_subscription(Odometry, "/b/gt/odom", self.on_b_gt, 50)
            # 돌발 상황 (시뮬이 /gt/event 로 알림): 셔터가 닫힌 뒤 지도에 벽으로 잡히기까지, 열린 뒤 지워지기까지의 시간
            self.events, self.alarms, self.alarm_on, self.shutter_wait = [], 0, False, None
            self.create_subscription(String, "/gt/event", self.on_event, 10)
            self.create_subscription(Bool, "/leg_odom/slip", self.on_slip, 50)
            self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
            self.create_timer(1.0, self.sample)
            self.get_logger().info(f"기록 폴더: {self.dir}")

        def on_gt(self, msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.gt = np.array([p.x, p.y, p.z])
            if self.origin is None:
                self.origin = ((p.x, p.y), yaw, p.z)
            if self.gt_prev is not None:
                self.path_len += float(np.linalg.norm(self.gt[:2] - self.gt_prev[:2]))
            self.gt_prev = self.gt
            tipped = 1 - 2 * (q.x * q.x + q.y * q.y) < 0.5  # 몸통 z축이 60도 넘게 기울었는가
            if tipped and not self.fallen:
                self.falls += 1
            self.fallen = tipped

        def on_event(self, msg):
            self.events.append({"t": round(self.now() - (self.t0 or 0.0), 1), "event": msg.data})
            if msg.data.startswith("shutter"):
                self.shutter_wait = (self.now(), msg.data.endswith("closed"))

        def on_slip(self, msg):
            if msg.data and not self.alarm_on:
                self.alarms += 1
            self.alarm_on = msg.data

        def on_map(self, m):
            if self.shutter_wait is None or self.origin is None or "shutter" not in self.info:
                return
            t_ev, closed = self.shutter_wait
            x, y, _ = world_to_map([*self.info["shutter"], 0.0], *self.origin)
            i, j = int((x - m.info.origin.position.x) / m.info.resolution), int((y - m.info.origin.position.y) / m.info.resolution)
            occ = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)[j - 2:j + 3, i - 2:i + 3]
            if (occ == 100).any() == closed:   # 닫힘: 벽으로 잡혔다 / 열림: 벽 판정이 지워졌다
                self.events.append({"t": round(self.now() - (self.t0 or 0.0), 1),
                                    "event": "map shows the shutter" if closed else "map cleared the shutter",
                                    "after_s": round(self.now() - t_ev, 1)})
                self.shutter_wait = None

        def on_b_state(self, msg):
            self.b_state = msg.data
            if msg.data == "ARRIVED" and self.b_arrived_t is None:
                self.b_arrived_t = self.now()

        def on_b_gt(self, msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            self.b_gt = np.array([p.x, p.y, p.z])
            tipped = 1 - 2 * (q.x * q.x + q.y * q.y) < 0.5
            if tipped and not self.b_fallen:
                self.b_falls += 1
            self.b_fallen = tipped

        def on_target(self, msg):
            self.target_est = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
            if self.t_found is None:
                self.t_found = self.now()

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_state(self, msg):
            if msg.data == "EXPLORE" and self.t0 is None:
                self.t0 = self.now()
            self.state = msg.data
            if msg.data in ("DONE", "ABORT"):
                self.write_summary()

        def sample(self):
            if self.gt is None:
                return
            try:
                t = self.tf_buf.lookup_transform("map", "base_link", Time()).transform.translation
            except TransformException:
                return
            gt_m = world_to_map(self.gt, *self.origin)
            self.est_pts.append([t.x, t.y, t.z])
            self.gt_pts.append(gt_m)
            self.csv.write(f"{self.now():.2f},{gt_m[0]:.3f},{gt_m[1]:.3f},{gt_m[2]:.3f},{t.x:.3f},{t.y:.3f},{t.z:.3f},{self.state}\n")
            self.csv.flush()
            if len(self.est_pts) % 30 == 0:
                self.write_summary()  # 중간에 죽어도 결과가 남게

        def write_summary(self):
            s = {"state": self.state, "report": self.report, "falls": self.falls, "path_length_m": round(self.path_len, 2),
                 "samples": len(self.est_pts)}
            if self.t0 is not None:
                s["mission_time_s"] = round(self.now() - self.t0, 1)
                if self.t_found is not None:
                    s["time_to_find_s"] = round(self.t_found - self.t0, 1)
            if self.events or self.alarms:
                s["events"], s["slippery_floor_alarms"] = self.events, self.alarms
            R, t = np.eye(3), np.zeros(3)
            if self.est_pts:
                s["ate_rmse_first_pose_m"] = round(ate_rmse(self.est_pts, self.gt_pts), 3)  # 출발 자세만 맞춘 경우
                if len(self.est_pts) >= 10 and self.path_len > 2.0:
                    R, t = rigid_align(self.est_pts, self.gt_pts)                           # 궤적 전체로 정렬 (표준 ATE)
                    s["ate_rmse_m"] = round(ate_rmse(np.asarray(self.est_pts) @ R.T + t, self.gt_pts), 3)
                    s["map_tilt_deg"] = round(float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))), 2)
            name = self.info.get("target")
            if self.target_est is not None and name:
                gt_t = world_to_map(self.info["props"][name], *self.origin)
                # 추정은 보이는 쪽 표면, 정답은 물체 중심이라 물체 반폭만큼은 원래 차이가 난다
                s["target_est_map"] = [round(float(v), 3) for v in self.target_est]
                s["target_gt_map"] = [round(float(v), 3) for v in gt_t]
                s["target_error_m"] = round(float(np.linalg.norm(R @ self.target_est + t - gt_t)), 3)  # 정렬 후
                s["target_error_first_pose_m"] = round(float(np.linalg.norm(self.target_est - gt_t)), 3)
            if self.b_gt is not None:  # 협업 실행
                s["responder_state"], s["responder_falls"] = self.b_state, self.b_falls
                if self.b_arrived_t is not None and self.t0 is not None:
                    s["responder_arrival_s"] = round(self.b_arrived_t - self.t0, 1)
                    if self.t_found is not None:
                        s["responder_travel_s"] = round(self.b_arrived_t - self.t_found, 1)
                if name:
                    s["responder_dist_to_target_m"] = round(float(np.linalg.norm(
                        self.b_gt[:2] - np.array(self.info["props"][name])[:2])), 2)
                s["team_success"] = bool(self.b_state == "ARRIVED" and self.b_falls == 0
                                         and s.get("responder_dist_to_target_m", 99) < 4.0)
            # 성공 = 끝까지 수행 + 목표 보고 + 위치 오차 0.5 m 이내 + 한 번도 안 넘어짐 + 실제로 출발지 1.5 m 안에 복귀
            if self.gt is not None and self.origin is not None:
                s["final_dist_to_start_m"] = round(float(np.linalg.norm(world_to_map(self.gt, *self.origin)[:2])), 2)
            s["success"] = bool(self.state == "DONE" and self.report.startswith("FOUND") and s.get("target_error_m", 9) < 0.5
                                and self.falls == 0 and s.get("final_dist_to_start_m", 9) < 1.5)
            with open(os.path.join(self.dir, "summary.json"), "w") as f:
                json.dump(s, f, indent=2, ensure_ascii=False)
            if self.state in ("DONE", "ABORT"):
                self.get_logger().info("결과: " + json.dumps(s, ensure_ascii=False))

    rclpy.init()
    node = Eval()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    node.write_summary()


if __name__ == "__main__":
    # 출발 자세가 (1, 2), 90도일 때 world 의 (1, 3) 은 로봇 정면 1 m -> map (1, 0)
    assert np.allclose(world_to_map([1, 3, 0.5], (1, 2), np.pi / 2, 0.4), [1, 0, 0.1], atol=1e-9)
    assert ate_rmse([[0, 0, 0], [1, 0, 0]], [[0, 0, 0], [1, 0, 2]]) == np.sqrt(2.0)
    rng = np.random.default_rng(0)
    pts = rng.uniform(-5, 5, (50, 3))
    a_ = 0.3
    Rz = np.array([[np.cos(a_), -np.sin(a_), 0], [np.sin(a_), np.cos(a_), 0], [0, 0, 1]])
    R, t = rigid_align(pts, pts @ Rz.T + [1, 2, 3])
    assert np.allclose(R, Rz, atol=1e-9) and np.allclose(t, [1, 2, 3], atol=1e-9)
    print("OK")
