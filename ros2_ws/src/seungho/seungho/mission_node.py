"""미션 상태기계: 탐사 -> (목표 확정) 접근 -> 보고 -> 복귀 -> 끝.

  WAIT     Nav2·지도 준비 대기
  EXPLORE  프런티어 탐사 켬. 검출 노드가 목표를 확정하면 다음으로
  APPROACH 목표에서 standoff 만큼 떨어진 지점으로 이동
  REPORT   발견 좌표 보고
  RETURN   출발지(map 원점)로 복귀
  DONE     출발지 1 m 안에 실제로 돌아옴 (결과는 /mission/report)
  ABORT    복귀를 여러 번 시도했지만 실패

탐사가 끝났는데 목표를 못 찾으면 "not found" 로 복귀한다.

두 대가 협업할 때 (파라미터 role, wait_for):
  scout     위와 같되, 보고 뒤 HANDOVER 상태로 동료가 도착(ARRIVED)할 때까지 현장에서 기다렸다가 복귀한다
  responder 탐사하지 않는다. 동료가 낸 /target/pose 를 받으면 그곳으로 가서 ARRIVED 로 끝난다
상태는 /mission/state (String, 최신값 유지)로 낸다. 평가 노드와 영상 자막이 이것을 쓴다.
"""

import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


class Mission(Node):
    def __init__(self):
        super().__init__("mission")
        # 역할: scout(기본) = 탐사해서 목표를 찾는다. responder = 다른 로봇이 찾은 목표 좌표를 받아 그곳으로 간다.
        self.role = self.declare_parameter("role", "scout").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        # scout 가 목표를 보고한 뒤 이 토픽(상대 로봇의 상태)이 ARRIVED 가 될 때까지 현장에서 기다린다. 빈 문자열이면 안 기다림
        self.partner_topic = self.declare_parameter("wait_for", "").value
        self.partner_state, self.wait_since = "", None
        self.standoff = self.declare_parameter("standoff", 1.3).value
        self.pub_cmd = self.create_publisher(Twist, "cmd_vel", 5)
        self.backing_until = 0.0
        self.nav_handle, self.report_text, self.hold_xy = None, "", None
        self.state, self.target, self.explore_done, self.nav_busy, self.retries = "WAIT", None, False, False, 0
        self.tf_buf = Buffer()
        TransformListener(self.tf_buf, self, spin_thread=True)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_state = self.create_publisher(String, "mission/state", latched)    # 이름공간 안이면 /b/mission/state
        self.pub_report = self.create_publisher(String, "mission/report", latched)
        self.pub_explore = self.create_publisher(Bool, "/explore/enable", latched)
        if self.partner_topic:
            self.create_subscription(String, self.partner_topic, lambda m: setattr(self, "partner_state", m.data), latched)
        self.create_subscription(PoseStamped, "/target/pose", self.on_target, latched)
        self.create_subscription(Bool, "/explore/done", self.on_explore_done, latched)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.pub_state.publish(String(data=self.state))
        self.create_timer(1.0, self.tick)
        self.create_timer(0.1, self.drive_back)

    def drive_back(self):
        if self.now() < self.backing_until:
            cmd = Twist()
            cmd.linear.x = -0.35
            self.pub_cmd.publish(cmd)

    def set_state(self, s):
        self.get_logger().info(f"상태: {self.state} -> {s}")
        self.state = s
        self.pub_state.publish(String(data=s))

    def on_target(self, msg):
        self.target = msg.pose.position

    def on_explore_done(self, msg):
        self.explore_done = msg.data

    def robot_xy(self):
        try:
            t = self.tf_buf.lookup_transform("map", self.base_frame, Time()).transform.translation
            return t.x, t.y
        except TransformException:
            return None

    def go(self, x, y, on_done):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.w = 1.0
        self.nav_busy = True

        def accepted(fut):
            handle = self.nav_handle = fut.result()
            if not handle.accepted:
                self.nav_busy = False
                on_done(False)
                return
            handle.get_result_async().add_done_callback(lambda f: (
                setattr(self, "nav_busy", False), on_done(f.result().status == GoalStatus.STATUS_SUCCEEDED)))

        self.nav.send_goal_async(goal).add_done_callback(accepted)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def back_off(self, seconds=2.5):
        """그 자리에서 뒤로 물러난다. 물체나 벽에 바짝 붙어 있으면 Nav2가 출발 경로를 못 만들기 때문."""
        self.backing_until = self.now() + seconds

    def tick(self):
        if self.now() < self.backing_until:
            return
        # 못 찾고 돌아가는 중에 목표가 뒤늦게 확정되면 복귀를 취소하고 접근으로 돌아간다
        if self.state == "RETURN" and self.target is not None and self.report_text.startswith("NOT FOUND"):
            if self.nav_handle is not None:
                self.nav_handle.cancel_goal_async()
            self.report_text, self.retries = "", 0
            self.set_state("APPROACH")
            return
        if self.nav_busy:
            return
        xy = self.robot_xy()
        if self.state == "WAIT":
            if xy is not None and self.nav.server_is_ready():
                if self.role == "responder":
                    if self.target is not None:  # 동료가 찾은 목표 좌표가 왔다: 출동
                        self.set_state("APPROACH")
                else:
                    self.pub_explore.publish(Bool(data=True))
                    self.set_state("EXPLORE")
        elif self.state == "EXPLORE":
            if self.target is not None:
                self.pub_explore.publish(Bool(data=False))
                self.set_state("APPROACH")
            elif self.explore_done:
                self.report_text = "NOT FOUND: exploration finished without a confirmed target"
                self.pub_report.publish(String(data=self.report_text))
                self.pub_explore.publish(Bool(data=False))   # 안 끄면 복귀 중에도 탐사 노드가 목표를 보내 서로 싸운다
                self.set_state("RETURN")
        elif self.state == "APPROACH" and xy is not None:
            # 목표에서 로봇 쪽으로 standoff 만큼 물러난 지점. 재시도 때마다 조금씩 더 물러난다.
            d = math.hypot(xy[0] - self.target.x, xy[1] - self.target.y)
            back = self.standoff + 0.3 * self.retries
            if d <= back + 0.2:
                self.report()
                return
            k = back / d
            self.go(self.target.x + k * (xy[0] - self.target.x), self.target.y + k * (xy[1] - self.target.y),
                    self.after_approach)
        elif self.state == "HANDOVER":  # 동료가 도착할 때까지 현장에서 대기 (최대 10분)
            if self.partner_state == "ARRIVED" or self.now() - self.wait_since > 600.0:
                self.back_off()
                self.set_state("RETURN")
            elif xy is not None:
                # 서 있는 동안 로봇이 조금씩 흘러간다. 대기 위치에서 0.4 m 넘게 벗어나면 되돌아간다
                if self.hold_xy is None:
                    self.hold_xy = xy
                elif math.hypot(xy[0] - self.hold_xy[0], xy[1] - self.hold_xy[1]) > 0.4:
                    self.go(self.hold_xy[0], self.hold_xy[1], lambda ok: None)
        elif self.state == "RETURN" and xy is not None:
            if math.hypot(*xy) < 1.0:
                self.set_state("DONE")
            elif self.retries >= 12:
                self.pub_report.publish(String(data=self.report_text + " | RETURN FAILED"))
                self.set_state("ABORT")
            else:
                self.go(0.0, 0.0, self.after_return)

    def after_approach(self, ok):
        self.retries += 1
        if ok or self.retries >= 4:
            self.report()

    def report(self):
        t = self.target
        self.set_state("REPORT")
        text = (f"ARRIVED at target ({t.x:.2f}, {t.y:.2f}) reported by the scout" if self.role == "responder"
                else f"FOUND target at map ({t.x:.2f}, {t.y:.2f}, {t.z:.2f})")
        self.get_logger().info(text)
        self.pub_report.publish(String(data=text))
        self.report_text = text
        self.retries = 0
        if self.role == "responder":
            self.set_state("ARRIVED")      # 지원 로봇은 현장에 남는다
        elif self.partner_topic:
            self.wait_since = self.now()
            self.set_state("HANDOVER")
        else:
            self.back_off()
            self.set_state("RETURN")

    def after_return(self, ok):
        if not ok:  # 실패하면 조금 물러났다가 다시 시도. 도착 여부는 tick 에서 실제 위치로 판단한다
            self.retries += 1
            self.back_off(1.5)


def main():
    rclpy.init()
    rclpy.spin(Mission())
