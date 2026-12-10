"""프런티어 탐사: 주행 가능 지도(/map)에서 "갈 수 있는 칸 중 미지와 맞닿은 곳"을 찾아 Nav2 목표로 보낸다.

방법은 표준 프런티어 탐사(Yamauchi 1997, explore_lite 와 같은 계열)다.
  1. 로봇 위치에서 통과 가능한 칸을 따라 퍼져 나가며 도달 거리를 구한다 (BFS).
  2. 도달 가능한 칸 중 미지 칸과 이웃한 것이 프런티어. 이어진 것끼리 묶는다.
  3. 가까운 묶음부터 간다. 실패한 목표 근처는 다시 고르지 않는다.
  4. 프런티어가 없으면, 지도에 있는 작은 덩어리(물체 후보) 중 카메라가 아직 식별하지 못한 것 앞에 가서 마주 본다.
  5. 그것도 없으면 탐사 완료(/explore/done).

/explore/enable (Bool) 로 켜고 끈다. 미션 노드가 제어한다.

자가 점검:  python3 explore_node.py
"""

from collections import deque

import numpy as np
from scipy import ndimage


def reach_distance(occ, start, clearance=3):
    """start 칸에서 통과 가능한 칸까지의 걸음 수 (못 가면 -1). 장애물에서 clearance 칸 이내는 피한다."""
    free = occ == 0
    if clearance:
        free &= ~ndimage.binary_dilation(occ == 100, iterations=clearance)
    dist = np.full(occ.shape, -1, np.int32)
    if not (0 <= start[0] < occ.shape[0] and 0 <= start[1] < occ.shape[1]):
        return dist
    if not free[start]:  # 로봇이 장애물 여유 안에 서 있으면 가장 가까운 자유 칸에서 시작
        cand = np.argwhere(free)
        if len(cand) == 0:
            return dist
        start = tuple(cand[np.argmin(np.abs(cand - start).sum(axis=1))])
    dist[start] = 0
    q = deque([start])
    n0, n1 = occ.shape
    while q:
        i, j = q.popleft()
        d = dist[i, j] + 1
        for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if 0 <= a < n0 and 0 <= b < n1 and free[a, b] and dist[a, b] < 0:
                dist[a, b] = d
                q.append((a, b))
    return dist


def find_frontiers(occ, dist, min_cells=6, goal_clearance=6):
    """[(목표 칸 (i, j), 도달 거리, 크기)] 를 가까운 순으로.

    목표 칸은 장애물에서 goal_clearance 칸(0.1 m 격자에서 0.6 m) 이상 떨어진 칸에서만 고른다. 그런 칸이 없는
    프런티어는 버린다: 물체 뒤에 가려 생긴 폭 1 m 이하의 막다른 틈이다. 로봇이 그 안에 들어가 돌다가
    걸리거나 넘어졌다 (반복 실행에서 가방과 난간·벽 사이 틈).
    """
    clear = ndimage.distance_transform_edt(occ != 100)
    unknown_near = ndimage.binary_dilation(occ == -1, structure=np.ones((3, 3), bool))
    labels, n = ndimage.label((dist >= 0) & unknown_near, structure=np.ones((3, 3), int))
    out = []
    for k in range(1, n + 1):
        cells = np.argwhere(labels == k)
        size = len(cells)
        cells = cells[clear[cells[:, 0], cells[:, 1]] >= goal_clearance]
        if size < min_cells or len(cells) == 0:
            continue
        goal = cells[np.argmin(np.abs(cells - cells.mean(axis=0)).sum(axis=1))]  # 중심에 가장 가까운 칸
        out.append((tuple(goal), int(dist[tuple(goal)]), size))
    return sorted(out, key=lambda f: f[1])


def goal_too_tight(occ, cell, min_clear=5):
    """가고 있는 목표 칸이 (지도가 갱신된 지금) 장애물에서 min_clear 칸 안쪽인가.

    목표는 고르는 순간의 지도로 정한다. 그런데 그때는 아직 지도에 없던 물체가 다가가면서 나타나, 목표가
    물체와 벽 사이 틈 안이 되는 경우가 있다 (가방과 동쪽 벽 사이 0.8 m 틈에 들어가 걸리고 넘어진 원인).
    고를 때 기준(0.6 m)보다 조금 느슨하게 0.5 m 로 본다 (경계에서 골랐다 취소했다를 반복하지 않게).
    """
    return bool(ndimage.distance_transform_edt(occ != 100)[cell] < min_clear)


def find_blobs(occ, dist, res, min_cells=2, max_cells=150, view_range=(1.2, 2.2), view_clearance=0.6):
    """지도에서 "물체일 만한 덩어리"와 그것을 볼 자리를 찾는다: [(덩어리 중심 칸 (i, j), 볼 자리 칸 (i, j), 도달 거리)].

    벽은 길게 이어진 큰 덩어리이므로 크기로 걸러진다. 볼 자리는 덩어리 중심에서 view_range [m] 떨어진,
    로봇이 갈 수 있는 칸 중 가장 가까운 곳. 가까운 덩어리부터 돌려준다.
    볼 자리는 모든 장애물에서 view_clearance [m] 이상 떨어져야 한다: 로봇은 그 자리에서 제자리 회전을 하는데,
    난간과 물체 사이 0.5~1 m 틈을 볼 자리로 골랐다가 거기서 돌다 넘어졌다 (반복 실행에서 4번).
    """
    labels, n = ndimage.label(occ == 100, structure=np.ones((3, 3), int))
    sizes = ndimage.sum(occ == 100, labels, range(1, n + 1))
    ii, jj = np.nonzero((dist >= 0) & (ndimage.distance_transform_edt(occ != 100) * res >= view_clearance))
    out = []
    for k in np.nonzero((sizes >= min_cells) & (sizes <= max_cells))[0] + 1:
        ci, cj = ndimage.center_of_mass(labels == k)
        d = np.hypot(ii - ci, jj - cj) * res
        ok = (d >= view_range[0]) & (d <= view_range[1])
        if not ok.any():
            continue
        # 가까운 칸부터 보되, 그 칸에서 덩어리까지 직선 위에 다른 장애물이 없는 칸을 고른다. 가장 가까운 칸만 골랐더니
        # 선반 뒤에서 가방 쪽을 바라보고는 "확인했는데 없다"로 넘어갔다 (반복 실행에서 가방을 못 찾은 원인).
        other = (occ == 100) & (labels != k)
        cand = np.nonzero(ok)[0]
        cand = cand[np.argsort(dist[ii[cand], jj[cand]], kind="stable")]
        best = cand[0]
        for c in cand[:300]:
            n = int(2 * max(abs(ii[c] - ci), abs(jj[c] - cj))) + 1
            li = np.round(np.linspace(ii[c], ci, n)).astype(int)
            lj = np.round(np.linspace(jj[c], cj, n)).astype(int)
            if not other[li, lj].any():
                best = c
                break
        out.append(((ci, cj), (int(ii[best]), int(jj[best])), int(dist[ii[best], jj[best]])))
    return sorted(out, key=lambda b: b[2])


def main():
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, Twist
    from nav2_msgs.action import NavigateToPose
    from vision_msgs.msg import Detection3DArray
    from nav_msgs.msg import OccupancyGrid
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time
    from std_msgs.msg import Bool
    from tf2_ros import Buffer, TransformException, TransformListener

    class Explore(Node):
        def __init__(self):
            super().__init__("explore")
            self.enabled = self.declare_parameter("autostart", False).value
            self.map = None
            self.goal_handle, self.goal_xy = None, None
            self.blacklist = []  # 실패한 목표 (x, y)
            self.empty_count, self.retry_rounds = 0, 0
            self.tf_buf = Buffer()
            TransformListener(self.tf_buf, self, spin_thread=True)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
            self.create_subscription(Bool, "/explore/enable", self.on_enable, latched)
            self.pub_done = self.create_publisher(Bool, "/explore/done", latched)
            self.pub_goal = self.create_publisher(PoseStamped, "/explore/goal", 1)
            # 물체 확인 단계: 탐사는 360도 LiDAR로 지도를 채우지만 카메라는 앞만 본다. 지도가 다 채워져도
            # 카메라가 한 번도 안 본 물체가 남을 수 있다. 그래서 탐사가 끝나면, 지도에 있는 작은 덩어리 중
            # 아직 카메라로 식별되지 않은 것 앞에 가서 마주 보고 선다 (LiDAR가 후보를 내고 카메라가 확인).
            self.identified, self.inspected, self.inspecting, self.look_until = [], [], None, None
            self.create_subscription(Detection3DArray, "/detections", self.on_detections, 5)
            self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 5)
            self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
            self.create_timer(2.0, self.tick)
            self.create_timer(0.1, self.face_blob)

        def on_detections(self, msg):
            self.identified = [(d.bbox.center.position.x, d.bbox.center.position.y)
                               for d in msg.detections if not d.id.startswith("pending")]

        def yaw_xy(self):
            t = self.tf_buf.lookup_transform("map", "base_link", Time()).transform
            q = t.rotation
            return np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), t.translation.x, t.translation.y

        def face_blob(self):
            """볼 자리에 도착한 뒤: 덩어리 쪽으로 몸을 돌리고 잠깐 서서 카메라가 보게 한다."""
            if self.inspecting is None or self.goal_xy is not None or not self.enabled:
                return
            now = self.get_clock().now().nanoseconds * 1e-9
            try:
                yaw, x, y = self.yaw_xy()
            except TransformException:
                return
            err = np.arctan2(self.inspecting[1] - y, self.inspecting[0] - x) - yaw
            err = (err + np.pi) % (2 * np.pi) - np.pi
            if self.look_until is None:
                if abs(err) > 0.15 and now - self.turn_since < 10.0:
                    cmd = Twist()
                    cmd.angular.z = float(np.clip(1.5 * err, -0.8, 0.8))
                    self.pub_cmd.publish(cmd)
                    return
                self.look_until = now + 2.5
            elif now > self.look_until:
                self.inspected.append(self.inspecting)
                self.inspecting = self.look_until = None

        def on_map(self, msg):
            self.map = msg

        def on_enable(self, msg):
            if self.enabled and not msg.data and self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            if not msg.data:
                self.inspecting = self.look_until = None
            self.enabled = msg.data
            self.get_logger().info(f"탐사 {'시작' if msg.data else '중지'}")

        def tick(self):
            if self.enabled and self.map is not None and self.goal_xy is not None and self.goal_handle is not None:
                info = self.map.info   # 가는 중인 목표를 새 지도로 다시 검사한다
                occ = np.array(self.map.data, np.int8).reshape(info.height, info.width).T
                cell = (int((self.goal_xy[0] - info.origin.position.x) / info.resolution),
                        int((self.goal_xy[1] - info.origin.position.y) / info.resolution))
                if goal_too_tight(occ, cell):
                    self.get_logger().info(f"목표 ({self.goal_xy[0]:.1f}, {self.goal_xy[1]:.1f}) 자리가 좁아졌다: 취소")
                    self.goal_handle.cancel_goal_async()
            if not self.enabled or self.map is None or self.goal_xy is not None or self.inspecting is not None:
                return
            if not self.nav.server_is_ready():
                self.get_logger().info("Nav2 대기 중", throttle_duration_sec=10.0)
                return
            try:
                tf = self.tf_buf.lookup_transform("map", "base_link", Time())
            except TransformException:
                return
            info = self.map.info
            occ = np.array(self.map.data, np.int8).reshape(info.height, info.width).T  # [x칸, y칸]
            to_cell = lambda x, y: (int((x - info.origin.position.x) / info.resolution),
                                    int((y - info.origin.position.y) / info.resolution))
            to_xy = lambda c: (info.origin.position.x + (c[0] + 0.5) * info.resolution,
                               info.origin.position.y + (c[1] + 0.5) * info.resolution)
            rx, ry = tf.transform.translation.x, tf.transform.translation.y
            dist = reach_distance(occ, to_cell(rx, ry))
            for cell, d, size in find_frontiers(occ, dist):
                x, y = to_xy(cell)
                if any(np.hypot(x - bx, y - by) < 0.6 for bx, by in self.blacklist):
                    continue
                if np.hypot(x - rx, y - ry) < 0.8:  # 이미 그 자리. 가도 더 볼 것이 없다
                    self.blacklist.append((x, y))
                    continue
                self.empty_count = 0
                self.send_goal(x, y, d * info.resolution, size)
                return
            # 프런티어가 없다: 아직 카메라로 식별하지 못한 덩어리를 확인하러 간다
            known = self.identified + self.inspected
            for (bi, bj), view, d in find_blobs(occ, dist, info.resolution):
                bx, by = to_xy((bi, bj))
                if any(np.hypot(bx - kx, by - ky) < 1.0 for kx, ky in known):
                    continue
                vx, vy = to_xy(view)
                if any(np.hypot(vx - qx, vy - qy) < 0.6 for qx, qy in self.blacklist):
                    self.inspected.append((bx, by))  # 볼 자리에 못 간다: 건너뛴다
                    continue
                self.inspecting, self.turn_since, self.empty_count = (bx, by), self.get_clock().now().nanoseconds * 1e-9, 0
                self.send_goal(vx, vy, d * info.resolution, 0, what=f"물체 후보 ({bx:.1f}, {by:.1f}) 확인하러")
                return
            self.empty_count += 1
            if self.empty_count >= 3 and self.blacklist and self.retry_rounds < 3:
                # 남은 것이 실패했던 목표뿐이면, 지도가 더 채워졌을 수 있으니 처음부터 다시 시도한다 (최대 3번)
                self.retry_rounds += 1
                self.get_logger().info(f"실패했던 목표 {len(self.blacklist)}곳을 다시 시도 ({self.retry_rounds}/3)")
                self.blacklist, self.empty_count = [], 0
                return
            if self.empty_count >= 3:  # 6초 연속 프런티어 없음
                self.get_logger().info("프런티어 없음: 탐사 완료", throttle_duration_sec=10.0)
                self.pub_done.publish(Bool(data=True))

        def send_goal(self, x, y, d, size, what="프런티어로"):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
            goal.pose.pose.orientation.w = 1.0
            self.goal_xy = (x, y)
            self.pub_goal.publish(goal.pose)
            self.get_logger().info(f"{what} 이동: ({x:.1f}, {y:.1f})  경로 약 {d:.1f} m" + (f", 크기 {size}칸" if size else ""))
            self.nav.send_goal_async(goal).add_done_callback(self.on_accepted)

        def on_accepted(self, fut):
            self.goal_handle = fut.result()
            if not self.goal_handle.accepted:
                self.finish(False)
                return
            self.goal_handle.get_result_async().add_done_callback(
                lambda f: self.finish(f.result().status == GoalStatus.STATUS_SUCCEEDED))

        def finish(self, ok):
            if not ok and self.enabled:
                self.get_logger().warn(f"목표 실패, 제외: ({self.goal_xy[0]:.1f}, {self.goal_xy[1]:.1f})")
                self.blacklist.append(self.goal_xy)
            self.goal_handle, self.goal_xy = None, None
            if self.inspecting is not None:
                self.turn_since = self.get_clock().now().nanoseconds * 1e-9
                if not ok:  # 볼 자리에 못 갔다: 이 덩어리는 건너뛴다
                    self.inspected.append(self.inspecting)
                    self.inspecting = None

    rclpy.init()
    rclpy.spin(Explore())


if __name__ == "__main__":
    # 자가 점검: 방 두 개가 문으로 이어진 지도. 왼쪽 방만 관측됨 -> 프런티어는 문 쪽 하나.
    occ = np.full((40, 40), -1, np.int8)
    occ[2:20, 2:38] = 0            # 관측된 왼쪽 방
    occ[1, :] = occ[:21, 1] = occ[:21, 38] = 100  # 벽
    occ[20, :] = 100               # 두 방 사이 벽
    occ[20, 13:27] = 0             # 문 (그 너머는 미지)
    dist = reach_distance(occ, (5, 5), clearance=1)
    fr = find_frontiers(occ, dist)
    assert len(fr) == 1 and fr[0][0][0] == 20 and 15 <= fr[0][0][1] < 25, fr
    occ[20, 13:17] = occ[20, 23:27] = 100   # 문이 0.6 m 로 좁아지면 들어가지 않는다
    assert find_frontiers(occ, reach_distance(occ, (5, 5), clearance=1)) == []
    assert not goal_too_tight(occ, (10, 20)) and goal_too_tight(occ, (10, 4)), "벽에서 0.3 m 인 목표는 취소 대상"
    occ[20, 15:25] = 100           # 문을 막으면 프런티어 없음
    assert find_frontiers(occ, reach_distance(occ, (5, 5), clearance=1)) == []
    # 덩어리 찾기: 방 안의 작은 물체 하나는 후보, 긴 벽은 후보가 아니다
    occ = np.zeros((60, 60), np.int8)
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = 100   # 벽 (큰 덩어리)
    occ[40:43, 40:43] = 100                                  # 물체 (9칸)
    blobs = find_blobs(occ, reach_distance(occ, (5, 5), clearance=1), res=0.1)
    assert len(blobs) == 1 and abs(blobs[0][0][0] - 41) < 0.01, blobs
    assert 1.2 <= np.hypot(blobs[0][1][0] - 41, blobs[0][1][1] - 41) * 0.1 <= 2.2, "볼 자리는 물체에서 1.2~2.2 m"
    assert ndimage.distance_transform_edt(occ != 100)[blobs[0][1]] * 0.1 >= 0.6, "볼 자리는 장애물에서 0.6 m 이상"
    # 로봇과 물체 사이에 선반(다른 덩어리)이 있으면, 가깝더라도 선반 뒤가 아니라 물체가 보이는 자리를 골라야 한다
    occ[30:34, 20:50] = 100                                  # 물체 남쪽의 긴 선반 (120칸: 후보 크기 안)
    view = [b for b in find_blobs(occ, reach_distance(occ, (5, 5), clearance=1), res=0.1) if abs(b[0][0] - 41) < 0.01][0][1]
    assert view[0] > 33, f"선반 너머에서 보면 안 된다: {view}"
    print("OK")
