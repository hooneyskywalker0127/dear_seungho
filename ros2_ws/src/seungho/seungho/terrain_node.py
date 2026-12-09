"""LiDAR 포인트 -> 2.5D 높이 지도 -> 주행 가능 지도(OccupancyGrid, /map).

스캔 한 장마다, 칸별로 가장 낮은 점(zmin)과 가장 높은 점(zmax)을 구해 판정하고 그 결과를 누적한다.
  - 한 칸 안의 높이 차(zmax - zmin)가 max_step 보다 크면 벽·장애물 -> 통과 불가
  - 이웃 칸과의 바닥 높이 차가 max_step 보다 크면 넘을 수 없는 단차 -> 통과 불가
  - 그 외 관측된 칸은 통과 가능, 관측 안 된 칸은 미지(-1)

max_step 하나가 로봇의 능력을 나타낸다. Go2 는 약 0.20 m, 바퀴형 AMR 은 약 0.03 m.
같은 포인트를 넣고 이 값만 바꾸면 "4족은 가고 바퀴는 못 가는 곳"이 지도로 나온다.

자가 점검:  python3 terrain_node.py
"""

import numpy as np
from scipy import ndimage


class HeightGrid:
    """ROS와 무관한 계산부.

    장애물 판정은 스캔 한 장 안에서만 한다. 한 스캔의 점들은 서로 상대 위치가 정확하므로,
    걷는 동안의 자세 추정 오차(먼 점일수록 높이가 크게 틀어짐)가 가짜 단차를 만들지 않는다.
    스캔마다 낸 판정을 칸별로 누적해, 몇 번 이상 "통과 불가"가 나온 칸을 장애물로 확정한다.

    없어진 장애물 지우기: 장애물이던 칸이 로봇 가까이에서 "로봇이 선 바닥과 같은 높이의 평평한 바닥"으로
    여러 번 보이면 장애물 판정을 지운다 (닫혔던 문이 열림, 치워진 물체). 조건을 좁게 잡은 이유는,
    멀리서 난간 윗부분만 보이거나 물체 뒤쪽이 가려진 스캔이 진짜 장애물을 지우면 안 되기 때문이다.
    """

    CLEAR_RANGE, CLEAR_SCANS = 3.0, 8   # 이 거리[m] 안에서 이 횟수만큼 빈 바닥으로 보이면 지운다

    def __init__(self, size_m=50.0, res=0.1, max_step=0.20):
        self.res, self.n, self.max_step = res, int(size_m / res), max_step
        self.origin = -size_m / 2  # 격자 (0,0) 칸의 맵 좌표
        shape = (self.n, self.n)
        self.seen = np.zeros(shape, np.int32)    # 이 칸이 관측된 스캔 수
        self.hits = np.zeros(shape, np.int32)    # 그중 "통과 불가"로 판정된 스캔 수
        self.height = np.full(shape, np.nan, np.float32)  # 바닥 높이 (스캔별 최저점의 이동 평균)
        self.free_run = np.zeros(shape, np.int16)  # 장애물 판정 없이 "가까운 빈 바닥"으로 보인 횟수

    def add_scan(self, pts, robot_xy=None):
        """pts: (N, 3) 맵 좌표의 스캔 한 장. robot_xy 를 주면 없어진 장애물을 지운다."""
        ij = np.floor((pts[:, :2] - self.origin) / self.res).astype(int)
        ok = ((ij >= 0) & (ij < self.n)).all(axis=1)
        i, j, z = ij[ok, 0], ij[ok, 1], pts[ok, 2].astype(np.float32)
        zmin = np.full((self.n, self.n), np.inf, np.float32)
        zmax = np.full((self.n, self.n), -np.inf, np.float32)
        np.minimum.at(zmin, (i, j), z)
        np.maximum.at(zmax, (i, j), z)
        touched = np.isfinite(zmin)
        g = np.where(touched, zmin, 0.0)
        blocked = touched & (zmax - g > self.max_step)   # 한 칸 안의 높이 차: 벽·물체
        for axis in (0, 1):                               # 이웃 칸과의 바닥 높이 차: 넘을 수 없는 단차
            both = touched.take(range(1, self.n), axis) & touched.take(range(self.n - 1), axis)
            d = both & (np.abs(np.diff(g, axis=axis)) > self.max_step)
            pad = [(0, 0), (0, 0)]
            pad[axis] = (0, 1)
            blocked |= np.pad(d, pad)
            pad[axis] = (1, 0)
            blocked |= np.pad(d, pad)
        self.seen += touched
        self.hits += blocked
        self.free_run[blocked] = 0
        if robot_xy is not None:
            ci, cj = (int((v - self.origin) / self.res) for v in robot_xy)
            r = int(self.CLEAR_RANGE / self.res)
            w = np.s_[max(ci - r, 0):min(ci + r + 1, self.n), max(cj - r, 0):min(cj + r + 1, self.n)]
            ii, jj = np.ogrid[w[0].start - ci:w[0].stop - ci, w[1].start - cj:w[1].stop - cj]
            d2 = (ii * ii + jj * jj) * self.res ** 2
            under = touched[w] & (d2 < 1.0)
            if under.any():
                floor = np.median(zmin[w][under])   # 로봇이 서 있는 바닥 높이
                empty = (touched[w] & ~ndimage.binary_dilation(blocked[w], np.ones((3, 3), bool))
                         & (np.abs(g[w] - floor) < self.max_step) & (d2 < self.CLEAR_RANGE ** 2))
                self.free_run[w] += empty
                gone = self.free_run[w] >= self.CLEAR_SCANS
                self.hits[w][gone] = 0
                self.free_run[w][gone] = 0
        new = touched & np.isnan(self.height)
        self.height[new] = zmin[new]
        old = touched & ~new
        self.height[old] += 0.2 * (zmin[old] - self.height[old])

    def mark_standing(self, x, y, radius=0.7, body=0.25):
        """로봇이 서 있는 자리는 통과 가능하다.
        - LiDAR는 발밑(반경 약 0.5 m)을 못 보므로 안 본 칸을 본 것으로 채운다.
        - 몸통 바로 아래(body 반경)는 "통과 불가" 판정을 지운다: 실제로 그 위에 서 있다는 것이 가장 확실한 증거다.
          (한계 높이에 걸친 물체 옆에 섰을 때 지도가 그 자리를 장애물로 남기면 Nav2가 출발 경로를 못 만든다.)
        """
        r = int(radius / self.res)
        ci, cj = int((x - self.origin) / self.res), int((y - self.origin) / self.res)
        i0, i1, j0, j1 = max(ci - r, 0), min(ci + r + 1, self.n), max(cj - r, 0), min(cj + r + 1, self.n)
        ii, jj = np.ogrid[i0 - ci:i1 - ci, j0 - cj:j1 - cj]
        d2 = ii * ii + jj * jj
        self.seen[i0:i1, j0:j1] += (d2 <= r * r) & (self.seen[i0:i1, j0:j1] == 0)
        self.hits[i0:i1, j0:j1][d2 <= (body / self.res) ** 2] = 0

    def occupancy(self, fill=2, min_hits=3):
        """-1 미지 / 0 통과 가능 / 100 통과 불가. 배열은 [x칸, y칸].
        관측된 칸들 사이의 작은 빈틈은 메운다 (LiDAR 채널 사이로 바닥에 생기는 줄무늬 빈틈)."""
        known = self.seen > 0
        # 스캔 한 장 안에서 낸 "통과 불가" 판정은 믿을 만하므로 몇 번만 쌓여도 확정한다. 비율로 다수결을 내면,
        # 멀리서 난간·벽의 윗부분만 보인 스캔들이 "문제 없음" 표로 쌓여 가까이서 본 판정을 뒤집는다 (실제로 난간에 걸렸다).
        blocked = known & (self.hits >= min_hits)
        occ = np.full(known.shape, -1, np.int8)
        occ[ndimage.binary_closing(known, iterations=fill) if fill else known] = 0
        occ[blocked] = 100
        return occ


def main():
    import rclpy
    from geometry_msgs.msg import Pose
    from nav_msgs.msg import OccupancyGrid
    from collections import deque

    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from tf2_ros import Buffer, TransformException, TransformListener

    class Terrain(Node):
        def __init__(self):
            super().__init__("terrain")
            self.max_range = self.declare_parameter("max_range", 10.0).value
            self.frame = self.declare_parameter("frame", "map").value
            map_topic = self.declare_parameter("map_topic", "/map").value
            self.grid = HeightGrid(self.declare_parameter("size", 50.0).value,
                                   self.declare_parameter("resolution", 0.1).value,
                                   self.declare_parameter("max_step", 0.20).value)
            self.tf_buf = Buffer()
            TransformListener(self.tf_buf, self, spin_thread=True)
            self.pub = self.create_publisher(
                OccupancyGrid, map_topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.pending = deque(maxlen=30)  # TF가 도착할 때까지 기다리는 스캔 (TF는 스캔보다 늦게 올 수 있다)
            self.create_subscription(PointCloud2, self.declare_parameter("cloud_topic", "/points").value,
                                     lambda m: self.pending.append(m), 10)
            self.create_timer(0.05, self.process)
            self.create_timer(1.0, self.publish)
            self.stamp = None

        def process(self):
            while self.pending:
                msg = self.pending[0]
                try:
                    tf = self.tf_buf.lookup_transform(self.frame, msg.header.frame_id, Time.from_msg(msg.header.stamp))
                except TransformException as e:
                    if "past" in str(e) or len(self.pending) == self.pending.maxlen:
                        self.pending.popleft()  # 너무 오래됨: 버림
                        self.get_logger().warn(f"스캔 버림: {e}", throttle_duration_sec=5.0)
                        continue
                    return  # 아직 TF가 안 옴: 다음 주기에 다시
                self.pending.popleft()
                self.integrate(msg, tf)

        def integrate(self, msg, tf):
            raw = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)
            pts = raw[:, :12].copy().view(np.float32).reshape(-1, 3)  # x, y, z 는 앞 12바이트
            pts = pts[np.linalg.norm(pts, axis=1) < self.max_range]
            q, t = tf.transform.rotation, tf.transform.translation
            x, y, z, w = q.x, q.y, q.z, q.w
            R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                          [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                          [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
            self.grid.add_scan(pts @ R.T + [t.x, t.y, t.z], (t.x, t.y))
            self.grid.mark_standing(t.x, t.y)
            self.stamp = msg.header.stamp

        def publish(self):
            if self.stamp is None:
                return
            occ = self.grid.occupancy()
            msg = OccupancyGrid()
            msg.header.stamp, msg.header.frame_id = self.stamp, self.frame
            msg.info.resolution, msg.info.width, msg.info.height = self.grid.res, self.grid.n, self.grid.n
            msg.info.origin = Pose()
            msg.info.origin.position.x = msg.info.origin.position.y = self.grid.origin
            msg.info.origin.orientation.w = 1.0
            msg.data = occ.T.ravel().tolist()  # OccupancyGrid 는 행=y, 열=x
            self.pub.publish(msg)

    rclpy.init()
    rclpy.spin(Terrain())


if __name__ == "__main__":
    # 자가 점검: 평지 + 0.12 m 계단 3단 + 벽. Go2(0.20)는 계단 통과, AMR(0.03)은 불가, 벽은 둘 다 불가.
    xs, ys = np.meshgrid(np.arange(-4, 4, 0.03), np.arange(-1, 1, 0.03))
    z = np.clip(np.floor(xs / 0.3), 0, 3) * 0.12  # x = 0.3, 0.6, 0.9 에서 한 단씩 오른다
    floor = np.stack([xs.ravel(), ys.ravel(), z.ravel()], axis=1)
    wall = np.stack(np.meshgrid([3.0], np.arange(-1, 1, 0.03), np.arange(0.36, 1.5, 0.03)), -1).reshape(-1, 3)
    scan = np.vstack([floor, wall])
    rng = np.random.default_rng(0)
    res = {}
    for name, step in (("go2", 0.20), ("amr", 0.03)):
        g = HeightGrid(size_m=10.0, res=0.1, max_step=step)
        for _ in range(5):  # 스캔마다 자세 오차로 전체가 위아래로 최대 0.3 m 흔들려도 결과가 같아야 한다
            g.add_scan(scan + [0, 0, rng.uniform(-0.3, 0.3)])
        res[name] = g.occupancy()
    cell = lambda x: int((x - g.origin) / g.res)
    go2, amr, row = res["go2"], res["amr"], cell(0.0)
    assert (go2[cell(-3):cell(2.8), row] == 0).all(), "Go2: 계단 통과 가능"
    assert (amr[cell(-3):cell(0.15), row] == 0).all() and amr[cell(0.31), row] == 100, "AMR: 첫 단(x=0.3)에서 막힘"
    assert go2[cell(3.0), row] == 100 and amr[cell(3.0), row] == 100, "벽은 둘 다 불가"
    assert go2[0, 0] == -1, "관측 안 된 곳은 미지"
    g.mark_standing(-4.5, 3.0)
    assert g.occupancy()[cell(-4.5), cell(3.0)] == 0, "로봇이 선 자리는 통과 가능"
    assert g.occupancy()[cell(3.0), row] == 100
    g.mark_standing(3.0, 0.0)
    assert g.occupancy()[cell(3.0), row] == 0, "서 있는 자리의 장애물 판정은 지워진다"
    # 없어진 장애물: 평지에 벽이 생겼다가 사라진다. 가까이에서 빈 바닥으로 보이면 지워지고, 멀리서는 안 지워진다.
    flat = np.stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)], axis=1)
    gate = np.stack(np.meshgrid([1.0], np.arange(-1, 1, 0.03), np.arange(0.0, 1.2, 0.03)), -1).reshape(-1, 3)
    g = HeightGrid(size_m=10.0, res=0.1, max_step=0.20)
    for _ in range(5):
        g.add_scan(np.vstack([flat, gate]), (-0.5, 0.0))
    assert g.occupancy()[cell(1.0), row] == 100, "벽이 생기면 막힌다"
    for _ in range(20):
        g.add_scan(np.vstack([flat, gate]), (-0.5, 0.0))
    assert g.occupancy()[cell(1.0), row] == 100, "벽이 그대로면 계속 막혀 있다"
    for _ in range(HeightGrid.CLEAR_SCANS):
        g.add_scan(flat, (-3.5, 0.0))
    assert g.occupancy()[cell(1.0), row] == 100, "멀리서 본 것으로는 지우지 않는다"
    for _ in range(HeightGrid.CLEAR_SCANS):
        g.add_scan(flat, (-0.5, 0.0))
    assert g.occupancy()[cell(1.0), row] == 0, "벽이 없어진 것을 가까이서 보면 지운다"
    print("OK")
