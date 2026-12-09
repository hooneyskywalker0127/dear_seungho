"""창고 맵. 순수 numpy/trimesh라 Isaac 없이도 import·검사 가능.

좌표는 전부 월드 기준 (x, y ∈ [-10, 10], 바닥 z=0). 치수는 아래 상수만 고치면 된다.
구역: A 출발(남서) -> B 미로(서쪽 절반) -> C 턱(x=0 문) -> D 잔해(북동) -> E 계단(남동) -> F 2층.
1층과 2층은 평면상 겹치지 않는다(2층은 속이 찬 플랫폼) -> 2.5D 높이 지도로 충분.

검사:  python sim/warehouse.py   (assert + 높이 지도 PNG 저장)
"""

import numpy as np
import trimesh

# ---- 조정 손잡이 -------------------------------------------------------------
HALF = 10.0            # 맵 반폭 [m]
WALL_T = 0.15          # 벽 두께
WALL_H = 1.5           # 내부 벽 높이
OUTER_H = 3.0          # 외벽 높이
CURB_H = 0.10          # C: 동쪽 절반 바닥 전체가 이만큼 높다 (바퀴 로봇 차단)
RUBBLE_H = (0.03, 0.10)  # D: 잔해 블록 높이 범위
STEP_RISE = 0.12       # E: 계단 단 높이 (정책이 못 오르면 낮출 것)
STEP_RUN = 0.30        # E: 계단 디딤판 깊이 (정책 학습 지형과 동일)
N_STEPS = 12
STAIR_X0 = 1.5         # 계단 시작 x
STAIR_Y = (-9.9, -7.5)  # 계단 폭 구간
PLAT_Y1 = -3.0         # 2층 플랫폼 북쪽 끝
RAIL_H = 0.6           # 난간 높이
SEED = 0

STAIR_YC = sum(STAIR_Y) / 2                      # 계단 중심선
PLAT_X0 = STAIR_X0 + N_STEPS * STEP_RUN          # 2층 플랫폼 서쪽 끝
PLAT_Z = CURB_H + N_STEPS * STEP_RISE            # 2층 바닥 높이 (월드)

START = (-8.0, -8.0, 0.0)  # x, y, yaw

# 물체: Isaac 내부 실물 에셋. name -> (에셋 경로, (x, y), 바닥 높이, yaw[도], 원점 보정 z, 크기 (sx, sy, sz))
#   에셋 경로는 Isaac 자산 루트 기준. 크기·원점 보정은 sim/prop_gallery.py 로 잰 값.
_H, _O, _W = "Isaac/Environments/Hospital/Props", "Isaac/Environments/Office/Props", "Isaac/Environments/Simple_Warehouse/Props"
PROPS = {
    # 목표: 빨간 응급 가방
    "red_bag":           (f"{_H}/SM_MedicalBag_01a.usd",      (8.6, -4.0),  PLAT_Z, 90, 0.0,  (0.82, 0.55, 0.42)),
    # 가짜: 빨갛지만 가방이 아님
    "fire_extinguisher": (f"{_W}/SM_FireExtinguisher_02.usd", (-9.92, 1.3), 0.5,    0,  0.48, (0.18, 0.30, 0.67)),
    "traffic_cone":      (f"{_W}/S_TrafficCone.usd",          (-0.8, -9.2), 0.0,    0,  0.0,  (0.34, 0.33, 0.46)),
    # 가짜: 가방이지만 빨갛지 않음
    "briefcase":         (f"{_O}/SM_Briefcase.usd",           (1.2, 3.0),   CURB_H, 30, 0.0,  (0.08, 0.40, 0.33)),
    # 소품 (장애물 겸 배경)
    "barrel":            (f"{_W}/SM_BarelPlastic_A_01.usd",   (-9.2, 9.2),  0.0,    0,  0.0,  (0.60, 0.71, 0.90)),
    "cardbox":           (f"{_W}/SM_CardBoxA_01.usd",         (-0.6, -2.6), 0.0,    20, 0.0,  (0.70, 0.50, 0.50)),
    # 팔레트는 2단으로 쌓는다. 한 장(21 cm)은 Go2 의 단차 한계(20 cm)에 딱 걸쳐서 지도에서 갈 수 있음/없음이
    # 오락가락했고, 로봇이 모서리를 밟다 넘어졌다. 2단(42 cm)이면 분명한 장애물이다.
    "pallet":            (f"{_W}/SM_PaletteA_01.usd",         (4.2, -5.0),  CURB_H, 90, 0.0,  (1.21, 1.00, 0.21)),
    "pallet_top":        (f"{_W}/SM_PaletteA_01.usd",         (4.2, -5.0),  CURB_H + 0.21, 90, 0.0, (1.21, 1.00, 0.21)),
    "box_portable":      (f"{_O}/SM_BoxPortableA.usd",        (4.2, -5.0),  CURB_H + 0.42, 0, 0.0, (0.40, 0.30, 0.31)),
}
TARGET = "red_bag"

# 자가 점검용 경로 (정답 위치로 따라가는 용도. 자율주행 노드는 쓰지 않는다)
WAYPOINTS = [
    (-1.2, -7.0), (-1.2, -5.2), (-8.7, -5.2), (-8.7, 0.0), (-1.2, 0.0), (-1.2, 5.2),
    (-8.7, 5.2), (-8.7, 8.0), (-0.8, 8.0),      # B 미로 끝, 문 앞
    (1.5, 8.0),                                  # C 턱 위
    (8.5, 8.0),                                  # D 잔해 통과
    (8.5, 0.0), (0.8, 0.0), (0.8, STAIR_YC),        # 계단 앞
    (PLAT_X0 + 0.7, STAIR_YC),                      # E 계단 위 (2층)
    (8.0, STAIR_YC), (8.0, -6.0),                                 # F 가방 근처
]


def _box(x0, x1, y0, y1, z0, z1):
    m = trimesh.creation.box(extents=(x1 - x0, y1 - y0, z1 - z0))
    m.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    return m


def _wall_x(y, x0, x1, h=WALL_H, z0=0.0):  # x 방향으로 뻗은 벽
    return _box(x0, x1, y - WALL_T / 2, y + WALL_T / 2, z0, z0 + h)


def _wall_y(x, y0, y1, h=WALL_H, z0=0.0):  # y 방향으로 뻗은 벽
    return _box(x - WALL_T / 2, x + WALL_T / 2, y0, y1, z0, z0 + h)


def build_meshes():
    """(밟는 면 목록, 벽·장애물 목록). 월드 좌표의 trimesh.

    둘을 나누는 이유: 보행 정책의 발밑 높이 스캔은 밟는 면만 봐야 한다.
    (학습 때 벽이 없었으므로 벽 윗면이 스캔에 잡히면 정책이 주저앉는다.)
    """
    H = HALF
    g = [_box(-H, H, -H, H, -0.5, 0.0)]  # 바닥
    w = []
    # 외벽
    w += [_wall_x(-H, -H, H, OUTER_H), _wall_x(H, -H, H, OUTER_H), _wall_y(-H, -H, H, OUTER_H), _wall_y(H, -H, H, OUTER_H)]
    # B 미로: 지그재그 5개 통로 + 막다른 가지
    w += [_wall_x(-6, -H, -2.5), _wall_x(-2, -7.5, 0), _wall_x(2, -H, -2.5), _wall_x(6, -7.5, 0)]
    w += [_wall_y(-5, -H, -8), _wall_y(-4, -4.5, -2), _wall_y(-6, 2, 4.5)]
    # 동서 분리벽, 문은 y ∈ [7, 9]
    w += [_wall_y(0, -H, 7), _wall_y(0, 9, H)]
    # C 턱: 동쪽 절반 바닥이 통째로 높다
    g.append(_box(0, H, -H, H, 0.0, CURB_H))
    # 북동/남동 분리벽, 통로는 x ∈ [7, 10]
    w.append(_wall_x(2, 0, 7, z0=CURB_H))
    # D 잔해: x ∈ [3, 6] 띠 전체를 덮어 피해 갈 수 없다
    rng = np.random.default_rng(SEED)
    for x in np.arange(3.0, 6.0, 0.5):
        for y in np.arange(2.0 + WALL_T / 2, H - WALL_T / 2 - 0.5, 0.5):
            g.append(_box(x, x + 0.5, y, y + 0.5, CURB_H, CURB_H + rng.uniform(*RUBBLE_H)))
    # E 계단: +x 방향으로 올라간다 (속이 찬 블록)
    for i in range(N_STEPS):
        x = STAIR_X0 + i * STEP_RUN
        g.append(_box(x, x + STEP_RUN, *STAIR_Y, CURB_H, CURB_H + (i + 1) * STEP_RISE))
    # F 2층 플랫폼 + 난간 + 계단 옆벽
    g.append(_box(PLAT_X0, H, -H, PLAT_Y1, CURB_H, PLAT_Z))
    w.append(_wall_x(STAIR_Y[1], STAIR_X0, PLAT_X0, h=PLAT_Z + RAIL_H - CURB_H, z0=CURB_H))
    w.append(_wall_y(PLAT_X0, STAIR_Y[1], PLAT_Y1, h=RAIL_H, z0=PLAT_Z))
    w.append(_wall_x(PLAT_Y1, PLAT_X0, H, h=RAIL_H, z0=PLAT_Z))
    # 2층 선반 (가방을 반쯤 가린다)
    w.append(_box(7.6, 8.0, -5.0, -3.3, PLAT_Z, PLAT_Z + 1.2))
    # 이 선반은 서쪽 난간에 붙인다. 난간에서 1.3 m 떨어뜨려 두었더니 그 틈이 위치 추정 오차(약 0.2 m)에 비해
    # 너무 좁아, 로봇이 난간에 몸을 비비다 넘어지거나 주저앉았다 (반복 실행 3회 중 2회).
    w.append(_box(PLAT_X0 + 0.1, PLAT_X0 + 0.5, -7.2, -5.2, PLAT_Z, PLAT_Z + 1.2))
    w.append(_box(9.2, 9.6, -8.5, -6.5, PLAT_Z, PLAT_Z + 1.2))
    return g, w


def walls_mesh():
    return trimesh.util.concatenate(build_meshes()[1])


def prop_center(name):
    """물체 중심의 정답 좌표 (평가용)."""
    _, (x, y), z0, _, _, size = PROPS[name]
    return np.array([x, y, z0 + size[2] / 2])


def floor_z(x, y):
    """그 자리의 대략적인 바닥 높이 (계단·잔해는 무시). 로봇을 임의 위치에 놓을 때 쓴다."""
    if x >= PLAT_X0 and y <= PLAT_Y1:
        return PLAT_Z
    return CURB_H if x > 0 else 0.0


def height_map(res=0.05):
    """정답 높이 지도 (위에서 아래로 레이캐스트). 평가·분석용."""
    mesh = trimesh.util.concatenate(sum(build_meshes(), []))
    xs = np.arange(-HALF + res / 2, HALF, res)
    gx, gy = np.meshgrid(xs, xs, indexing="ij")
    origins = np.stack([gx.ravel(), gy.ravel(), np.full(gx.size, 10.0)], axis=1)
    dirs = np.tile([0.0, 0.0, -1.0], (gx.size, 1))
    loc, ray_idx, _ = mesh.ray.intersects_location(origins, dirs, multiple_hits=False)
    hm = np.full(gx.size, np.nan)
    hm[ray_idx] = loc[:, 2]
    return hm.reshape(gx.shape)


# ---- Isaac Lab 지형 생성기용 함수 -------------------------------------------
def terrain_fn(difficulty, cfg):
    """SubTerrain 함수. 생성기는 [0, size] 좌표를 기대하므로 +HALF 평행이동."""
    meshes = build_meshes()[0]
    for mesh in meshes:
        mesh.apply_translation((HALF, HALF, 0.0))
    return meshes, np.array([START[0] + HALF, START[1] + HALF, 0.0])


if __name__ == "__main__":
    import sys

    hm = height_map(0.1)
    cell = lambda x, y: hm[int((x + HALF) / 0.1), int((y + HALF) / 0.1)]
    assert abs(cell(-8.5, -8.0)) < 1e-6, "출발지는 평지"
    assert abs(cell(5.0, 0.0) - CURB_H) < 1e-6, "동쪽은 턱 높이"
    assert abs(cell(8.0, -6.0) - PLAT_Z) < 1e-6, "2층 높이"
    assert abs(cell(*PROPS[TARGET][1]) - PLAT_Z) < 1e-6, "가방은 2층 바닥 위"
    for i, (x, y) in enumerate(WAYPOINTS):  # 경유점이 벽 속에 있지 않은지
        assert cell(x, y) < PLAT_Z + 0.01 and (cell(x, y) < 0.3 or cell(x, y) > PLAT_Z - 0.01), f"경유점 {i} 가 장애물 위"
    print(f"OK  2층 높이 {PLAT_Z:.2f} m, 계단 {N_STEPS}단 x {STEP_RISE} m, 플랫폼 x >= {PLAT_X0:.2f}")
    if len(sys.argv) > 1:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        plt.figure(figsize=(8, 8))
        plt.imshow(np.clip(hm, 0, 2.2).T, origin="lower", extent=[-HALF, HALF, -HALF, HALF], cmap="viridis")
        wp = np.array([START[:2]] + WAYPOINTS)
        plt.plot(wp[:, 0], wp[:, 1], "w.-", lw=1)
        for n, p in PROPS.items():
            plt.plot(*p[1], "o", color="r" if n == TARGET else "w"); plt.annotate(n, p[1], color="w", fontsize=7)
        plt.colorbar(label="height [m]"); plt.savefig(sys.argv[1], dpi=110)
        print("saved", sys.argv[1])
