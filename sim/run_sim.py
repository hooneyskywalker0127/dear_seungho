"""창고 맵 + Go2 + 험지 보행 정책 + 센서 + ROS2.

실행은 scripts/sim.sh 로 (환경변수 설정 포함):
    scripts/sim.sh                       # 창 띄우고 /cmd_vel 대기
    scripts/sim.sh --headless            # 화면 없이
    scripts/sim.sh --headless --selftest --out <폴더>
        정답 위치로 경유점을 따라 걸어 턱·잔해·계단을 넘는지 확인 (M1 점검)
"""

import argparse
import os
import sys

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--selftest", action="store_true", help="정답 위치로 경유점 주행 후 종료")
parser.add_argument("--out", default=None, help="selftest 카메라 사진 저장 폴더")
parser.add_argument("--start-wp", type=int, default=0, help="selftest를 이 경유점부터 (직전 경유점에서 출발)")
parser.add_argument("--speed", type=float, default=0.5, help="selftest 전진 속도 [m/s]")
parser.add_argument("--snapshot", default=None, help="맵 전체 사진 2장(<값>_top.png, <값>_oblique.png)을 저장하고 종료")
parser.add_argument("--robot", default="go2", choices=["go2", "anymal_d"], help="로봇 기종")
parser.add_argument("--second", default=None, choices=["go2", "anymal_d"], help="같은 장면에 넣을 두 번째 로봇 기종 (토픽 /b/...)")
parser.add_argument("--policy", default=None, help="보행 정책 체크포인트 (.pt). 기본: 기종별 기본값")
parser.add_argument("--descend", action="store_true", help="selftest를 2층에서 시작해 계단을 내려오는 경로로")
parser.add_argument("--jitter", action="store_true", help="selftest 명령에 흔들림을 섞는다 (Nav2 제어기의 들쭉날쭉한 명령 흉내)")
parser.add_argument("--collapse-at", type=float, default=None, help="시험용: 이 시각[초]에 다리를 접어 일부러 주저앉힌다 (복구 동작 점검)")
parser.add_argument("--seed", type=int, default=None, help="난수 시드 (정책 관측 잡음, IMU 잡음). 반복 측정에서 실행마다 바꾼다")
parser.add_argument("--route", default=None, help='selftest 경로를 직접 준다: "x,y;x,y;..." (첫 점에서 둘째 점을 보고 출발)')
parser.add_argument("--occlude", type=float, default=None, help="인지 시험용: 가방 앞(남쪽)에 가방 폭의 이 비율(0~1)을 가리는 판을 세운다")
parser.add_argument("--slick", type=float, default=None, help="돌발 상황: 1층 통로에 마찰계수가 이 값인 미끄러운 바닥(쏟아진 기름)을 깐다")
parser.add_argument("--shutter", action="store_true", help="돌발 상황: 로봇이 홀에 들어서면 계단으로 가는 길에 셔터가 내려오고, 2층에 올라가 있는 동안 다시 열린다")
parser.add_argument("--no-ros", action="store_true")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
args.enable_cameras = True
app = AppLauncher(args).app

# ---- 여기부터 Isaac 모듈 ----------------------------------------------------
import numpy as np
import torch
from rsl_rl.runners import OnPolicyRunner

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.sensors import CameraCfg, ImuCfg, MultiMeshRayCasterCfg, patterns
from isaaclab.terrains import SubTerrainBaseCfg, TerrainGeneratorCfg
from isaaclab.terrains.utils import create_prim_from_mesh
from isaaclab.sim.utils.stage import get_current_stage
from isaaclab.utils import configclass
from isaaclab.utils.assets import NUCLEUS_ASSET_ROOT_DIR
from pxr import UsdPhysics
from isaaclab.utils.math import quat_apply_inverse
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
from isaaclab_tasks.manager_based.locomotion.velocity.config.anymal_d.agents.rsl_rl_ppo_cfg import AnymalDRoughPPORunnerCfg
from isaaclab_tasks.manager_based.locomotion.velocity.config.anymal_d.rough_env_cfg import AnymalDRoughEnvCfg_PLAY
from isaaclab_tasks.manager_based.locomotion.velocity.config.go2.agents.rsl_rl_ppo_cfg import UnitreeGo2RoughPPORunnerCfg
from isaaclab_tasks.manager_based.locomotion.velocity.config.go2.rough_env_cfg import UnitreeGo2RoughEnvCfg_PLAY

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import warehouse  # noqa: E402
from second_robot import SecondRobot, add_to_scene as add_second  # noqa: E402

# ---- 센서 배치 (base_link 기준). ROS 쪽 설정과 반드시 일치해야 한다 ----------
# 기종별 설정: 환경·정책 설정 클래스, 기본 체크포인트, 센서 위치(base 기준)
ROBOTS = {
    "go2": dict(env=UnitreeGo2RoughEnvCfg_PLAY, agent=UnitreeGo2RoughPPORunnerCfg, policy="go2_rough_v3.pt",
                lidar=(0.20, 0.0, 0.12), cam=(0.33, 0.0, 0.08), scale=0.25, height=0.40),
    "anymal_d": dict(env=AnymalDRoughEnvCfg_PLAY, agent=AnymalDRoughPPORunnerCfg, policy="anymal_d_rough.pt",
                     lidar=(0.25, 0.0, 0.22), cam=(0.50, 0.0, 0.10), scale=0.5, height=0.62),
}
ROBOT = ROBOTS[args.robot]
ROBOT_B = ROBOTS[args.second] if args.second else None
SECOND_OFFSET = (-1.3, 0.0)  # 두 번째 로봇의 출발 위치 (첫 로봇 출발점 기준 x, y). 첫 로봇 바로 뒤
LIDAR_POS = ROBOT["lidar"]
# Ouster OS0-64 급: 64채널, 수직 ±45도, 수평 512칸, 10Hz
LIDAR_CHANNELS, LIDAR_VFOV, LIDAR_HRES = 64, (-45.0, 45.0), 360.0 / 512
CAM_POS = ROBOT["cam"]
CAM_QUAT_WXYZ = (0.5, -0.5, 0.5, -0.5)  # 광축(z)이 몸통 +x를 향함 (ROS 광학 좌표계)
CAM_W, CAM_H = 640, 480
SENSOR_EVERY = 5      # 제어 50Hz 중 몇 스텝마다 LiDAR·카메라 발행 (5 -> 10Hz)
MAX_LIN, MAX_ANG = 1.0, 1.0  # 정책이 학습된 명령 범위
DOWNHILL_SPEED = 0.30        # 내리막에서의 전진 속도 상한 (정책이 걷는 최소 속도보다는 확실히 커야 한다)
CROUCH_HEIGHT = 0.20         # 몸통 높이(발밑 바닥 기준)가 이보다 낮으면 주저앉은 것. 정상 보행 0.33~0.40, 기본 자세 0.28
DOWNHILL_DROP = 0.12         # 앞쪽 바닥이 발밑보다 이만큼 낮으면 내리막. 계단은 약 0.2, 잔해는 0.07 이하
MIN_WALK = 0.25              # 이보다 작은 전진 명령은 이 값으로 올린다 (정책의 불감대 보정)


@configclass
class WarehouseTerrainCfg(SubTerrainBaseCfg):
    function = warehouse.terrain_fn


ROUTE = [tuple(float(v) for v in p.split(",")) for p in args.route.split(";")] if args.route else None
BAG_XY = warehouse.PROPS["red_bag"][1]
BAG_W = warehouse.PROPS["red_bag"][5][1]   # 남쪽에서 본 가방의 폭 (가방이 90도 돌아가 있어 y 치수가 x 방향)
SLICK_BOX = (6.6, 9.9, -0.5, 1.5)          # 미끄러운 바닥 x0, x1, y0, y1: 북동 구역에서 홀로 나오는 통로 전체 폭
# 셔터: 홀에서 계단으로 가는 지름길(2층 플랫폼 모서리 옆)을 x 1.9~5.1 구간에서 막는다. 서쪽 0.1~1.9 는 열려 있어 돌아갈 수 있다
SHUTTER_POS = (3.5, -3.0)
SHUTTER_SIZE = (3.2, 0.15, 1.2)
# 정적 메시: prim 경로 -> (trimesh, 색, 마찰계수 또는 None=기본)
MESHES = {"/World/walls": (warehouse.walls_mesh, (0.55, 0.57, 0.62), None)}
OCCLUDER = None
if args.occlude:  # 가방 서쪽 끝에서부터 폭의 일정 비율을 가린다. 가방(높이 0.42)보다 높아 세로로는 전부 가린다
    x0 = BAG_XY[0] - BAG_W / 2
    OCCLUDER = (x0 - 0.3, x0 + args.occlude * BAG_W, BAG_XY[1] - 0.68, BAG_XY[1] - 0.63, warehouse.PLAT_Z, warehouse.PLAT_Z + 0.7)
    MESHES["/World/props/occluder"] = (lambda: warehouse._box(*OCCLUDER), (0.45, 0.45, 0.5), None)
if args.slick:   # 4 mm 판: LiDAR·높이 스캔에는 안 보인다 (실제 기름도 LiDAR에 안 보인다)
    MESHES["/World/slick"] = (lambda: warehouse._box(*SLICK_BOX, warehouse.CURB_H, warehouse.CURB_H + 0.004), (0.05, 0.08, 0.2), args.slick)


def _spawn_mesh(prim_path, cfg, translation=None, orientation=None, **kwargs):
    mesh_fn, color, friction = MESHES[prim_path]
    mat = sim_utils.RigidBodyMaterialCfg() if friction is None else sim_utils.RigidBodyMaterialCfg(
        static_friction=friction, dynamic_friction=friction, friction_combine_mode="min")
    create_prim_from_mesh(prim_path, mesh_fn(), physics_material=mat,
                          visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=color, roughness=0.8 if friction is None else 0.1))
    return get_current_stage().GetPrimAtPath(prim_path)


@configclass
class MeshSpawnCfg(sim_utils.SpawnerCfg):
    func = _spawn_mesh


def _spawn_prop(prim_path, cfg, translation=None, orientation=None, **kwargs):
    prim = sim_utils.spawn_from_usd(prim_path, cfg, translation=translation, orientation=orientation)
    UsdPhysics.CollisionAPI.Apply(prim)  # 하위 메시 전체가 정적 충돌체가 된다
    return prim


@configclass
class PropSpawnCfg(sim_utils.UsdFileCfg):
    func = _spawn_prop


def make_env_cfg():
    cfg = ROBOT["env"]()
    if args.seed is not None:
        cfg.seed = args.seed
    cfg.scene.num_envs = 1
    cfg.episode_length_s = 1.0e7
    cfg.curriculum.terrain_levels = None
    cfg.scene.terrain.visual_material = sim_utils.PreviewSurfaceCfg(diffuse_color=(0.22, 0.24, 0.27), roughness=0.9)
    cfg.scene.terrain.terrain_generator = TerrainGeneratorCfg(
        size=(2 * warehouse.HALF, 2 * warehouse.HALF), num_rows=1, num_cols=1, border_width=0.0,
        curriculum=False, sub_terrains={"warehouse": WarehouseTerrainCfg()},
    )
    # 속도 명령은 무작위가 아니라 밖에서 넣는다
    c = cfg.commands.base_velocity
    c.heading_command, c.rel_heading_envs, c.rel_standing_envs, c.debug_vis = False, 0.0, 0.0, False
    c.resampling_time_range = (1.0e9, 1.0e9)
    c.ranges.lin_vel_x = c.ranges.lin_vel_y = c.ranges.ang_vel_z = (0.0, 0.0)
    # 고정 위치 출발, 무작위화·자동 리셋 끔 (넘어짐은 직접 센다)
    sx, sy = warehouse.WAYPOINTS[args.start_wp - 1] if args.start_wp else warehouse.START[:2]
    syaw = warehouse.START[2]
    if args.descend:
        sx, sy, syaw = 8.0, warehouse.STAIR_YC, np.pi
    if ROUTE:
        (sx, sy), syaw = ROUTE[0], float(np.arctan2(ROUTE[1][1] - ROUTE[0][1], ROUTE[1][0] - ROUTE[0][0]))
    dx, dy = sx - warehouse.START[0], sy - warehouse.START[1]
    dz = warehouse.floor_z(sx, sy)
    cfg.events.reset_base.params["pose_range"] = {"x": (dx, dx), "y": (dy, dy), "z": (dz, dz), "yaw": (syaw, syaw)}
    cfg.events.add_base_mass = None
    cfg.terminations.base_contact = None
    # 센서 잡음을 학습 때처럼 켠다. 끄면 로봇이 턱에 걸렸을 때 "같은 관측 -> 같은 행동"의 정지 평형에 갇힌다.
    cfg.observations.policy.enable_corruption = True

    # 벽·선반: 밟는 면(/World/ground)과 분리. 높이 스캔에는 안 잡히고 충돌·LiDAR에는 잡힌다
    for i, path in enumerate(MESHES):
        setattr(cfg.scene, f"mesh{i}", AssetBaseCfg(prim_path=path, spawn=MeshSpawnCfg()))
    lidar_targets = ["/World/ground", "/World/walls", MultiMeshRayCasterCfg.RaycastTargetCfg(prim_expr="/World/props/.*")]
    if args.shutter:  # 움직이는 장애물: 물리 엔진이 위치를 정하는 강체(외력 안 받음). 처음에는 바닥 아래에 숨겨 둔다
        cfg.scene.shutter = RigidObjectCfg(
            prim_path="/World/shutter", init_state=RigidObjectCfg.InitialStateCfg(pos=(*SHUTTER_POS, -3.0)),
            spawn=sim_utils.MeshCuboidCfg(size=SHUTTER_SIZE, rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=True),
                                          collision_props=sim_utils.CollisionPropertiesCfg(),
                                          visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.8, 0.6, 0.1))))
        lidar_targets.append(MultiMeshRayCasterCfg.RaycastTargetCfg(prim_expr="/World/shutter", track_mesh_transforms=True))
    # 물체들: Isaac 실물 에셋 (정적 충돌체)
    for name, (usd, (x, y), z0, yaw, dz, _) in warehouse.PROPS.items():
        h = np.radians(yaw) / 2
        setattr(cfg.scene, name, AssetBaseCfg(
            prim_path=f"/World/props/{name}", spawn=PropSpawnCfg(usd_path=f"{NUCLEUS_ASSET_ROOT_DIR}/{usd}"),
            init_state=AssetBaseCfg.InitialStateCfg(pos=(x, y, z0 + dz), rot=(np.cos(h), 0.0, 0.0, np.sin(h)))))

    # 센서
    cfg.scene.lidar = MultiMeshRayCasterCfg(
        prim_path="{ENV_REGEX_NS}/Robot/base",
        offset=MultiMeshRayCasterCfg.OffsetCfg(pos=LIDAR_POS),
        ray_alignment="base", max_distance=30.0, update_period=0.02 * SENSOR_EVERY,
        pattern_cfg=patterns.LidarPatternCfg(
            channels=LIDAR_CHANNELS, vertical_fov_range=LIDAR_VFOV,
            horizontal_fov_range=(0.0, 360.0), horizontal_res=LIDAR_HRES),
        mesh_prim_paths=lidar_targets,
    )
    cfg.scene.front_cam = CameraCfg(
        prim_path="{ENV_REGEX_NS}/Robot/base/front_cam", update_period=0.02 * SENSOR_EVERY,
        width=CAM_W, height=CAM_H, data_types=["rgb"],
        spawn=sim_utils.PinholeCameraCfg(focal_length=12.0, horizontal_aperture=20.955, clipping_range=(0.1, 60.0)),
        offset=CameraCfg.OffsetCfg(pos=CAM_POS, rot=CAM_QUAT_WXYZ, convention="ros"),
    )
    # 뒤에서 따라가는 촬영용 카메라 (디버그·데모 영상. 자율주행에는 쓰지 않는다)
    cfg.scene.chase_cam = CameraCfg(
        prim_path="/World/chase_cam", update_period=0.0, width=960, height=540, data_types=["rgb"],
        spawn=sim_utils.PinholeCameraCfg(focal_length=14.0, horizontal_aperture=20.955, clipping_range=(0.1, 60.0)),
    )  # 위치는 매 틱 로봇 뒤쪽 위로 옮긴다 (몸의 흔들림·기울기를 따라가지 않게 월드에 둔다)
    if args.snapshot:
        cfg.scene.overview_cam = CameraCfg(
            prim_path="/World/overview_cam", update_period=0.0, width=1920, height=1080, data_types=["rgb"],
            spawn=sim_utils.PinholeCameraCfg(focal_length=15.0, horizontal_aperture=20.955, clipping_range=(0.1, 200.0)))
    cfg.scene.imu = ImuCfg(prim_path="{ENV_REGEX_NS}/Robot/base")
    if ROBOT_B:
        # 장면에 그냥 놓이는 물체의 위치는 월드 좌표다 (첫 로봇만 리셋 이벤트로 지형 원점 기준에 놓인다)
        spawn_b = (warehouse.START[0] + SECOND_OFFSET[0], warehouse.START[1] + SECOND_OFFSET[1], ROBOT_B["height"])
        add_second(cfg, ROBOT_B["env"]().scene.robot, spawn_b, ROBOT_B["lidar"],
                   cfg.scene.lidar.pattern_cfg, 0.02 * SENSOR_EVERY)
    return cfg


class StuckRecovery:
    """보행 제어기 쪽의 걸림 복구. 전진 명령을 받고도 몸이 안 나아가면(턱·계단 모서리에 발이 걸림)
    잠깐 물러났다가 조금 더 힘 있게 다시 든다. 판단에는 정책도 쓰는 몸통 속도만 쓴다."""

    WINDOW, BACK_TIME, PUSH_TIME = 2.5, 1.0, 2.5   # [초]

    def __init__(self, dt):
        self.dt, self.slow_for, self.phase, self.phase_t, self.count = dt, 0.0, "walk", 0.0, 0

    def __call__(self, cmd, forward_speed):
        self.phase_t += self.dt
        if self.phase == "back":
            if self.phase_t >= self.BACK_TIME:
                self.phase, self.phase_t = "push", 0.0
            return np.array([-0.4, 0.0, 0.0])
        if self.phase == "push":
            if self.phase_t >= self.PUSH_TIME:
                self.phase, self.slow_for = "walk", 0.0
            return np.array([max(cmd[0], 0.6), cmd[1], cmd[2]]) if cmd[0] > 0.1 else cmd
        # walk: 전진 명령인데 속도가 안 나는 시간이 쌓이면 복구 시작
        self.slow_for = self.slow_for + self.dt if (cmd[0] > 0.2 and forward_speed < 0.08) else 0.0
        if self.slow_for >= self.WINDOW:
            self.phase, self.phase_t, self.count = "back", 0.0, self.count + 1
            print(f"[sim] 걸림 복구 #{self.count}: 물러났다가 재시도", flush=True)
        return cmd


def drop_ahead(scanner, data):
    """발밑 높이 스캔에서 (발밑 바닥 높이) - (앞쪽 0.3~0.8 m 바닥 높이) [m]. 양수면 앞이 낮다 = 내리막."""
    hits = scanner.data.ray_hits_w[0]
    ok = torch.isfinite(hits).all(dim=1)
    q = data.root_quat_w[0]
    yaw = torch.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
    d = hits[:, :2] - data.root_pos_w[0, :2]
    fwd = d[:, 0] * torch.cos(yaw) + d[:, 1] * torch.sin(yaw)   # 몸 앞쪽으로의 거리
    lat = -d[:, 0] * torch.sin(yaw) + d[:, 1] * torch.cos(yaw)
    under = ok & (fwd.abs() < 0.2) & (lat.abs() < 0.3)
    front = ok & (fwd > 0.3) & (fwd < 0.8) & (lat.abs() < 0.3)
    if not under.any() or not front.any():
        return 0.0
    return (hits[under, 2].mean() - hits[front, 2].mean()).item()


class CmdShaper:
    """속도 명령을 보행 정책이 잘 따르는 형태로 다듬는다 (로봇마다 하나씩).
    1. 정책은 약 0.2 m/s 미만의 전진 명령에는 걷지 않는다 -> 작은 명령은 최소 보행 속도로 올린다.
    2. 내리막에서는 천천히·부드럽게 -> 계단을 내려갈 때 속도가 붙거나 몸이 돌면 구른다.
       내리막 판단은 "앞쪽 바닥이 발밑보다 낮은가"로 한다. 몸의 기울기로 판단하면 디딤판 위에서
       몸이 수평이 되는 순간마다 제한이 풀린다 (실제로 그래서 굴렀다).
    3. 평지·오르막에서 걸리면 물러났다가 재시도 (StuckRecovery).
    """

    def __init__(self, dt):
        self.dt, self.unstick, self.slope_cmd, self.downhill_for = dt, StuckRecovery(dt), np.zeros(3), 0.0

    def __call__(self, cmd, data, scanner):
        if MIN_WALK > abs(cmd[0]) > 0.03 and abs(cmd[2]) < 0.3:
            cmd = np.array([np.sign(cmd[0]) * MIN_WALK, cmd[1], cmd[2]])
        gx, gy = data.projected_gravity_b[0, 0].item(), data.projected_gravity_b[0, 1].item()
        tilted_not_up = np.hypot(gx, gy) > 0.17 and gx > -0.1
        if drop_ahead(scanner, data) > DOWNHILL_DROP or tilted_not_up:
            self.downhill_for = 1.5          # 마지막으로 내리막을 본 뒤 1.5초 동안 유지
        self.downhill_for -= self.dt
        downhill = self.downhill_for > 0
        cmd = self.unstick(cmd, data.root_lin_vel_b[0, 0].item())  # 내리막에서도 걸리면 물러났다 재시도 (밀어붙이기는 아래에서 눌린다)
        if downhill:
            cmd = np.array([min(cmd[0], DOWNHILL_SPEED), cmd[1], np.clip(cmd[2], -0.25, 0.25)])
            self.slope_cmd += 0.08 * (cmd - self.slope_cmd)  # 시정수 약 0.25초
            cmd = self.slope_cmd.copy()
        else:
            self.slope_cmd[:] = cmd
        return np.clip(cmd, [-MAX_LIN, -MAX_LIN, -MAX_ANG], [MAX_LIN, MAX_LIN, MAX_ANG])


def lidar_points(lidar, data, lidar_pos, device):
    """레이캐스터의 월드 좌표 충돌점 -> lidar_link 좌표의 점들 (numpy).
    lidar.data.pos_w 는 센서 오프셋이 빠진 몸통 위치이므로, 몸통 좌표로 바꾼 뒤 센서 위치를 뺀다."""
    hits = lidar.data.ray_hits_w[0]
    hits = hits[torch.isfinite(hits).all(dim=1)]
    pts = quat_apply_inverse(data.root_quat_w[0].expand(len(hits), 4), hits - data.root_pos_w[0])
    return (pts - torch.tensor(lidar_pos, device=device)).cpu().numpy()


def waypoint_cmd(pos, yaw, target):
    """selftest용 단순 추종: 목표 쪽으로 돌고, 대략 향하면 전진."""
    err = np.arctan2(target[1] - pos[1], target[0] - pos[0]) - yaw
    err = (err + np.pi) % (2 * np.pi) - np.pi
    return np.array([args.speed if abs(err) < 0.4 else 0.0, 0.0, np.clip(2.0 * err, -MAX_ANG, MAX_ANG)])


def main():
    env = RslRlVecEnvWrapper(ManagerBasedRLEnv(cfg=make_env_cfg()))
    raw = env.unwrapped
    runner = OnPolicyRunner(env, ROBOT["agent"]().to_dict(), log_dir=None, device=raw.device)
    runner.load(args.policy or os.path.join(HERE, "policy", ROBOT["policy"]))
    policy = runner.get_inference_policy(device=raw.device)

    robot, lidar, cam, imu = raw.scene["robot"], raw.scene["lidar"], raw.scene["front_cam"], raw.scene["imu"]
    cmd_term = raw.command_manager.get_term("base_velocity")

    ros = None
    if not args.no_ros:
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("isaacsim.ros2.bridge")
        from ros_bridge import RosBridge

        w, x, y, z = CAM_QUAT_WXYZ
        ros = RosBridge(LIDAR_POS, CAM_POS, (x, y, z, w), LIDAR_VFOV, LIDAR_CHANNELS)
        if args.seed is not None:
            ros.rng = np.random.default_rng(args.seed)
        ros.publish_gt_info({"start": list(warehouse.START), "target": warehouse.TARGET,
                             "props": {n: warehouse.prop_center(n).tolist() for n in warehouse.PROPS},
                             "occluder": OCCLUDER, **({"shutter": SHUTTER_POS} if args.shutter else {})})

    route = ROUTE[1:] if ROUTE else warehouse.WAYPOINTS
    feet = raw.scene["contact_forces"]
    foot_ids = [feet.find_bodies(f"{leg}_foot")[0][0] for leg in ("FL", "FR", "RL", "RR")] if args.robot == "go2" else []
    shutter_state = "open"   # open -> closed -> reopened
    if args.descend:  # 2층 -> 계단 위 -> 계단 아래 -> 1층 홀
        route = [(warehouse.PLAT_X0 + 0.7, warehouse.STAIR_YC), (0.8, warehouse.STAIR_YC), (0.8, -5.0)]
    wp_i, wp_t0, falls, fallen = args.start_wp, 0.0, 0, False
    move_pos, move_t = np.zeros(3), 0.0
    if args.out:
        os.makedirs(args.out, exist_ok=True)

    if args.snapshot:
        raw.scene["overview_cam"].set_world_poses_from_view(
            torch.tensor([[0.0, -9.0, 36.0]], device=raw.device), torch.tensor([[0.0, -0.6, 0.0]], device=raw.device))
    shape = CmdShaper(raw.step_dt)
    second = ros_b = shape_b = None
    fallen_b = follow_b = False
    if args.second:
        second = SecondRobot(raw, os.path.join(HERE, "policy", ROBOT_B["policy"]), ROBOT_B["scale"])
        shape_b = CmdShaper(raw.step_dt)
        if ros:
            ros_b = RosBridge(ROBOT_B["lidar"], ROBOT_B["cam"], (x, y, z, w), LIDAR_VFOV, LIDAR_CHANNELS, ns="b")
    chase_yaw = warehouse.START[2]
    low_for, standup_until, standups = 0.0, -1.0, 0
    obs = env.get_observations()
    step = 0
    while app.is_running():
        t = step * raw.step_dt
        pos = robot.data.root_pos_w[0].cpu().numpy()
        quat = robot.data.root_quat_w[0].cpu().numpy()  # w, x, y, z
        yaw = np.arctan2(2 * (quat[0] * quat[3] + quat[1] * quat[2]), 1 - 2 * (quat[2] ** 2 + quat[3] ** 2))

        if step % SENSOR_EVERY == 0:  # 촬영 카메라: 진행 방향 뒤 2 m, 위 1.3 m 에서 로봇을 본다 (방향은 천천히 따라감)
            cpos, cyaw = pos, yaw
            if second:  # 두 대일 때는 지금 움직이는 쪽을 찍는다 (첫 로봇이 서 있고 두 번째가 걷는 동안은 두 번째)
                db = second.robot.data
                va, vb = robot.data.root_lin_vel_b[0, :2].norm().item(), db.root_lin_vel_b[0, :2].norm().item()
                follow_b = (follow_b and not va > 0.2) or (vb > 0.2 and va < 0.08)
                if follow_b:
                    qb = db.root_quat_w[0].cpu().numpy()
                    cpos = db.root_pos_w[0].cpu().numpy()
                    cyaw = np.arctan2(2 * (qb[0] * qb[3] + qb[1] * qb[2]), 1 - 2 * (qb[2] ** 2 + qb[3] ** 2))
            chase_yaw += 0.15 * ((cyaw - chase_yaw + np.pi) % (2 * np.pi) - np.pi)
            eye = [cpos[0] - 2.2 * np.cos(chase_yaw), cpos[1] - 2.2 * np.sin(chase_yaw), cpos[2] + 1.3]
            raw.scene["chase_cam"].set_world_poses_from_view(
                torch.tensor([eye], device=raw.device, dtype=torch.float),
                torch.tensor([[cpos[0], cpos[1], cpos[2]]], device=raw.device, dtype=torch.float))
        cmd = ros.spin(t) if ros else np.zeros(3)
        if args.selftest:
            target = route[wp_i]
            cmd = waypoint_cmd(pos, yaw, target)
            if args.jitter and cmd[0] > 0:
                cmd = cmd + [0.15 * np.sin(2 * np.pi * t / 1.3) - 0.1, 0.0, 0.5 * np.sin(2 * np.pi * t / 0.9)]
            if args.out and step % 25 == 0:
                import imageio

                imageio.imwrite(os.path.join(args.out, f"chase{step // 25:04d}.jpg"),
                                raw.scene["chase_cam"].data.output["rgb"][0, ..., :3].cpu().numpy())
            if step % 100 == 0:
                print(f"[selftest] t={t:.0f}s pos=({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}) yaw={np.degrees(yaw):.0f} -> wp{wp_i}", flush=True)
            if np.hypot(target[0] - pos[0], target[1] - pos[1]) < 0.35:
                print(f"[selftest] 경유점 {wp_i} {target} 도착  t={t:.1f}s  z={pos[2]:.2f}", flush=True)
                if args.out:
                    import imageio

                    imageio.imwrite(os.path.join(args.out, f"wp{wp_i:02d}.png"), cam.data.output["rgb"][0, ..., :3].cpu().numpy())
                wp_i, wp_t0 = wp_i + 1, t
            if np.hypot(pos[0] - move_pos[0], pos[1] - move_pos[1]) > 0.3:
                move_pos, move_t = pos.copy(), t
            done = wp_i == len(route)
            if done or t - move_t > 30.0:  # 30초간 30cm도 못 가면 막힌 것 (걸림 복구가 몇 번 시도할 시간)
                print(f"[selftest] RESULT {'PASS' if done else 'FAIL'}  도착 {wp_i}/{len(route)}  "
                      f"t={t:.1f}s  넘어짐={falls}  마지막 위치=({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f})", flush=True)
                break

        if args.snapshot and step in (100, 120):  # 100: 탑뷰, 120: 비스듬한 뷰
            import imageio

            ov = raw.scene["overview_cam"]
            shot = ov.data.output["rgb"][0, ..., :3].cpu().numpy().copy()
            path = f"{args.snapshot}_{'top' if step == 100 else 'oblique'}.png"
            imageio.imwrite(path, shot)
            print("[sim] snapshot 저장:", path, flush=True)
            if step == 120:
                break
            ov.set_world_poses_from_view(torch.tensor([[0.0, -23.0, 25.0]], device=raw.device),
                                         torch.tensor([[0.0, -1.5, 0.0]], device=raw.device))

        # 넘어짐 감지 (몸통이 60도 넘게 기울면)
        tipped = robot.data.projected_gravity_b[0, 2].item() > -0.5
        if tipped and not fallen:
            falls += 1
            print(f"[sim] 넘어짐 #{falls}  t={t:.1f}s  위치=({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f})", flush=True)
        fallen = tipped

        if args.shutter:  # 셔터: 로봇이 홀에 들어서면 닫히고, 2층에 올라가 있는 동안 다시 열린다
            close = shutter_state == "open" and pos[0] < 6.0 and -1.5 < pos[1] < 0.5 and pos[0] > 0.5
            reopen = shutter_state == "closed" and pos[2] > warehouse.PLAT_Z + 0.2 and pos[1] > -7.0
            if close or reopen:
                shutter_state = "closed" if close else "reopened"
                z = warehouse.CURB_H + SHUTTER_SIZE[2] / 2 if close else -3.0
                raw.scene["shutter"].write_root_pose_to_sim(
                    torch.tensor([[*SHUTTER_POS, z, 1.0, 0.0, 0.0, 0.0]], device=raw.device))
                print(f"[sim] 셔터 {shutter_state}  t={t:.1f}s  로봇=({pos[0]:.2f}, {pos[1]:.2f})", flush=True)
                if ros:
                    ros.publish_event(f"shutter {shutter_state}")

        cmd = shape(cmd, robot.data, raw.scene["height_scanner"])
        cmd_term.vel_command_b[0] = torch.tensor(cmd, device=raw.device, dtype=torch.float)
        if second:
            second.step(shape_b(ros_b.spin(t) if ros_b else np.zeros(3), second.robot.data, second.scanner))
        # 첫 로봇(Go2)은 명령이 0이어도 정책으로 서 있는다. 조금씩 자리를 벗어나지만, 기본 자세로 옮겨 세우는
        # "정지 모드"는 걷던 자세에서 넘어가는 순간 Go2가 넘어진 적이 있어 쓰지 않는다. 대기 중 제자리 유지는
        # 미션 노드가 한다 (벗어나면 Nav2로 되돌림).
        with torch.inference_mode():
            action = policy(obs)
            # 주저앉음 복구: 넘어지지는 않았는데 배를 깔고 앉아 못 일어나는 경우가 있다 (반복 실행에서 실제로 나왔다).
            # 몸통과 발밑 바닥 사이가 CROUCH_HEIGHT 보다 낮은 상태가 2초 이어지면, 2초 동안 기본 자세를 명령해 일으킨다.
            under = raw.scene["height_scanner"].data.ray_hits_w[0]
            near = (under[:, :2] - robot.data.root_pos_w[0, :2]).norm(dim=1) < 0.25
            clearance = (robot.data.root_pos_w[0, 2] - under[near, 2].mean()).item() if near.any() else 1.0
            # 계단에서는 발밑 바닥이 높게 잡혀 낮아 보이므로, 몸이 수평이고 거의 멈춰 있을 때만 주저앉은 것으로 본다
            g = robot.data.projected_gravity_b[0]
            lying = (clearance < CROUCH_HEIGHT and g[:2].norm().item() < 0.15
                     and robot.data.root_lin_vel_b[0, :2].norm().item() < 0.1)
            low_for = low_for + raw.step_dt if lying else 0.0
            if low_for > 2.0 and standup_until < t:
                standup_until, standups, low_for = t + 2.0, standups + 1, 0.0
                print(f"[sim] 주저앉음 복구 #{standups}: 기본 자세로 일어서기  t={t:.1f}s", flush=True)
            if t < standup_until:
                action = torch.zeros_like(action)  # 행동 0 = 기본 관절 각도
            if args.collapse_at is not None and args.collapse_at <= t < args.collapse_at + 4.0:
                action = torch.tensor([[0.0, 0.0, 0.0, 0.0, 4.0, 4.0, 4.0, 4.0, -6.0, -6.0, -6.0, -6.0]], device=raw.device)
            obs, _, _, _ = env.step(action)
        step += 1

        if ros:
            t = step * raw.step_dt  # 스텝 이후의 상태를 스텝 이후 시각으로 발행
            pos = robot.data.root_pos_w[0].cpu().numpy()
            quat = robot.data.root_quat_w[0].cpu().numpy()
            ros.publish_state(t, pos, quat, robot.data.root_lin_vel_b[0].cpu().numpy(),
                              robot.data.root_ang_vel_b[0].cpu().numpy(),
                              imu.data.ang_vel_b[0].cpu().numpy(), imu.data.lin_acc_b[0].cpu().numpy())
            if foot_ids:  # 다리 오도메트리용: 관절 엔코더와 발 접촉력 (실물 Go2 에도 있는 센서)
                ros.publish_legs(t, robot.data.joint_names, robot.data.joint_pos[0].cpu().numpy(),
                                 robot.data.joint_vel[0].cpu().numpy(),
                                 feet.data.net_forces_w[0, foot_ids].norm(dim=1).cpu().numpy())
            if step % SENSOR_EVERY == 0:
                ros.publish_points(t, lidar_points(lidar, robot.data, LIDAR_POS, raw.device))
                ros.publish_image(t, cam.data.output["rgb"][0, ..., :3].cpu().numpy(),
                                  cam.data.intrinsic_matrices[0].cpu().numpy())
                ros.publish_chase(t, raw.scene["chase_cam"].data.output["rgb"][0, ..., :3].cpu().numpy())

        if ros_b:  # 두 번째 로봇의 상태·LiDAR
            db = second.robot.data
            ros_b.publish_state(t, db.root_pos_w[0].cpu().numpy(), db.root_quat_w[0].cpu().numpy(),
                                db.root_lin_vel_b[0].cpu().numpy(), db.root_ang_vel_b[0].cpu().numpy(),
                                second.imu.data.ang_vel_b[0].cpu().numpy(), second.imu.data.lin_acc_b[0].cpu().numpy())
            if step % SENSOR_EVERY == 0:
                ros_b.publish_points(t, lidar_points(second.lidar, db, ROBOT_B["lidar"], raw.device))
            tipped_b = db.projected_gravity_b[0, 2].item() > -0.5
            if tipped_b and not fallen_b:
                print(f"[sim] 두 번째 로봇 넘어짐  t={t:.1f}s", flush=True)
            fallen_b = tipped_b

    if ros:
        ros.close()
    env.close()


if __name__ == "__main__":
    main()
    app.close()
