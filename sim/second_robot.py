"""같은 장면에 들어가는 두 번째 4족 로봇 (다른 기종).

Isaac Lab의 환경(ManagerBasedRLEnv)은 로봇 한 대의 관측·행동만 관리한다. 두 번째 로봇은
장면에 관절체로만 추가하고, 정책 입력(관측)을 학습 때와 같은 순서로 직접 만들어 정책을 돌린다.

관측 순서 (Isaac Lab 속도 추종 과제와 동일, 235차원):
  몸통 선속도 3, 각속도 3, 중력 방향 3, 속도 명령 3, 관절 각도(기본 자세 대비) 12, 관절 속도 12, 직전 행동 12, 발밑 높이 187
행동: 관절 목표 각도 = 기본 자세 + scale x 출력
"""

import torch

import isaaclab.sim as sim_utils
from isaaclab.sensors import ImuCfg, MultiMeshRayCasterCfg, RayCasterCfg, patterns


def add_to_scene(cfg, robot_cfg, offset, lidar_pos, lidar_pattern, lidar_period):
    """장면 설정에 두 번째 로봇과 그 센서를 추가한다. offset: 월드 좌표의 출발 위치 (x, y, z)."""
    cfg.scene.robot_b = robot_cfg.replace(
        prim_path="{ENV_REGEX_NS}/RobotB",
        init_state=robot_cfg.init_state.replace(pos=tuple(offset)))
    cfg.scene.height_scanner_b = RayCasterCfg(  # 정책용 발밑 높이 (첫 로봇과 같은 격자)
        prim_path="{ENV_REGEX_NS}/RobotB/base", offset=RayCasterCfg.OffsetCfg(pos=(0.0, 0.0, 20.0)),
        ray_alignment="yaw", pattern_cfg=patterns.GridPatternCfg(resolution=0.1, size=[1.6, 1.0]),
        mesh_prim_paths=["/World/ground"], update_period=cfg.decimation * cfg.sim.dt)
    cfg.scene.lidar_b = MultiMeshRayCasterCfg(
        prim_path="{ENV_REGEX_NS}/RobotB/base", offset=MultiMeshRayCasterCfg.OffsetCfg(pos=lidar_pos),
        ray_alignment="base", max_distance=30.0, update_period=lidar_period, pattern_cfg=lidar_pattern,
        mesh_prim_paths=["/World/ground", "/World/walls", MultiMeshRayCasterCfg.RaycastTargetCfg(prim_expr="/World/props/.*")])
    cfg.scene.imu_b = ImuCfg(prim_path="{ENV_REGEX_NS}/RobotB/base")


class SecondRobot:
    def __init__(self, raw_env, checkpoint, action_scale=0.5):
        self.robot, self.scanner = raw_env.scene["robot_b"], raw_env.scene["height_scanner_b"]
        self.lidar, self.imu = raw_env.scene["lidar_b"], raw_env.scene["imu_b"]
        self.device, self.scale = raw_env.device, action_scale
        sd = torch.load(checkpoint, map_location=self.device, weights_only=False)["model_state_dict"]
        layers, i = [], 0
        while f"actor.{i}.weight" in sd:  # 가중치 모양에서 MLP 복원 (ELU 활성)
            w = sd[f"actor.{i}.weight"]
            lin = torch.nn.Linear(w.shape[1], w.shape[0])
            lin.weight.data, lin.bias.data = w, sd[f"actor.{i}.bias"]
            layers += [lin, torch.nn.ELU()]
            i += 2
        self.actor = torch.nn.Sequential(*layers[:-1]).to(self.device).eval()
        self.last_action = torch.zeros(1, self.robot.num_joints, device=self.device)
        self.idle_steps, self.moved_once = 0, False

    @torch.inference_mode()
    def step(self, cmd):
        """cmd: (vx, vy, wz). 환경 스텝 직전에 부른다. 관절 목표를 써 두면 환경이 물리 스텝마다 적용한다."""
        d = self.robot.data
        height = (self.scanner.data.pos_w[:, 2:3] - self.scanner.data.ray_hits_w[..., 2] - 0.5).clip(-1.0, 1.0)
        obs = torch.cat([
            d.root_lin_vel_b, d.root_ang_vel_b, d.projected_gravity_b,
            torch.as_tensor(cmd, device=self.device, dtype=torch.float).view(1, 3),
            d.joint_pos - d.default_joint_pos, d.joint_vel - d.default_joint_vel, self.last_action, height], dim=1)
        obs = obs + 0.01 * torch.randn_like(obs)  # 아주 작은 잡음: 걸렸을 때 같은 관측-같은 행동에 갇히지 않게
        self.last_action = self.actor(obs)
        # 정지 모드: 한 번이라도 움직인 뒤 명령이 0.5초 넘게 0 이면 1초에 걸쳐 기본 자세로 옮겨 가만히 선다
        # (정책은 0 명령에서도 조금씩 걸어 자리를 벗어난다. 시작 직후에는 SLAM 초기화를 방해하지 않게 쓰지 않는다)
        moving = max(abs(float(c)) for c in cmd) >= 0.02
        self.moved_once = self.moved_once or moving
        self.idle_steps = 0 if moving else self.idle_steps + 1
        stand = min(max((self.idle_steps - 25) / 50.0, 0.0), 1.0) if self.moved_once else 0.0
        self.last_action = self.last_action * (1.0 - stand)
        self.robot.set_joint_position_target(d.default_joint_pos + self.scale * self.last_action)
