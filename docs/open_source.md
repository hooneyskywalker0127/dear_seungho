# 사용한 오픈소스와 체크포인트 기록

새로 가져다 쓰는 것이 생기면 **쓰기 시작한 시점에** 여기에 한 줄 추가한다.
"상태"는 사용 중 / 예정 / 참고만 중 하나. 예정·참고 항목의 주소와 버전은 실제로 쓰기 시작할 때 확인해서 채운다.

## 체크포인트 (학습된 모델)

| 파일 | 무엇 | 출처 | 받은 날 | 상태 |
|---|---|---|---|---|
| `sim/policy/go2_rough.pt` (6.9MB, sha256 앞 16자리 `f2aa77bf0349c10e`) | Go2 험지 보행 정책. Isaac Lab 과제 `Isaac-Velocity-Rough-Unitree-Go2-v0`를 RSL-RL PPO로 학습한 공식 배포본. 입력: 몸통 속도·중력 방향·속도 명령·관절 상태·직전 행동·주변 높이 스캔. 출력: 12개 관절 목표 각도 | NVIDIA Isaac Lab 공식 배포. `https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/IsaacLab/PretrainedCheckpoints/rsl_rl/Isaac-Velocity-Rough-Unitree-Go2-v0/checkpoint.pt` | 2026-12-08 | 비교용으로 보관 (실제 실행에는 아래 v2를 쓴다) |
| `sim/policy/go2_rough_v2.pt` (6.9MB, sha256 앞 16자리 `38e367b0202b6c43`) | 이전 기본 Go2 보행 정책 (지금은 비교용, 13회 반복 측정에 쓴 것). 위와 같은 과제를 이 PC에서 직접 학습했다. 공개본이 10cm 턱에서 들쭉날쭉하고 계단 내리막에서 굴러서 다시 학습한 것. 2단계: ① 박스 지형 최대 높이만 0.10 → 0.18m로 올려 1700회차 ② 거기서 이어서 계단(오르기·내려가기) 비중을 20%+20% → 35%+35%로 높여 2050회차까지. 그 밖의 보상·관측·네트워크는 Isaac Lab 기본 그대로, 4096개 환경 | 직접 학습. 명령은 아래 "재학습" | 2026-12-09 | 비교용으로 보관 |
| `sim/policy/go2_rough_v3.pt` (6.9MB, sha256 앞 16자리 `1400956d3b85ff56`) | **실제로 쓰는 Go2 보행 정책 (기본값, 2026-12-10부터).** v2에서 이어서 같은 계단 위주 설정으로 2600회차까지 더 학습한 것. 계단 내리막만 잰 시험에서 16번 중 16번 무낙상(v2는 13번). 20회 반복 측정(`docs/results/runs_v3.md`)에 쓴 것. v2로 돌리려면 `scripts/sim.sh --policy sim/policy/go2_rough_v2.pt` | 직접 학습 (v2 재학습 2단계를 2600회차까지 연장) | 2026-12-09 | 사용 중 (기본값) |
| `sim/policy/anymal_d_rough.pt` (6.9MB) | ANYmal-D 험지 보행 정책 (이종 협업의 두 번째 로봇). Isaac Lab 과제 `Isaac-Velocity-Rough-Anymal-D-v0`의 공식 배포본을 그대로 쓴다 | NVIDIA Isaac Lab 공식 배포. 주소는 Go2 공개본과 같은 폴더의 `Isaac-Velocity-Rough-Anymal-D-v0/checkpoint.pt` | 2026-12-09 | 사용 중 |
| `yolov8s-worldv2.pt` (`data/weights/`, 레포 밖) | YOLO-World v2 small. 문장으로 지정한 물체를 찾는 오픈 어휘 검출기 | Ultralytics가 첫 실행 때 자동으로 내려받음 | 2026-12-09 | 사용 중 |
| CLIP 텍스트 인코더 (ViT-B/32) | YOLO-World가 문장을 벡터로 바꿀 때 사용 | `ultralytics/CLIP` 패키지가 자동으로 내려받음 | 2026-12-09 | 사용 중 |

재학습 (Go2):

```bash
cd <레포>   # 로그가 logs/ 아래에 쌓인다
PY=${ISAACLAB_ENV:-~/miniconda3/envs/env_isaaclab}/bin/python   # Isaac Lab conda 환경
TRAIN=${ISAACLAB_DIR:-~/IsaacLab}/scripts/reinforcement_learning/rsl_rl/train.py   # Isaac Lab 소스를 받은 폴더
T=env.scene.terrain.terrain_generator.sub_terrains
# 1단계: 박스 높이만 올려 1700회차 (RTX 5080에서 약 1시간 40분)
$PY $TRAIN --task Isaac-Velocity-Rough-Unitree-Go2-v0 --headless --num_envs 4096 --max_iterations 1700 \
  "$T.boxes.grid_height_range=[0.025,0.18]"
# 2단계: 1단계 결과에서 이어서 계단 비중을 높여 2050회차까지 (약 20분)
$PY $TRAIN --task Isaac-Velocity-Rough-Unitree-Go2-v0 --headless --num_envs 4096 --max_iterations 350 \
  --resume --load_run <1단계 폴더 이름> --checkpoint model_1700.pt \
  "$T.boxes.grid_height_range=[0.025,0.18]" "$T.pyramid_stairs.proportion=0.35" "$T.pyramid_stairs_inv.proportion=0.35" \
  "$T.boxes.proportion=0.15" "$T.random_rough.proportion=0.05" "$T.hf_pyramid_slope.proportion=0.05" "$T.hf_pyramid_slope_inv.proportion=0.05"
# 결과: logs/rsl_rl/unitree_go2_rough/<날짜>/model_<회차>.pt  ->  sim/policy/go2_rough_v2.pt 로 복사
```

공개본을 다시 받는 법:

```bash
curl -f -o sim/policy/go2_rough.pt \
  https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/IsaacLab/PretrainedCheckpoints/rsl_rl/Isaac-Velocity-Rough-Unitree-Go2-v0/checkpoint.pt
```

## 오픈소스

| 이름 | 역할 | 주소 | 버전 | 라이선스 | 상태 |
|---|---|---|---|---|---|
| Isaac Sim | 물리·렌더링 시뮬레이터, 내장 ROS2 브리지(rclpy) | https://github.com/isaac-sim/IsaacSim | 5.1.0 (pip) | Apache-2.0 (일부 구성요소는 NVIDIA 라이선스) | 사용 중 |
| Isaac Lab | 로봇 학습 프레임워크. Go2 자산, 험지 보행 환경 설정, 레이캐스터(LiDAR 대용)·카메라·IMU 센서 | https://github.com/isaac-sim/IsaacLab | 2.3.2 | BSD-3-Clause | 사용 중 |
| RSL-RL | PPO 구현. 체크포인트를 불러와 추론하는 데 사용 | https://github.com/leggedrobotics/rsl_rl | 3.1.2 | BSD-3-Clause | 사용 중 |
| trimesh | 맵(창고) 메시 생성 | https://github.com/mikedh/trimesh | env_isaaclab에 설치된 버전 | MIT | 사용 중 |
| ROS 2 Jazzy | 노드 간 통신 | https://docs.ros.org/en/jazzy | Jazzy | Apache-2.0 | 사용 중 |
| Nav2 | 경로 계획(NavFn) · 추종(MPPI) · 복구 동작 | https://github.com/ros-navigation/navigation2 | Jazzy apt | Apache-2.0 등 | 사용 중 |
| robot_localization | EKF. 다리 오도메트리 속도와 IMU 융합 (`config/ekf.yaml`) | https://github.com/cra-ros-pkg/robot_localization | Jazzy apt | BSD-3-Clause | 사용 중 |
| FAST-LIO2 | LiDAR-관성 SLAM | https://github.com/hku-mars/FAST_LIO (ROS2 브랜치) | 커밋 `cc3c9e8` + 우리 패치(`ros2_ws/patches/fast_lio_no_livox_jazzy.patch`: Livox 의존성 제거, Jazzy 빌드, 시작 시 중력 정렬 옵션) | GPL-2.0 | 사용 중. `scripts/fetch_third_party.sh`로 받는다 |
| KISS-ICP | LiDAR만 쓰는 SLAM. FAST-LIO2와의 비교 기준 (`scripts/slam_compare.py`) | https://github.com/PRBonn/kiss-icp | 1.3.0 (pip) | MIT | 비교 실험에 사용 |
| YOLO-World (Ultralytics 구현) | 문장으로 지정하는 물체 검출 | https://github.com/ultralytics/ultralytics , 원 논문 구현 https://github.com/AILab-CVC/YOLO-World | ultralytics 8.4.230, torch 2.15 (cu13) | AGPL-3.0 | 사용 중 (별도 venv) |
| evo | 궤적 오차(ATE) 평가. 우리 스크립트 `scripts/eval_ate.py` 결과와 교차 확인용 | https://github.com/MichaelGrupp/evo | pip 최신 (`data/venv_evo`) | GPL-3.0 | 교차 확인에 사용 |
| isaac-go2-ros2 | Isaac Lab Go2를 ROS2에 잇는 구조의 선례 | https://github.com/Zhefan-Xu/isaac-go2-ros2 | — | 확인 필요 | 참고만 (코드 복사 없음) |
| go2_omniverse | 위와 같음 | https://github.com/abizovnuralem/go2_omniverse | — | 확인 필요 | 참고만 (코드 복사 없음) |
| elevation_mapping_cupy | 높이 지도·주행 가능성 분석의 선례 | https://github.com/leggedrobotics/elevation_mapping_cupy | — | MIT | 참고만 |
| m-explore-ros2 | 프런티어 탐사의 선례 | https://github.com/robo-friends/m-explore-ros2 | — | BSD | 참고만 |
| TARE / FAR planner | 대규모 탐사 계획 (CMU) | https://github.com/caochao39/tare_planner | — | 확인 필요 | 참고만 |
| unitree_rl_lab | Unitree 공식 Isaac Lab 학습 코드 (재학습 시 참고) | https://github.com/unitreerobotics/unitree_rl_lab | — | 확인 필요 | 참고만 |

주의: FAST-LIO2, Ultralytics, evo는 GPL/AGPL이다. 이 레포에 코드를 복사해 넣지 않는다. 받아서 실행만 하고, FAST-LIO2에 필요한 수정은 패치 파일로만 둔다.

## 자산

| 무엇 | 출처 | 상태 |
|---|---|---|
| Go2 로봇 모델(USD) | Isaac Lab `UNITREE_GO2_CFG` (NVIDIA Nucleus에서 자동 다운로드) | 사용 중 |
| ANYmal-D 로봇 모델(USD) | Isaac Lab `ANYMAL_D_CFG` (ANYbotics, Nucleus에서 자동 다운로드) | 사용 중 (협업) |
| 바닥 재질, 하늘 조명 | Isaac Lab 기본 설정 (Nucleus) | 사용 중 |
| 창고 맵 (바닥, 벽, 턱, 잔해, 계단, 2층) | 직접 생성 (`sim/warehouse.py`) | 사용 중 |
| 빨간 응급 가방 (목표) | Isaac 자산 `Isaac/Environments/Hospital/Props/SM_MedicalBag_01a.usd` | 사용 중 |
| 소화기, 라바콘, 플라스틱 통, 종이 상자, 팔레트 | Isaac 자산 `Isaac/Environments/Simple_Warehouse/Props/` (`SM_FireExtinguisher_02`, `S_TrafficCone`, `SM_BarelPlastic_A_01`, `SM_CardBoxA_01`, `SM_PaletteA_01`) | 사용 중 |
| 서류가방, 휴대용 상자 | Isaac 자산 `Isaac/Environments/Office/Props/` (`SM_Briefcase`, `SM_BoxPortableA`) | 사용 중 |

Isaac 자산 루트는 `https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/` 이고 실행할 때 자동으로 내려받는다.
