# plan.md — 구현 계획

`scenario.md`를 구현하기 위한 기술 스택, 참고 오픈소스, 단계별 계획.
진행 상황은 `CLAUDE.md`의 "현재 상태"에 기록한다 (여기는 계획, 거기는 현황).

## 0. 원칙

- **가져다 쓴다.** 보행·SLAM·경로계획·검출은 검증된 오픈소스를 쓰고, 직접 짜는 것은 이들을 잇는 얇은 노드뿐이다.
- **먼저 끝까지 잇고, 그다음 좋게 만든다.** 각 단계는 "허술해도 전체가 도는" 버전을 먼저 만든다.
- **모든 숫자는 시뮬 정답과 비교한다.** 시뮬이라서 로봇의 진짜 위치와 가방의 진짜 위치를 안다. 이것이 성능 검증의 근거다.

## 1. 이 PC의 환경 (2026-12-08 확인)

| 항목 | 값 |
|---|---|
| OS / GPU | Ubuntu 24.04, RTX 5080 16GB, RAM 30GB, 32코어 |
| Isaac | conda `env_isaaclab` (Python 3.11): Isaac Sim 5.1.0 + Isaac Lab 2.3.2 (`~/IsaacLab`) |
| (참고) | `~/IsaacLab3`는 Isaac Lab 3.0/Newton 실험용. **이 프로젝트에선 안 쓴다.** |
| ROS2 | Jazzy (`/opt/ros/jazzy`, Python 3.12). 설치됨: nav2_bringup, slam_toolbox, robot_localization, vision_msgs |
| 디스크 | **루트(/)는 14GB만 남음.** 로그·rosbag·모델·영상은 레포의 `data/`(`DS_DATA`, 처음 만든 PC에서는 `/mnt/data2/dear_seungho/` 로 가는 링크)에 둔다 |

주의: Isaac(Python 3.11)과 ROS2 Jazzy(Python 3.12)는 파이썬 버전이 다르다.
Isaac 프로세스에서는 시스템 ROS를 source 하지 않고 Isaac Sim 내장 ROS2 브리지(`isaacsim.ros2.bridge`, 내장 Jazzy 라이브러리)를 쓴다.
두 프로세스는 DDS 토픽으로만 통신한다.

## 2. 전체 구조

```
[Isaac 프로세스 — env_isaaclab]
  맵 + Go2 + 보행 정책(추론)  <-- /cmd_vel
  센서 발행 --> /points(LiDAR) /image(RGB) /camera_info /imu /tf /clock
  정답 발행 --> /gt/odom (평가 전용, 자율주행 노드는 구독 금지)

[ROS2 프로세스들 — Jazzy]
  SLAM            /points + /imu        --> /odom, map->odom TF, 누적 포인트맵
  지형 분석       누적 포인트           --> 높이 지도 --> 주행 가능 costmap
  Nav2            costmap + 목표        --> /cmd_vel
  탐사            costmap의 미탐사 경계 --> Nav2 목표
  인지·퓨전       /image + /points      --> 3D 물체 후보 (map 좌표)
  미션            상태기계: 탐사 -> 확인 -> 접근 -> 보고 -> 복귀
  평가            /gt/* 와 비교, CSV 기록
```

## 3. 기술 선택과 참고 오픈소스

저장소 주소·버전은 각 단계 착수 시 실제로 확인한다 (아래는 이름과 역할).

| 부품 | 1순위 | 대안(막히면) | 참고 |
|---|---|---|---|
| 시뮬·로봇 | Isaac Lab 2.3.2의 Go2 자산 + `Isaac-Velocity-Rough-Unitree-Go2-v0` 정책 (RSL-RL PPO) | 직접 재학습 (5080에서 1~2시간) | isaac-sim/IsaacLab, unitreerobotics/unitree_rl_lab |
| Isaac↔ROS2 | Isaac Sim 내장 ROS2 브리지 | 프로세스 내 rclpy 직접 발행 | Zhefan-Xu/isaac-go2-ros2, abizovnuralem/go2_omniverse (같은 구조의 선례) |
| LiDAR | Isaac RTX LiDAR (Go2 실물 L1/Mid-360 유사 패턴) | Isaac Lab RayCaster로 포인트 생성 | — |
| SLAM | LiDAR-관성: FAST-LIO2 (ROS2 포트) | KISS-ICP (LiDAR만, 설치 쉬움) | hku-mars/FAST_LIO, PRBonn/kiss-icp, Point-LIO |
| 지형 분석 | 직접 작성한 작은 노드: 높이 격자 → 단차·경사로 비용 계산 | elevation_mapping_cupy | leggedrobotics/elevation_mapping_cupy |
| 경로계획 | Nav2 (설치됨) | — | ros-navigation/navigation2 |
| 탐사 | 프런티어 탐사 (작은 자체 노드 또는 m-explore-ros2) | CMU TARE/FAR planner | robo-friends/m-explore-ros2, caochao39/tare_planner |
| 검출 | 오픈 어휘 검출기 YOLO-World (텍스트 "red bag") | GroundingDINO / HSV 색+형태 | AILab-CVC/YOLO-World, ultralytics |
| 퓨전 | 직접 작성: LiDAR 점을 영상에 투영 → 박스 안 점들의 군집으로 3D 위치 | — | DARPA SubT 팀들의 artifact localization 방식 |
| 미션 | 평범한 파이썬 상태기계 노드 | BehaviorTree.CPP | — |
| 평가 | evo (궤적 오차) + 자체 CSV 스크립트 | — | MichaelGrupp/evo |

핵심 설계 결정:

- **2D slam_toolbox는 쓰지 않는다.** 계단·2층이 있어 3D LiDAR SLAM이 필요하다. 이것이 공고 ②"4족 로봇 SLAM"의 요점이기도 하다 (보행 진동, 피치 변화, 높이 변화).
- **주행 판단은 2.5D 높이 지도로 한다.** 맵에서 1층과 2층이 평면상 겹치지 않으므로 충분하다.
- **4족과 바퀴의 차이는 파라미터 하나다.** 지형 분석 노드의 "넘을 수 있는 단차 높이"를 Go2는 약 20cm, 바퀴 로봇은 약 3cm로 준다. 같은 코드에서 도달 가능 면적이 갈린다. 이것이 "왜 4족인가"의 정량 근거다.
- **자율주행 노드는 정답(/gt/*)을 절대 쓰지 않는다.** 평가 노드만 쓴다.

## 4. 레포 구조 (목표)

```
scenario.md  plan.md  CLAUDE.md  README.md
sim/                 Isaac 쪽 (env_isaaclab으로 실행)
  warehouse.py         맵 생성 (치수는 이 파일 상단 한 곳)
  run_sim.py           맵 + Go2 + 정책 + 센서 + ROS2 브리지
ros2_ws/src/seungho/ ROS2 패키지 하나 (파이썬)
  terrain_node.py      포인트 -> 높이 지도 -> costmap
  explore_node.py      프런티어 탐사
  detect_fuse_node.py  검출 + LiDAR 퓨전
  mission_node.py      상태기계
  eval_node.py         정답 비교, CSV
  launch/ config/
scripts/             실행·반복평가 스크립트
docs/                결과 표, 그림
```

패키지는 하나로 유지한다. 나눌 이유가 생기면 그때 나눈다.

## 5. 단계별 계획

각 단계는 "확인 방법"을 통과해야 끝난 것이다.

| 단계 | 내용 | 확인 방법 |
|---|---|---|
| M0 | 문서 3종 | 사용자 컨펌 |
| M1 | 맵 생성, Go2가 정책으로 걷고 `/cmd_vel`을 따름 | 키보드 조종으로 턱·잔해·계단을 넘어 2층 도착. 못 넘으면 치수 조정 |
| M2 | 센서를 ROS2로 발행 (LiDAR, RGB, IMU, TF, clock, 정답) | RViz에서 포인트와 영상이 보이고 `ros2 topic hz`가 정상 |
| M3 | SLAM | 수동 주행 한 바퀴 후 ATE 측정, 계단 포함 구간에서 지도가 안 깨짐 |
| M4 | 지형 분석 + Nav2 | RViz에서 2층 목표를 찍으면 계단을 경유해 도착 |
| M5 | 프런티어 탐사 | 목표 없이 맵 전체를 스스로 탐사 |
| M6 | 검출 + 퓨전 | 가방 3D 위치 오차 30cm 이내, 가짜 3종 기각 |
| M7 | 미션 상태기계 | 명령 한 줄로 시나리오 1~8 완주 |
| M8 | 반복 평가 | N회 실행 결과 CSV와 표 (성공률, 시간, ATE, 위치 오차, 전도) |
| M9 | 바퀴 로봇 비교 | 도달 가능 면적 비율 수치 + 턱에서 막히는 영상 |
| M10 | 마무리 | README, 데모 영상, 구조 그림 |

### 일정

- **2026-12-09 10:00까지 (뼈대):** M0~M2 완료를 목표로 하고, M3 이후는 모든 노드 파일과 launch가 자리에 있고 토픽이 이어지는 수준까지. 동작 검증이 안 된 것은 `CLAUDE.md`에 "미검증"으로 정직하게 표시한다.
- **그 이후:** M3부터 순서대로 검증하며 채운다. 그다음 고도화 후보(아래).

### 실제로 이렇게 됐다 (2026-12-09 갱신)

계획과 달라진 점만 적는다. 진행 현황과 삽질 기록은 `CLAUDE.md`.

- **LiDAR**: RTX LiDAR 대신 Isaac Lab `MultiMeshRayCaster`(64채널, 수직 ±45도, 수평 512칸, 10Hz, Ouster OS0-64 급)를 쓰고, 점을 rclpy로 직접 발행한다. 빠르고 설정이 단순하다. 거리 잡음과 움직임 왜곡이 없다는 한계가 있다.
- **ROS2 브리지**: OmniGraph 대신 Isaac 프로세스 안에서 내장 rclpy로 직접 발행한다 (`sim/ros_bridge.py`).
- **보행 정책**: 공개 체크포인트가 턱에서 불안정해 같은 과제를 박스 높이만 올려 재학습했다. 보행 인터페이스에 최소 보행 속도 보정과 걸림 복구(물러났다 재시도)를 넣었다.
- **맵**: 턱 15cm → 10cm, 계단 폭 1.5m → 2.4m (정책이 실제로 넘는 값으로 조정). 밟는 면과 벽을 분리했다.
- **지형 분석**: 누적 높이 지도가 아니라 "스캔별 판정 + 칸별 다수결"로 바꿨다. 걷는 로봇의 자세 오차 때문이다.
- **탐사**: 외부 패키지 대신 같은 방법(프런티어)의 작은 자체 노드. 지형 지도와 "도달 가능 영역" 계산을 공유해 4족/바퀴 비교에도 쓴다.
- **평가**: 궤적 정렬(강체) 후 오차를 표준으로 삼고, 출발 자세만 맞춘 값도 같이 적는다. 퓨전 정확도와 캘리브레이션 민감도를 오프라인으로 재는 `scripts/fusion_eval.py`를 추가했다.
- **바퀴 로봇 비교(M9)**: 우선 같은 데이터에 단차 한계 3cm 지도를 만들어 도달 가능 면적을 비교한다 (`scripts/reach_area.py`). 실제 바퀴 로봇을 시뮬에 넣는 것은 확장 항목.

## 6. 위험 요소

| 위험 | 대응 |
|---|---|
| 공개 정책이 계단을 못 오름 | 단 높이를 낮춤(12cm부터 시작) → 그래도 안 되면 계단 지형 비중을 높여 재학습 |
| 내장 ROS2 브리지와 시스템 Jazzy 간 통신 문제 | 같은 DDS 구현(FastDDS)·도메인 ID 맞춤. 안 되면 rclpy 직접 발행 |
| RTX LiDAR + 카메라 렌더링으로 시뮬이 느림 | LiDAR 해상도·카메라 해상도·발행 주기를 낮춤. `use_sim_time`으로 모든 노드를 시뮬 시계에 맞춤 |
| 걷는 진동으로 SLAM 표류 | IMU 결합 SLAM 사용, 계단 구간 속도 제한 |
| 계단이 costmap에서 장애물로 보임 | 단차 임계값을 로봇별 파라미터로 두고 계단 단 높이보다 크게 설정 |
| 16GB VRAM에 시뮬 + 검출기 동시 적재 | 검출기는 작은 모델, 낮은 주기(2~5Hz) |
| 루트 디스크 부족 | 큰 파일은 전부 `data/` (큰 디스크로 가는 링크) |

## 7. 확장 후보 (기본 미션 완주 뒤, 위에서부터)

공고 세 항목에 직접 닿는 것을 먼저 한다.

1. 반복 실행 통계: 같은 미션 N회의 성공률·시간·오차 표 (③ 성능 검증)
2. 캘리브레이션 민감도 표를 가방 포함 데이터로 다시 (① 센서퓨전) — 도구는 있음
3. SLAM 비교: FAST-LIO2 대 KISS-ICP, 계단 구간 포함 (② SLAM)
4. 다른 명령으로 일반화: "traffic cone", "fire extinguisher"
5. 바퀴 로봇을 실제로 시뮬에 넣어 턱에서 막히는 장면 + 4족과의 협업 (바퀴가 평지를 빨리 훑고 4족이 턱 너머를 맡는다)
6. 4족 두 대의 협업 탐사 (지도·검출 공유)
7. 맵 무작위 생성, 조명 열화
