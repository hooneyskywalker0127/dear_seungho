# dear_seungho — 4족 로봇 자율 수색 (Isaac Sim + ROS 2)

지도가 없는 2층 창고에 Unitree Go2를 들여보내고 **"빨간 가방을 찾아"** 한 문장을 준다.
로봇은 스스로 탐사하며 지도를 만들고, 턱·잔해·계단을 넘어, 카메라와 LiDAR를 합쳐 가방의 3D 위치를 찾아 보고한 뒤 돌아온다.
전부 시뮬레이션(Isaac Sim)이고, 자율 기능은 전부 ROS 2 노드다.

![맵 전체](docs/img/fullshot_oblique.png)

## 무엇을 보여주는가

| 주제 | 여기서 한 것 |
|---|---|
| 라이다-카메라 센서퓨전·객체인지 | 카메라에서 YOLO-World로 물체를 찾고, LiDAR 점을 영상에 투영해 상자 안 점들로 3D 위치를 구한다. "빨간 가방"은 종류와 색을 둘 다 확인하고, 아닌 것은 이유와 함께 기각한다 |
| 4족 로봇 SLAM | FAST-LIO2(LiDAR-관성)로 걷는 로봇의 위치를 3D로 추정한다. 1층·계단·2층이 한 지도에서 구분된다. 걷는 진동과 계단에서도 유지되는지 시뮬 정답과 비교한다 |
| 다리 오도메트리·미끄러짐 감지 | 관절 각도와 발 접촉력으로 몸통 속도를 구해 EKF(robot_localization)로 IMU와 융합한다. 발이 미끄러진다고 판단되면 그 순간 다리 속도의 가중치를 낮추고, 미끄러운 바닥이면 주행 속도 상한을 내린다 |
| 돌발 상황 대처 | 가는 길에 셔터가 내려오면 지도에 바로 반영해 다른 길로 돌아가고, 셔터가 다시 열리면 지도에서 지운다. 미끄러운 바닥은 다리로 알아채 감속한다 |
| ROS 2 구동 테스트·성능 검증 | 시뮬과 자율 스택을 한 번에 띄워 미션을 돌리고, 성공 여부·시간·궤적 오차·물체 위치 오차를 자동 기록한다 |
| 왜 4족인가 | 같은 지도 코드에서 "넘을 수 있는 단차"만 20cm(Go2)와 3cm(바퀴)로 바꿔 갈 수 있는 면적을 비교한다. 가방은 턱과 계단 너머 2층에 있다 |

시나리오는 [scenario.md](scenario.md), 설계와 단계는 [plan.md](plan.md), 쓴 오픈소스와 체크포인트는 [docs/open_source.md](docs/open_source.md), 면접용 요약은 [abstract.md](abstract.md), 두 로봇 협업은 [docs/collaboration.md](docs/collaboration.md).

## 구조

```
Isaac Sim (Isaac Lab)                         ROS 2 Jazzy
┌───────────────────────────┐   /points  /imu  ┌──────────────┐  위치(/Odometry)
│ 창고 맵 (턱·잔해·계단·2층) │ ───────────────▶ │ FAST-LIO2    │ ───────────────┐
│ Go2 + 험지 보행 정책(RL)   │   /image_raw     │ (SLAM)       │                ▼
│ LiDAR 64ch · RGB · IMU    │ ──────────┐      └──────────────┘        odom_tf_node (TF)
└───────────────────────────┘           │      ┌──────────────┐  /map         │
        ▲ /cmd_vel                      │      │ terrain_node │ ──────▶ Nav2 (계획·MPPI 제어)
        │                               │      │ 높이→주행가능 │              ▲ 목표
        └───────────────────────────────┼──────┴──────────────┘              │
                                        ▼                              explore_node (프런티어)
                               detect_fuse_node ── /target/pose ──▶ mission_node (상태기계)
                               (YOLO-World + LiDAR)                           │
                                                                         eval_node (정답과 비교)
```

| 노드 | 하는 일 |
|---|---|
| `sim/run_sim.py` | 맵과 로봇을 띄우고, 보행 정책으로 `/cmd_vel`을 따라 걷게 하고, 센서를 ROS 2로 낸다 |
| FAST-LIO2 | LiDAR + IMU로 위치 추정 (외부 오픈소스, 설정만 우리 것) |
| `odom_tf_node` | SLAM 출력을 Nav2가 쓰는 TF로 바꾼다 |
| `terrain_node` | LiDAR 점으로 높이를 보고 "갈 수 있는 곳" 지도를 만든다(높이 지도 기반 통과 가능성 판단). 넘을 수 있는 단차가 파라미터라 10 cm 턱은 길, 벽은 장애물이 된다. Nav2의 2D 장애물 판정은 쓰지 않는다. 사라진 장애물은 가까이서 8번 연속 안 보이면 지운다 |
| `leg_odom_node` + EKF | 관절·발 접촉력 → 몸통 속도(공분산 포함) → robot_localization EKF가 IMU와 융합. 미끄러짐 판정과 `/speed_limit` 감속 |
| Nav2 | 경로 계획(NavFn)과 추종(MPPI) |
| `explore_node` | 지도에서 아직 모르는 곳과 맞닿은 경계(프런티어)를 골라 목표로 보낸다 |
| `detect_fuse_node` | 카메라 검출 + LiDAR 거리로 물체의 3D 위치, 목표 판정 |
| `mission_node` | 탐사 → 접근 → 보고 → 복귀 |
| `eval_node` | 시뮬 정답과 비교해 CSV·요약 저장 (정답을 쓰는 유일한 노드) |

## 실행

준비물: Isaac Sim 5.1 + Isaac Lab 2.3.2 (conda `env_isaaclab`), ROS 2 Jazzy + Nav2, NVIDIA GPU.

```bash
# 1. 외부 소스(FAST-LIO2) 받아서 빌드
scripts/fetch_third_party.sh
cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && cd ..

# 2. 검출기용 파이썬 환경 (시스템 ROS 패키지를 같이 쓰는 venv)
python3 -m venv --system-site-packages /mnt/data2/dear_seungho/venv
/mnt/data2/dear_seungho/venv/bin/pip install "numpy<2" torch torchvision ultralytics "git+https://github.com/ultralytics/CLIP.git"

# 3. 실행: 셸 두 개
scripts/sim.sh --headless          # 셸 A (ROS를 source 하지 않은 셸)
scripts/stack.sh                   # 셸 B: SLAM + 지도 + Nav2 + 탐사 + 검출 + 미션 + 평가

# 한 번에 돌리고 정리까지 (통합 시험). BAG=<이름> 을 주면 rosbag 도 녹화한다
scripts/live_test.sh 1200 /tmp/run1

# 녹화로 설명 영상 만들기 / 여러 번 돌려 통계 내기
scripts/make_video.py /mnt/data2/dear_seungho/bags/<이름> out.mp4 --summary <summary.json>
scripts/batch_runs.sh 3 runs_single
```

자주 쓰는 옵션

| 명령 | 뜻 |
|---|---|
| `scripts/stack.sh target:="traffic cone"` | 찾을 물체를 바꾼다 |
| `scripts/stack.sh max_step:=0.03` | 바퀴 로봇을 가정한 지도 (비교 실험) |
| `scripts/stack.sh source:=gt` | 디버그: SLAM 대신 시뮬 정답 위치 사용 |
| `scripts/sim.sh --headless --selftest --no-ros` | 보행 점검: 턱·잔해·계단 경로를 정답 위치로 따라 걷기 |
| `python3 sim/warehouse.py` | 맵 자가 점검 (Isaac 없이) |

각 노드 파일은 `python3 <파일>`로 핵심 계산의 자가 점검을 돌릴 수 있다.

## 결과

전부 시뮬레이터 정답과 비교해 측정한 값이다. 근거 파일은 `docs/results/`.

**단일 로봇 전체 미션** (한 번의 실행, `docs/results/mission10_summary.json`)

| 항목 | 값 |
|---|---|
| 결과 | 가방 발견·보고 후 출발지 복귀 (출발지에서 0.17 m), 넘어짐 0회 |
| 가방을 찾기까지 / 전체 | 354초 / 627초, 170 m 주행 |
| 가방 3D 위치 오차 | 0.13 m |
| SLAM 궤적 오차 (ATE RMSE) | 0.05 m |

**반복 실행** (`docs/results/runs_single.md`): 같은 미션을 연속으로 돌린 유효 13회 중 넘어짐 없이 성공한 것은 4회, 넘어졌지만 완주 2회, 실패 7회다. 성공한 실행들은 발견 350~400초, 가방 오차 0.13~0.25 m로 비슷하다. 실패의 대부분은 보행(계단 내리막과 난간 근처의 낙상, 주저앉음)이고, 나머지는 경로 계획 실패와 탐사 조기 종료다. 가방을 본 실행에서 위치가 틀린 적은 없다. 위 표의 한 번은 성공한 실행 중 하나다.

**돌발 상황을 넣은 전체 미션** (한 번의 실행, `docs/results/event1_summary.json`). 로봇에게 알려 주지 않은 두 가지를 넣었다: 2층으로 가는 길목의 미끄러운 바닥(마찰 0.15), 로봇이 다가올 때 내려오는 셔터.

| 항목 | 값 |
|---|---|
| 결과 | 가방 발견·보고 후 출발지 복귀 (0.08 m), 넘어짐 0회, 전체 633초 |
| 셔터가 닫힌 뒤 지도에 나타나기까지 | 0.7초. 이후 Nav2가 열린 쪽으로 경로를 다시 짜 90초 뒤 2층 도착 |
| 셔터가 다시 열린 뒤 지도에서 지워지기까지 | 86.5초 (로봇이 2층에 있어 못 보다가, 내려와 3 m 안에서 보고 지움) |
| 미끄러운 바닥 경보 | 미끄러운 구역을 지난 두 번 모두 울려 속도 상한 60 %로 감속. 구역 밖에서 울린 시간 0 % (계단·잔해 포함) |
| 가방 3D 위치 오차 / SLAM 궤적 오차 | 0.25 m / 0.05 m |

**다리 오도메트리와 미끄러짐 감지** (`docs/results/leg_odom_*.json`, 같은 길을 바닥 마찰만 바꿔 걸은 녹화). 땅을 딛은 발은 땅에 고정이라는 가정으로 발마다 몸통 속도를 하나씩 얻는다. 한 발의 값이 다른 발들과 0.125 m/s 넘게 다르면 미끄러진 것으로 보고 그 발을 빼고, 값이 벌어진 만큼 공분산을 키워 EKF가 덜 믿게 한다.

| 바닥 | 미끄러운 구역에서 경보가 켜진 시간 비율 (구역 밖) | 구역 안 속도 오차, 미끄러짐 처리 켬 / 끔 | EKF 위치 최대 오차, 켬 / 끔 |
|---|---|---|---|
| 마른 바닥 | 0 % (0 %) | 0.04 / 0.09 m/s | 1.00 / 1.21 m (38 m 주행) |
| 마찰 0.15 | 38 % (2 %) | 0.07 / 0.15 m/s | 0.43 / 0.73 m (22 m) |
| 마찰 0.08 | 88 % (4 %) | 0.13 / 0.15 m/s | 0.51 / 0.87 m (22 m) |

속도 오차는 0.5초 평균 기준이다. EKF는 다리 속도와 IMU만 쓰므로(LiDAR 없음) 위치는 주행 거리의 1~2.5 %씩 흘러간다. 마지막 지점 오차만 보면 마찰 0.15에서는 처리를 끈 쪽이 더 작게 나왔다(0.04 대 0.22 m, 오차가 우연히 상쇄). 각 조건 한 번씩의 실행이다.

**3D 지도** (`scripts/slam_map3d.py`). FAST-LIO2가 미션 중 만든 점 지도다. 색이 높이이고, 오른쪽은 계단을 옆에서 본 단면이다(1층, 12단, 2층).

![3D SLAM 지도](docs/img/slam_map3d.png)

**객체 인지 수치** (`docs/results/perception_missions.json`, `perception_occlusion.json`, 녹화를 다시 검출기에 넣어 계산)

| 항목 | 값 |
|---|---|
| 오검출률 | 0 % (미션 3회, 가방이 아닌 물체가 보인 1562프레임 중 "빨간 가방" 판정 0건. 소화기 258, 라바콘 270, 드럼통 254, 상자·팔레트 743, 서류가방 37) |
| 미검출률 | 가방이 보인 프레임 중 0 % (19프레임), 9 % (330프레임) |
| 확정에 필요한 관측 수 N | N=1이면 즉시, N=3이면 0.3초, N=20이면 3.2~8.5초 뒤 확정. 확정 순간 위치 오차는 0.15~0.26 m로 N과 거의 무관. 어느 N에서도 잘못 확정된 목표 0 |

가려짐별 (가림판으로 가방을 가리고 3가지 거리에서 접근한 9회 실행을 합침):

| 가려짐 | 미검출률 0~3 m | 3~4 m | 4~6 m | 한 프레임 3D 위치 오차 (중앙값) |
|---|---|---|---|---|
| 0 % | 18 % | 83 % | 100 % | 15 cm |
| 30 % | 40 % | 98 % | 100 % | 20 cm |
| 60 % | 53 % | 100 % | 100 % | 24 cm |

이 가방(82 cm)은 640×480 카메라에서 약 3.5 m 안에 들어와야 검출된다. 가려질수록 미검출이 늘고 위치가 5~9 cm 더 틀어진다. 지금 쓰는 값은 N=5(0.6~3.6초)다. 오검출이 0이라 더 줄여도 되지만, 가려진 물체에서 관측이 드문드문 들어오는 것을 감안해 두었다.

**라이다-카메라 퓨전** (`docs/results/fusion_mission2.json`, 오프라인 재계산)

| 카메라-LiDAR 회전 오차 | 확정 물체 평균 위치 오차 | 0.5 m 넘게 틀린 물체 |
|---|---|---|
| 0도 (정확한 캘리브레이션) | 0.17 m (5개, 최대 0.24 m) | 0 |
| 1도 | 0.17 m | 0 |
| 2도 | 0.32 m | 1 (작은 물체인 라바콘, 1.0 m) |
| 5도 | 0.33 m | 1 |

**SLAM 비교** (`docs/results/slam_mission2.json`, 같은 녹화 96 m)

| | 전체 | 미로 | 턱·잔해 | 계단·2층 |
|---|---|---|---|---|
| FAST-LIO2 (LiDAR + IMU) | 0.054 m | 0.040 | 0.060 | 0.060 |
| KISS-ICP (LiDAR만) | 0.078 m | 0.055 | 0.093 | 0.086 |

**왜 4족인가** (같은 LiDAR 데이터, 넘을 수 있는 단차만 다르게)

![도달 가능 영역 비교](docs/img/reach_compare.png)

| | 출발지에서 도달 가능한 면적 | 가방 도달 |
|---|---|---|
| Go2 (단차 한계 20 cm) | 309 m² | 가능 |
| 바퀴 로봇 (단차 한계 3 cm) | 146 m² | 불가 (턱·잔해·계단에서 끊김) |

**이종 협업: Go2 정찰 + ANYmal-D 지원** (설명은 [docs/collaboration.md](docs/collaboration.md))

| 항목 | 값 (한 번의 실행) |
|---|---|
| Go2가 가방을 찾기까지 | 365초, 위치 오차 0.17 m |
| ANYmal이 좌표를 받고 도착하기까지 | 187초 (미로·턱·잔해·계단을 자기 지도로 통과) |
| ANYmal이 멈춘 곳과 실제 가방 사이 | 2.5 m (다른 실행에서는 4.4 m. 두 로봇의 좌표계를 출발 간격으로만 맞춘 한계) |
| Go2 복귀 | 출발지에서 0.19 m, 전체 818초 |
| 넘어짐 | 두 로봇 모두 0회 |

근거: `docs/results/team6_summary.json`

**한계.** 미끄러운 바닥·셔터를 넣은 미션은 한 번 돌린 결과다. 시뮬 LiDAR에는 거리 잡음과 움직임 왜곡이 없다. 보행 정책은 몸통 속도와 발밑 높이를 시뮬레이터에서 받는다(실물에서는 추정해야 한다). 턱은 10cm, 계단은 단 높이 12cm로, 지금 정책이 안정적으로 넘는 값에 맞췄다.

## 폴더

```
scenario.md  plan.md  abstract.md  CLAUDE.md(작업 인수인계)
sim/         Isaac 쪽: 맵(warehouse.py), 실행(run_sim.py), ROS 발행(ros_bridge.py), 정책 체크포인트
ros2_ws/     ROS 2 패키지 seungho (노드, launch, 설정) + 외부 소스(third_party, 받아서 씀)
scripts/     실행·시험·평가 스크립트
docs/        오픈소스 기록, 그림, 결과
```
