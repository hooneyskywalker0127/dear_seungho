# dear_seungho — 이어받는 세션을 위한 설명서

## 이 레포가 뭔가

채용 공고(`IMG_1075.jpeg`: ① 라이다-카메라 센서퓨전·객체인지 ② 4족 로봇 SLAM ③ ROS2 기반 구동 테스트·성능 검증) 대비용 포트폴리오 레포.
Isaac 시뮬레이터에서 Unitree Go2가 미로형 2층 창고를 탐사해 "빨간 가방"을 찾는 데모를 만든다. 실물 로봇은 없다.

## 먼저 읽을 것 (순서대로)

1. `scenario.md` — 무엇을 보여줄지. 사용자 컨펌 완료. 임의로 바꾸지 말 것.
2. `plan.md` — 기술 스택, 구조, 단계(M0~M10), 위험 요소.
3. 이 파일의 "현재 상태" — 어디까지 됐는지.

## 사용자가 정한 규칙

- **이 레포 디렉터리 안에서만 작업한다.** `~/IsaacLab`, `~/IsaacLab3`, `~/colcon_ws` 등 바깥은 읽기만 하고 수정하지 않는다.
- **판단 기준은 공고다.** 사용자가 자리에 없으면 공고 세 항목에 도움이 되는 쪽으로 스스로 판단해 계속 진행한다.
- **기술 스택은 이 분야에서 메이저한 오픈소스를 우선한다** (취업에 유리하다는 사용자 판단). 쓴 오픈소스와 체크포인트는 `docs/open_source.md`에 기록한다.
- Isaac은 헤드리스로 돌린다. 실행 뒤 프로세스가 끝났는지(`pgrep -af run_sim.py`), GPU·RAM이 남는지 확인한다. 멈춘 채 시간을 버리지 않게 한다 (selftest는 15초 정체 시 자동 종료).
- 큰 파일(로그, rosbag, 영상)은 `/mnt/data2/dear_seungho/`에 둔다 (이건 사용자 규칙이 아니라 작업자 판단: 루트 디스크가 14GB만 남았다). 레포에 커밋하지 않는다.
- **로봇 물리에 편법 금지.** 균형을 잡아 주는 힘, 순간이동, 넘어진 뒤 자동으로 세우기, 마찰·질량 조작 같은 것을 쓰지 않는다. 넘어지면 그 실행은 실패다. (사용자 지시, 2026-12-09)
- **물체는 기본 도형 말고 Isaac 내부 실물 에셋을 쓴다** (가방, 소화기, 창고 소품). 리얼해야 한다.
- **다 끝나면 `abstract.md`를 만든다.** 면접 대비용. "이것만 알면 이 프로젝트를 내가 한 것처럼 말할 수 있다" 기준의 짧은 줄글.
- **2026-12-09 09:00까지 다 못 했으면, 그때까지 된 것 기준으로 영상을 먼저 만들어** `/home/sehoon/Desktop/참고/영상보관/ds/`에 두고 이어서 작업한다.
- **최종 영상은 `/home/sehoon/Desktop/참고/영상보관/ds/12/1209/`에 만든다.** 형식은 사용자의 기존 영상을 따른다: 시뮬 장면 위주 형식은 `/home/sehoon/Desktop/참고/영상보관/real-manipulation/11/261112/box/final/AI Worker drives to the desk ... cuRobo.mp4`, 전체 느낌은 `/home/sehoon/Desktop/참고/영상보관/real-manipulation/12/261208/AI Worker fetches two objects ... (1440p).mp4`.
  - 참고 영상 형식(확인함): 검은 배경, 1080p 30fps, 영어 자막. ① 제목 카드: 명령 한 문장 + 입력·로봇 설명 작은 글씨 ② 본편: 왼쪽 = 지도 탑뷰(지도, 계획 경로, 지나온 길, 로봇 위치), 오른쪽 = 로봇 외부 시점 + 로봇 카메라, 아래 = "번호 + 단계 설명" 한 줄과 작은 보충 설명, 빨리감기 구간은 x2/x3 표시 ③ 끝 카드: 결과 수치 + 사용 스택. 길이 2~8분.
  - 만드는 법: 미션 실행 중 토픽을 rosbag으로 녹화하고, 오프라인 스크립트로 합성한다.
- 사용자가 자는 동안에는 어떤 이유로도 멈추지 않는다. 10시가 넘어도 성공했으면 더 확장하고, 안 됐으면 될 때까지 계속한다.
- **뼈대가 끝나면 확장한다 (10시 전이든 후든).** 확장은 실용성이 보여야 한다: 실제 현장에서 풀 문제, 공고 적합성. **가능하면 이종(서로 다른 기종) 4족 로봇 협업으로.** (사용자 지시, 2026-12-09)
  - 작업자 구상: Go2 = 정찰(탐사·목표 발견), 큰 4족(Isaac Lab에 자산·정책이 있는 ANYmal 등) = Go2가 못 넘는 단차 구역 담당 또는 물자 운반. 지형 지도의 `max_step`을 로봇별로 달리해 "누가 어디를 갈 수 있나"로 임무를 나눈다. 지도·검출 결과는 ROS2 토픽으로 공유.
- 사용자가 볼 사진·영상은 `/home/sehoon/Desktop/참고/영상보관/ds/`에 넣어 준다.
- 커밋·푸시는 사용자가 요청할 때만.
- 설명은 간결한 줄글로, 순서대로, 글만 봐도 이해되게.
- 기한: 2026-12-09 10:00까지 전체 뼈대. 그 뒤에도 계속 진행.

## 환경 요약

- Isaac 쪽: conda `env_isaaclab` (Isaac Sim 5.1 + Isaac Lab 2.3.2, Python 3.11). 실행은 `scripts/sim.sh` (환경변수까지 설정해 줌).
- ROS2 쪽: Jazzy (Python 3.12). 실행은 `scripts/stack.sh`. **Isaac을 띄우는 셸에서는 ROS를 source 하지 말 것** (파이썬 버전 충돌).
- 검출기(YOLO-World)용 파이썬 환경: `/mnt/data2/dear_seungho/venv` (시스템 패키지 공유 + torch cu13 + ultralytics). launch 파일이 이 파이썬으로 검출 노드를 띄운다.
- sudo 불가(비밀번호 필요). apt 설치가 필요한 것은 소스 빌드나 pip로 해결한다.
- 자세한 표는 `plan.md` 1절, 쓴 오픈소스·체크포인트는 `docs/open_source.md`.

## 자주 쓰는 명령

```bash
python3 sim/warehouse.py                      # 맵 자가 점검 (Isaac 불필요)
scripts/sim.sh --headless --selftest --no-ros # 보행 점검: 정답 위치로 경유점 17개 주행 (턱·잔해·계단)
scripts/sim.sh --headless --no-ros --snapshot <접두어>   # 맵 전체 사진 2장
scripts/live_test.sh <초> <출력폴더> [스택 인자]  # 시뮬 + 자율 스택 통합 시험, 끝나면 전부 정리
scripts/kill_all.sh                           # 남은 시뮬·노드 정리 (실행 전후 습관적으로)
cd ros2_ws && colcon build --packages-select seungho --symlink-install
for f in ros2_ws/src/seungho/seungho/*_node.py; do python3 $f; done   # 노드별 자가 점검 (ROS source 필요)
```

`scripts/live_test.sh`의 환경변수: `PAUSE_TRAIN=1`(학습 일시정지), `BAG=<이름>`(rosbag 녹화), `SIM_ARGS="--policy <pt>"`.

## 작업 방식

- 단계마다 `plan.md`의 "확인 방법"을 실제로 돌려 보고 통과해야 완료로 적는다.
- 돌려 보지 못한 것은 "미검증"이라고 적는다. 추측을 사실처럼 적지 않는다.
- 단계가 끝나거나 막히면 아래 "현재 상태"를 갱신한다.

## 현재 상태

(최종 갱신: 2026-12-10 저녁)

| 항목 | 상태 | 근거 |
|---|---|---|
| 단일 로봇 미션 (탐사→턱→잔해→계단→가방→보고→복귀) | **완료** | `docs/results/mission10_summary.json`, 영상 |
| 이종 협업 (Go2 정찰 + ANYmal-D 지원) | **완료** | `docs/results/team6_summary.json`, 영상, `docs/collaboration.md` |
| 4족 대 바퀴 도달 범위 | 완료 | `docs/img/reach_compare.png` |
| 퓨전 정확도·캘리브레이션 민감도 | 완료 | `docs/results/fusion_mission2.json` |
| SLAM 비교 (FAST-LIO2 대 KISS-ICP) | 완료 | `docs/results/slam_mission2.json` |
| 반복 실행 통계 | **지금 버전 20회 중 성공 13 (65 %), 넘어진 실행 1.** 이전 버전은 13회 중 성공 4. 실패 7회의 원인 분포는 `runs_v3.md` | `docs/results/runs_v3.md`, `docs/results/runs_single.md`, `scripts/failure_report.py` |
| 다리 오도메트리 + 미끄러짐 감지 + EKF | 완료 | `leg_odom_node.py`, `config/ekf.yaml`, `docs/results/repeat_stats.md`, `docs/results/leg_odom_runs/` |
| 돌발 상황 (미끄러운 바닥, 셔터) 전체 미션 | 5회 중 성공 4 | `docs/results/repeat_stats.md`, `docs/results/event1_summary.json`, 영상 |
| 검출 임계값 근거 (정밀도-재현율) | 완료 | `docs/results/perception_pr.json`, `docs/img/precision_recall.png` |
| 인지 수치화 (오검출·미검출·가려짐·확정 N) | 완료 | `docs/results/perception_*.json` |
| 3D 지도 그림 | 완료 | `docs/img/slam_map3d.png` |
| 영상 3편 + 설명문 | 완료 | `/home/sehoon/Desktop/참고/영상보관/ds/12/1209/` |
| 문서 | README, abstract.md(면접용 요약), docs/interview_qa.md, docs/open_source.md, docs/collaboration.md | |

### 다음 할 일 (위에서부터, 20회 실패 분포에서 나온 순서)

1. **물체 확인 목표가 실패하면 "확인함"으로 넘기는 처리** (`explore_node.py` 의 `finish`: `self.inspected.append`). 20회 실패 7회 중 3회의 원인. 다른 볼 자리로 다시 시도하게.
2. 계단: 내려오는 동안 SLAM 오차로 계단 옆 벽이 어긋나게 그려져 복귀 경로가 막힘(run6), 오르막 첫 단에서 걸림(run14), 내리막 시작 낙상(run2).
3. 같은 가방이 두 번 확정되는 문제(run16). 평가 노드는 마지막 확정 위치를 쓴다.
4. 다리 EKF 출력(`/leg_odom/odom`)은 평가만 하고 주행에는 안 쓴다. 다리 속도가 실제보다 약 7 % 작게 나오는 원인도 미확인.
5. 협업 반복 통계, 다른 명령으로 일반화 시연은 미검증 그대로.
6. 커밋은 사용자가 요청할 때만.

지금 쓰는 보행 정책: `sim/policy/go2_rough_v3.pt` (2600회차). 계단 내리막 단독 시험 16/16 무낙상(v2는 13/16), 2026-12-10 측정. 재학습 방법은 `docs/open_source.md`.

### 실패에서 고친 것의 목록 (실행 기록)

| 실행 | 무슨 일이 있었나 → 고친 것 |
|---|---|
| mission1 | 잔해에서 넘어짐 → 보행 정책 재학습 |
| mission2 | 가방에 붙어 서서 복귀 경로 실패 → 접근 거리 1.3m, 복귀 전 후진, "실제 복귀"를 성공 조건에 |
| mission3, 4, 6 | 계단 내리막에서 구름 → 계단 비중 높여 추가 학습, 내리막 감속, 내리막 판단을 발밑 높이 스캔으로 |
| mission5 | 탐사가 먼저 끝나 "못 찾음" + 난간에 걸림 → 뒤늦은 확정 처리, 장애물 판정을 누적 3회 확정으로 |
| mission7 | NavFn A* 계획 오류 → 다익스트라 |
| mission8 | 팔레트 옆에서 "출발점이 장애물" → 서 있는 자리의 장애물 판정 삭제, 실패 목표 재시도 |
| mission9 | 잔해에서 내리막 모드가 켜져 정지 → 낙차 기준 0.12m |
| **mission10** | **성공** |
| team1 | Go2가 대기 중 흘러감 → 대기 위치 유지 |
| team2 | 카메라가 가방을 못 봄 → 물체 후보 확인 단계 |
| team3 | 시간 제한으로 끊김 → 제한 2600초 |
| team4 | 팔레트 모서리에서 넘어짐 → 팔레트 2단 |
| team5 | 정지 모드 전환 중 Go2 넘어짐 → Go2에는 정지 모드 미사용 |
| **team6** | **성공** |
| 1차 반복 3회 | 난간 옆 넘어짐 1, 계단 앞 주저앉음 1 → 장애물 여유 거리 확대(반경 0.35, 팽창 0.7), 주저앉음 복구 |

rosbag은 `/mnt/data2/dear_seungho/bags/` 에 근거가 되는 세 개만 남겼다 (mission2: 퓨전·SLAM 분석용, mission10: 단일 로봇 영상, team6: 협업 영상. 합쳐 약 110GB). 실패한 실행의 녹화는 지웠다. **`BAG=` 으로 전체 토픽을 녹화하면 실행당 20~60GB가 쌓이니 필요할 때만 켠다.** 실행 요약은 `/mnt/data2/dear_seungho/runs/`.

계단 내리막 점검 도구: `scripts/descend_test.sh <횟수> [정책.pt]`. 지금 정책(2050회차)의 기준선은 8번 중 6번 무낙상 (2026-12-09 08:40 측정).

### 알게 된 것 / 함정 (중요)

보행
- Isaac Lab 공개 Go2 체크포인트는 10cm 턱에서 들쭉날쭉했다. 같은 과제를 박스 높이 0.18m로 올려 재학습 중 (`logs/train_a.log`, 2500회차). 중간본을 `sim/policy/go2_rough_v2_wip.pt`로 복사해 쓴다. 끝나면 최종본으로 교체하고 `docs/open_source.md` 갱신.
- 보행 정책의 "발밑 높이 스캔"에 벽이 잡히면 정책이 주저앉는다(학습 때 벽이 없었음). 그래서 맵을 밟는 면(`/World/ground`)과 벽(`/World/walls`)으로 나눴다.
- 시험 환경은 센서 잡음이 꺼져 있는데, 그러면 턱에 걸렸을 때 "같은 관측 → 같은 행동"의 정지 평형에 갇혀 영원히 안 움직인다. `enable_corruption=True`로 해결.
- 정책은 약 0.2m/s 미만 전진 명령에는 걷지 않는다. 시뮬 쪽에서 0.25m/s로 올려 준다(`MIN_WALK`). 0.8m/s는 턱에서 넘어진다. 0.5m/s를 상한으로 쓴다.
- Nav2 MPPI는 "측정 속도 + 가속 한계"까지만 명령을 올린다. 기본 가속 한계(3.0)면 0.15m/s에서 교착. `ax_max: 10`으로 풀었다.

- 계단 내리막: 몸 기울기로 내리막을 판단하면 디딤판 위에서 몸이 수평이 되는 순간마다 속도 제한이 풀린다. 발밑 높이 스캔으로 "앞이 낮은가"를 본다 (`drop_ahead`).
- 공개 ANYmal-D 정책(`sim/policy/anymal_d_rough.pt`)은 턱·잔해·계단 오르막을 한 번에 통과한다 (계단 13초, Go2는 40~70초).
- rclpy Node 를 상속한 클래스에서 `self.handle` 이라는 이름을 쓰면 안 된다 (Node 의 속성).

- 정지 모드: 명령이 0이면 정책이 조금씩 걸어 자리를 벗어난다. 기본 자세로 1초에 걸쳐 옮겨 선다. 단, 시작 직후에는 쓰지 않는다(자세 변화가 FAST-LIO 초기화와 겹치면 발산). 그 순간의 정책 출력을 붙잡는 방식은 Go2가 주저앉아 실패했다.
- 내리막 판단 낙차 기준은 0.12m. 0.06으로 두면 잔해에서도 내리막으로 보고 속도를 눌러 로봇이 선다.
- 한계 높이에 걸친 물체(팔레트 21cm 대 한계 20cm)는 지도가 오락가락하고 로봇이 밟다 넘어진다. 맵에서 2단으로 쌓았다.

지도·탐사
- 걷는 로봇은 자세 오차가 먼 점의 높이 오차로 커진다. 누적 최저/최고 높이로 장애물을 판정하면 바닥이 온통 장애물이 된다. 스캔 한 장 안에서 판정하고 칸별 다수결로 누적한다(`terrain_node.py`).
- LiDAR는 로봇 발밑(반경 약 0.5m)을 못 본다. 그 자리를 미지로 두면 탐사가 제자리 목표만 낸다. 서 있는 자리는 통과 가능으로 채운다.
- TF는 스캔보다 늦게 올 수 있다. 스캔을 버리지 말고 큐에 두었다 처리한다.

- 지형 지도에서 장애물을 비율(다수결)로 확정하면, 멀리서 난간의 윗부분만 본 스캔들이 "문제 없음" 표로 쌓여 난간이 사라진다. 스캔 내 판정이 3번 쌓이면 확정으로 바꿨다.
- Nav2 NavFn 의 `use_astar: true` 는 "Failed to create a plan from potential" 로 경로를 못 만드는 경우가 있다. false 로 둔다.
- 물체에 바짝 붙어 서면 Nav2 가 출발 경로를 못 만든다. 접근 거리 1.3m, 복귀 전 후진.

- 탐사는 360도 LiDAR 기준이라 카메라가 물체를 못 본 채 끝날 수 있다. 탐사 뒤 "물체 후보 확인" 단계가 있다 (`explore_node.py` 의 `find_blobs`).
- 로봇이 서 있는 자리는 지도에서 장애물 판정을 지운다 (안 그러면 Nav2가 "출발점이 장애물"이라며 계획 실패).
- 두 로봇을 같이 돌리면 시뮬이 실시간의 약 0.55배. `live_test.sh` 시간 제한을 2600초 이상으로.
- 시뮬 IMU에 작은 잡음을 넣는다 (`sim/ros_bridge.py`). 

돌발 상황·다리 오도메트리
- **탐사 목표는 고를 때와 가는 중에 모두 여유를 검사한다.** 고르는 순간에는 낮은 물체(가방)가 아직 지도에 없어 물체 옆 틈이 빈 곳으로 보인다. 가는 중 검사(`goal_too_tight`)가 없으면 로봇이 가방과 벽 사이 0.8 m 틈에 들어가 걸리거나 넘어진다 (2026-12-10, 원인을 세 번 잘못 짚은 뒤 달리는 중의 `/map` 을 찍어 보고 확인).
- 반복 측정 중에는 코드를 고치지 않는다. 노드는 symlink 설치라 소스를 고치면 다음 실행부터 바로 바뀌어 한 묶음에 버전이 섞인다.
- 실행 결과를 짐작으로 판단하지 말 것. 로그의 상태 전이(`상태: ... -> ...`)를 끝까지 읽는다 (복귀 중인 성공 실행을 실패로 오인해 멈춘 적이 있다).
- `scripts/batch_runs.sh` 는 실행마다 `--seed <회차>` 를 붙인다. `STOP_ON_FALL=1` 이면 넘어지는 즉시 그 실행을 끝낸다.
- 시뮬 인자: `--seed <n>`, `--slick <마찰>`(미끄러운 판, `SLICK_BOX`), `--shutter`(로봇이 다가오면 닫히고 2층에 오르면 열림), `--occlude <비율>`(가방 가림판), `--route "x,y;..."`(selftest 경로). 마찰을 바꾸는 것은 바닥이지 로봇이 아니다.
- 셔터는 x 1.9~5.1 을 막는다. 자연스러운 경로가 플랫폼 모서리(x≈4.7)를 끼고 돌기 때문에 서쪽(0.1~3.4)만 막으면 경로가 안 바뀐다.
- 발 접촉 기준은 40 N. 20~40 N 은 발을 딛고 떼는 순간이라 발이 움직여서, 기준을 20 N 으로 두면 마른 바닥에서 미끄러짐 판정이 26 % 나온다.
- 사라진 장애물 지우기는 3 m 안, 로봇 바닥과 같은 높이, 8번 연속일 때만 (`terrain_node.py` 의 `CLEAR_*`). 느슨하게 하면 난간이 사라진다.
- `scripts/kill_all.sh` 는 `leg_odom_node` 도 죽인다. `scripts/leg_odom_replay.sh` 와 시뮬 실행을 동시에 돌리지 말 것.
- 백그라운드로 띄운 `ros2 bag record` 는 SIGINT 를 무시한다. SIGTERM 으로 끝낸다 (재생 스크립트가 1시간 반 걸려 있었다).
- 기다리는 명령에 `pgrep -f "scripts/live_test.sh"` 처럼 쓰면 그 셸 자신이 걸려 영원히 안 끝난다. `[l]ive_test.sh` 로 쓴다.
- 인지 평가(`scripts/perception_eval.py`)는 venv 파이썬으로 돌린다 (trimesh, rtree 필요). 검출 결과는 `/mnt/data2/dear_seungho/cache` 에 저장된다.

시뮬·ROS
- Isaac Lab RayCaster의 `data.pos_w`는 센서 오프셋이 빠진 몸통 위치다. 점을 lidar_link 좌표로 내려면 몸통 좌표로 바꾼 뒤 오프셋을 빼야 한다 (FAST-LIO 평가에서 발견).
- FAST-LIO는 정지 상태에서 시작해야 중력 정렬이 정확하다. 스캔이 순간 촬영이라 `lidar_type: 5` 경로를 쓴다. 벽 두께가 0.15m라 지도 복셀은 0.1m.
- rosbag을 `--start-offset`으로 재생하면 `/tf_static`이 빠진다. 처음부터 재생할 것.
- `ros2 run`/`ros2 launch`를 강제 종료하면 자식 노드가 남아 다음 실행과 섞인다. `scripts/kill_all.sh`를 쓴다. 백그라운드 프로세스는 SIGINT를 무시하므로 SIGTERM을 보낸다.
- 명령줄에 `run_sim.py` 같은 문자열이 들어간 셸에서 `kill_all.sh`를 부르면 자기 자신이 죽는다(pkill -f).
- 학습이 GPU를 쓰는 동안 시뮬은 실시간의 약 0.2배. 학습을 `kill -STOP`으로 잠깐 멈추면 약 0.75배.
- 오프라인 재생 시험은 `ROS_DOMAIN_ID=7`에서 한다(라이브는 0).
- `sim/prop_gallery.py`는 Isaac 에셋의 생김새·크기를 재는 도구. 에셋 목록은 S3 버킷을 `?list-type=2&prefix=`로 조회했다.
