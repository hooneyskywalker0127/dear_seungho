#!/usr/bin/env bash
# 같은 미션을 N번 반복 실행하고 결과를 표로 모은다 (ROS2 기반 구동 테스트·성능 검증).
#   scripts/batch_runs.sh <횟수> <이름> [스택 인자...]
# 실행별 요약은 $DS_DATA/runs/ 에, 모은 표는 docs/results/<이름>.md 에 남는다.
# 환경변수: DUR(실행당 최대 초, 기본 1200), SIM_ARGS, PAUSE_TRAIN
cd "$(dirname "$0")/.."
export DS_DATA=${DS_DATA:-$PWD/data}   # 큰 파일(rosbag, 실행 기록, 가중치, venv) 폴더
N=$1; NAME=$2; shift 2
BASE_ARGS=$SIM_ARGS
RUNS=$DS_DATA/runs
mkdir -p docs/results "$RUNS/batch_$NAME"
for i in $(seq 1 "$N"); do
  echo "=== 실행 $i / $N ==="
  before=$(ls "$RUNS" | grep -c '^2026')
  # 실행마다 시드를 바꾼다. 바깥 timeout 은 live_test 가 걸렸을 때 배치 전체가 멈추지 않게 하는 안전장치
  SIM_ARGS="$BASE_ARGS --seed $i" timeout $(( ${DUR:-1200} + 400 )) scripts/live_test.sh "${DUR:-1200}" "$RUNS/batch_$NAME/run$i" "$@" > "$RUNS/batch_$NAME/run$i.out" 2>&1
  scripts/kill_all.sh > /dev/null
  latest=$(ls -t "$RUNS" | grep '^20' | head -1)
  [ "$(ls "$RUNS" | grep -c '^2026')" -gt "$before" ] && cp "$RUNS/$latest/summary.json" "$RUNS/batch_$NAME/run$i.json" 2>/dev/null
  tail -2 "$RUNS/batch_$NAME/run$i.out"
done
python3 scripts/summarize_runs.py "$RUNS/batch_$NAME" "docs/results/$NAME.md"
