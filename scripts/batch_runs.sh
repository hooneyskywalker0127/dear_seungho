#!/usr/bin/env bash
# 같은 미션을 N번 반복 실행하고 결과를 표로 모은다 (ROS2 기반 구동 테스트·성능 검증).
#   scripts/batch_runs.sh <횟수> <이름> [스택 인자...]
# 실행별 요약은 /mnt/data2/dear_seungho/runs/ 에, 모은 표는 docs/results/<이름>.md 에 남는다.
# 환경변수: DUR(실행당 최대 초, 기본 1200), SIM_ARGS, PAUSE_TRAIN
cd "$(dirname "$0")/.."
N=$1; NAME=$2; shift 2
RUNS=/mnt/data2/dear_seungho/runs
mkdir -p docs/results "$RUNS/batch_$NAME"
for i in $(seq 1 "$N"); do
  echo "=== 실행 $i / $N ==="
  before=$(ls "$RUNS" | grep -c '^2026')
  scripts/live_test.sh "${DUR:-1200}" "$RUNS/batch_$NAME/run$i" "$@" > "$RUNS/batch_$NAME/run$i.out" 2>&1
  latest=$(ls -t "$RUNS" | grep '^20' | head -1)
  cp "$RUNS/$latest/summary.json" "$RUNS/batch_$NAME/run$i.json" 2>/dev/null
  tail -2 "$RUNS/batch_$NAME/run$i.out"
done
python3 scripts/summarize_runs.py "$RUNS/batch_$NAME" "docs/results/$NAME.md"
