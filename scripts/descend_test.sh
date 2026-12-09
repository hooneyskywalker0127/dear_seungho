#!/usr/bin/env bash
# 계단 내리막 반복 점검: 2층에서 출발해 흔들리는 명령으로 계단을 내려오기를 N번 하고, 넘어지지 않은 횟수를 센다.
#   scripts/descend_test.sh <횟수> [정책.pt]
cd "$(dirname "$0")/.."
N=$1; POLICY=${2:+--policy $2}
clean=0
for i in $(seq 1 "$N"); do
  out=$(timeout -s KILL 200 scripts/sim.sh --headless --selftest --descend --jitter --no-ros $POLICY 2>&1 | grep -E "RESULT")
  echo "$i: ${out#*RESULT }"
  echo "$out" | grep -q "PASS.*넘어짐=0" && clean=$((clean + 1))
done
echo "무낙상 통과 $clean / $N"
