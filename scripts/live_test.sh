#!/usr/bin/env bash
# 라이브 통합 시험: 시뮬 + 자율 스택을 <초> 동안 돌리고 지도 그림과 주요 로그를 남긴 뒤 전부 정리한다.
#   scripts/live_test.sh <초> <출력폴더> [스택 인자...]      예: scripts/live_test.sh 300 /tmp/t1 source:=gt
#   환경변수 SIM_ARGS 로 시뮬 인자 추가, BAG=<이름> 이면 rosbag 녹화, PAUSE_TRAIN=1 이면 그동안 학습 일시정지,
#   STOP_ON_FALL=1 이면 넘어지는 즉시 끝낸다 (넘어짐 = 실패인 반복 측정에서 시간을 아낀다).
cd "$(dirname "$0")/.."
export DS_DATA=${DS_DATA:-$PWD/data}   # 큰 파일(rosbag, 실행 기록, 가중치, venv) 폴더
DUR=$1; OUT=$2; shift 2
mkdir -p "$OUT"; echo $$ > "$OUT/pid"   # 중간에 멈추려면: kill $(cat <출력폴더>/pid)
scripts/kill_all.sh
TP=$(pgrep -f "rsl_rl/[t]rain.py" | head -1)
[ -n "$PAUSE_TRAIN" ] && [ -n "$TP" ] && kill -STOP "$TP"
trap 'scripts/kill_all.sh; [ -n "$TP" ] && kill -CONT "$TP" 2>/dev/null; pkill -TERM -f "[r]os2 bag record"; sleep 3' EXIT
setsid scripts/sim.sh --headless $SIM_ARGS > "$OUT/sim.log" 2>&1 &
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
timeout 240 bash -c 'until timeout 3 ros2 topic list 2>/dev/null | grep -q /points; do sleep 4; done' || { echo "시뮬이 안 떴다"; tail -5 "$OUT/sim.log"; exit 1; }
[ -n "$BAG" ] && { rm -rf "$DS_DATA/bags/$BAG"; setsid ros2 bag record -s mcap -o "$DS_DATA/bags/$BAG" ${BAG_TOPICS:--a} > "$OUT/bag.log" 2>&1 & }
setsid scripts/stack.sh "$@" > "$OUT/stack.log" 2>&1 &
END=$((SECONDS + DUR))
while [ $SECONDS -lt $END ]; do
  sleep 5
  grep -q -e "상태: .* -> DONE" -e "상태: .* -> ABORT" "$OUT/stack.log" && { echo "미션 종료"; sleep 5; break; }
  pgrep -f "[r]un_sim.py" > /dev/null || { echo "시뮬이 죽었다"; break; }
  [ -n "$STOP_ON_FALL" ] && grep -q "넘어짐 #" "$OUT/sim.log" && { echo "넘어짐: 실패로 보고 종료"; sleep 15; break; }
done
timeout 15 python3 scripts/map_to_png.py "$OUT/map.png"
timeout 6 ros2 topic echo /gt/odom --once --field pose.pose.position 2>&1 | head -3 | tr '\n' ' '; echo
grep -E "상태|프런티어|목표 실패|REJECTED|TARGET|FOUND|Failed|결과" "$OUT/stack.log" | sed 's/\[[0-9.]*\] //' | cut -c1-200 | tail -${TAIL:-25}
grep -E "넘어짐|Traceback" "$OUT/sim.log" | tail -3
