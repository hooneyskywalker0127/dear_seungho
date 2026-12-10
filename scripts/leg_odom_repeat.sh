#!/usr/bin/env bash
# 다리 오도메트리 반복 측정: 바닥 조건(마른 바닥, 마찰 0.15, 0.08)마다 시드를 바꿔 N번 걷고,
# 녹화를 미끄러짐 처리 켬/끔으로 다시 틀어 결과를 docs/results/leg_odom_runs/ 에 남긴다.
#   scripts/leg_odom_repeat.sh <횟수>        (모으기: scripts/repeat_stats.py)
cd "$(dirname "$0")/.."
export DS_DATA=${DS_DATA:-$PWD/data}   # 큰 파일(rosbag, 실행 기록, 가중치, venv) 폴더
B=$DS_DATA/bags; OUT=docs/results/leg_odom_runs; mkdir -p $OUT
R="8.5,5.0;8.5,-1.5;8.5,4.0;8.5,-1.5;8.5,4.0"   # 미끄러운 구역을 네 번 지나는 왕복
export TOPICS="/clock /imu /joint_states /foot_forces /gt/odom /gt/info /tf_static"
for s in $(seq 1 "$1"); do for mu in dry 0.15 0.08; do
  [ $mu = dry ] && A="" || A="--slick $mu"
  DUR=400 scripts/record_selftest.sh rep_${mu}_$s $A --seed $s --route "$R"
done; done
source /opt/ros/jazzy/setup.bash
for s in $(seq 1 "$1"); do for mu in dry 0.15 0.08; do for sw in true false; do
  timeout 400 scripts/leg_odom_replay.sh $B/rep_${mu}_$s $B/rep_${mu}_${s}_$sw $sw
  timeout 200 python3 scripts/leg_odom_eval.py $B/rep_${mu}_${s}_$sw --out $OUT/${mu}_seed${s}_slip_$sw.json > /dev/null
  rm -rf $B/rep_${mu}_${s}_$sw
done; done; done
ls $OUT | wc -l
