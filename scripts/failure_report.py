#!/usr/bin/env python3
"""반복 실행 묶음에서 실행마다 "무슨 일이 있었나"의 근거를 뽑는다 (실패 원인 분류용).

    scripts/failure_report.py /mnt/data2/dear_seungho/runs/batch_<이름> [--all]

실행별로: 결과, 미션 상태 전이, 넘어진 위치(시뮬 로그), 25초 넘게 멈춰 있던 자리(정답 궤적),
Nav2 오류 종류별 횟수, 취소·실패한 탐사 목표 수. 기본은 실패한 실행만, --all 이면 전부.
좌표는 월드 좌표 [m] (지도 좌표 + 출발점).
"""
import csv
import glob
import json
import os
import re
import sys

import numpy as np

batch, show_all = sys.argv[1], "--all" in sys.argv
runs_root = os.path.dirname(os.path.normpath(batch))
START = (-8.0, -8.0)
stamped = {open(f).read(): os.path.dirname(f) for f in glob.glob(f"{runs_root}/20*/summary.json")}
NAV = ["Controller patience exceeded", "Failed to make progress", "Failed to create a plan", "Robot is out of bounds", "Start occupied", "Goal occupied"]
for f in sorted(glob.glob(f"{batch}/run*.out"), key=lambda p: int(re.findall(r"run(\d+)", p)[-1])):
    name = os.path.basename(f)[:-4]
    js = f"{batch}/{name}.json"
    s = json.load(open(js)) if os.path.exists(js) else {}
    if s.get("success") and not show_all:
        continue
    stack = open(f"{batch}/{name}/stack.log", errors="ignore").read() if os.path.exists(f"{batch}/{name}/stack.log") else ""
    sim = open(f"{batch}/{name}/sim.log", errors="ignore").read() if os.path.exists(f"{batch}/{name}/sim.log") else ""
    print(f"== {name}: {'성공' if s.get('success') else '실패'}  끝 상태 {s.get('state')}  넘어짐 {s.get('falls')}  "
          f"미션 {s.get('mission_time_s')} s  발견 {s.get('time_to_find_s')} s  가방 오차 {s.get('target_error_m')}  출발지까지 {s.get('final_dist_to_start_m')} m")
    print("   상태:", " -> ".join(["WAIT"] + re.findall(r"상태: \w+ -> (\w+)", stack)), "|", (s.get("report") or "")[:40])
    for m in re.finditer(r"넘어짐 #(\d+)\s+t=([\d.]+)s\s+위치=\(([^)]*)\)", sim):
        print(f"   넘어짐 #{m.group(1)}: t={m.group(2)} s, 위치 ({m.group(3)})")
    nav = {k: stack.count(k) for k in NAV if k in stack}
    print(f"   Nav2 오류: {nav or '없음'}   탐사 목표 실패 {stack.count('목표 실패, 제외')}  좁아져 취소 {stack.count('자리가 좁아졌다')}  걸림 복구(시뮬) {sim.count('걸림 복구')}")
    d = stamped.get(open(js).read()) if os.path.exists(js) else None
    if d and os.path.exists(f"{d}/traj.csv"):
        rows = [r for r in csv.reader(open(f"{d}/traj.csv")) if r and r[0][:1].isdigit()]
        t = np.array([float(r[0]) for r in rows])
        P = np.array([[float(v) for v in r[1:4]] for r in rows])
        i = 0
        while i < len(t):
            j = i
            while j + 1 < len(t) and np.linalg.norm(P[j + 1, :2] - P[i, :2]) < 0.35:
                j += 1
            if t[j] - t[i] > 25 and rows[i][-1] not in ("WAIT", "DONE", "ABORT"):
                print(f"   멈춤 {t[j] - t[i]:.0f} s: t={t[i] - t[0]:.0f}~{t[j] - t[0]:.0f} s, 위치 ({P[i, 0] + START[0]:.2f}, {P[i, 1] + START[1]:.2f}), 높이 {P[i, 2]:.2f}, 상태 {rows[i][-1]}")
            i = j + 1
        print(f"   마지막 위치 ({P[-1, 0] + START[0]:.2f}, {P[-1, 1] + START[1]:.2f})")
