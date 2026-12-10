#!/usr/bin/env python3
"""반복 측정을 평균±표준편차로 모은다 -> docs/results/repeat_stats.md

    scripts/repeat_stats.py
입력: docs/results/leg_odom_runs/<바닥>_seed<n>_slip_<true|false>.json  (scripts/leg_odom_repeat.sh)
      data/runs/batch_runs_event/run*.json            (돌발 상황 미션 반복)
"""
import glob
import json
import os

import numpy as np

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
DATA = os.environ.get("DS_DATA", os.path.join(HERE, "data"))
ms = lambda v, d=2: f"{np.mean(v):.{d}f} ± {np.std(v):.{d}f}" if len(v) else "-"
out = ["# 반복 측정 (평균 ± 표준편차)", ""]

out += ["## 다리 오도메트리 (같은 왕복 경로 22 m, 시드만 바꿈)", "",
        "| 바닥 | 횟수 | 경보 시간 비율: 구역 안 | 구역 밖 | 구역 안 속도 오차 켬 [m/s] | 끔 | EKF 최대 위치 오차 켬 [m] | 끔 | EKF 최종 위치 오차 켬 [m] | 끔 | 추정 주행 거리 / 실제, 켬 | 끔 |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|"]
for mu, name in (("dry", "마른 바닥"), ("0.15", "마찰 0.15"), ("0.08", "마찰 0.08")):
    on = [json.load(open(f)) for f in sorted(glob.glob(f"{HERE}/docs/results/leg_odom_runs/{mu}_seed*_slip_true.json"))]
    off = [json.load(open(f)) for f in sorted(glob.glob(f"{HERE}/docs/results/leg_odom_runs/{mu}_seed*_slip_false.json"))]
    if not on:
        continue
    g = lambda rs, *k: [__import__("functools").reduce(lambda d, x: d[x], k, r) for r in rs if "ekf_position" in r]
    out.append(f"| {name} | {len(on)} | {ms(g(on, 'slippery_floor_alarm_time_on_slick'))} | {ms(g(on, 'slippery_floor_alarm_time_elsewhere'))} | "
               f"{ms(g(on, 'velocity_rmse_m_s', 'on_slick', 'smoothed_0.5s_on'), 3)} | {ms(g(on, 'velocity_rmse_m_s', 'on_slick', 'smoothed_0.5s_off'), 3)} | "
               f"{ms(g(on, 'ekf_position', 'max_error_m'))} | {ms(g(off, 'ekf_position', 'max_error_m'))} | "
               f"{ms(g(on, 'ekf_position', 'final_error_m'))} | {ms(g(off, 'ekf_position', 'final_error_m'))} | "
               f"{ms(g(on, 'ekf_position', 'path_ratio'), 3)} | {ms(g(off, 'ekf_position', 'path_ratio'), 3)} |")

runs = [json.load(open(f)) for f in sorted(glob.glob(os.path.join(DATA, "runs/batch_runs_event/run*.json")))]
if runs:
    ev = lambda r, name: [e["after_s"] for e in r.get("events", []) if e["event"] == name][:1]
    ok = [r for r in runs if r.get("success")]
    out += ["", f"## 돌발 상황 미션 (미끄러운 바닥 0.15 + 셔터, {len(runs)}회)", "",
            f"성공 {len(ok)} / {len(runs)}회. 아래 값은 해당 값이 있는 실행 전체의 평균 ± 표준편차 (괄호는 횟수).", "", "| 항목 | 값 |", "|---|---|"]
    for label, vals in (("미션 시간 [s] (성공한 실행)", [r["mission_time_s"] for r in ok]),
                        ("가방 발견까지 [s]", [r["time_to_find_s"] for r in runs if "time_to_find_s" in r]),
                        ("가방 3D 위치 오차 [m]", [r["target_error_m"] for r in runs if "target_error_m" in r]),
                        ("SLAM 궤적 오차 ATE [m]", [r["ate_rmse_m"] for r in runs if "ate_rmse_m" in r]),
                        ("셔터가 닫힌 뒤 지도에 나타나기까지 [s]", sum((ev(r, "map shows the shutter") for r in runs), [])),
                        ("셔터가 열린 뒤 지도에서 지워지기까지 [s]", sum((ev(r, "map cleared the shutter") for r in runs), [])),
                        ("미끄러운 바닥 경보 횟수", [r.get("slippery_floor_alarms", 0) for r in runs]),
                        ("넘어짐 횟수", [r.get("falls", 0) for r in runs])):
        out.append(f"| {label} | {ms(vals)} ({len(vals)}) |")
open(f"{HERE}/docs/results/repeat_stats.md", "w").write("\n".join(out) + "\n")
print("\n".join(out))
