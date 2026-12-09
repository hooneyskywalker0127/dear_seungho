#!/usr/bin/env python3
"""실행별 summary.json 들을 표(마크다운)로 모은다. 사용: summarize_runs.py <run*.json 이 있는 폴더> <출력.md>"""
import glob
import json
import os
import sys

import numpy as np

runs = [(os.path.basename(f)[:-5], json.load(open(f))) for f in sorted(glob.glob(os.path.join(sys.argv[1], "run*.json")))]
cols = [("success", "성공"), ("state", "끝 상태"), ("mission_time_s", "미션 시간 [s]"), ("time_to_find_s", "발견까지 [s]"),
        ("path_length_m", "이동 거리 [m]"), ("target_error_m", "목표 위치 오차 [m]"), ("ate_rmse_m", "SLAM 오차 ATE [m]"),
        ("falls", "넘어짐")]
lines = ["| 실행 | " + " | ".join(n for _, n in cols) + " |", "|---|" + "---|" * len(cols)]
for name, s in runs:
    lines.append(f"| {name} | " + " | ".join(str(s.get(k, "-")) for k, _ in cols) + " |")
ok = [s for _, s in runs if s.get("success")]
mean = lambda k, src: f"{np.mean([s[k] for s in src if k in s]):.2f}" if any(k in s for s in src) else "-"
text = [f"# 반복 실행 결과 ({len(runs)}회)", "",
        f"성공 {len(ok)} / {len(runs)}회. 성공 = 목표 보고 + 위치 오차 0.5 m 이내 + 넘어짐 0회 + 출발지 1.5 m 안으로 실제 복귀.", "",
        f"성공한 실행의 평균: 미션 시간 {mean('mission_time_s', ok)} s, 목표 위치 오차 {mean('target_error_m', ok)} m, "
        f"SLAM 오차 {mean('ate_rmse_m', ok)} m.", "", *lines, ""]
open(sys.argv[2], "w").write("\n".join(text))
print("\n".join(text))
