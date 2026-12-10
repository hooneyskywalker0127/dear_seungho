#!/usr/bin/env python3
"""다리 오도메트리 평가 (오프라인, rosbag 직접 읽기).

    source /opt/ros/jazzy/setup.bash
    scripts/leg_odom_eval.py <bag> [--out docs/results/leg_odom.json]

1. 다리 속도 (관절 + 발 접촉 -> 몸통 속도)를 시뮬 정답 속도와 비교한다. 미끄러짐 처리를 켠 것과 끈 것.
2. 미끄러짐 판정이 실제 미끄러운 바닥 위에서 나오는지 (정답 위치로 구역을 나눠 비율을 센다).
3. bag 에 EKF 출력(/leg_odom/odom, robot_localization)이 있으면 주행 거리 대비 위치 오차도 낸다.
"""

import argparse
import json
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "../ros2_ws/src/seungho/seungho"))
from leg_odom_node import LEGS, SlipMonitor, body_velocity  # noqa: E402

SLICK = (6.6, 9.9, -0.5, 1.5)   # sim/run_sim.py 의 SLICK_BOX (월드 좌표)

p = argparse.ArgumentParser()
p.add_argument("bag")
p.add_argument("--out", default=None)
args = p.parse_args()

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
want = ["/joint_states", "/foot_forces", "/imu", "/gt/odom", "/leg_odom/odom"]
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in want}
reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
gyro, forces, gt, order = np.zeros(3), np.zeros(4), None, None
rows, ekf = [], []   # rows: 시각, 정답 xy, 정답 속도(3), 켠 속도(3), 끈 속도(3), 표준편차, 미끄러짐
while reader.has_next():
    topic, data, _ = reader.read_next()
    m = deserialize_message(data, types[topic])
    if topic == "/imu":
        gyro = np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
    elif topic == "/foot_forces":
        forces = np.array(m.data)
    elif topic == "/gt/odom":
        pp, v = m.pose.pose.position, m.twist.twist.linear
        gt = (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, pp.x, pp.y, pp.z, v.x, v.y, v.z)
    elif topic == "/leg_odom/odom":
        pp = m.pose.pose.position
        ekf.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, pp.x, pp.y, pp.z))
    elif gt is not None:
        if order is None:
            order = [m.name.index(f"{leg}_{j}_joint") for leg in LEGS for j in ("hip", "thigh", "calf")]
        q, dq = np.array(m.position)[order].reshape(4, 3), np.array(m.velocity)[order].reshape(4, 3)
        on, sigma, slip, n = body_velocity(q, dq, gyro, forces)
        off = body_velocity(q, dq, gyro, forces, slip_weighting=False)[0]
        if on is not None:
            rows.append([*gt, *on, *off, sigma, slip])
R = np.array(rows, float)
t, xy, v_gt, v_on, v_off, sigma, slip = R[:, 0], R[:, 1:3], R[:, 4:7], R[:, 7:10], R[:, 10:13], R[:, 13], R[:, 14] > 0
mon = SlipMonitor()
slippery = np.array([mon(bool(f)) for f in slip])
in_slick = (xy[:, 0] > SLICK[0]) & (xy[:, 0] < SLICK[1]) & (xy[:, 1] > SLICK[2]) & (xy[:, 1] < SLICK[3])
rmse = lambda a, b, k: float(np.sqrt(np.mean(np.sum((a[k] - b[k]) ** 2, axis=1)))) if k.any() else None
# 공분산을 반영한 평균이 EKF 가 실제로 쓰는 양이다: 0.5초 창에서 1/분산 가중 평균한 속도의 오차
win = 25
w = 1.0 / sigma ** 2
sm = lambda a, ww: np.stack([np.convolve(a[:, i] * ww, np.ones(win), "same") / np.convolve(ww, np.ones(win), "same") for i in range(3)], 1)
gt_s, on_s, off_s = sm(v_gt, np.ones(len(t))), sm(v_on, w), sm(v_off, np.ones(len(t)))
res = {"bag": args.bag, "samples": len(t), "duration_s": round(float(t[-1] - t[0]), 1),
       "time_on_slick_s": round(float(in_slick.sum() * 0.02), 1),
       "slip_flag_rate_on_slick": round(float(slip[in_slick].mean()), 3) if in_slick.any() else None,
       "slip_flag_rate_elsewhere": round(float(slip[~in_slick].mean()), 3),
       "slippery_floor_alarm_time_on_slick": round(float(slippery[in_slick].mean()), 3) if in_slick.any() else None,
       "slippery_floor_alarm_time_elsewhere": round(float(slippery[~in_slick].mean()), 3),
       "velocity_rmse_m_s": {}}
for name, k in (("all", np.ones(len(t), bool)), ("on_slick", in_slick), ("elsewhere", ~in_slick)):
    res["velocity_rmse_m_s"][name] = {
        "raw_slip_handling_on": rmse(v_on, v_gt, k), "raw_slip_handling_off": rmse(v_off, v_gt, k),
        "smoothed_0.5s_on": rmse(on_s, gt_s, k), "smoothed_0.5s_off": rmse(off_s, gt_s, k)}
if ekf:  # 위치: EKF 는 자기 출발점이 원점이므로 출발 자세만 맞춰(첫 2초) 비교한다
    from eval_node import rigid_align  # noqa: E402

    E = np.array(ekf)
    G = np.stack([np.interp(E[:, 0], R[:, 0], R[:, i]) for i in (1, 2, 3)], 1)
    head = E[:, 0] < E[0, 0] + 5.0
    Rm, tm = rigid_align(E[head, 1:], G[head])
    err = np.linalg.norm(E[:, 1:] @ Rm.T + tm - G, axis=1)
    dist = float(np.sum(np.linalg.norm(np.diff(G[:, :2], axis=0), axis=1)))
    P = E[:, 1:] @ Rm.T + tm
    res["ekf_position"] = {"distance_m": round(dist, 1), "path_ratio": round(float(np.sum(np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1))) / dist, 3), "final_error_m": round(float(err[-1]), 2),
                           "max_error_m": round(float(err.max()), 2), "drift_percent_of_distance": round(100 * float(err[-1]) / dist, 2)}
print(json.dumps(res, indent=2, ensure_ascii=False))
if args.out:
    with open(os.path.join(HERE, "..", args.out), "w") as f:
        json.dump(res, f, indent=2, ensure_ascii=False)
