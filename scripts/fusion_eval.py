#!/usr/bin/env python3
"""라이다-카메라 퓨전 정확도 평가 (오프라인, rosbag 직접 읽기).

녹화된 영상·LiDAR·SLAM 위치로 검출+퓨전을 다시 돌려, 확정된 물체의 3D 위치를 시뮬 정답과 비교한다.
카메라-LiDAR 외부 파라미터(캘리브레이션)에 일부러 오차를 넣어 민감도도 잰다.

    source /opt/ros/jazzy/setup.bash
    data/venv/bin/python scripts/fusion_eval.py <bag> [--until 시뮬초] \
        [--yaw-err 0 1 2 5] [--shift-err 0.0] [--out docs/results/fusion.json]

--yaw-err   카메라-LiDAR 회전 오차 [도] (카메라 세로축 기준). 여러 값을 주면 각각 평가한다.
--shift-err 카메라-LiDAR 위치 오차 [m] (카메라 가로 방향)

정답과의 비교: SLAM 지도 좌표계는 정답(world)과 원점·기울기가 다르므로, 주행 궤적으로 두 좌표계를
정렬(강체 정렬)한 뒤 물체 위치를 비교한다. 물체는 가장 가까운 정답 물체와 짝짓는다.
"""

import argparse
import json
import os
import sys

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.environ.get("DS_DATA", os.path.join(HERE, "../data"))   # 큰 파일(rosbag, 가중치, 캐시) 폴더
sys.path.insert(0, os.path.join(HERE, "../ros2_ws/src/seungho/seungho"))
from detect_fuse_node import OTHER_CLASSES, Tracks, box_to_point, color_fraction, parse_target, project  # noqa: E402
from eval_node import rigid_align  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("bag")
p.add_argument("--until", type=float, default=1e9, help="시뮬 시간 이 시각까지만 사용")
p.add_argument("--yaw-err", type=float, nargs="+", default=[0.0])
p.add_argument("--shift-err", type=float, default=0.0)
p.add_argument("--target", default="red bag")
p.add_argument("--every", type=int, default=2, help="영상 몇 장마다 한 번 처리")
p.add_argument("--out", default=None)
args = p.parse_args()


def quat_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def stamp(h):
    return h.stamp.sec * 10 ** 9 + h.stamp.nanosec


# ---- 1. bag 읽기 -------------------------------------------------------------
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
want = ["/image_raw", "/points", "/camera_info", "/tf", "/tf_static", "/gt/odom", "/gt/info"]
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in want}
reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
images, clouds, poses, static, gt, info, K = {}, {}, {}, {}, [], None, None
n_img = 0
while reader.has_next():
    topic, data, _ = reader.read_next()
    m = deserialize_message(data, types[topic])
    if topic == "/tf_static":
        for t in m.transforms:
            static[t.child_frame_id] = (quat_R(t.transform.rotation), np.array(
                [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z]))
    elif topic == "/tf":
        for t in m.transforms:
            if t.header.frame_id == "odom" and t.child_frame_id == "base_link":
                tr = t.transform.translation
                poses[stamp(t.header)] = (quat_R(t.transform.rotation), np.array([tr.x, tr.y, tr.z]))
    elif topic == "/camera_info":
        K = np.array(m.k).reshape(3, 3)
    elif topic == "/gt/info":
        info = json.loads(m.data)
    elif topic == "/gt/odom":
        gt.append((stamp(m.header), m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z))
    elif stamp(m.header) * 1e-9 <= args.until:
        if topic == "/points":
            raw = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)
            clouds[stamp(m.header)] = raw[:, :12].copy().view(np.float32).reshape(-1, 3)
        else:
            n_img += 1
            if n_img % args.every == 0:
                images[stamp(m.header)] = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3).copy()
gt = np.array(gt, float)
keys = sorted(k for k in images if k in clouds and k in poses)
print(f"영상 {len(images)}장 중 LiDAR·위치가 같은 시각에 있는 것 {len(keys)}장")

# ---- 2. SLAM 지도 -> 정답 좌표 정렬 (주행 궤적으로) ----------------------------
pk = np.array(sorted(k for k in poses if k * 1e-9 <= args.until))
est_traj = np.array([poses[k][1] for k in pk])
gt_traj = np.stack([np.interp(pk, gt[:, 0], gt[:, i]) for i in (1, 2, 3)], axis=1)
R_wm, t_wm = rigid_align(est_traj, gt_traj)
print(f"궤적 정렬 후 SLAM 오차(ATE RMSE) {np.sqrt(np.mean(np.sum((est_traj @ R_wm.T + t_wm - gt_traj) ** 2, axis=1))):.3f} m")
props = {n: np.array(v) for n, v in info["props"].items()}

# ---- 3. 검출 한 번만 돌려 두고, 퓨전은 캘리브레이션 오차별로 반복 ---------------
from ultralytics import YOLOWorld  # noqa: E402

os.makedirs(os.path.join(DATA, "weights"), exist_ok=True)
os.chdir(os.path.join(DATA, "weights"))
color, noun = parse_target(args.target)
classes = [noun] + [c for c in OTHER_CLASSES if c != noun]
model = YOLOWorld("yolov8s-worldv2.pt")
model.set_classes(classes)
dets = {}
for k in keys:
    rgb = images[k]
    res = model.predict(rgb[..., ::-1], conf=0.15, verbose=False)[0]
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    out = []
    for box, cls, conf in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.cls.cpu().numpy(), res.boxes.conf.cpu().numpy()):
        x0, y0, x1, y1 = box.astype(int)
        if min(x1 - x0, y1 - y0) < 16:
            continue
        patch = hsv[y0 + (y1 - y0) // 4:y1 - (y1 - y0) // 4, x0 + (x1 - x0) // 4:x1 - (x1 - x0) // 4]
        out.append((box, classes[int(cls)], float(conf), bool(color) and color_fraction(patch, color) > 0.25))
    dets[k] = out
print(f"검출 상자 {sum(len(v) for v in dets.values())}개")

R_bl, t_bl = static["lidar_link"]        # base <- lidar
R_bc, t_bc = static["camera_optical"]    # base <- camera
results = []
for yaw_err in args.yaw_err:
    a = np.radians(yaw_err)
    R_err = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])  # 카메라 세로(y)축 회전
    R_cl = R_err @ R_bc.T @ R_bl                                   # camera <- lidar (오차 포함)
    t_cl = R_err @ (R_bc.T @ (t_bl - t_bc)) + [args.shift_err, 0, 0]
    tracks = Tracks()
    for k in keys:
        pts_cam = clouds[k] @ R_cl.T + t_cl
        uv, front = project(pts_cam, K)
        R_mb, t_mb = poses[k]
        for box, label, conf, color_ok in dets[k]:
            pc = box_to_point(pts_cam, uv, front, box)
            if pc is None or np.linalg.norm(pc) > 6.0:
                continue
            r = np.linalg.norm(pc)
            pc = pc * (1.0 + min(0.5 * min(box[2] - box[0], box[3] - box[1]) / K[0, 0] * r, 0.4) / r)
            # 지도 좌표로 보낼 때는 "진짜" 카메라 위치를 쓴다: 오차는 카메라-LiDAR 사이에만 있다고 가정
            tracks.add(R_mb @ (R_bc @ pc + t_bc) + t_mb, label, conf, color_ok)
    rows = []
    for t in tracks.items:
        state, why = tracks.verdict(t, noun, color)
        if state == "pending":
            continue
        pw = R_wm @ t["pos"] + t_wm
        name = min(props, key=lambda n: np.linalg.norm(props[n] - pw))
        rows.append({"label": Tracks.label(t), "verdict": state, "why": why, "n": t["n"], "nearest_gt": name,
                     "error_m": round(float(np.linalg.norm(props[name] - pw)), 3)})
    errs = [r["error_m"] for r in rows]
    mean = float(np.mean(errs)) if errs else float("nan")
    gross = sum(e > 0.5 for e in errs)
    print(f"\n회전 오차 {yaw_err:g} 도, 위치 오차 {args.shift_err:g} m: 확정 물체 {len(rows)}개, "
          f"평균 위치 오차 {mean:.3f} m, 최대 {max(errs, default=float('nan')):.2f} m, 0.5 m 넘게 틀린 것 {gross}개")
    for r in rows:
        print(f"   {r['verdict']:8s} {r['label']:18s} -> {r['nearest_gt']:18s} 오차 {r['error_m']:.2f} m  (관측 {r['n']}회)  {r['why']}")
    results.append({"yaw_err_deg": yaw_err, "shift_err_m": args.shift_err, "confirmed": len(rows),
                    "mean_error_m": None if not errs else round(mean, 3), "max_error_m": max(errs, default=None),
                    "gross_errors": gross, "objects": rows})
if args.out:
    os.makedirs(os.path.dirname(os.path.abspath(os.path.join(HERE, "..", args.out))), exist_ok=True)
    with open(os.path.join(HERE, "..", args.out), "w") as f:
        json.dump({"bag": args.bag, "until_s": args.until, "frames": len(keys), "results": results}, f, indent=2, ensure_ascii=False)
