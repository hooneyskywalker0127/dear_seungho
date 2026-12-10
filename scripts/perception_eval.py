#!/usr/bin/env python3
"""객체 인지 수치화 (오프라인, rosbag 직접 읽기): 오검출률, 미검출률, 확정에 드는 프레임 수와 시간, 위치 오차.

    source /opt/ros/jazzy/setup.bash
    data/venv/bin/python scripts/perception_eval.py <bag> [<bag> ...] [--out docs/results/perception.json]

프레임마다 "정답으로는 무엇이 보여야 하는가"를 먼저 정한다: 시뮬 정답 자세로 물체 중심을 카메라에 투영해
화면 안이고 6 m 이내인 물체에 대해, 물체 상자 안에 고르게 찍은 점들 중 벽·바닥·가림판에 가려 안 보이는
점의 비율을 "가려짐"으로 센다. 가려짐이 75 % 미만이면 "보이는 프레임"이다. 그 위에서
  미검출률   가방이 보이는 프레임 중, 가방 자리(1 m 이내)에 "빨간 가방" 관측이 하나도 안 나온 비율
  가려짐별   가려짐 0 / 30 / 60 % 구간으로 나눈 미검출률과 한 프레임 관측의 3D 위치 오차
  오검출률   가방이 아닌 물체가 보이는 프레임 중, 그 물체 자리에 "빨간 가방" 관측이 나온 비율 (물체별)
  확정 N     같은 자리 관측이 N번 쌓여야 목표로 확정한다. N을 바꿔 가며 확정까지 걸린 시간,
             확정 순간의 위치 오차, 잘못 확정된 목표 수를 본다 (정확도와 속도의 맞바꿈)
위치는 SLAM 자세(/tf)가 bag 에 있으면 그것으로, 없으면 정답 자세로 지도에 올린다 (없을 때는 퓨전만의 오차).
검출 결과는 bag 별로 data/cache 에 저장해 다시 돌릴 때 재사용한다.
"""

import argparse
import json
import os
import pickle
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.environ.get("DS_DATA", os.path.join(HERE, "../data"))   # 큰 파일(rosbag, 가중치, 캐시) 폴더
sys.path.insert(0, os.path.join(HERE, "../ros2_ws/src/seungho/seungho"))
sys.path.insert(0, os.path.join(HERE, "../sim"))
from detect_fuse_node import OTHER_CLASSES, Tracks, box_to_point, color_fraction, parse_target, project  # noqa: E402
from eval_node import rigid_align  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("bags", nargs="+")
p.add_argument("--target", default="red bag")
p.add_argument("--confirm", type=int, nargs="+", default=[1, 2, 3, 5, 8, 12, 20])
p.add_argument("--out", default=None)
p.add_argument("--conf-floor", type=float, default=0.15, help="검출기를 돌릴 때의 최저 신뢰도. 정밀도-재현율 곡선을 그리려면 0.01 처럼 낮게")
p.add_argument("--pr", default=None, help="정밀도-재현율 곡선 PNG (docs/img/...). --conf-floor 를 낮춰서 쓴다")
args = p.parse_args()
COLOR, NOUN = parse_target(args.target)
MAX_DIST, NEAR = 6.0, 1.0
CONF = 0.15   # 노드가 쓰는 검출 신뢰도 임계값 (detect_fuse_node 의 conf). 아래 수치는 전부 이 값 기준
CACHE = os.path.join(DATA, "cache")


def quat_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def stamp(h):
    return h.stamp.sec * 10 ** 9 + h.stamp.nanosec


def open_bag(bag, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in topics}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    while r.has_next():
        topic, data, _ = r.read_next()
        yield topic, deserialize_message(data, types[topic])


def detect(bag):
    """bag -> {"frames": [(시각ns, [(종류, 점수, 색 일치, 카메라 좌표 위치)])], "gt": ..., "slam": ..., "static": ..., "K": ..., "info": ...}"""
    cache = os.path.join(CACHE, os.path.basename(os.path.normpath(bag)) + f"_{NOUN}" + ("" if args.conf_floor == 0.15 else f"_c{args.conf_floor}") + ".pkl")
    if os.path.exists(cache):
        return pickle.load(open(cache, "rb"))
    import cv2
    from ultralytics import YOLOWorld

    out = {"frames": [], "gt": [], "slam": {}, "static": {}, "K": None, "info": None}
    os.makedirs(os.path.join(DATA, "weights"), exist_ok=True)
    cwd = os.getcwd()
    os.chdir(os.path.join(DATA, "weights"))
    classes = [NOUN] + [c for c in OTHER_CLASSES if c != NOUN]
    model = YOLOWorld("yolov8s-worldv2.pt")
    model.set_classes(classes)
    os.chdir(cwd)
    clouds, R_cl, t_cl = {}, None, None
    for topic, m in open_bag(bag, ["/image_raw", "/points", "/camera_info", "/tf", "/tf_static", "/gt/odom", "/gt/info"]):
        if topic == "/tf_static":
            for t in m.transforms:
                q, tr = t.transform.rotation, t.transform.translation
                out["static"][t.child_frame_id] = (quat_R(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z]))
            if {"lidar_link", "camera_optical"} <= set(out["static"]):
                (R_bl, t_bl), (R_bc, t_bc) = out["static"]["lidar_link"], out["static"]["camera_optical"]
                R_cl, t_cl = R_bc.T @ R_bl, R_bc.T @ (t_bl - t_bc)
        elif topic == "/tf":
            for t in m.transforms:
                if t.header.frame_id == "odom" and t.child_frame_id == "base_link":
                    q, tr = t.transform.rotation, t.transform.translation
                    out["slam"][stamp(t.header)] = (quat_R(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z]))
        elif topic == "/camera_info":
            out["K"] = np.array(m.k).reshape(3, 3)
        elif topic == "/gt/info":
            out["info"] = json.loads(m.data)
        elif topic == "/gt/odom":
            pp, q = m.pose.pose.position, m.pose.pose.orientation
            out["gt"].append((stamp(m.header), pp.x, pp.y, pp.z, q.x, q.y, q.z, q.w))
        elif topic == "/points":
            clouds[stamp(m.header)] = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)[:, :12].copy().view(np.float32).reshape(-1, 3)
            for k in sorted(clouds)[:-5]:
                del clouds[k]
        elif stamp(m.header) in clouds and out["K"] is not None and R_cl is not None:
            K = out["K"]
            rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            pts_cam = clouds[stamp(m.header)] @ R_cl.T + t_cl
            uv, front = project(pts_cam, K)
            hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
            res = model.predict(rgb[..., ::-1], conf=args.conf_floor, verbose=False)[0]
            obs = []
            for box, cls, conf in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.cls.cpu().numpy(), res.boxes.conf.cpu().numpy()):
                x0, y0, x1, y1 = box.astype(int)
                if min(x1 - x0, y1 - y0) < 16:
                    continue
                pc = box_to_point(pts_cam, uv, front, box)
                if pc is None:
                    continue
                r = np.linalg.norm(pc)
                pc = pc * (1.0 + min(0.5 * min(x1 - x0, y1 - y0) / K[0, 0] * r, 0.4) / r)   # 표면 -> 중심 (노드와 같은 보정)
                if np.linalg.norm(pc) > MAX_DIST:
                    continue
                patch = hsv[y0 + (y1 - y0) // 4:y1 - (y1 - y0) // 4, x0 + (x1 - x0) // 4:x1 - (x1 - x0) // 4]
                obs.append((classes[int(cls)], float(conf), bool(COLOR) and color_fraction(patch, COLOR) > 0.25, pc))
            out["frames"].append((stamp(m.header), obs))
    os.makedirs(CACHE, exist_ok=True)
    pickle.dump(out, open(cache, "wb"))
    return out


def evaluate(bag):
    import trimesh
    import warehouse

    d = detect(bag)
    K, (R_bc, t_bc) = d["K"], d["static"]["camera_optical"]
    gt = np.array(d["gt"], float)
    props = {n: np.array(v) for n, v in d["info"]["props"].items()}
    world = sum(warehouse.build_meshes(), [])
    if d["info"].get("occluder"):
        world.append(warehouse._box(*d["info"]["occluder"]))
    world = trimesh.util.concatenate(world)
    samples = {}   # 물체 상자 안에 고르게 찍은 점들 (가려짐 계산용)
    for n, (_, (x, y), z0, yaw, _, (sx, sy, sz)) in warehouse.PROPS.items():
        g = np.stack(np.meshgrid(np.linspace(-0.4, 0.4, 5), np.linspace(-0.4, 0.4, 5), np.linspace(0.15, 0.85, 3)), -1).reshape(-1, 3)
        c, s_ = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
        gx, gy = g[:, 0] * sx, g[:, 1] * sy
        samples[n] = np.stack([x + c * gx - s_ * gy, y + s_ * gx + c * gy, z0 + g[:, 2] * sz], axis=1)
    use_slam = len(d["slam"]) > 100
    if use_slam:   # SLAM 지도 -> 정답 좌표 (주행 궤적으로 강체 정렬)
        pk = np.array(sorted(d["slam"]))
        est = np.array([d["slam"][k][1] for k in pk])
        R_wm, t_wm = rigid_align(est, np.stack([np.interp(pk, gt[:, 0], gt[:, i]) for i in (1, 2, 3)], axis=1))
    frames = []   # (시각 s, {물체: (거리, 가려짐 비율)} 보이는 것, [(종류, 색, 정답 좌표 위치)])
    for k, obs in d["frames"]:
        g = gt[np.searchsorted(gt[:, 0], k).clip(0, len(gt) - 1)]
        R_wb, t_wb = quat_R(*g[4:8]), g[1:4]
        cam = R_wb @ t_bc + t_wb
        if use_slam:
            if k not in d["slam"]:
                continue
            R_mb, t_mb = d["slam"][k]
            to_world = lambda pc: R_wm @ (R_mb @ (R_bc @ pc + t_bc) + t_mb) + t_wm
        else:
            to_world = lambda pc: R_wb @ (R_bc @ pc + t_bc) + t_wb
        visible = {}
        for n, c in props.items():
            pc = R_bc.T @ (R_wb.T @ (c - t_wb) - t_bc)
            dist = np.linalg.norm(pc)
            if pc[2] < 0.2 or dist > MAX_DIST:
                continue
            u, v = K[0, 0] * pc[0] / pc[2] + K[0, 2], K[1, 1] * pc[1] / pc[2] + K[1, 2]
            if not (20 < u < 2 * K[0, 2] - 20 and 20 < v < 2 * K[1, 2] - 20):
                continue
            S = samples[n]
            ds = np.linalg.norm(S - cam, axis=1)
            loc, ray, _ = world.ray.intersects_location(np.tile(cam, (len(S), 1)), (S - cam) / ds[:, None], multiple_hits=False)
            blocked = np.zeros(len(S), bool)
            blocked[ray] = np.linalg.norm(loc - cam, axis=1) < ds[ray] - 0.03
            if blocked.mean() < 0.75:
                visible[n] = (float(dist), float(blocked.mean()))
        allobs = [(lab, col, to_world(pc), conf) for lab, conf, col, pc in obs]
        frames.append((k * 1e-9, visible, [o[:3] for o in allobs if o[3] >= CONF], allobs))

    bag_c = props["red_bag"]
    vote = lambda o: o[0] == NOUN and (o[1] or COLOR is None)      # "빨간 가방"이라는 관측
    near = lambda o, n: np.linalg.norm(o[2] - props[n]) < NEAR
    vis_bag = [f for f in frames if "red_bag" in f[1]]
    res = {"bag": bag, "pose": "slam" if use_slam else "simulator truth", "frames": len(frames),
           "target_visible_frames": len(vis_bag)}
    if vis_bag:
        hit = [any(vote(o) and near(o, "red_bag") for o in f[2]) for f in vis_bag]
        res["miss_rate"] = round(1 - float(np.mean(hit)), 3)
        res["miss_rate_by_distance"] = {}
        for lo, hi in ((0, 2), (2, 4), (4, 6)):
            k = [h for h, f in zip(hit, vis_bag) if lo <= f[1]["red_bag"][0] < hi]
            if k:
                res["miss_rate_by_distance"][f"{lo}-{hi} m"] = {"frames": len(k), "miss_rate": round(1 - float(np.mean(k)), 3)}
        res["by_occlusion"] = {}
        for name, lo, hi in (("0 % (0-15)", 0.0, 0.15), ("30 % (15-45)", 0.15, 0.45), ("60 % (45-75)", 0.45, 0.75)):
            fs = [(h, f) for h, f in zip(hit, vis_bag) if lo <= f[1]["red_bag"][1] < hi]
            if fs:
                err = [np.linalg.norm(o[2] - bag_c) for _, f in fs for o in f[2] if vote(o) and near(o, "red_bag")]
                res["by_occlusion"][name] = {
                    "frames": len(fs), "miss_rate": round(1 - float(np.mean([h for h, _ in fs])), 3),
                    "single_frame_error_m": {"median": round(float(np.median(err)), 3), "p90": round(float(np.percentile(err, 90)), 3)} if err else None}
    res["_pr"] = [("red_bag" in f[1] and f[1]["red_bag"][0] < 3.0 and f[1]["red_bag"][1] < 0.15,
               [(o[3], o[1], bool(np.linalg.norm(o[2] - bag_c) < NEAR)) for o in f[3] if o[0] == NOUN]) for f in frames]
    if vis_bag:
        res["_rows"] = [(f[1]["red_bag"][0], f[1]["red_bag"][1], h,
                         [float(np.linalg.norm(o[2] - bag_c)) for o in f[2] if vote(o) and near(o, "red_bag")]) for h, f in zip(hit, vis_bag)]
    res["false_votes"] = {}
    tot_v = tot_f = 0
    for n in props:
        if n == "red_bag":
            continue
        vis = [f for f in frames if n in f[1] and f[1][n][1] < 0.5]
        fp = sum(any(vote(o) and near(o, n) for o in f[2]) for f in vis)
        tot_v, tot_f = tot_v + len(vis), tot_f + fp
        if vis:
            res["false_votes"][n] = {"visible_frames": len(vis), "false_target_votes": fp, "rate": round(fp / len(vis), 3)}
    res["false_vote_rate_all_distractors"] = round(tot_f / tot_v, 4) if tot_v else None
    res["confirm_sweep"] = []
    # 시계는 가방이 처음 보인 프레임(또는 그보다 먼저 화면 가장자리에서 관측됐다면 그 프레임)부터 잰다
    seen = [f[0] for f in frames if "red_bag" in f[1] or any(vote(o) and near(o, "red_bag") for o in f[2])]
    t_first = seen[0] if seen else None
    for N in args.confirm:
        tracks, reported, row = Tracks(confirm=N), [], {"confirm_n": N}
        for t, _, obs, _ in frames:
            for lab, col, pw in obs:
                tr = tracks.add(pw, lab, 1.0, col)
                if tracks.verdict(tr, NOUN, COLOR)[0] == "target" and not tr.get("rep"):
                    tr["rep"] = True
                    reported.append((t, tr["pos"].copy()))
        true = [(t, pos) for t, pos in reported if np.linalg.norm(pos - bag_c) < NEAR]
        row["false_targets_confirmed"] = len(reported) - len(true)
        if true and t_first is not None:
            row["time_to_confirm_s"] = round(true[0][0] - t_first, 2)
            row["error_at_confirm_m"] = round(float(np.linalg.norm(true[0][1] - bag_c)), 3)
        res["confirm_sweep"].append(row)
    return res


results = [evaluate(b) for b in args.bags]
# 모든 bag 의 "가방이 보이는 프레임"을 합쳐 가려짐 x 거리로 나눈 표
pr = [r for res in results for r in res.pop("_pr", [])]
rows = [r for res in results for r in res.pop("_rows", [])]
pooled = {}
for oname, olo, ohi in (("occlusion 0 % (0-15)", 0.0, 0.15), ("occlusion 30 % (15-45)", 0.15, 0.45), ("occlusion 60 % (45-75)", 0.45, 0.75)):
    for dlo, dhi in ((0, 3), (3, 4), (4, 6)):
        k = [r for r in rows if olo <= r[1] < ohi and dlo <= r[0] < dhi]
        err = [e for r in k for e in r[3]]
        if k:
            pooled[f"{oname}, {dlo}-{dhi} m"] = {
                "frames": len(k), "miss_rate": round(1 - float(np.mean([r[2] for r in k])), 3),
                "single_frame_error_m_median": round(float(np.median(err)), 3) if err else None}
if len(results) > 1:
    results.append({"pooled_target_visible_frames": pooled})
if args.pr:
    # 검출 하나 = 검출기가 "가방"이라고 한 상자 (신뢰도 t 이상). 가방 자리(1 m 이내)면 맞음, 아니면 틀림.
    # 재현율의 분모는 "가방이 3 m 안에서 가려짐 없이 보이는 프레임". 색 확인을 켠 것과 끈 것을 따로 그린다.
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ths = np.round(np.concatenate([[args.conf_floor], np.arange(0.05, 0.96, 0.05)]), 2)
    ths = ths[ths >= args.conf_floor]
    n_pos = sum(v for v, _ in pr)
    table = {"positives_frames": int(n_pos), "frames": len(pr), "curves": {}}
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(12.5, 4.8))
    for name, use_color in (("class only (YOLO-World says 'bag')", False), ("class + colour check (what the node uses)", True)):
        pts = []
        for t in ths:
            ok = lambda o: o[0] >= t and (o[1] or not use_color)
            tp = sum(any(ok(o) and o[2] for o in obs) for v, obs in pr if v)
            det_tp = sum(ok(o) and o[2] for _, obs in pr for o in obs)
            det_fp = sum(ok(o) and not o[2] for _, obs in pr for o in obs)
            pts.append({"threshold": float(t), "recall": round(tp / max(n_pos, 1), 3),
                        "precision": round(det_tp / (det_tp + det_fp), 3) if det_tp + det_fp else None, "false_detections": int(det_fp)})
        table["curves"][name] = pts
        k = [q for q in pts if q["precision"] is not None]
        ax.plot([q["recall"] for q in k], [q["precision"] for q in k], "o-", ms=3, label=name)
        cur = min(k, key=lambda q: abs(q["threshold"] - CONF))
        ax.plot(cur["recall"], cur["precision"], "*", ms=16, color="red")
        if use_color:
            ax2.plot([q["threshold"] for q in pts], [q["recall"] for q in pts], "o-", ms=3, color="C1", label="recall")
            ax3 = ax2.twinx()
            ax3.bar([q["threshold"] for q in pts], [q["false_detections"] for q in pts], width=0.02, color="C3", alpha=0.5)
            ax3.set_ylabel("false 'red bag' detections (count, red bars)")
            ax2.axvline(CONF, color="red", ls="--", lw=1)
    ax.set_xlabel("recall (target visible within 3 m, unoccluded)")
    ax.set_ylabel("precision (detections labelled 'bag')")
    ax.set_xlim(0, 1.02); ax.set_ylim(0.98, 1.001); ax.grid(alpha=0.3); ax.legend(loc="lower left", fontsize=8)
    ax2.set_xlabel("detector confidence threshold"); ax2.set_ylabel("recall"); ax2.set_ylim(0, 1.02); ax2.grid(alpha=0.3)
    ax2.set_title(f"Recall and false detections vs threshold (dashed = {CONF} in use)", fontsize=10)
    ax.set_title(f"Precision-recall, y axis zoomed to 0.98-1.00 (red star = {CONF} in use)", fontsize=10)
    fig.savefig(os.path.join(HERE, "..", args.pr), dpi=120, bbox_inches="tight")
    results.append({"precision_recall": table})
print(json.dumps(results, indent=2, ensure_ascii=False))
if args.out:
    with open(os.path.join(HERE, "..", args.out), "w") as f:
        json.dump(results, f, indent=2, ensure_ascii=False)
