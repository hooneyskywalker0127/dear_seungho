#!/usr/bin/env python3
"""미션 rosbag -> 설명 영상(mp4).

    source /opt/ros/jazzy/setup.bash
    scripts/make_video.py <bag 폴더> <출력.mp4> [--speed 4] [--summary summary.json] [--target "red bag"]

화면 구성 (1920x1080, 검은 배경, 영어 자막):
  왼쪽  지도 탑뷰: 주행 가능 지도(/map), 계획 경로(/plan), 지나온 길, 로봇, 탐사 목표, 찾은 물체
  오른쪽 위  로봇 뒤 시점 (/chase/image_raw)
  오른쪽 아래 로봇 카메라 + 검출 상자 + 투영된 LiDAR 점 (/detections/image), 상태 정보
  아래  "번호 + 지금 하는 일" 한 줄과 보충 설명
영상 시간은 시뮬 시간 기준이며 --speed 배로 빠르게 돌린다.
"""

import argparse
import json
import math
import subprocess

import numpy as np
import rosbag2_py
from PIL import Image, ImageDraw, ImageFont
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

W, H, FPS = 1920, 1080, 30
MAP_BOX = (20, 60, 880)            # x, y, 한 변 픽셀
MAP_RANGE = (-3.0, 19.0, -3.0, 19.0)  # 지도 좌표 x0, x1, y0, y1 (출발지가 원점)
CHASE_BOX = (940, 60, 960, 540)
CAM_BOX = (940, 630, 480, 360)
INFO_XY = (1450, 636)
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans{}.ttf"

p = argparse.ArgumentParser()
p.add_argument("bag")
p.add_argument("out")
p.add_argument("--speed", type=float, default=4.0)
p.add_argument("--summary", default=None)
p.add_argument("--note", action="append", default=[], help="끝 카드에 덧붙일 한 줄 (여러 번 가능). 반복 실행 통계 같은 것")
p.add_argument("--target", default="red bag")
p.add_argument("--team", action="store_true", help="이종 협업 실행(Go2 정찰 + ANYmal 지원)용 제목·자막")
p.add_argument("--events", action="store_true", help="돌발 상황 실행(미끄러운 바닥, 셔터)용 제목")
p.add_argument("--max-seconds", type=float, default=0, help="시뮬 시간 이만큼만 (0=전부). 빠른 확인용")
args = p.parse_args()


def font(size, bold=False):
    return ImageFont.truetype(FONT.format("-Bold" if bold else ""), size)


F_CAP, F_SUB, F_LBL, F_SMALL, F_TITLE = font(26, True), font(18), font(16, True), font(15), font(44, True)


def zone_of(x, y, z):
    """시뮬 정답 위치(world) -> 구역 이름. 자막 선택에만 쓴다."""
    if x < -0.3:
        return "maze"
    if x < 1.2 and 6.5 < y < 9.5:
        return "curb"
    if 2.5 < x < 6.5 and y > 2.0:
        return "rubble"
    if z > 1.6:
        return "upper"
    if 1.2 < x < 5.4 and y < -7.3:
        return "stairs"
    return "hall"


CAPTIONS = {  # (상태 또는 구역) -> (제목, 보충)
    "maze": ("Explores an unknown maze, building the map as it goes",
             "Frontier exploration on a LiDAR traversability map. Pose from FAST-LIO2 (LiDAR-inertial SLAM), driving by Nav2."),
    "curb": ("Steps up a 10 cm curb - a wheeled robot's map ends here",
             "The same map with a 3 cm step limit marks this edge as a wall. With the Go2's 20 cm limit it is free space."),
    "rubble": ("Walks across rubble",
               "3-10 cm blocks. Locomotion: RL policy trained in Isaac Lab (RSL-RL PPO), commanded by /cmd_vel."),
    "hall": ("Keeps exploring: the target is not on this floor",
             "Red-but-not-a-bag and bag-but-not-red objects are rejected with a reason."),
    "stairs": ("Climbs the stairs to the upper floor",
               "12 steps x 12 cm. The traversability map treats the stairs as walkable for a legged robot."),
    "upper": ("Upper floor: searching between the shelves",
              "Camera detections get their 3D position from the LiDAR points that fall inside the box."),
    "APPROACH": ("Target confirmed by camera + LiDAR fusion - approaching",
                 "Open-vocabulary detector (YOLO-World) + colour check + LiDAR range, tracked over several frames in the map."),
    "RETURN": ("Reports the 3D position and walks back to the start", "Using the map it built on the way in."),
    "HANDOVER": ("Scout holds position at the target while the responder walks in",
                 "The ANYmal gets only the target coordinates. It localises with its own FAST-LIO2 and plans on its own map."),
    "SLIP": ("Slippery floor: leg odometry sees the feet slide - Nav2 speed limit lowered",
             "Joint encoders + foot contacts give a body velocity per stance foot. Feet that disagree are down-weighted in the EKF."),
    "SHUT": ("A shutter closes on the planned route - the map marks the new wall and Nav2 replans",
             "The traversability map is rebuilt from every LiDAR scan, so a new obstacle becomes a wall within a second."),
    "SHUT_BEHIND": ("A shutter closes behind the robot - the map marks the new wall, the way home is still open",
                    "In this run it closed on the way back. The map shows it one second later; the return path does not need it."),
    "OPEN": ("The shutter has reopened - the map clears it once the robot sees empty floor there",
             "A blocked cell is cleared only when it is seen up close as flat floor at the robot's own level."),
    "ABORT": ("Return aborted", ""),
    "DONE": ("Mission complete", ""),
}


class State:
    def __init__(self):
        self.t = 0.0
        self.map_img = Image.new("RGB", (MAP_BOX[2],) * 2, (60, 60, 60))
        self.plan, self.trail, self.pose, self.goal = [], [], None, None
        self.chase = self.cam = None
        self.mission, self.report, self.dets, self.gt = "WAIT", "", [], None
        self.dist, self.free_m2, self.t0 = 0.0, 0.0, None
        self.caption_key, self.caption_no, self.seen_keys = "maze", 1, ["maze"]
        self.pose_b, self.trail_b, self.mission_b = None, [], ""
        self.event, self.event_t, self.slip_t, self.slip_count, self.slip_on = "", -1e9, -1e9, 0, False


S = State()
scale = MAP_BOX[2] / (MAP_RANGE[1] - MAP_RANGE[0])


def to_px(x, y):
    return (x - MAP_RANGE[0]) * scale, (MAP_RANGE[3] - y) * scale


def on_map(m):
    occ = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
    S.free_m2 = float(np.sum(occ == 0)) * m.info.resolution ** 2
    rgb = np.full(occ.shape + (3,), 70, np.uint8)       # 미지: 회색
    rgb[occ == 0] = (235, 235, 235)                      # 통과 가능
    rgb[occ == 100] = (20, 20, 20)                       # 통과 불가
    res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
    i0, i1 = int((MAP_RANGE[0] - ox) / res), int((MAP_RANGE[1] - ox) / res)
    j0, j1 = int((MAP_RANGE[2] - oy) / res), int((MAP_RANGE[3] - oy) / res)
    S.map_img = Image.fromarray(rgb[j0:j1, i0:i1][::-1]).resize((MAP_BOX[2],) * 2, Image.NEAREST)


B_START = (-1.3, 0.0)  # 지원 로봇의 출발 위치 (map 좌표). launch/responder.launch.py 의 START_IN_MAP


def on_tf(m):
    for t in m.transforms:
        if t.child_frame_id == "b/base_link" and t.header.frame_id == "b/odom":
            q, tr = t.transform.rotation, t.transform.translation
            x, y = tr.x + B_START[0], tr.y + B_START[1]
            S.pose_b = (x, y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            if not S.trail_b or math.hypot(x - S.trail_b[-1][0], y - S.trail_b[-1][1]) > 0.1:
                S.trail_b.append((x, y))
        if t.child_frame_id == "base_link" and t.header.frame_id == "odom":
            q, tr = t.transform.rotation, t.transform.translation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            if S.pose is not None:
                S.dist += math.hypot(tr.x - S.pose[0], tr.y - S.pose[1])
            S.pose = (tr.x, tr.y, yaw)
            if not S.trail or math.hypot(tr.x - S.trail[-1][0], tr.y - S.trail[-1][1]) > 0.1:
                S.trail.append((tr.x, tr.y))


def to_pil(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    return Image.fromarray(a[..., ::-1] if m.encoding == "bgr8" else a)


def on_slip(m):
    if m.data:
        S.slip_t = S.t
        S.slip_count += not S.slip_on
    S.slip_on = m.data


def on_state(m):
    S.mission = m.data
    if m.data == "EXPLORE" and S.t0 is None:
        S.t0 = S.t


HANDLERS = {
    "/map": on_map,
    "/tf": on_tf,
    "/plan": lambda m: setattr(S, "plan", [(ps.pose.position.x, ps.pose.position.y) for ps in m.poses]),
    "/explore/goal": lambda m: setattr(S, "goal", (m.pose.position.x, m.pose.position.y)),
    "/chase/image_raw": lambda m: setattr(S, "chase", to_pil(m)),
    "/detections/image": lambda m: setattr(S, "cam", to_pil(m)),
    "/mission/state": on_state,
    "/gt/event": lambda m: (setattr(S, "event", m.data), setattr(S, "event_t", S.t)),
    "/leg_odom/slip": on_slip,
    "/mission/report": lambda m: setattr(S, "report", m.data),
    "/b/mission/state": lambda m: setattr(S, "mission_b", m.data),
    "/gt/odom": lambda m: setattr(S, "gt", (m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z)),
    "/detections": lambda m: setattr(S, "dets", [
        (d.results[0].hypothesis.class_id, d.id.split(":")[0], d.id.split(":", 1)[1],
         d.bbox.center.position.x, d.bbox.center.position.y) for d in m.detections if d.results]),
}
DET_COLOR = {"target": (40, 220, 60), "rejected": (230, 60, 50), "pending": (240, 200, 40)}


def text_center(d, cx, y, s, f, fill):
    d.text((cx - d.textlength(s, font=f) / 2, y), s, font=f, fill=fill)


def render():
    img = Image.new("RGB", (W, H), (0, 0, 0))
    d = ImageDraw.Draw(img)
    # --- 지도
    mx, my, ms = MAP_BOX
    m = S.map_img.copy()
    md = ImageDraw.Draw(m)
    if len(S.trail) > 1:
        md.line([to_px(*q) for q in S.trail], fill=(40, 90, 230), width=3)
    if len(S.plan) > 1 and S.mission != "DONE":
        md.line([to_px(*q) for q in S.plan], fill=(30, 170, 60), width=3)
    if S.goal and S.mission == "EXPLORE":
        gx, gy = to_px(*S.goal)
        md.ellipse((gx - 9, gy - 9, gx + 9, gy + 9), outline=(30, 170, 60), width=3)
    for label, state, _, x, y in S.dets:
        if state == "pending":
            continue
        px, py = to_px(x, y)
        c = DET_COLOR.get(state, (240, 200, 40))
        md.ellipse((px - 8, py - 8, px + 8, py + 8), fill=c, outline=(0, 0, 0))
        md.text((px + 11, py - 9), label if state != "target" else f"TARGET: {label}", font=F_LBL, fill=c,
                stroke_width=2, stroke_fill=(0, 0, 0))
    sx, sy = to_px(0, 0)
    md.rectangle((sx - 6, sy - 6, sx + 6, sy + 6), outline=(40, 90, 230), width=2)
    md.text((sx + 9, sy + 4), "start", font=F_SMALL, fill=(40, 90, 230))
    if len(S.trail_b) > 1:
        md.line([to_px(*q) for q in S.trail_b], fill=(170, 60, 200), width=3)
    for pose, color, size in ((S.pose, (255, 120, 0), 0.45), (S.pose_b, (170, 60, 200), 0.6)):
        if pose:
            x, y, yaw = pose
            tri = [to_px(x + size * math.cos(yaw + a), y + size * math.sin(yaw + a)) for a in (0, 2.5, -2.5)]
            md.polygon(tri, fill=color, outline=(0, 0, 0))
    img.paste(m, (mx, my))
    d.text((mx, my - 26), "Traversability map built online (white = walkable for this robot, black = not, grey = unknown)",
           font=F_SMALL, fill=(170, 170, 170))
    legend = "blue = driven   green = Nav2 plan   orange = Go2 (scout)"
    d.text((mx + 8, my + ms - 24), legend + ("   purple = ANYmal (responder)" if S.pose_b else ""), font=F_SMALL, fill=(90, 90, 90))
    # --- 로봇 뒤 시점
    cx, cy, cw, ch = CHASE_BOX
    if S.chase:
        img.paste(S.chase.resize((cw, ch)), (cx, cy))
    d.text((cx, cy - 26), "Isaac Sim - follow camera" + (" (switches to whichever robot is moving)" if S.pose_b else " on the Unitree Go2"),
           font=F_SMALL, fill=(170, 170, 170))
    if args.speed != 1:
        d.text((W - 80, 14), f"x{args.speed:g}", font=F_CAP, fill=(255, 210, 60))
    # --- 로봇 카메라
    kx, ky, kw, kh = CAM_BOX
    if S.cam:
        img.paste(S.cam.resize((kw, kh)), (kx, ky))
    d.text((kx, ky - 22), "Robot camera: detections + projected LiDAR points", font=F_SMALL, fill=(170, 170, 170))
    # --- 상태 정보
    ix, iy = INFO_XY
    lines = [f"mission state   {S.mission}" + (f"  |  ANYmal {S.mission_b or 'STANDBY'}" if S.pose_b else ""), f"mission time    {S.t - S.t0:5.0f} s" if S.t0 is not None else "mission time        - ",
             f"distance        {S.dist:5.1f} m", f"mapped walkable {S.free_m2:5.0f} m2",
             f"slip alarms     {S.slip_count:5d}" if args.events else "", "objects seen:"]
    for i, s in enumerate(lines):
        d.text((ix, iy + i * 24), s, font=font(17), fill=(210, 210, 210))
    y0 = iy + len(lines) * 24 + 4
    shown = []  # 확정된 것만, 같은 종류가 가까이 여러 개면 하나만
    for det in S.dets:
        if det[1] != "pending" and not any(o[0] == det[0] and math.hypot(o[3] - det[3], o[4] - det[4]) < 2.0 for o in shown):
            shown.append(det)
    for k, (label, state, why, _, _) in enumerate(shown[:8]):
        c = DET_COLOR.get(state, (240, 200, 40))
        d.text((ix, y0 + k * 34), state.upper(), font=font(14, True), fill=c)
        d.text((ix + 90, y0 + k * 34), label, font=font(15, True), fill=(230, 230, 230))
        d.text((ix + 90, y0 + k * 34 + 17), why[:44], font=font(12), fill=(140, 140, 140))
    # --- 자막
    title, sub = CAPTIONS[S.caption_key]
    text_center(d, W / 2, 1000, f"{S.caption_no}   {title}", F_CAP, (255, 255, 255))
    text_center(d, W / 2, 1040, sub, F_SUB, (150, 150, 150))
    return img


def card(lines):
    """lines: [(문구, 글꼴, 색, 아래 여백)]"""
    img = Image.new("RGB", (W, H), (0, 0, 0))
    d = ImageDraw.Draw(img)
    y = H / 2 - sum(f.size + gap for _, f, _, gap in lines) / 2
    for s, f, c, gap in lines:
        text_center(d, W / 2, y, s, f, c)
        y += f.size + gap
    return img


def update_caption():
    key = S.mission if S.mission in ("APPROACH", "HANDOVER", "RETURN", "DONE", "ABORT") else (zone_of(*S.gt) if S.gt else "maze")
    if S.t - S.event_t < 40.0 and S.event.startswith("shutter"):   # 돌발 상황 자막이 우선
        key = ("SHUT_BEHIND" if S.mission == "RETURN" else "SHUT") if S.event.endswith("closed") else "OPEN"   # 복귀 중이면 길을 막지 않는다
    elif S.t - S.slip_t < 4.0:
        key = "SLIP"
    if key != S.caption_key:
        if key not in S.seen_keys:
            S.seen_keys.append(key)
        S.caption_key, S.caption_no = key, S.seen_keys.index(key) + 1


ff = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
                       "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "20", "-pix_fmt", "yuv420p", args.out],
                      stdin=subprocess.PIPE)


def emit(img, seconds=1 / FPS):
    data = img.tobytes()
    for _ in range(max(1, round(seconds * FPS))):
        ff.stdin.write(data)


grey, white = (160, 160, 160), (255, 255, 255)
if args.team:
    CAPTIONS["APPROACH"] = ("Target confirmed - the scout sends its coordinates, the responder sets off",
                            "Go2: camera + LiDAR fusion gives the 3D position. ANYmal receives only /target/pose.")
    CAPTIONS["RETURN"] = ("Responder has arrived - the scout walks back to the start",
                          "Two different quadrupeds, two separate SLAM + Nav2 stacks, one shared coordinate.")
    emit(card([
        (f"Find the {args.target}. Then send the big robot to it.", F_TITLE, white, 40),
        ("A small scout (Unitree Go2) explores an unknown building and finds the target.", font(22), grey, 12),
        ("A large responder (ANYmal-D, the one that would carry supplies) then walks to the reported position.", font(22), grey, 12),
        ("The robots share one thing: the target coordinates. Each localises and plans with its own LiDAR.", font(22), grey, 12),
        ("Isaac Sim, both robots in one scene  -  FAST-LIO2 x2, Nav2 x2, YOLO-World  -  ROS 2", font(20), (120, 120, 120), 12),
    ]), 6.0)
elif args.events:
    emit(card([
        (f"Find the {args.target}. Things go wrong on the way.", F_TITLE, white, 40),
        ("Same mission, same robot (Unitree Go2), same autonomy stack. Two things the robot is not told about:", font(22), grey, 12),
        ("1. A spill makes the floor slippery (friction 0.15). LiDAR and camera cannot see it - the legs can.", font(22), grey, 12),
        ("2. A shutter comes down across a passage while the robot is walking nearby.", font(22), grey, 12),
        ("Leg odometry + robot_localization EKF  -  FAST-LIO2  -  online traversability map  -  Nav2 replanning  -  ROS 2", font(20), (120, 120, 120), 12),
    ]), 7.0)
else:
    emit(card([
        (f"Find the {args.target}.", F_TITLE, white, 40),
        ("Input: this one sentence. No map, no object positions.", font(22), grey, 12),
        ("Unitree Go2 in Isaac Sim  -  64-channel LiDAR + one RGB camera + IMU  -  everything autonomous runs as ROS 2 nodes", font(22), grey, 12),
        ("The target is upstairs, past a curb, rubble and a staircase: terrain a wheeled robot cannot cross.", font(22), grey, 12),
    ]), 5.0)

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in HANDLERS or t.name == "/clock"}
reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
next_frame, t_start, n_frames = None, None, 0
while reader.has_next():
    topic, data, _ = reader.read_next()
    msg = deserialize_message(data, types[topic])
    if topic != "/clock":
        HANDLERS[topic](msg)
        continue
    S.t = msg.clock.sec + msg.clock.nanosec * 1e-9
    if next_frame is None:
        next_frame = t_start = S.t
    if args.max_seconds and S.t - t_start > args.max_seconds:
        break
    while S.t >= next_frame:
        update_caption()
        emit(render())
        n_frames += 1
        next_frame += args.speed / FPS
    if S.mission == "DONE" and S.t > next_frame - 1:
        pass

end = [("Mission result", F_TITLE, white, 36)]
if args.summary:
    s = json.load(open(args.summary))
    end += [(S.report or s.get("report", ""), font(26, True), white, 22)]
    rows = [("time to find the target", "time_to_find_s", "s"), ("total mission time", "mission_time_s", "s"),
            ("distance walked", "path_length_m", "m"), ("target position error vs simulator truth", "target_error_m", "m"),
            ("SLAM trajectory error (ATE RMSE) vs simulator truth", "ate_rmse_m", "m"), ("falls (scout)", "falls", ""),
            ("responder: walking time from report to arrival", "responder_travel_s", "s"),
            ("responder: stopping distance from the true target", "responder_dist_to_target_m", "m"),
            ("falls (responder)", "responder_falls", ""), ("slippery-floor alarms raised by leg odometry", "slippery_floor_alarms", "")]
    end += [(f"{name}:  {s[k]} {unit}", font(22), grey, 10) for name, k, unit in rows if k in s]
    end += [(f"{e['event']}:  {e['after_s']} s after the shutter moved", font(22), grey, 10) for e in s.get("events", []) if "after_s" in e]
else:
    end += [(S.report, font(26, True), white, 22)]
end += [(n, font(22), (200, 200, 120), 10) for n in args.note]
end += [("", font(10), grey, 20),
        ("Isaac Sim / Isaac Lab  -  FAST-LIO2  -  Nav2 (NavFn + MPPI)  -  YOLO-World  -  ROS 2 Jazzy", font(20), grey, 10),
        ("Simulation only. Positions are checked against simulator ground truth, which the robot never sees.", font(18), (120, 120, 120), 0)]
emit(render(), 2.0)
emit(card(end), 7.0)
ff.stdin.close()
ff.wait()
print(f"saved {args.out}: 본편 {n_frames / FPS:.0f}초 (시뮬 {S.t - (t_start or 0):.0f}초, x{args.speed:g})")
