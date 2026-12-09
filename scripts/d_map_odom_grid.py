#!/usr/bin/env python3
"""odom 자세로 강의실 점유 지도를 직접 쌓음 (지도·좌표 기능 담당자 D, 2026-12-03, 사용자 결정 「odom 중심 지도」).

설계: docs/design/D담당_지도_좌표_상세설계.md §5.2~§5.4, §14 12/3 「odom 중심 지도」.
scripts/d_map_warehouse.py(slam_toolbox 매핑)의 경로·주행·판정은 그대로 쓰고, 지도를 쌓는 부분만 바꿈.

  record  월드(헤드리스)·로봇을 띄우고 d_map_warehouse.py drive 로 같은 경로를 돌며 /amr1/scan·/amr1/odom 과
          Gazebo 정답 자세(`gz topic -e -t /world/<이름>/pose/info` 글 출력)를 .npz 로 기록
  build   .npz 에서 점유 지도 .pgm·.yaml(map_saver 와 같은 trinary 형식)을 만듦. 자세는 --pose odom(기본) 또는
          truth(진단용, 정답 자세로 쌓은 지도). --max-range 로 지도에 쓰는 라이다 거리를 줄임
  revisit 같은 자리를 다시 지날 때 odom − 정답 차이를 표로 냄(고리 닫힘 대신 「되돌아옴 일치」 근거)

    source /opt/ros/jazzy/setup.bash
    python3 scripts/d_map_odom_grid.py record --log-dir <작업 폴더>/odom1
    python3 scripts/d_map_odom_grid.py build --rec <작업 폴더>/odom1/rec.npz --out <작업 폴더>/odom1/map --max-range 3
    python3 scripts/d_map_warehouse.py check --map <작업 폴더>/odom1/map.yaml

저장소 모델(amr_sdf.py SENSOR_FRAMES, 12/4 A 결정 0.06 m)과 다른 라이다 높이(예: 예전 0.04 m 판)로 기록하려면
A 모델은 그대로 두고 저장소 밖 사본 model.sdf 를 줌:
    python3 scripts/d_map_odom_grid.py record --log-dir <작업 폴더>/odom04_1 --robot-sdf <사본>/amr_lowdeck/model.sdf
  사본의 lidar 센서 pose z 를 읽어 rec.npz 의 lidar_z 로 남기고, amr_spawn.launch.py 를 감싼 launch(작업 폴더에 씀)로
  그 사본을 생성하며 base_link → lidar_link 고정 TF 도 그 높이로 냄. 띄운 뒤 Gazebo 스캔 메시지의 world_pose z 를 읽어
  scan_pose.log 와 rec.npz(scan_world_z)에 남김(사본이 실제로 쓰였는지 확인).

좌표: odom 원점 = 생성 자세 START(layout.yaml mapping_start_pose)라 odom_to_world(START, ·) 로 바꾼 world 숫자로
바로 쌓고, .yaml origin 도 world 숫자로 씀(§5.3 「origin 에 시작 자세를 더함」과 같은 결과).
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import d_map_warehouse as dm  # noqa: E402
from amr_sdf import SENSOR_FRAMES  # noqa: E402

ROOT = dm.ROOT
LIDAR = {f: (x, y, z) for f, x, y, z in SENSOR_FRAMES}["lidar_link"]   # base_link → lidar_link. amr_sdf.py 값을 그대로 씀(12/4 뒤 (0.19, 0, 0.06))
ROBOT_MODEL = "amr_lowdeck"
# karto(slam_toolbox) 와 같은 칸 판정: 지나간 수 ≥ MIN_PASS 이고 맞은 비율 > OCC_RATIO 면 점유, 아니면 빈 칸
MIN_PASS, OCC_RATIO = 2, 0.1   # config/logistics/slam_toolbox_mapping.yaml min_pass_through·occupancy_threshold


# ---------- 기록 ----------
def parse_gz_pose_stream(lines, model="amr1"):
    """`gz topic -e -t /world/<이름>/pose/info` 글 출력에서 (시각, x, y, yaw) 를 차례로 냄(정답 자세).

    ros_gz_bridge 의 Pose_V → TFMessage 는 모델 이름을 child_frame_id 로 옮기지 않아(12/3 확인) 글 출력을 읽음."""
    t = None
    in_header = in_model = False
    sec = nsec = 0
    sect, vals = None, {}
    for raw in lines:
        line = raw.strip()
        if line == "header {":
            in_header, sec, nsec = True, 0, 0
        elif in_header and line.startswith("sec:"):
            sec = int(line.split(":")[1])
        elif in_header and line.startswith("nsec:"):
            nsec = int(line.split(":")[1])
            t = sec + nsec * 1e-9
            in_header = False
        elif line.startswith("name:"):
            in_model = line.split(":", 1)[1].strip().strip('"') == model
            sect, vals = None, {}
        elif in_model and line in ("position {", "orientation {"):
            sect = line.split()[0]
        elif in_model and sect and ":" in line:
            k, v = line.split(":", 1)
            vals[(sect, k.strip())] = float(v)
            if sect == "orientation" and k.strip() == "w":
                qx, qy, qz, qw = (vals.get(("orientation", c), 0.0) for c in "xyzw")
                yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                if t is not None:
                    yield (t, vals.get(("position", "x"), 0.0), vals.get(("position", "y"), 0.0), yaw)
                in_model, sect, vals = False, None, {}


def _recorder(out_path, ns="amr1", world_name="sort_cell", model="amr1", lidar_z=None, scan_world_z=None):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = Node("d_map_recorder", parameter_overrides=[Parameter("use_sim_time", value=True)])
    scans, odom, truth, meta = [], [], [], {}

    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def stamp(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9

    def on_scan(m):
        if not meta:
            meta.update(angle_min=m.angle_min, angle_increment=m.angle_increment, range_min=m.range_min,
                        range_max=m.range_max, n=len(m.ranges), frame=m.header.frame_id)
        if len(m.ranges) == meta["n"]:
            scans.append((stamp(m.header), np.asarray(m.ranges, dtype=np.float32)))

    def on_odom(m):
        p = m.pose.pose
        odom.append((stamp(m.header), p.position.x, p.position.y, yaw_of(p.orientation)))

    import threading
    gz = subprocess.Popen(["gz", "topic", "-e", "-t", f"/world/{world_name}/pose/info"], stdout=subprocess.PIPE,
                          stderr=subprocess.DEVNULL, text=True, start_new_session=True)

    def read_truth():
        for row in parse_gz_pose_stream(gz.stdout, model):
            truth.append(row)
    threading.Thread(target=read_truth, daemon=True).start()

    node.create_subscription(LaserScan, f"/{ns}/scan", on_scan, qos_profile_sensor_data)
    node.create_subscription(Odometry, f"/{ns}/odom", on_odom, 50)
    stop = {"v": False}
    signal.signal(signal.SIGINT, lambda *a: stop.update(v=True))
    signal.signal(signal.SIGTERM, lambda *a: stop.update(v=True))
    while not stop["v"]:
        rclpy.spin_once(node, timeout_sec=0.05)
    try:
        os.killpg(gz.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    np.savez_compressed(out_path,
                        scan_t=np.array([s[0] for s in scans]), scan_r=np.array([s[1] for s in scans]),
                        odom=np.array(odom), truth=np.array(truth),
                        scan_meta=np.array([meta.get(k, np.nan) for k in
                                            ("angle_min", "angle_increment", "range_min", "range_max")]),
                        start=np.array(dm.START), lidar_z=np.array(LIDAR[2] if lidar_z is None else lidar_z),
                        scan_world_z=np.array(np.nan if scan_world_z is None else scan_world_z))
    print(f"saved {out_path}: scans {len(scans)} odom {len(odom)} truth {len(truth)}", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0


def sdf_lidar_z(sdf_path):
    """모델 SDF 의 <sensor name="lidar"> pose z(m)."""
    import xml.etree.ElementTree as ET
    root = ET.parse(sdf_path).getroot()
    for sen in root.iter("sensor"):
        if sen.get("name") == "lidar":
            pose = (sen.findtext("pose") or "0 0 0").split()
            return float(pose[2])
    raise ValueError(f"{sdf_path}: <sensor name=\"lidar\"> 없음")


def spawn_wrapper_text(robot_sdf, lidar_z):
    """scripts/amr_spawn.launch.py 를 그대로 쓰되 생성 SDF 를 robot_sdf 로, lidar_link 고정 TF z 를 lidar_z 로 바꾼 launch 글.

    A 파일(scripts/amr_sdf.py·amr_spawn.launch.py·simulation/models/amr_lowdeck)은 고치지 않고, launch 를 읽을 때
    amr_sdf.make_robot_sdf·SENSOR_FRAMES 만 이 launch 안에서 바꿔 끼움(같은 프로세스의 amr_sdf 모듈)."""
    scripts = Path(__file__).resolve().parent
    return f'''# d_map_odom_grid.py record --robot-sdf 가 만든 launch (저장소 밖 작업 폴더에만 씀)
import importlib.util
import sys
from pathlib import Path

SCRIPTS = Path({str(scripts)!r})
sys.path.insert(0, str(SCRIPTS))
import amr_sdf  # noqa: E402

ROBOT_SDF = Path({str(Path(robot_sdf).resolve())!r})
LIDAR_Z = {float(lidar_z)!r}
_orig = amr_sdf.make_robot_sdf


def _make(namespace, base_sdf=None, pallets=()):
    # base_sdf 인자는 무시하고 사본(ROBOT_SDF)을 씀
    return _orig(namespace, ROBOT_SDF, pallets)


amr_sdf.make_robot_sdf = _make
amr_sdf.SENSOR_FRAMES = tuple((f, x, y, LIDAR_Z if f == "lidar_link" else z) for f, x, y, z in amr_sdf.SENSOR_FRAMES)
_spec = importlib.util.spec_from_file_location("amr_spawn_launch_wrapped", SCRIPTS / "amr_spawn.launch.py")
_m = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_m)
generate_launch_description = _m.generate_launch_description
'''


def parse_scan_world_z(text):
    """`gz topic -e -n 1` 로 받은 gz.msgs.LaserScan 글에서 world_pose.position.z. 없으면 None."""
    import re
    m = re.search(r"world_pose\s*\{.*?position\s*\{(.*?)\}", text, re.S)
    if not m:
        return None
    z = re.search(r"\bz:\s*([-+0-9.eE]+)", m.group(1))
    return float(z.group(1)) if z else 0.0     # protobuf 글 출력은 0 인 필드를 빼므로 z 가 없으면 0


def scan_world_z(env, ns="amr1", timeout_s=20.0):
    """Gazebo 쪽 스캔 토픽 한 개를 받아 센서 world_pose z 와 그 글을 돌려줌."""
    try:
        topics = subprocess.run(["gz", "topic", "-l"], env=env, capture_output=True, text=True, timeout=timeout_s).stdout
    except subprocess.TimeoutExpired:
        return None, "gz topic -l 시간 초과"
    cands = [t for t in topics.split() if t.endswith("/scan") and ns in t]
    if not cands:
        return None, f"스캔 토픽 없음: {topics!r}"
    try:
        out = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", cands[0]], env=env, capture_output=True, text=True,
                             timeout=timeout_s).stdout
    except subprocess.TimeoutExpired:
        return None, f"{cands[0]}: 메시지 없음(시간 초과)"
    head = out.split("ranges:")[0]
    return parse_scan_world_z(out), f"topic {cands[0]}\n{head}"


def record(args):
    world = Path(args.world).resolve()
    world_name = dm.resolve_world_name(world, args.world_name)
    log_dir = Path(args.log_dir).resolve()
    log_dir.mkdir(parents=True, exist_ok=True)
    rec = log_dir / "rec.npz"
    if rec.exists() and not args.force:
        print(f"멈춤: {rec} 이 이미 있음(--force 로만 덮어씀)", flush=True)
        return 5
    env = dict(os.environ)
    env["PYTHONUNBUFFERED"] = "1"
    env.setdefault("GZ_PARTITION", f"d_odom_{os.getpid()}")
    env.setdefault("ROS_DOMAIN_ID", str(args.domain_id))
    print(f"GZ_PARTITION={env['GZ_PARTITION']} ROS_DOMAIN_ID={env['ROS_DOMAIN_ID']}", flush=True)
    spawn_launch = ROOT / "scripts" / "amr_spawn.launch.py"
    lidar_z = LIDAR[2] if args.lidar_z is None else args.lidar_z
    if args.robot_sdf:
        robot_sdf = Path(args.robot_sdf).resolve()
        sdf_z = sdf_lidar_z(robot_sdf)
        if args.lidar_z is not None and abs(args.lidar_z - sdf_z) > 1e-9:
            print(f"멈춤: --lidar-z {args.lidar_z} 와 사본 SDF 라이다 z {sdf_z} 가 다름", flush=True)
            return 5
        lidar_z = sdf_z
        spawn_launch = log_dir / "spawn_wrapper.launch.py"
        spawn_launch.write_text(spawn_wrapper_text(robot_sdf, lidar_z), encoding="utf-8")
        # 사본 모델 폴더(…/models)를 먼저 찾게(사본 SDF 는 -file 로 넘기므로 이름 찾기용 보조)
        env["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(
            [str(robot_sdf.parent.parent)] + [p for p in env.get("GZ_SIM_RESOURCE_PATH", "").split(os.pathsep) if p])
        print(f"로봇 SDF 사본 {robot_sdf} (라이다 z {lidar_z:g}), launch {spawn_launch}", flush=True)
    elif args.lidar_z is not None and abs(args.lidar_z - LIDAR[2]) > 1e-9:
        print(f"멈춤: --lidar-z {args.lidar_z} 는 --robot-sdf 와 함께만(저장소 모델은 {LIDAR[2]})", flush=True)
        return 5
    procs = []

    def start(name, cmd):
        f = open(log_dir / f"{name}.log", "w")
        p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, env=env, start_new_session=True, cwd=ROOT)
        procs.append((name, p, f))
        print(f"started {name}: {' '.join(cmd)}", flush=True)
        return p

    rc = 1
    try:
        start("spawn", ["ros2", "launch", str(spawn_launch), f"world:={world}",
                        f"world_name:={world_name}", f"x:={dm.START[0]}", f"y:={dm.START[1]}", f"yaw:={dm.START[2]}"])
        time.sleep(args.wait_s)
        swz, txt = scan_world_z(env)
        (log_dir / "scan_pose.log").write_text(f"lidar_z(설정) {lidar_z}\nscan world_pose z {swz}\n{txt}\n", encoding="utf-8")
        print(f"스캔 world_pose z = {swz} (라이다 z {lidar_z:g})", flush=True)
        rcmd = [sys.executable, __file__, "_recorder", str(rec), "--world-name", world_name, "--lidar-z", repr(lidar_z)]
        if swz is not None:
            rcmd += ["--scan-world-z", repr(swz)]
        recp = start("recorder", rcmd)
        time.sleep(3.0)
        with open(log_dir / "drive.log", "w") as f:
            d = subprocess.Popen([sys.executable, str(ROOT / "scripts" / "d_map_warehouse.py"), "drive"],
                                 stdout=f, stderr=subprocess.STDOUT, env=env, cwd=ROOT, start_new_session=True)
            try:
                rc = d.wait(timeout=args.drive_timeout_s)
            except subprocess.TimeoutExpired:
                os.killpg(d.pid, signal.SIGKILL)
                d.wait()
                rc = None
        print(f"drive rc={rc}", flush=True)
        os.killpg(recp.pid, signal.SIGINT)
        try:
            recp.wait(timeout=60)
        except subprocess.TimeoutExpired:
            print("recorder 가 끝나지 않음", flush=True)
        if rc != 0:
            print("주행 실패: 기록은 남지만 지도로 쓰지 않음", flush=True)
            return 1
        return 0 if rec.exists() else 4
    finally:
        for name, p, f in reversed(procs):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        time.sleep(5.0)
        for name, p, f in reversed(procs):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            f.close()


# ---------- 지도 쌓기 (Gazebo·ROS 없이 도는 순수 함수) ----------
def interp_pose(track, t):
    """track (N, 4) [t, x, y, yaw] 에서 시각 t 의 자세를 선형 보간(yaw 는 감아서). 범위 밖이면 None."""
    ts = track[:, 0]
    if t < ts[0] or t > ts[-1]:
        return None
    i = int(np.searchsorted(ts, t))
    if i == 0:
        return tuple(track[0, 1:])
    a, b = track[i - 1], track[i]
    u = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
    yaw = a[3] + u * dm.wrap(b[3] - a[3])
    return (a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), dm.wrap(yaw))


def spin_correct(x, y, yaw, rc):
    """odom 자세(odom 틀)를 모델 원점 자세로: p + (I − R(yaw))·rc.

    제자리 회전의 실제 중심이 모델 원점에서 몸체 기준 rc 만큼 떨어져 있으면, 바퀴로 셈한 odom(회전 중심을
    base_link 로 봄)과 모델 원점은 yaw 에만 달린 (I − R(yaw))·rc 만큼 어긋남(12/3 기록: yaw 0 → 0, ±π → 2·rc)."""
    c, s_ = math.cos(yaw), math.sin(yaw)
    return (x + rc[0] - (c * rc[0] - s_ * rc[1]), y + rc[1] - (s_ * rc[0] + c * rc[1]), yaw)


def world_track(rec, pose, rc=(0.0, 0.0)):
    """기록에서 world 자세 줄 (N, 4). odom 은 (rc 로 고친 뒤) odom_to_world(START) 로 바꿈."""
    if pose == "truth":
        tr = rec["truth"]
        return tr[np.argsort(tr[:, 0])]
    start = tuple(rec["start"])
    od = rec["odom"]
    od = od[np.argsort(od[:, 0])]
    w = np.array([(t, *dm.odom_to_world(start, *spin_correct(x, y, yaw, rc))) for t, x, y, yaw in od])
    return w


def fit_spin_center(rec, t_from=None, t_to=None):
    """odom 과 정답에서 rc 를 최소제곱으로 맞춤(odom 틀). truth − odom = (I − R(yaw))·rc 가 rc 에 선형."""
    start = tuple(rec["start"])
    od = rec["odom"][np.argsort(rec["odom"][:, 0])]
    tr = world_track(rec, "truth")
    c0, s0 = math.cos(start[2]), math.sin(start[2])
    A, b = [], []
    for t, x, y, yaw in od:
        if (t_from is not None and t < t_from) or (t_to is not None and t > t_to):
            continue
        q = interp_pose(tr, t)
        if q is None:
            continue
        dx, dy = q[0] - start[0], q[1] - start[1]          # 정답을 odom 틀로
        tx, ty = c0 * dx + s0 * dy, -s0 * dx + c0 * dy
        c, s_ = math.cos(yaw), math.sin(yaw)
        A += [[1 - c, s_], [-s_, 1 - c]]
        b += [tx - x, ty - y]
    sol, *_ = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)
    return float(sol[0]), float(sol[1])


def pose_error(rec, rc=(0.0, 0.0), t_from=None, t_to=None, step=5):
    """odom(rc 로 고침) − 정답, 같은 시각. (위치 최대, 위치 95 %, yaw 최대 도)."""
    od = world_track(rec, "odom", rc)
    tr = world_track(rec, "truth")
    d, a = [], []
    for t, x, y, yaw in od[::step]:
        if (t_from is not None and t < t_from) or (t_to is not None and t > t_to):
            continue
        q = interp_pose(tr, t)
        if q is not None:
            d.append(math.hypot(x - q[0], y - q[1]))
            a.append(abs(dm.wrap(yaw - q[2])))
    d = np.array(d)
    return float(d.max()), float(np.percentile(d, 95)), math.degrees(max(a))


def accumulate(bounds, res, scans, poses, meta, max_range):
    """점유 칸 세기. scans: [(ranges)], poses: world 로봇 자세 [(x, y, yaw)]. hits·passes (H, W) 를 돌려줌.

    빛줄기마다 lidar 에서 끝점 앞까지 res/2 간격 표본 칸은 지나감(passes), 끝점 칸은 맞음(hits·passes).
    거리가 range_max 이상·max_range 넘음·유한하지 않음이면 그 빛줄기는 쓰지 않음."""
    x0, y0, x1, y1 = bounds
    W, H = int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res))
    hits = np.zeros((H, W), np.int32)
    passes = np.zeros((H, W), np.int32)
    a_min, a_inc, r_min, r_max = meta
    for ranges, (px, py, pyaw) in zip(scans, poses):
        lx = px + math.cos(pyaw) * LIDAR[0] - math.sin(pyaw) * LIDAR[1]
        ly = py + math.sin(pyaw) * LIDAR[0] + math.cos(pyaw) * LIDAR[1]
        r = np.asarray(ranges, dtype=float)
        ang = pyaw + a_min + a_inc * np.arange(r.size)
        ok = np.isfinite(r) & (r >= r_min) & (r < r_max - 1e-3) & (r <= max_range)
        if not ok.any():
            continue
        r, ang = r[ok], ang[ok]
        ex, ey = lx + r * np.cos(ang), ly + r * np.sin(ang)
        # 지나간 칸: 끝점 앞 res/2 까지
        for k in range(r.size):
            n = max(1, int((r[k] - res / 2) / (res / 2)))
            s = np.linspace(0.0, max(0.0, r[k] - res / 2), n)
            cx = ((lx + s * math.cos(ang[k]) - x0) / res).astype(int)
            cy = ((ly + s * math.sin(ang[k]) - y0) / res).astype(int)
            m = (cx >= 0) & (cx < W) & (cy >= 0) & (cy < H)
            cells = np.unique(cy[m] * W + cx[m])
            np.add.at(passes.reshape(-1), cells, 1)
        hx, hy = ((ex - x0) / res).astype(int), ((ey - y0) / res).astype(int)
        m = (hx >= 0) & (hx < W) & (hy >= 0) & (hy < H)
        np.add.at(hits, (hy[m], hx[m]), 1)
        np.add.at(passes, (hy[m], hx[m]), 1)
    return hits, passes


def classify(hits, passes, min_pass=MIN_PASS, occ_ratio=OCC_RATIO):
    """칸 값: 100 점유, 0 빈, −1 모름 (0행 = 아래 = 작은 y)."""
    g = np.full(hits.shape, -1, np.int16)
    seen = passes >= min_pass
    ratio = np.where(passes > 0, hits / np.maximum(passes, 1), 0.0)
    g[seen & (ratio > occ_ratio)] = 100
    g[seen & (ratio <= occ_ratio)] = 0
    return g


def write_map(out, grid, res, origin_xy, note="", yaml_comments=()):
    """map_saver(trinary) 와 같은 .pgm·.yaml. origin 은 world 숫자. note 는 .pgm 머리 주석 한 줄(만든 방법)."""
    pgm, yml = dm.map_paths(out)
    img = np.full(grid.shape, 205, np.uint8)
    img[grid == 100] = 0
    img[grid == 0] = 254
    img = img[::-1]  # .pgm 0행 = 위
    with open(pgm, "wb") as f:
        note = " ".join(str(note).split())  # 주석 한 줄 안에 줄바꿈이 들어가지 않게
        head = f"P5\n# CREATOR: d_map_odom_grid.py {res:.3f} m/pix\n"
        if note:
            head += f"# {note}\n"
        f.write(f"{head}{img.shape[1]} {img.shape[0]}\n255\n".encode())
        f.write(img.tobytes())
    comment = "".join(f"# {' '.join(str(c).split())}\n" for c in (yaml_comments or ()))
    yml.write_text(f"{comment}image: {pgm.name}\nmode: trinary\nresolution: {res}\n"
                   f"origin: [{round(origin_xy[0], 6)}, {round(origin_xy[1], 6)}, 0.0]\nnegate: 0\n"
                   f"occupied_thresh: 0.65\nfree_thresh: 0.196\n")
    return pgm, yml


def default_bounds(margin=0.5):
    w = dm._LAYOUT["walls"]["inner_m"]
    return (w["x_min"] - margin, w["y_min"] - margin, w["x_max"] + margin, w["y_max"] + margin)


def rec_lidar_z(rec):
    """기록 때 라이다 높이. 12/3 오후 이전 기록에는 없어 지금 SENSOR_FRAMES 값(기록한 로봇과 같을 때만 맞음)."""
    return float(rec["lidar_z"]) if "lidar_z" in getattr(rec, "files", rec) else LIDAR[2]


def rec_label(rec, label=None):
    """머리 주석에 남길 기록 이름. 로컬 경로를 저장소 파일에 남기지 않도록 「부모 폴더/파일 이름」만(또는 label)."""
    if label:
        return label
    p = Path(rec)
    return f"{p.parent.name}/{p.name}" if p.parent.name else p.name


def build(args):
    try:
        dm.check_out(args.out, args.force)
    except ValueError as e:
        print(f"멈춤: {e}", flush=True)
        return 5
    rec = np.load(args.rec)
    track = world_track(rec, args.pose, (args.rc_x, args.rc_y))
    t0, t1 = (args.t_from or -np.inf), (args.t_to or np.inf)
    scans, poses = [], []
    for t, r in zip(rec["scan_t"], rec["scan_r"]):
        if not (t0 <= t <= t1):
            continue
        p = interp_pose(track, t)
        if p is not None:
            scans.append(r)
            poses.append(p)
    bounds = default_bounds()
    # 칸 경계를 world 0 에 맞춰 둠(origin 이 res 의 배수)
    bounds = tuple(math.floor(b / args.res) * args.res if i < 2 else b for i, b in enumerate(bounds))
    hits, passes = accumulate(bounds, args.res, scans, poses, tuple(rec["scan_meta"]), args.max_range)
    grid = classify(hits, passes)
    note = (f"pose={args.pose} rc=({args.rc_x:g},{args.rc_y:g}) rec={rec_label(args.rec, args.rec_label)}"
            + (f" t=[{args.t_from},{args.t_to}]" if args.t_from is not None or args.t_to is not None else "")
            + f" max_range={args.max_range:g} robot={ROBOT_MODEL} lidar_z={rec_lidar_z(rec):g}"
            + (f" {args.note}" if args.note else ""))
    pgm, yml = write_map(args.out, grid, args.res, bounds[:2], note, args.yaml_comment or ())
    print(f"지도 {yml}: 자세 {args.pose} rc=({args.rc_x:+.4f}, {args.rc_y:+.4f}), 스캔 {len(scans)}, 최대 거리 {args.max_range} m, 칸 {args.res} m, "
          f"점유 {(grid == 100).sum()} 빈 {(grid == 0).sum()}", flush=True)
    return 0


# ---------- 되돌아옴 일치 ----------
def revisit_table(rec, radius=0.1, rc=(0.0, 0.0)):
    """같은 경유점 근처(정답 기준 radius 안)에 다시 선 때마다 odom − 정답 차이. [(이름, 회, 시각, dx, dy, dyaw)]."""
    od = world_track(rec, "odom", rc)
    tr = world_track(rec, "truth")
    rows = []
    for name, (wx, wy) in dm.P.items():
        d = np.hypot(tr[:, 1] - wx, tr[:, 2] - wy)
        near = d < radius
        # 머문 구간마다 한 번(구간 가운데 시각)
        idx = np.where(near)[0]
        if idx.size == 0:
            continue
        groups = np.split(idx, np.where(np.diff(idx) > 1)[0] + 1)
        for k, g in enumerate(groups, 1):
            t = tr[g[len(g) // 2], 0]
            a, b = interp_pose(od, t), interp_pose(tr, t)
            if a is None or b is None:
                continue
            rows.append((name, k, t, a[0] - b[0], a[1] - b[1], dm.wrap(a[2] - b[2])))
    return rows


def calib(args):
    rec = np.load(args.rec)
    rc = fit_spin_center(rec, t_to=args.t_to)
    print(f"회전 중심 rc (t ≤ {args.t_to} s 로 맞춤) = ({rc[0]:+.4f}, {rc[1]:+.4f}) m")
    for name, r_ in (("고치기 전", (0.0, 0.0)), ("고친 뒤", rc)):
        for lab, tf, tt in (("맞춘 구간", None, args.t_to), ("나머지", args.t_to, None)):
            mx, p95, yaw = pose_error(rec, r_, tf, tt)
            print(f"  {name} {lab}: odom − 정답 위치 최대 {mx:.4f} m, 95 % {p95:.4f} m, yaw 최대 {yaw:.2f}°")
    return 0


def revisit(args):
    rec = np.load(args.rec)
    rows = revisit_table(rec, rc=(args.rc_x, args.rc_y))
    worst = 0.0
    for name, k, t, dx, dy, dyaw in sorted(rows, key=lambda r: r[2]):
        e = math.hypot(dx, dy)
        worst = max(worst, e)
        print(f"  {t:8.1f} s {name:10} {k}회  odom−정답 ({dx:+.3f}, {dy:+.3f}) m {math.degrees(dyaw):+.2f}°  |{e:.3f}|")
    print(f"최대 {worst:.3f} m")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("record")
    r.add_argument("--world", default=str(ROOT / "simulation" / "worlds" / "sort_classroom.sdf"))
    r.add_argument("--world-name", default=None)
    r.add_argument("--log-dir", required=True)
    r.add_argument("--wait-s", type=float, default=15.0)
    r.add_argument("--drive-timeout-s", type=float, default=1800.0)
    r.add_argument("--domain-id", type=int, default=65)
    r.add_argument("--force", action="store_true")
    r.add_argument("--robot-sdf", default=None, help="로봇 model.sdf 사본(라이다 높이를 바꾼 것). 주면 그 사본으로 생성")
    r.add_argument("--lidar-z", type=float, default=None, help="라이다 높이(m). --robot-sdf 의 값과 같아야 함")
    b = sub.add_parser("build")
    b.add_argument("--rec", required=True)
    b.add_argument("--out", required=True)
    b.add_argument("--pose", choices=("odom", "truth"), default="odom")
    b.add_argument("--res", type=float, default=0.05)
    b.add_argument("--max-range", type=float, default=8.0, help="지도에 쓰는 라이다 거리 상한(m)")
    b.add_argument("--t-from", type=float, default=None, help="이 시각(시뮬 s)부터의 스캔만")
    b.add_argument("--t-to", type=float, default=None)
    b.add_argument("--rec-label", default=None, help=".pgm 머리 주석에 쓸 기록 이름(기본: 부모 폴더/파일 이름)")
    b.add_argument("--rc-x", type=float, default=0.0, help="제자리 회전 중심(몸체 x, m). calib 로 구함")
    b.add_argument("--rc-y", type=float, default=0.0, help="제자리 회전 중심(몸체 y, m)")
    b.add_argument("--force", action="store_true")
    b.add_argument("--note", default="", help=".pgm 머리 주석 줄 끝에 덧붙일 말(ASCII 권장)")
    b.add_argument("--yaml-comment", action="append", help=".yaml 맨 위 주석 줄(여러 번)")
    c = sub.add_parser("calib")
    c.add_argument("--rec", required=True)
    c.add_argument("--t-to", type=float, default=30.0, help="이 시각(시뮬 s)까지의 자료로만 맞춤(기본: 첫 제자리 회전)")
    v = sub.add_parser("revisit")
    v.add_argument("--rec", required=True)
    v.add_argument("--rc-x", type=float, default=0.0)
    v.add_argument("--rc-y", type=float, default=0.0)
    rr = sub.add_parser("_recorder")
    rr.add_argument("out")
    rr.add_argument("--world-name", default="sort_cell")
    rr.add_argument("--lidar-z", type=float, default=None)
    rr.add_argument("--scan-world-z", type=float, default=None)
    a = ap.parse_args()
    if a.cmd == "_recorder":
        sys.exit(_recorder(a.out, world_name=a.world_name, lidar_z=a.lidar_z, scan_world_z=a.scan_world_z))
    sys.exit({"record": record, "build": build, "revisit": revisit, "calib": calib}[a.cmd](a))


if __name__ == "__main__":
    main()
