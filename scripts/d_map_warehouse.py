#!/usr/bin/env python3
"""강의실 월드 매핑 (지도·좌표 기능 담당자 D). 설계: docs/design/D담당_지도_좌표_상세설계.md §5.2~§5.4.

12/2 창고 판(sort_warehouse_v0)으로 처음 만들었고, 12/3 강의실 판(sort_classroom.sdf, layout.yaml)으로 바꿈.
시작 자세와 통로·회전 지점은 config/logistics/layout.yaml 에서 읽음(mapping_start_pose, aisle_nodes).

한 번에 하는 일 (`run`):
  1. scripts/amr_spawn.launch.py 로 월드(헤드리스)와 이동 로봇 amr1 을 매핑 시작 자세에 띄움
  2. slam_toolbox 비동기 매핑을 amr1 이름공간에서 띄우고 lifecycle configure·activate (config/logistics/slam_toolbox_mapping.yaml)
  3. ROUTE 를 따라 돌고(왼쪽 고리·오른쪽 고리, 각각 시작한 곳으로 돌아와 고리를 닫음) 시작점으로 돌아옴 (odom 기준 주행)
  4. map_saver_cli 로 점유 지도 저장, .yaml origin 에 시작 자세 (x0, y0) 를 더해 map 숫자 = world 숫자 (§5.3)
  5. 띄운 프로세스를 모두 끝냄

    source /opt/ros/jazzy/setup.bash
    python3 scripts/d_map_warehouse.py run --out <작업 폴더>/map --log-dir <작업 폴더>
    # --out 이 이미 있는 지도(.pgm/.yaml)이면 멈춤(덮어쓰려면 --force). 월드 이름은 --world SDF 의 <world name>
    # (--world-name 을 주면 그 값과 같아야 함). 주행이 한 단계라도 시간 초과면 그 자리에서 멈추고 지도를 저장하지 않음.
    # 주행만 (월드·로봇·slam 이 이미 떠 있을 때)
    python3 scripts/d_map_warehouse.py drive
    # §5.4 「지도 = 월드」: 벽 모서리 4곳 + 고정 물체 모서리 2곳을 지도에서 읽어 월드 파일 값과 비교
    python3 scripts/d_map_warehouse.py check --map config/logistics/map/sort_classroom_v1.yaml   # v1 = odom 중심 지도(scripts/d_map_odom_grid.py), v0 = 이 스크립트 run(미달)
    # §5.4 「다시 불러오기」: map_server 만 띄워 3번 불러 /map 해상도·원점·크기를 파일과 비교
    python3 scripts/d_map_warehouse.py reload --map config/logistics/map/sort_classroom_v1.yaml --log-dir <작업 폴더>

자세 그래프(.posegraph·.data)는 저장하지 않습니다(§5.2, 넘기는 것은 점유 지도뿐).
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
LAYOUT = ROOT / "config" / "logistics" / "layout.yaml"


def load_layout(path=LAYOUT):
    d = yaml.safe_load(Path(path).read_text())
    sp = d["mapping_start_pose"]
    nodes = {a["node_id"]: (a["x"], a["y"]) for a in d.get("aisle_nodes", [])}
    return d, (float(sp["x"]), float(sp["y"]), float(sp["theta"])), nodes


_LAYOUT, START, _NODES = load_layout()  # START = layout.yaml mapping_start_pose, world (−2.975, 1.65, 0)

# 매핑 때만 쓰는 지점 (layout.yaml 에 없음, 빈 로봇만 지나감). 벨트 앞 띠 강의실 y_c 2.85 = world x −0.125:
# 책상 r1 윗판(y_c 2.25)·벨트 받침 겉모양(y_c 3.385)에서 0.53 m 넘게 떨어져 빈 로봇이 돌 수 있음(회전 0.265 m 필요).
# 가운데 왼쪽 통로(y_w 1.65)·가운데 오른쪽 통로(y_w −1.65, 책상 c2·c3 사이)와 벽 통로(|y_w| 5.30)를 이어 고리를 만듦.
# 팔 받침(world 0, 0) 앞을 지나 왼쪽 ↔ 오른쪽을 건너지 않음(§4.5, 「벨트 앞 좌우 건너기」 불가).
FRONT_X = -0.125
_Y_ML = START[1]                       # 가운데 왼쪽 통로 1.65
_Y_WL = _NODES["TP_CELL_2"][1]         # 왼쪽 벽 통로 5.30
_Y_WR = _NODES["TP_CELL_1"][1]         # 오른쪽 벽 통로 −5.30
_X_BACK = _NODES["AISLE_M_B"][0]       # 뒤줄 −6.865
MAP_ONLY = {
    "FRONT_L": (FRONT_X, _Y_ML), "FRONT_L_W": (FRONT_X, _Y_WL),
    # 오른쪽은 왼쪽과 대칭으로 둠: 책상 c1·c3 이 강의실 x_c 0 에 대칭(world y ±3.6)이라 가운데 오른쪽 통로가
    # y_w −1.65(책상 c2·c3 사이 가운데). 대칭은 tests/unit/test_d_map_warehouse_302.py 에서 월드 파일로 확인함
    "FRONT_R": (FRONT_X, -_Y_ML), "FRONT_R_W": (FRONT_X, _Y_WR),
    "AISLE_MR_B": (_X_BACK, -_Y_ML),   # 가운데 오른쪽 통로 뒤 끝 (강의실 (1.65, −3.89))
}
P = {**_NODES, **MAP_ONLY, "START": START[:2]}

# slam_toolbox 덮어쓰기 (12/3, config/logistics/slam_toolbox_mapping.yaml 은 그대로 두고 여기서만).
# 강의실은 벨트와 나란한 벨트 앞 띠·벽 통로가 길고 책상 다리가 1.6·3.6 m 간격으로 되풀이되어, 기본 탐색 창
# (±0.25 m, ±20°, 고리 ±4 m)에서는 스캔 맞추기가 다른 책상 다리에 붙어 1 m 넘게 미끄러졌음(12/3 2차 실행).
# 시뮬레이션 odom 은 Gazebo 정답과 몇 mm 안이라, 탐색 창을 odom 둘레로 좁혀 작은 오차만 바로잡게 함.
SLAM_OVERRIDES = {
    "correlation_search_space_dimension": 0.1,   # 기본(이 파일 값) 0.5 → ±0.05 m
    "coarse_search_angle_offset": 0.0873,        # 0.349(±20°) → ±5°
    "loop_search_space_dimension": 1.0,          # 8.0(±4 m) → ±0.5 m. 책상 간격 1.6 m 보다 작게
}


def _go(name):
    return ("go", *P[name], name)


# 주행 경로 (world 좌표). ("go", x, y, 이름) 직진(먼저 제자리에서 그 방향으로 돎), ("spin",) 제자리 한 바퀴,
# ("face", yaw) 그 방향으로 돎. 제자리 회전은 회전 지점(TP_*·AISLE_*)과 위 매핑 지점에서만.
# 벨트 옆 진입 직선(TP_CELL → PRE_CELL, 틈 0.07 m)에는 들어가지 않음.
ROUTE = [
    ("spin",),
    # 왼쪽 고리: 시작 → 벨트 앞 띠 → 왼쪽 벽 통로 → 뒤줄 → 가운데 왼쪽 통로 → 시작
    _go("FRONT_L"), ("spin",),
    _go("FRONT_L_W"), _go("TP_CELL_2"), ("spin",),
    _go("AISLE_L_B"), ("spin",),
    _go("AISLE_M_B"), ("spin",),
    _go("START"), ("spin",),                                # 고리 1 닫힘
    # 출하 줄(충전소 쪽)을 보고 돌아옴
    _go("AISLE_M_B"), _go("TP_SHIP"), ("spin",), _go("AISLE_M_B"),
    # 오른쪽 고리: 뒤줄 → 오른쪽 벽 통로 → 벨트 앞 띠 → 가운데 오른쪽 통로 → 뒤줄
    _go("AISLE_MR_B"), ("spin",),
    _go("AISLE_R_B"), ("spin",),
    _go("TP_CELL_1"), ("spin",),
    _go("FRONT_R_W"), _go("FRONT_R"), ("spin",),
    _go("AISLE_MR_B"), ("spin",),                           # 고리 2 닫힘
    _go("AISLE_M_B"),
    _go("START"), ("spin",), ("face", START[2]),            # 시작점으로 돌아옴
]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def odom_to_world(start, ox, oy, oyaw):
    """odom 자세 → world 자세. odom 원점 = 생성 자세 start (x, y, yaw) (#302 6)."""
    c, s_ = math.cos(start[2]), math.sin(start[2])
    return (start[0] + c * ox - s_ * oy, start[1] + s_ * ox + c * oy, wrap(oyaw + start[2]))


def run_route(route, do_step, report=print):
    """route 단계를 차례로 do_step(step) 으로 돌림. 처음 실패(시간 초과)에서 멈추고 False (#302 5).

    남은 단계를 이어 가면 다른 자리에서 다음 직진을 시작해 가구 쪽으로 갈 수 있음."""
    for i, step in enumerate(route):
        if not do_step(step):
            report(f"단계 {i} {step} 시간 초과: 남은 {len(route) - i - 1} 단계를 하지 않고 멈춤")
            return False
    return True


def drive(ns="amr1", v_max=0.25, w_max=0.6):
    """odom 을 보며 ROUTE 를 따라 cmd_vel(TwistStamped)을 냄. odom 원점 = 생성 자세(START)로 봄."""
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter

    rclpy.init()
    node = Node("d_map_driver", parameter_overrides=[Parameter("use_sim_time", value=True)])
    pub = node.create_publisher(TwistStamped, f"/{ns}/cmd_vel", 10)
    st = {"pose": None, "odom": None}

    def on_odom(m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        ox, oy = m.pose.pose.position.x, m.pose.pose.position.y
        st["odom"] = (ox, oy, yaw)
        st["pose"] = odom_to_world(START, ox, oy, yaw)

    node.create_subscription(Odometry, f"/{ns}/odom", on_odom, 10)

    # 기록용: slam_toolbox 가 내는 map → odom (/amr1/tf). map 원점 = 생성 자세라 world = START ∘ map → odom ∘ odom 자세
    from tf2_msgs.msg import TFMessage
    st["m2o"] = None

    def on_tf(m):
        for t in m.transforms:
            if t.header.frame_id == "map" and t.child_frame_id == "odom":
                q = t.transform.rotation
                st["m2o"] = (t.transform.translation.x, t.transform.translation.y,
                             math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    node.create_subscription(TFMessage, f"/{ns}/tf", on_tf, 50)

    def slam_world():
        if st["m2o"] is None or st["odom"] is None:
            return None
        mx, my, myaw = st["m2o"]
        ox, oy, oyaw = st["odom"]
        x = mx + math.cos(myaw) * ox - math.sin(myaw) * oy
        y = my + math.sin(myaw) * ox + math.cos(myaw) * oy
        return odom_to_world(START, x, y, myaw + oyaw)

    def truth():
        """Gazebo 정답 자세(gz model -p). 읽지 못하면 None."""
        try:
            out = subprocess.run(["gz", "model", "-m", ns, "-p"], capture_output=True, text=True, timeout=10).stdout
        except (OSError, subprocess.TimeoutExpired):
            return None
        lines = out.splitlines()
        for i, line in enumerate(lines):
            if "XYZ" in line and i + 2 < len(lines):
                try:
                    xyz = [float(v) for v in lines[i + 1].strip().strip("[]").split()]
                    rpy = [float(v) for v in lines[i + 2].strip().strip("[]").split()]
                    return (xyz[0], xyz[1], rpy[2])
                except ValueError:
                    return None
        return None

    def send(v, w):
        t = TwistStamped()
        t.header.stamp = node.get_clock().now().to_msg()
        t.header.frame_id = "base_link"
        t.twist.linear.x, t.twist.angular.z = v, w
        pub.publish(t)

    def spin_until(cond, timeout_s=120.0):
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(node, timeout_sec=0.05)
            if st["pose"] is not None and cond():
                return True
        return False

    def turn_to(yaw_goal):
        def step():
            e = wrap(yaw_goal - st["pose"][2])
            if abs(e) < 0.02:
                send(0.0, 0.0)
                return True
            send(0.0, max(-w_max, min(w_max, 1.5 * e)) if abs(e) > 0.15 else math.copysign(0.15, e))
            return False
        return spin_until(step)

    def line_to(x, y, reverse=False):
        def step():
            px, py, pyaw = st["pose"]
            dx, dy = x - px, y - py
            d = math.hypot(dx, dy)
            if d < 0.02:
                send(0.0, 0.0)
                return True
            head = math.atan2(dy, dx) + (math.pi if reverse else 0.0)
            e = wrap(head - pyaw)
            v = min(v_max, 0.6 * d + 0.03) * (-1.0 if reverse else 1.0)
            send(v if abs(e) < 0.3 else 0.0, max(-w_max, min(w_max, 2.0 * e)))
            return False
        px, py, _ = st["pose"]
        head = math.atan2(y - py, x - px) + (math.pi if reverse else 0.0)
        return turn_to(head) and spin_until(step)

    def full_spin():
        start_yaw = st["pose"][2]
        acc, last = 0.0, start_yaw

        def step():
            nonlocal acc, last
            y = st["pose"][2]
            acc += wrap(y - last)
            last = y
            if acc >= 2 * math.pi:
                send(0.0, 0.0)
                return True
            send(0.0, 0.5)
            return False
        return spin_until(step, timeout_s=180.0)

    spin_until(lambda: True, timeout_s=30.0)
    if st["pose"] is None:
        print("odom 을 받지 못함", flush=True)
        return 2
    t_sim0 = node.get_clock().now().nanoseconds
    t_wall0 = time.monotonic()
    fmt = lambda q: "-" if q is None else f"({q[0]:.3f}, {q[1]:.3f}, {q[2]:.3f})"  # noqa: E731

    def do_step(step):
        if step[0] == "spin":
            r = full_spin()
        elif step[0] == "face":
            r = turn_to(step[1])
        else:
            r = line_to(step[1], step[2], reverse=(step[0] == "back"))
            step = (step[0], step[3]) if len(step) > 3 else step
        p = st["pose"]
        print(f"step {step} -> {'ok' if r else 'TIMEOUT'} pose=({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}) "
              f"slam={fmt(slam_world())} truth={fmt(truth())}", flush=True)
        return r

    ok = run_route(ROUTE, do_step, report=lambda m: print(m, flush=True))
    send(0.0, 0.0)
    sim_s = (node.get_clock().now().nanoseconds - t_sim0) / 1e9
    wall_s = time.monotonic() - t_wall0
    print(f"drive done ok={ok} sim_s={sim_s:.1f} wall_s={wall_s:.1f} rtf={sim_s / wall_s:.3f}", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


def shift_origin(yaml_path: Path, dx: float, dy: float):
    """map_saver .yaml 의 origin 에 (dx, dy) 를 더함 (§5.3 2번). 바꾸기 전·후 origin 을 돌려줌.

    맨 위 키 `origin:` 이 정확히 한 줄 있고 [x, y, yaw] 로 읽혀야 함. 아니면 파일을 건드리지 않고 ValueError
    (#302 3: 앞 공백이 있는 `  origin:` 은 맨 위 키가 아니라 못 찾은 것으로 봄)."""
    lines = yaml_path.read_text().splitlines()
    idx = [i for i, line in enumerate(lines) if line.startswith("origin:")]
    if len(idx) != 1:
        raise ValueError(f"{yaml_path}: 맨 위 origin 줄이 {len(idx)}개(1개여야 함)")
    i = idx[0]
    try:
        vals = [float(v) for v in lines[i].split("[", 1)[1].split("]", 1)[0].split(",")]
    except (IndexError, ValueError) as e:
        raise ValueError(f"{yaml_path}: origin 을 읽지 못함: {lines[i]!r}") from e
    if len(vals) != 3:
        raise ValueError(f"{yaml_path}: origin 값이 3개가 아님: {lines[i]!r}")
    before = list(vals)
    after = [round(vals[0] + dx, 6), round(vals[1] + dy, 6), vals[2]]
    lines[i] = f"origin: [{after[0]}, {after[1]}, {after[2]}]"
    yaml_path.write_text("\n".join(lines) + "\n")
    return before, after


def map_paths(out):
    """map_saver_cli -f <out> 이 쓰는 두 파일. 이름에 점이 있어도 확장자를 덧붙임 (#302 4)."""
    return Path(str(out) + ".pgm"), Path(str(out) + ".yaml")


def sdf_world_name(world):
    """SDF 파일의 <world name> 값."""
    import xml.etree.ElementTree as ET
    w = ET.parse(world).getroot().find("world")
    if w is None or not w.get("name"):
        raise ValueError(f"{world}: <world name> 이 없음")
    return w.get("name")


def resolve_world_name(world, given=None):
    """월드 이름: 인자로 주면 그 값, 안 주면 SDF 에서 읽음. 둘이 다르면 ValueError (#302 2)."""
    name = sdf_world_name(world)
    if given is not None and given != name:
        raise ValueError(f"--world-name {given} 이 {world} 의 <world name> {name} 과 다름")
    return name


def check_out(out, force=False):
    """--out 이 이미 있는 지도 파일을 가리키면 거부(덮어쓰려면 force) (#302 2)."""
    exist = [str(f) for f in map_paths(out) if f.exists()]
    if exist and not force:
        raise ValueError(f"이미 있는 지도를 덮어쓰지 않음(--force 로만): {', '.join(exist)}")
    return exist


def run(args):
    try:
        world_name = resolve_world_name(args.world, args.world_name)
        check_out(args.out, args.force)
    except (ValueError, OSError) as e:
        print(f"멈춤: {e}", flush=True)
        return 5
    log_dir = Path(args.log_dir).resolve()
    log_dir.mkdir(parents=True, exist_ok=True)
    out = Path(args.out).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env["RCUTILS_LOGGING_BUFFERED_STREAM"] = "0"  # 로그를 바로 파일로 (고리 닫힘 근거)
    env["PYTHONUNBUFFERED"] = "1"
    # 같은 기계에서 도는 다른 시뮬레이션과 섞이지 않게 Gazebo 분할·ROS 도메인을 따로 씀
    env.setdefault("GZ_PARTITION", f"d_map_{os.getpid()}")
    env.setdefault("ROS_DOMAIN_ID", str(args.domain_id))
    print(f"GZ_PARTITION={env['GZ_PARTITION']} ROS_DOMAIN_ID={env['ROS_DOMAIN_ID']}", flush=True)
    slam_over = dict(SLAM_OVERRIDES)
    for kv in args.slam_set or []:
        k, v = kv.split("=", 1)
        slam_over[k] = v
    print(f"slam_toolbox 덮어쓰기: {slam_over}", flush=True)
    procs = []

    def start(name, cmd):
        f = open(log_dir / f"{name}.log", "w")
        p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, env=env, start_new_session=True, cwd=ROOT)
        procs.append((name, p, f))
        print(f"started {name}: {' '.join(cmd)}", flush=True)
        return p

    def call(name, cmd, timeout_s, log_name=None):
        """명령 하나를 끝날 때까지 돌림. 시간을 넘기면 프로세스 묶음을 끝내고 실패(None)를 돌려줌."""
        f = open(log_dir / log_name, "w") if log_name else None
        try:
            p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT if f else None, env=env, cwd=ROOT,
                                 start_new_session=True)
            try:
                return p.wait(timeout=timeout_s)
            except subprocess.TimeoutExpired:
                print(f"{name}: {timeout_s:.0f} s 안에 끝나지 않아 멈춤", flush=True)
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                p.wait()
                return None
        finally:
            if f:
                f.close()

    try:
        start("spawn", ["ros2", "launch", str(ROOT / "scripts" / "amr_spawn.launch.py"),
                        f"world:={Path(args.world).resolve()}", f"world_name:={world_name}",
                        f"x:={START[0]}", f"y:={START[1]}", f"yaw:={START[2]}"])
        time.sleep(args.wait_s)
        start("slam", ["stdbuf", "-oL", "-eL", "ros2", "run", "slam_toolbox", "async_slam_toolbox_node", "--ros-args",
                       "-r", "__ns:=/amr1", "-r", "/tf:=/amr1/tf", "-r", "/tf_static:=/amr1/tf_static",
                       "--params-file", str(ROOT / "config" / "logistics" / "slam_toolbox_mapping.yaml"),
                       "-p", "use_sim_time:=true"]
              + [a for k, v in slam_over.items() for a in ("-p", f"{k}:={v}")])
        time.sleep(5.0)
        for tr in ("configure", "activate"):  # slam_toolbox 2.8 은 lifecycle 노드
            rc_tr = call(f"slam lifecycle {tr}", ["ros2", "lifecycle", "set", "/amr1/slam_toolbox", tr], 30.0)
            print(f"slam lifecycle {tr} rc={rc_tr}", flush=True)
            if rc_tr != 0:
                print(f"slam_toolbox {tr} 실패(rc={rc_tr}): 주행 전에 멈춤. {log_dir / 'slam.log'} 확인", flush=True)
                return 3
        time.sleep(5.0)
        rc = call("drive", [sys.executable, __file__, "drive"], args.drive_timeout_s, "drive.log")
        print(f"drive rc={rc}", flush=True)
        if rc != 0:  # #302 5: 주행이 끝까지 가지 못한 지도는 저장·원점 이동을 하지 않음
            print(f"주행 실패(rc={rc}): 지도를 저장하지 않음. {log_dir / 'drive.log'} 확인", flush=True)
            return 1
        time.sleep(args.settle_s)  # 마지막 지도 갱신을 기다림
        rc_save = call("map_saver", ["ros2", "run", "nav2_map_server", "map_saver_cli", "-t", "/amr1/map",
                                     "-f", str(out), "--fmt", "pgm", "--ros-args", "-p", "use_sim_time:=true",
                                     "-p", "map_subscribe_transient_local:=true", "-p", "save_map_timeout:=10.0"],
                       60.0, "map_saver.log")
        print(f"map_saver rc={rc_save}", flush=True)
        _, y = map_paths(out)
        if rc_save != 0 or not y.exists():
            print(f"경고: 지도를 저장하지 못해(rc={rc_save}) origin 을 옮기지 않았음. {y} 는 map = world 로 맞춰지지 않음",
                  flush=True)
            return 4
        try:
            before, after = shift_origin(y, START[0], START[1])
        except ValueError as e:
            print(f"원점을 옮기지 못함: {e}. {y} 는 map = world 로 맞춰지지 않음", flush=True)
            return 6
        print(f"origin before={before} after={after}", flush=True)
        return 0
    finally:
        for name, p, f in reversed(procs):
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


# ---------- §5.4 「지도 = 월드」 ----------
def _lidar_z():
    """저장소 로봇 라이다 평면 높이(m) = scripts/amr_sdf.py SENSOR_FRAMES lidar_link z(12/3 0.08 → 0.04, 12/4 A 결정 → 0.06).
    값을 고정하지 않고 그대로 읽음. 그 높이의 표가 FACES_BY_Z 에 없으면 아래 MODEL_FACES 가 None 이 됨."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from amr_sdf import SENSOR_FRAMES
    return {f: z for f, x, y, z in SENSOR_FRAMES}["lidar_link"]


LIDAR_Z = _lidar_z()
FACES_Z = 0.04   # 아래 FACES(0.04 m 표)를 잰 높이. 로봇 높이(LIDAR_Z)와는 따로임: 로봇 높이의 표는 MODEL_FACES
# 월드 파일 값(라이다 높이 FACES_Z 에서 자른 겉모양, scripts/b_layout_clearance.py 의 Slicer 로 읽은 값).
# 0.04 m 로 만든 지도(머리 lidar_z=0.04)를 판정할 때 씀. 시험 test_faces_match_world_slice 가 높이마다 다시 잼.
# 면: (축, 월드 값, 빈 쪽 부호, 면을 따라 읽는 범위). 빈 쪽 부호 −1 = 면의 −쪽에서 라이다가 봄.
FACES = {
    # 앞벽 안쪽 면(강의실 y_c 4.95). 벨트(y −4.82~4.82)가 가려 벨트 끝 너머 두 토막만 보임. 문 틈 y −5.20~−4.20 과
    # 너트 상자(y ~4.93)는 뺌
    "wall_front": ("x", 1.975, -1, [(-5.90, -5.25), (5.00, 5.90)]),
    "wall_back": ("x", -7.925, +1, (-5.50, 5.50)),    # 뒤벽(y_c −4.95)
    "wall_left": ("y", 5.95, -1, (-6.90, 1.50)),      # 왼쪽 벽(x_c −5.95). 충전소 기둥 x −7.625~−7.225 은 뺌
    "wall_right": ("y", -5.95, +1, (-7.50, 1.00)),    # 오른쪽 벽(x_c 5.95)
    "belt_west": ("x", 0.42, -1, (-4.60, -1.00)),     # 벨트 받침 겉모양(frame.stl) 로봇 쪽 면, 상류 절반
    # 벨트 받침 상류 끝 면. 끝 가로대 면이라 높이에 따라 다름: 0.04 m −4.7925, 0.08 m −4.800. −4.82 는 옆 레일 끝(x 0.42~0.445,
    # 0.66~0.685)뿐이라 읽는 범위 밖(12/3 고침, 그전 표 값 −4.82 는 0.08 m 에서도 0.02 m 바깥이었음)
    "belt_up_end": ("y", -4.7925, -1, (0.44, 0.66)),
    "charger_front": ("y", 5.825, -1, (-7.60, -7.25)),  # 충전소 기둥 앞면(열린 쪽, 폭 0.40 m)
    # 충전소 기둥 끝 면(x −7.225)은 두께 0.05 m 라 칸줄이 1~2줄뿐이어서 최소 줄 수(MIN_LINES)를 채울 수 없음.
    # 강의실 월드의 다른 고정 물체(문판 0.04 m, 책상 다리 0.04 m, 너트 상자 0.12 m)도 두 면이 다 넓은 것이 없어,
    # 여섯째 점은 충전소 기둥 앞면 y 하나만 판정함(아래 CORNERS 의 x 면 None).
}
# 높이별 월드 면 값. 지도 머리 lidar_z 에 맞는 표로 판정(12/4: A 라이다 가안 0.06 m 판). 0.06 m 단면은 0.04 m 와
# belt_up_end 만 다름(끝 가로대 면, Slicer 0.0025 m 격자: 0.04 −4.7925, 0.05·0.08 −4.800, 0.06·0.07 −4.8025).
FACES_BY_Z = {
    0.04: FACES,
    0.06: {**FACES, "belt_up_end": ("y", -4.8025, -1, (0.44, 0.66))},
}
assert abs(FACES_Z - 0.04) < 1e-9 and FACES_BY_Z[FACES_Z] is FACES


def faces_for(z):
    """라이다 높이 z(m) 단면의 월드 면 값 표. 잰 높이가 아니면 None."""
    if z is None:
        return None
    for k, v in FACES_BY_Z.items():
        if abs(k - z) < 1e-6:
            return v
    return None


# 기본 월드 면 = 저장소 로봇 라이다 높이(LIDAR_Z)의 표. 잰 높이가 아니면 None(judge_map 이 표 없이는 멈추고, check 는 판정 안 함)
MODEL_FACES = faces_for(LIDAR_Z)


MIN_LINES, MIN_RATIO = 5, 0.5   # 면을 읽은 칸줄이 이보다 적으면 못 읽은 것으로 봄(잡음 몇 칸으로 통과하지 않게)
CORNERS = [  # 이름, x 면, y 면 (None 이면 그 축은 판정하지 않음)
    ("벽 앞·왼쪽 (강의실 −5.95, 4.95)", "wall_front", "wall_left"),
    ("벽 앞·오른쪽 (강의실 5.95, 4.95)", "wall_front", "wall_right"),
    ("벽 뒤·왼쪽 (강의실 −5.95, −4.95)", "wall_back", "wall_left"),
    ("벽 뒤·오른쪽 (강의실 5.95, −4.95)", "wall_back", "wall_right"),
    ("벨트 받침 상류 끝 로봇 쪽 (강의실 4.82, 3.395)", "belt_west", "belt_up_end"),
    ("충전소 기둥 앞면 (강의실 y_c −4.25, y 만)", None, "charger_front"),
]


def read_map(yaml_path):
    import numpy as np
    y = Path(yaml_path)
    meta = yaml.safe_load(y.read_text())
    img_path = (y.parent / meta["image"]) if not Path(meta["image"]).is_absolute() else Path(meta["image"])
    data = img_path.read_bytes()
    # P5 pgm: 머리 4토막(매직, 너비, 높이, 최댓값)
    parts, i = [], 0
    while len(parts) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while data[i:i + 1] != b"\n":
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        parts.append(data[i:j])
        i = j
    i += 1
    w, h = int(parts[1]), int(parts[2])
    img = np.frombuffer(data[i:i + w * h], dtype=np.uint8).reshape(h, w)
    p = (255 - img.astype(float)) / 255.0
    if meta.get("negate", 0):
        p = 1.0 - p
    occ = p > float(meta["occupied_thresh"])
    return meta, img, occ


def face_estimate(meta, occ, axis, value, free, span, band=0.15):
    """면을 가로지르는 칸줄마다 빈 쪽에서 처음 만나는 점유 칸(면 ±band 안)의 가운데를 읽고, 그 중앙값을 면 위치로 봄."""
    import numpy as np
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    h, w = occ.shape
    xs = ox + (np.arange(w) + 0.5) * res          # 열 가운데 x
    ys = oy + (h - np.arange(h) - 0.5) * res      # 행 가운데 y (0행 = 위 = 큰 y)
    spans = [span] if isinstance(span[0], (int, float)) else list(span)

    def in_span(v):
        m = np.zeros(v.shape, dtype=bool)
        for a, b in spans:
            m |= (v >= a) & (v <= b)
        return m
    vals = []
    if axis == "x":
        rows = np.where(in_span(ys))[0]
        cols = np.where(np.abs(xs - value) <= band)[0]
        for r in rows:
            hit = cols[occ[r, cols]]
            if hit.size:
                vals.append(xs[hit.min()] if free < 0 else xs[hit.max()])
    else:
        cols = np.where(in_span(xs))[0]
        rows = np.where(np.abs(ys - value) <= band)[0]
        for c in cols:
            hit = rows[occ[rows, c]]
            if hit.size:
                yv = ys[hit]
                vals.append(yv.min() if free < 0 else yv.max())
    n_lines = len(rows) if axis == "x" else len(cols)
    if len(vals) < MIN_LINES or len(vals) < MIN_RATIO * n_lines:
        return None, len(vals), n_lines
    return float(np.median(vals)), len(vals), n_lines


def judge_map(meta, occ, tol=0.03, table=None):
    """§5.4 「지도 = 월드」 판정. (면 읽기 dict, 모서리 줄 목록, 전체 통과) 를 돌려줌.
    table: 월드 면 값. 없으면 저장소 로봇 라이다 높이의 표(MODEL_FACES)."""
    FACES = table or MODEL_FACES
    if FACES is None:
        raise ValueError(f"저장소 로봇 라이다 {LIDAR_Z:g} m 단면의 월드 면 값이 없음(잰 높이 "
                         + ", ".join(f"{z:g}" for z in sorted(FACES_BY_Z)) + "). table 을 주거나 FACES_BY_Z 에 넣을 것")
    faces = {}
    for k, (axis, value, free, span) in FACES.items():
        faces[k] = face_estimate(meta, occ, axis, value, free, span)
    rows, ok_all = [], True
    for name, fx, fy in CORNERS:
        world = tuple(None if f is None else FACES[f][1] for f in (fx, fy))
        got = tuple(None if f is None else faces[f][0] for f in (fx, fy))
        if any(f is not None and g is None for f, g in zip((fx, fy), got)):
            rows.append({"name": name, "world": world, "map": got, "diff": None, "dist": None, "ok": False})
            ok_all = False
            continue
        diff = tuple(None if g is None else g - w for g, w in zip(got, world))
        dist = math.hypot(*[d for d in diff if d is not None])
        ok = dist <= tol
        ok_all &= ok
        rows.append({"name": name, "world": world, "map": got, "diff": diff, "dist": dist, "ok": ok})
    return faces, rows, ok_all


def map_lidar_z(yaml_path):
    """지도 .pgm 머리 주석의 `lidar_z=<m>`(scripts/d_map_odom_grid.py 가 씀). 없으면 None."""
    import re
    y = Path(yaml_path)
    meta = yaml.safe_load(y.read_text())
    img_path = (y.parent / meta["image"]) if not Path(meta["image"]).is_absolute() else Path(meta["image"])
    with open(img_path, "rb") as f:
        head = f.read(4096)
    for line in head.split(b"\n")[1:]:          # 0줄 = 매직(P5)
        if not line.startswith(b"#"):
            break                                  # 주석이 끝나고 너비·높이 줄
        m = re.search(rb"(?:^|\s)lidar_z=([-+0-9.eE]+)", line)
        if m:
            return float(m.group(1))
    return None


def check(args):
    meta, img, occ = read_map(args.map)
    res = float(meta["resolution"])
    print(f"지도 {args.map}: {img.shape[1]} × {img.shape[0]} 칸, 해상도 {res}, origin {meta['origin']}")
    heights = ", ".join(f"{z:g}" for z in sorted(FACES_BY_Z))
    mz = map_lidar_z(args.map)
    note = ""
    if mz is None:
        # 머리에 높이가 없으면 저장소 로봇 라이다(SENSOR_FRAMES) 높이로 봄
        z, note = LIDAR_Z, " (라이다 높이 미상)"
        print(f"경고: 지도 머리에 lidar_z 가 없어 라이다 높이 미상. 저장소 로봇 라이다 {LIDAR_Z:g} m 단면으로 판정함", flush=True)
    else:
        z = mz
        print(f"지도 라이다 높이 {mz:g} m (머리 주석, 저장소 로봇 라이다 {LIDAR_Z:g} m)")
    table = faces_for(z)
    if table is None:
        if mz is None:
            print(f"판정 안 함: 라이다 높이가 바뀜({LIDAR_Z:g} m). 월드 면 값을 그 높이 단면으로 재서 FACES_BY_Z 에 넣어야 함"
                  f"(잰 높이 {heights}, tests/unit/test_d_map_warehouse_302.py FacesMatchWorldSlice)", flush=True)
        else:
            print(f"판정 안 함: 이 지도는 라이다 z={mz:g} m 판(월드 면 값을 잰 높이 {heights} m)", flush=True)
        print("RESULT NOT_JUDGED")
        return 2
    print(f"월드 면 값: 라이다 높이 {z:g} m 단면")
    faces, rows, ok_all = judge_map(meta, occ, args.tol, table)
    for k, (v, n, n_all) in faces.items():
        axis, value = table[k][0], table[k][1]
        d = "못 읽음" if v is None else f"{v:+.3f} (차이 {v - value:+.3f})"
        print(f"  면 {k:14} {axis} 월드 {value:+.3f} 지도 {d}  읽은 줄 {n}/{n_all} (최소 {MIN_LINES}줄·{MIN_RATIO:.0%})")
    fmt = lambda t: "(" + ", ".join("-" if v is None else f"{v:+.3f}" for v in t) + ")"  # noqa: E731
    print(f"모서리 (기준 {args.tol} m, 점유 칸 가운데로 읽음, 칸 {res} m)")
    for r in rows:
        if r["dist"] is None:
            print(f"  {r['name']}: 월드 {fmt(r['world'])} 지도 못 읽음 → FAIL")
        else:
            print(f"  {r['name']}: 월드 {fmt(r['world'])} 지도 {fmt(r['map'])} 차이 {fmt(r['diff'])} "
                  f"거리 {r['dist']:.3f} {'PASS' if r['ok'] else 'FAIL'}")
    print(f"RESULT {'PASS' if ok_all else 'FAIL'}{note}")
    return 0 if ok_all else 1


# ---------- §5.4 「다시 불러오기」 ----------
def _read_map_once(timeout_s=20.0):
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    rclpy.init()
    node = Node("d_map_reload_reader")
    got = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(OccupancyGrid, "/map", lambda m: got.setdefault("m", m), qos)
    t0 = time.monotonic()
    while "m" not in got and time.monotonic() - t0 < timeout_s:
        rclpy.spin_once(node, timeout_sec=0.1)
    m = got.get("m")
    node.destroy_node()
    rclpy.shutdown()
    if m is None:
        return None
    i = m.info
    import numpy as np
    return {"resolution": i.resolution, "width": i.width, "height": i.height,
            "origin": [i.origin.position.x, i.origin.position.y, i.origin.orientation.z, i.origin.orientation.w],
            "frame_id": m.header.frame_id, "data": np.array(m.data, dtype=np.int16)}


def pgm_to_grid(meta, img):
    """map_server(trinary)가 낼 OccupancyGrid.data 를 .pgm 에서 계산. 0행 = 지도 아래(origin) 쪽."""
    import numpy as np
    p = (255 - img.astype(float)) / 255.0
    if meta.get("negate", 0):
        p = 1.0 - p
    g = np.full(img.shape, -1, dtype=np.int16)
    g[p > float(meta["occupied_thresh"])] = 100
    g[p < float(meta["free_thresh"])] = 0
    return g[::-1].reshape(-1)


def reload(args):
    import numpy as np
    meta, img, occ = read_map(args.map)
    log_dir = Path(args.log_dir).resolve()
    log_dir.mkdir(parents=True, exist_ok=True)
    want = {"resolution": float(meta["resolution"]), "width": img.shape[1], "height": img.shape[0],
            "origin": [float(meta["origin"][0]), float(meta["origin"][1])], "yaw": float(meta["origin"][2])}
    print(f"파일: {want}")
    env = dict(os.environ)
    env.setdefault("ROS_DOMAIN_ID", str(args.domain_id))
    os.environ["ROS_DOMAIN_ID"] = env["ROS_DOMAIN_ID"]
    expect = pgm_to_grid(meta, img)
    ok_all, first = True, None
    for k in range(1, args.times + 1):
        lc_ok = True
        f = open(log_dir / f"map_server_{k}.log", "w")
        p = subprocess.Popen(["ros2", "run", "nav2_map_server", "map_server", "--ros-args",
                              "-p", f"yaml_filename:={Path(args.map).resolve()}", "-p", "frame_id:=map"],
                             stdout=f, stderr=subprocess.STDOUT, env=env, start_new_session=True, cwd=ROOT)
        try:
            time.sleep(3.0)
            for tr in ("configure", "activate"):
                rc = subprocess.call(["ros2", "lifecycle", "set", "/map_server", tr], env=env,
                                     stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, timeout=30)
                if rc != 0:
                    print(f"  {k}회: lifecycle {tr} 실패 rc={rc} → FAIL")
                    lc_ok = False
            got = _read_map_once()
        finally:
            try:
                os.killpg(p.pid, signal.SIGINT)
                p.wait(timeout=10)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            f.close()
        if got is None:
            print(f"  {k}회: /map 을 받지 못함 → FAIL")
            ok_all = False
            continue
        yaw = 2 * math.atan2(got["origin"][2], got["origin"][3])
        same = (abs(got["resolution"] - want["resolution"]) < 1e-6 and got["width"] == want["width"]
                and got["height"] == want["height"] and abs(got["origin"][0] - want["origin"][0]) < 1e-6
                and abs(got["origin"][1] - want["origin"][1]) < 1e-6 and abs(yaw - want["yaw"]) < 1e-6)
        if first is None:
            same_data = bool(np.array_equal(expect, got["data"]))  # 1회: .pgm 을 trinary 로 바꾼 값과
            first = got["data"]
        else:
            same_data = bool(np.array_equal(first, got["data"]))  # 2·3회: 1회 받은 값과
        ok_all &= same and same_data and lc_ok
        print(f"  {k}회: frame {got['frame_id']} 해상도 {got['resolution']:.6f} 크기 {got['width']} × {got['height']} "
              f"origin ({got['origin'][0]:.6f}, {got['origin'][1]:.6f}, yaw {yaw:.6f}) "
              f"파일과 {'같음' if same else '다름'}, {'.pgm 칸 값' if k == 1 else '1회 칸 값'}과 {'같음' if same_data else '다름'}")
    print(f"RESULT {'PASS' if ok_all else 'FAIL'}")
    return 0 if ok_all else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--world", default=str(ROOT / "simulation" / "worlds" / "sort_classroom.sdf"))
    r.add_argument("--world-name", default=None, help="기본: --world SDF 의 <world name>. 주면 그 값과 같아야 함")
    r.add_argument("--out", default=str(ROOT / "config" / "logistics" / "map" / "sort_classroom_v0"))
    r.add_argument("--log-dir", required=True)
    r.add_argument("--wait-s", type=float, default=15.0, help="월드·로봇이 뜰 때까지 기다림")
    r.add_argument("--settle-s", type=float, default=6.0)
    r.add_argument("--drive-timeout-s", type=float, default=1800.0, help="주행 전체 시간 상한(벽시계)")
    r.add_argument("--force", action="store_true", help="--out 에 이미 있는 지도를 덮어씀")
    r.add_argument("--slam-set", action="append", metavar="이름=값", help="slam_toolbox 값을 더 덮어씀(시험용, 여러 번)")
    r.add_argument("--domain-id", type=int, default=63, help="ROS_DOMAIN_ID (환경 변수가 있으면 그 값)")
    sub.add_parser("drive")
    c = sub.add_parser("check")
    c.add_argument("--map", required=True)
    c.add_argument("--tol", type=float, default=0.03)
    ld = sub.add_parser("reload")
    ld.add_argument("--map", required=True)
    ld.add_argument("--log-dir", required=True)
    ld.add_argument("--times", type=int, default=3)
    ld.add_argument("--domain-id", type=int, default=64)
    a = ap.parse_args()
    sys.exit({"run": run, "check": check, "reload": reload}[a.cmd](a) if a.cmd != "drive" else drive())


if __name__ == "__main__":
    main()
