"""들기 노드(A3): 파레트별 붙이기·들기 판 순서를 서비스로 연다. 로봇 이름공간(예 `amr1`) 안에서 돈다.

파레트 <p>마다(설정 `pallets`):
서비스  lift/<p>/pick   std_srvs/Trigger   도킹 확인 → 붙이기 → 붙음 확인 → 들기 판 올림 → 위치 확인
        lift/<p>/drop   std_srvs/Trigger   들기 판 내림 → 위치 확인 → 떼기 → 떨어짐 확인
발행    pallet/<p>/attach  std_msgs/Empty  (두 번째부터 붙이기, #506 브리지)
        pallet/<p>/detach  std_msgs/Empty
구독    pallet/<p>/state   std_msgs/String (DetachableJoint output_topic: attached·detached)
공통:
발행    lift/cmd_pos       std_msgs/Float64 (0~0.05 m)
        lift/load_state    std_msgs/String JSON {"attached", "pallet_id", "lifted"} (TRANSIENT_LOCAL, lifted = 올림 확인 뒤 true)
구독    joint_states       sensor_msgs/JointState (lift_joint 위치)

처음 붙이기는 Gazebo `entity/system/add`(gz_attach.first_attach, `gz model`·`gz service` 명령).
도킹 확인(attach는 거리와 상관없이 붙으므로 붙이기 전에 반드시 확인, #506·#509):
- `dock_check: distance`(기본, 가안): Gazebo 실제 자세로 로봇-파레트 수평 거리 ≤ `dock_tolerance_m`.
  도킹 완료 신호 형식이 정해지기 전(12/2 계약)까지의 대신 확인. 시뮬에서만 쓸 수 있다.
- `dock_check: topic`: `dock_topic`(std_msgs/String, 도킹된 파레트 이름, 가안 형식)이 그 파레트일 때만.
  연결부가 `dock_mode: nav2`로 `dock_robot` 성공 뒤 이 토픽에 파레트 이름을 낸다(#522).
  신호는 입력 실행기에서, pick은 서비스 실행기에서 받아(#750) 연결부가 신호를 낸 직후 pick을 불러도 신호가 늦게
  닿을 수 있다. 그래서 신호가 그 파레트가 아니면 최대 `DOCK_SIGNAL_WAIT_S`(벽시계) 기다린 뒤 판정한다(BA-18).
- `dock_mode: nav2`인데 `dock_check`가 `topic`이 아니면 시작하지 않는다(거리 가안으로 조용히 돌지 않게).
확인 없이 붙이는 방식은 두지 않는다.
자세 기록(#764): pick·drop이 성공하면 따로 된 스레드에서 gz `pose/info`를 한 번 읽어 파레트·로봇 x·y·yaw와
상대 yaw를 INFO 한 줄로 남긴다(셀에 놓인 파레트가 얼마나 틀어졌는지 보려고). 기록만 하고 판단·응답에는 쓰지 않으며,
못 읽으면 「자세 없음」 한 줄이다. 도킹 확인 방식과 상관없이 남긴다.
새 메시지 정의에 기대지 않으려고 표준 메시지만 쓴다(#507 지시).

실행 구조(#750): 노드 둘, 단일 스레드 실행기 둘.
- 서비스 노드 `lift`(이 클래스): pick·drop 서비스와 발행기. `main`에서 단일 스레드 실행기로 main 스레드가 돈다.
- 입력 노드 `lift_inputs`(같은 이름공간): `joint_states`·`pallet/<p>/state`·도킹 신호 구독과 시뮬 시계(`/clock`).
  이 클래스가 만들고 자기 스레드의 단일 스레드 실행기로 돌린다. 서비스가 `LiftSequencer._wait`로 막혀 있는 동안에도
  입력과 시계가 계속 흘러야 하므로 따로 돈다. 시간 한도 시계도 이 노드 것을 쓴다(서비스 노드 시계는 기다리는 동안
  /clock을 처리하지 못하므로 쓰지 않는다).
- 예전 다중 스레드 실행기는 입력이 초당 100개만 넘어도 그 자체로 코어 하나를 썼다(#744 측정, joint_states와 /clock은
  물리 한 걸음마다 옴).
"""
from __future__ import annotations

import math
import threading
import time
import traceback

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64, String
from std_srvs.srv import Trigger

from eyetoarm_amr import gz_attach
from eyetoarm_amr.docking import check_lift_dock_mode
from eyetoarm_amr.lift_sequence import LiftConfig, LiftIO, LiftSequencer
from eyetoarm_amr.sim_wait import CLOCK_STALL_S, node_wait_clock

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
INPUTS_NODE_NAME = 'lift_inputs'          # 입력 노드 이름(서비스 노드와 같은 이름공간)
INPUTS_JOIN_S = 5.0                       # 끌 때 입력 스레드를 기다리는 벽시계 초
POSE_LOG_MAX_AGE_S = 2.0                  # #764 자세 기록: 이보다 오래된 자세는 「자세 없음」으로
POSE_LOG_WAIT_S = 2.0                     # #764 자세 기록: gz 자세 묶음 하나를 기다리는 벽시계 초
DOCK_SIGNAL_WAIT_S = 2.0                  # BA-18: 도킹 신호가 그 파레트가 아닐 때 pick이 신호를 기다리는 벽시계 초


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """사원수(x, y, z, w)의 z축 회전(rad, −π~π)."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_angle(a: float) -> float:
    """각을 −π~π로."""
    return math.atan2(math.sin(a), math.cos(a))


def read_gz_poses_once(world: str, names, timeout_s: float = POSE_LOG_WAIT_S) -> dict:
    """gz `/world/<월드>/pose/info`를 잠깐 구독해 이름들의 (x, y, yaw, 0.0)을 한 번 읽는다(#764 기록 전용).

    이름이 모두 든 묶음이 오거나 timeout_s(벽시계)가 지나면 구독을 풀고 그때까지 본 것만 돌려준다.
    늘 구독해 두지 않는 까닭: pose/info는 물리 한 걸음마다 오므로 파이썬으로 계속 풀면 부하가 된다(붙임·뗌 때만 읽음).
    gz 파이썬 모듈이 없거나 구독이 안 되면 예외를 낸다(부르는 쪽이 「자세 없음」으로 바꿈).
    """
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode

    wanted = set(names)
    found: dict[str, tuple[float, float, float, float]] = {}
    lock = threading.Lock()
    done = threading.Event()

    def on_pose(msg) -> None:
        """자세 묶음 하나에서 찾는 이름만 옮긴다."""
        with lock:
            for p in msg.pose:
                if p.name in wanted:
                    q = p.orientation
                    found[p.name] = (p.position.x, p.position.y, yaw_from_quaternion(q.x, q.y, q.z, q.w), 0.0)
            if wanted <= set(found):
                done.set()

    topic = f'/world/{world}/pose/info'
    node = GzNode()
    if not node.subscribe(Pose_V, topic, on_pose):
        raise RuntimeError(f'{topic} 구독 실패')
    try:
        done.wait(timeout_s)
    finally:
        node.unsubscribe(topic)
    with lock:
        return dict(found)


def pose_log_line(event: str, pallet: str, robot: str, robot_pose, pallet_pose) -> str:
    """#764 붙임·뗌 직후 자세 기록 한 줄. 자세는 (x, y, yaw rad, 지난 초) 또는 None.

    상대 yaw = 파레트 yaw − 로봇 yaw(−π~π). 붙인 동안은 DetachableJoint가 이 값을 붙인 순간 그대로 묶는다.
    둘 중 하나라도 없거나 POSE_LOG_MAX_AGE_S보다 오래됐으면 「자세 없음」 줄.
    """
    head = f'자세 기록 {event} {pallet}'
    missing = [name for name, pose in ((robot, robot_pose), (pallet, pallet_pose))
               if pose is None or pose[3] > POSE_LOG_MAX_AGE_S]
    if missing:
        return f'{head}: 자세 없음({", ".join(missing)})'

    rx, ry, ryaw, _ = robot_pose
    px, py, pyaw, _ = pallet_pose
    rel = wrap_angle(pyaw - ryaw)
    return (f'{head}: 파레트 x {px:.4f} y {py:.4f} yaw {math.degrees(pyaw):.2f}° / '
            f'로봇 {robot} x {rx:.4f} y {ry:.4f} yaw {math.degrees(ryaw):.2f}° / '
            f'상대 yaw {math.degrees(rel):.2f}° (gz 자세, 기록만)')


class LiftNode(Node):
    """LiftSequencer를 ROS 토픽·서비스와 Gazebo 명령에 잇는다."""

    def __init__(self):
        super().__init__('lift')

        # 1) 설정
        defaults = LiftConfig()
        for name, value in defaults.__dict__.items():
            self.declare_parameter(name, list(value) if isinstance(value, tuple) else value)
        extra = {'lift_joint_name': 'lift_joint', 'world_name': 'sort_cell',   # 가안: amr_spawn 기본 월드
                 'robot_model': '', 'gz_timeout_s': 5.0,
                 'dock_check': 'distance', 'dock_tolerance_m': gz_attach.DOCK_TOLERANCE_M,   # 가안
                 'dock_topic': 'dock/state',                                                  # 가안(형식 미정)
                 'dock_mode': 'none',                                  # #522: nav2이면 dock_check는 topic이어야 함
                 'clock_stall_timeout_s': CLOCK_STALL_S,               # #710: 시뮬 시계가 이 벽시계 초 동안 안 흐르면 「시계 멈춤」
                 'service_use_sim_time': True}                         # #752b: False면 서비스 노드만 /clock을 받지 않음
        for name, value in extra.items():
            self.declare_parameter(name, value)
        values = {k: self.get_parameter(k).value for k in defaults.__dict__}
        values['pallets'] = tuple(values['pallets'])
        cfg = LiftConfig(**values)

        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self._joint_name = g('lift_joint_name')
        self._world = g('world_name')
        self._namespace = self.get_namespace().strip('/')
        self._robot_model = g('robot_model') or self._namespace
        self._gz_timeout = float(g('gz_timeout_s'))

        # #764 붙임·뗌 직후 자세 기록(기록만, 판단에 안 씀). 시험에서 가짜로 바꾼다
        self._read_poses = lambda names: read_gz_poses_once(self._world, names)
        self._pose_log_thread: threading.Thread | None = None

        # 2) 공통 발행
        self._pub_lift = self.create_publisher(Float64, 'lift/cmd_pos', 10)
        self._pub_load = self.create_publisher(String, 'lift/load_state', LATCHED)

        # 3) 파레트별 발행
        self._pub_attach = {p: self.create_publisher(Empty, f'pallet/{p}/attach', 10) for p in cfg.pallets}
        self._pub_detach = {p: self.create_publisher(Empty, f'pallet/{p}/detach', 10) for p in cfg.pallets}

        # 4) 도킹 확인 방식(구독은 아래 입력 노드에 만든다)
        # _docked: 입력 스레드가 쓰고 서비스 스레드가 읽음. 바뀌거나 끌 때 알려 기다리는 pick을 깨운다(BA-18)
        self._docked_cond = threading.Condition()
        self._docked: str | None = None
        self._closing = False                  # 끄는 중이면 도킹 신호 기다림을 바로 끝냄(_docked_cond로 지킴)
        self.context.on_shutdown(self._stop_dock_wait)
        self._dock_tolerance = float(g('dock_tolerance_m'))

        mode = g('dock_check')
        check_lift_dock_mode(g('dock_mode'), mode)
        if mode == 'distance':
            self._poses = gz_attach.GzPoseWatcher(self._world)
            dock_check = self._dock_by_distance
        elif mode == 'topic':
            dock_check = self._dock_from_topic
        else:
            raise ValueError(f"dock_check는 'distance' 또는 'topic': {mode!r}")

        # 5) 입력 노드: 이 노드와 같은 use_sim_time. 이 노드의 이름공간·이름 바꾸기 규칙을 미리 풀어 둔
        #    절대 토픽 이름으로 구독한다(전역 인자를 안 받으므로 `__node:=lift`가 이 노드 이름까지 바꾸지 않음)
        self._inputs = Node(INPUTS_NODE_NAME, namespace=self.get_namespace(), context=self.context,
                            use_global_arguments=False,
                            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL,
                                                           bool(g('use_sim_time')))])
        self._inputs_executor = SingleThreadedExecutor(context=self.context)
        self._inputs_thread: threading.Thread | None = None
        try:
            # 6) 순서 담당. 시간 한도는 use_sim_time이면 입력 노드 시계(시뮬 초), 아니면 벽시계(#710).
            #    서비스가 기다리는 동안 /clock을 받는 쪽이 입력 노드이므로 그 시계를 쓴다(서비스 노드 시계는 멈춰 보임)
            io = LiftIO(first_attach=self._first_attach,
                        publish_attach=lambda p: self._pub_attach[p].publish(Empty()),
                        publish_detach=lambda p: self._pub_detach[p].publish(Empty()),
                        publish_lift=lambda pos: self._pub_lift.publish(Float64(data=float(pos))),
                        dock_check=dock_check)
            self._seq = LiftSequencer(cfg, io, on_load_change=lambda _p: self._publish_load(),
                                      clock=node_wait_clock(self._inputs, float(g('clock_stall_timeout_s'))))

            # 7) 구독(입력 스레드에서 돈다). 시퀀서 입력은 시퀀서 잠금, _docked는 _docked_cond로 지킨다.
            #    붙음이 바뀌면 입력 스레드에서 load_state를 발행한다(발행은 스레드 안전)
            resolve = self.resolve_topic_name
            if mode == 'topic':
                self._inputs.create_subscription(String, resolve(g('dock_topic')), self._on_dock, LATCHED)
            for p in cfg.pallets:
                self._inputs.create_subscription(String, resolve(f'pallet/{p}/state'),
                                                 lambda m, p=p: self._seq.on_pallet_state(p, m.data), 10)
            self._inputs.create_subscription(JointState, resolve('joint_states'), self._on_joints, 10)
            self._inputs_executor.add_node(self._inputs)
        except Exception:                      # noqa: BLE001  만들다 실패하면 입력 노드를 치우고 그대로 다시 낸다
            self._inputs_executor.shutdown()
            self._inputs.destroy_node()
            raise

        # 7-1) #752b: 서비스 노드는 자기 시계를 쓰지 않는다(시간 한도는 입력 노드 시계, 발행에 시각 없음).
        #      service_use_sim_time:=false면 이 노드의 use_sim_time만 꺼서 /clock 구독을 푼다. 입력 노드는 위에서
        #      처음 use_sim_time 값으로 이미 만들었으므로 그대로 시뮬 시계를 따른다. 기본(true)은 전과 같다
        if not bool(g('service_use_sim_time')):
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, False)])

        # 8) 서비스(서비스 노드 실행기 하나라 한 번에 하나)
        for p in cfg.pallets:
            self.create_service(Trigger, f'lift/{p}/pick', lambda _q, res, p=p: self._on_pick(p, res))
            self.create_service(Trigger, f'lift/{p}/drop', lambda _q, res, p=p: self._on_drop(p, res))
        self._publish_load()

        # 9) 입력 스레드 시작(모든 준비가 끝난 뒤)
        self._inputs_thread = threading.Thread(target=self._spin_inputs, name='lift_inputs', daemon=True)
        self._inputs_thread.start()
        self.get_logger().info(f'들기 노드 시작: 파레트 {list(cfg.pallets)}, 월드 {self._world}, '
                               f'로봇 {self._robot_model}, 도킹 확인 {mode}')

    # ── 입력 스레드 ─────────────────────────────────────────────────────
    def _spin_inputs(self) -> None:
        """입력 노드를 단일 스레드 실행기로 돌린다(입력 스레드). 종료 신호는 정상 끝으로 본다."""
        try:
            self._inputs_executor.spin()
        except ExternalShutdownException:
            pass                               # Ctrl+C 등 종료 신호: 정상 끝
        except Exception:                      # noqa: BLE001  스레드 최상단: 기록하고 프로세스를 끝내 드러낸다
            if not self.context.ok():
                return                         # 종료 중 실행기가 내는 RCLError(#509와 같음)
            self.get_logger().error(f'입력 스레드가 예외로 멈춤, 들기 노드를 끝냄\n{traceback.format_exc()}')
            rclpy.try_shutdown(context=self.context)

    def destroy_node(self) -> None:
        """입력 실행기·스레드·노드를 먼저 정리하고 이 노드를 없앤다. 두 번 불러도 입력 쪽은 한 번만 정리한다."""
        self._stop_dock_wait()
        if self._inputs_thread is not None:
            self._inputs_executor.shutdown(timeout_sec=INPUTS_JOIN_S)
            self._inputs_thread.join(timeout=INPUTS_JOIN_S)
            self._inputs_thread = None
            self._inputs.destroy_node()
        super().destroy_node()

    # ── Gazebo·도킹 ───────────────────────────────────────────────────
    def _first_attach(self, pallet: str) -> tuple[bool, str]:
        """처음 붙이기(entity/system/add). 로봇 번호 읽기가 실패한 시도는 시도마다 WARN 한 줄(#824)."""
        ok, why = gz_attach.first_attach(self._world, self._robot_model, self._namespace, pallet, self._gz_timeout,
                                         log=self._log_attach_retry)
        # rclpy는 같은 호출 자리에서 심각도를 바꾸면 ValueError를 내므로 자리를 나눈다(#509 Gazebo에서 노드가 죽었음)
        if ok:
            self.get_logger().info(why)
        else:
            self.get_logger().error(why)
        return ok, why

    def _log_attach_retry(self, text: str) -> None:
        """번호 읽기 실패 시도 기록(WARN만 쓰는 자리, #824)."""
        self.get_logger().warning(text)

    def _on_dock(self, msg: String) -> None:
        """도킹 신호(가안): 도킹된 파레트 이름, 빈 문자열이면 도킹 아님. 기다리는 pick을 깨운다."""
        with self._docked_cond:
            self._docked = msg.data.strip() or None
            self._docked_cond.notify_all()

    def _stop_dock_wait(self) -> None:
        """끄는 중: 도킹 신호를 기다리는 pick을 깨워 바로 끝내게 한다(destroy_node·컨텍스트 종료 때)."""
        with self._docked_cond:
            self._closing = True
            self._docked_cond.notify_all()

    def _dock_from_topic(self, pallet: str) -> tuple[bool, str]:
        """도킹 신호가 이 파레트인지. 아니면 최대 DOCK_SIGNAL_WAIT_S(벽시계) 동안 신호가 바뀌기를 기다린다(BA-18).

        다른 파레트 신호여도 바뀔 수 있으므로 같이 기다리고, 끝까지 그 파레트가 아니면 거절한다. 끄는 중이면 바로 끝낸다.
        """
        start = time.monotonic()
        deadline = start + DOCK_SIGNAL_WAIT_S
        waited = False                         # 바로 확인하지 못하고 한 번이라도 기다렸는지(INFO 기록용)
        with self._docked_cond:
            while self._docked != pallet and not self._closing:
                left = deadline - time.monotonic()
                if left <= 0:
                    break
                waited = True
                self._docked_cond.wait(timeout=left)
            docked, closing = self._docked, self._closing
        waited_ms = round((time.monotonic() - start) * 1000)

        if docked == pallet:
            if waited:
                self.get_logger().info(f'도킹 신호 {pallet} 확인({waited_ms} ms 기다린 뒤)')   # INFO 하나만 쓰는 자리
            return True, '도킹 신호 확인'
        if closing:
            return False, f'도킹 신호 {docked!r}(끄는 중, {waited_ms} ms 기다림)'
        return False, f'도킹 신호 {docked!r}({waited_ms} ms 기다림)'

    def _dock_by_distance(self, pallet: str) -> tuple[bool, str]:
        """Gazebo 자세로 로봇-파레트 수평 거리 확인(가안)."""
        robot_xy, robot_age = self._poses.xy_age(self._robot_model)
        pallet_xy, pallet_age = self._poses.xy_age(pallet)
        ages = [a for a in (robot_age, pallet_age) if a is not None]
        return gz_attach.dock_by_distance(robot_xy, pallet_xy, self._dock_tolerance, max(ages) if ages else None)

    # ── 나머지 ──────────────────────────────────────────────────────
    def _on_joints(self, msg: JointState) -> None:
        """lift_joint 위치를 순서 담당에 넘긴다."""
        if self._joint_name in msg.name:
            i = msg.name.index(self._joint_name)
            if i < len(msg.position):
                self._seq.on_lift_position(msg.position[i])

    def _publish_load(self) -> None:
        """붙음 상태를 낸다."""
        self._pub_load.publish(String(data=self._seq.load_state_json()))

    def _on_pick(self, pallet: str, res: Trigger.Response) -> Trigger.Response:
        """pick 서비스: 순서를 돌려 답하고, 성공이면(붙임·올림 끝) 자세 기록을 따로 남긴다."""
        result = self._seq.pick(pallet)
        if result.ok:
            self._log_pose_later('붙임', pallet)
        return self._answer(result, res)

    def _on_drop(self, pallet: str, res: Trigger.Response) -> Trigger.Response:
        """drop 서비스: 순서를 돌려 답하고, 성공이면(내림·뗌 끝) 자세 기록을 따로 남긴다."""
        result = self._seq.drop(pallet)
        if result.ok:
            self._log_pose_later('뗌', pallet)
        return self._answer(result, res)

    def _log_pose_later(self, event: str, pallet: str) -> None:
        """자세 기록을 따로 된 스레드에서 남긴다. 서비스 응답은 자세 읽기(최대 POSE_LOG_WAIT_S)를 기다리지 않는다."""
        self._pose_log_thread = threading.Thread(target=self._log_pose, args=(event, pallet),
                                                 name='lift_pose_log', daemon=True)
        self._pose_log_thread.start()

    def _log_pose(self, event: str, pallet: str) -> None:
        """gz 자세(정답)로 파레트·로봇 x·y·yaw·상대 yaw를 INFO 한 줄로 남긴다(#764).

        정답 격리 규칙의 예외: 실행 기록 한 줄로만 쓰고 순서·판단·응답에는 쓰지 않는다. 읽기가 실패해도
        「자세 없음」 한 줄로 끝내고 예외를 내지 않는다(기록 때문에 들기 동작이 바뀌지 않게).
        """
        try:
            poses = self._read_poses([self._robot_model, pallet])
            line = pose_log_line(event, pallet, self._robot_model, poses.get(self._robot_model), poses.get(pallet))
        except Exception as exc:               # noqa: BLE001  기록 전용: 어떤 실패도 「자세 없음」 한 줄로
            line = f'자세 기록 {event} {pallet}: 자세 없음(읽기 실패 {type(exc).__name__}: {exc})'

        try:
            self.get_logger().info(line)       # 심각도 하나(INFO)만 쓰는 호출 자리
        except Exception:                      # noqa: BLE001  끄는 중 노드가 없어진 뒤면 기록을 버린다
            pass

    def _answer(self, result, res: Trigger.Response) -> Trigger.Response:
        """결과를 서비스 응답과 기록에 옮긴다."""
        res.success, res.message = result.ok, result.detail
        if result.ok:                      # 심각도마다 호출 자리를 따로 둔다(위와 같은 이유)
            self.get_logger().info(result.detail)
        else:
            self.get_logger().warn(result.detail)
        return res


def make_service_executor() -> SingleThreadedExecutor:
    """서비스 노드 실행기(main 스레드). 입력은 LiftNode가 자기 스레드에서 따로 돌린다(#750)."""
    return SingleThreadedExecutor()


def main():
    """들기 노드 실행."""
    rclpy.init()
    node = LiftNode()
    executor = make_service_executor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:                      # noqa: BLE001  종료 신호 뒤 실행기가 내는 RCLError만 종료로 본다(#509)
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
