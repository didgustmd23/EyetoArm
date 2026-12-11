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
- `dock_mode: nav2`인데 `dock_check`가 `topic`이 아니면 시작하지 않는다(거리 가안으로 조용히 돌지 않게).
확인 없이 붙이는 방식은 두지 않는다.
새 메시지 정의에 기대지 않으려고 표준 메시지만 쓴다(#507 지시).
"""
from __future__ import annotations

import threading

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64, String
from std_srvs.srv import Trigger

from eyetoarm_amr import gz_attach
from eyetoarm_amr.docking import check_lift_dock_mode
from eyetoarm_amr.lift_sequence import LiftConfig, LiftIO, LiftSequencer
from eyetoarm_amr.sim_wait import CLOCK_STALL_S, node_wait_clock

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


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
                 'clock_stall_timeout_s': CLOCK_STALL_S}               # #710: 시뮬 시계가 이 벽시계 초 동안 안 흐르면 「시계 멈춤」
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

        # 2) 공통 발행
        self._pub_lift = self.create_publisher(Float64, 'lift/cmd_pos', 10)
        self._pub_load = self.create_publisher(String, 'lift/load_state', LATCHED)

        # 3) 파레트별 발행
        self._pub_attach = {p: self.create_publisher(Empty, f'pallet/{p}/attach', 10) for p in cfg.pallets}
        self._pub_detach = {p: self.create_publisher(Empty, f'pallet/{p}/detach', 10) for p in cfg.pallets}

        # 4) 도킹 확인 방식
        self._docked_lock = threading.Lock()
        self._docked: str | None = None
        self._dock_tolerance = float(g('dock_tolerance_m'))
        inputs = ReentrantCallbackGroup()

        mode = g('dock_check')
        check_lift_dock_mode(g('dock_mode'), mode)
        if mode == 'distance':
            self._poses = gz_attach.GzPoseWatcher(self._world)
            dock_check = self._dock_by_distance
        elif mode == 'topic':
            self.create_subscription(String, g('dock_topic'), self._on_dock, LATCHED, callback_group=inputs)
            dock_check = self._dock_from_topic
        else:
            raise ValueError(f"dock_check는 'distance' 또는 'topic': {mode!r}")

        # 5) 순서 담당
        io = LiftIO(first_attach=self._first_attach,
                    publish_attach=lambda p: self._pub_attach[p].publish(Empty()),
                    publish_detach=lambda p: self._pub_detach[p].publish(Empty()),
                    publish_lift=lambda pos: self._pub_lift.publish(Float64(data=float(pos))),
                    dock_check=dock_check)
        # 시간 한도는 use_sim_time이면 노드 시계(시뮬 초), 아니면 벽시계(#710)
        self._seq = LiftSequencer(cfg, io, on_load_change=lambda _p: self._publish_load(),
                                  clock=node_wait_clock(self, float(g('clock_stall_timeout_s'))))

        # 6) 구독(서비스가 기다리는 동안에도 받도록 다른 그룹)
        for p in cfg.pallets:
            self.create_subscription(String, f'pallet/{p}/state',
                                     lambda m, p=p: self._seq.on_pallet_state(p, m.data), 10, callback_group=inputs)
        self.create_subscription(JointState, 'joint_states', self._on_joints, 10, callback_group=inputs)

        # 7) 서비스(한 번에 하나)
        services = MutuallyExclusiveCallbackGroup()
        for p in cfg.pallets:
            self.create_service(Trigger, f'lift/{p}/pick', lambda _q, res, p=p: self._answer(self._seq.pick(p), res),
                                callback_group=services)
            self.create_service(Trigger, f'lift/{p}/drop', lambda _q, res, p=p: self._answer(self._seq.drop(p), res),
                                callback_group=services)
        self._publish_load()
        self.get_logger().info(f'들기 노드 시작: 파레트 {list(cfg.pallets)}, 월드 {self._world}, '
                               f'로봇 {self._robot_model}, 도킹 확인 {mode}')

    # ── Gazebo·도킹 ───────────────────────────────────────────────────
    def _first_attach(self, pallet: str) -> tuple[bool, str]:
        """처음 붙이기(entity/system/add)."""
        ok, why = gz_attach.first_attach(self._world, self._robot_model, self._namespace, pallet, self._gz_timeout)
        # rclpy는 같은 호출 자리에서 심각도를 바꾸면 ValueError를 내므로 자리를 나눈다(#509 Gazebo에서 노드가 죽었음)
        if ok:
            self.get_logger().info(why)
        else:
            self.get_logger().error(why)
        return ok, why

    def _on_dock(self, msg: String) -> None:
        """도킹 신호(가안): 도킹된 파레트 이름, 빈 문자열이면 도킹 아님."""
        with self._docked_lock:
            self._docked = msg.data.strip() or None

    def _dock_from_topic(self, pallet: str) -> tuple[bool, str]:
        """도킹 신호가 이 파레트인지."""
        with self._docked_lock:
            docked = self._docked
        if docked == pallet:
            return True, '도킹 신호 확인'
        return False, f'도킹 신호 {docked!r}'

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

    def _answer(self, result, res: Trigger.Response) -> Trigger.Response:
        """결과를 서비스 응답과 기록에 옮긴다."""
        res.success, res.message = result.ok, result.detail
        if result.ok:                      # 심각도마다 호출 자리를 따로 둔다(위와 같은 이유)
            self.get_logger().info(result.detail)
        else:
            self.get_logger().warn(result.detail)
        return res


def main():
    """들기 노드 실행."""
    rclpy.init()
    node = LiftNode()
    executor = MultiThreadedExecutor()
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
