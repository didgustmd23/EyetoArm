"""중앙 에이전트 ROS 2 노드 (E 상세설계 §3, 작업계획 12/5).

판단·변환은 core.AgentCore(ROS·MQTT 없음, 단위 시험)에 있고, 이 파일은 연결만 한다.
- MQTT(paho-mqtt 1.6): VDA state·connection 구독, order·instantActions 발행,
  화면 명령(eyetoarm/agent/command) 받고 응답·상태 스냅샷(retained) 발행.
- ROS: C BinCount 구독, C ~/get_run 주기 조회, C ~/set_sort_plan 호출,
  교대 구역 잠금 서비스, 놓을 상자 표·잠금 상태 발행.

스레드: paho 콜백은 받은 메시지를 큐에 넣기만 한다. 세계 상태는 ROS 실행기 스레드에서만 바꾼다.
시간: 판단은 노드 시계(use_sim_time이면 SIM_TIME), VDA timestamp·wall_ns만 벽시계.

실행:  ros2 run central_agent agent_node --ros-args -p use_sim_time:=true
       ros2 run central_agent agent_node --ros-args -p run_once:=true   # 첫 tick 뒤 끝냄(확인용)
"""

from __future__ import annotations

import json
import queue
import time
from pathlib import Path

import rclpy
from eyetoarm_interfaces.msg import (
    BinCount, PlaceTable, PlaceTableEntry, SortPlanEntry, ZoneLockState,
)
from eyetoarm_interfaces.srv import GetSortRun, RecoverRun, SetSortPlan, ZoneLock
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from central_agent.calls import Calls
from central_agent.config import AgentConfig, ConfigError, load_config
from central_agent.core import AgentCore
from central_agent.eventlog import EventLog, resolve_dir
from central_agent.mqtt_send import publish
from central_agent.persistence import Store
from central_agent.registry import build_world

try:
    import paho.mqtt.client as mqtt
except ImportError:  # 시험·확인용으로 MQTT 없이도 뜨게
    mqtt = None


def _default_config_dir() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return str(Path(get_package_share_directory('central_agent')) / 'config')
    except Exception:  # 설치 전 소스 트리에서 실행할 때
        return str(Path(__file__).resolve().parent.parent / 'config')


def ros_to_dict(msg) -> dict:
    return {name: getattr(msg, name) for name in msg.get_fields_and_field_types()}


def _latched(depth: int = 1) -> QoSProfile:
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


class CentralAgentNode(Node):
    def __init__(self) -> None:
        super().__init__('central_agent')
        config_dir = self.declare_parameter('config_dir', _default_config_dir()).value
        self._run_once = bool(self.declare_parameter('run_once', False).value)
        self.config: AgentConfig = load_config(config_dir)
        # 시험용(시나리오 실행기 --llm): 설정 파일을 고치지 않고 LLM 조언을 켠다(E-19).
        llm_backend = str(self.declare_parameter('llm_backend', '').value)
        llm_model = str(self.declare_parameter('llm_model', '').value)
        if llm_backend:
            llm = dict(self.config.agent.get('llm') or {})
            llm.update(enabled=True, backend=llm_backend)
            if llm_model:
                llm['model'] = llm_model
            self.config.agent['llm'] = llm
        log_dir = self.declare_parameter('event_log_dir',
                                         str(self.config.agent['event_log_dir'])).value
        self.log = EventLog.to_dir(resolve_dir(log_dir)) if log_dir else EventLog()
        state_file = self.declare_parameter('state_file',
                                            str(self.config.agent['state_file'])).value
        store = Store(resolve_dir(state_file)) if state_file else None
        self.core = AgentCore(self.config, build_world(self.config), self.log, store)
        self._store = store
        self._config_dir = config_dir
        self._mqtt = None
        self._write_problems: list[str] = []
        self._restore = bool(self.declare_parameter('restore', True).value)
        # #752b: MQTT 받은 편지함을 비우는 방식. timer(기본, 전과 같음) = 시뮬 시계 0.05 s 타이머로 늘 확인,
        # event = paho가 메시지를 넣을 때만 가드 조건으로 실행기를 깨움(받을 것이 없으면 깨지 않음). 판단 시각은 둘 다 SIM 시간
        self._inbox_wakeup = str(self.declare_parameter('inbox_wakeup', 'timer').value)
        if self._inbox_wakeup not in ('timer', 'event'):
            raise ConfigError(f"inbox_wakeup은 'timer' 또는 'event': {self._inbox_wakeup!r}")
        if self._now() > 0:
            self._boot()
        else:
            # use_sim_time인데 /clock을 아직 못 받음: 시계 0으로 복원하면 켠 시각·로봇 마지막 수신
            # 시각이 0이 되어 첫 tick에 보낸 작업을 CONNECTION_LOST로 실패시킨다(#284). 입력·타이머도
            # 복원 전 세계에 닿지 않게 함께 미룬다. 시뮬 시계 타이머는 /clock이 와야 돈다.
            self.get_logger().info('use_sim_time: /clock을 받은 뒤 복원·시작')
            self._clock_timer = self.create_timer(0.05, self._wait_clock)

    def _wait_clock(self) -> None:
        if self._now() <= 0:
            return
        self.destroy_timer(self._clock_timer)
        self._boot()

    def _boot(self) -> None:
        """상태 파일 복원(시계가 돈 뒤) → 입력·출력·타이머 시작."""
        if self._restore:
            restored = self.core.restore(self._now())
        else:
            restored = '복원 안 함(restore:=false): 새로 시작, 상태 파일은 덮어씀'
        self.get_logger().info(restored)
        config_dir, store = self._config_dir, self._store
        a, r = self.config.agent, self.config.agent['ros']
        self._inbox: queue.Queue[tuple[str, bytes]] = queue.Queue()
        # event 모드: paho 스레드가 넣은 뒤 이 가드 조건을 당기면 실행기 스레드에서 _drain_inbox가 돈다(trigger는 스레드 안전)
        self._inbox_guard = (self.create_guard_condition(self._drain_inbox)
                             if self._inbox_wakeup == 'event' else None)

        # ROS 입력
        self.create_subscription(BinCount, r['bin_count_topic'], self._on_bin_count,
                                 _latched(int(r['bin_count_depth'])))
        self._get_run = self.create_client(GetSortRun, r['get_run_service'])
        self._set_plan = self.create_client(SetSortPlan, r['set_sort_plan_service'])
        self._recover = self.create_client(RecoverRun, r['recover_run_service'])
        # 보낸 서비스 요청: 시간 안에 응답이 없으면 잃은 것으로 처리(#264)
        self._calls = Calls(float(r.get('service_timeout_s', 2.0)))
        self._recover_timeout_s = float(r.get('recover_timeout_s', 30.0))
        self.create_service(ZoneLock, r['zone_lock_service'], self._on_zone_lock)
        # ROS 출력
        self._pub_table = self.create_publisher(PlaceTable, r['place_table_topic'], _latched())
        self._pub_lock = self.create_publisher(ZoneLockState, r['zone_lock_state_topic'],
                                               _latched(max(1, len(self.core.world.zone_locks))))

        self._mqtt = self._start_mqtt(a['mqtt'])

        self._ticks = 0
        if self._inbox_guard is None:
            self.create_timer(0.05, self._drain_inbox)
        self.create_timer(float(a['get_run_poll_period_s']), self._poll_get_run)
        self.create_timer(float(a['place_table_republish_s']), self._publish_table_and_locks)
        self._tick_timer = self.create_timer(float(a['tick_period_s']), self._on_tick)
        # 판단 주기는 시뮬 시계라 느린 실행·일시정지 때 상태가 실제 시간으로 드물게 나감 → 화면용으로 벽시계 주기도 보냄(CE-01)
        self.create_timer(float(a.get('status_wall_period_s', 5.0)), self._publish_status,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'central_agent 시작 (설정 {config_dir}): {self.config.summary()}')
        self.get_logger().info(f'사건 기록: {self.log.path or "끔"}, '
                               f'상태 파일: {store.path if store else "끔"}')

    # ---- MQTT ----

    def _start_mqtt(self, m: dict):
        if mqtt is None:
            self.get_logger().warn('paho-mqtt 없음: VDA·화면 연결 없이 실행')
            return None
        client = mqtt.Client(client_id='central_agent', clean_session=True)
        client.on_connect = self._mqtt_on_connect
        # 비정상 종료면 브로커가 retained 상태를 지움(EF-05: 다음 실행 시작 때 옛 실행 상태가 보이지 않게)
        client.will_set(self.core.status_topic, b'', qos=1, retain=True)
        client.on_message = lambda _c, _u, msg: self._on_mqtt_message(msg.topic, msg.payload)
        client.reconnect_delay_set(min_delay=1, max_delay=10)
        client.connect_async(str(m['host']), int(m['port']), keepalive=30)
        client.loop_start()
        return client

    def _on_mqtt_message(self, topic: str, payload: bytes) -> None:
        """paho 스레드: 받은 편지함에 넣고, event 모드면 실행기를 깨운다(처리는 실행기 스레드의 _drain_inbox)."""
        self._inbox.put((topic, payload))
        if self._inbox_guard is not None:
            self._inbox_guard.trigger()

    def _mqtt_on_connect(self, client, _userdata, _flags, rc) -> None:
        if rc != 0:
            self.get_logger().error(f'MQTT 연결 실패 rc={rc}')
            return
        topics = [self.core.command_topic] + self.core.vda_subscriptions()
        for t in topics:
            client.subscribe(t, qos=1 if t == self.core.command_topic else 0)
        self.get_logger().info(f'MQTT 연결됨, 구독 {topics}')

    def _mqtt_publish(self, topic: str, payload: dict, qos: int = 0, retain: bool = False) -> bool:
        """실제로 보냈으면 True. 연결이 없거나 paho가 없으면 False(#265)."""
        return publish(self._mqtt, topic, payload, qos=qos, retain=retain)

    def _drain_inbox(self) -> None:
        """paho가 받아 둔 메시지를 실행기 스레드에서 처리한다(명령은 바로 응답)."""
        now = self._now()
        while True:
            try:
                topic, raw = self._inbox.get_nowait()
            except queue.Empty:
                return
            try:
                msg = json.loads(raw)
            except (ValueError, UnicodeDecodeError):
                self.get_logger().warn(f'JSON 아님, 버림: {topic}')
                msg = None
            if topic == self.core.command_topic:
                reply = self.core.on_command(msg, now, time.time())
                self._mqtt_publish(self.core.reply_topic, reply, qos=1)
                self.get_logger().info(f'명령 {msg} → {reply}')
                self._publish_status()
            elif msg is not None:
                problem = self.core.on_vda(topic, msg, now)
                if problem:
                    self.get_logger().warn(problem)

    # ---- ROS 입력 ----

    def _on_bin_count(self, msg: BinCount) -> None:
        res = self.core.on_bin_count(ros_to_dict(msg), self._now())
        if res.anomaly:
            self.get_logger().warn(f'개수 이상 {msg.bin_id} seq={msg.seq}: {res.reason}')

    def _poll_get_run(self) -> None:
        self._expire_calls()
        if self._calls.busy('get_run') or not self._get_run.service_is_ready():
            return
        token = self._calls.start('get_run')
        self._get_run.call_async(GetSortRun.Request()).add_done_callback(
            lambda f: self._on_get_run(f, token))

    def _on_get_run(self, future, token: int) -> None:
        waiting, _ = self._calls.finish(token)
        resp = future.result()
        if not waiting or resp is None:
            return                          # 시간 초과로 이미 버린 요청의 늦은 응답은 쓰지 않음
        self.core.on_get_run(ros_to_dict(resp), self._now())

    def _expire_calls(self) -> None:
        """응답이 시간 안에 오지 않은 요청(상대가 다시 켜짐 등)을 잃은 것으로 처리(#264)."""
        for name, payload in self._calls.expired():
            if name == 'get_run':
                self.get_logger().warn('C get_run 응답 없음(시간 초과) → 다시 조회')
            elif name == 'set_sort_plan':
                self.get_logger().warn(f'set_sort_plan 응답 없음 {payload} → 다음 tick에 다시')
                self._forget_sort_plan(payload)
            elif name == 'recover_run':
                key, initiator = payload
                self.get_logger().warn(self.core.on_recover_result(key, False, 'NO_REPLY',
                                                                   initiator))

    def _on_zone_lock(self, req, resp):
        r = self.core.on_zone_lock(ros_to_dict(req), self._now())
        resp.granted, resp.lease_id, resp.lease_until_ns = r.granted, r.lease_id, r.lease_until_ns
        resp.holder, resp.reason = r.holder, r.reason
        self._publish_table_and_locks()
        return resp

    # ---- tick ----

    def _on_tick(self) -> None:
        self._ticks += 1
        now = self._now()
        self._expire_calls()
        out = self.core.tick(now, time.time())
        problems = self.core.write_problems()
        if problems != self._write_problems:             # 새로 났거나 풀렸을 때만(#285)
            for p in problems:
                self.get_logger().error(f'{p} — 조정은 계속함')
            if not problems:
                self.get_logger().info('상태 파일·사건 기록 쓰기 회복')
            self._write_problems = problems
        for topic, payload in out.mqtt:
            if not self._mqtt_publish(topic, payload):     # order·stopCharging을 잃지 않게(#265)
                self.get_logger().warn(self.core.on_unsent(topic, payload, now))
        if out.sort_plan:
            self._send_sort_plan(out.sort_plan)
        for req in out.recover_run:
            self._send_recover(req)
        for line in out.events:
            self.get_logger().info(line)
        self._publish_status()
        self._publish_table_and_locks()
        if self._ticks == 1:
            self.get_logger().info(f'첫 tick: 운전 상태 {self.core.world.agent.mode}')
        if self._run_once:
            self._tick_timer.cancel()
            raise SystemExit(0)

    def _send_sort_plan(self, entries: list[dict]) -> None:
        if not self._set_plan.service_is_ready():
            self.get_logger().warn('C ~/set_sort_plan 없음: 다음 tick에 다시 보냄')
            self._forget_sort_plan(entries)
            return
        req = SetSortPlan.Request(initiator='AGENT', entries=[
            SortPlanEntry(part_class=e['part_class'], action=e['action'],
                          place_table_generation=e['place_table_generation'])
            for e in entries])
        token = self._calls.start('set_sort_plan', entries)
        fut = self._set_plan.call_async(req)
        fut.add_done_callback(lambda f: self._on_sort_plan(f, token, entries))

    def _on_sort_plan(self, future, token: int, entries: list[dict]) -> None:
        waiting, _ = self._calls.finish(token)
        if not waiting:
            return                          # 이미 시간 초과로 다시 보내기로 함
        resp = future.result()
        if resp is None or not resp.accepted:
            reason = resp.reason if resp is not None else '응답 없음'
            self.get_logger().warn(f'set_sort_plan 거부 {entries}: {reason} → 다음 tick에 다시')
            self._forget_sort_plan(entries)

    def _send_recover(self, req: dict) -> None:
        """분류 팔 복구 요청(자동 §8.1, 사람 E-16). 서비스가 없거나 응답이 없으면 거부로 보고 사용자에게 넘긴다."""
        key, initiator = req['key'], req['initiator']
        if not self._recover.service_is_ready():
            self.get_logger().warn(self.core.on_recover_result(key, False, 'NO_SERVICE', initiator))
            return
        token = self._calls.start('recover_run', (key, initiator), self._recover_timeout_s)
        fut = self._recover.call_async(RecoverRun.Request(
            lock_id=req['lock_id'], initiator=req['initiator'],
            auto_recovery_switch=req['auto_recovery_switch']))

        def done(f) -> None:
            waiting, _ = self._calls.finish(token)
            if not waiting:
                return                      # 시간 초과로 이미 사용자에게 넘김
            resp = f.result()
            ok, why = (resp.accepted, resp.reason) if resp is not None else (False, 'NO_REPLY')
            self.get_logger().info(self.core.on_recover_result(key, ok, why, initiator))
        fut.add_done_callback(done)

    def _forget_sort_plan(self, entries: list[dict]) -> None:
        """보내지 못한 계획은 「모름」으로 되돌려 planner가 다시 내게 한다."""
        for e in entries:
            self.core.world.sort_plan[e['part_class']] = ''

    # ---- 출력 ----

    def _publish_table_and_locks(self) -> None:
        now = self._now()
        t = self.core.place_table(now)
        self._pub_table.publish(PlaceTable(publish_stamp_ns=t['publish_stamp_ns'], entries=[
            PlaceTableEntry(**e) for e in t['entries']]))
        for z in self.core.zone_lock_states(now):
            self._pub_lock.publish(ZoneLockState(**z))

    def _publish_status(self) -> None:
        if self._mqtt is not None:
            snap = self.core.status(self._now(), time.time_ns())
            self._mqtt_publish(self.core.status_topic, snap, qos=1, retain=True)

    def _now(self) -> int:
        return self.get_clock().now().nanoseconds

    def destroy_node(self) -> None:
        if self._mqtt is not None:
            # 정상 종료는 will이 안 나가므로 직접 retained 상태를 지움(EF-05). 실패해도 기록 닫기는 계속
            try:
                if self._mqtt.is_connected():
                    self._mqtt.publish(self.core.status_topic, b'', qos=1, retain=True).wait_for_publish(1.0)
            except (RuntimeError, ValueError) as e:
                self.get_logger().warn(f'retained 상태 지우기 실패: {e}')
            self._mqtt.loop_stop()
            self._mqtt.disconnect()
        self.log.close()
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = CentralAgentNode()
        rclpy.spin(node)
    except ConfigError as e:
        print(f'central_agent: 설정 오류: {e}')
        raise SystemExit(2) from e
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
