#!/usr/bin/env python3
"""#752a: Gazebo 시계를 솎아 ROS `/clock`으로 내는 중계기.

Gazebo(gz-sim 8)는 물리 한 걸음마다 `/clock`을 빈도 제한 없이 낸다(걸음 0.001 s, RTF 0.44면 실제 초당 약 440번).
ros_gz_bridge에는 빈도를 낮추는 설정이 없어, 시뮬 시간을 쓰는 노드마다 이 빈도를 그대로 받는다(#751 보고).
이 중계기는 gz-transport 구독 빈도 제한(`SubscribeOptions.msgs_per_sec`)으로 Gazebo 시계를 받아
ROS `/clock`(rosgraph_msgs/Clock)으로 낸다. 버리는 메시지는 gz-transport 안(역직렬화 전)에서 버려진다.

    python3 scripts/gz_clock_relay.py --ros-args -p rate_hz:=100.0 [-p gz_topic:=/clock]

- 시각은 Gazebo가 준 값을 그대로 낸다(계산·보간하지 않음). 가장 늦어도 실제 1/rate_hz 초 전 시각이다.
- 처음 시각: gz-transport 빈도 제한은 직전 전달 뒤 1/rate_hz가 지났는지만 보므로 첫 메시지는 바로 전달된다.
- 일시정지: Gazebo는 멈춘 동안에도 같은 시각을 계속 내므로, 마지막 시각이 rate_hz 간격으로 다시 나간다.
- 리셋: 시각이 뒤로 가면 그대로 낸다(다리와 같다. ROS 시간 되감기 처리는 받는 쪽 몫). 되감기 횟수를 기록에 남긴다.
- 이 노드 자신은 use_sim_time을 쓰지 않는다(자기가 낸 /clock을 받으면 안 된다).
"""

import math
import sys
import threading
from pathlib import Path

# gz.transport13·gz.msgs10은 /opt/ros/jazzy/setup.bash가 PYTHONPATH에 넣는 gz 벤더 Python 바인딩이다.
# 순수 계산(ClockForwarder)은 이 모듈들 없이 시험할 수 있게 import를 main 안에 둔다.

NANOS_PER_SEC = 1_000_000_000


def sim_stamp_ns(sec, nsec):
    """Gazebo 시각(sec, nsec)을 정수 나노초로. 음수·범위 밖 값은 ValueError."""
    if isinstance(sec, bool) or isinstance(nsec, bool) or not isinstance(sec, int) or not isinstance(nsec, int):
        raise ValueError(f"정수가 아닌 시각: sec={sec!r} nsec={nsec!r}")

    if sec < 0 or not 0 <= nsec < NANOS_PER_SEC:
        raise ValueError(f"범위 밖 시각: sec={sec} nsec={nsec}")

    return sec * NANOS_PER_SEC + nsec


class ClockForwarder:
    """받은 Gazebo 시각을 ROS 시각으로 넘길지 정하고 개수를 센다.

    gz-transport 수신 스레드에서 on_sim이 불리고, 기록용 snapshot은 rclpy 타이머(주 스레드)가 읽으므로 잠금으로 보호한다.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._last_ns = None
        self.forwarded = 0
        self.rewinds = 0
        self.rejected = 0

    def on_sim(self, sec, nsec):
        """Gazebo 시각 하나를 받아 내보낼 (sec, nanosec)를 돌려준다. 잘못된 시각은 None(버리고 셈)."""
        try:
            stamp_ns = sim_stamp_ns(sec, nsec)
        except ValueError:
            with self._lock:
                self.rejected += 1
            return None

        with self._lock:
            # 시각이 뒤로 가면 월드 리셋이다. 버리지 않고 그대로 낸다(다리와 같은 동작)
            if self._last_ns is not None and stamp_ns < self._last_ns:
                self.rewinds += 1
            self._last_ns = stamp_ns
            self.forwarded += 1

        return divmod(stamp_ns, NANOS_PER_SEC)

    def snapshot(self):
        """(내보낸 수, 되감기 수, 버린 수, 마지막 시각 ns)."""
        with self._lock:
            return self.forwarded, self.rewinds, self.rejected, self._last_ns


def validate_rate(rate_hz):
    """빈도는 0보다 큰 유한한 수여야 한다(0이면 중계기를 띄우지 않고 다리가 /clock을 나른다)."""
    rate = float(rate_hz)
    if not math.isfinite(rate) or rate <= 0.0:
        raise ValueError(f"rate_hz는 0보다 큰 유한한 수여야 함: {rate_hz!r}")
    return rate


def parse_rate_arg(text):
    """launch 인자 clock_rate_hz를 읽는다. 0이면 중계기를 끔(다리가 /clock을 나름), 음수·숫자 아님·무한은 ValueError."""
    try:
        rate = float(str(text).strip())
    except ValueError as exc:
        raise ValueError(f"clock_rate_hz는 숫자여야 함: {text!r}") from exc

    if not math.isfinite(rate) or rate < 0.0:
        raise ValueError(f"clock_rate_hz는 0 이상 유한한 수여야 함: {text!r}")

    return rate


def relay_command(rate_hz, python=sys.executable):
    """중계기 실행 명령(launch ExecuteProcess용). 노드 이름은 gz_clock_relay."""
    return [python, str(Path(__file__).resolve()), "--ros-args",
            "-r", "__node:=gz_clock_relay", "-p", f"rate_hz:={float(rate_hz)}"]


def main():
    """ROS 노드를 만들고 gz 시계를 빈도 제한으로 구독해 /clock으로 낸다."""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock as RosClock

    import gz.transport13 as gz_transport
    from gz.msgs10.clock_pb2 import Clock as GzClock

    rclpy.init()
    node = Node("gz_clock_relay")

    # 1) 설정: 빈도와 Gazebo 시계 토픽. 숫자는 launch에서 100처럼 정수로 와도 받게 형을 열어 둔다
    number = ParameterDescriptor(dynamic_typing=True)
    try:
        rate_hz = validate_rate(node.declare_parameter("rate_hz", 100.0, number).value)
    except (TypeError, ValueError) as exc:
        node.get_logger().error(f"중계기 설정 오류: {exc}")
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(2) from exc
    gz_topic = node.declare_parameter("gz_topic", "/clock").value
    log_period_s = float(node.declare_parameter("log_period_s", 30.0, number).value)

    # 2) ROS /clock 발행자: 다리 기본값과 같은 신뢰성·깊이 10(최선 노력·신뢰 구독 모두 붙는다)
    pub = node.create_publisher(RosClock, "/clock", QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    forwarder = ClockForwarder()

    def on_gz_clock(msg):
        """gz-transport 수신 스레드: sim 시각을 ROS /clock으로 낸다."""
        out = forwarder.on_sim(msg.sim.sec, msg.sim.nsec)
        if out is None:
            return

        ros_msg = RosClock()
        ros_msg.clock.sec, ros_msg.clock.nanosec = out
        pub.publish(ros_msg)

    # 3) gz 구독: 빈도 제한은 gz-transport가 역직렬화 전에 건다
    gz_node = gz_transport.Node()
    options = gz_transport.SubscribeOptions()
    options.msgs_per_sec = max(1, int(round(rate_hz)))
    if not gz_node.subscribe(GzClock, gz_topic, on_gz_clock, options):
        node.get_logger().error(f"Gazebo 시계 구독 실패: {gz_topic}")
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(1)

    node.get_logger().info(f"gz {gz_topic} → ROS /clock, 초당 최대 {options.msgs_per_sec}번")

    # 4) 주기 기록: 실제 전달 수·되감기·버린 수(조용히 멈춘 것을 알아채려고)
    last = {"count": 0}

    def report():
        """log_period_s마다 지난 구간 전달 빈도를 남긴다. 전달이 0이면 경고."""
        count, rewinds, rejected, last_ns = forwarder.snapshot()
        delta, last["count"] = count - last["count"], count
        text = (f"/clock 전달 {delta / log_period_s:.1f}/s(누적 {count}), 되감기 {rewinds}, 버림 {rejected}, "
                f"마지막 sim {(last_ns or 0) / NANOS_PER_SEC:.3f} s")
        if delta == 0:
            node.get_logger().warn(text + " — Gazebo 시계가 안 옴")
        else:
            node.get_logger().info(text)

    if log_period_s > 0:
        node.create_timer(log_period_s, report)

    # 5) 끝날 때까지 기다린다(콜백은 gz 스레드에서 돈다)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C·SIGINT·launch 종료로 끝내는 정상 경로
    finally:
        gz_node.unsubscribe(gz_topic)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
