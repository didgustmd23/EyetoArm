"""다리 지우기 필터 노드 ROS 시험: 가짜 scan·B 외곽·고정 TF를 주고 scan_filtered를 본다. rclpy 필요.

시험마다 고유 이름공간을 써서 다른 시험·실행 중인 시뮬과 토픽이 섞이지 않게 한다.
"""
import math
import os
import threading
import time
import uuid

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('tf2_ros')

from geometry_msgs.msg import Point32, Polygon, TransformStamped  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from tf2_ros import StaticTransformBroadcaster  # noqa: E402

WAIT_S = 10.0
LEG = (0.04, 0.21)          # lidar_link 기준 든 파레트 앞 다리 옆면 점(base_link (0.23, 0.21))
WALL = (1.0, 0.0)           # 1 m 앞 벽(어느 외곽에도 안 듦)
PALLET = [(0.24, 0.24), (0.24, -0.24), (-0.24, -0.24), (-0.24, 0.24)]


def bin_of(x, y):
    """lidar_link 점의 스캔 칸 번호(−90°~90°, 1°)."""
    return round((math.atan2(y, x) + math.pi / 2) / (math.pi / 180))


class Harness:
    """필터 노드 + 시험 노드(가짜 scan·외곽·TF 발행, scan_filtered 받기)."""

    def __init__(self, ns, with_tf=True):
        """두 노드를 다른 스레드의 실행기에서 돌린다."""
        from eyetoarm_amr.scan_footprint_filter_node import ScanFootprintFilter
        rclpy.init(args=['--ros-args', '-r', f'__ns:=/{ns}', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'])
        self.filter = ScanFootprintFilter()
        self.node = rclpy.create_node(f'scan_filter_test_{uuid.uuid4().hex[:8]}')
        self.got = []
        self.lock = threading.Lock()
        self.scan_pub = self.node.create_publisher(LaserScan, 'scan', 10)
        self.fp_pub = self.node.create_publisher(Polygon, 'local_costmap/footprint', 10)
        self.node.create_subscription(LaserScan, 'scan_filtered', self._on_out, 10)
        self.tf = StaticTransformBroadcaster(self.node)
        if with_tf:
            self.send_tf()
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.filter)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def send_tf(self):
        """base_link → lidar_link 고정 TF(모델 센서 pose 0.19 0 0.06)."""
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = 'base_link', 'lidar_link'
        t.transform.translation.x, t.transform.translation.z = 0.19, 0.06
        t.transform.rotation.w = 1.0
        self.tf.sendTransform(t)

    def _on_out(self, msg):
        """받은 지운 스캔을 쌓는다."""
        with self.lock:
            self.got.append(msg)

    def scan(self):
        """다리 점·벽 점·나머지 5 m인 가짜 스캔."""
        s = LaserScan()
        s.header.frame_id = 'lidar_link'
        s.header.stamp = self.node.get_clock().now().to_msg()
        s.angle_min, s.angle_max, s.angle_increment = -math.pi / 2, math.pi / 2, math.pi / 180
        s.range_min, s.range_max = 0.05, 8.0
        r = [5.0] * 181
        r[bin_of(*LEG)] = math.hypot(*LEG)
        r[bin_of(*WALL)] = 1.0
        s.ranges = r
        return s

    def footprint(self, pts):
        """외곽 하나 발행."""
        self.fp_pub.publish(Polygon(points=[Point32(x=float(x), y=float(y)) for x, y in pts]))

    def run(self, until, footprint=None, timeout=WAIT_S):
        """스캔(과 외곽)을 0.05 s마다 내며 until(마지막 받은 스캔)이 참이 될 때까지. 반환: 마지막 받은 스캔 또는 None."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if footprint is not None:
                self.footprint(footprint)
            self.scan_pub.publish(self.scan())
            time.sleep(0.05)
            with self.lock:
                last = self.got[-1] if self.got else None
            if last is not None and until(last):
                return last
        return None

    def close(self):
        """실행기·노드 정리."""
        self.executor.shutdown()
        self.filter.destroy_node()
        self.node.destroy_node()
        rclpy.try_shutdown()


@pytest.fixture
def harness():
    """TF가 있는 필터 시험 장치."""
    h = Harness(f'scanf_{os.getpid()}_{uuid.uuid4().hex[:6]}')
    yield h
    h.close()


@pytest.fixture
def harness_no_tf():
    """TF가 없는 필터 시험 장치."""
    h = Harness(f'scanf_{os.getpid()}_{uuid.uuid4().hex[:6]}', with_tf=False)
    yield h
    h.close()


def leg_nan(msg):
    """다리 칸이 NaN인지."""
    return math.isnan(msg.ranges[bin_of(*LEG)])


def test_body_polygon_keeps_legs_and_wall(harness):
    """외곽을 받기 전(몸체 다각형)에는 다리·벽 점을 그대로 내고 다른 필드도 같다."""
    msg = harness.run(lambda m: True)
    assert msg is not None, 'scan_filtered를 받지 못함'
    assert not leg_nan(msg)
    assert msg.ranges[bin_of(*WALL)] == pytest.approx(1.0)
    assert sum(math.isnan(r) for r in msg.ranges) == 0
    assert (msg.header.frame_id, len(msg.ranges)) == ('lidar_link', 181)
    assert (msg.range_min, msg.range_max) == pytest.approx((0.05, 8.0))      # float32 필드


def test_pallet_footprint_removes_legs_only(harness):
    """B 외곽이 파레트(0.48 x 0.48)가 되면 다리 점만 NaN이고 벽 점은 그대로다."""
    msg = harness.run(leg_nan, footprint=PALLET)
    assert msg is not None, '파레트 외곽인데 다리 점이 지워지지 않음'
    assert msg.ranges[bin_of(*WALL)] == pytest.approx(1.0)
    assert sum(math.isnan(r) for r in msg.ranges) == 1
    assert harness.filter.counts['footprints'] >= 1


def test_footprint_change_back_restores_points(harness):
    """외곽이 파레트 → 몸체로 바뀌면 지우는 범위도 줄어 다리 점이 다시 나온다."""
    assert harness.run(leg_nan, footprint=PALLET) is not None
    body = [(0.20, 0.15), (0.20, -0.15), (-0.20, -0.15), (-0.20, 0.15)]
    msg = harness.run(lambda m: not leg_nan(m), footprint=body)
    assert msg is not None, '몸체 외곽으로 돌아왔는데 다리 점이 계속 지워짐'


def test_bad_footprint_is_ignored(harness):
    """꼭짓점 두 개 외곽은 무시하고 지금 다각형(몸체)을 유지한다."""
    msg = harness.run(lambda m: harness.filter.counts['bad_footprints'] >= 3, footprint=[(0.24, 0.24), (-0.24, -0.24)])
    assert msg is not None, '잘못된 외곽을 거부하지 않음'
    assert not leg_nan(msg)
    assert harness.filter.counts['footprints'] == 0


def test_no_tf_drops_scan_instead_of_passing_unfiltered(harness_no_tf):
    """TF가 없으면 스캔을 내지 않고 버린다(지우지 않은 스캔을 조용히 내지 않음). TF가 오면 다시 낸다."""
    h = harness_no_tf
    assert h.run(lambda m: True, footprint=PALLET, timeout=1.5) is None
    assert h.filter.counts['dropped_no_tf'] >= 5
    assert h.filter.counts['published'] == 0
    h.send_tf()
    msg = h.run(leg_nan, footprint=PALLET)
    assert msg is not None, 'TF가 온 뒤에도 지운 스캔이 나오지 않음'
