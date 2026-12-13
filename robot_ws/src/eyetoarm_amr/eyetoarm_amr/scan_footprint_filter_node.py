"""다리 지우기 필터 노드: B 외곽 안에 든 스캔 점을 지운 스캔을 낸다. 로봇 이름공간(예 `amr1`) 안에서 돈다.

A 로봇 실행 상세설계 §4.1 「운반 상태에 따른 감지」 1·2번(A 결정 2026-12-04 「가」, #581).

구독    scan (input_topic)                      sensor_msgs/LaserScan (라이다, lidar_link)
        local_costmap/footprint (footprint_topic) geometry_msgs/Polygon (담당자 B `scripts/b_footprint_switcher.py`,
                                                lifted면 0.48 × 0.48, 아니면 몸체 0.40 × 0.30, 1 s마다)
        tf·tf_static                            센서 프레임 → polygon_frame
발행    scan_filtered (output_topic)            sensor_msgs/LaserScan (다각형 안 점 = NaN, 나머지 그대로)

- 외곽 프레임 polygon_frame은 base_link: B 외곽은 Nav2 costmap이 받는 외곽이고 costmap robot_base_frame이 base_link다
  (`config/nav2/amr_nav2_params.yaml` 132·175행, B 노드 「base_link가 파레트 가운데」).
- 외곽을 받기 전에는 매개변수 polygon(로봇 몸체)을 쓴다. 꼭짓점 3개 미만·비유한 외곽은 경고하고 지금 다각형을 둔다.
- 센서 → 외곽 프레임 TF를 얻지 못하면 그 스캔은 **내지 않고 버린다**(경고). 안 지운 스캔을 조용히 내면 운반 중
  자기 다리가 장애물로 보이기 때문이다.
"""
from __future__ import annotations

import time

import rclpy
from geometry_msgs.msg import Polygon
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from eyetoarm_amr.scan_footprint import Transform, check_polygon, filter_ranges, pad_polygon, parse_polygon

BODY_POLYGON = '[[0.20, 0.15], [0.20, -0.15], [-0.20, -0.15], [-0.20, 0.15]]'   # 로봇 몸체(Nav2 설정 외곽과 같음)
WARN_PERIOD_S = 5.0          # 같은 경고를 되풀이할 때 최소 간격(벽시계)


class ScanFootprintFilter(Node):
    """scan + 외곽 → scan_filtered."""

    def __init__(self):
        super().__init__('scan_footprint_filter')

        # 1) 설정
        self.declare_parameter('input_topic', 'scan')
        self.declare_parameter('output_topic', 'scan_filtered')
        self.declare_parameter('footprint_topic', 'local_costmap/footprint')
        self.declare_parameter('polygon', BODY_POLYGON)
        self.declare_parameter('polygon_frame', 'base_link')
        self.declare_parameter('polygon_padding', 0.03)       # BA-17: 0.015 → 0.03(근거·대가는 config/scan_filter.yaml)
        self._frame = str(self.get_parameter('polygon_frame').value)
        self._padding = float(self.get_parameter('polygon_padding').value)
        self._polygon = pad_polygon(parse_polygon(str(self.get_parameter('polygon').value)), self._padding)
        self._source = 'polygon 매개변수'

        # 2) 계수(시험·측정용): 받은 스캔, 낸 스캔, TF 없어 버린 스캔, 받은 외곽, 거부한 외곽, 마지막 지운 점 수
        self.counts = {'scans': 0, 'published': 0, 'dropped_no_tf': 0, 'footprints': 0, 'bad_footprints': 0,
                       'last_removed': 0}
        self.busy_s = 0.0           # 스캔 처리에 쓴 CPU 시간 합(이 스레드, 측정용)
        self._last_warn: dict[str, float] = {}

        # 3) 입출력
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._pub = self.create_publisher(LaserScan, str(self.get_parameter('output_topic').value), 10)
        self.create_subscription(LaserScan, str(self.get_parameter('input_topic').value), self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Polygon, str(self.get_parameter('footprint_topic').value), self._on_footprint,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.get_logger().info(f'다리 지우기 필터 시작: 외곽 프레임 {self._frame}, 여유 {self._padding:.3f} m, '
                               f'시작 다각형 {self._describe()}')

    def _describe(self) -> str:
        """지금 다각형 크기(가로 x 세로, 여유 포함) 글."""
        xs = [p[0] for p in self._polygon]
        ys = [p[1] for p in self._polygon]
        return f'{max(xs) - min(xs):.3f} x {max(ys) - min(ys):.3f} m'

    def _warn(self, key: str, text: str) -> None:
        """같은 종류 경고는 WARN_PERIOD_S에 한 번만."""
        now = time.monotonic()
        if now - self._last_warn.get(key, -1e9) >= WARN_PERIOD_S:
            self._last_warn[key] = now
            self.get_logger().warning(text)

    def _on_footprint(self, msg: Polygon) -> None:
        """B 외곽 → 여유를 더해 지금 다각형으로. 읽을 수 없으면 경고하고 그대로 둔다."""
        try:
            poly = pad_polygon(check_polygon([(p.x, p.y) for p in msg.points]), self._padding)
        except ValueError as exc:
            self.counts['bad_footprints'] += 1
            self._warn('footprint', f'외곽을 쓰지 않음(지금 다각형 유지): {exc}')
            return
        self.counts['footprints'] += 1
        if poly != self._polygon:
            self._polygon = poly
            self._source = '외곽 토픽'
            self.get_logger().info(f'지우는 다각형 → {self._describe()}(여유 포함)')

    def _on_scan(self, msg: LaserScan) -> None:
        """TF로 점을 외곽 프레임에 옮겨 다각형 안 점을 지우고 낸다. TF가 없으면 버린다."""
        t0 = time.thread_time()
        self.counts['scans'] += 1
        try:
            # 라이다는 몸체에 고정이라 최신 변환을 쓴다(고정 TF). 기다리지 않음: 스캔 콜백 안에서 기다리면 같은 실행기의 TF 받기도 멈춤
            tf = self._tf.lookup_transform(self._frame, msg.header.frame_id, Time())
        except TransformException as exc:
            self.counts['dropped_no_tf'] += 1
            self._warn('tf', f'{msg.header.frame_id} → {self._frame} TF 없음, 스캔을 버림: {exc}')
            return
        t, q = tf.transform.translation, tf.transform.rotation
        ranges, removed = filter_ranges(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
                                        msg.range_max, Transform(t.x, t.y, t.z, q.x, q.y, q.z, q.w), self._polygon)
        out = LaserScan(header=msg.header, angle_min=msg.angle_min, angle_max=msg.angle_max,
                        angle_increment=msg.angle_increment, time_increment=msg.time_increment,
                        scan_time=msg.scan_time, range_min=msg.range_min, range_max=msg.range_max,
                        ranges=ranges, intensities=msg.intensities)
        self._pub.publish(out)
        self.counts['published'] += 1
        self.counts['last_removed'] = removed
        self.busy_s += time.thread_time() - t0


def main(args=None):
    """노드 실행."""
    rclpy.init(args=args)
    node = ScanFootprintFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
