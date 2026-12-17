"""배터리 노드(A2): 모의 배터리 잔량·충전·저전력. 로봇 이름공간(예 `amr1`) 안에서 돈다.

발행    battery_state  sensor_msgs/BatteryState (TRANSIENT_LOCAL, percentage 0~1)
        battery_low    std_msgs/Bool (TRANSIENT_LOCAL, 낮음·회복 두 기준 히스테리시스)
구독    odom           nav_msgs/Odometry (주행 거리·회전각·속도. charger_pose_source odom이면 충전소 거리도)
        lift/load_state std_msgs/String JSON (들기 노드, TRANSIENT_LOCAL). attached true면 적재 배수를 곱함,
                       모름(null)·해석 실패면 들고 있다고 본다(소모를 적게 보지 않는 쪽)
        amcl_pose      geometry_msgs/PoseWithCovarianceStamped (map, 충전소 거리. charger_pose_source amcl일 때,
                       토픽 이름은 pose_topic, QoS는 연결부와 같은 RELIABLE·TRANSIENT_LOCAL 깊이 1, #562)
서비스  battery/start_charging  std_srvs/Trigger  (VDA startCharging)
        battery/stop_charging   std_srvs/Trigger  (VDA stopCharging)

ts_power는 충전을 액션(`battery/charge`, 사용자 정의 형)으로 했지만, 여기서는 새 메시지 정의에
기대지 않으려고 Trigger 서비스 두 개로 한다. 출처: tandem_stow_ws ts_power(원 출처 amr_mission, Apache-2.0).
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from eyetoarm_amr.battery_model import BatteryConfig, BatteryTracker, loaded_from_load_state, yaw_of

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def to_battery_state(percent: float, charging: bool) -> BatteryState:
    """잔량(%)·충전 → BatteryState. 모르는 값은 NaN(0은 「0으로 측정」이 되므로)."""
    msg = BatteryState()
    msg.percentage = percent / 100.0
    msg.present = True
    msg.voltage = msg.current = msg.charge = msg.capacity = msg.design_capacity = msg.temperature = float('nan')
    msg.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_CHARGING if charging
                               else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
    return msg


class BatteryNode(Node):
    """BatteryTracker를 ROS 시계·토픽·서비스에 잇는다."""

    def __init__(self):
        super().__init__('battery')

        # 1) 설정(소모·충전은 A 결정 2026-12-16 값, 나머지는 미정·참고값)
        defaults = BatteryConfig()
        for name, value in defaults.__dict__.items():
            self.declare_parameter(name, value)
        self.declare_parameter('publish_rate_hz', 2.0)      # 미정(참고값, ts_power)
        self.declare_parameter('pose_topic', 'amcl_pose')   # 연결부 pose_topic과 같은 기본값
        # 기본값의 형(실수·문자열)대로 읽는다(charger_pose_source만 문자열)
        cfg = BatteryConfig(**{k: type(v)(self.get_parameter(k).value) for k, v in defaults.__dict__.items()})
        self._tracker = BatteryTracker(cfg)

        # 2) 입출력
        self._pub_state = self.create_publisher(BatteryState, 'battery_state', LATCHED)
        self._pub_low = self.create_publisher(Bool, 'battery_low', LATCHED)
        self.create_subscription(Odometry, 'odom', self._on_odom, qos_profile_sensor_data)
        self.create_subscription(String, 'lift/load_state', self._on_load, LATCHED)   # 이름공간 상대(들기 노드와 같은 로봇)
        if cfg.charger_pose_source == 'amcl':
            self.create_subscription(PoseWithCovarianceStamped, str(self.get_parameter('pose_topic').value),
                                     self._on_pose, LATCHED)
        self.create_service(Trigger, 'battery/start_charging', self._on_start)
        self.create_service(Trigger, 'battery/stop_charging', self._on_stop)

        # 3) 주기 갱신(ROS 시계: 시뮬에서는 /clock)
        self._last = self.get_clock().now()
        self._last_low: bool | None = None
        rate = float(self.get_parameter('publish_rate_hz').value)
        if rate <= 0:
            raise ValueError('publish_rate_hz는 0보다 커야 함')
        self.create_timer(1.0 / rate, self._on_timer)
        self.get_logger().info(f'배터리 노드 시작: {cfg.initial_percent:.1f}%, 충전소 거리 {cfg.charger_pose_source} 기준')
        self.get_logger().info(f'소모 모델: {cfg.capacity_wh:g} Wh, 대기 {cfg.idle_power_w:g} W, 주행 중 +{cfg.move_power_w:g} W, '
                               f'{cfg.drive_energy_j_per_m:g} J/m(적재 ×{cfg.loaded_factor:g}), '
                               f'바퀴 간격 {cfg.wheel_separation_m:g} m, 충전 {cfg.charge_c_rate:g} C, '
                               f'압축 배율 {cfg.time_scale:g}')

    def _on_odom(self, msg: Odometry) -> None:
        """오도메트리 → 주행 거리·회전각·속도·위치."""
        p, v, q = msg.pose.pose.position, msg.twist.twist.linear, msg.pose.pose.orientation
        self._tracker.on_odom(p.x, p.y, math.hypot(v.x, v.y), yaw_of(q.x, q.y, q.z, q.w))

    def _on_load(self, msg: String) -> None:
        """들기 노드 붙음 상태 → 적재 여부."""
        loaded = loaded_from_load_state(msg.data)
        if loaded is None:
            self.get_logger().warn(f'lift/load_state 붙음 여부 모름, 들고 있다고 보고 셈: {msg.data!r}')
            loaded = True
        self._tracker.set_loaded(loaded)

    def _on_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """지도 위치(amcl) → 충전소 거리."""
        p = msg.pose.pose.position
        self._tracker.on_map_pose(p.x, p.y)

    def _on_timer(self) -> None:
        """시간을 흘려 잔량을 갱신하고 발행한다."""
        now = self.get_clock().now()
        dt = (now - self._last).nanoseconds * 1e-9
        self._last = now
        snap = self._tracker.step(dt)

        msg = to_battery_state(snap.percent, snap.charging)
        msg.header.stamp = now.to_msg()
        self._pub_state.publish(msg)

        if snap.low != self._last_low:
            self._pub_low.publish(Bool(data=snap.low))
            self._last_low = snap.low
            if snap.low:
                self.get_logger().warn(f'저전력: {snap.percent:.1f}%')

    def _on_start(self, _req, res):
        """battery/start_charging."""
        res.success, res.message = self._tracker.start_charging()
        return res

    def _on_stop(self, _req, res):
        """battery/stop_charging."""
        res.success, res.message = self._tracker.stop_charging()
        return res


def main():
    """배터리 노드 실행."""
    rclpy.init()
    node = BatteryNode()
    # 한 스레드 실행기: 여러 스레드 실행기는 use_sim_time일 때 /clock 수신만으로 코어 하나를 다 써서 바꿈(#665).
    # 콜백은 모두 기다림 없이 바로 끝나고 다른 콜백을 기다리지 않으므로 한 스레드로 충분하다.
    executor = SingleThreadedExecutor()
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
