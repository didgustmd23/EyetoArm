"""VDA 5050 연결부 노드(A1). 로봇 이름공간(예 `amr1`) 안에서 돈다.

MQTT  구독 <앞부분>/order·<앞부분>/instantActions (QoS 0, instant action은 stopCharging·cancelOrder만), 발행 <앞부분>/state (QoS 0), <앞부분>/connection (QoS 1, retained,
      마지막 메시지 CONNECTION_BROKEN). 앞부분은 12/2 확정 `vda5050/v3/eyetoarm/amr_1`(안건 11, 설정으로 바꿀 수 있음).
ROS   Nav2 액션 navigate_to_pose(nav2_msgs/NavigateToPose), 동작 서비스(std_srvs/Trigger, settings.action_map),
      구독 battery_state·lift/load_state·amcl_pose(위치, 받으면 localized=true).
      dock_mode nav2이면 pick 앞에 dock_robot·drop 뒤에 undock_robot(nav2_msgs), 도킹 신호 dock/state 발행
      (docking.py, B 요청 BA-01, #522). 기본 none은 도킹 없이 지금 동작 그대로.
      dock_id는 pick이 붙은 nodeId(BA-04). undock_robot이 두 번 실패하면 「파레트 밑」으로 새 order를 거부하고(BA-05)
      서비스 ~/clear_under_pallet(std_srvs/Trigger, 이름 임시)로 사람이 확인한 뒤 푼다.
      startCharging 앞에도 충전소 dock_robot, 충전소에 도킹해 있으면 다음 order 주행 앞에 undock_robot(BA-07, #558).
      셀 자리(설정 place_dock.poses) drop 앞에 자리 자세로 dock_robot(place_dock), 실패하면 한 번 물러나 다시, 또 실패면
      파레트를 든 채 멈춤(PLACE_DOCK_FAILED, FATAL) → 같은 서비스 ~/clear_under_pallet로 푼다(BA-08, #568).
      정밀 도착(B-16, #598): 매개변수 precise_arrival_bt(B BT 절대 경로)를 주면 설정 precise_arrival.nodes의 node로 가는
      navigate_to_pose에만 behavior_tree를 그 경로로 넣는다. 기본 빈 값 = 모든 목표 behavior_tree 빈 값(지금 동작 그대로).
      정밀 BT 목표가 실패하면(BT를 못 읽어 Nav2가 중단한 경우 포함) 기본 BT로 다시 가지 않고 그 node 주행 실패로 보고한다.

길 그래프 주행(#582, §6.2): `drive_mode: graph`면 order node로 갈 때 navigate_to_pose 한 번 대신 길 그래프(D layout.yaml +
설정 route_graph.aisle_edges)로 길을 펼쳐 edge마다 navigate_to_pose·backup·spin·drive_on_heading을 부른다(graph_drive.py).
기본 direct는 지금 동작 그대로. cancelOrder는 지금 도는 동작(어느 액션이든)을 취소한다.
길 그래프 주행이고 dock_mode nav2이면 출하 칸처럼 설정 직선 줄 끝 자리의 drop은 칸 중심까지 곧게 들어가 내리고 곧게
후진해 접근점으로 나온다(A 결정 2026-12-09, docking.py·graph_drive.py). 그 drop 뒤에는 undock_robot을 부르지 않는다.
정밀 도착을 켜면(#608, A 결정 2026-12-08) 정밀 대상 order node로 가는 길의 마지막 navigate_to_pose에만 정밀 BT를 넣는다:
셀은 회전 지점 TP_CELL_n(뒤 직선 4.15 m는 drive_on_heading 그대로), 출하장은 TP_SHIP, 충전소는 PRE_CHARGER_1. 통로 중간
node·위치 모를 때 가까운 통로 node로 가는 목표는 기본 BT.

줄 지도 지우기(#727, #725 추천안 1·2): 길 그래프 주행이면 줄 위 backup·drive_on_heading 바로 앞에 local costmap 전체
지우기 서비스를 부르고 지운 뒤 costmap_raw를 받은 다음 보낸다. 든 채 후진이면 그 앞에 published_footprint가 든 외곽인지
확인하고 costmap을 두 장 받는다(lane_costmap.py). 지우기 실패는 경고 뒤 진행, 든 외곽 확인 실패는 그 edge 실패.
lane_costmap_clear false거나 direct면 예전 그대로.

기다림 시계(#710, #708 EA-13): Nav2 결과(nav_timeout_s)·동작 서비스 응답(action_timeout_s)·도킹(dock_timeout_s·
undock_timeout_s)·Nav2 동작(time_allowance + 10 s)·spin 전 멈춤(settle_timeout_s) 한도는 use_sim_time이면 노드 시계(시뮬 초)로
센다. 시뮬 시계가 clock_stall_timeout_s(벽시계) 동안 전혀 안 흐르면 「시계 멈춤」으로 실패. use_sim_time이 꺼진 실제 로봇은
전과 같은 벽시계. 서버 기다림·목표 전송 응답·교대 구역 잠금 호출은 중간 계층 응답이라 벽시계 그대로.

교대 구역 잠금: 기본은 꺼짐(`zone_lock_enabled: false`, 지금 동작 그대로). 켜면 E `ZoneLock` 서비스를 부르는
zone_lock_client.ZoneLockClient를 쓴다(설정 파일 `zone_lock.zones` 표가 비면 시작하지 않음, §6.3).
"""
from __future__ import annotations

import json
import math
import threading

import paho.mqtt.client as mqtt
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PolygonStamped, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.battery_check import BatteryCheck, BatteryCheckConfig, RobotPlace
from eyetoarm_amr.battery_model import ENERGY_FIELDS, EnergyModel
from eyetoarm_amr.connector_core import ConnectorCore, Sources, TopicConfig
from eyetoarm_amr.docking import (DockConfig, DockedSlot, DockPorts, UnderPallet, charger_before_drive, make_lift_settle,
                                  with_docking)
from eyetoarm_amr.drop_align import AlignConfig, RailHeading, make_align
from eyetoarm_amr.graph_drive import (DRIVE_MODES, HEADING_RETRY_MAX, HEADING_TOLERANCE_RAD,
                                      LANE_EXIT_LATERAL_TOLERANCE_M, GraphDriveConfig, GraphDriver, MotionPorts,
                                      PoseSettler, SettleConfig)
from eyetoarm_amr.lane_costmap import (COSTMAP_TIMEOUT_S, FOOTPRINT_PADDING_M, FOOTPRINT_TIMEOUT_S,
                                       LOADED_FOOTPRINT_M, LaneCostmapConfig, LaneCostmapGuard)
from eyetoarm_amr.nav2_motion import Nav2Motion
from eyetoarm_amr.nav2_dock_client import Nav2DockClient
from eyetoarm_amr.order_runner import NavTarget, NoZoneLock, OrderRunner, Outcome, Ports
from eyetoarm_amr.settings import load_settings, make_precise_arrival
from eyetoarm_amr.sim_wait import CLOCK_STALL_S, DONE, STALLED, node_wait_clock, stall_text
from eyetoarm_amr.sim_wait import wait_future as wait_future_on
from eyetoarm_amr.route_export import DEFAULT_ROUTE_TOPIC, RouteExporter, route_topic
from eyetoarm_amr.route_graph import load_layout_graph
from eyetoarm_amr.zone_lock_client import DEFAULT_SERVICE, RosZoneLockCall, ZoneLockClient, ZoneLockTiming

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def wait_future(future, timeout_s: float) -> bool:
    """rclpy Future가 끝날 때까지 실행 스레드에서 벽시계로 기다린다(실행기는 다른 스레드에서 돈다). 서버 응답 기다림용."""
    return wait_future_on(future, timeout_s) == DONE


class VdaConnectorNode(Node):
    """MQTT ↔ OrderRunner ↔ Nav2·동작 서비스."""

    def __init__(self):
        super().__init__('vda_connector')

        # 1) 설정(미정 값은 기본값 옆에 표시)
        p = {
            'config_file': '',
            'mqtt_host': '127.0.0.1', 'mqtt_port': 1883, 'mqtt_keepalive_s': 10,
            'interface_name': 'vda5050',      # 12/2 확정(안건 11)
            'major_version': 'v3',
            'manufacturer': 'eyetoarm',       # 12/2 확정(안건 11)
            'serial_number': 'amr_1',         # 12/2 확정(안건 11)
            'vda_version': '3.0.0',
            'state_period_s': 1.0,            # 미정(E 제안 1 s, EA-04). VDA: 30 s 이하
            'map_id': 'map',                  # 가안
            'nav_action': 'navigate_to_pose',
            'nav_frame': 'map',
            'nav_server_wait_s': 5.0,         # 가안
            'nav_timeout_s': 300.0,           # 가안(시뮬이면 시뮬 초, #710)
            'precise_arrival_bt': '',         # B-16 정밀 도착 BT 절대 경로. 빈 값 = 끔(모든 주행 기본 BT)
            'action_timeout_s': 30.0,         # 가안(시뮬이면 시뮬 초, #710)
            'pose_topic': 'amcl_pose',
            'drive_to_first_node': True,      # 가안: 첫 node(출발 자리)로도 주행
            'zone_lock_enabled': False,       # 기본 꺼짐. 켜면 E ZoneLock 서비스(§6.3)
            'zone_lock_service': DEFAULT_SERVICE,   # E 제안 이름(12/2 안건 2)
            'zone_lock_retry_interval_s': 1.0,  # 가안
            'zone_lock_max_wait_s': 120.0,    # 가안: node 앞 기다림 상한
            'zone_lock_renew_margin_s': 5.0,  # 가안: 임대 끝 이만큼 전에 갱신(SIM_TIME, E 임대 20 s 임시)
            'zone_lock_renew_check_s': 0.5,   # 가안
            'zone_lock_call_timeout_s': 5.0,  # 가안: 서비스 응답 기다림
            'dock_mode': 'none',              # #522: none | nav2(B의 opennav_docking 연결 뒤)
            'dock_action': 'dock_robot',
            'undock_action': 'undock_robot',
            'dock_topic': 'dock/state',       # 들기 노드 dock_check: topic이 보는 도킹 신호(가안 형식: 파레트 이름)
            'dock_timeout_s': 120.0,          # 가안(시뮬이면 시뮬 초, #710)
            'undock_timeout_s': 60.0,         # 가안(시뮬이면 시뮬 초, #710)
            'drive_mode': 'direct',           # #582: direct(order node로 navigate_to_pose 한 번) | graph(길 그래프)
            'route_layout_file': '',          # graph일 때 필수: D config/logistics/layout.yaml 경로
            'backup_action': 'backup',
            'drive_on_heading_action': 'drive_on_heading',
            'spin_action': 'spin',
            'straight_speed_mps': 0.10,       # 가안: backup·drive_on_heading 속도
            'straight_time_factor': 2.0,      # 가안: 시간 여유 = 거리 / 속도 × 이 값
            'spin_time_allowance_s': 20.0,    # 가안
            'cell_lane_tolerance_m': 0.30,    # 가안: 위치 모를 때 직선 줄 위로 보는 옆 거리
            'departure_tolerance_rad': 0.35,  # 가안: 회전 금지 node에서 떠날 때 허용 방향 차이(#582 r1)
            # #612: spin 각을 세기 전 「멈춤(odom) → AMCL 갱신 요청 → 새 위치」 기다림(graph일 때만 씀)
            'odom_topic': 'odom',
            'amcl_update_service': 'request_nomotion_update',   # nav2_amcl std_srvs/Empty
            'settle_timeout_s': 10.0,         # 가안: 기다림 상한(시뮬이면 시뮬 초, #710). 넘기면 spin 안 하고 그 edge 실패
            'settle_linear_tolerance_mps': 0.01,    # 가안: 멈춤으로 보는 odom 선속도
            'settle_angular_tolerance_radps': 0.02,  # 가안: 멈춤으로 보는 odom 각속도
            'settle_hold_s': 0.5,             # 가안: 멈춤 조건이 이어져야 하는 시간(메시지 stamp 기준)
            # BA-11: spin 뒤 직진 전에 다시 잰 줄 방향과의 차 한도·다시 도는 횟수(넘으면 직진하지 않고 그 edge 실패)
            'heading_tolerance_rad': HEADING_TOLERANCE_RAD,   # B 제안 2°
            'heading_retry_max': HEADING_RETRY_MAX,           # 가안: 첫 spin 뒤 다시 돌기 횟수
            # #715: 위치 모를 때 줄 위에서 곧게 빠져나오는 옆 거리 한도(방향 한도는 heading_tolerance_rad)
            'lane_exit_lateral_tolerance_m': LANE_EXIT_LATERAL_TOLERANCE_M,   # 든 파레트 ↔ 벨트 틈 0.05 m
            # #710: 시뮬 시계(/clock)가 이 벽시계 초 동안 전혀 안 흐르면 기다림을 「시계 멈춤」으로 끝냄(use_sim_time일 때만)
            'clock_stall_timeout_s': CLOCK_STALL_S,
            # #721: 길 그래프 주행(graph)이 펼친 주문 길을 MQTT JSON으로 냄(C 대시보드용, A 제안). direct면 쓰지 않음
            'order_route_enabled': True,      # 가안(보고서에서 제안): 켜짐
            'order_route_topic': DEFAULT_ROUTE_TOPIC,   # {serial} = serial_number
            # #727(#725 추천안 1·2): 줄 위 backup·drive_on_heading 바로 앞에 local costmap을 지우고 새 지도를 기다림,
            # 든 채 후진이면 그 앞에 발행 외곽이 든 외곽인지 확인. graph일 때만 씀(direct·강의실 판은 그대로)
            'lane_costmap_clear': True,       # 가안(#727 지시): 켜짐. false면 예전 동작
            'lane_costmap_timeout_s': COSTMAP_TIMEOUT_S,      # 가안: 지운 뒤 새 지도 기다림 한도(근거 lane_costmap.py)
            'lane_footprint_timeout_s': FOOTPRINT_TIMEOUT_S,  # 가안: 든 외곽 전환 기다림 한도. 넘으면 후진 안 함
            'lane_clear_service': 'local_costmap/clear_entirely_local_costmap',
            'lane_costmap_topic': 'local_costmap/costmap_raw',
            'lane_footprint_topic': 'local_costmap/published_footprint',
            'loaded_footprint_m': list(LOADED_FOOTPRINT_M),   # B b_footprint_switcher.py PALLET(앞뒤, 좌우)
            'footprint_padding_m': FOOTPRINT_PADDING_M,       # Nav2 local costmap footprint_padding(기본 0.01)
            # #732: 충전소 dock_robot 성공 뒤 충전 서비스 전에 멈춤을 기다리는 상한(시뮬 시각, graph + 도킹 nav2일 때만)
            'charger_settle_s': 2.0,          # 가안. 0이면 기다리지 않음. 벽시계 상한은 settle_timeout_s
            # BA-20: 들기 노드 pick·drop 바로 전에 멈춤을 기다리는 상한(시뮬 시각, graph + 도킹 nav2일 때만).
            # 도킹 성공 직후 붙이면 파레트가 진행 방향으로 약 1 cm 밀림(B 측정)
            'lift_settle_s': 2.0,             # 가안(charger_settle_s와 같게). 0이면 기다리지 않음. 벽시계 상한은 settle_timeout_s
            # #809: order를 받을 때 배터리로 마칠 수 있는지 검사(E 검사의 이중 안전장치, graph일 때만).
            # 노드 기본은 끔(강의실 판 그대로), 창고 판 설정에서 켬. 소모율은 battery 절과 같은 값이어야 함
            'battery_check_enabled': False,
            'battery_check_margin_percent': 50.0,        # 가안(A 결정 2026-12-13 「가」)
            # 소모 매개변수 여덟 개: battery 노드의 같은 이름 값과 같게(A 결정 2026-12-16, 기본값은 EnergyModel)
            **{f'battery_check_{name}': float(getattr(EnergyModel, name)) for name in ENERGY_FIELDS},
            'battery_check_speed_mps': 0.3,              # E est_speed_mps와 같게
            'battery_check_action_s': 30.0,              # E est_handling_s와 같게
            'battery_check_charger_node': 'CHARGER_1',
            # #850: 내려놓기 바로 전 방향 바로잡기(셀 도킹·칸 들어가기 뒤, graph + 도킹 nav2일 때만). 도킹은 거리만 보고
            # 끝나 방향이 남고 파레트가 그 방향으로 놓임. 잴 곳: 셀은 레일 인식(B b_rail_dock_detector.py) → 없으면 AMCL
            'drop_align_enabled': True,       # 가안(#850 지시). false면 예전 동작
            'drop_align_tolerance_deg': 1.0,  # 이 안이면 돌지 않음. 잰 값 흔들림(레일 약 0.8°, AMCL 0.5°)보다 크게(#854)
            'drop_align_max_deg': 5.0,        # 가안: 이보다 큰 차는 잰 값이 의심스러워 돌지 않음
            'drop_align_tries': 1,            # 최대 spin 횟수. 2면 작은 각 spin 넘침(0.4~1.1°)으로 오락가락(#854)
            'drop_align_rail_topic': 'detected_dock_pose',   # 빈 값이면 레일 인식을 쓰지 않음(AMCL만)
            'drop_align_rail_wait_s': 1.0,    # 가안: 멈춘 뒤 새 레일 인식 기다림(시뮬이면 시뮬 초)
        }
        for name, value in p.items():
            self.declare_parameter(name, value)
        g = lambda name: self.get_parameter(name).value  # noqa: E731

        period = float(g('state_period_s'))
        if not 0.0 < period <= 30.0:
            raise ValueError('state_period_s는 0 초과 30 이하(VDA: 적어도 30 s마다)')

        settings = load_settings(g('config_file'), g('map_id'))
        self._precise = make_precise_arrival(settings.precise_nodes, g('precise_arrival_bt'))
        dock_cfg = DockConfig(g('dock_mode'), settings.dock_ids, settings.place_docks, settings.place_dock_type,
                              drop_zone=settings.drop_zone)
        self._map_id = g('map_id')
        self._nav_frame = g('nav_frame')
        self._nav_wait = float(g('nav_server_wait_s'))
        self._nav_timeout = float(g('nav_timeout_s'))
        self._action_timeout = float(g('action_timeout_s'))
        # 결과 한도 시계(#710): use_sim_time이면 노드 시계 + 멈춤 검사, 아니면 벽시계(전과 같음)
        self._wait_clock = node_wait_clock(self, float(g('clock_stall_timeout_s')))

        # 2) 다른 노드에서 오는 값
        self._lock = threading.Lock()
        self._power = vm.power_supply(0.0, False)
        self._battery_percent: float | None = None   # 받은 잔량 %(못 받았거나 NaN이면 None, 배터리 검사 #809)
        self._loads: list[dict] = []
        self._load_attached: bool | None = None   # 들기 노드 붙음 상태(None = 못 받음·해석 실패, 도킹 판단용 #551)
        self._position: dict | None = None
        group = ReentrantCallbackGroup()
        self.create_subscription(BatteryState, 'battery_state', self._on_battery, LATCHED, callback_group=group)
        self.create_subscription(String, 'lift/load_state', self._on_load, LATCHED, callback_group=group)
        self.create_subscription(PoseWithCovarianceStamped, g('pose_topic'), self._on_pose, LATCHED,
                                 callback_group=group)

        # 3) Nav2·동작 서비스 클라이언트
        self._nav = ActionClient(self, NavigateToPose, g('nav_action'), callback_group=group)
        self._client_group = group
        self._clients_lock = threading.Lock()
        self._action_services: dict[str, object] = {}     # 서비스 이름 → 클라이언트({loadId}를 채운 이름별로 처음 쓸 때 만듦)
        self._nav_lock = threading.Lock()
        self._nav_handle = None                            # 달리는 Nav2 목표(cancelOrder가 취소)
        self._motion = None                                # 그래프 주행의 backup·drive_on_heading·spin(#582)
        self._settler: PoseSettler | None = None           # 그래프 주행 spin 전 멈춤·새 위치 기다림(#612, graph일 때만)
        self._graph_driver: GraphDriver | None = None      # 길 그래프 주행(graph일 때만, 칸 들어가기·나오기에도 씀)
        self._route_exporter: RouteExporter | None = None  # 주문 길 MQTT 내보내기(graph이고 켰을 때만, #721)
        self._lane_guard: LaneCostmapGuard | None = None   # 줄 직선 동작 앞 지도 지우기(graph이고 켰을 때만, #727)
        docked_slot = DockedSlot()

        # 4) 연결부 중심(MQTT 발행은 아래 클라이언트)
        topics = TopicConfig(g('interface_name'), g('major_version'), g('manufacturer'), g('serial_number'))
        base = vm.BaseInfo(g('vda_version'), g('manufacturer'), g('serial_number'))
        dock_ports = None
        under_pallet = UnderPallet()
        if dock_cfg.mode == 'nav2':
            dock_client = Nav2DockClient(self, g('dock_action'), g('undock_action'), self._nav_wait,
                                         float(g('dock_timeout_s')), float(g('undock_timeout_s')), group,
                                         clock=self._wait_clock)
            self._pub_dock = self.create_publisher(String, g('dock_topic'), LATCHED)
            self._pub_dock.publish(String(data=''))                  # 시작할 때는 도킹 아님
            dock_ports = DockPorts(dock=dock_client.dock, undock=dock_client.undock,
                                   announce=lambda p: self._pub_dock.publish(String(data=p)),
                                   node_id=lambda: self._core.runner.action_node_id, under_pallet=under_pallet,
                                   attached=self._get_attached,
                                   dock_at=dock_client.dock_at, undock_as=dock_client.undock_as,
                                   slot=docked_slot)
        self._zone_lock = self._make_zone_lock(g, settings.zone_of_node, group)
        navigate = self._make_navigate(g, settings, docked_slot, group)
        # 칸까지 들어가 내려놓기(길 그래프 주행 + 도킹 nav2일 때): drop 앞뒤에 직선 전진·후진(docking.py)
        if dock_ports is not None and self._graph_driver is not None:
            dock_ports.enter_slot = self._graph_driver.enter_slot
            dock_ports.leave_slot = self._graph_driver.leave_slot
            settle_timeout = float(g('settle_timeout_s'))
            dock_ports.drop_pose = lambda: self._settler.wait(settle_timeout)
            # 충전소 도킹 뒤 충전 서비스 전에 멈춤 기다림(#732): 도킹 서버는 접촉 순간 성공을 돌려줌
            charger_settle = float(g('charger_settle_s'))
            if not 0.0 <= charger_settle < math.inf:
                raise ValueError(f'charger_settle_s는 0 이상 유한한 수: {charger_settle}')
            if charger_settle > 0.0:
                dock_ports.charger_settle = lambda: self._settler.wait_stopped(charger_settle, settle_timeout)
                self.get_logger().info(f'충전소 도킹 뒤 정지 기다림: 시뮬 {charger_settle:.1f} s까지')
            # 들기·내리기 바로 전 멈춤 기다림(BA-20): 한도를 넘기면 경고 한 줄 남기고 그대로 진행(충전소와 같음)
            lift_settle = make_lift_settle(g('lift_settle_s'), self._settler.wait_stopped, settle_timeout,
                                           lambda text: self.get_logger().warn(text))
            if lift_settle is not None:
                dock_ports.lift_settle = lift_settle
                self.get_logger().info(f'들기·내리기 전 정지 기다림: 시뮬 {float(g("lift_settle_s")):.1f} s까지')
            self.get_logger().info(f'칸까지 들어가 내려놓기: {self._graph_driver.drive_in_slots}')
            # 내려놓기 전 방향 바로잡기(#850)
            if g('drop_align_enabled'):
                dock_ports.align = self._make_drop_align(g, dock_cfg, settle_timeout, group)
        self._log_drop_zone(dock_cfg.drop_zone, dock_ports is not None and self._graph_driver is not None)
        ports = Ports(navigate=navigate, run_action=with_docking(self._run_action, dock_cfg, dock_ports),
                      zone_lock=self._zone_lock, cancel_navigation=self._cancel_navigation,
                      order_block=under_pallet.order_block,
                      before_drive=charger_before_drive(dock_cfg, dock_ports),
                      battery_check=self._make_battery_check(g, docked_slot))
        self._core = ConnectorCore(
            topics, base,
            lambda on_change: OrderRunner(ports, settings.action_map, settings.node_table, on_change,
                                          drive_to_first_node=bool(g('drive_to_first_node'))),
            self._mqtt_publish,
            Sources(loads=self._get_loads, power=self._get_power, position=self._get_position),
            run_action=self._run_action, stop_charging_service=settings.action_map['stopCharging'],
            under_pallet=under_pallet, zone_lock_errors=getattr(self._zone_lock, 'errors', lambda: []))
        self.create_service(Trigger, '~/clear_under_pallet', self._on_clear_under_pallet, callback_group=group)

        # 5) MQTT: 마지막 메시지 CONNECTION_BROKEN, 연결되면 order 구독·ONLINE
        self._mqtt = mqtt.Client(client_id=f'{topics.manufacturer}_{topics.serial_number}', clean_session=True)
        self._mqtt.will_set(topics.topic('connection'), self._core.connection_payload('CONNECTION_BROKEN'),
                            qos=1, retain=True)
        self._mqtt.on_connect = self._on_mqtt_connect
        self._mqtt.on_message = self._on_mqtt_message
        self._mqtt.on_disconnect = lambda _c, _u, rc: self.get_logger().warn(f'MQTT 끊김 rc={rc}')
        self._mqtt.connect_async(g('mqtt_host'), int(g('mqtt_port')), int(g('mqtt_keepalive_s')))
        self._mqtt.loop_start()

        # 6) 주기 state(VDA: 사건마다 + 적어도 30 s마다)
        #    타이머는 단조 시계(STEADY_TIME)로 돈다. 노드 시계(use_sim_time)를 쓰면 RTF가 낮을 때 간격이 늘고
        #    /clock이 멈추면 state가 끊기며, 벽시계를 쓰면 시스템 시계 되돌림마다 멈춘다(E 연결 끊김 판정).
        #    state의 VDA timestamp는 이미 벽시계라 이 변경과 관계없다.
        self.create_timer(period, self._core.publish_state, callback_group=group,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'VDA 연결부 시작: {topics.topic("order")} ← order, state 주기 {period} s, '
                               f'도킹 {dock_cfg.mode}, 내려놓기 도킹 자리 {sorted(dock_cfg.place_docks)}')
        if self._precise.enabled:
            self.get_logger().info(f'정밀 도착 켜짐: node {sorted(self._precise.nodes)} → behavior_tree '
                                   f'{self._precise.behavior_tree}')
        else:
            self.get_logger().info('정밀 도착 꺼짐(precise_arrival_bt 빈 값): 모든 주행 기본 BT')

    def _make_drop_align(self, g, dock_cfg: DockConfig, settle_timeout: float, group):
        """DockPorts.align을 만든다(#850): 셀은 레일 인식 → AMCL, 칸까지 들어가는 자리는 AMCL로 재고 spin으로 바로잡음."""
        config = AlignConfig(math.radians(float(g('drop_align_tolerance_deg'))),
                             math.radians(float(g('drop_align_max_deg'))), int(g('drop_align_tries')),
                             float(g('spin_time_allowance_s')))

        # 1) 레일 인식 받기(셀만). 토픽이 비면 AMCL만
        rail_yaw = None
        topic = g('drop_align_rail_topic')
        if topic:
            ros_now = lambda: self.get_clock().now().nanoseconds * 1e-9  # noqa: E731
            rail = RailHeading(ros_now, self._wait_clock, float(g('drop_align_rail_wait_s')))
            self.create_subscription(PoseStamped, topic, lambda m: self._on_rail(rail, m), 10, callback_group=group)
            rail_yaw = rail.latest_after_now

        # 2) 자리 방향: 셀은 내려놓기 자리 θ, 칸까지 들어가는 자리는 접근점 → 칸 방향
        graph = self._graph_driver.graph
        cell_heading = {node_id: pose.theta for node_id, pose in dock_cfg.place_docks.items()}

        def slot_heading(node_id: str):
            """칸까지 들어가는 자리면 들어가는 방향, 아니면 None."""
            approach = graph.drive_in_slots.get(node_id)
            return graph.heading(approach, node_id) if approach is not None else None

        self.get_logger().info(f'내려놓기 전 방향 바로잡기: 한도 {g("drop_align_tolerance_deg")}°, '
                               f'상한 {g("drop_align_max_deg")}°, spin {config.tries}회까지, '
                               f'셀 {sorted(cell_heading)}(레일 {topic or "안 씀"}), 칸 {sorted(graph.drive_in_slots)}(AMCL)')
        return make_align(config, cell_heading, slot_heading, lambda: self._settler.wait(settle_timeout),
                          self._motion.spin, rail_yaw, log=lambda text: self.get_logger().info(text))

    @staticmethod
    def _on_rail(rail: RailHeading, m: PoseStamped) -> None:
        """레일 인식 자리 자세 → 방향(로봇 기준)."""
        q = m.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        rail.on_detection(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, yaw, m.header.frame_id)

    def _make_navigate(self, g, settings, docked_slot: DockedSlot, group):
        """drive_mode에 맞는 주행 함수. direct면 _navigate 그대로, graph면 길 그래프 주행(GraphDriver.navigate)."""
        mode = g('drive_mode')
        if mode not in DRIVE_MODES:
            raise ValueError(f'drive_mode는 {DRIVE_MODES} 가운데 하나: {mode!r}')
        if mode == 'direct':
            return self._navigate
        if not g('route_layout_file'):
            raise ValueError('drive_mode graph에는 route_layout_file(D config/logistics/layout.yaml)이 필요')

        # 1) 그래프(D layout + A 추가 자리 표 + A 통로 edge 표)와 동작 클라이언트
        graph = load_layout_graph(g('route_layout_file'), settings.aisle_edges, settings.straight_lanes,
                                  settings.turn_allowed_nodes, settings.extra_layout, settings.drive_into_slots)
        config = GraphDriveConfig(float(g('straight_speed_mps')), float(g('straight_time_factor')),
                                  float(g('spin_time_allowance_s')), float(g('cell_lane_tolerance_m')),
                                  float(g('departure_tolerance_rad')), float(g('settle_timeout_s')),
                                  float(g('heading_tolerance_rad')), int(g('heading_retry_max')),
                                  float(g('lane_exit_lateral_tolerance_m')))
        cancelled = lambda: self._core.runner.cancel_requested  # noqa: E731
        self._motion = Nav2Motion(self, g('backup_action'), g('drive_on_heading_action'), g('spin_action'),
                                  self._nav_wait, cancelled=cancelled, callback_group=group, clock=self._wait_clock)

        # 2) spin 전 멈춤·새 위치 기다림(#612): odom 구독, AMCL 갱신 요청 클라이언트
        settle_cfg = SettleConfig(float(g('settle_linear_tolerance_mps')), float(g('settle_angular_tolerance_radps')),
                                  float(g('settle_hold_s')))
        update_client = self.create_client(Empty, g('amcl_update_service'), callback_group=group)
        self._settler = PoseSettler(lambda: self._request_amcl_update(update_client), settle_cfg,
                                    clock=self._wait_clock)
        self.create_subscription(Odometry, g('odom_topic'), self._on_odom, 10, callback_group=group)

        # 3) 줄 위 직선 동작 앞 지도 지우기(#727). 꺼져 있으면 None(직선 동작 앞에 아무것도 안 함)
        self._lane_guard = self._make_lane_guard(g, group)

        # 4) 주행 함수
        # 마지막 navigate는 order nodeId로 불러 정밀 도착 BT를 고르게 하고(#608), 그 밖은 'graph'(정밀 대상 아님).
        # 그래프 주행이 도킹 자리에서 떠나면 도킹 자리 기억을 지운다(BA-12)
        ports = MotionPorts(navigate=lambda target, node_id: self._navigate(node_id or 'graph', target),
                            backup=self._motion.backup, drive_on_heading=self._motion.drive_on_heading,
                            spin=self._motion.spin, pose=self._get_pose, settled_pose=self._settler.wait,
                            docked_slot=lambda: docked_slot.node_id, leave_docked=docked_slot.clear,
                            cancelled=cancelled)
        if self._lane_guard is not None:
            ports.before_straight = self._lane_guard.before_straight
        self._route_exporter = self._make_route_exporter(g)
        driver = GraphDriver(graph, ports, config, self._map_id, log=lambda text: self.get_logger().info(text),
                             on_route=self._route_exporter.on_route if self._route_exporter is not None else None,
                             warn=lambda text: self.get_logger().warn(text))
        self._graph_driver = driver
        self.get_logger().info(f'길 그래프 주행: node {len(graph.nodes)}개, 직선 줄 {graph.lanes}, 회전 허용 {sorted(graph.turn_allowed)}')
        if self._precise.enabled:
            self.get_logger().info('길 그래프 주행 정밀 도착: 정밀 대상 order node로 가는 길의 마지막 navigate에만 '
                                   '(셀 TP_CELL_n, 출하장 TP_SHIP, 충전소 PRE_CHARGER_1)')
        return driver.navigate

    def _make_battery_check(self, g, docked_slot: DockedSlot):
        """order 받기 배터리 검사(#809). 끔이면 언제나 받는 함수, 켰는데 길 그래프 주행이 아니면 시작하지 않음."""
        log = self.get_logger()
        cfg = BatteryCheckConfig(enabled=bool(g('battery_check_enabled')),
                                 margin_percent=float(g('battery_check_margin_percent')),
                                 **{name: float(g(f'battery_check_{name}')) for name in ENERGY_FIELDS},
                                 speed_mps=float(g('battery_check_speed_mps')),
                                 action_s=float(g('battery_check_action_s')),
                                 charger_node=str(g('battery_check_charger_node')))
        if not cfg.enabled:
            log.info('배터리 검사 안 함: battery_check_enabled false(order를 잔량과 견주지 않음)')
            return lambda _order: ''
        if self._graph_driver is None:
            raise ValueError('battery_check_enabled는 drive_mode graph에서만 쓸 수 있음(길 길이를 그래프로 셈)')

        driver = self._graph_driver

        def place() -> RobotPlace:
            """GraphDriver 출발 node 순서와 같게: 도킹한 자리 > 지난 도착 node > AMCL xy."""
            slot = docked_slot.node_id
            if slot and slot in driver.graph.nodes:
                return RobotPlace(node=slot)
            if driver.at is not None:
                return RobotPlace(node=driver.at)
            pose = self._get_pose()
            return RobotPlace(xy=None if pose is None else (pose[0], pose[1]))

        check = BatteryCheck(driver.graph, cfg, place, self._get_battery_percent, info=log.info, warn=log.warn,
                             drive_to_first_node=bool(g('drive_to_first_node')), loaded=self._get_attached)
        log.info(f'배터리 검사: 여유 {cfg.margin_percent:g} %, {cfg.capacity_wh:g} Wh·대기 {cfg.idle_power_w:g} W·'
                 f'주행 중 +{cfg.move_power_w:g} W·{cfg.drive_energy_j_per_m:g} J/m(적재 ×{cfg.loaded_factor:g})·'
                 f'바퀴 간격 {cfg.wheel_separation_m:g} m·압축 배율 {cfg.time_scale:g}, '
                 f'{cfg.speed_mps:g} m/s·동작 {cfg.action_s:g} s, 충전소 {cfg.charger_node}')
        return check

    def _make_lane_guard(self, g, group) -> LaneCostmapGuard | None:
        """줄 직선 동작 앞 지도 지우기(#727). lane_costmap_clear false면 None(시작할 때 한 줄로 남김).

        구독(costmap_raw·published_footprint)은 실행기 콜백에서 값만 넘기고, 기다림은 order 실행 스레드의
        before_straight가 한다(한 스레드 실행기 전제, main 주석).
        """
        log = self.get_logger()
        if not bool(g('lane_costmap_clear')):
            log.warn('줄 지도 지우기 안 함: lane_costmap_clear false(줄 직선 동작 앞에 local costmap을 지우지 않음)')
            return None

        size = tuple(float(v) for v in g('loaded_footprint_m'))
        config = LaneCostmapConfig(True, float(g('lane_costmap_timeout_s')), float(g('lane_footprint_timeout_s')),
                                   size, float(g('footprint_padding_m')))
        client = self.create_client(ClearEntireCostmap, g('lane_clear_service'), callback_group=group)
        ros_clock = self.get_clock()
        guard = LaneCostmapGuard(lambda: self._clear_costmap(client, config.costmap_timeout_s),
                                 now=lambda: ros_clock.now().nanoseconds * 1e-9, clock=self._wait_clock,
                                 loaded=self._get_attached, config=config, log=log.info, warn=log.warn)

        # costmap_raw 발행은 신뢰·한 장(transient_local)이라 신뢰·휘발로 받으면 맞는다. 옛 한 장은 stamp로 걸러짐
        raw_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Costmap, g('lane_costmap_topic'),
                                 lambda msg: guard.on_costmap(_stamp_s(msg.header.stamp)), raw_qos,
                                 callback_group=group)
        self.create_subscription(PolygonStamped, g('lane_footprint_topic'),
                                 lambda msg: guard.on_footprint(_stamp_s(msg.header.stamp),
                                                                [(p.x, p.y) for p in msg.polygon.points]),
                                 10, callback_group=group)
        log.info(f'줄 지도 지우기: {g("lane_clear_service")}, 새 지도 한도 {config.costmap_timeout_s:g} s, '
                 f'든 외곽 {size[0]:.2f} x {size[1]:.2f} m(+여유 {config.footprint_padding_m:g}), '
                 f'외곽 한도 {config.footprint_timeout_s:g} s')
        return guard

    def _clear_costmap(self, client, timeout_s: float) -> str:
        """local costmap 전체 지우기 서비스를 부르고 응답까지 기다린다(order 실행 스레드). 성공 '', 실패 설명."""
        if not client.wait_for_service(timeout_sec=1.0):
            return f'서비스 {client.srv_name} 없음'

        future = client.call_async(ClearEntireCostmap.Request())
        why = wait_future_on(future, timeout_s, self._wait_clock)
        if why == STALLED:
            return f'{client.srv_name} 응답 없음({stall_text(self._wait_clock)})'
        if why != DONE:
            return f'{client.srv_name} 응답 없음({timeout_s:g} s)'
        if future.exception() is not None:
            return f'{client.srv_name} 오류 {future.exception()!r}'
        return ''

    def _make_route_exporter(self, g) -> RouteExporter | None:
        """주문 길 내보내기(#721). 꺼져 있으면 None(시작할 때 한 줄로 남김). 토픽이 틀리면 ValueError."""
        log = self.get_logger()
        if not bool(g('order_route_enabled')):
            log.info('주문 길 내보내기 안 함: order_route_enabled false')
            return None
        topic = route_topic(g('order_route_topic'), g('serial_number'))

        def order_info() -> tuple[str, int]:
            """지금 orderId·orderUpdateId(주행 중에만 불림, 그때는 연결부 중심이 이미 있음)."""
            snap = self._core.runner.snapshot()
            return snap['orderId'], snap['orderUpdateId']

        exporter = RouteExporter(self._route_publish, topic, g('manufacturer'), g('serial_number'), self._map_id,
                                 order_info, warn=log.warn, info=log.info)
        log.info(f'주문 길 내보내기: {topic} (QoS 0, retained, mapId {self._map_id})')
        return exporter

    def _log_drop_zone(self, zone, drive_in: bool) -> None:
        """바닥 구역 검사를 하는지 시작할 때 한 줄로 남긴다(검사하지 않는 것이 조용히 지나가지 않게)."""
        log = self.get_logger()
        if zone is None:
            log.warning('바닥 구역 검사 안 함: 설정에 drop_zone 없음(내려놓은 파레트가 구역 안인지 보지 않음)')
        elif not drive_in:
            log.warning(f'바닥 구역 검사 안 함: 칸까지 들어가 내려놓기가 꺼져 있음(drive_mode graph·dock_mode nav2일 때만), '
                        f'설정의 구역 자리 {list(zone.nodes)}')
        else:
            log.info(f'바닥 구역 검사: 자리 {list(zone.nodes)}, 판정 {zone.require}, 파레트 {zone.pallet_size} m, '
                     f'구역 {zone.polygon}')

    def _make_zone_lock(self, g, zone_of_node: dict, group):
        """zone_lock_enabled면 E ZoneLock 클라이언트(갱신 스레드 시작), 아니면 언제나 허락하는 NoZoneLock."""
        if not g('zone_lock_enabled'):
            return NoZoneLock()
        if not zone_of_node:
            raise ValueError('zone_lock_enabled인데 설정 파일 zone_lock.zones 표가 비었음(§6.3)')

        timing = ZoneLockTiming(float(g('zone_lock_retry_interval_s')), float(g('zone_lock_max_wait_s')),
                                float(g('zone_lock_renew_margin_s')), float(g('zone_lock_renew_check_s')))
        call = RosZoneLockCall(self, g('zone_lock_service'), wait_s=self._nav_wait,
                               timeout_s=float(g('zone_lock_call_timeout_s')), callback_group=group)
        client = ZoneLockClient(call, lambda: self.get_clock().now().nanoseconds, zone_of_node,
                                g('serial_number'), timing, log=self._zone_log, on_change=self._zone_errors_changed)
        client.start()
        self.get_logger().info(f'교대 구역 잠금 켜짐: {g("zone_lock_service")}, 구역 node {zone_of_node}')
        return client

    def _zone_errors_changed(self) -> None:
        """갱신 실패 경고가 생기거나 지워짐: state를 바로 보낸다(갱신 스레드에서, 연결부가 아직 없으면 주기 state에 맡김)."""
        core = getattr(self, '_core', None)
        if core is not None:
            core.publish_state()

    def _zone_log(self, level: str, text: str) -> None:
        """교대 구역 잠금 클라이언트의 기록을 노드 로거로 남긴다.

        rclpy는 같은 호출 자리에서 심각도가 바뀌면 ValueError를 내므로(#509 들기 노드, #524 r1) 심각도마다 줄을 나눈다.
        """
        if level == 'info':
            self.get_logger().info(text)
        elif level == 'warn':
            self.get_logger().warn(text)
        else:
            self.get_logger().error(text)

    # ── MQTT ──────────────────────────────────────────────────────────
    def _on_mqtt_connect(self, client, _userdata, _flags, rc):
        """연결되면 order를 구독하고 ONLINE을 알린다."""
        if rc != 0:
            self.get_logger().error(f'MQTT 연결 실패 rc={rc}')
            return
        client.subscribe([(self._core.topics.topic('order'), 0), (self._core.topics.topic('instantActions'), 0)])
        self._core.publish_connection('ONLINE')
        self._core.publish_state()
        if self._route_exporter is not None:          # 옛 실행이 남긴 retained 길 치우기(이번 실행에서 길을 보내기 전만)
            self._route_exporter.clear_if_idle()

    def _on_mqtt_message(self, _client, _userdata, msg) -> None:
        """받은 MQTT 메시지를 토픽에 따라 order·instantActions로 나눈다(paho 수신 스레드, 오래 막지 않음)."""
        if not self._core.on_mqtt_message(msg.topic, msg.payload):
            self.get_logger().warn(f'모르는 MQTT 토픽 {msg.topic}')

    def _mqtt_publish(self, topic: str, payload: str, qos: int, retain: bool) -> None:
        """MQTT 발행(연결 전이면 paho가 버린다: 기록만)."""
        info = self._mqtt.publish(topic, payload, qos=qos, retain=retain)
        if info.rc != mqtt.MQTT_ERR_SUCCESS:
            self.get_logger().debug(f'MQTT 발행 못 함 rc={info.rc} {topic}')

    def _route_publish(self, topic: str, payload: str, qos: int, retain: bool) -> None:
        """주문 길 발행(#721). 못 보내면 예외(RouteExporter가 경고로 남기고 주행은 계속)."""
        info = self._mqtt.publish(topic, payload, qos=qos, retain=retain)
        if info.rc != mqtt.MQTT_ERR_SUCCESS:
            raise ConnectionError(f'MQTT 발행 못 함 rc={info.rc}({mqtt.error_string(info.rc)})')

    def shutdown_connection(self) -> None:
        """정상 종료: 주문 길 retained를 지우고 OFFLINE을 보내고 끊는다(마지막 메시지는 안 나감). 잠금 갱신도 멈춘다."""
        close = getattr(self._zone_lock, 'close', None)
        if close is not None:
            close()
        # 주문 길 지우기를 OFFLINE보다 먼저 낸다(같은 연결로 차례대로 나가므로 OFFLINE을 기다리면 이것도 나감)
        if self._route_exporter is not None:
            self._route_exporter.clear()
        try:
            info = self._mqtt.publish(self._core.topics.topic('connection'),
                                      self._core.connection_payload('OFFLINE'), qos=1, retain=True)
            info.wait_for_publish(timeout=2.0)
        except (RuntimeError, ValueError) as exc:
            self.get_logger().warn(f'OFFLINE 보내기 실패: {exc}')
        self._mqtt.disconnect()
        self._mqtt.loop_stop()

    def _on_clear_under_pallet(self, _request, response):
        """사용자 확인 서비스: 로봇이 파레트 밑에서 나온 것을 사람이 확인한 뒤 부른다(BA-05)."""
        response.success, response.message = self._core.clear_under_pallet()
        self.get_logger().warn(f'clear_under_pallet: {response.message}')
        return response

    # ── 다른 노드 값 ───────────────────────────────────────────────────
    def _on_battery(self, msg: BatteryState) -> None:
        """잔량·충전 기억, 충전 여부가 바뀌면 state(VDA 사건)."""
        new = vm.power_supply(msg.percentage, msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING)
        known = math.isfinite(msg.percentage)
        with self._lock:
            changed = new['charging'] != self._power['charging']
            self._power = new
            self._battery_percent = new['stateOfCharge'] if known else None
        if changed:
            self._core.publish_state()

    def _on_load(self, msg: String) -> None:
        """붙은 파레트만 loads에(D6). 바뀌면 state(VDA 사건)."""
        try:
            data = json.loads(msg.data)
            loads = [{'loadId': str(data['pallet_id'])}] if data.get('attached') else []
        except (ValueError, KeyError, TypeError, AttributeError) as exc:
            self.get_logger().error(f'lift/load_state 해석 실패: {exc}: {msg.data!r}')
            with self._lock:
                self._load_attached = None        # 붙음 여부 모름(#551: 들기 실패 때 움직이지 않는 쪽)
            return
        attached = data.get('attached')
        with self._lock:
            changed = loads != self._loads
            self._loads = loads
            self._load_attached = attached if isinstance(attached, bool) else None
        if changed:
            self._core.publish_state()

    def _get_attached(self) -> bool | None:
        """도킹 쪽이 읽는 들기 노드 붙음 상태(True·False, 모르면 None, #551)."""
        with self._lock:
            return self._load_attached

    def _on_pose(self, msg: PoseWithCovarianceStamped) -> None:
        """지도 위치(amcl) → mobileRobotPosition. 그래프 주행이면 spin 전 기다림에도 stamp와 함께 넘긴다(#612)."""
        pos, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._position = vm.mobile_robot_position(pos.x, pos.y, yaw, self._map_id, True)

        if self._settler is not None:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self._settler.on_pose(stamp, (pos.x, pos.y, math.atan2(math.sin(yaw), math.cos(yaw))))

    def _on_odom(self, msg: Odometry) -> None:
        """odom 속도 → spin 전 멈춤 판정(#612, 그래프 주행일 때만 구독)."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        twist = msg.twist.twist
        self._settler.on_odom(stamp, math.hypot(twist.linear.x, twist.linear.y), twist.angular.z)

    def _request_amcl_update(self, client) -> str:
        """AMCL nomotion 갱신 요청(응답은 기다리지 않음, 새 위치가 오는 것으로 확인). 서비스가 없으면 설명."""
        if not client.wait_for_service(timeout_sec=1.0):
            return f'서비스 {client.srv_name} 없음'

        future = client.call_async(Empty.Request())
        future.add_done_callback(lambda f: f.exception() and self.get_logger().error(
            f'AMCL 갱신 요청 오류: {f.exception()!r}'))
        return ''

    def _get_loads(self):
        """loads 사본."""
        with self._lock:
            return list(self._loads)

    def _get_power(self):
        """powerSupply 사본."""
        with self._lock:
            return dict(self._power)

    def _get_battery_percent(self) -> float | None:
        """배터리 검사용 잔량 %(battery_state를 못 받았거나 NaN이면 None)."""
        with self._lock:
            return self._battery_percent

    def _get_pose(self):
        """그래프 주행용 AMCL (x, y, yaw). 모르면 None."""
        with self._lock:
            pos = self._position
            return None if pos is None else (pos['x'], pos['y'], pos['theta'])

    def _get_position(self):
        """mobileRobotPosition 사본(모르면 None)."""
        with self._lock:
            return dict(self._position) if self._position else None

    # ── 주행·동작(실행 스레드에서 불림) ──────────────────────────────────
    def _navigate(self, node_id: str, target: NavTarget) -> Outcome:
        """Nav2 NavigateToPose 하나를 끝까지 기다린다. 정밀 도착 node면 behavior_tree에 정밀 BT를 넣는다(B-16)."""
        if not self._nav.wait_for_server(timeout_sec=self._nav_wait):
            return Outcome(False, f'Nav2 서버 없음({self._nav_wait} s)')
        bt = self._precise.behavior_tree_for(node_id)
        # 실패 설명 끝에 붙임: 정밀 BT 목표의 실패인지 state errors에서 알 수 있게(기본 BT로 다시 가지 않음)
        why_bt = f' (정밀 도착 BT {bt})' if bt else ''

        # 1) 목표
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self._nav_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = target.x, target.y
        goal.pose.pose.orientation.z = math.sin(target.theta / 2.0)
        goal.pose.pose.orientation.w = math.cos(target.theta / 2.0)
        goal.behavior_tree = bt                  # '' = Nav2 기본 BT
        if bt:
            self.get_logger().info(f'{node_id}: 정밀 도착 BT로 navigate_to_pose {bt}')

        # 2) 보내고 받아들여졌는지(취소가 이미 왔으면 보내지 않음)
        if self._core.runner.cancel_requested:
            return Outcome(False, 'cancelOrder: 주행 시작 안 함')
        send = self._nav.send_goal_async(goal)
        if not wait_future(send, self._nav_wait) or send.result() is None:
            return Outcome(False, 'Nav2 목표 전송 응답 없음' + why_bt)
        handle = send.result()
        if not handle.accepted:
            return Outcome(False, 'Nav2가 목표를 거부' + why_bt)

        # 3) 목표를 기억한 뒤 취소 여부를 다시 본다: 취소가 목표 기억 전에 왔으면 여기서 취소(놓치지 않게)
        with self._nav_lock:
            self._nav_handle = handle
        if self._core.runner.cancel_requested:
            handle.cancel_goal_async()

        # 4) 결과(한도를 넘거나 시계가 멈추면 취소). 한도는 self._wait_clock 초(시뮬이면 시뮬 초, #710)
        try:
            result = handle.get_result_async()
            why = wait_future_on(result, self._nav_timeout, self._wait_clock)
            if why == STALLED:
                handle.cancel_goal_async()
                return Outcome(False, f'Nav2 {stall_text(self._wait_clock)}, 취소 요청' + why_bt)
            if why != DONE:
                handle.cancel_goal_async()
                return Outcome(False, f'Nav2 시간 초과({self._nav_timeout} s), 취소 요청' + why_bt)
        finally:
            with self._nav_lock:
                self._nav_handle = None
        status = result.result().status
        if status == GoalStatus.STATUS_CANCELED:
            return Outcome(False, 'Nav2 목표 취소됨')
        if status != GoalStatus.STATUS_SUCCEEDED:
            # Jazzy bt_navigator는 behavior_tree 파일을 못 읽으면 목표를 중단(ABORTED)한다: 정밀 도착 실패와 같이 보고
            res = result.result().result
            code = getattr(res, 'error_code', 0)
            msg = getattr(res, 'error_msg', '')
            return Outcome(False, f'Nav2 상태 {status}, error_code={code} {msg}'.rstrip() + why_bt)
        return Outcome(True, f'{node_id} 도착')

    def _cancel_navigation(self) -> None:
        """cancelOrder: 달리는 Nav2 목표가 있으면 취소를 요청한다(결과는 _navigate가 받음, 기다리지 않음)."""
        with self._nav_lock:
            handle = self._nav_handle
        if handle is not None:
            handle.cancel_goal_async()
            self.get_logger().info('cancelOrder: Nav2 목표 취소 요청')
        if self._motion is not None:
            self._motion.cancel()                 # 그래프 주행의 backup·drive_on_heading·spin(#582)

    def _run_action(self, service: str, action_type: str, params: dict) -> Outcome:
        """동작 서비스(Trigger) 하나를 부른다. loadId는 서비스 이름으로 이미 반영됐고 나머지 매개변수는 기록만."""
        with self._clients_lock:
            client = self._action_services.get(service)
            if client is None:
                client = self.create_client(Trigger, service, callback_group=self._client_group)
                self._action_services[service] = client
        if not client.wait_for_service(timeout_sec=self._nav_wait):
            return Outcome(False, f'서비스 {service} 없음')

        # 응답 한도는 self._wait_clock 초(#710): 들기 노드도 시뮬 시간으로 기다리므로 같은 시계
        future = client.call_async(Trigger.Request())
        why = wait_future_on(future, self._action_timeout, self._wait_clock)
        if why == STALLED:
            return Outcome(False, f'{service} 응답 없음({stall_text(self._wait_clock)})')
        if why != DONE or future.result() is None:
            return Outcome(False, f'{service} 응답 없음({self._action_timeout} s)')
        res = future.result()
        unused = {k: v for k, v in params.items() if k != 'loadId'}     # loadId는 서비스 이름에 이미 씀
        if unused:
            self.get_logger().info(f'{action_type} 매개변수(쓰지 않음): {unused}')
        return Outcome(bool(res.success), res.message)


def _stamp_s(stamp) -> float:
    """builtin_interfaces/Time → 초."""
    return stamp.sec + stamp.nanosec * 1e-9


def main():
    """연결부 노드 실행."""
    rclpy.init()
    node = VdaConnectorNode()
    # 한 스레드 실행기: 여러 스레드 실행기는 /clock·odom처럼 자주 오는 입력만으로 코어 하나 가까이 써서 바꿈(#666·#671).
    # 전제: 실행기 콜백(구독·타이머·서비스·액션 응답) 안에서는 기다리지 않는다. 주행·동작·영역 잠금의 기다림은
    # 모두 실행기 밖 스레드(order·instant action·잠금 갱신 스레드)에서 Event로 하고, 콜백은 결과만 넘긴다.
    # 콜백 안에 기다림(wait_future·sleep·잠금 대기 등)을 넣으면 그 결과를 줄 콜백이 돌지 못해 멈춘다.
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
        node.shutdown_connection()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
