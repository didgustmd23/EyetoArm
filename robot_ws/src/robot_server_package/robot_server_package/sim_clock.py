"""#749: 목표 사이에도 도는 SIM 시계(C 실행 관리자의 놓을 상자 표 오래됨·교대 구역 임대 갱신용).

왜 따로 두나:
- 팔 노드 `c_sort_gazebo_arm`(use_sim_time)은 실행기에 들어 있지 않고, 목표를 실행하는 동안 `GazeboSortExecutor`가
  `rclpy.spin_once`로만 돌린다. 그래서 목표와 목표 사이에는 `/clock`을 받지 못해 그 노드의 시계가 멈춘다
  (12-12 임대 갱신 조사). 이 시계로 임대 갱신을 판단하면 팔이 쉬는 동안 갱신이 빠진다.
- 팔 노드를 C 실행 관리자의 실행기에 더하면 목표 스레드의 `spin_once`와 한 노드를 두 실행기가 쥐게 되므로 쓰지 않는다.
- C 실행 관리자 노드(`c_sort_goal_receiver`)를 use_sim_time으로 바꾸면 그 노드의 타이머(벨트 공급·시작 확인 등)가 모두
  SIM 시간으로 바뀌므로 쓰지 않는다. 그 노드 실행기에 `/clock` 구독을 더하는 방법도, 목표·STOP·GET_RUN이 실행기
  스레드를 다 쥐면 `/clock`이 밀리고 높은 주기의 `/clock`이 실행기 일을 늘리므로 쓰지 않는다.
- 그래서 `RosArmZoneLockCall`과 같은 방식으로, use_sim_time을 켠 전용 노드를 전용 실행기(별도 스레드)로 늘 돌린다.
  시각은 rclpy 시간 원본(`/clock` 구독)이 정하므로 팔 노드와 같은 `/clock`을 따른다.

시계를 아직 모를 때: `/clock`을 한 번도 받지 못했으면 `now_ns()`는 0이다(rclpy ROS 시간 규칙). 부르는 쪽은 0 이하를
「시각 모름」으로 다룬다(놓을 상자 표는 오래됨, 교대 구역 임대는 갱신).

#752b `/clock` 하나로 받기(`share_clock=True`, 기본은 꺼짐):
- 기본은 이 노드와 팔 노드가 각각 use_sim_time으로 `/clock`을 구독한다. 팔 노드는 목표 중에만 돌지만 구독이 있는 동안
  DDS는 메시지를 계속 그 노드 쪽으로 보낸다.
- 켜면 이 노드를 use_sim_time 없이 만들고, rclpy 공개 API `TimeSource`를 이 노드에 붙여 `/clock`을 한 번만 구독한다.
  `attach_clock`으로 붙인 시계(이 노드 시계, 팔 노드 시계)는 모두 그 구독이 받은 시각으로 맞춰진다.
- 팔 노드는 use_sim_time 없이 만들고 `attach_clock(arm_node.get_clock())`으로 붙인다. 팔 노드 시계가 목표 사이에도
  흐르게 되는 점만 다르다(예전에는 목표 첫 `spin_once` 전까지 마지막 시각에 멈춰 있었음).
- 붙인 노드의 `use_sim_time` 매개변수는 False로 보인다. 그 매개변수를 실행 중에 True로 바꾸면 그 노드가 `/clock`을
  따로 구독한다(이 모드의 뜻이 깨지므로 하지 않는다).
"""
from __future__ import annotations

import threading

SIM_CLOCK_NODE = "c_sort_sim_clock"


class SimClock:
    """use_sim_time 전용 노드와 전용 실행기 스레드로 늘 도는 SIM 시계."""

    def __init__(self, node_name: str = SIM_CLOCK_NODE, share_clock: bool = False):
        """노드를 만들고 실행기 스레드를 띄운다(rclpy.init 뒤에 부른다).

        share_clock: True면 `/clock` 구독을 공개 `TimeSource` 하나로 두고 다른 노드 시계를 `attach_clock`으로 붙인다(#752b).
        """
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.parameter import Parameter
        from rclpy.time_source import TimeSource

        self._time_source = None
        if share_clock:
            # 노드 자체 시간 원본은 끈 채로 두고, 따로 만든 공개 시간 원본이 /clock 하나를 구독해 붙인 시계를 모두 맞춘다
            self._node = rclpy.create_node(node_name, parameter_overrides=[Parameter("use_sim_time", value=False)])
            self._time_source = TimeSource(node=self._node)
            self._time_source.ros_time_is_active = True
            self._time_source.attach_clock(self._node.get_clock())
        else:
            self._node = rclpy.create_node(node_name, parameter_overrides=[Parameter("use_sim_time", value=True)])

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._spin_loop, name="sim_clock_spin", daemon=True)
        self._thread.start()

    def _spin_loop(self) -> None:
        """전용 실행기를 돌린다(닫힐 때까지). 맥락 종료는 정상 끝, 그 밖의 예외는 남긴다(시계가 멈추므로)."""
        from rclpy.executors import ExternalShutdownException

        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass
        except Exception as exc:                  # noqa: BLE001  스레드 최상단: 남기지 않으면 시계가 조용히 멈춤
            self._node.get_logger().error(f"SIM clock spin stopped: {type(exc).__name__}: {exc}")

    def now_ns(self) -> int:
        """마지막으로 받은 `/clock` 시각(ns). 아직 못 받았으면 0(시각 모름)."""
        return self._node.get_clock().now().nanoseconds

    @property
    def shares_clock(self) -> bool:
        """`/clock`을 공개 시간 원본 하나로 받아 다른 노드 시계에 나눠 주는 모드인가(#752b)."""
        return self._time_source is not None

    def attach_clock(self, clock) -> None:
        """다른 노드의 ROS 시계를 이 SIM 시계의 `/clock` 구독에 붙인다(`share_clock=True`일 때만).

        붙인 시계는 이 노드가 받은 `/clock` 시각을 그대로 돌려준다. 그 노드는 use_sim_time 없이 만들어야 한다
        (켜 두면 그 노드도 `/clock`을 따로 구독해 구독이 하나로 줄지 않는다).
        """
        if self._time_source is None:
            raise RuntimeError("SimClock.attach_clock needs share_clock=True")
        self._time_source.attach_clock(clock)

    def close(self) -> None:
        """전용 실행기와 노드를 닫는다(공개 시간 원본이 있으면 그 /clock 구독도 먼저 푼다)."""
        self._executor.shutdown(timeout_sec=1.0)
        self._thread.join(timeout=2.0)

        if self._time_source is not None:
            self._time_source.detach_node()
            self._time_source = None

        self._node.destroy_node()


__all__ = ["SIM_CLOCK_NODE", "SimClock"]
