"""#656: 시작 부품이 없는 월드에서도 공급기가 첫 부품을 낸다.

- 「자세 메시지를 아직 못 받음·2 s 넘게 끊김」은 지금처럼 False.
- 「메시지는 오는데 부품이 없음」은 투입구가 빈 것으로 보고 True.
- 부품 위치·그 시각(stamp_ns)은 부품이 실린 메시지에서만 바뀐다.
Gazebo 전송 모듈(gz.transport13)이 없으면 건너뛴다.
"""
from __future__ import annotations

import pytest

pytest.importorskip("gz.transport13")

from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402

from robot_server_package import gazebo_part_feeder as F  # noqa: E402


def bare_inlet():
    """Gazebo 구독 없는 투입구 감시기(필드만 생성자와 같게)."""
    inlet = object.__new__(F.InletMonitor)
    inlet.parts, inlet.lock = {}, F.Lock()
    inlet.received, inlet.stamp_ns = None, None
    return inlet


def poses(parts=(), others=("conveyor", "pallet_p1"), sec=5, nsec=0):
    """자세 메시지: 부품 (이름, x, y, z)와 부품이 아닌 모형(벨트 등)을 싣는다."""
    msg = Pose_V()
    msg.header.stamp.sec, msg.header.stamp.nsec = sec, nsec
    for name in others:
        p = msg.pose.add()
        p.name = name
    for name, x, y, z in parts:
        p = msg.pose.add()
        p.name = name
        p.position.x, p.position.y, p.position.z = x, y, z
    return msg


def at(monkeypatch, t):
    """공급기가 읽는 단조 시계를 t 초로 고정."""
    monkeypatch.setattr(F.time, "monotonic", lambda: t)


def test_only_partless_messages_means_clear(monkeypatch):
    """부품 없는 메시지만 받았으면 투입구가 빈 것으로 보고 True(창고 월드 첫 부품)."""
    inlet = bare_inlet()
    at(monkeypatch, 100.0)
    inlet.on_poses(poses())

    assert inlet.clear(None) is True


def test_no_message_yet_is_not_clear(monkeypatch):
    """자세 메시지를 한 번도 못 받았으면 False."""
    at(monkeypatch, 100.0)

    assert bare_inlet().clear(None) is False


def test_messages_stopped_over_2s_is_not_clear(monkeypatch):
    """부품 없는 메시지를 받았더라도 2 s 넘게 끊기면 False."""
    inlet = bare_inlet()
    at(monkeypatch, 100.0)
    inlet.on_poses(poses())

    at(monkeypatch, 102.5)
    assert inlet.clear(None) is False


def test_part_at_inlet_is_not_clear(monkeypatch):
    """투입구(X, Y) 위에 부품이 있으면 False."""
    inlet = bare_inlet()
    at(monkeypatch, 100.0)
    inlet.on_poses(poses([("part_supply_r_0", F.X, F.Y, 0.108)]))

    assert inlet.clear(None) is False


def test_partless_message_keeps_part_positions_and_stamp(monkeypatch):
    """부품 없는 메시지는 받은 시각만 바꾸고, 남은 부품 위치와 stamp_ns(위치가 온 메시지 시각)는 그대로 둔다."""
    inlet = bare_inlet()
    at(monkeypatch, 100.0)
    inlet.on_poses(poses([("part_00", 0.55, 0.30, 0.10)], sec=5))

    at(monkeypatch, 101.0)
    inlet.on_poses(poses(sec=6))

    assert inlet.received == 101.0
    assert inlet.snapshot_stamped() == ({"part_00": (0.55, 0.30, 0.10)}, 5_000_000_000)


def test_previous_part_not_seen_yet_is_not_clear(monkeypatch):
    """직전에 만든 부품이 아직 메시지에 안 보이면 부품 없는 메시지가 와도 False(기존 판정 그대로)."""
    inlet = bare_inlet()
    at(monkeypatch, 100.0)
    inlet.on_poses(poses())

    assert inlet.clear("part_supply_r_0") is False
