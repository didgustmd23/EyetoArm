"""#693(A 결정 2026-12-10): 조망 카메라 시야 안에서 만들고, 시야 밖 나감 선에서 세고 지운다.

- 생성 자리 y −0.50, 나감 선 y 0.95(조망 카메라 시야 계산, _workspace/690_report.md 4.1).
- 지우는 조건: 벨트 폭 안 + 벨트 윗면 높이 + 나감 선 지남. 든 부품·벨트 밖 부품은 지우지 않는다.
- 너트는 기존 너트 도착 길(take_nut_arrivals)로 한 번만 알리고, 볼트는 종류별 놓침으로 센다.
Gazebo 전송 모듈(gz.transport13)이 없으면 건너뛴다.
"""
from __future__ import annotations

import logging
from types import SimpleNamespace

import pytest

pytest.importorskip("gz.transport13")

from robot_server_package import gazebo_part_feeder as F  # noqa: E402
from robot_server_package.bin_layout import load_layout  # noqa: E402
from pathlib import Path  # noqa: E402

ON_BELT_Z = 0.105


def exit_feeder(monkeypatch, snapshot, spawned, remove_ok=True, bin_layout=None):
    """Gazebo 없는 공급기: 부품 자세는 snapshot(바꿀 수 있는 dict), 지우기 결과는 remove_ok[0]."""
    feeder = object.__new__(F.GazeboPartFeeder)
    if bin_layout is not None:
        feeder.clear_regions = F.clear_regions(bin_layout)
    feeder.run = "r"
    feeder.inlet = SimpleNamespace(snapshot_stamped=lambda: (dict(snapshot), 4_000_000_000), lock=F.Lock(),
                                   parts=snapshot)
    feeder.bin_entered, feeder.spawned = {}, dict(spawned)
    feeder.nut_counted, feeder.nut_arrivals = set(), []
    feeder.exited, feeder.missed_bolts = set(), {m: 0 for m in F.BOLT_MODELS}
    feeder.removed = []
    feeder.previous = None
    state = remove_ok if isinstance(remove_ok, list) else [remove_ok]

    def remove(name):
        """지우기 대역: 성공하면 위치도 버린다(_remove와 같게)."""
        feeder.removed.append(name)
        if state[0]:
            snapshot.pop(name, None)
        return state[0]
    feeder._remove = remove
    monkeypatch.setattr(F.time, "monotonic", lambda: 100.0)
    return feeder


@pytest.fixture
def logs():
    """공급기 로거가 받은 (수준, 문장) 목록. ROS pytest 플러그인이 상위 전달을 꺼 caplog를 쓰지 않는다."""
    seen = []
    handler = logging.Handler(logging.INFO)
    handler.emit = lambda record: seen.append((record.levelno, record.getMessage()))
    old_level = F.LOG.level
    F.LOG.setLevel(logging.INFO)
    F.LOG.addHandler(handler)
    yield seen
    F.LOG.removeHandler(handler)
    F.LOG.setLevel(old_level)


def test_spawn_point_is_inside_overview_camera_view():
    """생성 자리는 조망 카메라가 벨트 폭 전체를 보는 구간(y −0.515~0.82) 안, 나감 선은 시야(끝 0.915) 밖이다."""
    assert (F.X, F.Y) == (0.55, -0.50)
    assert -0.515 <= F.Y <= 0.82
    assert F.EXIT_Y_M == 0.95 and F.EXIT_Y_M > 0.915


@pytest.mark.parametrize("y, expected", [(0.94, False), (0.96, True), (2.5, True)])
def test_past_exit_needs_y_beyond_line(y, expected):
    """벨트 위 부품은 y가 나감 선(0.95)을 넘어야 나간 것이다."""
    assert F.GazeboPartFeeder._past_exit(0.55, y, ON_BELT_Z) is expected


@pytest.mark.parametrize("x, z", [(0.55, 0.20), (0.55, 0.14), (0.40, ON_BELT_Z), (0.70, ON_BELT_Z), (0.55, 0.005)])
def test_held_or_off_belt_parts_are_not_exited(x, z):
    """든 부품(벨트 위로 뜸)·벨트 폭 밖·바닥에 떨어진 부품은 y가 나감 선을 넘어도 나간 것이 아니다."""
    assert F.GazeboPartFeeder._past_exit(x, 1.5, z) is False


def test_bolt_past_exit_is_counted_as_missed_once_and_removed(monkeypatch, logs):
    """나감 선을 지난 볼트는 종류별 놓침으로 한 번 세고 경고 한 줄을 남긴 뒤 지운다."""
    snapshot = {"part_supply_r_0": (0.55, 1.0, 0.108), "part_supply_r_1": (0.56, 1.2, 0.108)}
    feeder = exit_feeder(monkeypatch, snapshot, {"part_supply_r_0": "bolt_m3x20", "part_supply_r_1": "bolt_m6x40"})

    feeder.tick(spawn_enabled=False)

    assert feeder.missed_bolts == {"bolt_m3x20": 1, "bolt_m6x40": 1}
    assert sorted(feeder.removed) == ["part_supply_r_0", "part_supply_r_1"]
    assert feeder.take_nut_arrivals() == []
    warnings = [m for level, m in logs if level == logging.WARNING]
    assert len(warnings) == 2 and "missed so far: bolt_m3x20 1, bolt_m6x40 1" in warnings[-1]


def test_nut_past_exit_goes_through_nut_arrival_path(monkeypatch):
    """나감 선을 지난 너트는 기존 너트 도착 길로 SIM 시각과 함께 한 번 알리고 지운다(놓침 아님)."""
    snapshot = {"part_supply_r_2": (0.55, 1.1, 0.1005)}
    feeder = exit_feeder(monkeypatch, snapshot, {"part_supply_r_2": "nut_m6"})

    feeder.tick(spawn_enabled=False)

    assert feeder.take_nut_arrivals() == [("part_supply_r_2", 4_000_000_000)]
    assert feeder.removed == ["part_supply_r_2"] and feeder.missed_bolts == {"bolt_m3x20": 0, "bolt_m6x40": 0}


def test_remove_failure_retries_without_counting_again(monkeypatch):
    """지우기가 실패하면 다음 판단에서 다시 지우되 다시 세지 않는다. 성공하면 끝난다."""
    ok = [False]
    snapshot = {"part_supply_r_0": (0.55, 1.0, 0.108), "part_supply_r_2": (0.55, 1.0, 0.1005)}
    feeder = exit_feeder(monkeypatch, snapshot, {"part_supply_r_0": "bolt_m3x20", "part_supply_r_2": "nut_m6"},
                         remove_ok=ok)

    feeder.tick(spawn_enabled=False)
    feeder.tick(spawn_enabled=False)
    assert feeder.missed_bolts["bolt_m3x20"] == 1 and len(feeder.take_nut_arrivals()) == 1
    assert len(feeder.removed) == 4

    ok[0] = True
    feeder.tick(spawn_enabled=False)
    feeder.tick(spawn_enabled=False)
    assert feeder.missed_bolts["bolt_m3x20"] == 1 and feeder.take_nut_arrivals() == []
    assert len(feeder.removed) == 6 and snapshot == {}


def test_remove_failure_is_logged_not_swallowed(monkeypatch, logs):
    """실제 _remove는 Gazebo가 지우기를 거부하면 경고를 남기고 False를 돌려준다."""
    feeder = object.__new__(F.GazeboPartFeeder)
    feeder.inlet = SimpleNamespace(lock=F.Lock(), parts={})
    monkeypatch.setattr(F, "gz", lambda *args: "data: false")

    assert feeder._remove("part_supply_r_0") is False
    assert any(level == logging.WARNING and "refused to remove" in m for level, m in logs)


def test_stale_pose_after_removal_is_not_counted_again(monkeypatch):
    """지운 뒤 늦게 온 자세 메시지로 부품이 다시 보여도 다시 세거나 지우지 않고 위치만 버린다."""
    snapshot = {"part_supply_r_0": (0.55, 1.0, 0.108)}
    feeder = exit_feeder(monkeypatch, snapshot, {"part_supply_r_0": "bolt_m3x20"})
    feeder.tick(spawn_enabled=False)

    snapshot["part_supply_r_0"] = (0.55, 1.01, 0.108)
    feeder.tick(spawn_enabled=False)

    assert feeder.missed_bolts["bolt_m3x20"] == 1 and feeder.removed == ["part_supply_r_0"] and snapshot == {}


def test_held_bolt_beyond_line_is_kept(monkeypatch):
    """팔이 든 볼트(z 0.20)는 나감 선 너머에 있어도 세지도 지우지도 않는다."""
    snapshot = {"part_supply_r_0": (0.55, 1.0, 0.20)}
    feeder = exit_feeder(monkeypatch, snapshot, {"part_supply_r_0": "bolt_m3x20"})

    feeder.tick(spawn_enabled=False)

    assert feeder.removed == [] and feeder.missed_bolts["bolt_m3x20"] == 0


def test_other_run_and_start_parts_are_ignored(monkeypatch):
    """이번 런이 만들지 않은 부품(시작 부품 part_00, 다른 런)은 나감 선을 지나도 건드리지 않는다."""
    snapshot = {"part_00": (0.55, 1.0, 0.108), "part_supply_old_3": (0.55, 1.0, 0.108)}
    feeder = exit_feeder(monkeypatch, snapshot, {})

    feeder.tick(spawn_enabled=False)

    assert feeder.removed == []


def test_nut_in_orange_bin_counted_once_by_bin_path_only(monkeypatch):
    """sort_cell 원판: 주황 상자(y 0.70, 바닥) 안 너트는 기존 상자 길로만 한 번 센다(나감 판정에 걸리지 않음)."""
    snapshot = {"part_supply_r_2": (0.55, 0.70, 0.01)}
    feeder = exit_feeder(monkeypatch, snapshot, {"part_supply_r_2": "nut_m6"})
    feeder.bin_entered = {"part_supply_r_2": (90.0, 1.0)}

    feeder.tick(spawn_enabled=False)

    assert feeder.take_nut_arrivals() == [("part_supply_r_2", 4_000_000_000)]
    assert feeder.exited == set() and feeder.removed == ["part_supply_r_2"]


def test_nut_on_belt_over_orange_bin_area_is_not_counted(monkeypatch):
    """창고 판: y 0.70 벨트 위(z 0.1005)를 지나는 너트는 상자 영역(z ≤ 0.075)이 아니라 세지 않는다."""
    snapshot = {"part_supply_r_2": (0.55, 0.70, 0.1005)}
    feeder = exit_feeder(monkeypatch, snapshot, {"part_supply_r_2": "nut_m6"})

    for _ in range(3):
        feeder.tick(spawn_enabled=False)

    assert feeder.take_nut_arrivals() == [] and feeder.removed == []


def test_nut_counted_by_exit_is_not_counted_again_by_bin(monkeypatch):
    """나감 선에서 센 너트가 지우기 실패로 남아 상자 영역에 떨어져도 다시 세지 않는다(같은 nut_counted)."""
    snapshot = {"part_supply_r_2": (0.55, 1.0, 0.1005)}
    feeder = exit_feeder(monkeypatch, snapshot, {"part_supply_r_2": "nut_m6"}, remove_ok=[False])
    feeder.tick(spawn_enabled=False)
    assert len(feeder.take_nut_arrivals()) == 1

    snapshot["part_supply_r_2"] = (0.55, 0.70, 0.01)
    feeder.bin_entered = {"part_supply_r_2": (90.0, 1.0)}
    feeder.tick(spawn_enabled=False)

    assert feeder.take_nut_arrivals() == []


def test_create_request_uses_new_spawn_point(monkeypatch):
    """실제 생성 요청이 새 생성 자리(x 0.55, y −0.50)를 싣는다."""
    calls = []
    feeder = object.__new__(F.GazeboPartFeeder)
    feeder.models, feeder.run, feeder.index, feeder.previous = Path("/m"), "r", 0, None
    feeder.interval, feeder.next_spawn, feeder.spawn_failures, feeder.spawned = 20.0, 0.0, 0, {}
    feeder.last_sim_s, feeder.waiting_for_clock = None, False
    feeder.bin_entered, feeder.exited, feeder.nut_counted, feeder.nut_arrivals = {}, set(), set(), []
    feeder.inlet = SimpleNamespace(snapshot_stamped=lambda: ({}, None), clear=lambda previous: True,
                                   sim_now_ns=lambda: 1_000_000_000)
    monkeypatch.setattr(F, "gz", lambda *args: calls.append(args) or "data: true")

    assert feeder.tick() is None

    request = calls[0][calls[0].index("--req") + 1]
    assert "x: 0.55 y: -0.5 " in request and feeder.previous == "part_supply_r_0"


def test_exit_removal_of_last_spawned_part_unblocks_supply(monkeypatch):
    """나감 선에서 지운 부품이 직전 부품이면 previous를 비워 투입구 판정이 막히지 않게 한다."""
    snapshot = {"part_supply_r_0": (0.55, 1.0, 0.108)}
    feeder = exit_feeder(monkeypatch, snapshot, {"part_supply_r_0": "bolt_m3x20"})
    feeder.previous = "part_supply_r_0"

    feeder.tick(spawn_enabled=False)

    assert feeder.previous is None


def test_unknown_model_past_exit_is_removed_with_warning_not_counted(monkeypatch, logs):
    """모델을 모르는 이번 런 부품은 세지 않고 지우며 경고를 남긴다."""
    snapshot = {"part_supply_r_0": (0.55, 1.0, 0.108)}
    feeder = exit_feeder(monkeypatch, snapshot, {})

    feeder.tick(spawn_enabled=False)

    assert feeder.removed == ["part_supply_r_0"] and feeder.take_nut_arrivals() == []
    assert feeder.missed_bolts == {"bolt_m3x20": 0, "bolt_m6x40": 0}
    assert any(level == logging.WARNING and "unknown model" in m for level, m in logs)


def test_pallet_bin_bolt_is_not_an_exit(monkeypatch):
    """파레트 판(바닥 z 0.10): 파레트 상자 안 볼트는 벨트 높이와 겹쳐도 나감이 아니라 상자 정리로 지운다."""
    layout = load_layout(Path(__file__).resolve().parents[4] / "config" / "robot" / "bin_layout_pallets.yaml")
    snapshot = {"part_supply_r_0": (0.085, 0.35, 0.105)}
    feeder = exit_feeder(monkeypatch, snapshot, {"part_supply_r_0": "bolt_m3x20"}, bin_layout=layout)
    feeder.bin_entered = {"part_supply_r_0": (90.0, F.BOLT_CLEAR_DELAY_S)}

    feeder.tick(spawn_enabled=False)

    assert feeder.removed == ["part_supply_r_0"] and feeder.exited == set()
    assert feeder.missed_bolts["bolt_m3x20"] == 0
