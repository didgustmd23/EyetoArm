"""BC-01의 경로 갱신과 삭제를 창고 지도에서 재생한다."""

from dataclasses import dataclass
from pathlib import Path

from PySide6.QtWidgets import QHBoxLayout, QVBoxLayout, QWidget

from eyetoarm.gui.map_view import StaticMap
from eyetoarm.gui.widgets import label, pill

Point = tuple[float, float]


@dataclass(frozen=True)
class DemoPath:
    goal_id: str
    stamp: int
    points: tuple[Point, ...]


@dataclass
class DemoRouteState:
    goal_id: str = ""
    path: DemoPath | None = None

    def start_goal(self, goal_id: str) -> None:
        self.goal_id = goal_id
        self.path = None

    def accept_path(self, path: DemoPath) -> bool:
        if path.goal_id != self.goal_id or (self.path and path.stamp <= self.path.stamp):
            return False
        self.path = path
        return True

    def finish_goal(self, goal_id: str) -> bool:
        if goal_id != self.goal_id:
            return False
        self.goal_id = ""
        self.path = None
        return True


# 창고 후보 지도의 북쪽 통로를 따라 그리는 예제 좌표(m).
FIRST = DemoPath("A", 10, ((-6.225, 2.8), (-4.0, 2.8), (-0.60, 2.8)))
REPLAN = DemoPath("A", 20, ((-5.8, 2.8), (-4.0, 2.95), (-0.60, 2.8)))
NEXT_GOAL = DemoPath("B", 30, ((-4.0, 2.8), (-0.60, 2.8), (-0.60, 3.8), (0.16, 3.8)))


class RouteDemo(QWidget):
    """버튼을 누를 때마다 한 사건을 재생해 지도 갱신 결과를 보여준다."""

    def __init__(self, map_path: Path) -> None:
        super().__init__()
        self.state = DemoRouteState()
        self.map = StaticMap(map_path)
        self.status = label("", "Caption", wrap=True)
        self.advance = pill("다음 사건", "small")
        reset = pill("처음부터", "small")
        actions = QHBoxLayout()
        actions.addWidget(self.advance)
        actions.addWidget(reset)
        actions.addStretch(1)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(actions)
        layout.addWidget(self.status)
        layout.addWidget(self.map, 1)
        self.steps = (
            self._first_path, self._replan, self._late_path,
            self._new_goal, self._old_goal_ended, self._finish,
        )
        self.advance.clicked.connect(self._advance)
        reset.clicked.connect(self._reset)
        self._reset()

    def _reset(self) -> None:
        self.state.start_goal("")
        self.step = 0
        self.status.setText("다음 사건을 눌러 모의 주행을 시작하세요.")
        self.advance.setEnabled(True)
        self.map.set_path(())

    def _advance(self) -> None:
        message = self.steps[self.step]()
        self.step += 1
        self.advance.setEnabled(self.step < len(self.steps))
        path = self.state.path
        current = f"표시 중 · 목표 {path.goal_id} · 예제 stamp {path.stamp}" if path else "표시 중인 경로 없음"
        self.status.setText(f"{message}  |  {current}")
        self.map.set_path(path.points if path else ())

    def _first_path(self) -> str:
        self.state.start_goal("A")
        self.state.accept_path(FIRST)
        return "목표 A의 첫 계획 수신"

    def _replan(self) -> str:
        self.state.accept_path(REPLAN)
        return "목표 A의 새 계획 수신"

    def _late_path(self) -> str:
        self.state.accept_path(FIRST)
        return "목표 A의 이전 계획이 늦게 도착"

    def _new_goal(self) -> str:
        self.state.start_goal("B")
        self.state.accept_path(NEXT_GOAL)
        return "목표 B의 계획 수신"

    def _old_goal_ended(self) -> str:
        self.state.finish_goal("A")
        return "이전 목표 A 취소(CANCELED)"

    def _finish(self) -> str:
        self.state.finish_goal("B")
        return "현재 목표 B 도착(SUCCEEDED)"
