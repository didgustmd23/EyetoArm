"""보낸 서비스 요청 기억과 시간 초과 (이슈 #264). ROS 의존 없음.

rclpy의 call_async는 응답이 오지 않으면(상대가 다시 켜짐 등) 콜백을 부르지 않는다. 그래서
노드는 요청마다 번호를 받아 두고, 시간 안에 응답이 없으면 그 요청을 잃은 것으로 처리한다.
늦게 온 옛 응답(이미 시간 초과로 처리한 것)은 finish()가 found=False를 돌려주므로 버린다
— 새 요청의 결과를 옛 값이 덮지 않게.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any, Callable


@dataclass
class _Call:
    name: str
    sent_s: float
    payload: Any
    timeout_s: float


class Calls:
    def __init__(self, timeout_s: float, clock: Callable[[], float] = time.monotonic) -> None:
        self.timeout_s = timeout_s
        self._clock = clock
        self._calls: dict[int, _Call] = {}
        self._seq = 0

    def start(self, name: str, payload: Any = None, timeout_s: float | None = None) -> int:
        """timeout_s를 주면 이 요청만 그 시간을 기다린다(팔을 움직이는 복구처럼 오래 걸리는 것, EF-09)."""
        self._seq += 1
        self._calls[self._seq] = _Call(name, self._clock(), payload,
                                       self.timeout_s if timeout_s is None else timeout_s)
        return self._seq

    def finish(self, token: int) -> tuple[bool, Any]:
        """응답이 옴. (아직 기다리던 요청인지, 보낼 때 넣은 payload)."""
        call = self._calls.pop(token, None)
        return (call is not None, call.payload if call is not None else None)

    def busy(self, name: str) -> bool:
        """그 이름의 요청이 아직 시간 안에 기다리는 중인지."""
        now = self._clock()
        return any(c.name == name and now - c.sent_s <= c.timeout_s
                   for c in self._calls.values())

    def expired(self) -> list[tuple[str, Any]]:
        """시간이 지난 요청을 꺼낸다(이름, payload). 꺼낸 것은 다시 나오지 않는다."""
        now = self._clock()
        gone = [t for t, c in self._calls.items() if now - c.sent_s > c.timeout_s]
        return [(self._calls[t].name, self._calls.pop(t).payload) for t in gone]
