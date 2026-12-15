"""사건 기록 jsonl (E 상세설계 §10, 계획 §10.6 평가 취합용). ROS 의존 없음.

한 줄 = 사건 하나. 모든 줄에 `event`, `run_id`, `sim_time_ns`(판단 시계, use_sim_time이면 /clock),
`wall_time`(Unix 초), `rtf`(최근 시뮬 시간 ÷ 실제 시간, 아직 모르면 null)를 넣는다.
줄마다 바로 디스크에 쓴다(노드가 죽어도 그때까지는 남음).

사건(event)과 쓰는 지표:
| event | 내용 | §10.6 지표 |
| task | 작업 상태 바뀜(from→to, 이유, order·시도·로봇·파레트·자리) | 운반 성공률, 지시→완료 시간 |
| detached | 파레트를 내린 순간(위치만 도착 자리로, 작업은 아직 진행 중) | 원인 추적 |
| decision | 판단 결정(만들기·표에서 내림·잠금·충전 멈춤·사용자 넘김 등) | 원인 추적 |
| count | 개수 반영·이상(seq·세대·채움 정도) | 분류 처리량 회귀 확인 |
| zone_lock | 교대 구역 잠금 요청·허가·반납 | 파레트 교체 중 분류 멈춘 시간 |
| recovery | 자동 복구 시작·결과(쪽·시작한 쪽·시도 번호·스위치) | 복구 성공률 |
| robot | 로봇 이용 가능 상태 바뀜(IDLE·BUSY·CHARGING·LOW_BATTERY…) | 충전 대기 지연 |
| command | 화면 명령과 응답 | 운전 기록 |
| vda_drop | 쓸 수 없어 버린 VDA 메시지 | 결함 추적 |
"""

from __future__ import annotations

import datetime as dt
import json
import time
from collections import deque
from pathlib import Path
from typing import Callable, TextIO

RTF_WINDOW = 10          # tick 수
RTF_MIN_WALL_S = 0.5     # 이보다 짧은 실제 시간으로는 배율을 내지 않음


class EventLog:
    """sink(한 줄 문자열을 받는 함수) 또는 파일에 쓴다. disabled면 아무것도 안 함."""

    def __init__(self, sink: Callable[[str], None] | None = None,
                 wall: Callable[[], float] = time.time) -> None:
        self._sink = sink
        self._wall = wall
        self._file: TextIO | None = None
        self.path: Path | None = None
        self.run_id = ''
        self._samples: deque[tuple[int, float]] = deque(maxlen=RTF_WINDOW)
        self.rtf: float | None = None
        self.error = ''          # 처음 난 쓰기 실패(디스크 가득 등). 나도 노드는 계속 돈다(#285)

    @classmethod
    def to_dir(cls, log_dir: str | Path, wall: Callable[[], float] = time.time) -> 'EventLog':
        """log_dir/<켠 시각>.jsonl에 쓴다(폴더는 만든다)."""
        d = Path(log_dir)
        d.mkdir(parents=True, exist_ok=True)
        stamp = dt.datetime.fromtimestamp(wall()).strftime('%Y%m%d-%H%M%S')
        log = cls(wall=wall)
        log.path = d / f'central_agent-{stamp}.jsonl'
        log._file = log.path.open('a', encoding='utf-8', buffering=1)    # 줄 단위로 바로 씀
        log._sink = log._file.write
        return log

    @property
    def enabled(self) -> bool:
        return self._sink is not None

    def sample(self, sim_ns: int, wall_s: float) -> None:
        """tick마다 부른다. 최근 RTF_WINDOW tick의 시뮬 시간 ÷ 실제 시간."""
        self._samples.append((sim_ns, wall_s))
        (s0, w0), (s1, w1) = self._samples[0], self._samples[-1]
        if w1 - w0 >= RTF_MIN_WALL_S:
            self.rtf = round((s1 - s0) / 1e9 / (w1 - w0), 3)

    def write(self, event: str, sim_ns: int, **fields) -> None:
        if self._sink is None:
            return
        rec = {'event': event, 'run_id': self.run_id, 'sim_time_ns': sim_ns,
               'wall_time': round(self._wall(), 3), 'rtf': self.rtf, **fields}
        try:
            self._sink(json.dumps(rec, ensure_ascii=False, separators=(',', ':')) + '\n')
        except OSError as e:
            if not self.error:
                self.error = f'{type(e).__name__}: {e}'

    def close(self) -> None:
        if self._file is not None:
            self._file.close()
            self._file = None
            self._sink = None


def resolve_dir(path: str | Path) -> Path:
    """상대 경로는 저장소 최상위(지금 폴더에서 위로 .git이 있는 곳, 없으면 지금 폴더) 기준."""
    p = Path(path)
    if p.is_absolute():
        return p
    here = Path.cwd().resolve()
    root = next((d for d in (here, *here.parents) if (d / '.git').exists()), here)
    return root / p


def read(path: str | Path) -> list[dict]:
    """jsonl을 읽는다(평가 취합·시험용). 깨진 줄은 건너뛴다(쓰는 도중 끊긴 마지막 줄)."""
    out = []
    for line in Path(path).read_text(encoding='utf-8').splitlines():
        try:
            out.append(json.loads(line))
        except ValueError:
            continue
    return out
