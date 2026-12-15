"""계획 판단에 LLM 조언 붙이기 (A 요청 E-19, E 회신 §9 E-19). ROS 의존 없음.

규칙이 만든 「지금 맡을 수 있는 작업 후보」가 둘 이상일 때만, 어느 것을 먼저 할지 LLM에 묻는다.
- LLM은 후보 가운데 하나를 고르고 이유 한 문장을 낸다. 규칙이 답을 다시 검사해, 후보에 없거나
  형식이 틀리면 버린다(`parse_choice`).
- 후보가 갈리면 그 로봇의 배정은 답이 올 때까지 최대 `timeout_s`만 미룬다(`WAIT`). 안 미루면 규칙이
  첫 후보를 바로 배정해 후보 목록이 바뀌므로, 늦게 온 답이 쓸모없어진다(시험에서 확인). 제한 시간이 지나면
  규칙 순위로 진행한다(A 제안 4번). 판단 주기 자체는 막히지 않는다: LLM 호출은 별도 스레드에서 하고,
  `advise`는 바로 돌아온다. 답은 후보 목록이 바뀔 때만 다시 묻고 기억해 둔다.
- 안전에 관한 결정(꽉 찬 파레트 교체·교대 구역 잠금·복구·긴급 충전)은 이 모듈이 다루지 않는다.
  후보 앞쪽이 그런 작업이면 planner가 LLM을 부르지 않는다.
- 기본은 꺼짐(`agent.yaml` `llm.enabled: false`). 켜도 오류·시간 초과는 규칙 순위로 돌아간다.

모델은 두 가지 중 설정으로 고른다: Ollama(PC에서 직접 돌리는 모델, 기본 Qwen)와 Claude API.
Claude API 키는 저장소에 두지 않고 환경 변수(`ANTHROPIC_API_KEY`)나 `ant auth login`으로만 받는다.
"""

from __future__ import annotations

import json
import os
import re
import threading
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from typing import Any, Callable, Protocol

REASON_MAX_CHARS = 120

SYSTEM_PROMPT = (
    '너는 창고 이동 로봇의 작업 순서를 돕는 조언자다. 규칙이 이미 안전을 확인한 작업 후보가 주어진다.'
    ' 후보 가운데 지금 로봇이 먼저 할 작업 하나를 고르고, 이유를 한 문장으로 쓴다.\n'
    '규칙: 후보에 없는 작업은 고르지 않는다. 배터리가 낮으면 충전을 우선 고려한다.'
    ' 꽉 찬 상자를 빼는 일이 곧 필요해질 것 같으면 그에 필요한 준비를 먼저 한다.\n'
    '답은 JSON 한 개만 쓴다. 다른 글은 쓰지 않는다: {"pick": "<task_id>", "reason": "<한 문장>"}'
)


@dataclass(frozen=True)
class Advice:
    task_id: str
    reason: str


class _Wait:
    """답을 기다리는 중: 이 로봇의 이번 배정을 미룬다(제한 시간 안에서만)."""

    def __repr__(self) -> str:
        return 'WAIT'


WAIT = _Wait()


class Advisor(Protocol):
    def advise(self, serial: str, options: list[dict], context: dict) -> 'Advice | _Wait | None':
        """바로 돌아온다. Advice면 그 답, WAIT면 배정을 미룸, None이면 규칙 순위로."""


class Backend(Protocol):
    name: str

    def complete(self, system: str, user: str, timeout_s: float) -> str:
        """모델의 글 답을 돌려준다. 실패하면 예외."""


# ---- 답 검사 ----

_THINK = re.compile(r'<think>.*?</think>', re.S)
_JSON = re.compile(r'\{.*\}', re.S)


def parse_choice(text: str, valid_ids: set[str]) -> Advice | None:
    """모델 답에서 {"pick", "reason"}을 꺼내 검사한다. 후보에 없거나 형식이 틀리면 None."""
    if not isinstance(text, str):
        return None
    text = _THINK.sub('', text)
    m = _JSON.search(text)
    if not m:
        return None
    try:
        data = json.loads(m.group(0))
    except ValueError:
        return None
    if not isinstance(data, dict):
        return None
    pick, reason = data.get('pick'), data.get('reason', '')
    if not isinstance(pick, str) or pick not in valid_ids:
        return None
    reason = reason if isinstance(reason, str) else ''
    reason = ' '.join(reason.split())[:REASON_MAX_CHARS]
    return Advice(pick, reason)


def build_prompt(serial: str, options: list[dict], context: dict) -> str:
    return json.dumps({'robot': serial, 'context': context, 'options': options},
                      ensure_ascii=False, sort_keys=True)


# ---- 백엔드 ----

class OllamaBackend:
    """PC에서 도는 Ollama(`/api/chat`). 표준 라이브러리만 쓴다."""
    name = 'ollama'

    def __init__(self, model: str = 'qwen2.5:3b', url: str = 'http://localhost:11434'):
        self.model = model
        self.url = url.rstrip('/')

    def complete(self, system: str, user: str, timeout_s: float) -> str:
        body = json.dumps({
            'model': self.model, 'stream': False, 'format': 'json', 'keep_alive': '30m',
            'options': {'temperature': 0},
            'messages': [{'role': 'system', 'content': system},
                         {'role': 'user', 'content': user}],
        }).encode('utf-8')
        req = urllib.request.Request(self.url + '/api/chat', data=body,
                                     headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:   # noqa: S310 (설정한 주소)
            data = json.loads(resp.read().decode('utf-8'))
        return str(data['message']['content'])

    def warmup(self, timeout_s: float = 90.0) -> None:
        """모델을 미리 불러 둔다(첫 로딩이 느려 첫 질문이 시간 초과되는 것을 막음)."""
        self.complete('JSON만 답한다.', '{"pick": "ok"}', timeout_s)


class ClaudeBackend:
    """Claude API(공식 `anthropic` SDK). 선택 의존성이라 쓸 때만 불러온다.

    키는 `ANTHROPIC_API_KEY` 환경 변수나 `ant auth login`에서 SDK가 찾는다. 저장소에 두지 않는다.
    """
    name = 'claude'

    def __init__(self, model: str = 'claude-haiku-5-5', client: Any = None):
        self.model = model
        self._client = client

    def _get_client(self):
        if self._client is None:
            import anthropic            # 선택 의존성: pip install anthropic
            self._client = anthropic.Anthropic()
        return self._client

    def complete(self, system: str, user: str, timeout_s: float) -> str:
        client = self._get_client().with_options(timeout=timeout_s, max_retries=0)
        resp = client.messages.create(
            model=self.model, max_tokens=400, system=system,
            output_config={'effort': 'low'},
            messages=[{'role': 'user', 'content': user}])
        if getattr(resp, 'stop_reason', '') == 'refusal':
            raise RuntimeError('refusal')
        for block in resp.content:
            if getattr(block, 'type', '') == 'text':
                return block.text
        raise RuntimeError('답에 글이 없음')


LLM_URL_ENV = 'EYETOARM_LLM_URL'   # 있으면 llm.url 대신 쓰는 Ollama 주소


def make_backend(cfg: dict) -> Backend:
    kind = str(cfg.get('backend', 'ollama'))
    if kind == 'ollama':
        # 공개 저장소에 PC 주소를 넣지 않으려고, 실행 때 환경 변수로 주소를 덮어쓸 수 있게 한다
        # (예: WSL에서 Windows Ollama 주소). 없거나 빈 값이면 설정의 url을 쓴다.
        url = (os.environ.get(LLM_URL_ENV, '').strip()
               or str(cfg.get('url', 'http://localhost:11434')))
        return OllamaBackend(str(cfg.get('model', 'qwen2.5:3b')), url)
    if kind == 'claude':
        return ClaudeBackend(str(cfg.get('model', 'claude-haiku-5-5')))
    raise ValueError(f'llm.backend는 ollama 또는 claude: {kind!r}')


# ---- 조언자 ----

@dataclass
class _Entry:
    advice: Advice | None
    at: float


class LlmAdvisor:
    """후보 목록이 바뀔 때만 묻고 답을 기억한다. 호출은 판단 흐름 밖(스레드)에서 한다.

    - 같은 후보 목록(과 배터리 구간)이면 기억한 답을 쓴다. `recheck_s`가 지나면 다시 묻되, 새 답이
      올 때까지는 기억한 답을 계속 쓴다(planner가 후보에 있는지 다시 검사한다).
    - 처음 보는 목록이면 묻고, 답이 올 때까지 최대 `timeout_s` 동안 WAIT(배정을 미룸). 그 뒤에도 답이
      없으면 None(규칙 순위로 진행)이고 늦게 온 답은 기억만 한다.
    - 실패·시간 초과·검사 탈락은 None으로 기억해 `recheck_s` 동안 다시 부르지 않는다.
    - 한 번에 한 건만 호출한다. 호출 중에 다른 목록이 오면 그 목록은 규칙 순위로 지나간다.
    """

    def __init__(self, backend: Backend, timeout_s: float = 3.0, recheck_s: float = 30.0,
                 clock: Callable[[], float] = time.monotonic, threaded: bool = True,
                 on_event: Callable[[str], None] | None = None):
        self.backend = backend
        self.timeout_s = timeout_s
        self.recheck_s = recheck_s
        self._clock = clock
        self._threaded = threaded
        self._on_event = on_event or (lambda _s: None)
        self._lock = threading.Lock()
        self._cache: dict[tuple, _Entry] = {}
        self._inflight: tuple | None = None
        self._inflight_at = 0.0

    def warmup(self) -> None:
        """백엔드에 `warmup`이 있으면 스레드에서 한 번 부른다. 실패해도 조용히 넘어간다."""
        fn = getattr(self.backend, 'warmup', None)
        if fn is None:
            return

        def run() -> None:
            try:
                fn()
                self._on_event(f'LLM {self.backend.name} 준비됨')
            except Exception as e:                                 # noqa: BLE001
                self._on_event(f'LLM {self.backend.name} 준비 실패 {type(e).__name__}: {e}'[:200])

        threading.Thread(target=run, daemon=True, name='llm-warmup').start()

    @staticmethod
    def key_of(serial: str, options: list[dict], context: dict) -> tuple:
        return (serial, tuple(sorted(o['task_id'] for o in options)),
                str(context.get('battery_band', '')))

    def advise(self, serial: str, options: list[dict], context: dict) -> 'Advice | _Wait | None':
        key = self.key_of(serial, options, context)
        now = self._clock()
        with self._lock:
            entry = self._cache.get(key)
            fresh = entry is not None and now - entry.at < self.recheck_s
            if fresh:
                return entry.advice
            if self._inflight == key:                        # 이 목록을 이미 묻는 중
                return WAIT if now - self._inflight_at < self.timeout_s else None
            if self._inflight is not None:                   # 다른 목록을 묻는 중: 이 목록은 규칙으로
                return entry.advice if entry else None
            self._inflight, self._inflight_at = key, now
            stale = entry.advice if entry else None
        self._launch(key, serial, options, context)
        if not self._threaded:                               # 동기 호출(시험): 답이 이미 있음
            with self._lock:
                return self._cache[key].advice
        return stale if stale is not None else WAIT          # 옛 답이 있으면 그것, 없으면 기다림

    def _launch(self, key: tuple, serial: str, options: list[dict], context: dict) -> None:
        if self._threaded:
            threading.Thread(target=self._ask, args=(key, serial, options, context),
                             daemon=True, name='llm-advisor').start()
        else:
            self._ask(key, serial, options, context)

    def _ask(self, key: tuple, serial: str, options: list[dict], context: dict) -> None:
        advice: Advice | None = None
        try:
            text = self.backend.complete(SYSTEM_PROMPT, build_prompt(serial, options, context),
                                         self.timeout_s)
            advice = parse_choice(text, {o['task_id'] for o in options})
            self._on_event(f'LLM {self.backend.name} 후보 {list(key[1])} → '
                           f'{advice.task_id if advice else "답 버림"}')
        except Exception as e:                                     # noqa: BLE001 (실패는 규칙으로)
            self._on_event(f'LLM {self.backend.name} 실패 {type(e).__name__}: {e}'[:200])
        with self._lock:
            self._cache[key] = _Entry(advice, self._clock())
            self._inflight = None
            if len(self._cache) > 64:                              # 오래된 것부터 버림
                for k in sorted(self._cache, key=lambda k: self._cache[k].at)[:32]:
                    del self._cache[k]


def from_config(cfg: dict, on_event: Callable[[str], None] | None = None,
                warmup: bool = False) -> LlmAdvisor | None:
    """`agent.yaml`의 `llm` 항목에서 조언자를 만든다. 꺼져 있으면 None.

    warmup=True면 모델을 미리 불러 둔다(Ollama는 첫 로딩에 10초쯤 걸림, 이 PC에서 확인).
    """
    if not isinstance(cfg, dict) or not cfg.get('enabled', False):
        return None
    backend = make_backend(cfg)
    a = LlmAdvisor(backend, timeout_s=float(cfg.get('timeout_s', 3.0)),
                   recheck_s=float(cfg.get('recheck_s', 30.0)), on_event=on_event)
    if on_event is not None and getattr(backend, 'url', None):
        on_event(f'LLM {backend.name} 주소 {backend.url}')   # 시작 때 쓰는 주소를 한 번 기록
    if warmup:
        a.warmup()
    return a
