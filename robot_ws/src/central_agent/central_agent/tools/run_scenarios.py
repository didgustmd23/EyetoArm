"""E 단독 동작 시나리오 실행기 (작업계획 12/6 「단독 동작 확인」, 12/9 복구 시나리오).

시나리오마다 E 노드·가짜 이동 로봇·가짜 분류 팔을 새로 띄우고, 화면처럼 MQTT로 `START`를 보낸 뒤
`eyetoarm/agent/status` 스냅샷으로 통과·실패를 판정한다(판정: scenarios.py). 끝나면 세 프로세스를 끈다.

필요: mosquitto가 떠 있음(localhost:1883), 진짜 C 실행 관리자·진짜 이동 로봇 연결부는 꺼져 있음
(가짜가 같은 이름을 씀).

실행:  ros2 run central_agent run_scenarios               # 전부(S1~S7, S2A, S7A, S8, S9)
       ros2 run central_agent run_scenarios S1 S4         # 고른 것만
결과:  화면에 표, 결과 폴더에 results.json과 프로세스 로그. 기본 폴더는 저장소 최상위의
       outputs/central_agent/scenarios/<시각>(.gitignore의 /outputs/라 git에 안 들어감), --out으로 바꿈.
       모두 통과면 종료 코드 0, 하나라도 실패면 1.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import queue
import shutil
import signal
import subprocess
import time
from pathlib import Path

from central_agent import persistence
from central_agent.config import load_config
from central_agent.tools.scenarios import ALL, Ctx, Scenario, Verdict, start_config, start_world

import yaml

STATUS = 'eyetoarm/agent/status'
COMMAND = 'eyetoarm/agent/command'
REPLY = 'eyetoarm/agent/command_reply'
AMR_CONNECTION = 'vda5050/v3/eyetoarm/amr_1/connection'
FAST_AMR = ['--drive-s', '1.0', '--action-s', '0.5']


def amr_flags(cfg: dict) -> list[str]:
    """시나리오의 가짜 로봇 설정 → fake_amr 인자."""
    flags = list(FAST_AMR)
    for key, value in cfg.items():
        flags += [f'--{key.replace("_", "-")}', str(value)]
    return flags


def sorter_params(cfg: dict) -> list[str]:
    """시나리오의 가짜 분류 팔 설정 → ROS 매개변수 인자."""
    out = []
    for key, value in cfg.items():
        v = str(value).lower() if isinstance(value, bool) else str(value)
        out += ['-p', f'{key}:={v}']
    return out


def default_config_dir() -> Path:
    """E 노드 기본 설정 폴더(설치 공유 폴더, 없으면 소스 트리). agent_node와 같은 규칙."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('central_agent')) / 'config'
    except Exception:  # noqa: BLE001 설치 전 소스 트리에서 실행할 때
        return Path(__file__).resolve().parent.parent.parent / 'config'


def write_start(sc: Scenario, config_dir: str, log_dir: Path) -> str:
    """시작 배치(S10)용 설정 폴더 사본과 상태 파일을 만들고 사본 경로를 돌려준다.

    시작 배치가 없는 시나리오면 ''를 돌려주고 아무 파일도 만들지 않는다.

    - 비울 셀의 처음 파레트는 사본 slots.yaml에서 뺀다(상태 파일의 파레트 목록이 설정과 같아야 복원됨).
    - 꽉 찬 파레트는 상태 파일에 FULL_WAITING·최대 개수로 적어, E 노드가 시작할 때 복원한다.
    - D layout은 원래 설정이 찾은 파일을 절대 경로로 가리킨다(사본은 저장소 밖에 있을 수 있음).
    """
    if not (sc.empty_cells or sc.full_pallets):
        return ''

    src = Path(config_dir) if config_dir else default_config_dir()
    cfg = start_config(load_config(src), sc.empty_cells)

    dst = log_dir / 'config'
    dst.mkdir(parents=True, exist_ok=True)
    for name in ('agent.yaml', 'thresholds.yaml'):
        shutil.copyfile(src / name, dst / name)
    slots = yaml.safe_load((src / 'slots.yaml').read_text(encoding='utf-8'))
    slots['layout_file'] = cfg.layout_path
    slots['initial_pallets'] = [p for p in slots.get('initial_pallets') or []
                                if p['slot_id'] not in sc.empty_cells]
    (dst / 'slots.yaml').write_text(yaml.safe_dump(slots, allow_unicode=True, sort_keys=False),
                                    encoding='utf-8')

    world = start_world(load_config(dst), sc.full_pallets)    # 사본을 다시 읽어 설정과 상태가 맞는지 확인
    (log_dir / 'state.json').write_text(json.dumps(persistence.dump(world), ensure_ascii=False),
                                        encoding='utf-8')
    return str(dst)


class Proc:
    """`ros2 run`으로 띄운 프로세스 하나(자식까지 한 무리로 끈다)."""

    def __init__(self, name: str, args: list[str], log_dir: Path) -> None:
        self.name = name
        self.log = log_dir / f'{name}.log'
        self._f = self.log.open('w')
        self.p = subprocess.Popen(['ros2', 'run', 'central_agent', *args], stdout=self._f,
                                  stderr=subprocess.STDOUT, start_new_session=True)

    def kill(self, sig: int = signal.SIGKILL) -> None:
        try:
            os.killpg(self.p.pid, sig)
        except ProcessLookupError:
            pass

    def stop(self) -> None:
        if self.p.poll() is None:
            self.kill(signal.SIGINT)
            try:
                self.p.wait(5)
            except subprocess.TimeoutExpired:
                self.kill(signal.SIGKILL)
                self.p.wait(5)
        self._f.close()


class Runner(Ctx):
    def __init__(self, host: str, port: int, out: Path, config_dir: str = '',
                 llm: str = '', llm_model: str = '') -> None:
        import paho.mqtt.client as mqtt
        self.out = out
        self.config_dir = config_dir          # 비우면 E 노드 기본 설정(강의실 판)
        self.run_config_dir = ''              # 이번 시나리오만 쓰는 설정 사본(시작 배치, write_start)
        self.llm, self.llm_model = llm, llm_model   # 비우면 LLM 조언 끔(설정 파일 그대로)
        self.inbox: queue.Queue[tuple[str, dict]] = queue.Queue()
        self.client = mqtt.Client(client_id=f'scenario_runner_{os.getpid()}', clean_session=True)
        self.client.on_message = self._on_message
        self.client.connect(host, port, keepalive=30)
        self.client.subscribe([(STATUS, 1), (REPLY, 1), (AMR_CONNECTION, 1)])
        self.client.loop_start()
        self.procs: dict[str, Proc] = {}
        self.notes: list[str] = []
        self._rid = 0
        self.scenario = ''

    def _on_message(self, _c, _u, msg) -> None:
        if not msg.payload:
            return                                  # retained 지우기
        try:
            self.inbox.put((msg.topic, json.loads(msg.payload)))
        except ValueError:
            pass

    def _next(self, timeout: float) -> tuple[str, dict] | None:
        try:
            return self.inbox.get(timeout=timeout)
        except queue.Empty:
            return None

    # ---- Ctx ----

    def send(self, command: str, **kw) -> dict:
        self._rid += 1
        rid = f'{self.scenario}-{self._rid}'
        self.client.publish(COMMAND, json.dumps({'request_id': rid, 'command': command,
                                                 'requester': 'scenario', **kw}), qos=1)
        end = time.monotonic() + 5
        pending = []
        while time.monotonic() < end:
            item = self._next(0.2)
            if item is None:
                continue
            if item[0] == REPLY and item[1].get('request_id') == rid:
                for x in pending:                   # 기다리는 동안 온 상태는 돌려놓음
                    self.inbox.put(x)
                return item[1]
            pending.append(item)
        for x in pending:
            self.inbox.put(x)
        return {'accepted': False, 'reason': 'NO_REPLY'}

    def _agent_args(self, log_dir: Path) -> list[str]:
        """시나리오마다 따로 쓰는 기록 폴더·상태 파일(다른 시나리오 상태를 복원하지 않게)."""
        args = ['agent_node', '--ros-args', '-p', f'event_log_dir:={log_dir}',
                '-p', f'state_file:={log_dir / "state.json"}']
        config_dir = self.run_config_dir or self.config_dir
        if config_dir:
            args += ['-p', f'config_dir:={config_dir}']
        if self.llm:
            args += ['-p', f'llm_backend:={self.llm}']
            if self.llm_model:
                args += ['-p', f'llm_model:={self.llm_model}']
        return args

    def restart_agent(self) -> None:
        """E 노드를 끄고(SIGINT) 같은 상태 파일로 다시 켠다(S6)."""
        old = self.procs['agent_node']
        old.stop()
        n = sum(1 for k in self.procs if k.startswith('agent_node'))
        old.name = f'agent_node_{n}'                       # 앞 로그는 그대로 둠
        log_dir = old.log.parent
        self.procs[old.name] = old
        self.procs['agent_node'] = Proc(f'agent_node_restart{n}', self._agent_args(log_dir),
                                        log_dir)

    def kill_amr(self) -> None:
        self.procs['fake_amr'].kill(signal.SIGKILL)   # TCP가 끊겨 브로커가 last will을 냄

    def note(self, text: str) -> None:
        self.notes.append(text)

    # ---- 한 시나리오 ----

    def run(self, sc: Scenario) -> dict:
        self.scenario, self.notes = sc.name, []
        log_dir = self.out / sc.name
        log_dir.mkdir(parents=True, exist_ok=True)
        for topic in (STATUS, AMR_CONNECTION):          # 지난 실행의 retained를 지움
            self.client.publish(topic, b'', qos=1, retain=True)
        time.sleep(0.5)
        while self._next(0) is not None:
            pass
        t0 = time.monotonic()
        self.run_config_dir = write_start(sc, self.config_dir, log_dir)
        if self.run_config_dir:
            self.note(f'시작 배치: 빈 셀 {list(sc.empty_cells)}, 꽉 찬 파레트 {list(sc.full_pallets)} '
                      f'(설정 {self.run_config_dir})')
        self.procs = {
            'agent_node': Proc('agent_node', self._agent_args(log_dir), log_dir),
            'fake_bin_counts': Proc('fake_bin_counts', [
                'fake_bin_counts', '--ros-args', '-p', f'classes:={list(sc.classes)}',
                '-p', f'interval_s:={sc.interval_s}', *sorter_params(sc.sorter)], log_dir),
            'fake_amr': Proc('fake_amr', ['fake_amr', *amr_flags(sc.amr), *self._amr_config()],
                             log_dir),
        }
        verdict = self._drive(sc)
        for p in self.procs.values():
            p.stop()
        self._note_llm(log_dir)
        return {'scenario': sc.name, 'title': sc.title, 'expect': sc.expect,
                'result': 'PASS' if verdict.ok else 'FAIL', 'reason': verdict.reason,
                'seconds': round(time.monotonic() - t0, 1), 'notes': self.notes,
                'logs': str(log_dir),
                'event_log': next((str(x) for x in sorted(log_dir.glob('central_agent-*.jsonl'))),
                                  '')}

    def _amr_config(self) -> list[str]:
        """가짜 로봇에도 E 노드와 같은 설정 폴더를 넘긴다(node 좌표·시작 대기 자리가 E와 같도록)."""
        config_dir = self.run_config_dir or self.config_dir
        return ['--config-dir', str(config_dir)] if config_dir else []

    def _note_llm(self, log_dir: Path) -> None:
        """LLM 조언을 켰으면 사건 기록에서 LLM이 고른 배정 수와 호출 실패 수를 notes에 적는다."""
        if not self.llm:
            return
        picks = fails = 0
        for f in sorted(log_dir.glob('central_agent-*.jsonl')):
            for line in f.read_text(encoding='utf-8').splitlines():
                if '"event":"llm_assign"' in line:
                    picks += 1
                elif '"event":"llm"' in line and '실패' in line:
                    fails += 1
        self.notes.append(f'LLM({self.llm}) 고른 배정 {picks}건, 호출 실패 {fails}건')

    def _drive(self, sc: Scenario) -> Verdict:
        ready_by = time.monotonic() + 20
        status_seen = amr_online = False
        while not (status_seen and amr_online):
            if time.monotonic() > ready_by:
                return Verdict(False, f'준비 안 됨(E 상태 {status_seen}, 로봇 ONLINE {amr_online})')
            item = self._next(0.5)
            if item and item[0] == STATUS:
                status_seen = True
            elif item and item[0] == AMR_CONNECTION:
                amr_online = item[1].get('connectionState') == 'ONLINE'
        time.sleep(2.0)                                  # 가짜 분류 팔이 get_run에 답할 시간
        if sc.auto_recovery:
            reply = self.send('SET_AUTO_RECOVERY', flag=True)
            if not reply.get('accepted'):
                return Verdict(False, f'자동 복구 켜기 거절 {reply}')
        reply = self.send('START')
        if not reply.get('accepted'):
            return Verdict(False, f'START 거절 {reply}')
        run_id = reply['run_id']
        end = time.monotonic() + sc.timeout_s
        while time.monotonic() < end:
            for name, p in self.procs.items():
                if name.startswith('agent_node_'):
                    continue                               # S6에서 일부러 끈 앞 노드
                if p.p.poll() is not None and not (name == 'fake_amr' and sc.name == 'S4'):
                    return Verdict(False, f'{name}가 끝나 버림(로그 {p.log})')
            item = self._next(0.5)
            if item is None or item[0] != STATUS or item[1].get('run_id') != run_id:
                continue
            v = sc.step(item[1], self)
            if v is not None:
                return v
        return Verdict(False, f'{sc.timeout_s:.0f} s 안에 끝나지 않음')

    def close(self) -> None:
        self.client.loop_stop()
        self.client.disconnect()


def _repo_root() -> Path:
    """지금 폴더에서 위로 올라가며 .git이 있는 곳(없으면 지금 폴더)."""
    here = Path.cwd().resolve()
    return next((d for d in (here, *here.parents) if (d / '.git').exists()), here)


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description='E 단독 동작 시나리오 실행기')
    ap.add_argument('scenarios', nargs='*', default=list(ALL), help=f'{list(ALL)} 중 고름')
    ap.add_argument('--host', default='localhost')
    ap.add_argument('--port', type=int, default=1883)
    ap.add_argument('--config-dir', default='',
                    help='E 설정 폴더(예: 창고 판 config_warehouse). 비우면 기본 설정(강의실 판)')
    ap.add_argument('--interval-s', type=float, default=0.0,
                    help='개수 하나 올리는 간격 s(시나리오 기본값 대신). 파레트가 둘뿐인 설정은 느리게')
    ap.add_argument('--llm', default='', choices=['', 'ollama', 'claude'],
                    help='LLM 조언을 켠다(A 요청 E-19). 비우면 끔. 설정 파일은 고치지 않음')
    ap.add_argument('--llm-model', default='', help='--llm 모델 이름(비우면 설정 파일 값)')
    ap.add_argument('--out', default='',
                    help='결과 폴더(기본 <저장소>/outputs/central_agent/scenarios/<시각>)')
    a = ap.parse_args(argv)
    unknown = [s for s in a.scenarios if s not in ALL]
    if unknown:
        ap.error(f'모르는 시나리오 {unknown}')
    stamp = dt.datetime.now().strftime('%Y%m%d-%H%M%S')
    out = Path(a.out).resolve() if a.out else _repo_root() / 'outputs' / 'central_agent' / \
        'scenarios' / stamp
    out.mkdir(parents=True, exist_ok=True)

    runner = Runner(a.host, a.port, out, str(Path(a.config_dir).resolve()) if a.config_dir else '',
                    a.llm, a.llm_model)
    results = []
    try:
        for name in a.scenarios:
            sc = ALL[name]()
            if a.interval_s > 0:
                sc.interval_s = a.interval_s
            print(f'▶ {name} {sc.title} …', flush=True)
            r = runner.run(sc)
            results.append(r)
            print(f'  {r["result"]} ({r["seconds"]} s) {r["reason"]}'.rstrip(), flush=True)
            for n in r['notes']:
                print(f'    - {n}', flush=True)
    except KeyboardInterrupt:
        print('중단됨', flush=True)
    finally:
        for p in runner.procs.values():
            p.stop()
        runner.close()
    (out / 'results.json').write_text(json.dumps(
        {'started': stamp, 'results': results}, ensure_ascii=False, indent=2))
    passed = sum(r['result'] == 'PASS' for r in results)
    print(f'\n결과 {passed}/{len(results)} 통과 → {out / "results.json"}', flush=True)
    raise SystemExit(0 if results and passed == len(results) else 1)


if __name__ == '__main__':
    main()
