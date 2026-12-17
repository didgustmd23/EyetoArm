"""화면 대신 E에 명령을 보내고 상태를 보는 명령줄 도구 (12/7 화면 연동 준비, EC-01·EC-03·EC-04·EC-06).

대시보드가 보낼 것과 같은 JSON을 같은 MQTT 토픽으로 보낸다. 화면 없이 E를 시험하거나, 화면 연동 때
「E는 받았는데 화면이 못 보여 주는지」를 나눠 볼 때 쓴다. ROS 없이 paho-mqtt만 쓴다.

    ros2 run central_agent agent_cmd START                  # PAUSE·RESUME·STOP도 같음
    ros2 run central_agent agent_cmd SET_AUTO_RECOVERY on   # off
    ros2 run central_agent agent_cmd RETRY T3                # CANCEL T3
    ros2 run central_agent agent_cmd SET_MAX_COUNT BOLT_A 8
    ros2 run central_agent agent_cmd EMPTY_BIN NUT           # 사람이 너트 상자를 비운 뒤
    ros2 run central_agent agent_cmd RECOVER_ARM             # 분류 팔 잠금 사람 복구(E-16, initiator USER)
    ros2 run central_agent agent_cmd status                  # 지금 상태 요약(retained)
    ros2 run central_agent agent_cmd status --watch          # 바뀔 때마다 요약

브로커는 --host·--port(기본 localhost:1883, Windows에서도 127.0.0.1:1883으로 같은 브로커).
명령은 응답(eyetoarm/agent/command_reply)을 기다려 찍는다. 응답이 없으면 종료 코드 2, 거절이면 1.
"""

from __future__ import annotations

import argparse
import json
import queue
import sys
import time
import uuid

COMMAND = 'eyetoarm/agent/command'
REPLY = 'eyetoarm/agent/command_reply'
STATUS = 'eyetoarm/agent/status'

MODES = ('START', 'PAUSE', 'RESUME', 'STOP', 'RECOVER_ARM')   # 인자 없는 명령


class UsageError(ValueError):
    pass


def build_request(words: list[str], request_id: str = '') -> dict:
    """명령줄 낱말 → AgentCommand 요청 JSON(EC-01). 형식이 틀리면 UsageError."""
    if not words:
        raise UsageError('명령이 없음')
    cmd, rest = words[0].upper(), words[1:]
    req: dict = {'request_id': request_id or f'cli-{uuid.uuid4().hex[:8]}', 'command': cmd,
                 'requester': 'agent_cmd'}
    if cmd in MODES:
        need = 0
    elif cmd == 'SET_AUTO_RECOVERY':
        need = 1
        if rest and rest[0].lower() not in ('on', 'off'):
            raise UsageError('SET_AUTO_RECOVERY on|off')
        if rest:
            req['flag'] = rest[0].lower() == 'on'
    elif cmd in ('RETRY', 'CANCEL'):
        need = 1
        if rest:
            req['task_id'] = rest[0]
    elif cmd == 'SET_MAX_COUNT':
        need = 2
        if len(rest) == 2:
            try:
                req['part_class'], req['max_count'] = rest[0].upper(), int(rest[1])
            except ValueError:
                raise UsageError('SET_MAX_COUNT <종류> <정수>') from None
    elif cmd == 'EMPTY_BIN':
        need = 1
        if rest:
            req['part_class'] = rest[0].upper()
    else:
        raise UsageError(f'모르는 명령 {words[0]}')
    if len(rest) != need:
        raise UsageError(f'{cmd}: 인자 {need}개 필요({len(rest)}개 받음)')
    return req


def summarize(st: dict) -> list[str]:
    """상태 스냅샷(AgentStatus JSON) → 사람이 읽을 몇 줄. 화면이 보여 줄 것과 같은 것."""
    out = [f"#{st.get('status_seq')} {st.get('mode')} run {st.get('run_id') or '-'} · "
           f"자동 복구 {'켬' if st.get('auto_recovery') else '끔'}"
           f" ({st.get('auto_recovery_used', 0)}회)"]
    for p in st.get('pallets', []):
        where = p.get('slot_id') or f"로봇 {p.get('on_robot_serial')}"
        bins = ', '.join(f"{b['part_class']} {b['count']}/{b['max_count']} {b['fill']}"
                         for b in p.get('bins', []))
        out.append(f"  파레트 {p['pallet_id']} {p['state']} @ {where}: {bins}")
    table = ', '.join(f"{e['part_class']}→{e['pallet_id'] or '없음'}(세대 {e['generation']})"
                      for e in st.get('place_table', []))
    out.append(f'  놓을 상자: {table}')
    for t in st.get('tasks', []):
        reason = f" ({t['fail_reason']})" if t.get('fail_reason') else ''
        out.append(f"  작업 {t['task_id']} {t['state']} {t['kind']} {t.get('pallet_id') or ''}"
                   f" {t.get('from_slot') or ''}→{t.get('to_slot') or ''}{reason}".rstrip())
    for r in st.get('robots', []):
        out.append(f"  로봇 {r['serial']} {r['connection']} 배터리 {r['state_of_charge']:.0f}%"
                   f" node {r.get('last_node_id') or '-'}{' (오래됨)' if r.get('stale') else ''}")
    locks = ', '.join(f"{z['zone_id']}={z['holder']}{'/' + z['holder_serial'] if z['holder_serial'] else ''}"
                      f"(우선 {z['priority']})" for z in st.get('zone_locks', []))
    out.append(f'  구역: {locks}')
    waits = []
    if st.get('blocked_task_ids'):
        waits.append('작업 ' + ','.join(st['blocked_task_ids']))
    for p in st.get('pallets', []):
        if p['state'] == 'FULL_WAITING' and p.get('slot_id') == 'CELL_NUT':
            waits.append('너트 상자 비우기(EMPTY_BIN NUT)')
    if st.get('arm_lock_waiting_user'):
        waits.append(f"분류 팔 잠금({st.get('arm_lock_cause')})")
    if waits:
        out.append('  사용자 확인 대기: ' + ' · '.join(waits))
    return out


class Link:
    def __init__(self, host: str, port: int) -> None:
        import paho.mqtt.client as mqtt
        self.inbox: queue.Queue[tuple[str, dict]] = queue.Queue()
        self.client = mqtt.Client(client_id=f'agent_cmd_{uuid.uuid4().hex[:6]}',
                                  clean_session=True)
        self.client.on_message = self._on_message
        self.client.connect(host, port, keepalive=30)
        self.client.subscribe([(REPLY, 1), (STATUS, 1)])
        self.client.loop_start()

    def _on_message(self, _c, _u, msg) -> None:
        if not msg.payload:
            return
        try:
            self.inbox.put((msg.topic, json.loads(msg.payload)))
        except ValueError:
            pass

    def wait(self, topic: str, timeout: float, match=lambda m: True) -> dict | None:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                t, m = self.inbox.get(timeout=max(0.05, end - time.monotonic()))
            except queue.Empty:
                return None
            if t == topic and match(m):
                return m
        return None

    def close(self) -> None:
        self.client.loop_stop()
        self.client.disconnect()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('words', nargs='+', help='명령과 인자, 또는 status')
    ap.add_argument('--host', default='localhost')
    ap.add_argument('--port', type=int, default=1883)
    ap.add_argument('--timeout', type=float, default=5.0, help='응답·상태를 기다리는 시간(s)')
    ap.add_argument('--watch', action='store_true', help='status: 바뀔 때마다 계속 찍음')
    a = ap.parse_args(argv)
    if a.words[0].lower() == 'status':
        link = Link(a.host, a.port)
        try:
            seen = -1
            while True:
                st = link.wait(STATUS, a.timeout if not a.watch else 3600)
                if st is None:
                    print(f'상태를 못 받음({a.timeout:.0f} s): E 노드가 떠 있는지, 브로커 주소를 확인')
                    return 2
                if st.get('status_seq', 0) <= seen:
                    continue
                seen = st.get('status_seq', 0)
                print('\n'.join(summarize(st)), flush=True)
                if not a.watch:
                    return 0
        except KeyboardInterrupt:
            return 0
        finally:
            link.close()
    try:
        req = build_request(a.words)
    except UsageError as e:
        print(f'사용법: {e}', file=sys.stderr)
        return 64
    link = Link(a.host, a.port)
    try:
        time.sleep(0.2)                                # 구독이 붙을 시간
        link.client.publish(COMMAND, json.dumps(req), qos=1)
        print(f'보냄 {COMMAND}: {json.dumps(req, ensure_ascii=False)}')
        reply = link.wait(REPLY, a.timeout, lambda m: m.get('request_id') == req['request_id'])
    finally:
        link.close()
    if reply is None:
        print(f'응답 없음({a.timeout:.0f} s): E 노드가 떠 있는지, 브로커 주소를 확인')
        return 2
    print(f'응답: {json.dumps(reply, ensure_ascii=False)}')
    return 0 if reply.get('accepted') else 1


if __name__ == '__main__':
    sys.exit(main())
