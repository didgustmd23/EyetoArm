#!/usr/bin/env python3
"""Gazebo 서버 장면에 최상위 모델이 들어올 때까지 기다린다(#758).

ros_gz_sim create는 생성 명령을 서버 대기열에 넣고 곧바로 성공으로 끝나고, 실제 생성은 서버의 다음 갱신 때 된다.
서버가 팔 생성 등으로 밀리면 실제 생성이 몇 초 늦고, 그 사이 띄운 Gazebo 화면은 첫 장면에 그 모델이 없어 끝내
그리지 못한다(화면은 첫 장면 전에 온 「새 엔티티」 알림을 버림). 그래서 화면을 띄우기 전에 서버 장면 정보
서비스(/world/<월드>/scene/info, 장면을 읽기만 함)에 그 모델이 보이는지 확인한다.

`gz model --list`(동기 /state)는 쓰지 않는다: 전체 상태를 만들어 화면 쪽 상태 토픽에도 퍼뜨린다.

    gz_scene_wait.py --world sort_cell --model amr1 --timeout-s 60

종료 코드 0 = 봄, 1 = 상한 안에 못 봄(오류 줄을 남김), 2 = 인자 오류.
"""
import argparse
import re
import subprocess
import sys
import time

MODEL_OPEN = re.compile(r"^model \{\s*$")          # 들여쓰기 없는 model 블록 = 최상위 모델
NAME_LINE = re.compile(r'^  name: "((?:[^"\\]|\\.)*)"\s*$')
QUERY_TIMEOUT_MS = 5000                             # 서비스 한 번 응답 상한(서버가 밀릴 때를 넉넉히)


def top_level_models(text):
    """gz.msgs.Scene 글 출력에서 최상위 모델 이름 목록. 중첩 모델·링크·시각 요소 이름은 뺀다."""
    names = []
    lines = (text or "").splitlines()
    for i, line in enumerate(lines):
        if not MODEL_OPEN.match(line):
            continue

        # 블록 안 첫 단계(두 칸 들여쓰기) name 줄을 찾는다. 다음 최상위 블록이 시작되면 멈춘다
        for inner in lines[i + 1:]:
            if inner.startswith("}"):
                break
            m = NAME_LINE.match(inner)
            if m:
                names.append(m.group(1))
                break
    return names


def scene_info(world, timeout_ms=QUERY_TIMEOUT_MS):
    """장면 정보 서비스를 한 번 불러 (종료 코드, 출력)을 돌려준다. 서비스가 없거나 늦으면 종료 코드가 0이 아니다."""
    cmd = ["gz", "service", "-s", f"/world/{world}/scene/info", "--reqtype", "gz.msgs.Empty",
           "--reptype", "gz.msgs.Scene", "--timeout", str(timeout_ms), "--req", ""]
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_ms / 1000.0 + 5.0)
    except subprocess.TimeoutExpired:
        return 124, ""
    return p.returncode, p.stdout


def wait_for_model(world, model, timeout_s, interval_s=1.0, query=scene_info, clock=time.monotonic,
                   sleep=time.sleep):
    """model이 최상위 모델로 보이면 (True, 걸린 초, 물은 횟수), 상한을 넘기면 (False, 걸린 초, 물은 횟수).

    상한은 벽시계 초다(서버가 멈춰도 끝난다). query·clock·sleep은 시험용으로 바꿔 끼운다.
    """
    start = clock()
    tries = 0
    while True:
        tries += 1
        code, out = query(world)
        if code == 0 and model in top_level_models(out):
            return True, clock() - start, tries

        if clock() - start + interval_s > timeout_s:
            return False, clock() - start, tries
        sleep(interval_s)


def main(argv=None):
    """인자를 읽어 기다리고, 결과를 한 줄 남긴다."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--world", required=True)
    ap.add_argument("--model", required=True)
    ap.add_argument("--timeout-s", type=float, default=60.0)
    ap.add_argument("--interval-s", type=float, default=1.0)
    a = ap.parse_args(argv)
    if a.timeout_s <= 0 or a.interval_s <= 0:
        ap.error("--timeout-s·--interval-s는 0보다 커야 함")

    found, took, tries = wait_for_model(a.world, a.model, a.timeout_s, a.interval_s)
    if found:
        print(f"[gz_scene_wait] /world/{a.world} 장면에 모델 {a.model} 확인({took:.1f} s, {tries}회 물음)", flush=True)
        return 0
    print(f"[gz_scene_wait] 오류: {a.timeout_s:.0f} s 안에 /world/{a.world} 장면에서 모델 {a.model}을 못 봄"
          f"({tries}회 물음)", file=sys.stderr, flush=True)
    return 1


if __name__ == "__main__":
    sys.exit(main())
