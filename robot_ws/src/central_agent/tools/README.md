# central_agent 실행·시험 하네스

담당자 A(분류 팔·이동 로봇)·C(화면) 없이 E 중앙 에이전트를 혼자 돌리고 검사하는 도구입니다.
코드는 `central_agent/tools/`에 있고, 아래 명령은 `robot_ws`에서
`source /opt/ros/jazzy/setup.bash && source install/setup.bash` 뒤에 씁니다.

**공통 준비:** mosquitto가 떠 있어야 합니다(`systemctl is-active mosquitto` → `active`).
진짜 C 실행 관리자·진짜 이동 로봇 연결부와 **함께 띄우지 않습니다**(가짜가 같은 이름을 씀).
가짜도 한 벌만 띄웁니다(터미널에 직접 띄운 것이 남아 있으면 끄고 시작).

## 1. 눈으로 보기: 한 번에 띄우기

```
ros2 launch central_agent standalone.launch.py
mosquitto_pub -t eyetoarm/agent/command -q 1 -m '{"request_id":"r1","command":"START"}'
```

| 인자 | 기본 | 뜻 |
|---|---|---|
| `classes` | `[BOLT_A]` | 가짜 분류 팔이 세는 부품 종류 |
| `interval_s` | `1.0` | 개수 하나 올리는 간격 s |
| `fail` | `none` | 가짜 로봇 실패: `none` · `reject`(받지 않음) · `pick`(붙이기 실패) · `drive`(든 뒤 주행 실패) |
| `fail_count` | `1` | 실패시킬 order 수(`-1` = 매번) |
| `soc` | `90.0` | 가짜 로봇 시작 배터리 % |
| `restore` | `false` | E 상태 파일(`outputs/central_agent/state.json`)에서 이어서 시작. 기본은 새로 시작 |

예: `ros2 launch central_agent standalone.launch.py fail:=pick`

다시 시작할 때는 `request_id`를 새 값(`r2` …)으로 보냅니다(같은 값은 한 번만 실행).

## 2. 자동 판정: 시나리오 실행기

```
ros2 run central_agent run_scenarios           # 전부(S1~S7, S2A, S7A, S8, S9, 약 7분)
ros2 run central_agent run_scenarios S1 S4     # 고른 것만
ros2 run central_agent run_scenarios S1 --config-dir install/central_agent/share/central_agent/config_warehouse --interval-s 2.0   # 창고 판 설정(파레트 둘뿐이라 느리게)
```

시나리오마다 세 프로세스를 새로 띄우고, `START`를 보내고, 상태 스냅샷으로 판정한 뒤 끕니다.
E의 기록·상태 파일은 시나리오 폴더에 따로 둡니다(다른 시나리오 상태를 복원하지 않음).

| # | 장면 | 통과 조건 |
|---|---|---|
| S1 | 볼트 A 개수가 꽉 참까지 | 새 파레트가 놓을 상자 표에 오르고, 빠진 파레트가 비워져 대기 자리로 |
| S2 | 붙이기 전 실패(`pick`) | `BLOCKED`(`ACTION_FAILED`), 파레트는 그 자리 → `RETRY` → 교체 끝까지 |
| S3 | 든 뒤 실패(주행) | 파레트가 로봇 위로 기록, `BLOCKED`(`NODE_UNREACHABLE`), `RETRY`는 `BAD_STATE` |
| S4 | 로봇 강제 종료 | 진행 중 작업이 `BLOCKED`(`CONNECTION_LOST`), 끊긴 뒤 새 작업 없음 |
| S5 | 배터리 25 %에서 시작 | 충전 작업을 먼저 보내고, 충전 뒤 교체 끝까지 |
| S6 | 빼기 운반 중 E 재시작 | `PAUSED`로 복원(세대 그대로), 로봇과 맞춰 이어 감 → `RESUME` → 교체 끝까지 |
| S7 | 사용자 `PAUSE` → `RESUME` → `STOP` | 일시정지 중 진행 작업은 끝까지·새 작업 없음, 정지 때 대기 작업 취소·진행 작업 끝난 뒤 `OFF` |
| S7A | 시작 직후 `PAUSE`, 일시정지 중 상자가 꽉 참 | 표에서 내리고 대기 파레트로 넘김(`FULL_WAITING`), 새 작업 없음 → `RESUME` → 찬 파레트 빼기가 이어져 교체 끝까지 |
| S2A | S2 + 자동 복구 켬 | 사용자 대기 없이 자동 재시도 1회 → 교체 끝까지 |
| S8 | 분류 팔 잠김, 자동 복구 켬 | E가 `~/recover_run` 1회 → 풀림 → 교체 끝까지 |
| S9 | 분류 팔 잠김, 자동 복구 실패 | 다시 안 함, 화면 「사용자 승인 대기」 |

- **결과:** 화면에 PASS/FAIL, 저장소 최상위 `outputs/central_agent/scenarios/<시각>/`에
  `results.json`, 시나리오별 프로세스 로그와 E 사건 기록(`central_agent-*.jsonl`, 상세설계 §10)
  (git에 안 들어감). 모두 통과면 종료 코드 0.
- **판정 코드:** `central_agent/tools/scenarios.py`. 같은 판정을 메모리 시험
  `test/test_harness.py`가 프로세스 없이 검사합니다(`python3 -m pytest test`).

## 3. 하나씩 띄우기

```
ros2 run central_agent agent_node
ros2 run central_agent fake_amr [--fail pick] [--soc 25]
ros2 run central_agent fake_bin_counts --ros-args -p classes:="[BOLT_A]" -p interval_s:=1.0
```
