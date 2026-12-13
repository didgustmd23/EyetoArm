# E 담당 통합 실행 기록·결함 목록

문서 버전 0.11 · E 작성 · 2026-12-13 · **E가 이 PC 한 대에서 `integration_stack.launch.py`로 1회 돌린 결과입니다(팀 전원 통합 자리가 아님).** 칸이 비어 있으면 「안 돌림」이지 「통과」가 아닙니다.

| 버전 | 날짜 | 내용 |
|---|---|---|
| 0.1 | 2026-12-10 | 12/10 통합용 빈 양식. 실행 순서는 [E 통합 실행 명령](E담당_통합_실행_명령.md)을 따름 |
| 0.2 | 2026-12-10 | E가 이 PC에서 통합 실행 파일 1회 실행 결과 기입(교체까지 진짜, 운반은 `NODE_UNREACHABLE`로 실패). 결함 EF-01~EF-04 |
| 0.3 | 2026-12-10 | §2.1 걸림돌 확인 결과, §3 12/11로 넘길 것 기입. EF-01 상태를 요청 작성(EA-13·EB-03)으로 |
| 0.11 | 2026-12-13 | §9 12/13 실행(PR #444 A 요청 E-24·E-27 수정 반영): `T1` 운반(`pick`·`drop`) 성공, `T2` 진행 중까지. 잠금 거절 0건. E-25 순서(비운 P1이 `SHIP_2`에 갇힘) 재현 |
| 0.10 | 2026-12-11 | §8 첫 평가 지표(`eval_report`, 반복 시험 1~3회차 E 기록) |
| 0.9 | 2026-12-11 | EF-09 고침(팔 복구 응답 기다림 30 s), EF-10은 B에 EB-05, EF-11은 C에 EC-09로 요청 |
| 0.8 | 2026-12-11 | §7 반복 시험 3회차(바꾼 재시도 규칙, 자동 복구 켬): `T2`가 든 채 `Collision Ahead`로 실패(EF-10) → E 자동 재시도(`drop`만, `T2#2`) → 성공. 팔 자동 복구 응답을 E가 2 s 벽시계로 끊음(EF-09), 팔 `ARM_TRACKING_ERROR`로 다시 멈춤(EF-11) |
| 0.7 | 2026-12-11 | §6 반복 시험 2회차: 교체 운반 `T1`·`T2` 모두 성공, 빈 파레트 채우기 `T3`가 든 채 EF-07로 실패(두 번째). §5에 E 재시도 규칙 바꿈 기록 |
| 0.6 | 2026-12-11 | §5 반복 시험 1회차(A 시뮬 시계 수정 #421 반영 main): `T1` 운반 처음 성공, `T2` 파레트 든 채 주행 실패, `RETRY` → `BAD_STATE`. EF-06 수정됨, EF-07·EF-08 추가 |
| 0.5 | 2026-12-11 | 결정 기입: 반복 시험은 시나리오당 3회, 시험용 상자 상한 3(EF-02·EF-03 닫음, §3) |
| 0.4 | 2026-12-11 | §4 12/11 재실행(B BA-10 패치 로컬 적용): 주행·도킹 통과, `pick` 들기 판 올림 시간 초과로 실패. EF-01 원인 갱신, EF-05·EF-06 추가 |

## 1. 통합 실행 기록 (12/10)

### 1.1 실행 환경

| 항목 | 내용 |
|---|---|
| 기준 코드(main 커밋) | `e/central-agent` `7e1d753`(= `origin/main` `cfb667a` 병합) |
| 실행 PC·환경 | WSL2, RTX 3050, ROS 2 Jazzy, Gazebo Harmonic(gz sim 8.15), 헤드리스. 시뮬 속도(rtf) 0.13~0.15 |
| 설정 폴더 | `config_warehouse`(통합 실행 파일 기본값) |
| E 노드 인자 | 통합 실행 파일이 넘김: `use_sim_time:=true`, `restore:=false` |
| LLM 조언 | 끔 |
| 참여 담당 | E 혼자(A·B·C 코드는 `main` 그대로 띄움, 화면(D)은 안 띄움) |

### 1.2 시작 순서

실제로 한 순서와 시각을 적습니다. 문서의 순서(브로커 → Gazebo `/clock` → 분류 → 이동 로봇 → E → 화면)와 다르면 이유를 적습니다.

| 순서 | 한 것 | 시각 | 결과(정상/문제) | 비고 |
|---|---|---|---|---|
| 1 | `ros2 launch scripts/integration_stack.launch.py`(한 줄, 브로커는 이미 떠 있음) | 12:30 | 정상 | 처음엔 `.venv-a`, `robotiq_description` 등이 없어 멈춤(EF-04) |
| 2 | E가 `/clock`을 기다렸다가 시작, 첫 tick `OFF`, `amr_1` `ONLINE` 배터리 100% | 12:30 | 정상 | 진짜 Gazebo `/clock`으로 확인 |
| 3 | `agent_cmd START` → 수락 `RUNNING`, `start_run` → `RUN_STARTED` | 12:32 | 정상 | 문서 순서(E 먼저)대로 |

### 1.3 흐름 1회 확인

달성은 **실제 상대와 연동**해서 본 것만 표시합니다. 가짜 로봇·가짜 분류 팔로 본 것은 「가짜」로 적습니다.

| 단계 | 기대 | 실제 | 연동 상대(진짜/가짜) | 판정(통과/실패/안 돌림) | 증거(로그 경로·시각) |
|---|---|---|---|---|---|
| 분류 | 부품이 분류되어 상자에 들어감 | 실제 분류로 BOLT_B·BOLT_A 개수가 올라감(약 30~60 s에 1개) | 진짜(C 실행 관리자·Gazebo 팔) | 통과 | E 상태 `status`, `bin_counts.json` |
| 상자 참 | 상자 개수가 차면 E가 「참」으로 인식 | 상한을 3으로 낮추자(`SET_MAX_COUNT`, 시험용) BOLT_B 3/3 `FULL`, P1 `FULL_WAITING`, P2 `ACTIVE` | 진짜 | 통과(상한 10으로는 안 봄) | 사건 기록 `SWAP/P1/1` |
| 계획 | E가 교체·운반 일을 정함(`decision` 기록) | `T1 MOVE_PALLET P1 CELL_1→SHIP_2`, 구역 잠금 `GRANT_LOCK` | 진짜 | 통과 | 사건 기록 `decision` |
| 지시 | E가 order를 보내고 A 연결부가 받음 | `T1#1` 수락, `state`에 `nodeStates CELL_1·SHIP_2`, `pick`·`drop` `WAITING` | 진짜 | 통과 | `vda5050/.../state` |
| 주행·도킹 | 이동 로봇이 도킹 지점까지 감 | 길 그래프로 `CELL_1` 앞까지 가서 정밀 도착·방향 맞춤(spin)까지는 감. 그 뒤 도킹 전에 `NODE_UNREACHABLE` | 진짜 | **실패** | 연결부 로그, EF-01 |
| 옮김 | `pick`·`drop` 완료 | `pick`·`drop` 둘 다 `FAILED`, 팔레트는 옮겨지지 않음 | 진짜 | **실패**(주행에서 막힘) | EF-01 |
| 상태 | 화면에 상태·구역 잠금이 보임 | 화면(D)은 안 띄움. E `status`에서 구역 잠금·작업·로봇 상태는 보임 | — | 안 돌림(화면) | |
| 복구 | 실패 시 `RETRY`·재계획 | 자동 복구 끔이라 `T1`·`T2` `BLOCKED`로 사용자 대기(`to_user`, `SWITCH_OFF`). `RETRY`는 안 보냄 | 진짜 | 부분(막힘까지, `RETRY` 안 봄) | 사건 기록 `recovery` |
| `STOP` | 도중 `STOP`이 멈춤 | 안 돌림(주행이 안 끝나서) | — | 안 돌림 | |

### 1.4 수치

| 항목 | 값 |
|---|---|
| 운반 시도 / 성공 / 실패 | 2 / 0 / 2(`T1`, `T2` 모두 `NODE_UNREACHABLE`) |
| 걸린 시간(시작 → 첫 운반 완료) | 완료 없음. `START` → `T1` 지시 4 s(시뮬), `T1` 실패까지 시뮬 83 s(실제 시간 약 10분, rtf 0.13) |
| E 로그 폴더 | `logs/integration_20261210_123013/`(Git 제외) |
| 평가 보고(`eval_report`) 실행 여부 | 안 함 |

### 1.5 LLM 조언을 켠 경우만

| 항목 | 값 |
|---|---|
| `llm_assign` 건수 | |
| 호출 실패 건수 | |
| 답 대기 때문에 늦어진 배정 | |
| 화면에서 이유가 보이는지 | |

## 2. E 결함 목록

심각도: **막힘**(통합이 멈춤) · **큼**(흐름이 틀어짐) · **작음**(불편·표시). 담당은 고쳐야 할 쪽입니다.

| ID | 발견 시각 | 증상 | 재현 방법 | 심각도 | 담당 | 상태(열림/수정/요청 보냄) | 근거 |
|---|---|---|---|---|---|---|---|
| EF-01 | 12/10 12:3x | 한 번 운반 `T1`이 `CELL_1` 앞 정밀 도착 뒤 `NODE_UNREACHABLE`로 실패하고, 이어서 `T2`(`CELL_2`)도 같은 코드로 실패. `T2`의 연결부 설명: 「주행 실패: 출발 위치 모름, AMCL (0.21, -2.89)이 CELL_1 직선 줄 위라 움직이지 않음(돌 수 없는 줄, 사람 확인)」(`T1`의 설명 글은 못 받음) | 통합 실행 파일 기본값으로 띄우고 E `START` + `start_run`, 상자 상한 3으로 낮춰 첫 교체를 일으킴 | 막힘 | 이동 로봇 주행·연결부(B·A) 확인 필요. E 코드 문제 아님(E는 order를 정상 지시, 실패를 `BLOCKED`로 처리) | 열림(요청 작성: [EA-13·EB-03](E담당_협업_요청_초안.md)). **12/11 B 회신(EB-03): 원인은 A 연결부 벽시계 기다림(BA-10).** B 패치를 로컬에 적용해 다시 돌리니 주행·도킹은 통과(§4), 다음은 EF-06 | 사건 기록 `T1`·`T2` task 이벤트, `vda5050/v3/eyetoarm/amr_1/state` `errors` |
| EF-02 | 12/10 | 시뮬 속도 rtf 0.13~0.15(이 PC, 헤드리스). 한 번 운반이 실제 시간 10분 이상이라 반복 시험(12/11, 20회 목표)이 이 PC에서는 어렵다 | 통합 실행 파일 그대로 | 큼 | 전체(PC 성능) | **결정(12/11): 반복 시험은 시나리오당 3회로 줄임** | 사건 기록의 `rtf` 필드 |
| EF-03 | 12/10 | 상자 상한 10이면 첫 교체까지 실제 시간으로 매우 오래 걸려(rtf 낮고 분류 약 30~60 s에 1개) 통합 확인이 느림. 시험은 상한을 낮춰야 함 | `SET_MAX_COUNT` 시험 값 | 작음 | E·A 합의(시연 상한) | **결정(12/11): 시험용 상한 3**(`SET_MAX_COUNT BOLT_A 3`·`BOLT_B 3`, 12/11 재실행과 같음) | `status` 기록 |
| EF-04 | 12/10 | 통합 실행에 필요한 설치가 한곳에 안 적혀 있어 처음엔 멈춤: `.venv-a`(A 인식), apt `ros-jazzy-ros-gz`·`navigation2`·`nav2-bringup`·`gz-ros2-control`·`ros2-controllers`·`moveit`·`ur-description`·`robotiq-description` | 새 WSL에서 통합 실행 파일 | 작음 | A(README 통합 실행) | 열림 | 실행 로그 |
| EF-05 | 12/11 11:43 | 새 실행에서 E가 뜬 직후 `agent_cmd status`가 **12/10 실행 상태**(`RUN-20261210-160825`, `T1 BLOCKED`)를 보임. 브로커에 남은(retained) 옛 `status`가 새 E의 첫 발행 전까지 그대로 읽힘. 화면(D)도 시작 직후 옛 실행을 보일 수 있음 | 앞 실행을 끝낸 뒤 통합 실행 파일을 다시 띄우고 곧바로 `agent_cmd status` | 작음 | E | 수정(`b678f66`): E가 끝날 때 retained 상태를 지움(정상 종료는 직접, 비정상 종료는 MQTT will). 화면(D)은 빈 메시지를 「새 상태 수신 대기」로 이미 처리, `agent_cmd status`는 「상태를 못 받음」으로 나옴. `test_status_retained_clear.py`, E 시험 350개 통과. 실제 브로커(mosquitto)에서 E만 띄워 확인: 실행 중엔 retained 있음, Ctrl-C 뒤·`kill -9` 뒤(약 50 s) 모두 없음 | 이 실행의 `agent_cmd status` 출력 |
| EF-06 | 12/11 12:00 | `T1` `pick`이 도킹 뒤 「들기 판 올림 시간 초과(5.0 s, 0.041 m), 붙은 채」로 `ACTION_FAILED`, 이어서 `UNDER_PALLET`(FATAL, 사람 확인 뒤 `clear_under_pallet`). 들기 판은 0.05 m 중 0.041 m까지 올라가던 중. 들기 기다림이 벽시계(`lift_sequence.py` `time.monotonic`, `lift_timeout_s` 5.0)라 rtf 0.16에서는 시뮬로 약 0.8 s만 기다림. BA-10 패치는 Nav2 기다림만 고치고 들기 순서(붙음·올림·내림·떼기)는 안 고침 | §4와 같이(BA-10 패치 적용 상태) | 막힘 | A(연결부 들기 순서, BA-10과 같은 종류) | **수정(A `b30e24d`, PR #421, 2026-12-11)**: 연결부·들기 노드가 시뮬 시계로 기다림. §5 1회차에서 `T1`·`T2` `pick` 모두 통과. Gazebo 붙이기 서비스(`gz_timeout_s`)는 벽시계 그대로라 시험은 로컬 30 s로 돌림 | 사건 기록 `T1` task·recovery, `vda5050/v3/eyetoarm/amr_1/state` `errors` |
| EF-07 | 12/11 16:43 | `T2`(P2 `CELL_2`→`SHIP_1`)가 P2를 든 채 `AISLE_B_L`→`TP_SHIP_1` navigate에서 `NODE_UNREACHABLE`(「Nav2 상태 6, error_code=0, 정밀 도착 BT」). Nav2 로그: `bt_navigator` 「Timed out while waiting for action server to acknowledge goal request for compute_path_to_pose」 → Aborting. rtf 0.125 | §5 1회차와 같이(상한 3, 두 번째 교체) | 막힘(파레트를 든 채 멈춤) | B(정밀 도착 BT `b_nav_to_pose_precise.xml`의 서버 응답 기다림, 벽시계로 보임: E 추정) | 열림, B에 요청 보냄([EB-04](E담당_협업_요청_초안.md)). **2회차(§6)에서 다시 남**: `T3`(빈 P2 `SHIP_1`→`CELL_1`)가 든 채 `AISLE_R_F`→`TP_CELL_1`에서 같은 Nav2 로그로 실패. 2회 모두 파레트를 든 채 정밀 도착 navigate | `logs/integration_run1_gui.log` `bt_navigator` 줄, VDA `state` `errors` |
| EF-08 | 12/11 16:3x | `T2` 들고 출발할 때 연결부 로그 「든 외곽 확인: 0.500 x 0.500 m」. B가 12/11 바꾼 든 외곽(0.48 × 0.43, `b_footprint_switcher`)과 다름. 통합 실행에서 B 외곽 전환이 안 쓰이는지 확인 필요 | §5 1회차 | 작음(확인) | B·A(통합 실행 파일에 외곽 전환이 들어가는지) | 닫힘, 결함 아님(E 확인 12/11): 외곽 전환은 통합에서 뜨고(2회차 로그 「외곽 → 0.48 x 0.48 m」), B가 0.43을 12/11 Gazebo에서 다시 0.48로 바꿈(`b_footprint_switcher.py` `PALLET`). 연결부가 여유 0.01 m를 양쪽에 더해 0.500 | `logs/integration_run1_gui.log` `vda_connector` 「든 외곽 확인」 |
| EF-09 | 12/11 18:10 | `T1` 끝난 뒤 E가 분류 팔 자동 복구(`recover_run`)를 보냈으나 3.6 s 뒤 「거부 NO_REPLY」로 기록. C는 실제로 복구함(18:10:18 「RECOVER releasing held object」, 18:10:24 `PlaceTable received (recovered=True)`). E의 C 서비스 응답 기다림 `service_timeout_s: 2.0`이 벽시계(`calls.py` `time.monotonic`)라 팔을 움직이는 복구에는 짧음 | §7 3회차(자동 복구 켬) | 중간(복구 1/1을 실패로 셈, 사람 확인으로 넘김) | E | 고침(12/11): `recover_run`만 응답 기다림 `recover_timeout_s: 30.0`(`agent.yaml`), 다른 C 서비스는 2 s 그대로. 통합 재확인 전 | `logs/integration_run3_gui.log` `central_agent` 「분류 팔 자동 복구 1/1」, `c_sort_gazebo_arm` |
| EF-10 | 12/11 18:16 | `T2`(빈 P1 `SHIP_2`→`CELL_1`)가 P1을 든 채 `CELL_1` 직선 줄 주행(`drive_on_heading`)에서 `behavior_server` 「Collision Ahead - Exiting DriveOnHeading」 → `NODE_UNREACHABLE`. EF-07과 다른 모양(경로 계산이 아니라 직선 주행 충돌 감시) | §7 3회차 | 작음(E 자동 재시도 `T2#2`로 성공) | B(직선 주행 충돌 감시와 든 외곽)·A(연결부 직선 주행) | 열림, B에 요청 보냄([EB-05](E담당_협업_요청_초안.md)) | `logs/integration_run3_gui.log` `behavior_server` 18:16:27 |
| EF-11 | 12/11 18:10 | 팔 복구 30 s 뒤 `c_sort_gazebo_arm` `ARM_TRACKING_ERROR max_error=0.0198 rad`(관절 4) → 팔이 다시 `HOLDING_AT_HOME`. 자동 복구 1/1을 이미 써서 사람 확인 대기, 분류가 멈춰 다음 교체가 안 생김 | §7 3회차 | 큼(분류 멈춤) | C(팔 추종 오차 한도 0.015 rad, `gazebo_sort_executor.py`) | 열림, C에 요청 보냄([EC-09](E담당_협업_요청_초안.md)) | `logs/integration_run3_gui.log` `c_sort_gazebo_arm` |

### 2.1 이미 알고 있는 걸림돌(통합에서 확인할 것)

| 항목 | 내용 | 통합에서 확인한 결과 |
|---|---|---|
| B-25 | 볼트가 놓이지 않으면 상자 개수가 오르지 않고 운반 order도 확인 못 함 | 이번 실행에서는 안 나타남. BOLT_A·BOLT_B 개수가 올라 상한 3에서 `FULL`·order까지 감(§1.3 분류·상자 참·지시). 상한 10까지 오르는지는 안 봄(EF-03) |
| 시작 방법 | 한 번에 시작하는 방법 미정. E `START`와 분류 `START`를 따로 누름 | 그대로. `agent_cmd START`와 `start_run`을 따로 보냄(§1.2 순서 3). 한 번에 시작하는 방법은 아직 없음([E 통합 실행 명령](E담당_통합_실행_명령.md) 확인 필요 2번, A 요청 E-11) |
| `/clock` 순서 | `use_sim_time:=true`는 `/clock`이 나온 뒤 E를 띄움 | 확인. 통합 실행 파일로 같이 띄워도 E가 진짜 Gazebo `/clock`을 기다렸다가 첫 tick `OFF`로 시작(§1.2 순서 2) |
| 복구 ⑤ | E가 끊기면 분류 팔이 멈추는지(EA-10) | 안 돌림. A와 같이 확인해야 하는데 이번은 E 혼자 실행 |
| 실제 `pick`·`drop` | 12/8에 못 한 한 번 운반과 도중 `STOP` | 실패. 주행에서 `NODE_UNREACHABLE`로 막혀 `pick`·`drop` 모두 `FAILED`(EF-01). 도중 `STOP`은 안 돌림 |

## 3. 12/11 반복 시험으로 넘길 것

| 항목 | 이유 |
|---|---|
| 한 번 운반 끝까지(`pick`·`drop` 성공) | EF-01로 막힘. A·B 회신(EA-13·EB-03) 뒤 다시 실행 |
| 도중 `STOP` | 운반이 진행돼야 시험 가능 |
| 복구 `RETRY`·재계획 | 이번에는 `BLOCKED`까지만 보고 `RETRY`를 안 보냄 |
| 복구 ⑤(E 끊김 → 분류 팔 멈춤) | A와 같이 확인(EA-10) |
| 화면(D)에서 상태·구역 잠금 표시 | 이번에 화면을 안 띄움 |
| 전원 참여 통합 | 이번은 E 혼자 실행 |
| 반복 횟수 정하기 | **결정(12/11): 시나리오당 3회.** 한 번 운반이 실제 10분 이상(rtf 0.13~0.16, EF-02)이라 20회는 이 PC로 어려움. 3회 모두 성공이어도 실패율 95 % 상한은 약 63 %라, 평가 표에는 「3회 중 n회 성공」으로만 적고 성공률로 일반화하지 않음 |
| 시험용 상자 상한 합의 | **결정(12/11): 상한 3**(EF-03). 시험 시작 때 `SET_MAX_COUNT BOLT_A 3`·`BOLT_B 3` |
| `eval_report` 실행 | 이번엔 운반 성공이 없어 안 돌림 |

## 4. 12/11 재실행 (B BA-10 패치 로컬 적용)

| 항목 | 내용 |
|---|---|
| 기준 코드 | `e/central-agent` `afe6c57`(= `origin/main`) + `docs/design/patches/BA-10_sim_wait.patch`를 **로컬에만** 적용(커밋 안 함). 패치 뒤 `eyetoarm_amr` 시험 562개 통과 |
| 실행 | `ros2 launch scripts/integration_stack.launch.py`(기본값), `SET_MAX_COUNT BOLT_A 3`·`BOLT_B 3`, `agent_cmd START`, `start_run`. 실행 폴더 `logs/integration_20261211_114321`, run `RUN-20261211-114352` |
| 시뮬 속도 | rtf 0.15~0.16 |

| 시각(실제) | 시뮬 s | `T1` 상태 | 비고 |
|---|---|---|---|
| 11:47:58 | 42 | `PENDING` | `BOLT_A` 3/3 `FULL` → `SWAP/P1/1` |
| 11:48:05 | 43 | `WAIT_LOCK` | `amr_1` 배정 |
| 11:48:31 | 47 | `DISPATCHED` | `HZ_CELL_1` 잠금 받음, order `T1#1` |
| 11:48:37 | 48 | `RUNNING` | 연결부: 그래프 위치 모름 → `AISLE_L_F`로 들어가 랙을 돌아 `CELL_1`(BA-15와 같은 길) |
| 12:00:01 | 157 | `FAILED` → `BLOCKED` | 주행·정밀 도착·도킹은 **통과**(12/10 `NODE_UNREACHABLE` 안 나옴). `pick` 들기 판 올림 시간 초과(EF-06). 자동 복구 끔이라 사용자 대기 |

결론: BA-10(Nav2 기다림 시뮬 시계)로 EF-01의 주행 실패는 넘어감. 다음 막힘은 들기 순서의 벽시계 기다림(EF-06). 한 번 운반 지시 → 도킹까지 실제 약 11분(시뮬 약 110 s).

## 5. 12/11 반복 시험 1회차 (A 시뮬 시계 수정 반영)

| 항목 | 내용 |
|---|---|
| 기준 코드 | `main` `99f15cf`(A #421 시뮬 시계 기다림 `b30e24d`, A #423 셀 +x 복도 진입, B #424·#425 든 외곽 전환 포함). B 패치 안 씀 |
| 로컬 바꿈 | Gazebo 붙이기 서비스 한도 `gz_timeout_s: 30.0`만 넣은 설정 사본(`logs/amr_nodes_warehouse_gz30.yaml`, `amr_params:=`로 줌, 커밋 안 함). B 12/11 확인값 |
| 실행 | `ros2 launch scripts/integration_stack.launch.py gui:=true amr_params:=logs/amr_nodes_warehouse_gz30.yaml`, `SET_MAX_COUNT BOLT_A 3`·`BOLT_B 3`, `agent_cmd START`, `start_run`. 실행 폴더 `logs/integration_20261211_160352`, run `RUN-20261211-160409`, 전체 로그 `logs/integration_run1_gui.log` |
| 시뮬 속도 | rtf 0.12~0.13(Gazebo 화면 켬) |

| 시각(실제) | 시뮬 s | 사건 | 비고 |
|---|---|---|---|
| 16:08:55 | 39 | `T1` `PENDING` | P1 `BOLT_B` 3/3 `FULL` → `SWAP/P1` |
| 16:09:25 | 43 | `T1` `DISPATCHED` → `RUNNING` | `HZ_CELL_1` 잠금 받음 |
| 16:15:54 | 94 | `T2` `PENDING` | P2 `BOLT_A` 3/3 `FULL` → `SWAP/P2`(로봇 한 대라 `T1` 뒤로) |
| 16:29:08 | 194 | **`T1` `SUCCEEDED`** | P1 `CELL_1` → `SHIP_2`, `pick`·`drop` 모두 `FINISHED`. **통합 실행에서 한 번 운반 처음 성공**(지시 → 완료 시뮬 151 s, 실제 약 20분) |
| 16:29:32 | 197 | `T2` `DISPATCHED` → `RUNNING` | `HZ_CELL_2` 잠금 받음 |
| 16:43:33 | 301 | `T2` `FAILED`(`NODE_UNREACHABLE`) → `BLOCKED`, `T3` `PENDING` | `pick` `FINISHED` 뒤 P2를 든 채 `AISLE_B_L`→`TP_SHIP_1` 주행 실패(EF-07). 자동 복구 끔이라 `to_user`. `T3`은 빈 P1 `SHIP_2`→`CELL_1` |
| 16:48:47 | 340 | 사용자 `RETRY T2` → **거절 `BAD_STATE`** | 파레트를 든 채 실패한 작업은 `RETRY` 안 함(설계대로, 단독 S3과 같음) |
| 16:5x | | 실행 끝냄 | 로봇이 P2를 든 채라 이어 갈 수 없음(사람 정리 = 재시작) |

| 수치 | 값 |
|---|---|
| 운반 시도 / 성공 / 실패 | 2 / 1 / 1(`T2` EF-07) |
| 지시 → 완료 | `T1` 시뮬 151 s(실제 약 19분 40초, rtf 약 0.13) |
| 복구 | `RETRY` 1회 → `BAD_STATE`(설계대로). 자동 복구는 끔 |
| 도중 `STOP` | 안 돌림 |

결론: EF-06(들기 시간 초과)은 A 수정으로 풀렸고 한 번 운반이 처음 끝까지 됨. 두 번째 운반은 파레트를 든 채 Nav2 경로 계산 접수 기다림 시간 초과로 막힘(EF-07, B 확인 필요). E는 실패를 `BLOCKED`로 두고 `RETRY`를 설계대로 거절함.

**이 결과로 바꾼 것(2026-12-11, E 결정, A에 알림):** 파레트를 든 채 실패한 작업도 재시도하도록 E 규칙을 바꿈. 작업당 자동 재시도 3회(스위치 켰을 때), 든 작업은 그 로봇에 도착 자리 `drop`만 다시 보냄, 사용자 `RETRY`도 받음([E 상세설계](E담당_중앙에이전트_상세설계.md) §8.2·§8.3 0.5). 단위 시험 351개 통과. 실제 A 연결부가 `drop`만 담은 order를 받는지는 다음 통합 실행에서 확인.

## 6. 12/11 반복 시험 2회차

| 항목 | 내용 |
|---|---|
| 기준 코드·설정 | §5와 같음(`main` `99f15cf`, `gz_timeout_s: 30.0` 로컬 사본, 상한 3). E는 재시도 규칙을 바꾸기 **전** 판으로 실행(§5 끝의 규칙 바꿈은 이 실행 뒤에 빌드) |
| 실행 | 실행 폴더 `logs/integration_20261211_165135`, run `RUN-20261211-165151`, 전체 로그 `logs/integration_run2_gui.log`, Gazebo 화면 켬 |
| 시뮬 속도 | rtf 0.12~0.13 |

| 시각(실제) | 시뮬 s | 사건 | 비고 |
|---|---|---|---|
| 16:56:37 | 38 | `T1` `PENDING` | P1 `BOLT_B` 3/3 `FULL` → `SWAP/P1` |
| 16:57:07 | 42 | `T1` `DISPATCHED` → `RUNNING` | |
| 17:03:46 | 93 | `T2` `PENDING` | P2 `BOLT_A` 3/3 `FULL` → `SWAP/P2` |
| 17:16:33 | 188 | **`T1` `SUCCEEDED`** | P1 `CELL_1` → `SHIP_2`(지시 → 완료 시뮬 146 s, 실제 약 19분 30초) |
| 17:17:05 | 192 | `T2` `DISPATCHED` → `RUNNING` | |
| 17:36:01 | 332 | **`T2` `SUCCEEDED`** | P2 `CELL_2` → `SHIP_1`(시뮬 140 s, 실제 약 19분). 1회차에서 EF-07로 막힌 운반이 이번엔 끝까지 감 |
| 17:36:10 | 333 | `T3` `PENDING` → `RUNNING`(335 s) | `FILL/CELL_1`: 빈 P2 `SHIP_1` → `CELL_1` |
| 17:37:24 | 342 | `T4` `PENDING` | `FILL/CELL_2`: 빈 P1 `SHIP_2` → `CELL_2`(로봇 한 대라 대기) |
| 17:41:20 | 371 | `T3` `FAILED`(`NODE_UNREACHABLE`) → `BLOCKED` | `pick` `FINISHED` 뒤 빈 P2를 든 채 `AISLE_R_F`→`TP_CELL_1` 정밀 도착 navigate 실패, Nav2 「compute_path_to_pose 접수 기다림 시간 초과」(EF-07 두 번째). 바꾸기 전 E라 `RETRY`는 안 보냄(`BAD_STATE`일 것) |
| 17:4x | | 실행 끝냄 | |

| 수치 | 값 |
|---|---|
| 운반 시도 / 성공 / 실패 | 3 / 2 / 1(`T3` EF-07) |
| 지시 → 완료 | `T1` 시뮬 146 s, `T2` 시뮬 140 s(실제 약 19~20분씩, rtf 약 0.12) |
| 교체 한 바퀴(빼기·출하·채우기) | 빼기·출하 2건 성공, 채우기 첫 건에서 막혀 분류 재개까지는 못 감 |

**1·2회차 합계:** 운반 5번 시도, 3번 성공(`T1`×2, `T2`×1), 2번 실패. 실패 2번 모두 EF-07(파레트를 든 채 정밀 도착 navigate에서 Nav2 경로 계산 접수 기다림 시간 초과, B 확인 필요). 3회 중 2회 실행 끝냄, 3회차는 §7.

## 7. 12/11 반복 시험 3회차 (바꾼 재시도 규칙, 자동 복구 켬)

| 항목 | 내용 |
|---|---|
| 기준 코드·설정 | `e/central-agent` `258ce9c`(든 채 실패도 그 로봇에 `drop`만 자동 재시도, 작업당 3회), `gz_timeout_s: 30.0` 로컬 사본, 상한 3, `SET_AUTO_RECOVERY on` |
| 실행 | 실행 폴더 `logs/integration_20261211_174630`, run `RUN-20261211-174643`, 전체 로그 `logs/integration_run3_gui.log`, Gazebo 화면 켬 |
| 시뮬 속도 | rtf 0.13~0.14 |

| 시각(실제) | 시뮬 s | 사건 | 비고 |
|---|---|---|---|
| 17:51:35 | | `T1` `PENDING` | P1 3/3 `FULL` → `SWAP/P1`. 교체 동안 팔이 `PLACE_TABLE_STALE`로 부품을 든 채 멈춤(17:52) |
| 17:52:20 | | `T1` `DISPATCHED` → `RUNNING` | |
| 18:03:17 | | `T1` `ATTACHED` | |
| 18:10:17 | 192 | **`T1` `SUCCEEDED`** | P1 `CELL_1` → `SHIP_2`. 이어 E가 팔 자동 복구 1/1을 보냄 → 18:10:20 「NO_REPLY」(EF-09). C는 실제로 복구했으나 18:10:56 `ARM_TRACKING_ERROR`로 다시 멈춤(EF-11) |
| 18:10:39 | | `T2` `DISPATCHED` → `RUNNING` | `FILL/CELL_1`: 빈 P1 `SHIP_2` → `CELL_1` |
| 18:16:34 | 242 | `T2` `FAILED`(`NODE_UNREACHABLE`) | P1을 든 채 `CELL_1` 직선 줄에서 「Collision Ahead」(EF-10) |
| 18:16:34 | 242 | **결정 `AUTO_RETRY T2`** | 사람 없이 같은 로봇 `amr_1`에 `T2#2`(`drop`만) 지시(18:16:49), 연결부가 받아 `RUNNING` |
| 18:22:16 | 287 | **`T2` `SUCCEEDED`**(시도 2) | 새 재시도 규칙이 실제 연결부에서 처음 통함 |
| 18:22:31 ~ 18:28:22 | 335 | `T3` `GO_TO PARK` `SUCCEEDED` | 로봇 쉼 자리로 |
| 18:29 | | 실행 끝냄 | 팔이 사람 확인 대기라 분류가 멈춰 더 생길 작업 없음 |

| 수치 | 값 |
|---|---|
| 운반 시도 / 성공 / 실패 | 운반 2건(`T1`, `T2`) 모두 성공. `T2`는 1번 실패 뒤 자동 재시도로 성공 |
| 자동 재시도 | 1회 보냄, 1회 성공 |
| 팔 자동 복구 | 1회 보냄, E는 실패로 셈(EF-09), 이어 팔 다시 멈춤(EF-11) |

**결론:** 바꾼 E 재시도 규칙(든 채 실패도 그 로봇에 `drop`만)이 A 연결부와 맞게 동작함을 확인. 이번 실패는 EF-07이 아니라 직선 주행 충돌 감시(EF-10)였음. 분류 팔 쪽 두 문제(EF-09 E, EF-11 C) 때문에 교체 한 바퀴 뒤 분류가 멈춤.

**1~3회차 합계:** 운반 시도(재시도 포함) 8번, 성공 5번, 실패 3번. 실패 3번 중 1번은 자동 재시도로 회복. 실패 원인: EF-07 2번, EF-10 1번.

## 8. 첫 평가 지표 (12/11 반복 시험 1~3회차)

`ros2 run central_agent eval_report logs/integration_20261211_160352/agent_events logs/integration_20261211_165135/agent_events logs/integration_20261211_174630/agent_events --md … --json …`. 결과 파일: `outputs/central_agent/eval/20261211_repeat/report.md`·`report.json`(Git 밖). 실행 3개, 기록 227줄.

| 지표 | 값 | 비고 |
|---|---|---|
| 운반 성공률 | 62.5% (5/8) | 시도 = order 한 번(재시도도 따로 셈). 실패 3번 모두 `NODE_UNREACHABLE`(EF-07 2, EF-10 1) |
| 지시 → 운반 완료 시간 | 중앙값 146 s · 최대 151 s(시뮬, n=5) | 실제 중앙값 약 1136 s(약 19분), rtf 평균 약 0.13 |
| 복구: 이동 로봇 자동 재시도 | 100% (1/1) | 3회차 `T2#2`. 복구 시간 중앙값 45 s(시뮬) |
| 복구: 이동 로봇 사용자 `RETRY` | 0/0 | 1·2회차는 규칙 바꾸기 전이라 보내지 않음 |
| 복구: 분류 팔 자동 | 0% (0/1) | 3회차. E가 2 s에 끊은 것(EF-09, 고침)과 팔 다시 멈춤(EF-11, C) |
| 사용자에게 넘긴 것 | 2건 | 1·2회차 자동 복구 끔(`AMR:SWITCH_OFF`) |
| 충전 대기 지연 | 0번 | 배터리 문제 없었음 |
| 교체 중 분류 멈춤 | BOLT_A·BOLT_B 각 2번 · 합 536 s(시뮬) / NUT 2번 · 합 98 s | 실행을 HOLD 중에 끝내서 끝 구간까지 들어감(끝날 때 HOLD: BOLT_A·BOLT_B·NUT). 교체 한 번 길이는 따로 봐야 함 |
| 개수 반영 처리량 | BOLT_A 13개 · BOLT_B 10개 · NUT 20개, 분당 0.3~0.4개(실제 시간) | 느린 시뮬(rtf 0.13) 기준 |
| 개수 이상 사건 | 5건 `NOT_ACTIVE` | 너트 상자가 10/10 가득 찬(HOLD) 뒤 너트가 더 도착한 것(11·12개째 …). 사람이 `EMPTY_BIN` 하기 전 들어온 너트로 보임, 확인 필요 |

도킹 오차·배터리 부족 실패 수·파레트 최종 자세는 다른 기능(B·A)의 기록으로 잽니다(계획 §10.6). 3회 모두 짧은 실행(교체 1~2바퀴)이라 값은 참고용입니다.

## 9. 12/13 실행 (A 요청 E-24·E-27 수정 반영)

| 항목 | 내용 |
|---|---|
| 기준 코드·설정 | `e/central-agent` `fd32ca1`(= `origin/main` `210f757` + E-24·E-27 수정, PR #444), 통합 실행 파일 기본값(창고 판 `config_warehouse`), 헤드리스, 상한 3(`SET_MAX_COUNT BOLT_A 3`·`BOLT_B 3`), 자동 복구 끔 |
| 실행 | 실행 폴더 `logs/integration_20261213_115050`, run `RUN-20261213-115113` |
| 시뮬 속도 | rtf 0.29~0.35 |

| 시각(실제) | 시뮬 s | 사건 | 비고 |
|---|---|---|---|
| 11:51:13 | 4 | E `START`, 이어 `start_run` → `RUN_STARTED` | 분류 팔이 `HZ_CELL_1` 임대 L1 받음 |
| 11:53:21 | 45 | P1 내림·P2 올림, `T1` `PENDING` | `SWAP/P1/1`(P1 `CELL_1` → `SHIP_2`). P2 구역 `HZ_CELL_2`는 이동 로봇이 쥐지 않아 바로 올림(E-27 조건 안 걸림) |
| 11:53:37 | 50 | `HZ_CELL_1` 이동 로봇에 줌, `T1` `DISPATCHED` → `RUNNING` | 넘김 요청 뒤 분류 팔이 반납 |
| 11:55:43 | | **`pick` 붙임·올림** | 도킹 신호 확인 뒤 붙임(BA-18) |
| 11:56:43 | 107 | P2 내림, 볼트 A·B `HOLD`, `T2` `PENDING` | 셀에 대기 파레트 없음(P1 운반 중) |
| 11:58:27 | | **`drop` 내림·뗌** | |
| 11:58:49 | 147 | **`T1` `SUCCEEDED`**, P1 비움, 같은 판단에 `T2` 배정(`CELL_2` → `SHIP_1`) | 지시부터 실제 약 5분 30초 |
| 11:59:07 | 152 | `T2` `RUNNING` | |

| 수치 | 값 |
|---|---|
| 운반 | `T1` 성공. `T2` 진행 중(이 절을 쓸 때) |
| 구역 잠금 거절(`granted:false`, 사건 기록) | 0건 |
| 분류 팔 `ZONE_LOCK_NOT_GRANTED`(전체 로그) | 0건 |
| `LEASE_MISMATCH`(E-24) | 0건(임대가 만료로 풀린 일이 없었음) |

**결론:**
- E-24·E-27 수정을 넣은 뒤에도 교체·운반이 전처럼 돎을 확인했습니다. 첫 운반은 12/11 반복 시험 1회차(§5)에 이어 이번에도 `pick`·`drop`까지 성공했습니다.
- E-27이 실제로 걸리는 장면(비운 파레트가 셀로 돌아와 이동 로봇이 구역을 쥔 채 올림)과 E-24가 걸리는 장면(옛 임대 번호 갱신)은 이 절을 쓸 때까지 나오지 않았습니다.
- **E-25 순서 재현:** 시뮬 147 s에 P1을 `SHIP_2`에서 비운 같은 판단에 P2 출하가 바깥 `SHIP_1`으로 배정됐습니다. A가 E-25에서 적은 것과 같은 순서라, 비운 P1이 P2 뒤에 갇혀 볼트 보류가 길어질 것으로 봅니다(E 추정, 이어서 확인). 수정은 12/14 시연본 뒤로 미뤘습니다([E 협업 요청](E담당_협업_요청_초안.md) §9 E-25).

