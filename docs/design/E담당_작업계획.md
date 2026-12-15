# E 담당 작업 계획 (12/1~12/16)

문서 버전 0.1 · 계획 초안 · 2026-12-01

| 버전 | 날짜 | 변경 |
|---|---|---|
| 0.1 | 2026-12-01 | 최초 작성. 계획서 2.4 §8·§9의 E 칸을 날짜별 할 일·산출물·완료 기준·막힐 때 대처로 풂 |

기준 문서: [시스템 계획](../architecture/시스템_아키텍처_및_프로젝트_계획.md) §8·§9·§10.6, [E 상세설계](E담당_중앙에이전트_상세설계.md), [E 협업 요청 초안](E담당_협업_요청_초안.md).

**읽는 법.** 날짜마다 「할 일(체크리스트) → 산출물 → 완료 기준 → 기다리는 것 → 막히면」 순서입니다. 시간은 계획서 §1의 가정(주 15~20시간)에 맞춘 어림이며, 실제로 걸린 시간을 §9 진행 기록에 적어 다음 날 계획을 고칩니다. 완료 기준을 못 채운 항목은 원인과 한계를 적고 달성으로 표시하지 않습니다(계획서 §8 규칙).

## 1. 목표와 마감

| 마감 | 계획서가 E에게 요구하는 것 | 이 계획에서의 완료 기준 |
|---|---|---|
| **12/2(수)** | 규칙 기반 배정 설계, 상태·작업 모델 설계, 계약 미결 확정(§8) | 상세설계 0.2(회신 반영), E가 내는 메시지 정의(`msg`·`srv`) 초안 PR, 우선 회신 8건의 결론(확정 또는 「임시안으로 진행」) 기록 |
| **12/6(일)** | 작업 계획(상자 참 → 옮길 작업), 복구 규칙, **기능 단독 동작**(§8) | 가짜 분류 팔·가짜 이동 로봇만으로 「개수 증가 → 꽉 참 → 교체 계획 → `order` → `state` 성공 → 등록부 갱신」 한 바퀴와 실패 → 복구 판단이 돌아감. 단위 시험 통과 |
| **12/9(수)** | 통신·화면 기능과 연동(중앙 → 작업 지시, 화면 복구 승인), 실패 상황 몇 가지로 복구 확인(§9) | 진짜 MQTT 중계·화면 명령으로 시작·정지, 복구 시나리오 4개 이상 실행 기록 |
| **12/10(목)** | 전원 최종 통합(§9) | 분류 → 상자 참 → 계획 → 지시 → 주행·도킹 → 옮김 → 상태 → 복구 흐름 1회 |
| **12/15(화)** | 평가 취합(§10.6 「취합: 중앙 에이전트 기능」) | 지표 표 채움(운반 성공률, 지시→완료 시간, 복구 성공률, 충전 대기 지연) |
| **12/16(수)** | 발표 | E 부분 발표 자료·예비 영상 |

## 2. 한눈에 보기

| 날짜 | 요일 | 단계 | E 핵심 할 일 | 어림 시간 |
|---|---|---|---|---|
| 12/1 | 화 | 조사와 기반 | 설계 0.1·협업 요청·PR #215(완료), 환경 확인, 요청 발송, 메시지 정의 초안 시작 | 4 h |
| 12/2 | 수 | 조사와 기반 | 계약 확정, 메시지 정의 PR, 상세설계 0.2, 패키지 골격 | 5 h |
| 12/3 | 목 | 단독 구현 | 세계 상태 모델(등록부·자리·잠금·놓을 상자 표) + 단위 시험 | 4 h |
| 12/4 | 금 | 단독 구현 | 작업 상태 기계·교체 계획·우선순위·배터리 규칙 + 단위 시험 | 4 h |
| 12/5 | 토 | 단독 구현(주말, 각자 일정) | VDA·ROS 어댑터, 가짜 이동 로봇·가짜 개수 발행기 | 3 h |
| 12/6 | 일 | 단독 구현(주말, 각자 일정) | 복구 규칙, 기록, **단독 동작 확인** | 3 h |
| 12/7 | 월 | 두 담당씩 연동 | 통신·화면(C)과: 시작·정지, 상태 표시, 진짜 MQTT | 3 h |
| 12/8 | 화 | 두 담당씩 연동 | 로봇 실행(A)과: `get_run`·개수·잠금·실제 로봇 연결부 | 3 h |
| 12/9 | 수 | 두 담당씩 연동 | 복구 시나리오 실행, 통합 전 점검 | 3 h |
| 12/10 | 목 | 최종 통합 | 전원 통합 1회 | 4 h |
| 12/11 | 금 | 반복 시험 1차 | 결함 목록, 평가 기록 모으기 | 3 h |
| 12/12~13 | 토·일 | 결함 수정(각자 일정) | E 결함 수정 | 3 h |
| 12/14 | 월 | 오류·복구 시험 | 복구 성공률 측정, **시연본 고정** | 3 h |
| 12/15 | 화 | 리허설 | 평가 취합, 발표 자료, 예비 영상 | 3 h |
| 12/16 | 수 | 발표 | | |

## 3. 조사와 기반 (12/1~12/2)

### 12/1(화) — 오늘

**이미 한 것**
- [x] 계획서·담당 경계 읽기(§2.1, §2.8~§2.8.3, §3, §8~§10.6)
- [x] 상세설계 0.1(`E담당_중앙에이전트_상세설계.md`): 상태·작업 모델, 판단 규칙 초안
- [x] 협업 요청 초안 0.1(`E담당_협업_요청_초안.md`): 14건
- [x] PR #215 올림

**남은 할 일**
1. [x] **협업 요청 발송** (20분) — 완료(2026-12-01): 담당자별 메시지 발송. 메시지 패키지 위치 질문은 협업 요청 EA-06으로 추가
   - 담당자별 줄인 메시지와 PR #215 링크를 팀 채팅에 올림.
   - 우선 회신 8건(EA-01·02·03, EC-01·02, ED-01, EX-01·02)은 **12/2 오후까지** 답을 부탁한다고 적음.
   - 가능하면 12/2에 15~30분 짧은 계약 회의를 잡음(A·C·D만 있어도 됨).
2. [x] **개발 환경 확인** (1시간, 계획서 §2.5) — 완료(2026-12-01): Ubuntu 24.04.5, ROS 2 Jazzy, `eyetoarm_interfaces` 빌드 성공, mosquitto 2.0.18·paho-mqtt 1.6.1(apt) 설치, 서비스 `active`, CLI·paho 주고받기 성공
   - ROS 2 Jazzy 불러오기: `source /opt/ros/jazzy/setup.bash` 뒤 `ros2 --help`가 되는지.
   - 저장소 작업공간 빌드: `cd robot_ws && colcon build --packages-select eyetoarm_interfaces` 성공, `source install/setup.bash` 뒤 `ros2 interface show eyetoarm_interfaces/srv/GetSortRun`이 보이는지.
   - MQTT: `sudo apt install -y mosquitto mosquitto-clients python3-paho-mqtt` → `systemctl is-active mosquitto`가 `active`인지, 터미널 둘로 `mosquitto_sub -t test` / `mosquitto_pub -t test -m hi` 주고받기. 판 확인(계획서 기준 mosquitto 2.0.18, paho-mqtt 1.6.1 — pip 2.x와 사용법이 다름).
   - 결과(판·성공 여부)를 §9 진행 기록에 적음.
3. [x] **분류 쪽 지금 모습 파악** (1시간) — 완료(2026-12-01): `get_run`은 잠금 플래그를 내지 않음, 개수 발행 코드 없음, **너트는 C 도착 확인이 없음** → 협업 요청 0.2 EA-01·EA-03, 상세설계 §4.2·§4.4에 반영
   - `robot_ws/src/eyetoarm_interfaces/srv/GetSortRun.srv`, `action/SortPart.action` 읽기.
   - `robot_ws/src/robot_server_package/robot_server_package/sort_manager.py`에서 `get_run` 서비스와 상자 도착 확인·수량 집계가 어디서 일어나는지 찾음 → EA-01·EA-03 회신이 오면 어디에 붙을지 미리 알기.
   - 가능하면 `scripts/c_stack.launch.py`로 분류를 한 번 돌려 보고 `ros2 service call`로 `get_run` 응답을 직접 확인.
4. [x] **메시지 정의 초안 시작** (1.5시간) — 완료(2026-12-01): 브랜치 `interfaces/e-central-agent-msgs`에 9개 파일(`BinInfo.msg` 추가), `colcon build` 성공, 상세설계 §3.1에 표로 정리 — E가 **내는** 것부터. 이름·필드는 상세설계 §4·협업 요청 EX-01·EC-01·EC-03 그대로.

   | 파일(제안) | 쓰는 곳 | 출처 |
   |---|---|---|
   | `msg/PlaceTable.msg`, `msg/PlaceTableEntry.msg` | 현재 놓을 상자 표 | 상세설계 §4.7, EX-01 |
   | `srv/ZoneLock.srv` (요청 `zone_id`·`requester`·`serial`·`action(ACQUIRE/RELEASE)`·`lease_id` → 응답 `granted`·`lease_id`·`lease_until_ns`·`holder`·`reason`) | 교대 구역 잠금 | 상세설계 §4.6, EX-01 |
   | `msg/ZoneLockState.msg` | 잠금 보유자 발행 | 상세설계 §4.6 |
   | `srv/AgentCommand.srv` (`command`: START/PAUSE/RESUME/STOP/SET_AUTO_RECOVERY/RETRY/CANCEL, `task_id`, `flag`) | 화면 → E | 상세설계 §4.1, EC-01 |
   | `msg/AgentStatus.msg`, `msg/AgentTask.msg`, `msg/PalletInfo.msg` | E → 화면 | 상세설계 §4·§5, EC-03 |

   E가 **받는** 것(개수 토픽, `get_run` 확장, 복구·계획 수정 서비스)은 담당자 A의 몫이라 초안만 메모하고 파일은 만들지 않음.

**산출물:** 발송한 메시지, 환경 확인 기록, 메시지 정의 초안(로컬 브랜치).
**완료 기준:** `eyetoarm_interfaces` 빌드 성공, `mosquitto` 주고받기 성공, 요청 발송.
**막히면:** ROS·Gazebo 설치가 안 되어 있으면 이 PC에서 설치 순서(계획서 §2.5 「설치 및 확인 순서」 2번)를 따르고, 오래 걸리면 판단 코드(순수 파이썬)부터 하도록 12/3 일을 당김 — 판단 코드는 ROS 없이 돌아가게 설계했음(상세설계 §3).

### 12/2(수) — 계약 마감일

1. [x] **회신 모으기와 결론 내기** (1.5시간) — 완료(2026-12-02, 계약 회의는 안 열려 남은 안건은 「임시안으로 진행」). 처음 기록(2026-12-01): 담당자 A 회신 8건(EA-01~06·EX-01·02) 받아 반영, D 답(ED-01~03)은 D 상세설계로 받아 E 회신 기록. 남은 것: 담당자 B(EB-01)·C(EC-01~04) 회신, 결론 표
   - 우선 회신 8건을 아래 표로 정리. 오후 4시까지 회신이 없는 항목은 **E 제안을 임시안으로 진행**한다고 채팅에 알리고 표에 적음(계획서 §8: 계약 미결은 12/2까지).

     | 요청 | 결론 | 회신자·날짜 | 바뀐 점 |
     |---|---|---|---|
     | EA-01 `get_run` 필드 | **확정.** 잠금·복구 9필드와 `lock_cause` 6종을 E 안대로(A 구현 #238) | 담당자 A, 12/1 | 조회 주기만 회의 #1. 그전까지 0.5 s로 구현 |
     | EA-02 복구·계획 수정 서비스 | **확정(A 수정안).** `~/recover_run`(`lock_id`·`initiator`·`auto_recovery_switch`), `~/set_sort_plan`(종류별 `PLACE`/`HOLD`). 교체 중에는 그 종류만 `HOLD`(A 구현 #238) | 담당자 A, 12/1 | 서비스 이름(#2)·거부 사유 이름(#3)·너트 `HOLD` 때 벨트(#8)는 회의 |
     | EA-03 개수 토픽 | **확정(A 수정안).** `BinCount`(`count`·`seq`·종류별 세대·`run_epoch`). 볼트는 상자 도착, 너트는 공급기 감지 때 셈. C를 다시 켜도 이어서 셈(A 구현 #238) | 담당자 A, 12/1 | `seq`·세대 `int64`는 A가 받아들임(#6). 토픽 이름(#2)·보관 깊이(#9)는 회의 |
     | EC-01 시작·정지 명령 | **확정.** MQTT JSON. `eyetoarm/agent/command`·`command_reply`·`status`, QoS 1, `status`만 retained. `request_id` 같으면 한 번만 실행하고 같은 응답 | 담당자 C, 12/1 | C 회신이 E 안과 같음. 회의 #16에서 최종 확인. 상태 예시 #244, `SET_MAX_COUNT` 예시 #245 보냄 |
     | EC-02 MQTT 토픽·형식 | **확정.** VDA 5050 3.0.0, `vda5050/v3/eyetoarm/amr_1/{order,state,instantActions}`, `manufacturer` = `eyetoarm`, `serialNumber` = `amr_1`. `stopCharging`은 `instantActions` | 담당자 C, 12/1 | 브로커 주소·`listener`·인증(#14)은 A·E 실행 환경 기준으로 남음 |
     | ED-01 자리 목록·`STAGE` 자리 | **확정.** 자리 12개 이름 E와 같음. `STAGE`는 종류마다 하나(통로 건너편, 교대 구역 밖). VDA `nodeId` = `slot_id`. 교대 구역은 v0 `HZ_CELL` 하나 | 담당자 D, 12/1(D 상세설계 0.1, 정식 전달 12/2) | 좌표는 D 표로 바꿔야 함. 너트 셀은 너트 안 결정 전까지 `transport: false`. 구역을 자리별로 나눌지는 12/8(#23) |
     | EX-01 놓을 상자 표·잠금 조회 | **확정(A 수정안).** 세대는 부품 종류별. 분류 팔은 임대를 갱신하며 잠금을 쥐고, 넘김 요청을 받으면 한 건 마치고 HOME에서 반납 | 담당자 A, 12/1 | 이름(#2·#3), 1 s 재발행·3 s 오래됨(#4), 임대 20 s(#5)는 회의. 그전까지 E 안 값으로 구현 |
     | EX-02 `actionType` 이름 | **확정.** `pick`·`drop`(VDA 3.0.0 §6.2.3 사전 정의 동작). `actionParameters`에 `loadId` = 파레트 이름 | 담당자 A·C, 12/1 | `loadId`는 A의 새 요청(EA-04 보탬). E order 생성에 넣어야 함 |

     8건 모두 내용은 확정입니다. 「바뀐 점」 칸의 이름·값은 12/2 계약 회의가 열리지 않아 **E 제안을 임시안으로 진행**합니다. 안건별 값은 [협업 요청](E담당_협업_요청_초안.md) §8 결론 칸에 적었습니다(#2 이름은 A 구현과 같음, #4 시계는 SIM_TIME 확정, #9 보관 깊이는 A 값 「상자 수 이상」, #16 화면 연결 확정, #23 교대 구역은 v0부터 자리별).

   - 같은 내용을 협업 요청 초안 각 항목 아래에 「회신」으로 붙이고 버전 0.2로.
2. [x] **메시지 정의 확정과 PR** (1.5시간) — 완료(2026-12-02): 담당자 A가 `eyetoarm_interfaces`에 넣는 데 동의(EA-06), PR #221·#227(`request_id`·`status_seq`). 세대 `int64` 변경도 완료(2026-12-02: `PlaceTableEntry.generation`, `BinInfo.place_table_generation`·`count_seq`)
   - 회신 반영해 12/1 초안을 고침. `colcon build --packages-select eyetoarm_interfaces` 성공 확인.
   - `eyetoarm_interfaces`는 분류 팔 쪽과 같이 쓰는 패키지이므로, 파일을 더하기 전에 담당자 A에게 이 패키지에 넣어도 되는지 확인(안 되면 `central_agent_interfaces` 패키지를 따로 만듦).
   - PR 올림(문서와 분리, 메시지 파일만).
3. [x] **상세설계 0.2** (1시간) — 완료(2026-12-02): 0.2로 올림. C 회신(EC-01~04)·D 답(ED-01~03)·B 회신(EB-01)·A 보탬(`loadId`·`CONNECTION_BROKEN`·오류 이름)·`int64`·충전 끼워 넣기·잠금 우선 시점·너트 N3 처리 반영. 회의가 안 열려 §11·§12 미결 값은 임시안 표시로 고침
   - 결론 표대로 §4·§5·§11·§12를 고침. `STAGE` 자리가 없다고 하면 §5.3 교체 순서를 「빼고 → 가져오기」로 바꿈.
   - 「규칙 기반 배정 설계」가 §6에 다 들어 있는지 다시 확인(이동 로봇 1대 기준 + 2대일 때 가까운 로봇 규칙).
4. [x] **패키지 골격** (1시간) — 완료(2026-12-02): 브랜치 `feature/e-central-agent-skeleton`. `config.py`(설정 읽기·검사, ROS 없음), `agent_node.py`(설정 요약 로그 + tick, `run_once`), 설정 3개(자리 12개·파레트 6개, 파레트 하나에 상자 하나 반영), `test_config.py` 5개 통과, `colcon build` 성공
   - `robot_ws/src/central_agent/` (ament_python): `package.xml`, `setup.py`, 빈 노드 `agent_node.py`가 떠서 로그 한 줄 찍고 끝나는 것까지.
   - 설정 자리: `config/slots.yaml`(ED-01 받기 전엔 임시 자리 6개), `config/thresholds.yaml`(ED-02 임시값), `config/agent.yaml`(tick 1 s, 오래됨 3 s, 배터리 기준 30/60 %).
   - `colcon build --packages-select central_agent` 성공.

**산출물:** 결론 표, 협업 요청 0.2, 상세설계 0.2, 메시지 정의 PR, 패키지 골격.
**완료 기준(계획서 §8 12/2):** 우선 회신 8건 모두 「확정」 또는 「임시안으로 진행」으로 기록됨. 메시지 정의가 빌드됨.
**막히면:** 회의가 안 잡히면 채팅 회신만으로 결론 냄. 담당자 C의 VDA 형식 초안(EC-02)이 늦으면 계획서 §2.8.1 필수 필드 표대로 E 쪽 임시 자료형을 만들고 12/7 연동 때 맞춤.

## 4. 기능 단독 구현 (12/3~12/6)

목표: 다른 담당 없이 E 혼자 「상자 참 → 교체 계획 → 지시 → 결과 반영 → 실패 복구 판단」이 돌아가는 것(계획서 §8 12/6 완료 기준). 판단은 ROS·MQTT 없는 순수 파이썬으로 먼저 만들고 단위 시험으로 검사한 뒤, 마지막에 어댑터로 감쌉니다.

### 만들 파일 (제안)

```text
robot_ws/src/central_agent/
├── central_agent/
│   ├── model.py        # 12/3  세계 상태: Pallet·Bin·Slot·ZoneLock·PlaceTable·사본(ArmView·AmrView)
│   ├── registry.py     # 12/3  개수 반영(seq·세대 검사), 파레트 상태 전이, 자리 점유·예약
│   ├── tasks.py        # 12/4  Task 상태 기계(§5.2), 작업 종료 시 등록부·자리·잠금 갱신(§5.2 표)
│   ├── planner.py      # 12/4  decide(world, now): 막는 조건·우선순위·교체 계획·배터리·잠금(§6·§7)
│   ├── recovery.py     # 12/6  분류 팔 잠금·이동 로봇 실패 복구 판단(§8)
│   ├── vda.py          # 12/5  Task → VDA order JSON, VDA state JSON → AmrView·작업 판정(§5.4)
│   ├── persistence.py  # 12/6  상태 파일 저장·읽기(§9)
│   ├── eventlog.py     # 12/6  jsonl 기록(§10)
│   └── agent_node.py   # 12/5  ROS 노드: 입력 어댑터 → 세계 상태 → tick → 출력 어댑터
├── tools/
│   ├── fake_amr.py         # 12/5  MQTT로 order 받아 정해진 시간 뒤 state 성공/실패 보내는 가짜 로봇
│   └── fake_bin_counts.py  # 12/5  개수 토픽을 일정 간격으로 올리는 가짜 분류 팔
├── config/  slots.yaml · thresholds.yaml · agent.yaml
└── test/    test_registry.py · test_tasks.py · test_planner.py · test_recovery.py · test_vda.py
```

### 12/3(목) — 세계 상태 모델

1. [x] `model.py`: 상세설계 §4의 자료 구조를 `dataclass`로. — 완료(2026-12-03, 브랜치 `feature/e-world-model`) 사본에는 `last_seen` 시각(시뮬 ns)과 `is_stale(now, limit)`.
2. [x] `registry.py`: — 완료(2026-12-03). 담당자 A 회신대로 바꿈: 개수는 C 누적값으로 덮어씀, seq는 C 실행 관리자 하나가 이어서 셈(실행이 바뀌면 다시), 세대는 부품 종류별, 파레트 하나에 상자 하나라 「가장 찬 상자」 규칙 없음, 빈 상자만 `ACTIVE`(교체 취소로 찬 상자를 다시 올리지 않음), `set_max_count`(EC-04) 추가
   - 개수 반영: `seq`가 마지막보다 클 때만, `ACTIVE` 파레트 상자에만, 놓을 상자 표 세대가 옛것이면 이상 사건으로 돌려줌.
   - 채움 정도: 상자별 `NORMAL/NEAR_FULL/FULL`, 파레트는 가장 찬 상자(상세설계 §4.4).
   - 파레트 상태 전이: 허용된 전이만(§4.4 표), 그 밖은 예외.
   - 자리 점유·예약: 한 자리에 두 파레트·두 작업이 겹치지 않음.
   - 놓을 상자 표: `ACTIVE`가 바뀔 때만 세대 +1.
3. [x] `test_registry.py`(최소 10개): — 완료(2026-12-03): 시험 30개(매개변수 포함), 패키지 전체 35개 통과. 중복 `seq` 무시, 순서 뒤바뀜, 비활성 상자 개수 거부, 꽉 참 경계값, 볼트 A만 꽉 찬 파레트, 세대 증가 조건, 자리 이중 예약 거부 등.

4. [x] **12/2 기록의 「다음 날 바꿀 것」 코드** — 완료(2026-12-03). 시험 107개 통과
   - 잠금 우선 시점: `NEAR_FULL` → 「어떤 파레트라도 `FULL`」 또는 「그 구역을 지나는 작업이 실제로 있음」(상세설계 §7). 사용자 결정 대기 작업·파레트는 세지 않음(너트 확인 대기 중 분류 팔을 굶기지 않게).
   - 충전 중 끼워 넣기(§6.3): P1 운반이 기다리고 잔량 > 낮음 기준, 운반 뒤 예상 잔량 ≥ 위험 기준이면 `stopCharging`(`value = SWAP_WAITING`) 뒤 그 운반을 맡김. P3는 끊지 않음.
   - 셀이 먼저 비었는데 미리 가져다 두기가 시작 전이면 취소하고 셀로 바로(P1). 끼워 넣기 뒤 셀이 비어 있는 채로 남던 문제.
   - `PAUSED`·분류 팔 사본 오래됨 중에도 실패 작업을 `BLOCKED`로(화면 `blocked_task_ids`). 상태 설명 README 고침.
   - 고친 버그 2개: `STOPPING`에서 `FAILED` 작업 취소가 예외(전이 `FAILED → CANCELED` 추가, 든 파레트면 `BLOCKED`). `CHARGE`·`GO_TO` 성공 때 도착 자리 예약을 안 풀어 두 번째 충전 배정이 예외.
   - 남은 것: D `layout.yaml` v0(아직 없음)이 나오면 자리·구역 이름과 `transport` 읽기, `lead_count` 계산.
   - [x] **D `layout.yaml` 읽기** — 완료(2026-12-04). 12/2 팀 회의 결정(파레트 하나에 볼트 A·B 상자 둘, 셀 앞자리 둘, N3, 자리별 구역)까지 모델에 반영(E 상세설계 0.3). `lead_count`는 D `bin_thresholds.yaml`이 아직 없어 못 함 — 셀에 대기 파레트를 두는 규칙이라 E 판단에는 안 쓰임(ED-04 회신 2).

**완료 기준:** `python3 -m pytest robot_ws/src/central_agent/test/test_registry.py` 통과.

### 12/4(금) — 작업과 판단 규칙

1. [x] `tasks.py`: — 완료(2026-12-04, 브랜치 `feature/e-tasks-planner`). 상세설계 §5.2 전이(PENDING → ASSIGNED → WAIT_LOCK → DISPATCHED → RUNNING → SUCCEEDED/FAILED → PENDING·BLOCKED·CANCELED). 허용 안 된 전이는 예외. 끝날 때 §5.2 표대로 등록부·자리·잠금 갱신(붙인 뒤 실패면 파레트는 로봇 위로 봄).
2. [x] `planner.py` `decide(world, now) -> list[Decision]`: — 완료(2026-12-04). `apply()`로 반영을 나눔, 교대 구역 잠금 규칙은 `zonelock.py`로 따로. 담당자 A 회신대로: 꽉 찬 종류만 `HOLD`·다른 종류는 `PLACE`, 너트 빼기 작업은 사용자 확인(`BLOCKED`) 뒤, 잠금은 넘김 요청으로 받고 빼앗지 않음. 실패 작업은 12/6 복구 모듈 전까지 모두 사용자 결정 대기.
   - 막는 조건 4개(§6.1) → 아무 결정도 안 냄.
   - `NEAR_FULL` → 빈 파레트 미리 가져다 두기(P3), 잠금 우선을 이동 로봇으로.
   - `FULL` → 놓을 상자 표에서 내림 + 계획 수정안 + 빼기·넣기 작업(P1), §5.3 순서 2~6.
   - 배터리: 예상 소모 어림(자리 좌표 직선 거리 × 0.15 %/m + 시간 × 0.01 %/s, 임시값), 낮음 히스테리시스, 운반 중 낮음이면 끝내고 충전.
   - 로봇 1대에 한 tick 새 작업 최대 1건, 같은 순위면 먼저 생긴 것.
   - **2026-12-04 바뀜(12/2 팀 회의 §12.3, D `layout.yaml` v0, E 상세설계 0.3 §5.3·§7):** 위 교체 규칙은 「파레트 하나에 상자 하나」 때의 것입니다. 지금은 파레트 하나에 볼트 A·B 상자 둘, 셀 앞자리 둘(쓰는 `ACTIVE` + 대기 `STAGED`)입니다.
     - `NEAR_FULL`로는 작업을 만들지 않음(미리 가져다 두기 없음). 빈 셀이 생기면 바로 다음 대기 파레트를 채움(쓰는 파레트가 있으면 P3, 없으면 P1). 빈 파레트는 출하장에서 비운 것 먼저, 없으면 E 임시 `STORE`.
     - `FULL` → 같은 tick에 셀의 대기 파레트로 넘김(볼트 A·B 세대 함께 +1씩, `HOLD` 없음) + 찬 파레트 빼기(P1, 출하장 `SHIP_2` 먼저·`SHIP_1`이 빌 때만). 대기 파레트가 없을 때만 볼트 A·B 둘 다 `HOLD`.
     - 너트는 운반하지 않음(N3): 꽉 차면 표에서 내리고 알림, 사람이 비운 뒤 `EMPTY_BIN`. 옛 「너트 빼기 작업 `BLOCKED`」는 없앰.
     - 잠금 우선은 구역(`HZ_CELL_1`·`HZ_CELL_2`)마다: 그 셀 파레트가 차거나 그 구역 작업이 있을 때만 이동 로봇 우선.
     - 「교체 한 바퀴」 시험은 새 규칙으로 바꿈(`test_full_swap_cycle_follows_team_decision_12_3`).
3. [x] `test_tasks.py`·`test_planner.py`(최소 15개): — 완료(2026-12-04): 시험 38개(매개변수 포함), 패키지 전체 73개 통과. 정상 교체 한 바퀴를 tick으로 돌려 파레트 상태 순서 확인, 막는 조건 각각, 우선순위 경합(꽉 참 vs 충전), 배터리 부족 시 작업 미배정, 잠금 우선 바뀜, 분류 팔이 쥔 잠금을 빼앗지 않음.

**완료 기준:** 단위 시험 통과. 「교체 한 바퀴」 시험이 상세설계 §5.3 표의 단계를 그대로 지남(2026-12-04 새 표 5단계로 다시 확인, 시험 260개 통과).

### 12/5(토) — 어댑터와 가짜 상대

1. [x] `vda.py`: — 완료(2026-12-05). Task → `order`(`pick`·`drop`에 `loadId`), `state`·`connection` → 사본(`apply_state`·`apply_connection`, 필수 필드 빠지면 `StateError`로 거부), 작업 판정 `update_tasks`(받음·붙음·성공·실패: 거부 `WARNING`의 `orderId` 참조, action `FAILED`, `CRITICAL`·`FATAL`, `ACCEPT_TIMEOUT` 10 s, `CONNECTION_LOST` 5 s), 토픽별 `headerId`, `stopCharging` `instantActions`. **A와 맞출 것 2개:** A 연결부는 `instantActions`를 받지 않음(「이번 범위 밖」, `stopCharging`은 C 회신대로 `instantActions`), A 연결부 기본 `manufacturer`·`serialNumber`가 `EyetoArm`·`amr1`(합의는 `eyetoarm`·`amr_1`, A 쪽 「미정」 표시). Task → `order` JSON(필수 필드는 계획서 §2.8.1 표, `actionType`은 EX-02 결론, 설정으로 바꿀 수 있게). `state` JSON → `AmrView` 갱신과 작업 성공·실패 판정(§5.4). `headerId` 증가. 필수 필드 빠진 메시지는 거부하고 기록.
2. [x] `test_vda.py`: 계획서 §2.8.1 필수 필드가 모두 있는지, 성공·실패·수락 시간 초과 판정. — 완료(2026-12-05): 시험 state는 A `build_state`로 만들어 교차 검사, 패키지 전체 121개 통과.
3. [x] `agent_node.py`: — 완료(2026-12-05). 판단·변환은 `core.py`(`AgentCore`, ROS·MQTT 없음, `test_core.py` 10개), 노드는 연결만. MQTT: VDA `state`·`connection` 구독, `order`·`instantActions` 발행, 화면 `command` → `command_reply`, `status` 스냅샷(QoS 1, retained, 1 s). ROS: `BinCount` 구독, `get_run` 주기 조회, `set_sort_plan` 호출(거부·없음이면 다음 tick에 다시), `ZoneLock` 서비스, `PlaceTable`·`ZoneLockState` 1 s 발행. 이름·값은 `agent.yaml`의 `mqtt`·`ros`(12/2 임시안). mosquitto로 띄워 `START` 응답·같은 `request_id` 한 번만 실행·잘못된 `state` 버림·잠금 서비스·표 발행 확인. 화면 상태는 MQTT로만 내고 ROS `AgentStatus` 토픽은 내지 않음(EC-01 확정).
   - 입력: MQTT `state`·`connection` 구독(`paho-mqtt` 1.6 사용법), 개수 토픽 구독(EA-03 결론, 없으면 임시 토픽), `get_run` 주기 호출(EA-01 결론, 확장 전이면 지금 필드만), `AgentCommand` 서비스.
   - 출력: `order` 발행, `PlaceTable` 1 s마다, `ZoneLock` 서비스·`ZoneLockState`, `AgentStatus`.
   - tick 1 s(시뮬 시계 `use_sim_time`). 콜백은 세계 상태에 넣기만, 판단은 tick에서(상세설계 §3).
4. [x] `tools/fake_amr.py`: — 완료(2026-12-05, `central_agent/tools/`, `ros2 run central_agent fake_amr`). 실패 시나리오 `--fail reject|pick|drive`, 다른 order 실행 중이면 `OTHER_ORDER_ACTIVE` 거부, `stopCharging` 받음, last will `CONNECTION_BROKEN`. `order` 받으면 `orderId`를 실은 `state`를 보내고, 설정한 초 뒤 action을 `FINISHED`(또는 시나리오 설정에 따라 `FAILED`)로. 배터리 잔량도 줄임.
5. [x] `tools/fake_bin_counts.py`: — 완료(2026-12-05). **가짜 분류 팔**로 만듦: `get_run`이 없으면 E가 멈추므로 C와 같은 이름(`c_sort_goal_receiver`)으로 `~/get_run`·`~/set_sort_plan`에도 답함. 표의 세대가 바뀌면 0부터, `HOLD`면 세지 않음. 진짜 C와 함께 띄우지 않음. 볼트 A·B·너트 개수를 설정한 간격으로 올림.

**완료 기준:** 노드·가짜 상대를 띄웠을 때 `mosquitto_sub -t 'vda5050/#' -v`로 `order`·`state`가 오가는 것이 보임.
**결과(2026-12-05):** 완료. E 노드·`fake_amr`·`fake_bin_counts`(볼트 A, 1 s마다)·mosquitto로 70 s 돌려 교체 두 바퀴(`order` 10건, `state` 74건, 모두 성공, 경고·예외 없음). 같은 흐름을 메모리 시험 `test_fakes.py`로도 고정(S1 한 바퀴, S2 붙이기 전 실패 → 재시도, S3 든 뒤 실패, 충전 중 끼워 넣기). 패키지 시험 138개 통과.
**막히면:** 주말이라 시간이 부족하면 4·5번을 12/6으로 미루고 1~3번을 먼저 끝냄.

### 12/6(일) — 복구·기록·단독 동작 확인

1. [x] `recovery.py`: — 완료(2026-12-06). 이동 로봇: 붙이기 전 `NODE_UNREACHABLE`·`ACTION_FAILED`만 작업당 자동 재시도 1회(로봇 정상·운전 중·스위치 켬·상한 미만), 나머지는 사용자(넘긴 이유를 결정 `note`에 남김). 분류 팔: C의 `auto_recovery_allowed`·잠금(`run_epoch/lock_id`)당 1회·상한·교대 구역에 로봇 없음일 때 `~/recover_run`(AGENT), 거부·같은 잠금이 남으면 사용자, `LOCK_CHANGED`는 세지 않음. 받아들임 응답 뒤에는 새 `get_run`을 받은 다음 판단(화면에 「사용자 승인 대기」가 잠깐 잘못 켜지던 것 막음). `test_recovery.py` 21개, 패키지 171개 통과. 하네스 S2A·S8·S9 추가, 실제 실행 8/8 통과(`20261202-122809`).
   - 분류 팔: 스위치 꺼짐 → 사용자 대기 표시만. 켜짐 + `auto_recovery_allowed` + 이 `lock_id`에서 처음 + 전체 상한 미만 → 잠금 먼저 잡고 복구 서비스 1회(`initiator = AGENT`). 실패하면 사용자(상세설계 §8.1).
   - 이동 로봇: EA-05 결론(없으면 상세설계 §8.2 표, 회신 전엔 **모두 사용자 전용**으로 두고 자동은 설정으로 켬).
   - `test_recovery.py`: 잠금당 1회, 상한, 스위치 꺼짐, 사용자 전용 원인.
2. [x] `eventlog.py`: — 완료(2026-12-06). 노드를 켤 때마다 `outputs/central_agent/logs/central_agent-<시각>.jsonl`(git에 안 들어감, 노드 매개변수 `event_log_dir`로 바꿈), 줄마다 바로 씀. 사건 `task`(이전→다음·바꾼 쪽·order·시도·`dispatched_ns`)·`decision`·`count`·`zone_lock`(갱신은 뺌)·`recovery`(start·result·to_user)·`robot`(이용 가능 상태, 충전 대기 지연용)·`command`·`vda_drop`. `rtf`는 최근 10 tick의 시뮬 ÷ 실제. 하네스가 시나리오마다 결과 폴더에 기록을 남김(`20261202-124045`: 8/8 통과, 기록에서 운반 성공 수·지시→완료 시간·복구 시작/결과를 뽑아 확인). `test_eventlog.py` 9개, 패키지 180개 통과. 상세설계 §10 사건을 jsonl로, 모든 줄에 `run_id`·`sim_time_ns`·`wall_time`·`rtf`.
3. [x] `persistence.py`: — 완료(2026-12-06). 바뀔 때마다 `outputs/central_agent/state.json`(git에 안 들어감, 노드 매개변수 `state_file`)에 원자적 쓰기(임시 파일 → fsync → 이름 바꾸기). 켤 때: `RUNNING`은 `PAUSED`로(사용자 `RESUME`), 보내기 전 작업은 `PENDING`, 보낸 작업은 로봇 첫 `state`와 맞춤(같은 order면 이어 감, 다르면 `RESTART_MISMATCH` → 사용자, 끝내 안 오면 `CONNECTION_LOST`), 세대·등록부·대시보드 최대 개수·`status_seq`(줄지 않게) 유지. 깨졌거나 설정과 다르면 `.bad-<시각>`으로 옮기고 새로 시작. `test_persistence.py` 10개, 패키지 191개 통과. 하네스 S6(실제로 E 노드를 껐다 켬) 통과.
4. [x] **단독 동작 확인** — 완료(2026-12-06): **S1~S7 모두 통과**, 복구 쪽 S2A·S8·S9도 통과 → 10/10(`20261202-134834`, 아래 표). 하네스 `ros2 run central_agent run_scenarios`(사용법 `robot_ws/src/central_agent/tools/README.md`). 아래 시나리오를 가짜 상대로 돌리고 기록:

   | # | 시나리오 | 기대 결과 |
   |---|---|---|
   | S1 | 볼트 A 개수가 꽉 참까지 오름 | 꽉 참에 가까움에서 빈 파레트 미리 옮김 → 꽉 참에서 표 세대 +1, 빼기·넣기 작업 → 새 파레트 `ACTIVE`, 옛 파레트 비우는 곳 → 개수 0 |
   | S2 | 가짜 로봇이 붙이기 전 도킹 실패 | 작업 `FAILED` → (스위치 켬) 재시도 1회 / (끔) `BLOCKED`, 화면 상태에 사용자 결정 대기 |
   | S3 | 가짜 로봇이 붙인 뒤 실패 | 파레트를 로봇 위로 기록, `BLOCKED`, 자동 재시도 없음 |
   | S4 | 가짜 로봇 끊김(프로세스 종료) | `OFFLINE`, 새 작업 안 냄, 진행 중 작업은 허용 시간 뒤 `FAILED` |
   | S5 | 배터리 낮음 | 운반 끝낸 뒤 `CHARGE`, 충전 중 작업 배정 없음, 회복 기준 넘으면 다시 배정 |
   | S6 | E 재시작 | 상태 파일에서 등록부·세대 복원, 세대 번호 줄지 않음 |
   | S7 | 사용자 `PAUSE`·`STOP` | 새 작업 없음 / 진행 작업 취소 뒤 `OFF` |

   **실행 기록(2026-12-06, `outputs/central_agent/scenarios/20261202-120916/`, 다른 가짜 상대 없이 깨끗한 상태):**

   | # | 결과 | 걸린 시간 | 본 것 |
   |---|---|---|---|
   | S1 | PASS | 24.7 s | 새 상자 P4가 표에 오름(세대 3), P1은 비워져 대기 자리로 |
   | S2 | PASS | 23.7 s | `BLOCKED`(`ACTION_FAILED`), 파레트는 그 자리 → `RETRY` → 교체 끝까지(스위치 끔 쪽) |
   | S3 | PASS | 11.7 s | P4를 로봇 위로 기록, `BLOCKED`(`NODE_UNREACHABLE`), `RETRY` → `BAD_STATE` |
   | S4 | PASS | 15.9 s | 진행 중 강제 종료 → 5.0 s 뒤 `BLOCKED`(`CONNECTION_LOST`), 끊긴 뒤 새 작업 없음 |
   | S5 | PASS | 67.9 s | 25 %에서 시작 → 충전 작업을 먼저 보낸 뒤 교체 끝남 |
   | S6 | PASS | 26.4 s | 빼기 운반(T2) 중 E 재시작 → `PAUSED`로 복원(세대 그대로) → 로봇과 맞춤 `KEPT` → `RESUME` → 교체 끝까지(`20261202-124953`) |
   | S7 | PASS | 23.7 s | T1 진행 중 `PAUSE` → T1은 끝까지, 5 s 동안 새 작업 없음 → `RESUME` → T2 진행·T3 대기일 때 `STOP` → T3 취소, T2 끝난 뒤 `OFF`(`20261202-134834`). 만들면서 고침: 일시정지·정지 중 교대 구역 잠금이 정리되지 않던 것, `OFF` 뒤 잠금이 남던 것. 설계와 다른 점: `STOP`은 로봇 위 작업을 취소하지 않고 끝까지 기다림(`cancelOrder`는 A 연결부 `instantActions` 뒤) |
   | S2A | PASS | 23.7 s | S2의 스위치 켬 쪽: 사용자 대기 없이 자동 재시도 1회 → 교체 끝까지(`20261202-122809`) |
   | S8 | PASS | 24.0 s | 분류 팔 잠김(`PURGE_FAILED`) → E가 `~/recover_run` 1회 → 풀림 → 교체 끝까지 |
   | S9 | PASS | 5.9 s | 자동 복구 실패(`RECOVERY_FAILED`) → 다시 안 함, 「사용자 승인 대기」 |

**산출물:** 위 파일들, 시나리오 실행 기록(§9 진행 기록 또는 `data/central_agent/` 로그), PR.
**완료 기준(계획서 §8 12/6):** S1이 끝까지 돌고, S2~S7 중 실패한 것은 원인을 적음. 단위 시험 전부 통과.
**막히면:** 우선순위는 S1 > S2·S3 > S5 > S4 > S6·S7. 12/6에 S1이 안 돌면 12/9 통합 전 점검에서 E를 빼지 않도록 12/7 오전을 S1에 씀.

## 5. 두 담당씩 연동 (12/7~12/9)

| 날짜 | 상대 | 할 일 | 완료 기준 |
|---|---|---|---|
| 12/7(월) | 담당자 C(통신·화면) | 가짜 로봇 → 진짜 MQTT 중계·토픽 앞부분(EC-02)으로 바꿈. 화면에서 `START`/`PAUSE`/`STOP`·자동 복구 스위치(EC-01). 화면에 `AgentStatus`(작업·파레트·잠금·사용자 대기) 표시(EC-03). 화면 복구 승인 → E `RETRY` | 화면 버튼으로 S1이 시작·정지됨, S2의 사용자 승인이 화면에서 됨 |

**12/7 준비 (2026-12-04 확인)**

- **브로커:** 이 컴퓨터에서 Windows → WSL `127.0.0.1:1883` 접속됨(`Test-NetConnection` True). mosquitto는 기본 설정(localhost만)이고 WSL localhost 전달로 붙음. C도 12/1·12/3에 같은 방식으로 확인함(C GUI 상세설계 §10).
- **화면 쪽 남은 것(C):** 대시보드는 지금 `eyetoarm/agent/status`를 받기만 하고 E 명령(`eyetoarm/agent/command`)은 보내지 않음(`agent_mqtt.py` 구독만, 버튼은 TCP 1.2로 C 실행 관리자에 감). 12/7 완료 기준에는 화면이 `START`·`PAUSE`·`STOP`·`RETRY`·`CANCEL`을 보내야 함. 그리고 2026-12-04 상태 모양 변경(`pallets[].bins`)으로 `logistics.py` 108~112행을 고쳐야 함(EC-06).
- **E 쪽 도구:** `ros2 run central_agent agent_cmd <명령>`·`agent_cmd status [--watch]` — 화면과 같은 JSON으로 명령을 보내고 응답·상태 요약을 찍음(화면 없이 E 확인, 화면 연동 때 「E는 받았는데 화면이 못 보여 주는지」 나눠 보기). 실제 실행 확인: `START` → 상태 요약 → `PAUSE` → 없는 작업 `RETRY`는 `UNKNOWN_TASK`.
- **12/7 순서(제안):** ① `ros2 launch central_agent standalone.launch.py`(E + 가짜 로봇 + 가짜 분류 팔) ② Windows 대시보드를 `--mqtt-status --mqtt-host 127.0.0.1`로 붙여 상태 표시 확인 ③ 화면 버튼 `START` → `agent_cmd status`로 E가 받았는지 대조 ④ `fake_amr --fail pick`으로 S2 → 화면에서 `RETRY` ⑤ `PAUSE`·`STOP`.
- **찾은 문제(고칠 것):** 일시정지 중에는 E가 판단을 하지 않아, 쓰는 파레트의 상자가 차도 표에서 내리지 않음 → 분류 팔이 찬 상자에 계속 놓음(실제 실행에서 볼트 A 21·22·23개). 로봇을 움직이지 않는 표 내리기·대기 파레트로 넘기기·`HOLD`는 일시정지 중에도 해야 함.
| 12/8(화) | 담당자 A(로봇 실행) | 가짜 개수 → C 실행 관리자 개수 토픽(EA-03). `get_run` 확장 필드 읽기(EA-01). 분류 팔이 놓을 상자 표·잠금 조회를 씀(EX-01). 가능하면 진짜 이동 로봇 연결부(EA-04)와 `order` 1건 | 실제 분류로 개수가 오르고 등록부에 반영됨, 분류 팔이 잠금을 요청·반납함 |
| 12/9(수) | 전원(점검) | 복구 시나리오: ① 이동 로봇 도킹 실패 ② 붙인 뒤 실패 ③ 분류 팔 자동 허용 잠금(스위치 켬) ④ 분류 팔 사용자 전용 잠금 ⑤ E 끊김 시 분류 팔 멈춤. **통합 전 점검**: E가 혼자 S1을 돌리는지 | 시나리오 4개 이상 실행 기록. 점검 통과(못 하면 계획서 §9 규칙대로 12/10 통합에서 빠짐) |

담당자 B(인식·주행)·D(지도·좌표)와는 직접 연동 칸이 없지만, 12/8까지 놓을 상자 표를 B가 읽는지(EB-01), 자리 목록·기준값이 실제 값으로 바뀌었는지(ED-01·02) 확인합니다.

## 6. 통합·시험·발표 (12/10~12/16)

| 날짜 | 할 일 | E 산출물 |
|---|---|---|
| 12/10(목) 최종 통합 | 전체 흐름 1회. E는 실행 순서(브로커 → 분류 → 이동 로봇 → E → 화면)와 E 설정을 미리 정리해 둠 | 통합 실행 기록, E 결함 목록 |
| 12/11(금) 반복 시험 1차 | 운반 반복(§10.6 시나리오당 20회 목표였으나 **12/11 결정: 시나리오당 3회**, 시험용 상자 상한 3. 한 번 운반이 실제 10분 이상이라). 기록이 빠짐없이 남는지 | 결함 목록, 첫 지표 값 |
| 12/12~13(주말) 결함 수정 | E 결함 수정, 단위 시험 다시 돌림 | 수정 PR |
| 12/14(월) 오류·복구 시험 | 복구 성공률(실패 종류마다 5~10회), **시연본 고정**(이후 E 코드는 결함 수정만) | 복구 지표, 고정 커밋 |
| 12/15(화) 리허설 | **평가 취합**: jsonl에서 §10.6 표 채우는 스크립트(운반 성공률, 지시→완료 시간 중앙값·최대(시뮬 초 + 실제 초·배율), 복구 성공률, 충전 대기 지연). 횟수 규칙(20회 전부 성공이어도 「실패율 약 15 % 이하」까지만) 적용. 발표 자료 E 부분, 예비 영상 — **스크립트는 2026-12-04에 만듦**(`ros2 run central_agent eval_report <기록 폴더> --md 표.md --json 숫자.json`). 12/15에는 실제 실행 기록으로 돌려 표만 채움 | 평가 표, 발표 슬라이드 E 부분 |
| 12/16(수) 발표 | 문제가 생기면 녹화 영상·시험 기록으로 설명 | |

## 7. 기다리는 것과 없을 때 대처

| 필요한 것 | 누구 | 언제까지 | 없으면 |
|---|---|---|---|
| `get_run` 잠금 필드(EA-01) | 담당자 A | 12/2 결정, 12/8 구현 | 분류 팔 잠금을 「모름」으로 보고 자동 복구 안 함, 잠금은 팔 → 로봇으로 넘기지 않음 |
| 복구·계획 수정 서비스(EA-02) | 담당자 A | 12/2 결정, 12/8 구현 | 표에서 항목 비우기만(분류 팔은 오래됨 규칙으로 멈춤) |
| 개수 토픽(EA-03) | 담당자 A | 12/2 결정, 12/8 구현 | `fake_bin_counts.py`로 계속 |
| 로봇 연결부(EA-04) | 담당자 A | 12/6 단독, 12/8 연동 | `fake_amr.py`로 계속 |
| 이동 로봇 자동 복구 범위(EA-05) | 담당자 A | 12/6 | 모두 사용자 전용 |
| 시작·정지 명령 경로(EC-01) | 담당자 C | 12/2 | 실행 인자·`ros2 service call`로 시험 |
| MQTT 토픽·형식(EC-02) | 담당자 C | 12/2 | 계획서 §2.8.1 필수 필드로 임시 |
| 화면 상태(EC-03) | 담당자 C | 12/6 | E 제안대로 발행 |
| 자리 목록·`STAGE`(ED-01) | 담당자 D | 12/2 | 임시 자리 6개, `STAGE` 있다고 가정 |
| 교체 기준값(ED-02) | 담당자 D | 12/6 | 임시값(예: 상자당 최대 10, 꽉 참 10, 가까움 8) |
| 경로 길이(ED-03) | 담당자 D | 12/6 | 직선 거리 |
| 놓을 상자 표 관측(EB-01) | 담당자 B | 12/6 | E 쪽 영향 없음(표만 냄) |

## 8. 위험과 대응

| 위험 | 신호 | 대응 |
|---|---|---|
| 새로 합류해 환경 설치가 늦어짐 | 12/1 안에 `colcon build` 실패 | 순수 파이썬 판단 코드(12/3~12/4 일)를 먼저, 설치는 다른 담당에게 물어 병행 |
| 계약 회신 지연 | 12/2 오후까지 회신 없음 | 임시안으로 진행하고 채팅에 알림. 어댑터 이름·필드는 설정·한 파일에 모아 바꾸기 쉽게 |
| 상대 기능 지연(로봇 연결부·주행) | 12/6에 상대 단독 동작 안 됨 | 가짜 상대로 E는 계속 시험. 통합에서는 계획서 §9 규칙대로 빠진 기능만 빼고 E 흐름은 가짜로 시연 가능하게 |
| 범위가 커짐(2대 로봇, 감지 기반 빈 자리 등) | 새 요구 | 1대·자리 표 기준 유지(계획서 확정), 넓히는 것은 12/10 뒤에만 검토 |
| 시뮬 배율 변화로 시간 판정 흔들림 | 수락 시간 초과가 자주 남 | 시간 판정은 시뮬 시각, 허용 시간은 한 번 운반 시간을 잰 뒤 정함(상세설계 §12) |
| 주말 작업 시간 부족 | 12/5 일이 밀림 | 12/5 4·5번을 12/6으로, 12/6 시나리오는 S1·S2·S3 먼저 |

## 9. 진행 기록

매일 끝날 때 한 줄씩 적습니다.

| 날짜 | 한 것 | 걸린 시간 | 못 한 것·이유 | 다음 날 바꿀 것 |
|---|---|---|---|---|
| 12/1 | **12/1 할 일 4개 모두 완료.** ① 문서: 상세설계 0.1(상태·작업 모델, 판단 규칙, §3.1 메시지 표, 담당자 A 회신·C GUI·A 코드 검토 반영), 협업 요청 0.2(16건, EA-06·EC-04 추가, A 회신·D 답과 E 회신 기록), 작업계획 0.1. ② 환경 확인: Ubuntu 24.04.5, ROS 2 Jazzy, `eyetoarm_interfaces` 빌드, Gazebo·MoveIt 패키지, mosquitto 2.0.18·paho-mqtt 1.6.1(apt) 주고받기 성공. ③ 분류 쪽 코드 파악(main `9077f8a`): `get_run`에 잠금 원인 없음, 개수 발행 코드 없음, 너트는 C 도착 확인 없음 → EA-01·EA-03 보강. 팀 회의에서 상자 최대 개수 기본값 10 결정. ④ 협업 요청 발송. 같은 날 담당자 A가 EA-01~06·EX-01·02에 회신(계획 v2.5: 파레트 하나에 상자 하나, 종류별 세대, 너트는 공급기 감지) → 상세설계·메시지 반영. ⑤ 담당자 C GUI 상세설계 확인: 대시보드가 Windows 앱이라 화면 ↔ E를 MQTT 경유로 제안(EC-01~04), `request_id`·`status_seq` 추가. ⑥ 담당자 D 지도·좌표 상세설계 확인: ED-01~03 답을 받아 E 회신 1~8 기록(이름·좌표는 D 안, `lead_count` 동의, 세대 `int64` 제안, 충전 중 끼워 넣기, 자리별 구역·너트 N3 질문). ⑦ 메시지 정의 초안 9개(`BinInfo.msg` 추가), `colcon build` 성공. | | 분류를 실제로 돌려 `get_run` 응답 보기(「가능하면」 항목): 코드 읽기로 충분했음. 담당자 B·C 회신 없음(EB-01, EC-01~04). D 답은 문서로만 받음(정식 전달 12/2). 브랜치 정리: 팀 저장소의 D 브랜치(`codex/gui-tcp-gimbal`)가 E 작업이 든 main과 같아진 것을 발견 → D가 직접 정리하기로 함. 사용자 브랜치는 팀 저장소 `e/central-agent` 하나로 정하고, 커밋 → push → PR → main merge 순서로 함 | 12/2 계약 회의에서 정할 것: 조회 주기, 토픽·서비스 이름, 임대 시간, 1 s·3 s, 세대 `int64`, 너트 안(N1~N3)과 너트 `HOLD` 때 벨트, 교대 구역 수, 화면 ↔ E 연결(MQTT). 회신 정리·결론표, 메시지 정의 PR, 상세설계 0.2, 패키지 골격 |
| 12/2 | **계약 마감일 일을 끝냄(회의는 안 열려 임시안으로 진행).** ① main 받기: PR #235~#243(A AMR 연결부·분류 잠금·`BinCount`, B Nav2·색 상자 관측, C GUI·VDA 예제, 회신 문서)을 `e/central-agent`에 반영. ② 회신 정리: 우선 회신 8건 결론표 채움(모두 내용 확정, 남은 이름·값은 회의 안건 번호로, #247). B 회신 EB-01을 협업 요청서로 옮김(동의, 안건 #22 확정, #249). ③ 담당자 C 요청 처리: `eyetoarm/agent/status` 스냅샷 예시 3개와 설명(#244), `SET_MAX_COUNT` 요청·응답 예시(#245). PR 댓글로 C(`@jdsfz`)에게 알림. ④ 메시지 정의 확정: A 동의(EA-06)로 `eyetoarm_interfaces`에 넣음(PR #221·#227, `request_id`·`status_seq`), `PlaceTableEntry.generation`, `BinInfo.place_table_generation`·`count_seq`를 `int64`로(안건 #6 확정, `colcon build` 확인, #250). ⑤ 패키지 골격: `central_agent`(ament_python), `config.py`(설정 읽기·검사, ROS 없음), `agent_node.py`(설정 요약 로그 + tick), 설정 3개, `test_config.py` 5개 통과, `colcon build` 성공. ⑥ 상세설계 0.2: C·D·B 회신, A 보탬(`loadId`·`CONNECTION_BROKEN`·오류 이름), 충전 중 끼워 넣기, 잠금 우선 시점 늦추기, 너트 N3 처리(#251). ⑦ 계약 회의가 열리지 않아 협업 요청 §8 결론 칸 23개를 채움: 서면 회신으로 정해진 것은 「확정」(#11~13·16·18, 일부 #4·9·10), 나머지는 E 제안을 「임시안으로 진행」(#9 보관 깊이만 A 값). 결론표·상세설계 §11·§12도 같게. 회의 자료(Claude Docs)를 만들고 PDF로 개인 폴더에 저장. ⑧ 교체 한 번의 작업들이 `plan_id`가 갈라지던 버그 고침(#246). | | 담당자 B·C 회신은 서면으로만 받음(회의 안 열림) | 팀 채팅에 「임시안으로 진행」 알림(특히 D: 교대 구역 자리별 #23·`transport` #24, A: 깊이 #9). 12/3: 세계 상태 모델·등록부 + 회의 뒤 E 코드 반영(구역·node 이름 `HZ_CELL`·`slot_id`, D 좌표·`lead_count`, 충전 중 끼워 넣기, 잠금 우선 시점을 「꽉 참」으로, 자리별 구역, `transport: false`) |
| 12/3 | **세계 상태 모델·등록부 완료.** ① `model.py`(상태 자료 구조, 사본 `last_seen`·`is_stale`), `registry.py`(개수 반영·seq·세대, 파레트 상태 전이, 자리 점유·예약, `set_max_count`) — 담당자 A 회신대로(개수는 C 누적값으로 덮어씀, 세대는 부품 종류별, 파레트 하나에 상자 하나). `test_registry.py` 30개, 패키지 전체 35개 통과. ② 12/2 기록의 「다음 날 바꿀 것」 코드(#253): 잠금 우선을 「`FULL` 또는 구역 작업이 실제로 있음」으로(사용자 대기 작업은 세지 않음), 충전 중 「꽉 참」 운반 끼워 넣기(`stopCharging` `SWAP_WAITING`), 셀이 먼저 비면 미리 가져다 두기를 취소하고 셀로 바로, `PAUSED` 중 실패도 `BLOCKED`로. 시험 중 찾은 버그 2개 고침: `STOPPING`에서 `FAILED` 취소 예외, `CHARGE`·`GO_TO` 성공 뒤 자리 예약이 남음. 시험 107개 통과. C용 상태 README의 `PAUSED` 설명을 고치고 PR #253 댓글로 C(`@jdsfz`)에게 알림. | | D `layout.yaml` v0이 아직 없어 자리·구역 이름 읽기와 `lead_count` 계산은 못 함. | `tasks.py`·`planner.py`(작업 상태 기계·교체 계획·우선순위·배터리 규칙) |
| 12/4 | **`tasks.py`·`planner.py` 완료(작업 상태 기계·교대 구역 잠금·판단 규칙, 「교체 한 바퀴」 시험 통과), 담당자 A 코드 검토 E-01~E-08 모두 수정(옛 실행 메시지 버림, 검사 먼저 하고 바꾸기, 상태별 자리 종류, D 값 보관, 하한 1 등), PR #215~#231 병합.** 이어서 main 받기, A 코드 검토 이슈 #281~#286 고침(PR #316 merge, 이슈 자동으로 닫힘), D `layout.yaml`·12/2 팀 회의 결정을 코드에 반영.** ① main 받기(#301~#315: B 도킹·D 강의실 지도·A 파레트·로봇 높이). 협업 문서 충돌은 C 회신과 E EC-05를 둘 다 살림. ② 이슈 #281(설정에 없는 로봇이 상태 파일에 있으면 노드 종료 → 새로 시작), #282(같은 tick 자동 복구 상한 초과), #283(다시 켠 직후 로봇 위치 모르는데 구역 잠금 풂), #284(`use_sim_time`에서 `/clock` 전 복원 → `CONNECTION_LOST`, 노드가 `/clock` 뒤 복원·시작), #285(상태 파일·기록 쓰기 오류에 노드 종료 → 남기고 계속), #286(오래된 팔 사본으로 팔 잠금 풂). 이슈 재현 그대로 회귀 시험 11개(`test_issues_281_286.py`), #285에 「상태 표시는 EC-03 변경이라 안 함」 댓글. ③ **D `layout.yaml` v0 직접 읽기**(`config.py`), E `slots.yaml`은 임시 자리·자리 규칙·상자 모델·처음 배치만. ④ **모델 바꿈(12/2 팀 회의 §12.3):** 파레트 하나에 볼트 A·B 상자 둘(`Pallet.bins`), 셀 앞자리 둘(쓰는 `ACTIVE` + 대기 `STAGED`), 하나라도 차면 같은 tick에 대기 파레트로 넘김(HOLD 없음), 찬 파레트는 출하장(`SHIP_2` 먼저, `SHIP_1`이 빌 때만), 빈 셀은 출하장의 비운 파레트 → 없으면 E 임시 `STORE_1`·`STORE_2`, 너트는 운반 안 함(꽉 차면 알림 + `EMPTY_BIN`), 구역 `HZ_CELL_1`·`HZ_CELL_2`·잠금 우선은 구역마다(옛 「어떤 파레트라도 FULL이면 모든 구역 AMR 우선」은 넘어간 셀에서 팔을 막아 고침). 상태 파일 판 2. ⑤ 메시지 `PalletInfo`(`bins[]`·`fill`)·`AgentCommand`(`EMPTY_BIN`) 고침, `colcon build` 확인. C용 상태 예시 셋·README·`EMPTY_BIN` 예시 다시 만듦. ⑥ 시험 260개 통과(모델 변경 시점), 하네스 실제 실행(E 노드·가짜 로봇·가짜 분류 팔, MQTT) S1~S9 **10/10 통과**(`20261204-085939`). ⑦ 문서: E 상세설계 0.3, 협업 요청 EA-07·EC-06·ED-04(D DE-01~05 회신), §8 #7·#21·#23 결론. ⑧ 12/7 준비: Windows → WSL 브로커 접속 확인, 화면 대신 명령·상태를 보는 `agent_cmd`(실제 실행 확인), 대시보드가 아직 E 명령을 보내지 않음·`bins` 변경으로 `logistics.py` 고칠 곳을 EC-06에 적음(§5 「12/7 준비」). 일시정지 중 찬 상자를 표에서 내리지 않는 문제 찾음. ⑨ 12/15 평가 취합 `eval_report`(jsonl → §10.6 표, Markdown·JSON) 미리 만듦, 오늘 시나리오 기록 11개로 실행 확인. 시험 281개 통과. | | 실제 로봇 연동에서 E 임시 STORE로는 못 감(A node 표·B 도킹 자리에 없음) → D가 보관 자리를 정해야 함(ED-04). `lead_count` 다시 계산은 D(12/6). P3·P4 Gazebo 파레트 모델 없음. 화면이 `pallets[].bins`로 바뀌어야 함(EC-06). | A에게 「팔은 표 `slot_id`의 구역을 잡음」 확인(EA-07). C 회신(EC-06) 보고 `EMPTY_BIN` 이름 확정 |
| 12/5 | **어댑터·가짜 상대 완료, 하네스로 S1~S5 통과.** ① `vda.py`: Task → VDA `order`(`pick`·`drop`에 `loadId` = Gazebo 파레트 모델 이름, A 로봇 쪽 검사 함수로 교차 시험 #248), `state`·`connection` 읽기와 작업 판정(거부 `WARNING` 참조·`CRITICAL`·`ACCEPT_TIMEOUT`·`CONNECTION_LOST`), `headerId`, `stopCharging` `instantActions`(#256). A 코드를 읽다 찾은 2건(A 연결부가 `instantActions`를 받지 않음, 기본 `manufacturer`·`serialNumber`가 `EyetoArm`·`amr1`)을 PR #256 댓글로 A(`@didgustmd23`)에게 알림. ② `core.py`(ROS·MQTT 없는 판단·변환) + `agent_node.py`(MQTT·ROS 연결)(#257). ③ 가짜 이동 로봇 `fake_amr`·가짜 분류 팔 `fake_bin_counts`(#258): 노드와 mosquitto로 70 s, 교체 두 바퀴, 12/5 완료 기준 채움. ④ 실행·시험 하네스: `standalone.launch.py`(한 번에 띄우기), `run_scenarios`(시나리오마다 세 프로세스를 띄워 MQTT 상태로 판정, 결과 `outputs/central_agent/scenarios/`), 판정 `scenarios.py`를 메모리 시험 `test_harness.py`로도 검사. ⑤ 단독 동작 확인 S1~S5 실제 실행 5/5 통과(`20261202-120916`, 로그에 경고·예외 없음). 시험 145개 통과. | | `lead_count` 계산(D 파일 아직 없음). `P4`~`P6`은 Gazebo 파레트 모델이 없어 `loadId`가 파레트 이름이 됨(A·D와 정할 것). | `recovery.py`·`eventlog.py`·`persistence.py`, S2A·S6~S9, A 회신(`instantActions`·토픽 값) 확인 |
| 12/6 | **복구·기록·저장 완료, 단독 동작 S1~S9 10/10 통과.** ① `recovery.py`: 이동 로봇 붙이기 전 실패 자동 재시도 1회, 분류 팔 `~/recover_run` 잠금당 1회, 실행 전체 상한 공유. 가짜 분류 팔에 잠금·`~/recover_run` 흉내를 더하고 하네스에 S2A·S8·S9 추가 → 8/8(`20261202-122809`). 시험 171개. ② `eventlog.py`: jsonl 사건 기록(§10, 평가 §10.6 재료), 시나리오마다 기록을 남겨 8/8(`20261202-124045`). 시험 180개. ③ `persistence.py`: 상태 파일 원자적 저장·복원(켜지면 `PAUSED`, 보낸 작업은 로봇과 맞춤), 하네스 S6(E 노드를 실제로 껐다 켬) 추가 → 9/9(`20261202-124953`). 시험 191개. ④ 하네스 S7(`PAUSE`·`RESUME`·`STOP`) 추가, 만들면서 일시정지·정지 중 교대 구역 잠금 정리와 `OFF` 때 잠금 초기화를 고침 → **10/10 통과**(`20261202-134834`), 12/6 「기능 단독 동작」 완료 기준 채움. 시험 195개. C용 `SET_MAX_COUNT` 설명의 「재시작하면 10으로」를 「유지됨, `PAUSED`로 시작」으로 고침. ⑤ 담당자 A 코드 검토 이슈 #261 고침: 로봇 2대일 때 같은 tick에 취소한 「미리 가져다 두기」를 놀던 로봇에 다시 배정해 `TaskError`로 노드가 죽던 것(#271로 따로 올려 merge, 이슈 자동으로 닫힘). 시험 197개, 하네스 S1·S2·S6·S7 다시 통과(`20261202-140139`). ⑥ 이슈 #262~#269 고침: #262 형식이 틀린 VDA `state`·`connection`은 `StateError`로 버림, #263 화면 명령의 문자열이 아닌 필드는 `BAD_COMMAND`, #264 서비스 요청 시간 초과(`calls.py`, `service_timeout_s` 2 s), #265 MQTT로 못 보낸 order는 같은 `orderId`로 다시, #267 `RETRY`가 `CHARGE`·`GO_TO`의 로봇을 지우지 않음, #266 충전 중이 아닌 로봇 배정 뒤 남은 「꽉 참」 운반이 있을 때만 충전 멈춤, #268 가짜 로봇 메시지 큐, #269 `run_id`를 `RUN-<날짜>-<시각>`으로. 이슈마다 재현 그대로 회귀 시험. 시험 232개, 하네스 10/10(`20261202-142715`). | | `STOP`은 로봇 위 작업을 취소하지 않고 끝까지 기다림(설계 「취소 요청」과 다름, `cancelOrder`는 A 연결부 `instantActions` 뒤). 분류 팔 복구 전 교대 구역은 「로봇이 구역에 없을 때까지 기다림」으로 구현(계약 미결 「동시 복구」 — A와 확인할 것). D `layout.yaml` v0이 아직 없음. | main 받기, D `layout.yaml`·12/2 팀 회의 결정 반영, 12/15 평가 취합 스크립트 미리, A 회신 확인 |
| 12/7 | **일시정지 중에도 찬 상자를 표에서 내림.** `planner.decide`가 `PAUSED`일 때 표·파레트 상태만 바꾸는 결정(내리기·대기 파레트 올리기·`HOLD`·너트 알림)은 하고, 운반 작업·잠금 허가는 만들지 않음. 다시 시작하면 찬 파레트 빼기가 이어짐(시험 2개 추가, 「PAUSED면 결정 없음」 시험을 OFF 전용으로 바꿈). 하네스 시나리오 S7A(일시정지 중 상자가 꽉 참) 추가: 고치기 전 코드에서는 실패, 고친 뒤 통과(`20261207-094119`). 시험 283개, 하네스 11개(S1~S9·S2A·S7A) 통과. `agent_cmd`로 `START`·`PAUSE`·`RESUME`·`STOP` 응답과 없는 작업 `RETRY`의 `UNKNOWN_TASK` 거절 확인. 협업 요청 EA-08(`STOP`에 `cancelOrder` 쓰기)·EC-07(화면 연동 확인)·ED-04 후속(`layout.yaml` v1 날짜) 추가. PR #333·#334 merge. | | **12/7 완료 기준 못 채움:** 「화면 버튼으로 S1 시작·정지, 화면에서 S2 사용자 승인」은 Windows 대시보드가 필요해 E 혼자 확인 못 함 → **C 확인 대기**(EC-07 확인 목록 5개). 달성으로 표시하지 않음. `STOP`이 로봇 위 작업을 취소하지 않는 점은 A 회신(EA-08) 뒤. | C 확인 결과로 E 쪽·화면 쪽 원인 나누기. 12/8 A 연동: 개수 토픽·`get_run`·잠금·실제 연결부 `order` 1건, EA-08 회신 뒤 `cancelOrder` 구현 |
| 12/8 | **EA-08 구현(`STOP`에 `cancelOrder`).** `STOP`(`STOPPING`) 중 로봇이 하고 있는(`RUNNING`) 작업이 있으면 그 `orderId`로 `instantActions` `cancelOrder`를 로봇마다 한 번 보냄(`core._send_cancel_orders`, `vda.build_cancel_order`). `state.instantActionStates`의 그 `actionId`(`AmrView.instant_states`)가 `FINISHED`가 될 때까지 그 로봇의 작업은 판정하지 않음(취소 중엔 남은 action이 먼저 `FAILED`로 보이므로, A 회신). `FINISHED`면 최종 `loads`로 한 번 판정(`vda.finish_cancel`): 이미 끝났으면 성공, 아니면 `FAILED`(`CANCELED_BY_STOP`) → 기존 `STOPPING` 규칙이 `CANCELED`(파레트 든 채면 `BLOCKED`)로 정리. `FAILED`(`NO_ORDER_TO_CANCEL`)·시간 초과(`amr.cancel_timeout_s`, 임시 30 s)는 평소 판정으로, 보내지 못하면 다음 tick에 다시, 같은 order에 거듭 보내지 않음. 가짜 로봇에 `cancelOrder` 추가, S7 시나리오를 새 동작으로 고침. 시험 12개 추가(`test_cancel_order.py`), central_agent 시험 294개 통과. **EA-01·EA-03은 새로 짤 코드 없이 확인만 함:** A의 `GetSortRun.srv`(확장 필드 9개)·`_get_run`과 `BinCount` 발행자(`/c_sort_goal_receiver/bin_count`, RELIABLE·TRANSIENT_LOCAL)가 이미 있고 E도 같은 이름·QoS로 읽음. 실제 rclpy 통신으로 응답 필드 13개가 `world.arm`에 모두 들어오고, `BinCount`가 상자 개수에 반영되며 중복 `seq`·다른 세대는 걸러지는 것을 확인해 `test_ros_contract.py`(ROS 있을 때만 실행)로 남김. 시험 297개 통과(ROS 없으면 2개 건너뜀). | **12/8 완료 기준 못 채움:** 「실제 분류로 개수가 오르고 등록부에 반영됨」은 실제 분류 팔(C 실행 관리자) 없이 가짜 `BinCount` 발행자로만, 「분류 팔이 잠금을 요청·반납함」은 A의 잠금 클라이언트 코드로만 확인 → 달성으로 표시하지 않음. 실제 연결부는 아래 「실제 연결부 연동 확인」대로 주행·`STOP`까지만. A 회신의 「돌던 `pick`·`drop`은 끝까지 함」에 맞춰 `DISPATCHED`(로봇이 아직 안 받음)에는 보내지 않음. **EX-01 확인(새 코드 없음):** 실제 E 노드에 A의 `PlaceTableView`·`RosArmZoneLockCall`을 붙여 봄. 표 5회 수신·항목 3개 값(`P1/sort_bin_bolt_a` 등)·E 정지 3.7 s 뒤 「오래됨」, 잠금 `ACQUIRE`·갱신·`HELD_BY_OTHER`·`RELEASE` 뒤 다른 쪽 허가·`UNKNOWN_ZONE`, 상태 토픽의 보유자 `ARM` 확인. **실제 연결부 연동 확인(EA-04·EA-08, 새 코드 없음):** `ros-jazzy-nav2-msgs`·`navigation2`·`nav2-bringup`·`robotiq-description`을 설치(사용자가 sudo로)한 뒤, 헤드리스 Gazebo(`sort_classroom.sdf`)+Nav2(`amr_nav2.launch.py`, D 지도 v1)+A 연결부 3노드+E 실제 노드를 MQTT로 연결해 돌림(분류 팔 자리는 가짜 `get_run`·`BinCount`). ① `BOLT_A` 10개 → E가 `MOVE_PALLET` T1 생성·교대 구역 잠금 허가·`order T1#1` 전송 → 연결부 수락(`RUNNING`)·실제 Nav2 주행으로 `CELL_1` 도착(약 20 s). `pick`은 **`FAILED`**: 이 월드에 파레트 모델이 없어 lift가 「로봇 또는 파레트 자세를 모름」으로 거절(환경 한계, 파레트가 있는 월드 `sort_cell_pallets.sdf`·`amr_pallet_test.sdf`는 강의실 지도와 달라 안 씀). E는 설계대로 `FAILED`→사용자 결정 대기(`BLOCKED`). ② T1 `CANCEL` 뒤 E가 `GO_TO PARK`(T3#1) 생성, 주행 중 `STOP` → `cancelOrder/1`(`orderId` T3#1) 전송 → 로봇이 멈춤(`driving` false, 경로 중간 (−6.07, 2.62))·`instantActionStates` `FINISHED` → E가 T3를 `FAILED`(`CANCELED_BY_STOP`)→`CANCELED`, 모드 `OFF`(약 1 s). **못 한 것:** 파레트를 실제로 붙이고(`pick`) 내려놓는(`drop`) 한 번 운반 전체, `pick`·`drop` 도중 `STOP`, 실제 분류 팔(C 실행 관리자) 연결. 12/8 A 연동의 나머지는 파레트가 있는 월드에서 한 번 운반. EA-01·03은 실제 A 프로세스와 같이 띄워 주기 조회·실제 발행으로 도는 것은 못 봄(가짜 발행자로만). | 파레트가 있는 월드에서 한 번 운반(`pick`·`drop`)과 그 도중 `STOP`, 실제 분류 팔(C 실행 관리자)을 띄워 개수·잠금을 실제로 |
| 12/9 | **단독 동작 하네스 11개 모두 통과(통합 전 점검 중 「E가 혼자 S1을 돌리는지」 채움), 복구 시나리오 4개 실행 기록, A 요청 E-20·E-21 회신, 복구 ⑤ 확인 요청(EA-10).** ① 환경: 이 WSL에 `mosquitto`·`paho-mqtt`가 없어 설치(사용자가 sudo로) 뒤 `colcon build --packages-up-to central_agent` 성공. 이 저장소는 압축본이던 폴더를 `origin/main`(`c6f230e`)에 맞춰 새로 연결함. ② `run_scenarios`: S1·S2·S2A·S8·S9 5/5(`20261209-172312`), S3·S4·S5·S6·S7·S7A 6/6(`20261209-172600`), 로그 기준 11/11. ③ 12/9 복구 시나리오 대응: ① 도킹 실패 = S2·S2A, ② 붙인 뒤 실패 = S3, ③ 자동 허용 잠금 = S8, ④ 사용자 전용 잠금 = S9 → 4개 실행 기록. ④ **E-20·E-21 회신(협업 요청서 §9):** 창고 판 설정 폴더 사본으로 D `candidate_layout.yaml`을 읽음(`load_config`로 자리·구역·`map_id` 읽힘 확인), `SHIP_2` 규칙은 D 확인 전까지 유지. 기본 설정으로 첫 교체를 돌리면 보관 자리(`STORE_1`) order가 나가 A 연결부가 거부함을 확인했고, 설정 사본에서 `temporary_slots`를 비우고 P3·P4를 빼면 판단 규칙 시험에서 두 번째 교체까지 돎(가짜 로봇·분류 팔 기준). ⑤ **EA-10(복구 ⑤ 확인 방법):** A 분류 팔의 `PLACE_TABLE_TIMEOUT`(3 s)과 12/8 E 쪽 「오래됨」 확인을 맞춰 보고, 모르는 것 4가지(실제 연결, 교대 구역 잠금 오래됨, 들고 있던 한 건, E 재시작 뒤)를 A에게 요청. ⑥ **창고 판 설정 사본:** `config_warehouse/`(레이아웃 D 창고 후보, 보관 자리·P3·P4 없음), 시나리오 실행기에 `--config-dir`·`--interval-s` 추가, 이 설정으로 S1 통과(`20261209-180534`, 기본 간격 0.5 s는 파레트 둘뿐이라 판정이 안 맞아 FAIL `20261209-180307`, 운반은 20건 성공·실패 0). 시험 306개 통과. ⑦ PR #378(`e/central-agent`)로 올리고 A·D에게 PR 댓글로도 알림(A: E-20·E-21 회신, D: `SHIP_2` 접근점 확인 요청). D 질문은 협업 요청서에도 ED-05로 남김. ⑧ **12/10 통합 준비(계획상 12/10 항목을 앞당김):** [E 통합 실행 명령](E담당_통합_실행_명령.md) 0.1 작성(`agent_node` 명령 = `config_warehouse`·`use_sim_time:=true`·`restore:=false`, `use_sim_time` 없이 창고 판 배치를 읽고 MQTT에 붙어 `OFF`로 시작하는 것까지 확인), 확인이 필요한 것을 요청으로 올림: EA-11(A), EB-02(B), EC-08(C). `c_stack.launch.py`가 C 실행 관리자에 `--logistics`·`--zone-lock-enabled`를 넘기지 않는 것을 `main`에서 다시 확인함. PR #378·#380·#381 병합, A·D·B·C에게 PR 댓글로 알림. | (미기록) | **「실제 상대와 연동」은 못 함:** 위 결과는 모두 가짜 이동 로봇·가짜 분류 팔·MQTT 기준이며, 진짜 분류 팔·파레트 월드 운반은 안 돌림 → 달성으로 표시하지 않음. 화면(C)은 12/7에 Windows 대시보드 스모크 확인(상태 표시는 부분, 시작·일시정지·정지·`RETRY` 확인)이 EC-07에 기록되어 있으나 지도·구역 잠금 표시는 아직이고, 오늘 E가 다시 확인하지는 않음. **복구 ⑤(E 끊김 시 분류 팔 멈춤)** 은 하네스에 없어 안 돌림(S4·S6은 다른 장면) → EA-10으로 A에게 요청, 달성으로 표시하지 않음. 12/8에 못 한 한 번 운반(`pick`·`drop`)과 그 도중 `STOP`도 그대로 남음. E-20·E-21 회신은 실제 A 연결부·Gazebo 확인을 안 한 초안임(설정 폴더 사본 `config_warehouse`는 만들어 상대 경로 읽기·S1 통과 확인함). A 요청 E-19(LLM)는 회신 안 함. 통합 실행 명령은 `use_sim_time:=true`로 `/clock`을 받은 뒤 정상 시작하는 것을 확인하지 못함(이 컴퓨터에 Gazebo 없음). | 12/10 통합 전: A·B·C 회신 확인(EA-11 1번 C 실행 관리자 인자가 가장 중요, EB-02, EC-08), A·D 회신 확인(EA-10, ED-05), Gazebo가 있는 환경에서 E 노드 `use_sim_time:=true` 시작 확인, 파레트가 있는 월드에서 한 번 운반과 `STOP`, E-19 회신 |
| 12/10 | **통합 준비 마무리 + E 혼자 통합 실행 1회(분류·상자 참·계획·지시까지 진짜 통과, 운반은 실패).** ① **A 요청 E-19(LLM 조언) 구현:** 판단 규칙의 일 순서 결정에 선택으로 LLM 조언(기본 꺼짐, 올라마+Qwen 기본·Claude API 보조). 복구·교체·급한 충전은 LLM에 안 묻고, 후보 2개 이상일 때만 질문, 답이 늦으면 규칙 순서로 되돌림. 시험 346개 통과. ② 올라마를 sudo 없이 설치해 Qwen 실제 호출 확인(데운 뒤 0.5~1.2 s). ③ **후보 빈도 측정:** A 기준(30초/건)에서는 LLM이 끼는 순간이 0건, 분류 간격 2초 이하에서만 30분에 57~78건 → 시연용 시험 시나리오 **S10**(선택 ①) 추가, 나중에 ②를 더할 수 있게 장면을 갈아끼는 구조. ④ 실제 실행기(ROS 2 Jazzy, mosquitto)로 S10 통과(LLM 끔 57.7 s, `--llm ollama` 97.8 s, 고른 배정 2건·호출 실패 0). ⑤ A 요청 E-01~E-21 전부 회신, EA-12(시연 장면 선택 요청) 작성. ⑥ 문서의 「이 PC에 ROS 2 없음」 문구는 환경을 불러오지 않은 탓이라 정정.  ⑦ **`use_sim_time:=true` 시작 확인(가짜 `/clock` 발행기로):** `/clock`이 없으면 「/clock을 받은 뒤 복원·시작」 로그만 내고 기다리고, `/clock`이 오면 설정을 읽고 MQTT에 붙어 첫 tick을 `OFF`로 시작함. 진짜 Gazebo의 `/clock`은 아님. ⑧ **통합 실행 1회(12:30, `integration_stack.launch.py`, E 혼자, 화면 없음):** 진짜 `/clock` 뒤 E 시작 확인, 상한 3으로 낮춰 BOLT_B `FULL` → `T1` 계획·order 수락까지 통과. 이동 로봇이 `CELL_1` 앞 정밀 도착 뒤 `NODE_UNREACHABLE`로 `T1`·`T2` 실패 → `BLOCKED`. 결함 EF-01~04, A·B 요청 EA-13·EB-03 작성. 기록: [E 통합시험 결과](E담당_통합시험_결과.md) 0.3. | (미기록) | **완료 기준(흐름 1회) 달성 아님:** 운반(주행·도킹·`pick`·`drop`)이 EF-01로 막힘, 도중 `STOP`·`RETRY`·복구 ⑤·화면 표시는 안 돌림, 전원 통합 아님(E 혼자). Claude API 실제 호출(`anthropic` 패키지·키 없음), Gazebo/실제 연결부에서 S10, 실제 분류 팔·파레트 월드 한 번 운반과 도중 `STOP`, 복구 ⑤(A 회신: 12/10 통합 첫날 E와 ①~④를 같이 확인), LLM 이유를 화면에 보이는 필드(C와 협의)는 못 함. 알려진 걸림돌: B-25(볼트 안 놓임 → 상자 개수 안 오름), 한 번에 시작 방법 미정(E `START`와 분류 `START` 따로), `/clock` 뒤에 E 시작. | EA-13·EB-03 회신 받고 운반 다시 실행, EA-12 A 회신(12/11 기한) 확인, 반복 횟수는 rtf 0.13(EF-02) 보고 정함 |
| 12/11 | **B BA-10 패치(로컬)로 통합 재실행: 주행·도킹 통과, `pick` 들기 판 올림 시간 초과로 실패(EF-06).** ① main 받기·병합(`afe6c57`), 전체 빌드·시험(ROS 1454개 통과, 저장소 pytest 실패 5개는 E와 무관: 파레트 모델 2·순서 의존 1·환경 2). ② A EA-13 회신 확인(원인 벽시계 기다림, A가 연결부·들기 노드 고치는 중), B 패치를 E PC에만 적용해 재실행([통합시험 결과](E담당_통합시험_결과.md) §4). ③ EA-13 아래 E 보탬(들기 순서도 벽시계, 브랜치·`UNDER_PALLET` 뒤 이어 가는 방법 질문). ④ EF-05(옛 retained 상태) 고침: 종료 때 retained 상태 지움  ⑤ 오후: A 시뮬 시계 수정(#421)이 main에 들어와 반복 시험 1·2회차(상한 3, Gazebo 화면). **한 번 운반 처음 성공**, 운반 5번 중 3번 성공, 실패 2번은 모두 파레트를 든 채 Nav2 접수 시간 초과(EF-07, B). ⑥ E 재시도 규칙 바꿈: 작업당 3회, 든 채 실패도 그 로봇에 `drop`만(상세설계 0.5, A에 알림), 시험 351개. ⑦ 저녁: 반복 시험 3회차(바꾼 규칙·자동 복구 켬): 든 채 실패(EF-10)를 E가 같은 로봇에 `drop`만 자동 재시도해 **성공**(새 규칙 실제 연결부 확인). 팔 자동 복구는 E가 2 s에 끊어 실패로 셈(EF-09 고침, `recover_timeout_s` 30 s), 팔 `ARM_TRACKING_ERROR`로 다시 멈춤(EF-11). ⑧ 요청: B EB-04(EF-07)·EB-05(EF-10), C EC-09(EF-11). EF-08은 결함 아님. ⑨ C CE-01 회신: 상태를 실제 시간 5 s마다도 발행(`status_wall_period_s`). ⑩ 첫 평가 지표(`eval_report`, [통합시험 결과](E담당_통합시험_결과.md) §8): 운반 성공률 62.5%(5/8), 지시→완료 중앙값 146 s(시뮬). 시험 353개. PR #429~#433 | 약 10 h | 도중 `STOP`(다음 통합으로 넘김). 반복 횟수 3회·시험 상한 3으로 결정(EF-02·EF-03) | 다음 통합: 팔 복구 성공 확인(EF-09), GUI 수량 15 s 안(CE-01), 도중 `STOP`. B·C 회신(EB-04·EB-05·EC-09) |
| 12/12~13 | **(12/12 작업 없음, 12/13에 함) A 요청 E-23~E-27 처리, 통합 실행 2회, 새 결함 EF-12 원인 찾고 E 임시 대처까지.** ① main 받기(`210f757`). ② **A 요청 E-23~E-27(A 요청서 0.63·0.65):** E-24(E가 푼 임대 번호로 온 갱신은 `LEASE_MISMATCH`, 새 임대는 기록)·E-27(이동 로봇이 구역을 쥔 동안 대기 파레트를 올리지 않음) 고침, 시험 3건 더함, E 시험 351 통과 → PR #444 머지. E-23(로봇별 대기·충전 자리)·E-25(볼트 보류 중 셀 채우기 먼저)·E-26(대기 `GO_TO` 취소·구역 일찍 반납)은 회신만, 12/14 시연본 뒤로. ③ **통합 실행 1차**(`logs/integration_20261213_115050`, 결과 문서 §9): 운반 `T1`~`T3` 성공, E-27 동작 확인(구역 반납 다음 판단에 올림, 분류 팔 거절 0건), E-25 순서 재현(볼트 보류 시뮬 261 s). 볼트를 다시 올린 뒤 분류 목표가 오지 않음 → **EF-12**: 처음 `CELL_2`의 P2를 `CELL_1`로 옮기면서 파레트가 180° 뒤집혀 놓임(두 셀은 거울 배치, 이동 로봇은 파레트를 돌리지 않음) → 볼트 후보 985건 `PLACE_OBS_MISSING`. A에 EA-14·B에 EB-06 요청(PR #447·#448 머지). ④ **E 임시 대처:** 비운 파레트는 처음 셀로만 되돌림(`home_cell`, 브랜치 `e/home-cell` `813c5db`, E 시험 353 통과) → 초안 PR #452(A 동의 전 머지 금지). ⑤ **통합 실행 2차**(`e/home-cell`, `logs/integration_20261213_122620`, 결과 문서 §10): 운반 `T1`~`T4` 성공, 두 파레트가 처음 셀로 돌아와 방향 1° 안, 분류 다시 이어짐(`PLACE_OBS_MISSING` 985 → 2건) → PR #451 머지 | 약 1.5 h(12/13) | #452는 A 동의(EA-14 3번) 전이라 main 밖. E-24는 실제 실행에서 조건이 안 나와 단위 시험으로만 확인. 첫 볼트 보류가 길다(2차 시뮬 272 s, E-25) | A·B에 EA-14·EB-06 메시지 보내기. A 동의하면 #452 초안 풀고 머지 → `central_agent` 다시 빌드 → 시연본 고정. 12/14 오류·복구 시험(복구 성공률) |
| 12/14 | **복구 시험 7종 × 5회 35/35 통과, #452 머지, 시연본 고정(`8954553`, 태그 `e-demo-20261214`).** ① main 받기(`4be17af`, A 배터리 거절·로봇 2대·시뮬 수정). 저장소 pytest 2878 통과, 실패 2(파레트 모델, 12/8 `9d65a88` 라이다 0.06 m 뒤 시험만 옛 기준) → 시험 기준 고친 초안 PR #464·A에 **EA-15** 요청(#465). PySide6·gz·TCP 서버가 필요한 18개는 이 PC에서 못 불러옴. ② A가 EA-14 3번 동의 → **#452 머지**(`8954553`), `central_agent` 다시 빌드, E 시험 353 통과. ③ **복구 시험**(가짜 로봇·가짜 분류 팔 단독 하네스, `outputs/central_agent/scenarios/recovery_20261214/run1~5`): S2(붙이기 전 실패, 사용자 `RETRY`) 5/5·S2A(같은 실패, 자동 재시도) 5/5·S3(붙인 뒤 실패, `RETRY`) 5/5·S4(로봇 끊김 → 사용자에게 넘김) 5/5·S6(E 재시작 → `PAUSED` 복원) 5/5·S8(분류 팔 잠김 자동 복구) 5/5·S9(자동 복구 실패 → 1회만, 사용자 승인 대기) 5/5. **복구 성공률:** 이동 로봇 사용자 `RETRY` 10/10, 이동 로봇 자동 재시도 5/5, 분류 팔 자동 복구 5/5(S9는 일부러 실패라 분모 제외). 1회 7~40 s. ④ **시연본 고정:** E 코드는 main `8954553`과 같음. 이후 E 코드는 결함 수정만 | 약 1.5 h | 복구율은 단독 하네스 값이고 Gazebo 통합 실행 값이 아님(통합 실행은 한 번 10분 이상이라 5회 반복 못 함). EA-15는 A 확인 대기 | 12/15 리허설: `eval_report`로 실제 실행 기록에서 §10.6 표 채우기(복구 성공률은 이 값 함께 표기), 발표 자료 E 부분. #464·#465 A 확인되면 머지 |
| 12/15 | **평가 취합.** ① main 받기(`a0824aa`, 12/15 전체 통합시험 보고서 등 22커밋), `central_agent` 시험 358개 통과(`rclpy`가 필요한 5개는 건너뜀). #464는 이미 머지됨. ② `eval_report`를 12/13 E 실행 2회 기록으로 돌림(`outputs/central_agent/eval/20261213/`): 끝난 운반 7/7, 시뮬 중앙값 97 s. ③ [통합시험 결과](E담당_통합시험_결과.md) §11에 §10.6 표를 채움. 12/13 기록, 12/14 복구 시험, 12/15 보고서(run1 7/7, run3 8/8)를 합쳐 운반 22/22, 실패율 약 14 % 이하. ④ PR #474로 main에 머지(`c14c2bf`). ⑤ castle923에게 12/15 E 사건 기록을 받아 `eval_report`를 다시 돌림(`outputs/central_agent/eval/20261215/`). 보고서의 운반 7/7·8/8에는 주차 이동(`GO_TO`)이 들어 있어, 파레트 운반만 세면 6/6·6/6. §11을 12/13 7/7과 합친 19/19(실패율 약 16 % 이하), 시뮬 중앙값 96 s로 고침, PR #475 머지(`6f38786`). ⑥ `colcon build` 다시 함(5개 패키지 통과). ROS 환경을 불러오니 `central_agent` 시험 366개 모두 통과(건너뜀 0). `eyetoarm_amr` 827 통과·4 건너뜀(VDA 스키마 경로 없음), `robot_server_package` 719 통과(첫 실행 1개 실패는 다시 돌리면 통과, 가끔 실패). 저장소 `tests/` 3039 통과·5 실패: 2개는 하위 프로세스에 `PYTHONPATH=src`가 없어서(붙이면 통과), 나머지는 A·B(`test_gripper_one_third` 카메라 주기 15·40), D(`test_ground_truth_isolation` `window.py`의 `evaluation/` 참조, `test_d_client` 로그) 몫이라 E와 무관. D 시험은 저장소 밖 venv `~/venvs/eyetoarm-d`(PySide6-Essentials 6.12.0)에서 돌려 247 통과·3 실패(D 화면 문구·확대 잘림). ⑦ A 요청 E-28~E-31 회신([협업 요청](E담당_협업_요청_초안.md) §9): E-28은 1~5번 동의, 6번은 결과 대기 중 1을 잡아 두고 성공하면 되돌림. E-29~E-31(두 대 충전·길 점유)은 두 대를 쓰기로 정하면 넣고, E-31 7번 단순안부터. 넷 다 12/16 시연본에는 넣지 않음. PR #486(`f412ee2`)·#487(`ad1e8c1`) 머지, 진행 기록 PR #489(`0d01f8f`) 머지. ⑧ 다른 담당 시험 실패를 main `0d01f8f`에서 다시 확인해 [협업 요청](E담당_협업_요청_초안.md)에 적음: **EA-16**(A, 그리퍼 모델 두 벌의 카메라 주기 15·40, `370b7e2` 뒤), **ED-07**(D, `window.py` 기본 배치 경로가 `evaluation/` 참조·화면 문구 2건·150·200 % 확대 잘림·`tests/integration` D 시험 격리 `VERSION_12`). `test_d_client` 콜백 예외는 혼자 돌리면 통과. `e/central-agent`에 커밋·main 받기(`a81235b`), PR #492로 main에 머지(`2424397`), 기록 PR #497(`fc17ee1`). ⑨ 회신 받음: **A EA-16**(두 벌 모두 카메라 30 Hz로 맞춤, PR #493, 시험 통과. 12/15 보고서의 「카메라 15 Hz」는 옛 값), **D ED-07**(4건 재현, 시연 뒤 고침: 기본 배치 경로 빼고 `client.json`만, 화면은 그대로 두고 시험 문구 고침, 시험에 앱 테마 적용, `tests/integration` D 시험 12개에 `use_dashboard_src`). D 지적대로 ED-07 2번에 시험 기대값과 화면 값을 바꿔 적었던 것을 바로잡음(PR #498, `43bdb40`). E-28~E-31 회신에 대한 A 재답신은 없음. 기록 PR #500(`5423f31`). ⑩ D 후속 보고서(`docs/reports/d_followup_20261215/`) 확인: 2번 교대 구역 반납 기준은 E 「변경 없음」(A가 내려놓기 끝난 직후 반납하면 E `RELEASE`가 그대로 받음), 1번 교체 조건 재계산(로봇 1대로 늘 지키려면 볼트 상한 14 이상)은 E 요청 아님 → E 할 일 없음 | | 12/15 통합 실행의 E 사건 기록(`logs/integration_20261215_*/agent_events`)은 시험한 PC에만 있어서 처음엔 `eval_report`를 못 돌림(⑤에서 받아 해결). 발표 슬라이드 E 부분, 예비 영상. 다른 담당 시험 실패는 ⑧에서 EA-16·ED-07로 적음 | 슬라이드 E 부분은 §11 「발표에서 말할 것」을 바탕으로 만듦. 시연 뒤: E-28 세는 기준, E-29 8번 `INSUFFICIENT_BATTERY` 다시 계획 |
