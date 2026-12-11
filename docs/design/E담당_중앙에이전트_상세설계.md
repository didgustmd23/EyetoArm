# E 담당 중앙 에이전트 상세설계

문서 버전 0.5 · 설계 초안 · 2026-12-11

버전 규칙: 새 날짜의 변경을 처음 반영할 때 버전을 올리고, 같은 날짜의 추가 수정은 그 버전을 유지합니다.

| 버전 | 날짜 | 변경 |
|---|---|---|
| 0.1 | 2026-12-01 | 첫 초안. 4주차 「조사와 기반」(11/30~12/2) E 항목 중 **상태·작업 모델 설계**와 **규칙 기반 배정 설계** 초안(§4~§7). 계획 문서 v2.4 기준. 이 문서의 내용은 모두 **제안**이며, 계획 문서에서 이미 확정된 것은 「확정」과 근거 절을 함께 적음 |
| 0.1 (코드 확인) | 2026-12-01 | main `9077f8a`의 C 실행 관리자 코드 확인 반영: §4.2에 `get_run` 지금 모습과 `e_stop_latched`·`recovery_required` 필드, §4.4에 개수 발행 코드가 없음과 **너트에는 C 상자 도착 확인이 없음**(근거 결정은 협업 요청 EA-03), 팀 회의 결정 너트 개수 기본값 10개, §11 담당자 A 줄 |
| 0.1 (메시지 초안) | 2026-12-01 | §3.1 E가 내는 메시지·서비스 초안 추가(`eyetoarm_interfaces`에 9개 파일, 빌드 확인). 이름·필드는 §4·§5, 협업 요청 EX-01·EC-01·EC-03 그대로이고 `BinInfo.msg` 하나를 더함 |
| 0.1 (A 회신 반영) | 2026-12-01 | 담당자 A 회신(협업 요청 EA-01~EA-06·EX-01·EX-02)과 계획 문서 v2.5 반영. **파레트 하나에 상자 하나**(§2·§4.4·§4.5·§5.3), **놓을 상자 표 종류별 세대**(§4.7), 최대 개수 = 대시보드 설정(기본 10)·「꽉 참에 가까움」 = 담당자 D(§2·§4.4), 너트 개수 = 공급기 감지(§4.4), `get_run` 필드 확정(§4.2), `~/recover_run`·`~/set_sort_plan`(§5.3·§8.1), `BinCount`(§4.4), 잠금 임대 갱신·넘김 요청(§4.6·§7), VDA 처리 확정(§5.4), 이동 로봇 실패 표 확정(§8.2), §3.1 메시지 수정, §11·§12 상태 갱신 |
| 0.1 (C GUI 맞춤) | 2026-12-01 | [C GUI 상세설계](C담당_GUI_상세설계.md) 0.1 확인 반영: 대시보드가 Windows 앱이라 화면 ↔ E는 **MQTT 경유(JSON)**로 제안(§3.1 「화면 연결」), `AgentCommand.request_id`·`AgentStatus.status_seq` 추가, 복구 두 갈래(분류 팔 = TCP 서버 → C, 이동 로봇 작업 = E `RETRY`/`CANCEL`) |
| 0.1 (A 코드 검토 반영) | 2026-12-01 | 담당자 A 코드 검토 요청(A 협업 요청 §9 E-01~E-08) 반영: §4.4 옛 실행(`run_epoch`이 작음) 메시지 버림·`seq`는 실행이 바뀌어도 이어서(C가 복원, A 결정), 상태별 자리 종류·빈 상자 검사를 바꾸기 전에, 「꽉 참에 가까움」 = D 값은 따로 보관해 `min(D 값, 최대)`, 임시값 하한 1 |
| 0.2 | 2026-12-02 | 12/2 계약 전까지 들어온 회신 반영(회의 결론은 [협업 요청](E담당_협업_요청_초안.md) §8에 적은 뒤 이어서 반영). 담당자 C 회신(EC-01~04): 화면 ↔ E MQTT 연결·토픽·QoS·retain 동의(§3.1). 담당자 D 답(ED-01~03): 자리 이름·`STAGE`·`nodeId` = `slot_id`·좌표는 D, 교대 구역 v0 `HZ_CELL`, 「꽉 참에 가까움」은 `lead_count`, 상한 `max_count_cap`(§4.4·§4.5·§4.6·§5.3). 담당자 B 회신(EB-01) 동의(§4.7). 담당자 A 보탬: `loadId` = Gazebo 파레트 모델 이름, `CONNECTION_BROKEN`, 오류 이름(§5.4). 세대·`count_seq` `int64`(§3.1·§4.4, #250). E 회신(D)대로 충전 중 끼워 넣기(§6.3)와 잠금 우선 바꾸는 시점 늦추기(§7), 너트 N3일 때 처리(§5.3). §11·§12 상태 갱신 |
| 0.3 | 2026-12-04 | **12/2 팀 회의 결정(A 로봇실행 상세설계 §12.3 ⓐ~ⓒ)과 담당자 D `layout.yaml` v0(강의실 배치) 반영.** 파레트 하나에 볼트 A·B 상자 둘, 셀 앞자리 둘(`CELL_1`·`CELL_2`: 쓰는 파레트 + 대기 파레트), 하나라도 차면 두 종류 모두 대기 파레트로 바로 넘어감(HOLD 없음), 너트는 운반하지 않음(N3, 꽉 차면 알림 + `EMPTY_BIN`), 교대 구역은 셀 자리마다(`HZ_CELL_1`·`HZ_CELL_2`), 잠금 우선은 구역마다. E는 D `layout.yaml`을 직접 읽고(§4.5), D 배치에 없는 빈 파레트 자리는 E 임시 `STORE_1`·`STORE_2`(D가 정하면 바꿈). `PalletInfo`는 상자 목록(`bins`)으로. §2·§3.1·§4.4~§4.7·§5.3·§6.2·§6.3·§7 |
| 0.5 | 2026-12-11 | **이동 로봇 자동 재시도 바꿈(§8.2·§8.3, E 결정, A에 알림).** 작업당 자동 재시도 1회 → 3회. 파레트를 든 뒤 실패(주행)도 재시도하되 그 로봇에 도착 자리 `drop`만 다시 보냄. 사용자 `RETRY`도 든 작업을 받음(전에는 `BAD_STATE`). 계기: 12/11 통합 1회차 `T2`가 P2를 든 채 주행 실패 → `RETRY` 거절로 이어 갈 수 없었음([통합시험 결과](E담당_통합시험_결과.md) §5) |
| 0.4 | 2026-12-10 | **LLM 조언 기능 반영(A 협업 요청 E-19, 협업 요청 §9 E 회신).** §6.4 「LLM 조언」 추가: 후보가 둘 이상일 때만 LLM이 하나를 고르고 규칙이 검사, 안전 작업(P0~P2)은 묻지 않음, 후보가 갈리면 답을 최대 제한 시간만 기다렸다 배정(안 기다리면 늦은 답이 쓸모없어짐), 호출은 별도 스레드·후보가 바뀔 때만, 오류·시간 초과는 규칙 순위로, 기본 꺼짐. §6.2에 가리킴, §10 기록·§12 정할 것에 항목 추가. 구현은 `central_agent/advisor.py`(2026-12-10), Ollama `qwen2.5:3b` 실제 호출 확인(로딩 뒤 0.5~1.2 s, 첫 로딩 약 10 s). 후보 빈도 시뮬레이션(A 기준선 속도에서 0회, §6.4). Claude API 실제 호출·통합 시나리오에서의 품질은 아직 확인 못 함 |

기준 문서: [시스템 계획](../architecture/시스템_아키텍처_및_프로젝트_계획.md) §2.1(분류 팔 상태의 주인·복구 승인 규칙), §2.8~§2.8.3, §3 「4~5주차 담당 확정」, §8·§9, §10.6.

## 1. 목적과 범위

중앙 에이전트는 분류 팔과 이동 로봇의 상태를 모아 **무엇을 언제 옮길지 정하고, 실패하면 복구를 결정**합니다(계획 §2.8 범위 1번). 이 문서는 그 판단에 쓰는 자료 구조(상태 모델)와 작업 단위(작업 모델), 판단 규칙의 첫 초안입니다.

범위 밖: 주행·도킹(담당자 B, 인식·주행), 지도·자리 좌표와 상자 교체 기준값(담당자 D, 지도·좌표), 로봇 쪽 VDA 연결부와 분류 팔 실행(담당자 A, 로봇 실행), MQTT 중계와 화면(담당자 C, 통신·화면).

## 2. 전제 (계획 문서에서 확정된 것)

| 전제 | 근거 |
|---|---|
| 이동 로봇 1대로 시작. 2대는 1대 통합 뒤 정함 | §2.8 값 미결 표 |
| **파레트 하나에 볼트 A·B 상자 둘, 셀 앞자리 파레트 둘**(쓰는 파레트 하나 + 대기 파레트 하나). 쓰는 파레트의 A·B 중 하나라도 차면 두 종류 모두 대기 파레트로 넘기고 찬 파레트를 바꿈(덜 찬 상자도 함께 나감). **너트는 운반하지 않음**(N3). 옛 전제 「파레트 하나에 상자 하나」(v2.5)는 2026-12-02에 바뀜 | 12/2 팀 회의, A 로봇실행 상세설계 §4.2.1·§12.3 ⓑ·ⓒ |
| E ↔ 분류 팔은 ROS 2(C 실행 관리자 서비스·조회)만. TCP·VDA는 안 씀 | §2.1 「분류 팔 상태의 주인」 |
| E ↔ 이동 로봇은 VDA 5050 3.0.0 over MQTT(`mosquitto`, `paho-mqtt`). `order`·`state` 우선 | §2.8.1 |
| 분류 팔 상태(실행·잠금·잠금 원인·시도 횟수)의 주인은 C 실행 관리자. E는 읽기만 하고 명령은 C 서비스로 | §2.1 |
| 상자 개수의 근거는 C 「상자 도착 확인」. 예외: 너트는 공급기의 상자 안 감지(시뮬 한정). 파레트 단위로 들고 다니는 것은 E 파레트 등록부 | §2.8 범위 3번 (v2.5) |
| 최대 개수(= 「꽉 참」)는 대시보드(담당자 C)에서 상자별로 설정, 기본 10(팀 회의 2026-12-01). 「꽉 참에 가까움」과 최대 개수 상한(대시보드 입력 상한)은 담당자 D. E는 그 값으로 판단. 대시보드 → E 전달 경로는 E·담당자 C가 정함 | §2.8 값 미결 표 (v2.5) |
| 교대 구역 잠금의 주인은 E. 기본 분류 팔 우선, 「꽉 참에 가까움」이면 이동 로봇 우선 | §2.8.2 |
| 놓을 상자 표의 세대 번호는 **부품 종류별**. 한 종류를 바꾸면 그 종류만 +1 | §2.8.3 (v2.5) |
| 복구 기본은 사용자 `RECOVER`. 자동 복구 스위치(기본 끔)를 켜면 자동 허용 종류만 잠금당 1회. 이동 로봇 실패도 같은 스위치·같은 기준(표는 §8.2) | §2.1 「복구 승인 규칙」 (v2.5) |
| 새 메시지·서비스는 `eyetoarm_interfaces`, 이동 로봇 연결부는 `eyetoarm_amr` | §2.8 값 미결 표 (v2.5) |
| 물류 연동은 사용자 「시작」 한 번 승인 아래 E가 지시를 스스로 냄. 사용자는 언제든 멈추거나 끔 | §2.1 작업별 실행 승인 |
| 시간 기록은 로봇 동작은 시뮬 초 + 실제 초·배율, 처리량은 실제 초 | §10.6 |

## 3. 구조 (제안)

```text
 입력 어댑터                     판단 (순수 함수)              출력 어댑터
┌────────────────────┐        ┌──────────────────┐        ┌────────────────────────┐
│ C get_run 조회     │──┐     │                  │   ┌───▶│ VDA order (MQTT)       │
│ C 상자 개수 토픽    │──┤     │  decide(world,   │   │    │ C 서비스(복구·계획 수정)│
│ VDA state (MQTT)   │──┼──▶ 세계 상태 ──▶ now)  │───┼───▶│ 현재 놓을 상자 표 발행  │
│ VDA connection     │──┤   (§4)        → 결정 목록 │   │    │ 교대 구역 잠금 상태 발행│
│ 화면 시작·정지·스위치│──┘     │                  │   └───▶│ 이벤트 기록(jsonl)      │
└────────────────────┘        └──────────────────┘        └────────────────────────┘
```

- **노드 하나, 판단은 한 스레드.** 입력은 콜백에서 세계 상태에 반영만 하고, 판단은 주기 tick(제안 1 s, 시뮬 시계)과 중요한 사건(작업 완료·실패, 개수 변화, 잠금 요청) 때 실행합니다. 같은 세계 상태에 두 판단이 동시에 돌지 않게 하기 위함입니다.
- **판단은 순수 함수** `decide(world, now) -> list[Decision]`로 둡니다. ROS·MQTT 없이 단위 시험으로 시나리오(상자 참, 로봇 끊김, 충전 등)를 검사할 수 있습니다.
- 위치(제안): ROS 패키지 `robot_ws/src/central_agent/`(노드·어댑터), 판단·모델은 ROS 의존 없는 파이썬 모듈로 같은 패키지 안에 둡니다. 이동 로봇 패키지(`amr_*`, 담당자 A)와 분리합니다.

### 3.1 E가 내는 메시지·서비스 (초안)

파일은 `robot_ws/src/eyetoarm_interfaces/`에 둡니다(담당자 A 동의, 협업 요청 EA-06 회신). 기존 `SortPart`·`GetSortRun` 등 담당자 A가 관리하는 정의는 E가 고치지 않고, 바꿀 일은 담당자 A에게 요청합니다. 이름은 모두 제안이며, 토픽·서비스 이름은 12/2 계약에서 정합니다. **세대·순번은 `int64`**입니다(`PlaceTableEntry.generation`, `BinInfo.place_table_generation`·`count_seq`, 12/2 안건 6 확정, #250). 담당자 A의 `BinCount`·`SortPlanEntry`·`SortPart`와 같습니다.

| 이름(제안) | 형식 | 방향 | 내용 | 근거 |
|---|---|---|---|---|
| `/central_agent/place_table` | `msg/PlaceTable` (`PlaceTableEntry[]`) | E → 담당자 A·B·D | 부품 종류별 상자와 **종류별 세대**(`active=false`면 교체 중). 1 s마다 다시 발행, 3 s 못 받으면 오래됨(값은 12/2 계약) | §4.7, EX-01, EB-01 |
| `/central_agent/zone_lock` | `srv/ZoneLock` | 분류 팔·이동 로봇 연결부 → E | `ACQUIRE`/`RELEASE`. 같은 `lease_id`로 `ACQUIRE`하면 임대 연장(분류 팔은 실행 중 이렇게 쥠). 거절 사유 `QUEUED`·`HELD_BY_OTHER`·`UNKNOWN_ZONE`·`LEASE_MISMATCH`·`AGENT_OFF` | §4.6·§7, EX-01 |
| `/central_agent/zone_lock_state` | `msg/ZoneLockState` | E → 모두 | 보유자·임대 끝·우선 쪽·대기 줄·**넘김 요청**(`handover_requested`) | §4.6, EX-01 회신 |
| `/central_agent/command` | `srv/AgentCommand` | 화면 → E | `START`·`PAUSE`·`RESUME`·`STOP`·`SET_AUTO_RECOVERY`·`RETRY`·`CANCEL`·**`SET_MAX_COUNT`**(부품 종류별 최대 개수, E 제안)·**`EMPTY_BIN`**(사람이 너트 상자를 비운 뒤 「개수 0」, 회의 #21, E 제안 이름). `request_id`로 중복 요청을 걸러 같은 응답만 다시 줌. 응답에 바뀐 `mode`·`run_id` | §4.1, EC-01, 계획 v2.5 값 미결 표 |
| `/central_agent/status` | `msg/AgentStatus` (`AgentTask[]`·`PalletInfo[]`(`BinInfo[] bins`, 2026-12-04부터 상자 목록)·`ZoneLockState[]`) | E → 화면 | 운전 상태, 작업 목록, 파레트 등록부와 상자 개수·최대 개수·채움 정도, 잠금, 사용자 결정 대기. 매번 전체 스냅샷, 순번 `status_seq` | §4·§5·§10, EC-03 |

- **시각:** 모든 `*_stamp_ns`·`lease_until_ns`는 SIM_TIME ns입니다(기존 `SortPart`와 같음). 시뮬이 멈추면 임대도 멈춥니다. `AgentStatus`에만 평가용 `wall_ns`를 더 둡니다.
- **문자열 상수:** 상태·종류 값은 기존 메시지처럼 문자열로 둡니다. 서비스 명령 이름은 상수(`AgentCommand.START` 등)로도 넣었습니다.
- **QoS 제안:** 놓을 상자 표와 잠금 상태는 reliable·transient local·depth 1입니다. 늦게 켜진 쪽도 마지막 값을 바로 받습니다.
- **화면 연결(담당자 C 동의 2026-12-01, 협업 요청 EC-01·EC-03, 회의 #16에서 최종 확인):** 대시보드는 Windows PySide6 앱이라([C GUI 상세설계](C담당_GUI_상세설계.md) §1·§4) ROS 2 서비스를 직접 부르기 어렵습니다. 그래서 화면 ↔ E는 VDA와 같은 **MQTT 브로커**로 JSON을 주고받고, E 노드가 위 ROS 정의와 같은 내용으로 옮깁니다. 토픽(제안, VDA 토픽과 따로): `eyetoarm/agent/command`(화면 → E, `AgentCommand` 요청 필드), `eyetoarm/agent/command_reply`(E → 화면, 응답 필드), `eyetoarm/agent/status`(E → 화면, `AgentStatus`, retained). 같은 `request_id`가 다시 오면 다시 실행하지 않고 같은 응답만 보냅니다. 상태는 매번 전체 스냅샷이라 재접속하면 retained 값으로 바로 맞춰지고, `status_seq`로 옛 스냅샷을 버립니다. ROS 정의는 ROS 쪽(담당자 A 등)이 그대로 씁니다. **C 회신으로 정해진 것:** 세 토픽 모두 QoS 1, retain은 `status`만, 대시보드는 조작마다 새 `request_id`(재전송은 같은 ID), `command_reply.accepted`는 「접수됨」으로만 표시하고 실제 상태는 `mode`로 확인. 화면 구현용 예시는 `docs/protocol/examples/agent_status/`(#244)·`agent_command/`(#245)에 있습니다. 같은 브로커에 이동 로봇 연결부가 화면에 직접 내는 주문 길 토픽 `eyetoarm/amr/<serialNumber>/order_route`가 하나 더 있습니다(A 요청 E-22, 2026-12-11, A 구현 중). E는 이 토픽을 읽지 않습니다.
- **복구는 두 갈래(EC-03):** 분류 팔 잠금의 사용자 복구는 지금처럼 TCP 서버 → C 실행 관리자로 가고 E는 대기만 보여 줍니다(`arm_lock_waiting_user`·`arm_lock_cause`). 이동 로봇 작업 실패와 너트 교체 확인은 E의 `RETRY`/`CANCEL`로 받습니다.
- **최대 개수 전달(담당자 C 동의 2026-12-01: 같은 MQTT 명령 토픽, 협업 요청 EC-04):** 대시보드가 명령(MQTT, ROS 쪽은 `AgentCommand`)의 `SET_MAX_COUNT`로 부품 종류(`part_class`)와 값(`max_count`)을 보냅니다. **상자(`bin_id`)가 아니라 부품 종류로 받는 이유:** 파레트를 바꾸면 상자가 바뀌는데, 같은 종류의 상자는 크기가 같아 최대 개수도 같기 때문입니다. 받은 값은 그 종류의 모든 상자(교체로 새로 들어오는 상자 포함)에 씁니다. 상한(담당자 D `max_count_cap`)을 넘으면 거절(`OVER_LIMIT`)합니다. 받기 전에는 기본값 10을 씁니다. 실행 중에도 받으며, 받은 즉시 적용해 다음 상태 스냅샷에 보입니다. E를 다시 켜면 설정 파일의 시작값으로 돌아가므로(저장은 §9와 함께 정할 것) 화면은 재접속 때 상태의 `max_count`를 확인합니다. 지금 값은 `AgentStatus`의 `BinInfo.max_count`로 화면에 돌려줍니다.
- **E가 받는 것(담당자 A가 정의):** `BinCount.msg`(상자 개수), `GetSortRun.srv` 확장 필드, `RecoverRun.srv`(`~/recover_run`), 분류 계획 수정안(`~/set_sort_plan`). 모두 `eyetoarm_interfaces`에 담당자 A가 넣습니다(협업 요청 EA-01~EA-03 회신).
- **아직 넣지 않은 것:** 이동 로봇 요약(위치·배터리·이용 가능 상태)입니다. 화면이 VDA `state`를 직접 읽을지 E가 요약해 줄지는 EC-03 회신을 보고 정합니다.

## 4. 상태 모델 (세계 상태)

E가 들고 있는 모든 상태입니다. **E가 주인인 것**과 **남의 것을 비춰 둔 것(읽기 전용 사본)**을 구분합니다. 사본에는 항상 마지막 수신 시각을 두고, 오래되면 판단에 쓰지 않습니다.

| 묶음 | 주인 | 출처 |
|---|---|---|
| 에이전트 운전 상태 (§4.1) | E | 화면 명령 |
| 분류 팔 사본 (§4.2) | C 실행 관리자 | `get_run` 조회(넓힌 것) |
| 이동 로봇 사본 (§4.3) | 이동 로봇(담당자 A 연결부) | VDA `state`·`connection` |
| 파레트 등록부 (§4.4) | **E** | C 개수 + E 작업 결과 |
| 자리 표 (§4.5) | 자리 목록·좌표는 D, 점유는 **E** | D 설정 파일 + E 작업 결과 |
| 교대 구역 잠금 (§4.6) | **E** | E |
| 현재 놓을 상자 표 (§4.7) | **E** | E |
| 작업 목록 (§5) | **E** | E |

### 4.1 에이전트 운전 상태

| 필드 | 값 | 설명 |
|---|---|---|
| `mode` | `OFF` / `RUNNING` / `PAUSED` / `STOPPING` | `OFF`: 물류 연동 꺼짐(분류 팔은 교대 구역 단독 사용, §2.8 「중앙 에이전트가 없을 때」). `RUNNING`: 사용자 시작 승인 상태. `PAUSED`: 새 작업을 내지 않고 진행 중 작업은 끝냄. `STOPPING`: 대기·실패 작업(붙이기 전)을 취소하고, 로봇에 보낸 작업이 끝나면 `OFF`로. **로봇 위 작업은 취소하지 않고 끝까지 기다림**(VDA `cancelOrder`가 `instantActions`라 A 연결부가 받을 수 있게 된 뒤 정할 것, 2026-12-02). 파레트를 든 채 실패한 작업은 사용자 복구(`BLOCKED`). `OFF`가 되면 교대 구역 잠금을 모두 풀고 분류 팔 우선으로 되돌림(분류 팔 단독 사용) |
| `auto_recovery` | bool, 기본 `false` | 자동 복구 스위치(§2.1) |
| `auto_recovery_used` | int | 이번 실행에서 쓴 자동 복구 수. 상한은 정할 것 |
| `run_id` | 문자열 | 사용자 시작마다 새로. 기록·평가 묶음 단위 |

`mode` 전이: `OFF —시작→ RUNNING —일시정지→ PAUSED —재개→ RUNNING`, `RUNNING|PAUSED —정지→ STOPPING —진행 작업 없음→ OFF`. `PAUSED`·`STOPPING` 동안에도 교대 구역 잠금 정리는 합니다: 새 허가·넘김 요청은 하지 않고, 로봇이 구역 일을 마치고 나가면 잠금을 풀고 넘김 요청을 내려 분류 팔이 계속 구역을 쓰게 합니다(2026-12-02, 하네스 S7). 시작·정지 명령 형식은 담당자 C와 정할 계약(§2.8 계약 미결 「물류 연동 시작·정지 명령과 상태」).

### 4.2 분류 팔 사본 (읽기 전용)

C 실행 관리자 `get_run`(`/c_sort_goal_receiver/get_run`)을 넓힌 조회에서 읽습니다. 지금 `GetSortRun.srv` 응답(`active`·`sort_job_id`·`run_epoch`·`purge_required`) 뒤에 아래 필드를 담당자 A가 더합니다(**확정, 협업 요청 EA-01 회신 2026-12-01**). 기존 호출자는 깨지지 않습니다.

| 필드 | 타입 | 뜻 | E가 쓰는 곳 |
|---|---|---|---|
| `active`, `sort_job_id`, `run_epoch` | (기존) | 분류 중인지, 실행 바뀜 | 실행 바뀜 감지 |
| `e_stop_latched` | bool | 비상 정지 잠금(TCP 서버가 이미 읽는 이름) | 잠금 종류 |
| `recovery_required` | bool | 복구 필요 | 잠금 종류 |
| `locked` | bool | 위 둘 또는 `purge_required` 중 하나라도 참 | 복구 판단(§8.1) |
| `lock_id` | int64 | 잠금마다 새 번호, 잠금이 없으면 0. `run_epoch`와 짝으로 봄 | 「잠금당 1회」를 세는 열쇠, `~/recover_run` 요청 |
| `lock_cause` | string | `USER_E_STOP`·`HOLDING_AT_HOME`·`PURGE_FAILED`·`STOP_UNCONFIRMED`·`HOME_FAILED`·`GRIPPER_JAMMED` | 기록·화면 표시 |
| `auto_recovery_allowed` | bool | C가 계획 §2.1 표로 판정. 이 잠금의 시도 횟수가 0일 때만 참. `HOLDING_AT_HOME`은 「놓은 뒤 확인」이 들어간 뒤에만 참 | 자동 복구 여부(E는 다시 판정하지 않음) |
| `recovery_attempts` | int32 | 이 잠금에서 시도한 횟수(사용자·에이전트 합) | 기록 |
| `in_handover_zone` | bool | 팔이 교대 구역 안인지. 처음에는 「HOME이면 거짓, 그 밖은 참」, 구역 범위(ED-01)가 정해지면 끝단 위치로 | 잠금 넘김 확인(§4.6·§7) |
| `holding_part` | bool | 부품을 쥐고 있는지(실행기 `holding_object`) | 「든 채 넘기지 않음」 확인 |
| `last_seen` | (E가 붙임) | 마지막 응답 시각 | 오래됨 판정 |

- 복구 실패(`RECOVERY_FAILED`)는 새 원인 코드를 만들지 않고 원래 `lock_cause`를 유지한 채 `recovery_attempts`만 1 늘립니다. 따라서 자동 복구가 한 번 실패하면 `auto_recovery_allowed`가 거짓이 되어 E는 다시 시도하지 않습니다(§8.1).
- 그리퍼 끼임(#503, 검토 중)은 `GRIPPER_JAMMED` 아래 사유 `PART_STUCK_IN_GRIPPER`·`PART_STILL_IN_GRIPPER`로 구분될 예정입니다.
- **조회 주기:** 미결(12/2 계약). 지금 A 인식 프로세스와 TCP 서버가 0.5 s이므로 E도 0.5 s 설정값으로 구현합니다.

### 4.3 이동 로봇 사본 (읽기 전용, VDA `state`에서)

| 필드 | VDA 3.0 출처 | 비고 |
|---|---|---|
| `serial` | `serialNumber` | 지금은 1대 |
| `connection` | `connection` 토픽 `connectionState` | `ONLINE`/`OFFLINE`/`CONNECTIONBROKEN` |
| `order_id`, `order_update_id` | `orderId`, `orderUpdateId` | 내 작업과 짝 맞추기 |
| `last_node_id`, `driving` | `lastNodeId`, `driving` | 진행 정도 |
| `pose` | `mobileRobotPosition` `x`·`y`·`theta`·`localized` | 화면·오류 판단 |
| `soc`, `charging` | `powerSupply.stateOfCharge`, `.charging` | §2.8.1 배터리 줄 |
| `action_states` | `actionStates[]` `actionId`·`actionStatus` | 작업 완료·실패 판정(§5.4) |
| `errors` | `errors[]` `errorType`·`errorLevel` | `FATAL`이면 작업 실패 처리 |
| `estop` | `safetyState.activeEmergencyStop` | 비상 정지면 새 작업 안 냄 |
| `last_state_at` | E가 붙임(시뮬·실제 시각 둘 다) | 오래됨 판정 |
| `carrying` | `loads[]` `loadId` | 붙은 파레트 id. 로봇 연결부가 Gazebo 붙이기 상태로 넣고 빼므로 「붙었는지」를 VDA에서 직접 압니다(EA-04 회신). 개수는 싣지 않음. E 등록부와 다르면 이상 사건 |

E가 만드는 **이용 가능 상태**(파생값, 배정에 씀):

| 파생 상태 | 조건(위에서부터 먼저 맞는 것) |
|---|---|
| `OFFLINE` | `connection ≠ ONLINE` 또는 `state`가 오래됨 |
| `FAULT` | `estop` 또는 `FATAL` 오류, 또는 `localized = false` |
| `CHARGING` | `charging = true` |
| `BUSY` | 내 작업이 이 로봇에 `DISPATCHED`/`RUNNING` |
| `LOW_BATTERY` | `soc < 낮음 기준`(히스테리시스, §6.3) |
| `IDLE` | 나머지 |

### 4.4 파레트 등록부 (E 주인)

**파레트 하나에 볼트 A·B 상자 둘**입니다(12/2 팀 회의, A 상세설계 §12.3 ⓒ). 파레트 상태는 하나라, 쓰는 파레트(`ACTIVE`)면 두 상자가 함께 놓을 상자 표에 오르고, 하나라도 차면 파레트째 바꿉니다(ⓑ). 너트 상자는 운반하지 않으므로(N3) 너트 셀(`transport: false`)에 놓인 **상자 하나짜리 파레트** `PN`으로 다룹니다(옮기는 작업을 만들지 않음). 옛 모델 「파레트 하나에 상자 하나」(0.1~0.2)는 2026-12-04 코드에서 바꿈.

```text
Pallet { pallet_id, location: SlotRef | OnRobot(serial), state,
         bins: { BOLT_A: Bin, BOLT_B: Bin } | { NUT: Bin } }
Bin    { bin_id, part_class, color, count, count_seq, place_table_generation,
         max_count, near_full_count }
```

`bin_id`는 파레트 번호와 Gazebo 상자 모델 이름을 묶은 것으로 제안합니다(예: `P1/sort_bin_bolt_a`). 파레트를 바꿔 넣으면 같은 색 상자가 둘이 되므로 색만으로는 구분이 안 됩니다(§2.8.3). 물류 연동이 꺼져 있으면(표 없음) C는 `bin_id`로 상자 모델 이름, 세대 0을 냅니다.

**파레트 상태:** 상태마다 놓일 수 있는 자리 종류가 정해져 있고(`ACTIVE`·`FULL_WAITING` = 셀, `STAGED` = 셀의 대기 자리 또는 예비 자리, `AT_DRAIN`·`EMPTIED` = 비우는 곳, `EMPTY_READY` = 대기 자리 또는 비운 직후의 비우는 곳), `EMPTY_READY`·`STAGED`·`ACTIVE`는 빈 상자만 됩니다. 검사는 바꾸기 전에 모두 하고, 실패하면 아무것도 바꾸지 않습니다(A 요청 E-02·E-03).


| 상태 | 뜻 |
|---|---|
| `EMPTY_READY` | 빈 상자, 대기 자리에 있음 |
| `STAGED` | 빈 상자, 셀 앞자리의 대기 파레트(다음에 쓸 파레트, §5.3) |
| `ACTIVE` | 분류 셀 자리에 있고 「현재 놓을 상자 표」에 올라 있음. 개수가 오르는 유일한 상태 |
| `FULL_WAITING` | 표에서 내림(꽉 참 또는 교체 시작). 운반 대기 |
| `IN_TRANSIT` | 이동 로봇 위 |
| `AT_DRAIN` | 비우는 곳에 있음 |
| `EMPTIED` | 비운 뒤 개수 0으로 되돌림 → `EMPTY_READY`로 |

**개수 반영 규칙 (`BinCount`, 협업 요청 EA-03 회신으로 확정):**

1. C 실행 관리자가 상자 도착 확인마다 `BinCount`를 발행합니다. 필드: `bin_id`, `part_class`, `count`(uint32), `seq`(int64), `place_table_generation`(그 종류의 세대, int64), `stamp_ns`(SIM_TIME, 볼트는 `arrived_stamp_ns`), `sort_job_id`, `run_epoch`. QoS는 reliable·transient local. 토픽 이름(예 `/c_sort_goal_receiver/bin_count`)과 깊이는 12/2 계약.
2. `count`는 **그 `bin_id`가 표에서 그 종류의 상자로 지정된 뒤의 누적 수**입니다(= 그 종류·그 세대 안의 누적). 볼트 파레트를 바꾸면 A·B 두 종류가 함께 0부터 다시 셉니다(A D5). E 등록부는 파레트의 상자마다 이 값을 담고, 더하지 않고 **받은 값으로 덮어씁니다**.
3. E는 `seq`가 마지막보다 클 때만 반영합니다(중복·순서 뒤바뀜 방지). C 실행 관리자는 다시 시작해도 `count`·`seq`를 복원해 이어서 내므로(담당자 A 결정 2026-12-01) **실행이 바뀌어도 `seq`를 되돌리지 않습니다.** `run_epoch`가 받은 것 중 가장 큰 값보다 작으면 옛 실행의 늦은 메시지로 보고 버립니다(이상 사건 `OLD_RUN`, A 요청 E-01).
4. `ACTIVE` 파레트의 상자이고 `place_table_generation`이 그 종류의 지금 세대와 같을 때만 반영합니다. 아니면 **이상 사건**으로 기록하고 반영하지 않습니다(옛 세대 표로 놓은 경우 등).
5. 파레트가 움직이면 개수는 등록부에서 파레트를 따라갑니다. 비운 뒤 0으로 되돌림은 제안(§2.8 값 미결 「비우는 곳과 비운 뒤 개수 기록 처리」).

**개수의 근거:**

- **볼트:** 실행기의 도착 확인(`gazebo_sort_executor.py` `_wait_for_bin` → `bin_arrival`) 때, 결과 `SUCCEEDED` 직전에 발행합니다.
- **너트:** 분류 팔이 다루지 않으므로 C 「상자 도착 확인」이 없습니다. **공급기가 주황 상자 안에서 너트를 확인할 때**(지우기 직전 `BIN_REGIONS` 판정) C 실행 관리자가 너트 개수를 1 올려 발행합니다(담당자 A 결정 2026-12-01, 시뮬 한정, 계획 §2.8 범위 3번의 예외). 공급기는 C 실행 관리자 안에서 돌므로 같은 `seq`로 이어서 셉니다.
- 담당자 A가 `BinCount` 발행을 구현했습니다(#238, Gazebo 30분 시험에서 `seq` 1~80 빠짐 없음, C를 다시 켠 뒤 81부터 이어짐). 토픽 이름(지금 `/c_sort_goal_receiver/bin_count`, 임시)은 12/2 계약. E 단독 시험은 가짜 개수 발행기(`tools/fake_bin_counts.py`)로도 합니다.

**채움 정도(파생값):** 상자마다 `NORMAL` / `NEAR_FULL` / `FULL`. 파레트의 채움 정도는 **가장 찬 상자**의 것입니다(하나라도 차면 파레트째 바꿈).

| 기준 | 값을 주는 곳 | 지금 쓰는 값 |
|---|---|---|
| `max_count` (= 「꽉 참」, `count ≥ max_count`이면 `FULL`) | 대시보드(담당자 C)에서 설정, 부품 종류별로 받음(§3.1 `SET_MAX_COUNT`) | 기본 10(팀 회의 2026-12-01) |
| `near_full_count` (「꽉 참에 가까움」, `count ≥ near_full_count`이면 `NEAR_FULL`) | 담당자 D가 종류별 **앞당김 개수 `lead_count`**로 줌: 빈 파레트를 가져오는 가장 긴 시간 동안 들어올 개수(ED-02 D 답, `config/logistics/bin_thresholds.yaml`, v0 12/6·실측 12/8) | `max(1, max_count − lead_count)`. 대시보드에서 최대를 바꿔도 `lead_count`는 그대로 두고 매번 다시 계산(E-04). `lead_count`가 없으면 임시값 3(하한 1이라 빈 상자는 `NEAR_FULL`이 아님, E-05). **코드는 아직 「D가 준 `near_full_count`」 방식이라 D 파일이 나오면 `lead_count` 방식으로 바꿈** |
| 최대 개수 상한 `max_count_cap` | 담당자 D(상자에 부품을 채워 보는 실측, D §8.4) | 없음(검사 안 함). 값이 오면 대시보드 입력 검사와 `SET_MAX_COUNT` 거절(`OVER_LIMIT`)에 씀 |

### 4.5 자리 표

**자리·좌표·VDA node·교대 구역은 담당자 D의 [`config/logistics/layout.yaml`](../../config/logistics/layout.yaml)을 E가 직접 읽습니다**(2026-12-04, `config.py`). E 설정(`robot_ws/src/central_agent/config/slots.yaml`)에는 D 파일에 없는 것만 둡니다: E 임시 자리, 자리 규칙, 상자 모델·색, 시작 때 파레트 배치. E는 점유·예약만 바꿉니다.

| 필드 | 설명 |
|---|---|
| `slot_id` | D v0(강의실 배치): `CELL_1`·`CELL_2`(셀 앞자리, 볼트 파레트), `CELL_NUT`(너트 상자, 운반 안 함), `SHIP_1`·`SHIP_2`(출하장 = 비우는 곳), `CHARGER_1`, `PARK`(충전소와 같은 좌표). **E 임시:** `STORE_1`·`STORE_2`(아래) |
| `kind` | `CELL` / `STAGE`(예비, 지금 배치엔 없음) / `STORE`(빈 파레트 보관) / `DRAIN`(출하장) / `CHARGER` / `PARK` |
| `vda_node_id` | VDA `order` node 이름 = `slot_id`(D 답, A 연결부 node 표와 같음) |
| `zone_id` | 이 자리가 속한 교대 구역(D `zones`). 비면 구역 밖 → 들어갈 때 잠금 필요 없음 |
| `transport` | `false`면 이동 로봇이 들어가지 않음(너트 셀). E는 그 자리의 파레트를 옮기는 작업을 만들지 않음 |
| `pose` | 지도 좌표(m). E는 배터리 소모 어림에만 씀 |
| `passes_through` | (E 자리 규칙) 들고 나올 때 지나는 자리 — 그 자리가 비어 있어야 함. D v0: **`SHIP_2`는 `SHIP_1`이 비어 있을 때만**(접근점이 `SHIP_1` 파레트와 0.02 m) |
| `occupied_by` | 파레트 id 또는 없음(E 기록) |
| `reserved_by` | 작업 id 또는 없음(두 작업이 같은 자리를 겨누지 않게) |

- **E 임시 보관 자리 `STORE_1`·`STORE_2`:** D v0에는 빈 파레트 자리(`STAGE`·`STORE`)가 없습니다(D: 사용자 결정 대기). 없으면 첫 교체 뒤 빈 셀을 채울 빈 파레트를 가져올 곳이 없어, D가 정할 때까지 E 설정에 임시로 둡니다(E 결정 2026-12-04). 좌표는 출하 줄 옆의 자리 표시이고, A 연결부 node 표·B 도킹 자리에 없으므로 **실제 로봇으로는 이 자리 운반을 할 수 없습니다.** D가 위치를 정하면 그 값을 쓰고 임시 자리는 지웁니다(같은 이름이 D 파일에 생기면 E가 설정 오류로 알려 줌). 협업 요청 ED-04.
- **파레트 배치(시작):** `CELL_1` P1(쓰는 파레트, `pallet_p1`), `CELL_2` P2(대기, `pallet_p2`), `STORE_1`·`STORE_2` P3·P4(빈 파레트, Gazebo 모델 아직 없음), `CELL_NUT` 너트 상자 PN.
- 빈 공간 확인을 감지로 할지는 정할 것(§2.8.2 5단계) — 지금은 **자리 표만** 씁니다.

### 4.6 교대 구역 잠금 (E 주인)

```text
ZoneLock { zone_id, holder: NONE | ARM | AMR(serial), lease_id, granted_at,
           lease_until, priority: ARM | AMR, handover_requested, waiting: [ARM | AMR] }
```

- 들어가는 쪽이 요청 → E가 허가 → 다 쓰면 반납. 허가에는 `lease_id`를 줍니다.
- **분류 팔은 실행 중 잠금을 매 건 요청하지 않고 임대를 갱신하며 쥡니다**(기본이 분류 팔 우선이므로, 협업 요청 EX-01 회신으로 확정). 갱신은 같은 `lease_id`로 다시 `ACQUIRE`합니다.
- **넘김 요청:** E가 이동 로봇에 구역을 주려면 `ZoneLockState.handover_requested = true`를 냅니다. 분류 팔은 들고 있는 한 건을 마치고 HOME(구역 밖)으로 간 뒤 반납하고, 그동안 새 목표를 받지 않습니다. 다시 잠금을 받으면 새 목표를 받습니다. 이것이 「든 채 넘기지 않음」을 지키는 방법입니다(§2.8.2).
- **이동 로봇 연결부는 node 단위로** 요청·반납합니다.
- **임대 시간**(`lease_until`)을 둬서, 잠금을 쥔 쪽이 끊기면 영원히 막히지 않게 합니다. 끝난 뒤에도 바로 남에게 주지 않고 **그쪽이 구역 밖임을 확인한 뒤** 넘깁니다(팔: `in_handover_zone = false`·`holding_part = false`, 로봇: 자리·위치). 확인이 안 되면 사용자 복구로 넘깁니다.
- 분류 팔 쪽 C 실행기와 이동 로봇 연결부가 **같은 서비스**(§3.1 `ZoneLock`)를 씁니다. 서비스·토픽 이름, 넘김 요청 필드 이름, 임대 시간 값은 12/2 계약에서 정합니다. 이동 로봇 연결부 쪽 클라이언트는 담당자 A가 만들어 두었습니다(#239, 기본 꺼짐).
- **구역 수: 셀 자리마다 하나**(`HZ_CELL_1`·`HZ_CELL_2`, 12/2 팀 회의 §12.3 ⓐ, D `layout.yaml` `zones`, A 연결부 설정과 같은 이름). 한 셀의 파레트를 바꾸는 동안 분류 팔은 다른 셀의 파레트에 계속 놓습니다. 너트 셀은 로봇이 들어가지 않아 구역이 없습니다. E는 구역 이름을 D 파일에서 읽습니다(`agent.yaml`의 `zone_lock.zones`는 없앰).

### 4.7 현재 놓을 상자 표 (E 주인)

```text
PlaceTable { issued_at, entries: { BOLT_A: Entry, BOLT_B: Entry, NUT: Entry } }
Entry      { part_class, active, bin_id, pallet_id, slot_id, color, generation }
```

- **세대 번호는 부품 종류별**입니다(계획 v2.5 §2.8.3, 협업 요청 EX-01 회신). `ACTIVE` 파레트가 바뀌면 **그 파레트에 있는 종류들의 `generation`**이 오릅니다. 볼트 파레트는 A·B가 함께(내릴 때 +1, 올릴 때 +1), 너트는 그대로입니다(A §12.3 ⓑ).
- 분류 팔 쪽은 `SortPart` 목표에 그 종류의 세대(`place_table_generation`)를 붙이고, C 실행기는 목표를 받을 때와 놓기 직전에 같은 종류의 세대와 비교해 다르면 놓지 않습니다(담당자 A 구현).
- **색 상자 관측(담당자 B 동의 2026-12-02, EB-01):** B는 표의 `slot_id` 근처에서 그 항목의 `color` 상자를 찾아, 결과에 같은 `bin_id`·그 종류의 세대를 붙여 냅니다. 표가 바뀌면 다음 영상부터 새 세대로 내고 옛 세대 관측은 내지 않습니다. 못 찾으면 「못 찾음」으로 냅니다. 관측 필드는 D의 `BinObservation` 안에 둡니다(회의 #22 확정).
- 바뀌지 않아도 주기적으로(제안 1 s) 같은 표를 다시 냅니다 → 받는 쪽이 「오래됨」을 판정할 수 있게(§2.8 「중앙 에이전트가 없을 때 분류 팔 기본 동작」). 1 s·3 s 값은 12/2 계약(받는 쪽 기준이 재발행 주기의 몇 배인지만 맞추면 됨).
- 어떤 부품 종류의 활성 상자가 없으면(교체 중) 그 항목을 `active = false`로 냅니다. 분류 팔은 그 종류의 새 목표를 받지 않습니다(`~/set_sort_plan`의 `HOLD`와 같은 동작, §5.3).

## 5. 작업 모델

### 5.1 작업의 단위: VDA `order` 1건 = 작업 1건

작업을 작게 둬야 실패 지점이 분명하고 재시도가 쉽습니다. 여러 작업을 묶은 것은 **계획**(§5.3)이라 부릅니다.

| 작업 종류 | 뜻 | VDA `order` 모양(제안) |
|---|---|---|
| `MOVE_PALLET` | 파레트를 자리 A에서 B로 | node[A](도킹·붙이기·들기) → edge → node[B](내리기·떼기) |
| `CHARGE` | 충전소로 가서 충전 | node[CHARGER](`startCharging`) |
| `GO_TO` | 빈 몸으로 자리 이동(대기 자리 복귀 등) | node[목표] |

```text
Task { task_id, kind, plan_id, priority, robot (serial | none),
       pallet_id, from_slot, to_slot, needs_zone_lock,
       state, order_id, order_update_id, attempts, max_attempts,
       fail_reason, created_at, dispatched_at, finished_at   # 시각은 시뮬·실제 둘 다 }
```

### 5.2 작업 상태 전이

```mermaid
stateDiagram-v2
    [*] --> PENDING
    PENDING --> ASSIGNED: 로봇 IDLE·배터리 충분·자리 예약됨
    ASSIGNED --> WAIT_LOCK: 교대 구역 자리 포함
    WAIT_LOCK --> DISPATCHED: 잠금 허가
    ASSIGNED --> DISPATCHED: 잠금 불필요
    DISPATCHED --> RUNNING: state.orderId가 내 order와 같음
    DISPATCHED --> FAILED: 수락 시간 초과
    RUNNING --> SUCCEEDED: 마지막 node 도달 + 모든 action FINISHED
    RUNNING --> FAILED: action FAILED / FATAL 오류 / 로봇 끊김
    FAILED --> PENDING: 자동 재시도 허용(§8)
    FAILED --> BLOCKED: 사용자 결정 필요
    BLOCKED --> PENDING: 사용자 재시도
    BLOCKED --> CANCELED: 사용자 취소
    PENDING --> CANCELED: 정지·계획 취소
    SUCCEEDED --> [*]
    CANCELED --> [*]
```

**작업이 끝날 때 E가 바꾸는 것 (한 곳에서만):**

| 사건 | 파레트 등록부 | 자리 표 | 잠금 |
|---|---|---|---|
| `MOVE_PALLET` 붙이기 action `FINISHED` | `location = OnRobot`, `IN_TRANSIT` | from 자리 `occupied_by` 비움 | — |
| `MOVE_PALLET` `SUCCEEDED` | `location = to`, 상태는 계획이 정함 | to 자리 점유, 예약 해제 | 교대 구역 나간 것 확인 뒤 반납 |
| 붙이기 전 `FAILED` | 그대로 | from 그대로, to 예약 해제 | 반납 |
| 붙인 뒤 `FAILED` | `IN_TRANSIT` 유지(**로봇 위에 있다고 봄**) | to 예약 해제 | 로봇 위치가 구역 밖일 때만 반납 |

### 5.3 계획: 파레트 교체 (§2.8.2를 작업으로 풀기, 12/2 팀 회의 §12.3)

셀 앞자리 둘(`CELL_1`·`CELL_2`)에 볼트 파레트가 하나씩 있고, 하나는 쓰는 파레트(`ACTIVE`), 하나는 대기 파레트(`STAGED`)입니다. **쓰는 파레트의 A·B 중 하나라도 차면 같은 판단 주기에 두 종류 모두 대기 파레트로 넘기고**(세대 함께 +1씩, HOLD 없음), 찬 파레트를 출하장으로 뺀 뒤 빈 셀에 빈 파레트를 새 대기 파레트로 채웁니다. 판단은 매 tick 파레트 상태에서 다시 계산합니다(재시작에도 안전). **코드 반영 2026-12-04**(`planner._swap_decisions`).

| 순서 | 계기 | 결정·작업 | 파레트 상태 변화 |
|---|---|---|---|
| 1 | 쓰는 파레트 P1의 상자 하나가 `FULL` | (작업 아님) P1을 표에서 내리고, 셀의 대기 파레트 P2를 올림(`DEACTIVATE`·`ACTIVATE` 같은 tick). 볼트 A·B 세대 각 +2 | P1 `ACTIVE → FULL_WAITING`, P2 `STAGED → ACTIVE` |
| 2 | 1 직후 | `MOVE_PALLET(CELL_1 → SHIP_k)`(P1, 출하장은 안쪽 `SHIP_2`부터) — 셀 1 구역 잠금 | `FULL_WAITING → IN_TRANSIT → AT_DRAIN` |
| 3 | 셀 1이 빔(P1을 든 순간) | `MOVE_PALLET(빈 파레트 자리 → CELL_1)`(새 대기 파레트). 출하장에서 비운 파레트가 있으면 그것을, 없으면 `STORE`에서 | 빈 파레트 `EMPTY_READY → STAGED` |
| 4 | 2 성공 | 비우기(시뮬은 개수 0으로) | `AT_DRAIN → EMPTIED → EMPTY_READY` |
| 5 | 4 뒤, 셀이 다 차 있으면 | `MOVE_PALLET(SHIP_k → STORE)` | `EMPTY_READY` 그대로 |

- **대기 파레트가 없을 때만 HOLD:** 셀 채우기(3)가 끝나기 전에 쓰는 파레트가 또 차면, 볼트 A·B 두 종류 모두 `~/set_sort_plan` `HOLD`(그 뒤 세대)를 보냅니다. 빈 파레트가 셀에 닿으면 그 파레트를 올리고(`ACTIVATE`) `PLACE`로 돌립니다. 너트는 그대로 `PLACE`.
- **우선순위:** 쓰는 파레트가 없을 때의 셀 채우기는 P1, 쓰는 파레트가 있을 때(다음 교체 준비)는 P3입니다(§6.2).
- **출하장 규칙(D v0):** `SHIP_2` 접근점은 `SHIP_1` 파레트와 0.02 m라 `SHIP_1`이 비어 있을 때만 `SHIP_2`에 넣고 뺍니다(E `slot_rules` `passes_through`). 그래서 안쪽 `SHIP_2`부터 채우고, 꺼낼 때는 바깥 `SHIP_1`부터 꺼냅니다.
- **`~/set_sort_plan` (협업 요청 EA-02 회신으로 확정):** 요청은 부품 종류별 `PLACE`/`HOLD`, 그 종류의 표 세대, `initiator`. 진행 중인 한 건을 마친 뒤 적용되고, `HOLD`인 종류의 새 목표는 거부됩니다.
- **볼트는 흘려보내지 않습니다.** 벨트 끝은 너트 경사판으로 이어져 흘려보낸 볼트가 너트 상자로 들어가 개수가 틀어집니다. 그래서 교체 중인 볼트 종류는 `HOLD`(그 종류는 집지 않음)뿐입니다.
- **너트(N3, 회의 #7·#21):** 너트 상자는 운반하지 않습니다(`CELL_NUT` `transport: false`). 꽉 차면 E는 너트 상자를 표에서 내리고(`FULL_WAITING`, `NUT` `HOLD`) 화면에 알립니다(`NOTIFY` 한 번). 사람이 비운 뒤 화면이 **`EMPTY_BIN`**(`part_class` = `NUT`)을 보내면 개수를 0으로 하고 다시 올립니다(너트 세대 +2 → C도 0부터). 명령 이름은 E 제안(C와 정할 것). 옛 처리 「너트 빼기 작업을 `BLOCKED`(`NUT_SWAP_NEEDS_USER`)로」는 없앰.
- **`plan_id`:** 빠지는 파레트 하나의 작업(빼기·되돌리기)은 `SWAP/{파레트}/{그 파레트가 ACTIVE가 된 세대}`, 셀 채우기는 `FILL/{셀}`입니다(#246: 표 세대를 그대로 쓰면 한 교체가 갈라짐).
- **보관 자리가 없으면**(D v0) 첫 교체 뒤 빈 셀을 채울 수 없어, E 임시 `STORE`를 씁니다(§4.5).

### 5.4 VDA 매핑과 판정 (담당자 A 동의, 협업 요청 EA-04·EX-02 회신)

- `orderId` = `task_id`, 재시도는 같은 `orderId`가 아닌 **새 `orderId`**(`task_id#attempt`)로 보냅니다. 갱신(`orderUpdateId`)은 이번 범위에서 쓰지 않습니다.
- `MOVE_PALLET` = 출발 node(`pick`) → edge → 도착 node(`drop`). `pick` = 붙이기 + 들기 판 올림, `drop` = 들기 판 내림 + 떼기, 충전은 `startCharging`/`stopCharging`. **`pick`·`drop`은 VDA 3.0.0 §6.2.3 사전 정의 동작으로 담당자 C가 확인**했습니다(EX-02 C 회신). 로봇 연결부는 이름 → 동작 대응을 설정 파일로 둡니다. `stopCharging`은 `instantActions`로 보냅니다(EC-02 C 제안).
- **`loadId`(담당자 A 보탬 2026-12-01):** `pick`·`drop`의 `actionParameters`에 `loadId` = **파레트의 Gazebo 모델 이름**(예 `pallet_bolt_a`)을 넣습니다. 로봇 쪽은 파레트마다 리프트 서비스(`lift/{loadId}/pick`)를 고르므로, 없거나 영문·숫자·`_` 밖의 글자가 있으면 order를 `INVALID_ORDER_ACTION`으로 거부합니다. E는 파레트마다 설정 `load_id`를 두고(없으면 `pallet_id`), 같은 규칙으로 켤 때 검사합니다. 구현: `central_agent/vda.py` `build_order`(#248, 로봇 쪽 검사 함수로 교차 시험). `P4`~`P6`은 아직 Gazebo 모델이 없어 A·D와 정할 것.
- 모든 action `blockingType = HARD`(움직이면서 붙이지 않음).
- **붙었는지:** 로봇 연결부가 Gazebo `DetachableJoint` 상태로 `state.loads`(`loadId` = 위의 파레트 모델 이름)를 넣고 뺍니다. `pick` 도중 실패해도 붙었는지 알 수 있으므로 §8.2의 「들지 않음이 확인됨」을 이것으로 판정합니다.
- **끊김:** 로봇 연결부가 MQTT last will로 `connection = CONNECTION_BROKEN`(VDA 3.0.0 값, A 정정)을 둡니다. E는 이것으로 `OFFLINE`을 압니다.
- **오류 이름(A 보탬):** 거부(`WARNING`) `VALIDATION_FAILURE`·`INVALID_ORDER_ACTION`·`OUTDATED_ORDER_UPDATE`·`SAME_ORDER_UPDATE_ID`·`OTHER_ORDER_ACTIVE`·`NO_ROUTE_TO_TARGET`, 주행 실패 `NODE_UNREACHABLE`(`CRITICAL`), 동작 실패 `ACTION_FAILED`(`CRITICAL`, 프로젝트가 정한 이름). 주행이 실패해도 남은 action을 모두 `FAILED`로 바꾸므로 아래 실패 판정으로 알 수 있습니다. E는 `errorType`을 작업의 `fail_reason`에 그대로 넣습니다.
- 성공: `lastNodeId == 마지막 node` 이고 이 order의 모든 `actionStatus == FINISHED`.
- 실패: 이 order의 action 하나라도 `FAILED`, 또는 `errorLevel == FATAL`, 또는 `RUNNING` 중 로봇 `OFFLINE`이 기준 시간 넘게 지속.
- 수락 시간 초과: `DISPATCHED` 뒤 기준 시간 안에 `state.orderId`가 바뀌지 않으면 실패(값은 정할 것).
- `state` 주기는 12/6까지 정합니다(E 안 1 s). 그 전에는 사건마다 오는 `state`로 판정하고 주기는 설정값으로 둡니다.
- **거부 알아내기:** 로봇은 order를 거부해도 `state.orderId`를 예전 order로 둡니다. E는 `WARNING` 오류의 `errorReferences`에 이 `orderId`가 있으면 거부(실패)로 봅니다. action이 없는 order(`GO_TO`)는 `CRITICAL` 오류로 실패를 압니다.
- **구현(2026-12-02):** `central_agent/vda.py` `apply_state`·`apply_connection`(콜백: 사본만 바꿈) → tick에서 `update_tasks`(판정) → planner. 수락 시간 초과 `ACCEPT_TIMEOUT`(설정 `order_accept_timeout_s`, 임시 10 s), RUNNING 중 `state`가 끊긴 지 `offline_grace_s`(임시 5 s)를 넘으면 `CONNECTION_LOST`. A 연결부가 `state`를 1 s마다 보내므로(`state_period_s`) 맞는 기준입니다.
- **`STOP`과 `cancelOrder`(EA-08, 2026-12-08):** `STOPPING` 중 로봇이 하고 있는(`RUNNING`) 작업이 있으면 로봇마다 한 번 `instantActions` `cancelOrder`(`actionParameters` `orderId`)를 보냅니다. 끝났는지는 `orderId`가 아니라(취소 뒤에도 같은 값) `state.instantActionStates`에서 그 `actionId`가 `FINISHED`인지로 봅니다. 그때까지는 그 로봇의 작업을 판정하지 않습니다(취소 중엔 남은 action이 먼저 `FAILED`로 보이고 돌던 `pick`·`drop`은 끝까지 감, A 회신). `FINISHED`면 최종 `loads`로 한 번 판정합니다: 이미 끝났으면 성공, 파레트가 붙었으면 `attached`, 그 밖에는 `FAILED`(`CANCELED_BY_STOP`)로 바꾸고 §5.3의 `STOPPING` 규칙이 `CANCELED`(든 파레트가 있으면 `BLOCKED`)로 정리합니다. 로봇이 `FAILED`(`NO_ORDER_TO_CANCEL`)로 답하면 그 order는 이미 끝난 것이므로 평소 판정으로 돌아가고, `cancel_timeout_s`(임시 30 s) 안에 안 끝나도 평소 판정으로 돌아갑니다. 로봇이 아직 받지 않은(`DISPATCHED`) 작업에는 보내지 않습니다(받으면 `RUNNING`, 거부·시간 초과면 실패). 같은 order에 두 번 보내지 않습니다(두 번째는 로봇이 `NO_ORDER_TO_CANCEL`로 거절해 「이미 끝남」으로 잘못 읽힘). 구현: `central_agent/core.py` `_send_cancel_orders`·`_progress_cancels`, `vda.py` `build_cancel_order`·`finish_cancel`.

## 6. 판단 규칙 (규칙 기반 배정 초안)

tick마다 아래를 위에서부터 차례로 봅니다. 한 tick에 로봇 1대에 새 작업은 최대 1건.

### 6.1 막는 조건 (하나라도 맞으면 새 작업을 내지 않음)

1. `mode ≠ RUNNING`.
2. 분류 팔 사본 또는 로봇 사본이 오래됨 → 잠금 새 허가도 하지 않음.
3. 로봇 `FAULT` 또는 `OFFLINE`.
4. 사용자 결정 대기(`BLOCKED`) 작업이 그 로봇에 걸려 있음.

### 6.2 우선순위

| 순위 | 작업 | 생기는 조건 |
|---|---|---|
| P0 | 복구 작업 | §8 |
| P1 | 꽉 찬 파레트 빼기(§5.3 순서 2), 쓰는 파레트가 없을 때 빈 셀 채우기(순서 3) | 파레트 `FULL`, 셀이 빔 |
| P2 | 긴급 충전 | `soc < 위험 기준` 이고 운반 중이 아님 |
| P3 | 빈 셀에 다음 대기 파레트 넣기(§5.3 순서 3, 쓰는 파레트가 있을 때) | 셀이 빔 |
| P4 | 충전 | `LOW_BATTERY` |
| P5 | 비운 파레트 되돌리기(§5.3 순서 5) | 출하장의 `EMPTY_READY`, 셀이 다 차 있음 |
| P6 | 대기 자리로 | 할 일 없음, 로봇이 교대 구역 안에 있음 |

같은 순위면 먼저 생긴 작업부터(후보가 둘 이상이고 안전 작업이 아닐 때만 LLM이 순서를 바꿀 수 있음, §6.4). 이동 로봇이 2대가 되면 「작업 시작 자리까지 가장 가까운 IDLE 로봇」을 붙입니다(지금은 1대라 배정은 사실상 순서 정하기).

### 6.3 배터리 규칙

- 낮음·회복 기준은 `ts_power` 방식의 히스테리시스(참고값 30 % / 60 %, 정할 것, §2.8 값 미결).
- 새 `MOVE_PALLET`를 맡기기 전에 **예상 소모**(경로 길이 × 주행 소모 + 시간 × 정지 소모)를 더해 끝난 뒤 잔량이 위험 기준보다 높을 때만 맡깁니다. 경로 길이는 D의 지점 그래프로 어림합니다.
- 운반 중 낮음이 되면 **그 운반은 끝내고** 충전(파레트를 든 채 충전하러 가지 않음). 정할 것: §2.8 값 미결 「운반 중 잔량 부족 시 처리」.
- `CHARGE`는 `charging = true`이고 잔량이 회복 기준을 넘으면 `stopCharging`으로 끝냅니다.
- **충전 중 끼워 넣기(D 회신 5, E 결정 2026-12-01):** 「꽉 참」 운반(P1)이 기다리고 있고 잔량이 낮음 기준(30 %)보다 높으면 충전을 멈추고(`stopCharging`) 운반을 맡깁니다. 운반 뒤 예상 잔량이 위험 기준(15 %) 위일 때만입니다. 다음 대기 파레트 넣기(P3)는 충전을 끊지 않습니다. 그래서 D의 `T_busy_max`에는 충전 시간을 넣지 않습니다. 충전을 멈춘 로봇은 회복 기준 전이라 「낮음」으로 남지만, 낮음 기준보다 높으면 P1만 맡습니다. **코드 반영 2026-12-03**(`planner._assign`). 옛 규칙 「셀이 비었는데 미리 가져다 두기가 시작 전이면 취소하고 셀로 바로」는 `STAGE` 자리가 없어져 2026-12-04에 없앰.

### 6.4 LLM 조언 (A 협업 요청 E-19, 구현 2026-12-10, 기본 꺼짐)

규칙이 만든 「지금 맡을 수 있는 작업 후보」가 둘 이상일 때만 LLM이 어느 것을 먼저 할지 하나 고르고 이유 한 문장을 냅니다. 규칙이 틀린 답을 버리므로, LLM은 순서만 바꿀 수 있고 새 작업을 만들거나 안전 규칙을 건드릴 수 없습니다.

| 항목 | 내용 |
|---|---|
| 언제 묻나 | `_assign`에서 로봇이 맡을 수 있는 후보(배터리·예약 검사를 통과한 것)가 2개 이상이고 **첫 후보가 P0 복구·P1 교체·P2 긴급 충전이 아닐 때만**. 후보가 하나거나 첫 후보가 안전 작업이면 규칙 순위 그대로 |
| 안전 결정 | 꽉 찬 파레트 교체, 교대 구역 잠금, 복구·재시도·사람 승인, 놓을 상자 표 변경은 `_assign` 밖의 별도 함수가 정하며 LLM에 맡기지 않음 |
| LLM에 주는 것 | 후보(작업 번호·종류·순위·파레트·출발/도착 자리·예상 배터리 소모), 로봇 배터리 %와 구간(`LOW`/`OK`)·위치 node, 파레트별 상태·자리·채움 정도 |
| 답 형식과 검사 | JSON `{"pick": "<task_id>", "reason": "<한 문장>"}`. `pick`이 후보에 없거나 형식이 틀리면 버림(`parse_choice`). 이유는 120자까지 |
| 답을 기다리는 시간 | 후보가 갈리면 그 로봇의 배정을 답이 올 때까지 **최대 `timeout_s`(기본 3 s)만 미룸**(`WAIT`). 미루지 않으면 규칙이 첫 후보를 바로 배정해 후보 목록이 바뀌고 늦게 온 답이 쓸모없어짐(2026-12-10 시험에서 확인: 호출 2번, 반영 0건 → 미루기 추가 뒤 반영 2건). 제한 시간 뒤에도 답이 없으면 규칙 순위. 판단 주기와 다른 로봇·작업은 막히지 않고, 호출은 별도 스레드 |
| 다시 묻는 때 | **후보 목록(과 배터리 구간)이 바뀔 때만** 묻고 답을 기억. 같은 목록이어도 `recheck_s`(기본 30 s)가 지나면 다시 묻되 새 답이 올 때까지 기억한 답을 씀. 한 번에 한 건만 호출 |
| 실패 | 오류·시간 초과(`timeout_s`, 기본 3 s)·검사 탈락은 기억해 `recheck_s` 동안 다시 부르지 않고 규칙 순위로 진행 |
| 끄기 | `agent.yaml` `llm.enabled: false`(기본). 끄면 이전과 똑같이 동작(기존 시험 303건 그대로 통과) |
| 백엔드 | `ollama`(PC에서 직접 돌림, 기본 `qwen2.5:3b`)와 `claude`(Claude API, 공식 `anthropic` SDK, 기본 `claude-haiku-5-5`). 키는 저장소에 두지 않고 환경 변수(`ANTHROPIC_API_KEY`) 또는 `ant auth login`으로만 받음. 설정 `llm.backend`로 고름 |
| 시작 | Ollama는 첫 로딩에 약 10 s 걸려(이 PC) 시작할 때 미리 불러 두고(`warmup`) 모델을 30분 메모리에 둠(`keep_alive`) |
| 기록 | LLM이 고른 배정은 사건 기록(jsonl)에 `llm_assign`(작업·로봇·`note` = `LLM: <이유>`)으로, 호출 결과·실패·준비는 `llm`(`text`)으로 남음(§10). 화면 표시는 아직 없음(상태 필드 미정, C와 정할 것) |

**확인한 것(2026-12-10, 이 PC: RTX 3050, Ollama 0.40.21, `qwen2.5:3b`):** 단위 시험 32개(답 검사, 기억·다시 묻기, 실패 시 규칙으로, 안전 작업은 묻지 않음, 꺼짐 기본). 실제 모델 호출은 로딩 뒤 0.5~1.2 s에 유효한 JSON을 냈고, 배터리 22 %에서 충전을 골랐습니다. 처음 상태에서 `warmup`부터 `_assign`까지 돌려 첫 판단이 0.002 s에 규칙 순위로 돌아오고 두 번째 판단부터 LLM 선택이 반영되는 것을 확인했습니다.

**확인하지 못한 것:** Claude API 실제 호출(`anthropic` 패키지·키 없음, 요청 모양만 가짜 클라이언트로 시험). 3B 모델의 판단 품질(배터리 80 %일 때 이유 문장이 길고 `NEAR_FULL`을 「가득 찬」으로 표현하는 등 어긋남이 있었음). 통합 시나리오(Gazebo·실제 연결부)에서의 빈도와 품질. 아래 「후보 빈도」는 시뮬레이션이다.

**후보 빈도(2026-12-10, 시뮬레이션):** 실제 판단 코드에 가짜 이동 로봇 1대·가짜 분류 팔(볼트 A·B)을 붙인 메모리 루프에서 LLM을 부르게 되는 판단(후보 2개 이상이고 첫 후보가 P0~P2가 아님)을 셌다. **A 기준선 속도(30 s에 1개)에서는 2시간 동안 0회**(배터리 소모를 빠르게 하거나 30 %에서 시작해도 0회). 5 s 간격에서도 0회, 2 s 간격에서 30분에 78회, 0.5 s 간격에서 57회였다. 갈린 경우는 빈 파레트 가져다 두기(P3)와 비운 파레트 되돌리기(P5) 사이뿐이었고 충전과 운반이 함께 후보가 된 적은 없다. 따라서 실제 속도에서는 LLM이 순서를 바꾸는 일이 거의 없고, 시연에서 보이려면 시험용 시나리오(분류 간격 2 s 이하)가 필요하다(협업 요청 §9 E-19). 이 수치는 가짜 로봇 이동 시간 2 s 같은 가정값에 의존하고 12/10 통합 기록이 아니다.

**시험용 장면 S10(2026-12-10, 협업 요청 §9 E-19 선택지 ①):** `tools/scenarios.py`의 `S10`은 분류 간격 0.5 s로 후보가 갈리게 만들고, 「P3 이하 PENDING 작업이 둘 이상 동시에 기다리는 순간」이 3번 이상 나오면 통과한다(상태만 보므로 LLM을 켜지 않아도 통과). 실행기에 `--llm ollama|claude [--llm-model 이름]`을 주면 E 노드가 설정 파일을 고치지 않고 LLM 조언을 켜고, 끝나면 notes에 「고른 배정 N건, 호출 실패 N건」을 적는다. 장면은 `LLM_SCENES`에 `LlmScene`으로 모으며, 선택지 ②(충전과 운반이 함께 후보가 되는 상황 등)를 더할 때는 장면 하나를 더 넣으면 된다. 실제 실행기(`ros2 run central_agent run_scenarios S10 [--llm ollama]`, ROS 노드·MQTT·가짜 상대)로 LLM 없이 통과(57.7 s), `--llm ollama`로도 통과(97.8 s)했고 LLM이 고른 배정 2건(이유 포함)이 사건 기록에 남았다(2026-12-10). Gazebo·실제 연결부와는 돌려 보지 못했다.

## 7. 교대 구역 잠금 규칙

1. 기본은 분류 팔 우선. **그 구역 자리의 파레트가 `FULL`이 되거나 그 구역을 지나는 작업이 실제로 생기면** 그 구역만 이동 로봇 우선(§2.8.2). 구역이 셀 자리마다 하나라(§4.6) 다른 셀의 꽉 참은 세지 않습니다 — 파레트가 넘어간 셀에서 분류 팔이 계속 놓아야 하기 때문입니다(2026-12-04, 전에는 「어떤 파레트라도」). 0.1의 「`NEAR_FULL`부터」는 D의 `lead_count`(예 7)면 개수 3부터 거의 내내 이동 로봇 우선이 되고, 미리 가져다 두기는 구역 밖 작업이라 잠금이 필요 없어 늦췄습니다(D 회신 8). 사용자 결정 대기(`BLOCKED`·`FAILED`) 작업과 그 파레트는 세지 않습니다(너트 교체 확인을 기다리는 동안 분류 팔을 굶기지 않게). **코드 반영 2026-12-03**.
2. 우선 쪽이 바뀌어도 **쥔 쪽에게서 빼앗지 않습니다.** 이동 로봇에 구역이 필요하면 E는 넘김 요청(`handover_requested`)을 내고, 분류 팔이 들고 있는 한 건을 마치고 HOME으로 간 뒤 반납하기를 기다립니다(§4.6). 반납되면 기다리는 줄에서 우선 쪽에 다음 허가를 줍니다.
3. 넘김 요청을 낸 동안에는 분류 팔의 갱신(같은 `lease_id`로 `ACQUIRE`)은 받아 주되 새 임대는 주지 않습니다. 이동 로봇 작업이 끝나 반납하면 넘김 요청을 내리고 분류 팔에 다시 허가합니다(굶음 방지).
4. 잠금을 쥔 쪽의 사본이 오래되면 허가를 그대로 두고 사용자 복구로 넘깁니다(누가 구역 안에 있는지 모르므로 자동으로 넘기지 않음).

## 8. 복구 모델

### 8.1 분류 팔 잠금 (§2.1 「복구 승인 규칙」 그대로)

| 조건 | E 동작 |
|---|---|
| `auto_recovery = false` | 기록하고 화면에 「사용자 승인 대기」. 아무것도 보내지 않음 |
| 켜짐, `auto_recovery_allowed = true`, 이 `lock_id`에서 E가 아직 시도 안 함, 전체 상한 미만 | 교대 구역 잠금을 먼저 잡은 뒤(§2.8 계약 미결 「동시 복구」) `~/recover_run`(`lock_id`, `initiator = AGENT`, `auto_recovery_switch = true`)을 1회 호출 |
| 자동 복구 실패 | 스위치와 상관없이 사용자 승인으로 넘김 |
| 그 밖의 원인 | 사용자 전용 |

자동 허용 여부는 **C가 판정한 `auto_recovery_allowed`를 따릅니다.** E가 원인 표를 따로 들고 있으면 두 곳의 판정이 어긋날 수 있기 때문입니다.

**`~/recover_run` (협업 요청 EA-02 회신으로 확정, 이름은 12/2 계약):** 요청 `int64 lock_id`, `string initiator`(`USER`/`AGENT`), `bool auto_recovery_switch` → 응답 `accepted`·`reason`. `lock_id`가 지금 잠금과 다르면 거부(`LOCK_CHANGED`, 이름 미정), `AGENT`인데 `auto_recovery_allowed`가 거짓이면 거부(`AUTO_RECOVERY_NOT_ALLOWED`, 이름 미정). E는 `LOCK_CHANGED`를 받으면 새 잠금으로 보고 다시 조회부터 합니다. 기존 `~/recover`(Trigger)는 TCP 서버용으로 남고 `initiator = USER`로 같은 경로를 탑니다. 복구 기록(원인·시작한 쪽·시도 번호·스위치·결과·시각)은 C가 남기고, E도 같은 필드로 자기 기록에 남깁니다(§10).

### 8.2 이동 로봇 작업 실패 (2026-12-11 바꿈, 처음 표는 계획 v2.5 §2.1 「복구 승인 규칙」)

처음 E 제안 표가 계획 문서 §2.1에 들어갔고(협업 요청 EA-05 회신), 2026-12-11 E가 아래처럼 바꿨습니다(A에 알림). 계획 문서 §2.1은 아직 처음 표(재시도 1회, 든 뒤 실패는 사용자 전용)입니다.

| 실패 | 자동 허용? | 판정에 쓰는 값 |
|---|---|---|
| 붙이기 전 주행·도킹 실패 | 자동 재시도 3회(작업당). 다 쓰면 사용자 | `loads` 비어 있음, `localized = true` |
| 붙이기(`pick`) 실패, 들지 않음이 확인됨 | 자동 재시도 3회(작업당) | `loads` 비어 있음(§5.4) |
| 붙인 뒤 주행 실패 | 자동 재시도 3회(작업당). **그 로봇에 도착 자리 `drop`만** 다시 보냄(`pick` 없음) | `loads`에 파레트 있음, 연결부 오류가 `FATAL` 아님 |
| 내리기(`drop`) 실패·칸 들어가기 실패(연결부 「파레트 밑」 `FATAL`) | 사용자 전용 | `errors`에 `FATAL` |
| 로봇 `OFFLINE`·`FATAL`·비상 정지·위치 잃음 | 사용자 전용 | `connection`, `errors`, `safetyState.activeEmergencyStop`, `localized = false` |

모든 자동 시도는 §8.1과 같은 「자동 복구 스위치」와 「실행 전체 상한」(분류 팔·이동 로봇 함께)을 씁니다. 실행 전체 상한 값과 자동 복구 뒤 재시작을 사용자 「시작」으로 할지는 계획 §2.8 「값 미결」에 남아 있으므로, 상한은 설정값(기본 3)으로 둡니다. 잠금당 1회·작업당 3회 규칙만으로도 무한 재시도는 없습니다. 사용자 `RETRY`는 스위치와 상관없이 받고(든 작업도), 든 작업의 `CANCEL`은 파레트를 둘 곳이 없어 거절(`BAD_STATE`, 사용자 복구)합니다.

### 8.3 구현 (2026-12-02, `central_agent/recovery.py`)

- **이동 로봇 자동 재시도 대상(2026-12-11 바꿈):** 실패 이유가 `NODE_UNREACHABLE`(주행)·`ACTION_FAILED`(동작)이고, 로봇이 정상(연결·위치 앎·비상 정지 없음·`FATAL` 없음)이며 운전 중(`RUNNING`)이고 자동 복구 스위치가 켜졌을 때. 붙인 뒤(`attached`) 실패도 대상이며, 그때는 `tasks.retry`가 로봇을 그대로 두고 `planner`가 그 로봇에만 배정하며(파레트를 든 로봇은 다른 작업을 받지 않음) `vda.build_order`가 도착 자리 node 하나에 `drop`만 담습니다. 거부(`NO_ROUTE_TO_TARGET`·`INVALID_ORDER_ACTION` 등), `ACCEPT_TIMEOUT`, `CONNECTION_LOST`는 같은 order를 다시 보내도 소용없어 사용자. 「3회」는 작업당(`MAX_ATTEMPTS` 4 = 첫 시도 + 3, 네 번째 시도까지 실패면 사용자).
- **분류 팔 복구 전 교대 구역:** 계약 미결 「동시 복구」 전까지, 이동 로봇이 구역 잠금을 쥐었거나 구역 작업이 로봇 위에 있으면 **기다림**(E가 분류 팔 대신 잠금을 잡지는 않음). A와 확인할 것.
- **응답 처리:** 거부(`AUTO_RECOVERY_NOT_ALLOWED`·`RECOVERY_FAILED`·서비스 없음)면 그 잠금은 해 본 것으로 두어 사용자에게. `LOCK_CHANGED`는 시도로 세지 않고 새 잠금으로 다시 판단. 받아들임이면 다음 `get_run`을 받은 뒤 판단(직전 사본은 아직 「잠김」이라 화면 「사용자 승인 대기」가 잠깐 켜지지 않게).
- **화면:** 사용자에게 넘긴 이유는 결정 기록(`BLOCK_TASK`의 `note`: `SWITCH_OFF`·`NOT_AUTO_REASON`·`SECOND_FAILURE`(재시도를 다 씀, 이름은 호환으로 그대로)·`ROBOT_NOT_OK`·`RUN_LIMIT_REACHED`·`NOT_RUNNING`. `PALLET_ON_ROBOT`은 2026-12-11부터 안 씀)에 남고, 상태 스냅샷의 `fail_reason`은 로봇 오류 이름 그대로.

## 9. 끊김·재시작

- **E가 꺼졌다 켜지면:** 등록부·자리 표·작업 목록·잠금·놓을 상자 표 세대를 바뀔 때마다 파일로 저장(제안: `data/central_agent/state.json`, 원자적 쓰기)하고, 켜질 때 읽은 뒤 VDA `state`·C 조회와 맞춰 봅니다. 맞지 않으면(예: 저장은 `RUNNING`인데 로봇은 order 없음) 그 작업을 `BLOCKED`로 두고 사용자에게 묻습니다. 종류별 세대 번호는 재시작해도 줄이지 않습니다.
- **구현(2026-12-02, `central_agent/persistence.py`):** 파일은 `outputs/central_agent/state.json`(저장소 최상위 기준, git 무시). 내용이 바뀔 때만 같은 폴더 임시 파일 → fsync → 이름 바꾸기. E가 주인인 것만 저장하고 사본(분류 팔·이동 로봇)은 켠 뒤 새로 받습니다. 켤 때 규칙(E 결정): 운전 상태 `RUNNING`은 **`PAUSED`로** 복원(사용자가 화면을 보고 `RESUME`), 보내기 전 작업(`ASSIGNED`·`WAIT_LOCK`)은 `PENDING`으로, 보낸 작업(`DISPATCHED`·`RUNNING`)은 그 로봇의 첫 `state`를 받은 뒤 맞춤 — 로봇이 같은 order면 이어서 판정, 다르면 `RESTART_MISMATCH`로 실패 → 사용자, 허용 시간(`offline_grace_s`) 안에 `state`가 없으면 `CONNECTION_LOST`. 분류 팔 자동 복구 응답을 기다리던 중이었으면 응답을 잃은 것으로 보고 사용자에게. 화면 `status_seq`는 저장값 + 1000에서 이어 감(줄면 화면이 버리므로). 파일이 깨졌거나 설정의 파레트·자리·구역 목록과 다르면 `.bad-<시각>`으로 옮기고 새로 시작. 대시보드에서 바꾼 최대 개수도 유지됩니다.
- **E가 끊기면 다른 쪽은:** 놓을 상자 표·잠금 상태가 「오래됨」이 되어 분류 팔은 새 목표를 받지 않고 기다립니다(§2.8 확정 원칙). 기준 시간은 정할 것 — 제안: 발행 주기 1 s의 3배인 3 s.

## 10. 기록 (평가 §10.6용)

한 줄 한 사건 JSON(`jsonl`) 하나에 모읍니다. 모든 줄에 `run_id`, `sim_time_ns`(`/clock`), `wall_time`, `rtf`(그때 배율)를 넣습니다.

| 사건 | 평가 지표 |
|---|---|
| 작업 상태 바뀜(`task_id`, 이전→다음, 원인) | 운반 성공률, 지시 → 운반 완료 시간 |
| 개수 반영·이상 사건 | 분류 처리량 회귀 확인 |
| 잠금 요청·허가·반납 | 파레트 교체 중 분류 멈춘 시간 |
| 복구 시작·결과(시작한 쪽, 시도 번호, 스위치) | 복구 성공률(§2.8 계약 미결 「복구 기록 필드」와 같게) |
| 충전 배정 지연 | 충전 대기 지연 |
| LLM 조언(2026-12-10): 사건 `llm_assign`(LLM이 고른 배정과 이유)·`llm`(호출 결과·실패·준비) | LLM이 규칙 순위를 바꾼 횟수, 실패·버림 비율(켰을 때만) |

**구현(2026-12-02, `central_agent/eventlog.py`):** 노드를 켤 때마다 파일 하나(`outputs/central_agent/logs/central_agent-<시각>.jsonl`, 저장소 최상위 기준, git 무시 목록 `/outputs/`). 줄마다 바로 씁니다. 사건 이름은 `task`(작업 상태 바뀜: `prev`→`state`, 바꾼 쪽 `by` = `ROBOT_STATE`·`DECISION`·`USER_…`, `order_id`·`attempts`·`dispatched_ns`), `decision`, `count`(반영·이상만, 조용히 버린 중복은 뺌), `zone_lock`(요청·반납, 임대 갱신은 뺌), `recovery`(`phase` = `start`·`result`·`to_user`, `side` = `ARM`·`AMR`, 시작한 쪽·사유·스위치·`used`), `robot`(이용 가능 상태 바뀜 + 그때 잔량·기다리는 작업 수 — 충전 대기 지연 계산용), `command`, `vda_drop`. `rtf`는 최근 10 tick의 시뮬 시간 ÷ 실제 시간(시뮬 시계가 아니면 1.0). 지시→완료 시간은 `task` `SUCCEEDED` 줄의 `sim_time_ns − dispatched_ns`(시뮬 초)와 두 줄의 `wall_time` 차(실제 초)로 냅니다. 이동 로봇 자동 재시도의 결과는 따로 `result` 줄 없이 그 작업의 다음 `task` 줄로 봅니다.

**취합(2026-12-04, `central_agent/tools/eval_report.py`):** `ros2 run central_agent eval_report <jsonl 파일·폴더> [--md 파일] [--json 파일]`이 기록에서 §10.6 표를 냅니다. 운반 성공률(시도 = order 한 번), 지시 → 운반 완료 시간(시뮬 초 중앙값·최대, 실제 초·배율 함께), 복구 성공률(이동 로봇 자동 재시도·사용자 `RETRY` 뒤 그 작업이 끝까지 갔는지와 복구 시간, 분류 팔 E 자동 복구 결과, 사용자에게 넘긴 수), 충전 대기 지연(충전 중·배터리 낮음인데 기다리는 작업이 있던 시간, `robot` 줄 사이로 어림), 교체 중 분류 멈춘 시간(종류별 `HOLD` → `PLACE`, 시뮬·실제 초), 개수 반영 처리량(실제 초, 분당)과 이상 사건. 도킹 오차·배터리 부족 실패 수·파레트 최종 자세는 다른 기능의 기록입니다.

## 11. 다른 담당에게 필요한 것 (12/2까지 계약)

| 받을 곳 | 필요한 것 | 상태(2026-12-02) | 계획 문서 줄 |
|---|---|---|---|
| 담당자 A(로봇 실행) | `get_run` 확장 필드(§4.2), `~/recover_run`, `~/set_sort_plan`, `BinCount`, 너트 개수의 근거, 이동 로봇 실패 자동 복구 범위, 메시지 패키지 위치 | **회신 받음·구현됨(#238)**. 조회 주기, 서비스·토픽 이름, 거부 사유 이름, 너트 `HOLD` 때 벨트, `BinCount` 깊이(A 값 「상자 수 이상」), 자동 복구 실행 전체 상한은 **임시안으로 진행**(12/2 회의 안 열림, 협업 요청 §8) | 계약 미결 「분류 팔 상태 조회·명령 서비스 형식」, 「상자 개수 기록」 |
| 담당자 A·C | `actionType` 이름, `order` 모양(§5.4), `state` 주기, 성공·실패 판정 | **A 동의, C 확인(3.0.0 사전 정의 동작)**. A 보탬 `loadId`는 E 구현(#248). `state` 주기는 12/6 | 계약 미결 「VDA 5050 `actionType` 이름」 |
| 담당자 C(통신·화면) | 물류 연동 시작·일시정지·정지, 자동 복구 스위치, 사용자 재시도·취소 명령 형식. **상자별 최대 개수를 E에 전하는 경로**(§3.1 `SET_MAX_COUNT` 제안). E가 내는 상태 중 화면이 읽을 것 | **회신 받음(12/1)**: MQTT 연결·토픽·QoS·retain·`request_id` 동의, 개수는 E 등록부에서 읽음. E가 예시 보냄(#244·#245). 계획 경로를 어디서 읽을지는 함께 정할 것 | 계약 미결 「물류 연동 시작·정지 명령과 상태」, 값 미결 「상자 교체 기준」 |
| 담당자 D(지도·좌표) | 자리 목록(§4.5)과 VDA node 이름, `STAGE` 자리를 둘 수 있는지(셀 자리가 셋이 됨), 「꽉 참에 가까움」 계산값과 최대 개수 상한, 지점 그래프(거리 어림), 파레트 크기·볼트 상자 새 자리 | **D 상세설계 0.1로 답 받음(정식 전달 12/2)**: 이름·`STAGE`·`nodeId`·좌표, `lead_count`·`max_count_cap`, `graph.yaml`. 질문 남음: 자리별 구역(#23), 너트 안(#7) | 값 미결 「상자 교체 기준」·「상자를 파레트에 올리는 방식」, §8 D 칸 |
| 담당자 A·B·D | 놓을 상자 표 형식(§4.7) | **A: 종류별 세대로 수정 제안 → 반영함. B 동의(12/2, EB-01). D는 `SortPart` 목표에 그 종류의 세대를 붙임(D 답)** | 계약 미결 「현재 놓을 상자 표」 |
| 담당자 A(분류 팔)·A(로봇 연결부) | 교대 구역 잠금 요청·허가·반납(§4.6) | **A 회신 받음**: 분류 팔은 임대 갱신으로 쥐고 넘김 요청 때 반납, 로봇은 node 단위. 이름·임대 시간 값은 **임시안으로 진행**(협업 요청 §8 #2·#5) | 계약 미결 「교대 구역 잠금 조회」 |

## 12. 이 초안에서 정할 것

| 항목 | 초안의 제안 | 결정할 사람 |
|---|---|---|
| 판단 tick 주기 | 1 s(시뮬 시계) | E |
| 놓을 상자 표 재발행·「오래됨」 기준 | 1 s·3 s | 시계 SIM_TIME 확정, 값은 **임시안으로 진행**(12/2 회의 안 열림, 협업 요청 §8 #4). 담당자 A는 근거 값이 있으면 따름 |
| `get_run` 조회 주기 | 0.5 s | **임시안으로 진행**(12/2 회의 안 열림, 협업 요청 §8 #1) |
| 잠금 임대 시간 | 20 s(분류 팔 한 건 시간을 잰 뒤 고침) | **임시안으로 진행**(12/2 회의 안 열림, 협업 요청 §8 #5) |
| 작업 수락 시간 초과, 로봇 끊김 허용 시간 | 정할 것(한 번 운반 시간을 잰 뒤) | E |
| `STAGE` 자리 유무 | **확정: 있음**(종류마다 하나, 통로 건너편) | 담당자 D(ED-01 답) |
| 「꽉 참에 가까움」 계산 | `max(1, max_count − lead_count)`, `lead_count` 없으면 3 | **확정**(D 답 모양에 E 동의). `lead_count` 값은 담당자 D(12/6·12/8) |
| 화면 ↔ E 연결 | MQTT 경유 JSON(`eyetoarm/agent/*`), QoS 1, `status`만 retained | **확정**(C 회신 EC-01, 협업 요청 §8 #16) |
| 최대 개수 전달 경로 | MQTT 명령 `SET_MAX_COUNT`, 부품 종류별, 실행 중 변경 가능 | 경로는 **C 동의(12/1)**. 종류별·실행 중 변경은 **임시안으로 진행**(12/2 회의 안 열림, 협업 요청 §8 #19), 예시 #245 |
| 너트 파레트 교체 중 처리 | 벨트 정지가 정해지기 전에는 사용자 확인 뒤 진행 | **임시안으로 진행**(12/2 회의 안 열림, 협업 요청 §8 #8) |
| 자동 복구 실행 전체 상한 | 설정값, 기본 3 | **임시안으로 진행**(12/2 회의 안 열림, 협업 요청 §8 #10). 계획 값 미결(담당자 A) |
| 상태 저장 파일 위치 | `data/central_agent/state.json`(대시보드에서 바꾼 최대 개수도 여기에 둘지 함께) | E |
| 세대 번호 형식 | `int64` | **확정**(회의 #6, #250) |
| 교대 구역 수 | 자리별 | **확정**: 셀 파레트 자리마다 `HZ_CELL_1`·`HZ_CELL_2`(12/2 팀 회의 §12.3 ⓐ, D `layout.yaml` v0). E 코드 반영 2026-12-04 |
| 너트 안 | D 추천 N3(운반 안 함)을 12/6까지 기본값 | **확정**: N3(12/2 팀 회의, A D14). E는 너트 상자를 옮기지 않고 꽉 차면 알림 + `EMPTY_BIN`(2026-12-04) |
| 잠금 우선 바꾸는 시점 | `FULL` 또는 구역 작업이 실제로 생길 때(§7) | E(D 회신 8, `t_lock_wait` 뜻 확인 요청 중) |
| 패키지 이름·위치 | 노드 `robot_ws/src/central_agent`, 메시지 `eyetoarm_interfaces`(확정) | E |
| LLM 조언 모델 | 기본 Ollama `qwen2.5:3b`, 보조 Claude API(`claude-haiku-5-5`). Qwen 크기는 이 PC에서 속도·품질을 더 본 뒤 정함 | **임시안으로 진행**(E 제안, 협업 요청 §9 E-19). 모델·설정 이름은 12/10 이후 확정 |
| LLM 호출 시점·제한 시간 | 후보가 바뀔 때만, 다시 묻는 간격 30 s, 제한 시간 3 s | **임시안으로 진행**(E 제안). 값은 통합 시험 뒤 고침 |
| LLM 고른 이유의 화면 표시 | `AgentStatus`에 필드 추가(이름 미정) | E·담당자 C. 12/14 전 약속에는 넣지 않음(E-19 회신) |
