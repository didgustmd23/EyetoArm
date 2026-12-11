# E → A·B·C·D 협업 요청 초안 (4주차)

문서 버전 0.2 · **E 제안 · 발송 2026-12-01 · 담당자 A 회신 받음(EA-01~08·12·EX-01·02), 담당자 D 답은 D 상세설계로 받음(ED-01~03, E 회신 §6), 담당자 C 회신 받음(EC-01~04·EX-02), 담당자 B 회신 받음(EB-01)** · 최초 2026-12-01 · 갱신 2026-12-08(EA-09 추가)

| 항목 | 내용 |
|---|---|
| 작성 | E(중앙 에이전트 기능, 2026-12-01 참가) |
| 대상 | 4~5주차 기능 담당자: 담당자 A(로봇 실행), 담당자 B(인식·주행), 담당자 C(통신·화면), 담당자 D(지도·좌표) |
| 원본 | [E 상세설계](E담당_중앙에이전트_상세설계.md) §11 「다른 담당에게 필요한 것」 표를 요청 단위로 나눔 |
| 관련 문서 | [시스템 계획](../architecture/시스템_아키텍처_및_프로젝트_계획.md) §2.1(분류 팔 상태의 주인·복구 승인 규칙), §2.8 「계약 미결」·「값 미결」 표, §2.8.1~§2.8.3, §3 「4~5주차 담당 확정」, §10.6 |

| 버전 | 날짜 | 변경 |
|---|---|---|
| 0.1 | 2026-12-01 | 최초 작성. 요청 14건(EA 5, EB 1, EC 3, ED 3, 공통 EX 2) |
| 0.2 | 2026-12-01 | 지금 코드 확인 반영(main `9077f8a`). EA-01: 비상 정지 필드 이름을 TCP 서버가 이미 기다리는 `e_stop_latched`로 맞추고, `lock_cause` 후보를 C 실행 관리자의 지금 플래그·응답 문자열로 적음. EA-03: 지금은 개수를 세거나 발행하는 코드가 없음을 적고, 볼트는 `bin_arrival` 시점에 발행하도록 구체화, **너트 개수의 근거**를 새 질문으로 추가(실행기가 너트를 다루지 않아 C 「상자 도착 확인」이 일어나지 않음). 팀 회의 결정(너트 개수 기본값 10개) 기록과 E 해석의 확인 요청 표 |
| 0.2 (발송·EA-06) | 2026-12-01 | 담당자별 메시지 발송(2026-12-01). EA-06 「E 메시지 정의를 넣을 패키지」 추가(담당자 A 요청 6건, 전체 15건), 우선 회신에 EA-06 추가 |
| 0.2 (담당자 A 회신) | 2026-12-01 | 담당자 A가 EA-01~EA-06·EX-01·EX-02에 회신(A 결정 2026-12-01) |
| 0.2 (담당자 A 회신 보탬) | 2026-12-01 | EA-03 담당자 A 회신에 「C 실행이 다시 시작돼도 `count`는 이어서 셈」 한 줄(A 결정 2026-12-01) |
| 0.2 (E 반영) | 2026-12-01 | E가 담당자 A 회신을 [E 상세설계](E담당_중앙에이전트_상세설계.md)(0.1 「A 회신 반영」)와 메시지 초안에 반영: 종류별 세대, 파레트 하나에 상자 하나(`PalletInfo`의 상자 하나), 넘김 요청 필드, 최대 개수 전달 `SET_MAX_COUNT`(담당자 C와 정할 것, EC-01·EC-03에 이어짐) |
| 0.2 (EC-04) | 2026-12-01 | EC-04 「대시보드 상자 최대 개수를 E에 전하는 방법」 추가(담당자 C 요청 4건, 전체 16건) |
| 0.2 (C GUI 설계 반영) | 2026-12-01 | [C GUI 상세설계](C담당_GUI_상세설계.md) 0.1 확인 반영. 대시보드가 Windows 앱이라 ROS 2 직접 호출이 어려우므로 EC-01·EC-04 전달 방법을 **MQTT 경유(JSON)**로 바꿈. EC-01에 `request_id`·중복 요청 처리, EC-02에 `instantActions`(`stopCharging`)와 Windows에서 브로커 접속, EC-03에 `PAUSED` 상태·`status_seq`·재접속 동기화·복구 두 갈래·경로 표시 질문 |
| 0.2 (D 상세설계 회신) | 2026-12-01 | [D 지도·좌표 상세설계](D담당_지도_좌표_상세설계.md) 0.1(PR #229)에 들어 있는 ED-01~ED-03·EX-01(D 몫) 답을 각 항목 아래 「담당자 D 답」으로 옮기고, D 문서 §14 「E에게 넘길 것」에 대한 E 회신(§6 끝 「E 회신」 1~8)을 적음: 이름·좌표는 D 안, `lead_count` 동의, SIM_TIME 판정, 세대 `int64` 제안, 충전 중 끼워 넣기, 자리별 구역 질문, 너트 N3 처리, 잠금 우선 바꾸는 시점 |
| 0.2 (12/2 회의 안건) | 2026-12-01 | §8 「12/2 계약 회의 안건」 추가: 담당자별로 정할 것 25개와 E 제안 값, 우선순위(너트 안·화면 연결·구역 수), 결론 적는 칸 |
| 0.2 (담당자 A 회신 정정) | 2026-12-01 | 담당자 A: EA-04 회신 블록의 `CONNECTIONBROKEN`을 VDA 5050 3.0.0 값 `CONNECTION_BROKEN`으로 고침(A 결정 「수정」). 같은 블록에 `pick`·`drop`의 `loadId` = 파레트 이름 필요와 맞출 오류 이름을 더함. E가 쓴 본문은 그대로 |
| 0.2 (담당자 A 회신 자료형) | 2026-12-01 | 담당자 A: EA-03 회신 블록에서 `seq` 자료형 표기(uint64)를 지움. 세대 자료형은 12/2 안건 6(E 제안 int64)에 따름 |
| 0.2 (§8 결론) | 2026-12-02 | 12/2 계약 회의가 열리지 않아 §8 결론 칸을 채움: 서면 회신으로 정해진 #11~13·16·18(일부 #4·9·10)은 「확정」, 나머지는 E 제안을 「임시안으로 진행」(#9 보관 깊이만 A 값 「상자 수 이상」). 각 담당자에게 알림 필요 |
| 0.2 (EC-05) | 2026-12-02 | EC-05 「E 재시작·`run_id` 형식 변경 알림(화면 동작 확인)」 추가(담당자 C 요청 5건, 전체 17건). #272·#273으로 바뀐 화면 영향 세 가지와 확인 질문 |
| 0.2 (담당자 B 회신) | 2026-12-02 | EB-01 아래에 「담당자 B 회신」을 옮겨 적음(B 협업 요청 초안 §9.0·§9.2): 동의, 관측에 표의 `bin_id`·종류별 세대를 붙임, 좌표·범위는 D 자리 목록, 못 찾으면 「못 찾음」. §8 안건 22 결론 칸 채움 |
| 0.2 (12/4 배치 반영) | 2026-12-04 | 12/2 팀 회의 결정(A 상세설계 §12.3)과 D `layout.yaml` v0을 E 코드에 반영하면서: EA-07(셀별 구역·임시 보관 자리 알림, A 요청 7건), EC-06(상태 `pallets[]` 모양·`EMPTY_BIN`, C 요청 6건), ED-04(D의 DE-01~05 회신과 보관 자리 요청, D 요청 4건) 추가, 전체 20건. §8 #7·#21·#23 결론 칸을 12/2 팀 회의 확정으로(DE-04). 이 문서 게시로 전달(채팅 발송 없음) |
| 0.2 (담당자 A 회신 EA-07) | 2026-12-04 | 담당자 A가 EA-07에 회신(A 결정 2026-12-04 「가」): ① 동의(분류 팔이 표의 `slot_id` 구역을 쥐고 갱신, 한 번에 구역 하나), ②·③ 확인 |
| 0.2 (12/7 요청) | 2026-12-07 | EA-08(`STOP`에 `cancelOrder` 쓰기, A 요청 8건), EC-07(12/7 화면 연동 확인, C 요청 7건) 추가, 전체 22건. ED-04에 보관 자리 후속 확인(`layout.yaml` v1 날짜). 12/5에 알린 A 연결부 `instantActions`·`manufacturer`·`serialNumber` 2건은 코드로 해결을 확인 |
| 0.2 (담당자 A 회신 EA-08) | 2026-12-07 | 담당자 A가 EA-08에 회신: 동의. ① 멈춤·`orderId` 유지는 같으나 남은 action은 `FAILED`(`actionResult` `취소됨: cancelOrder`), 돌던 동작은 끝까지 하고 `cancelOrder` `FINISHED`로 끝남을 알림 ② 같음(`loads`는 붙음 상태로만) ③ `cancelOrder` `FINISHED` 뒤 새 `orderId`는 받음(그 전은 `OTHER_ORDER_ACTIVE`). 취소·주행 실패 뒤 교대 구역 잠금은 직후 쥔 채, 다른 node 도착 때 가려던 구역까지 반납(고침, 단위 시험만). Gazebo·실제 Nav2·실제 E 잠금 서비스는 확인 안 함 |
| 0.2 (담당자 A 회신 EA-04 보탬) | 2026-12-07 | 담당자 A가 EA-04 회신의 「맞출 오류 이름」에 `ZONE_LOCK_RELEASE_FAILED`(`WARNING`, 교대 구역 잠금 반납 호출의 예상 밖 오류, order는 계속, E 할 일 없음)를 보탬. 단위 시험만 |
| 0.2 (12/8 요청) | 2026-12-08 | EA-09(`test_cli_opencv_run_imports_no_torch` 실패: 인식 CLI stdout에 `[C handoff]` 로그가 섞임, A 요청 9건) 추가. 12/8 전체 시험에서 환경과 무관하게 남은 실패 1건. 이 문서 게시로 전달(채팅 발송 없음) |
| 0.2 (A 요청 E-20·E-21 회신) | 2026-12-09 | §9 추가: 담당자 A 협업 요청 0.57의 E-20(창고 판 배치 파일)·E-21(보관 자리 운반)에 E 회신. 창고 판 설정 폴더 사본으로 읽고, 12/10은 보관 자리 없이 셀·출하장만 돎. 실제 설정 폴더 사본·A 연결부로는 아직 안 돌려 봄 |
| 0.2 (12/9 요청) | 2026-12-09 | EA-10(E가 끊겼을 때 분류 팔이 멈추는지 확인하는 방법, 복구 시나리오 ⑤, A 요청 10건) 추가 |
| 0.2 (ED-05) | 2026-12-09 | ED-05(창고 판 `SHIP_2` 접근점이 `SHIP_1` 파레트와 겹치는지 확인, D 요청 5건) 추가. §9 E-20 회신의 D 질문을 요청 항목으로 옮김 |
| 0.2 (통합 실행 명령) | 2026-12-09 | [E 통합 실행 명령](E담당_통합_실행_명령.md) 0.1 추가(A 요청 E-12 1번 E 쪽 답). §9 E-20 4번에 링크 |
| 0.2 (통합 실행 요청) | 2026-12-09 | 통합 실행 명령 정리에서 나온 확인을 요청으로 올림: EA-11(A 요청 10→11건, C 실행 관리자 `--logistics`·`--zone-lock-enabled`, 연결부 창고 판 명령·`serialNumber`, E 시뮬 시간, 분류 시작 순서), EB-02(B 요청 1→2건, 관측 노드 명령), EC-08(C 요청 7→8건, 화면에서 두 START) |
| 0.2 (담당자 A 회신 EA-11) | 2026-12-09 | 담당자 A가 EA-11에 회신(A 결정 2026-12-09): 1번 풀림(PR #382, C 실행 관리자 `logistics`·`zone_lock` 인자, 통합 실행 파일이 켜서 넘김), 2번 통합 실행 파일이 창고 판 연결부를 띄움(`serial_number` `amr_1`·`manufacturer` `eyetoarm`, 파레트 `pallet_p1`·`pallet_p2`), 3번 동의, 4번은 12/10 각각 누름(E 먼저)에 동의하고 한 번에 시작은 A 제안으로 미결(E `START` 없이 분류 팔만 시작하면 구역 요청이 `AGENT_OFF`로 거절돼 팔이 안 움직이고 화면에 사유 없음). Gazebo에서 강의실 판·창고 판 E 설정 사본 모두 수락 확인, 창고 판은 교대 구역 `HZ_CELL_1` 잠금 허가까지. E 설정 폴더 기본값은 PR #385로 창고 판. A 인식 Python은 PR #383. 볼트가 놓이지 않는 B-25로 E 운반 order는 미확인 |
| 0.2 (담당자 A 회신 EA-09·EA-10) | 2026-12-09 | 담당자 A가 EA-09·EA-10에 회신(A 결정 2026-12-09): EA-09는 ①(시험이 마지막 줄만 비교, A가 고침, 아직 안 고침, ②는 하지 않음), EA-10은 12/10 통합 첫날 E와 같이 ①~④를 확인하는 점검 항목으로 받음(코드로 아는 것, Gazebo에서 팔 구역 임대가 갱신 없이 만료된 것, B-25로 ③은 그날 못 볼 수 있음) |
| 0.2 (담당자 A 회신 EA-09 보탬) | 2026-12-10 | 담당자 A: EA-09 아래 「담당자 A 회신 보탬 (2026-12-10)」 추가. ①이 PR #391(커밋 `6c1cbf1`, `main` `697f6a6`)로 들어감(시험이 마지막 줄만 비교, 인식 코드는 그대로), 로그 줄이기는 PR #388로 들어감(기본 약 1초 요약, `log_handoff_frames:=true`면 장마다). A 확인: `tests/unit/test_ai_runner.py` 28건 통과. E는 이 시험을 「기존 실패」에서 빼도 됨. 2026-12-09 블록 본문은 그대로 두고 제목 줄에 보탬 가리킴만 더함 |
| 0.2 (ED-06) | 2026-12-10 | ED-06(D 시험 `test_d_client_day3.py` 30건이 전체 실행에서만 실패하는 시험 격리 문제, D 요청 6건) 추가. main 병합 전 커밋에서도 같음 |
| 0.2 (A 요청 E-14~E-18 회신) | 2026-12-10 | §9에 담당자 A 요청 E-14~E-18(0.53·0.55)에 E 회신 추가. 현재 코드와 맞춰 보니 다섯 건 모두 코드 결함이 아니라 12/10 운영 방식을 정하는 질문이라, 코드는 바꾸지 않고 답만 함 |
| 0.2 (A 요청 E-11·E-13 회신) | 2026-12-10 | §9에 담당자 A 요청 E-11(분류 시작, 0.49)·E-13(연결 끊김 판정의 시계 기준, 0.52)에 E 회신 추가. E-11은 12/10 각각 누름·E 먼저(EA-11 회신과 같음), E-13은 코드를 바꾸지 않고 `offline_grace_s` 5 s 유지·모의 시간 기준 유지 |
| 0.2 (A 요청 E-01~E-08 회신) | 2026-12-10 | §9에 담당자 A 요청 E-01~E-08(0.35 코드 검토)에 E 회신 추가. 여덟 건 모두 2026-12-01 커밋 `de16dd9`로 이미 고쳐졌고 단위 시험이 있음을 알림(2026-12-10 현재 코드와 대조, `test_registry.py`·`test_config.py` 58건 통과) |
| 0.2 (A 요청 E-09·E-10 회신) | 2026-12-10 | §9에 담당자 A 요청 E-09(`bin_id`·파레트당 상자 둘)·E-10(교대 구역 두 개, 0.38)에 E 회신 추가. 두 건 모두 현재 코드·설정에 반영돼 있음을 2026-12-10 현재 코드와 대조해 알림(E 시험 303건 통과). 남은 것은 기본 설정 P3·P4의 Gazebo 모델 이름뿐 |
| 0.2 (A 요청 E-19 회신) | 2026-12-10 | §9에 담당자 A 요청 E-19(중앙 에이전트 계획 판단에 LLM 넣기, 0.56)에 E 회신 추가(질문 1~4). 방향은 받고 12/10 통합은 규칙 판으로, LLM은 그 뒤에 붙임. 모델은 Ollama+Qwen 기본·Claude API 보조(E 제안), 호출은 후보가 바뀔 때만이 기본. 구현은 시작 전이고 모델·설정 이름·상태 필드는 미정 |
| 0.2 (E-19 후보 빈도 측정) | 2026-12-10 | §9 E-19 질문 3에 후보 빈도 측정 결과 추가(시뮬레이션). A 기준선 속도(30 s에 1개)에서는 LLM을 부르게 되는 판단이 2시간 동안 0회, 분류가 2 s 이하일 때만 발생. 시연 장면의 선택지 ①②를 적고 E 제안은 ① |
| 0.2 (EA-12) | 2026-12-10 | EA-12(LLM 조언 시연 장면 ① 동의 여부와 시연 조건, A 요청 12건) 추가. 후보 빈도 측정 결과(A 기준선에서 0회)를 근거로 가짜 분류 팔·가짜 이동 로봇의 시험용 시나리오 S10을 시연 장면으로 쓰는 데 대한 동의와 시연 PC·인터넷·발표 설명·일정 확인 |
| 0.2 (EA-13·EB-03) | 2026-12-10 | EA-13(A 요청 13건)·EB-03(B 요청 3건) 추가: 12/10 E가 이 PC에서 통합 실행 파일로 돌린 첫 운반이 이동 로봇 `NODE_UNREACHABLE`로 실패(E 결함 EF-01). 재현 방법·근거 로그 경로 포함 |
| 0.2 (담당자 A 회신 EA-12) | 2026-12-10 | 담당자 A가 EA-12에 회신(A 결정 2026-12-10): ①·②·④ 동의, ③ Ollama·Claude API·인터넷 가능, 실제 Gazebo 이동 로봇과 상자 채우는 장치 판을 E에게 확인 요청 |
| 0.2 (담당자 A 회신 EA-13) | 2026-12-11 | 담당자 A가 EA-13에 회신(A 결정 2026-12-11): 원인은 연결부가 직선 주행 결과를 벽시계로 기다린 것(A 확인), 12-10 저녁 통합의 두 번째 원인은 `spin` 넘침 뒤 옆 밀림(A 추정). 시뮬 시간 기다림·직진 전 방향 검사는 고치는 중, 줄 위 복구는 넣음(단위 시험, Gazebo 미확인) |

**표기:** 계획 §3 규칙 2에 따라 글자 A~E는 사람(담당자)을 가리킵니다. 「C 실행 관리자」·「`get_run`」처럼 1~3주차 부품 이름에 붙은 글자는 이름의 일부이며, 4~5주차에 그 부품을 고치는 쪽은 그 기능의 담당자입니다(예: C 실행 관리자 → 로봇 실행 기능 → 담당자 A). 요청 ID는 `E` + 받는 담당자 글자 + 번호입니다.

## 1. 이미 정해진 사항 (회신·재승인 대상 아님)

아래는 계획 문서에서 확정된 것으로, 이 요청들의 전제입니다.

- E ↔ 분류 팔은 ROS 2(C 실행 관리자의 서비스·조회)만. TCP·VDA는 쓰지 않음(§2.1).
- 분류 팔의 실행·잠금·잠금 원인·시도 횟수의 주인은 C 실행 관리자 하나. E는 읽기만 하고, 상태를 바꾸는 명령은 C 서비스로만 보냄(§2.1).
- E ↔ 이동 로봇은 VDA 5050 3.0.0 over MQTT(`mosquitto`, `paho-mqtt`), `order`·`state` 우선(§2.8.1).
- 상자 개수의 근거는 C 실행 관리자의 「상자 도착 확인」, 파레트 단위로 들고 다니는 것은 E 파레트 등록부(§2.8 범위 3번).
- 교대 구역 잠금의 주인은 E, 분류 팔과 이동 로봇 연결부는 같은 조회로 확인(§2.8.2).
- 상자별 최대 개수·「꽉 참」·「꽉 참에 가까움」 기준값은 지도·좌표 기능(담당자 D)이 정하고 E는 그 값으로 판단(§2.8 값 미결 표).
- 자동 복구는 스위치(기본 끔)를 켰을 때 자동 허용 종류만 잠금당 1회(§2.1 「복구 승인 규칙」).

## 2. 회신 형식

요청 ID별로 아래 내용을 회신해 주세요. 1~3주차 협업 요청 초안과 같은 형식입니다.

| 항목 | 회신 내용 |
|---|---|
| 판정 | 동의 / 수정 제안 / 미결 |
| 구체안 | 필드·타입·단위·조건·담당·전달 방식·날짜 |
| 근거 | 관련 문서·절 또는 실제 인터페이스·코드 |
| 영향 담당 | A / B / C / D / E |
| 결정 시점 | 12/2까지 / 12/6까지 / 예정 날짜 |
| 미결 영향 | 계속할 수 있는 작업과 보류할 통합 항목 |

**우선 회신 요청 (12/2까지, 계획 §8 「계약 미결은 12/2까지」):** EA-01, EA-02, EA-03, EA-06, EC-01, EC-02, ED-01, EX-01, EX-02. 나머지는 12/3~12/6 기능 단독 구현 중에 정해도 됩니다.

## 3. 담당자 A(로봇 실행)에게 요청 (13건)

### EA-01 `get_run` 조회에 잠금·복구 필드 추가

- **배경:** 지금 `GetSortRun.srv` 응답은 `active`·`sort_job_id`·`run_epoch`·`purge_required`뿐입니다. E는 잠금 여부와 원인을 보고 복구를 판단하고, 교대 구역을 넘길 수 있는지 판단해야 합니다(계획 §2.8 계약 미결 「`get_run`의 잠금·원인 필드」).
- **지금 코드 (main `9077f8a` 확인):**
  - 서비스는 `/c_sort_goal_receiver/get_run`(`sort_manager.py:139`·`_get_run` 389행). `active`는 「job 있음 · 일시정지 아님 · 복구 필요 아님」.
  - 잠금 상태는 C 실행 관리자 안에 이미 있지만 응답에 나오지 않습니다: `_estop_latched`(비상 정지, 부품을 쥔 채 HOME이면 이것으로 잠금 — `_latch_if_holding` 152행), `_recovery_required`(정지 확인 실패·HOME 실패 등), `_purge_required`(A/B 자료 비우기 실패, 이것만 응답에 있음), `_run_paused`(일시정지).
  - TCP 서버는 `get_run`에 `e_stop_latched`(bool)가 생기면 자기 기억 대신 그 값을 쓰도록 이미 짜여 있습니다(`tcp_server.py:187`, #494 G-12). **이 이름으로 더하면 TCP 서버는 고칠 것이 없습니다.**
  - 잠금 번호·원인 코드·시도 횟수는 아직 없습니다.
- **E 제안:** 응답에 아래 필드를 더합니다. 통신·화면 기능(담당자 C)도 같은 조회를 읽습니다.

  | 필드 | 타입 | 뜻 |
  |---|---|---|
  | `e_stop_latched` | bool | 비상 정지 잠금(`_estop_latched` 그대로). TCP 서버가 이미 기다리는 이름 |
  | `recovery_required` | bool | `_recovery_required` 그대로 |
  | `locked` | bool | 위 둘 또는 `purge_required` 중 하나라도 참 |
  | `lock_id` | int64 | 잠금마다 새 번호. 「잠금당 1회」를 세는 열쇠 |
  | `lock_cause` | string | 원인 코드(§2.1 복구 승인 규칙 표의 원인과 1:1). 후보는 아래 표 |
  | `auto_recovery_allowed` | bool | C가 §2.1 표로 판정한 자동 허용 여부. **E는 다시 판정하지 않고 이 값을 따름** |
  | `recovery_attempts` | int32 | 이 잠금에서 시도한 횟수(사용자·에이전트 합) |
  | `in_handover_zone` | bool | 팔(또는 TCP 끝)이 교대 구역 안인지 |
  | `holding_part` | bool | 부품을 쥐고 있는지(실행기의 `holding_object`) |

  `lock_cause` 후보 — 지금 코드의 플래그·응답 문자열과 계획 §2.1 표를 맞춘 것:

  | `lock_cause`(제안) | 지금 코드에서 생기는 곳 | §2.1 자동 허용 |
  |---|---|---|
  | `HOLDING_AT_HOME` | `_latch_if_holding` → `_estop_latched`, 응답 `HOLDING_OBJECT_AT_HOME: E_STOP_LATCHED_USE_RECOVER` | 자동 허용 후보(「놓은 뒤 확인」이 들어간 뒤에만) |
  | `PURGE_FAILED` | `_purge_required`, 응답 `A_B_DISCARD_FAILED` | 자동 허용 후보(재시도) |
  | `USER_E_STOP` | `~/e_stop` → `_estop_latched` | 사용자 전용 |
  | `STOP_UNCONFIRMED` | 실행 결과 `STOP_UNCONFIRMED` → `_recovery_required` | 사용자 전용 |
  | `HOME_FAILED` | 응답 `HOME_FAILED: ...` → `_recovery_required` | 사용자 전용 |
  | `GRIPPER_JAMMED` | (지금 따로 구분 안 됨) | 사용자 전용 |

  지금은 `_estop_latched` 하나가 「사용자 비상 정지」와 「쥔 채 HOME」 두 원인을 함께 나타내므로, 원인을 구분해 두지 않으면 §2.1의 자동 허용 판정을 할 수 없습니다.

- **확인할 내용:** 필드 이름·타입, `lock_cause` 코드 목록(위 표), `in_handover_zone` 판정 방법(교대 구역 범위는 EX-01·ED-01과 연결), 조회 주기 권장값(TCP 서버는 0.5 s마다 조회, `tcp_server.py:175`).
- **제안 기한:** 12/2.
- **미회신 영향:** E는 분류 팔 잠금을 「모름」으로 보고 자동 복구를 하지 않으며, 교대 구역 잠금을 분류 팔에서 이동 로봇으로 넘기지 못합니다.
- **근거:** E 상세설계 §4.2·§7·§8.1, 계획 §2.1 「분류 팔 상태의 주인」.

**담당자 A 회신 (2026-12-01)**

- **판정:** 동의합니다(A 결정 2026-12-01). 필드와 `lock_cause` 이름 모두 E 안대로 합니다.
- **구체안:** `GetSortRun.srv` 응답의 기존 4필드(`active`·`sort_job_id`·`run_epoch`·`purge_required`) 뒤에 아래 필드를 더합니다. 기존 호출자(A 인식 프로세스 `live_sort_part.py`, TCP 서버)는 깨지지 않고, TCP 서버는 `e_stop_latched`를 이미 읽으므로 고칠 것이 없습니다.

  | 필드 | 타입 | 뜻 | 로봇 실행 쪽 구현 |
  |---|---|---|---|
  | `e_stop_latched` | bool | 비상 정지 잠금 | `_estop_latched` 그대로 |
  | `recovery_required` | bool | 복구 필요 | `_recovery_required` 그대로 |
  | `locked` | bool | 위 둘 또는 `purge_required` 중 하나라도 참 | — |
  | `lock_id` | int64 | 잠금마다 새 번호 | `run_epoch`와 짝으로 봄, 잠금이 없으면 0 |
  | `lock_cause` | string | 원인 코드(아래 표) | `_estop_latched`가 두 원인을 함께 나타내므로 원인을 따로 기억 |
  | `auto_recovery_allowed` | bool | C가 계획 §2.1 표로 판정 | 이 잠금의 시도 횟수가 0일 때만 참. `HOLDING_AT_HOME`은 「놓은 뒤 확인」이 들어간 뒤에만 참. 자동 복구 스위치는 E가 가지므로 여기에 넣지 않음 |
  | `recovery_attempts` | int32 | 이 잠금에서 시도한 횟수(사용자·에이전트 합) | — |
  | `in_handover_zone` | bool | 팔이 교대 구역 안인지 | 처음에는 「HOME이면 거짓, 그 밖은 참」으로 보수적으로 판정. 구역 범위가 정해지면(ED-01) 끝단 위치로 |
  | `holding_part` | bool | 부품을 쥐고 있는지 | 실행기 `holding_object` |

  | `lock_cause` | 지금 코드(응답 문자열) | 그리퍼 끼임 작업(#503, 검토 중)의 사유 |
  |---|---|---|
  | `USER_E_STOP` | `~/e_stop`, `E_STOPPED_IN_PLACE` | — |
  | `HOLDING_AT_HOME` | `HOLDING_OBJECT_AT_HOME: E_STOP_LATCHED_USE_RECOVER` | — |
  | `PURGE_FAILED` | `A_B_DISCARD_FAILED: …` | — |
  | `STOP_UNCONFIRMED` | `STOP_UNCONFIRMED` | — |
  | `HOME_FAILED` | `HOME_FAILED: …` | — |
  | `GRIPPER_JAMMED` | 지금은 구분 안 됨 | `PART_STUCK_IN_GRIPPER`(놓은 뒤 손에 남음), `PART_STILL_IN_GRIPPER`(복구 뒤에도 남음 — 같은 잠금의 시도 횟수 +1) |
  | (새 코드 없음) | `~/recover` 실패 `RECOVERY_FAILED: …` | 원래 `lock_cause`를 유지하고 `recovery_attempts`만 1 늘림(A 결정 2026-12-01) |

  자동 복구 스위치는 중앙 에이전트 기능이 가집니다(EC-01 `SET_AUTO_RECOVERY`와 맞춤, A 결정 2026-12-01).
- **근거:** `sort_manager.py`(`_estop_latched`·`_recovery_required`·`_purge_required`·`_get_run`), `tcp_server.py`(`e_stop_latched` 읽기, #494 G-12), 계획 §2.1 「복구 승인 규칙」, [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §9.1.
- **영향 담당:** A(`GetSortRun.srv`·C 실행 관리자), E(읽기), C(화면이 같은 조회를 읽음).
- **결정 시점:** 필드·코드 이름은 확정(12/1). 조회 주기는 **미결**: 지금 A 인식 프로세스와 TCP 서버가 0.5 s이고 E도 0.5 s를 제안하지만 근거가 지금 값뿐이라 12/2 계약 때 정합니다.
- **미결 영향:** 조회 주기가 정해지지 않아도 0.5 s로 구현할 수 있습니다. `in_handover_zone`은 교대 구역 범위(ED-01)가 나오기 전까지 HOME 기준으로만 거짓이 됩니다.

### EA-02 복구·분류 계획 수정 서비스

- **배경:** 상태를 바꾸는 명령은 C 서비스로만 보냅니다. 복구 서비스에는 「시작한 쪽」을 담기로 했고(계획 §2.8 계약 미결 「복구를 누가 시작했는지 구분」), 파레트 교체 중 분류 처리를 바꿀 수정안도 같은 경로로 보냅니다.
- **E 제안:**
  - 복구 요청: `lock_id`(이 잠금에 대한 요청인지 확인), `initiator`(`USER` / `AGENT`) → 응답 `accepted`, `reason`. 잠금이 이미 바뀌었으면 거부.
  - 분류 계획 수정안: 부품 종류별 처리 `PLACE`(놓을 상자 표대로) / `HOLD`(새 목표 받지 않음) / `PASS_THROUGH`(벨트 끝으로 흘려보냄)와 적용할 놓을 상자 표 세대 번호. 초안은 「미리 옮겨 둔 빈 파레트로 바로 전환」을 기본으로 하고, 활성 상자가 없는 부품 종류만 `HOLD`로 둡니다.
- **확인할 내용:** 서비스 이름·필드, 교체 중 기본 처리(`HOLD`/`PASS_THROUGH`) 중 무엇을 쓸지, 수정안 적용 시점(진행 중인 한 건은 마치고 적용).
- **제안 기한:** 12/2.
- **미회신 영향:** E는 파레트 교체 때 분류 처리를 바꾸지 못하고, 놓을 상자 표에서 항목을 비우는 것만 합니다(분류 팔은 오래됨 규칙으로 멈춤).
- **근거:** E 상세설계 §5.3·§8.1, 계획 §2.8.2 3단계.

**담당자 A 회신 (2026-12-01)**

- **판정:** 수정 제안(A 결정 2026-12-01).
- **구체안:**
  - **복구:** 새 서비스 `~/recover_run`(`RecoverRun.srv`, `eyetoarm_interfaces`). 요청 `int64 lock_id`, `string initiator`(`USER`/`AGENT`), `bool auto_recovery_switch`(AGENT일 때 E의 스위치 상태, 기록용) → 응답 `bool accepted`, `string reason`. `lock_id`가 지금 잠금과 다르면 거부, `AGENT`인데 `auto_recovery_allowed`가 거짓이면 거부. 기존 `~/recover`(Trigger)는 TCP 서버가 쓰는 동안 남기고 `initiator = USER`로 같은 경로를 탑니다. 복구마다 잠금 원인·시작한 쪽·시도 번호·스위치 상태·결과·시각을 실행 기록에 남깁니다.
  - **분류 계획 수정안:** 새 서비스 `~/set_sort_plan`. 요청은 부품 종류(`BOLT_A`·`BOLT_B`·`NUT`)별 처리 `PLACE`/`HOLD`와 그 종류의 표 세대, `initiator`. **`PASS_THROUGH`는 볼트에 쓰지 않습니다**: 벨트 끝은 너트 경사판으로 이어져 흘려보낸 볼트가 너트 상자로 들어가 개수가 틀어집니다.
  - **교체 중 기본 처리:** 파레트 하나에 상자 하나이므로(계획 2.5) **바꾸는 파레트의 부품 종류만 `HOLD`, 다른 종류는 `PLACE` 계속**. 「미리 옮겨 둔 빈 파레트로 바로 전환」은 표에서 그 종류의 세대가 바뀌는 것으로 처리되므로 수정안 없이도 됩니다(EX-01 회신, 종류별 세대).
  - **적용 시점:** 진행 중인 한 건을 마친 뒤(E 안과 같음). `HOLD`인 종류의 새 목표는 거부합니다.
- **근거:** 지금 `~/recover`는 Trigger(인자 없음)라 시작한 쪽을 알 수 없음(`sort_manager.py`), 계획 §2.6(볼트 정지 집기·너트 자연 배출), 계획 2.5 §2.8.2, [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §9.2.
- **영향 담당:** A(서비스 구현), E(호출), C(TCP 서버가 나중에 `~/recover_run`으로 옮김).
- **결정 시점:** 형식·기본 처리는 확정(12/1). **미결:** 서비스 이름, 거부 사유 문자열 이름(예 `LOCK_CHANGED`·`AUTO_RECOVERY_NOT_ALLOWED`), 너트를 `HOLD`할 때 벨트를 멈출지 — 12/2 계약 때.
- **미결 영향:** 너트는 집지 않고 자연 배출되므로 벨트를 멈추지 않으면 너트 `HOLD`를 지킬 수 없습니다. 정해지기 전까지 너트 파레트 교체 중에는 E가 사용자에게 알리는 방식으로 대신해야 합니다.

### EA-03 상자 개수 토픽

- **배경:** 개수는 C 실행 관리자가 상자 도착 확인마다 발행하고 E 파레트 등록부가 받습니다(계획 §2.8 계약 미결 「상자 개수 기록 자료형·토픽 이름」).
- **지금 코드 (main `9077f8a` 확인):**
  - **볼트:** 도착 확인은 `gazebo_sort_executor.py:763~766`(놓은 뒤 `_wait_for_bin`이 0.02 s 간격으로 상자 안·테두리 아래를 두 번 연속 확인 → `bin_arrival` 사건). 그 뒤 `sort_manager.py:557~565`가 결과 `SUCCEEDED`·`arrived_stamp_ns`를 돌려주고 `goal_result`를 기록합니다.
  - **개수를 세거나 발행하는 코드는 없습니다.** 사건은 `SortEventLog`(jsonl 파일)에만 쓰이고 토픽으로 나가지 않습니다. 대시보드의 상자별 수량은 「모의」 집계이고(`dashboard-client/.../window.py:1044`), TCP 명세서 부록 A.5도 수량을 1.2에서 뺐습니다.
  - **너트:** 실행기는 `PICK_PLACE`이면서 `BOLT_A`/`BOLT_B`인 목표만 받습니다(`gazebo_sort_executor.py:475`, `PARTS`). 너트는 팔이 집지 않고 벨트 끝 주황 상자로 떨어지므로 **C 「상자 도착 확인」이 일어나지 않습니다.** 상자 안의 너트를 아는 곳은 공급기(`gazebo_part_feeder.py` `BIN_REGIONS`)뿐인데, 공급기는 지우기만 하고 계획 §2.8 범위 3번은 공급기를 「개수의 근거가 아님」으로 정했습니다.
- **E 제안 (볼트):** `bin_arrival` 시점(결과 `SUCCEEDED` 직전)에 1건 `(bin_id, part_class, count, seq, place_table_generation, stamp_ns)`를 발행.
  - `bin_id`는 놓을 상자 표(EX-01)의 값을 그대로 돌려줌(같은 색 상자가 둘일 때 구분).
  - `count`는 상자별 누적값, `stamp_ns`는 `arrived_stamp_ns`(SIM_TIME).
  - `seq`는 단조 증가. E는 마지막보다 큰 것만 반영(중복·순서 뒤바뀜 방지).
  - `place_table_generation`은 놓을 때 쓴 표의 세대. E가 옛 세대 개수를 이상 사건으로 걸러냄.
  - 재시작 뒤에도 놓친 값을 알 수 있게 마지막 값을 다시 받을 수 있는 QoS(transient local) 제안.
- **새 질문 (너트 개수의 근거, 담당자 A 결정 필요):** 너트 파레트가 언제 꽉 찼는지 알려면 너트 개수의 근거가 필요합니다. 후보:

  | 후보 | 내용 | 장단점 |
  |---|---|---|
  | ① 공급기 감지를 「너트 도착 확인」으로 인정 | 공급기가 주황 상자 안에서 너트를 찾아 지울 때 C 실행 관리자가 너트 개수를 올려 발행 | 지금 코드에 가장 가까움. 계획 §2.8 범위 3번(공급기는 근거 아님)의 예외로 적어야 함 |
  | ② 너트 통과 목표의 결과로 셈 | B는 너트마다 `PASS_THROUGH` 목표를 이미 보냄(`src/eyetoarm/transforms/b_stage.py:310`, `sort_part_client.py:23`). C가 이를 받아 벨트 끝 상자 도착을 확인하면 `SUCCEEDED`로 끝내고 개수를 올림 | 「C 도착 확인이 근거」 원칙과 맞음. 지금 실행기는 이 목표를 `UNSUPPORTED_GOAL_KIND`로 실패 처리하므로(`gazebo_sort_executor.py:475`) 처리를 새로 넣어야 함 |
  | ③ 너트는 개수 대신 시간·공급 수로 어림 | 공급 순서표의 너트 수로 계산 | 실제 도착과 어긋날 수 있음(떨어진 부품). 시연용 대체안 |

  E 의견: 일정상 ①을 먼저 쓰고, 계획서에 예외로 적는 것을 제안합니다.

  **팀 회의 결정(2026-12-01): 너트 개수 기본값은 10개.**

  **결정 내용 확인 요청 (회신 부탁드립니다):** E는 이 결정을 아래처럼 해석해 문서에 적었습니다. 맞는지 확인해 주세요.

  | 확인할 것 | E의 해석 | 다르면 알려 주세요 |
  |---|---|---|
  | 「10개」가 가리키는 것 | 너트 상자에 너트가 **10개 들어가면 「꽉 참」**으로 보는 기준값 | 예: 상자 최대 개수, 한 번에 공급하는 너트 수 등 |
  | 담당자 D 기준값과의 관계 | 지금은 기본값 10을 쓰고, 담당자 D가 값 미결 표의 「꽉 참」 기준값을 따로 정하면 그 값으로 바꿈 | 10이 최종 값이라 D가 따로 정하지 않는 것인지 |
  | 너트를 세는 방법 | 회의에서 정하지 않은 것으로 보고, 위 ①/②/③ 중 담당자 A가 정할 일로 남겨 둠 | 회의에서 셈 방식까지 정했다면 어느 것인지 |
- **확인할 내용:** 토픽 이름·자료형, 볼트 발행 시점(위 제안), 너트 근거(①/②/③), 너트 개수 기본값 10개의 해석(위 확인 요청 표), VDA `state.loads`에도 실을지(선택).
- **제안 기한:** 12/2.
- **미회신 영향:** E는 상자 참을 판단할 수 없어 운반 작업을 만들지 못합니다. 단독 시험은 가짜 개수 발행기로 합니다. 너트 근거가 정해지지 않으면 너트 파레트 교체는 사용자 지시(화면)로만 합니다.
- **근거:** E 상세설계 §4.4, 계획 §2.8 범위 3번.

**담당자 A 회신 (2026-12-01)**

- **판정:** 수정 제안(A 결정 2026-12-01).
- **구체안:**
  - **토픽·메시지:** 새 메시지 `BinCount.msg`(`eyetoarm_interfaces`), 토픽 예 `/c_sort_goal_receiver/bin_count`. 필드 `bin_id`, `part_class`, `count`(uint32), `seq`, `place_table_generation`(그 `part_class`의 세대), `stamp_ns`(SIM_TIME, 볼트는 `arrived_stamp_ns`), `sort_job_id`, `run_epoch`. QoS는 RELIABLE·TRANSIENT_LOCAL.
  - **볼트 발행 시점:** E 안대로 `bin_arrival` 때(결과 `SUCCEEDED` 직전).
  - **`count`의 뜻:** 그 `bin_id`가 표에서 그 종류의 상자로 지정된 뒤의 누적 수. 세대가 종류별이라(EX-01 회신) 「(종류, 그 종류의 세대) 안의 누적」과 같고, 파레트를 바꾼 종류만 0부터 다시 셉니다. 파레트 하나 = 상자 하나이므로 E 등록부의 파레트 개수와 같습니다. 표가 없으면(물류 연동 끔) `bin_id`는 상자 모델 이름, 세대 0.
  - **C 재시작:** C 실행이 다시 시작돼도 `count`는 이어서 셉니다(A 결정 2026-12-01). C 실행 관리자가 상자별 개수와 `seq`를 저장해 복원하므로 `run_epoch`가 바뀌어도 `count`·`seq`가 이어집니다(E 쪽 맞춤은 A 협업 요청서 E-01·E-08).
  - **너트 개수의 근거: 후보 ① 공급기 감지(시뮬 한정).** 공급기가 주황 상자 안에서 너트를 확인할 때(지우기 직전 `BIN_REGIONS` 판정) C 실행 관리자가 그 상자의 너트 개수를 1 올려 `BinCount`를 발행합니다. 너트는 분류 팔이 다루지 않으므로 이 감지를 너트의 도착 확인으로 인정하며, 계획 2.5 §2.8 범위 3번에 예외로 적었습니다. 공급기는 C 실행 관리자 안에서 돌므로 같은 `seq`로 이어서 셉니다.
  - **VDA `state.loads`:** 개수는 싣지 않습니다. `loads`는 파레트가 붙었는지만 알립니다(EA-04 회신).
  - **너트 개수 기본값 10개 확인 요청:** 팀 회의 결정(2026-12-01)은 「상자 최대 개수 기본값 10, 대시보드에서 상자별 최대 개수를 설정」입니다.

    | 확인할 것 | E의 해석 | 회신 |
    |---|---|---|
    | 「10개」가 가리키는 것 | 너트 상자에 10개 들어가면 「꽉 참」 | 대체로 맞습니다. 정확히는 너트만이 아니라 **상자별 최대 개수의 기본값 10**입니다. 「꽉 참」은 이 최대 개수에 붙인 이름(값 하나)입니다 |
    | 담당자 D 기준값과의 관계 | 기본값 10을 쓰고 D가 따로 정하면 그 값으로 바꿈 | 다릅니다. 최대 개수는 **대시보드(통신·화면 기능, 담당자 C)에서 상자별로 설정**합니다. 담당자 D는 ① 상자 크기로 본 최대 개수 상한(대시보드 입력 상한)과 ② 「꽉 참에 가까움」(빈 파레트를 가져오는 이동 시간 동안 들어올 개수로 계산, ED-03 거리와 연결)을 줍니다(계획 2.5 §2.8 「값 미결」 표) |
    | 너트를 세는 방법 | 회의에서 정하지 않음, A가 정할 일 | 맞습니다. 위 후보 ①로 정했습니다 |

    대시보드에서 설정한 최대 개수를 E에 전하는 경로는 E 메시지 초안(`AgentCommand` 등)에 아직 없으며, **중앙 에이전트 기능(담당자 E)과 통신·화면 기능(담당자 C)이 정합니다**.
- **근거:** `gazebo_sort_executor.py`(`bin_arrival`, 너트 목표는 `UNSUPPORTED_GOAL_KIND`), `gazebo_part_feeder.py`(`BIN_REGIONS`), `sort_manager.py`(`_feed`), 계획 2.5 §2.8 범위 3번·「값 미결」 표, [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §9.3.
- **영향 담당:** A(발행), E(파레트 등록부), C(대시보드 최대 개수 설정·E 전달 경로), D(상한·꽉 참에 가까움).
- **결정 시점:** 자료형·뜻·너트 근거는 확정(12/1). **미결:** 토픽 이름과 TRANSIENT_LOCAL 깊이 — 12/2 계약 때.
- **미결 영향:** 토픽 이름이 정해지기 전에는 E가 가짜 개수 발행기로 단독 시험을 할 수 있습니다. 대시보드 → E 경로가 정해지기 전에는 E가 기본값 10을 씁니다.

### EA-04 이동 로봇 연결부 `order`·`state` 처리

- **배경:** E는 작업 하나를 VDA `order` 하나로 보내고 `state`로 성공·실패를 판정합니다(E 상세설계 §5.1·§5.4).
- **E 제안:**
  - `orderId` = E 작업 id, 재시도는 새 `orderId`. `orderUpdateId` 갱신은 이번 범위에서 안 씀.
  - `MOVE_PALLET` = node[출발 자리](`pick`) → edge → node[도착 자리](`drop`), 모든 action `blockingType = HARD`.
  - 성공 = 마지막 node 도달 + 이 order의 모든 `actionStatus == FINISHED`. 실패 = action `FAILED` 또는 `errorLevel == FATAL`.
  - `state`는 사건마다 + 주기(제안 1 s)로.
  - `actionType` 이름은 EX-02(공통)에서 정함.
- **확인할 내용:** 위 판정과 다른 경우(예: `pick` 도중 실패 시 파레트가 붙었는지 알 수 있는지), `state` 주기, `connection` 메시지 사용 여부.
- **제안 기한:** 12/6(로봇 쪽 연결부 단독 구현 기간 안).
- **미회신 영향:** E는 위 판정으로 구현하고, 12/7~12/9 연동 때 맞춥니다.
- **근거:** 계획 §2.8.1 「로봇 쪽 연결부가 할 일」.

**담당자 A 회신 (2026-12-01)**

- **판정:** 동의(보탬 있음, A 결정 2026-12-01).
- **구체안:**
  - `orderId`·재시도·`orderUpdateId` 미사용, `MOVE_PALLET` = 출발 node(`pick`) → edge → 도착 node(`drop`)·`blockingType = HARD`, 성공·실패 판정: 모두 E 안대로 합니다.
  - **`pick` 도중 실패 시 붙었는지:** 알 수 있습니다. 파레트는 Gazebo `DetachableJoint`로 붙이고 그 상태 토픽(예 `pallet/state`)으로 붙음 여부를 압니다. 로봇 쪽 연결부는 붙은 파레트를 `state.loads`(`loadId` = `pallet_id`)에 넣고 떨어지면 뺍니다. EA-05의 「들지 않음이 확인됨」은 이것으로 판정합니다.
  - **`connection`:** 씁니다. MQTT 마지막 메시지(last will)로 `CONNECTION_BROKEN`을 두어 E가 `OFFLINE`을 알 수 있게 합니다. 값은 VDA 5050 3.0.0 `connection.schema`의 열거값이며, 처음 적은 `CONNECTIONBROKEN`(2.x 표기)을 고쳤습니다(정정 2026-12-01). MQTT 토픽 앞부분 예시도 3.0 문서의 `vda5050/v3/…`입니다.
  - **`pick`·`drop`의 `loadId`(보탬 2026-12-01):** `pick`·`drop` action의 `actionParameters`에 `loadId` = 파레트 모델 이름(예 `pallet_bolt_a`)을 넣어 주세요. 로봇 쪽은 파레트마다 붙이기 설정이 따로 있어 어느 파레트인지 알아야 합니다. `loadId`는 VDA 3.0.0 `pick`·`drop`의 선택 매개변수입니다. 없거나 영문·숫자·`_` 밖의 글자가 있으면 그 `order`는 `INVALID_ORDER_ACTION`으로 거부됩니다.
  - **맞출 오류 이름(보탬 2026-12-01):**
    - 거부(`WARNING`): `VALIDATION_FAILURE`·`INVALID_ORDER_ACTION`·`OUTDATED_ORDER_UPDATE`·`SAME_ORDER_UPDATE_ID`·`OTHER_ORDER_ACTIVE`·`NO_ROUTE_TO_TARGET`(VDA 미리 정한 이름)
    - 주행 실패: `NODE_UNREACHABLE`(`CRITICAL`, VDA 이름)
    - 동작 실패: `ACTION_FAILED`(`CRITICAL`). VDA에 맞는 이름이 없어 이 프로젝트가 정한 이름입니다.
    - 교대 구역 잠금 반납 실패(보탬 2026-12-07): `ZONE_LOCK_RELEASE_FAILED`(`WARNING`, 참조 `nodeId`). VDA에 맞는 이름이 없어 이 프로젝트가 정한 이름입니다. 연결부가 잠금 반납을 부를 때 예상 밖 오류가 나면 이 경고를 남깁니다(A 결정 2026-12-07). **E가 따로 할 일은 없습니다:** 경고라서 order는 실패하지 않고 계속되며, 연결부는 그 구역 잠금을 쥔 채 갱신하다가 다음에 다른 node에 주행해 도착할 때 다시 반납합니다. 그래서 그 구역은 다음 도착 때까지 이동 로봇이 쥔 것으로 보일 수 있습니다. 잠금 얻기에서 같은 오류가 나면 그 node로 가지 않고 지금처럼 `NODE_UNREACHABLE`로 order가 실패합니다. 확인 범위는 단위 시험(가짜 잠금 서비스가 내는 예외)뿐이고 Gazebo·실제 E `ZoneLock` 서비스·실제 ROS 예외로는 확인 안 함입니다. 잠금 옵션(`zone_lock_enabled`)은 기본 꺼짐입니다. 남는 것: 갱신이 계속 오류로 끝나면 E 쪽 임대는 끝나는데 연결부는 쥔 것으로 보고(이때는 `state` `errors`에 오르지 않음), 얻기 호출이 E에서 받아들여진 뒤 응답 처리 중 오류가 나면 E만 쥔 것으로 보며 임대 끝에 풀립니다.
    - 주행 실패 때도 실행하지 못한 `action`을 모두 `FAILED`로 바꾸므로, E 판정 「action `FAILED` 또는 `FATAL`」로 실패를 알 수 있습니다.
- **근거:** `simulation/models/amr_lowdeck/model.sdf`(붙이기 설정 예), 계획 §2.8.1 「로봇 쪽 연결부가 할 일」, [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §9.4.
- **영향 담당:** A(로봇 쪽 연결부, 패키지 `eyetoarm_amr`), E, C(메시지 형식).
- **결정 시점:** 위 내용은 확정(12/1). **미결:** `state` 주기 — E 안 1 s에 반대하지 않지만 근거 값이 없어 12/6(단독 구현 기간) 안에 정합니다.
- **미결 영향:** 주기가 정해지기 전에는 사건마다 보내는 `state`로 판정할 수 있고, 주기는 설정값으로 둡니다.

### EA-05 이동 로봇 실패의 자동 복구 범위와 상한

- **배경:** 계획 §2.1 「복구 승인 규칙」 표는 분류 팔 잠금만 다룹니다. 이동 로봇 실패는 아직 정해지지 않았습니다.
- **E 제안:** 파레트를 들지 않았고 위치를 아는 실패만 자동 재시도 1회, 나머지는 사용자 전용.

  | 실패 | 제안 |
  |---|---|
  | 붙이기 전 주행·도킹 실패 | 자동 재시도 1회 |
  | 붙이기(`pick`) 실패, 들지 않음이 확인됨 | 자동 재시도 1회 |
  | 붙인 뒤 주행 실패, 내리기(`drop`) 실패 | 사용자 전용 |
  | `OFFLINE`·`FATAL`·비상 정지·위치 잃음 | 사용자 전용 |

  분류 팔과 같은 스위치·같은 실행 전체 상한(제안 3회)을 씁니다.
- **확인할 내용:** 이 표를 계획 §2.1에 넣을지, 실행 전체 상한 값, 자동 복구 뒤 재시작을 사용자 「시작」으로 할지.
- **제안 기한:** 12/6(E 복구 규칙 구현 전).
- **미회신 영향:** E는 이동 로봇 실패를 모두 사용자 전용으로 둡니다.
- **근거:** E 상세설계 §8.2, 계획 §2.8 값 미결 「자동 복구 횟수 상한·자동 복구 뒤 재시작」.

**담당자 A 회신 (2026-12-01)**

- **판정:** 동의(A 결정 2026-12-01).
- **구체안:** E 안의 표(붙이기 전 주행·도킹 실패, 들지 않음이 확인된 `pick` 실패만 자동 재시도 1회, 나머지 사용자 전용)를 **계획 2.5 §2.1 「복구 승인 규칙」에 넣었습니다**. 분류 팔과 같은 스위치·같은 기준을 씁니다. 로봇 쪽 판정 값은 VDA `state`의 `mobileRobotPosition.localized`, `loads`(붙음 여부, EA-04 회신), `errors`, `safetyState.activeEmergencyStop`입니다.
- **근거:** 계획 §2.1 「표에 넣는 기준」(멈춤 확인, 위치를 앎, 기존 경로, 실패 판정 가능, 사람이 일으킨 정지 아님)과 맞음, [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §9.5.
- **영향 담당:** E(복구 판단), A(로봇 쪽 판정 값 보고), C(화면 표시).
- **결정 시점:** 표는 확정(12/1). **미결:** 실행 전체 상한(E 안 3회)과 자동 복구 뒤 재시작을 사용자 「시작」으로 할지 — 근거 값이 없어 계획 §2.8 「값 미결」 표에 남겨 두었습니다.
- **미결 영향:** 상한이 정해지기 전에는 잠금당 1회 규칙만으로도 무한 재시도는 없습니다. 실행 전체 상한은 설정값으로 두면 됩니다.

### EA-06 E 메시지 정의를 넣을 패키지

- **배경:** E가 내는 메시지·서비스 초안 9개(`PlaceTable`·`PlaceTableEntry`·`ZoneLockState`·`AgentTask`·`PalletInfo`·`BinInfo`·`AgentStatus` msg, `ZoneLock`·`AgentCommand` srv)를 만들었습니다(빌드 확인 2026-12-01, E 상세설계 §3.1). `eyetoarm_interfaces`는 분류 팔 쪽(`SortPart`·`GetSortRun`)과 같이 쓰는 패키지입니다.
- **요청:** E가 내는 메시지·서비스 초안 9개(`PlaceTable`, `ZoneLock` 등)를 `eyetoarm_interfaces`에 넣으려고 합니다. 같은 패키지에 넣어도 될까요? 안 되면 `central_agent_interfaces`로 따로 만들겠습니다.
- **확인할 내용:** 같은 패키지에 넣어도 되는지, 넣는다면 `package.xml` 설명·관리자 줄을 고쳐도 되는지.
- **제안 기한:** 12/2(메시지 정의 PR 전).
- **미회신 영향:** `eyetoarm_interfaces`에 넣은 채로 12/2 PR을 올리고, 반대 의견이 오면 `central_agent_interfaces`로 옮깁니다.
- **근거:** E 상세설계 §3.1, E 작업계획 12/2 「메시지 정의 확정과 PR」.

**담당자 A 회신 (2026-12-01)**

- **판정:** 동의(A 결정 2026-12-01).
- **구체안:** E 메시지·서비스 9개를 `eyetoarm_interfaces`에 넣어 주세요. `package.xml`의 설명·관리자 줄은 고쳐도 됩니다. 단 기존 `SortPart`·`GetSortRun` 등 A가 관리하는 정의는 고치지 말고, 바꿀 일은 담당자 A에게 요청해 주세요. 로봇 실행 기능의 새 정의(`BinCount`·`RecoverRun` 등)도 같은 패키지에 둡니다. 맞춰 주실 것: `PlaceTable`·`PlaceTableEntry`의 세대는 **부품 종류별**(항목마다 `generation`, EX-01 회신), `PalletInfo`의 상자 목록은 파레트 하나에 상자 하나라(계획 2.5) **하나뿐**입니다.
- **근거:** 로봇 실행 패키지 결정(이동 로봇 쪽은 `eyetoarm_amr`, 새 메시지·서비스는 `eyetoarm_interfaces`, A 결정 2026-12-01), [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §9.8.
- **영향 담당:** E(정의 추가), A(같은 패키지 공동 관리).
- **결정 시점:** 확정(12/1).
- **미결 영향:** 없음.

### EA-07 셀별 교대 구역·E 임시 보관 자리 알림 (2026-12-04)

- **배경:** E가 12/2 팀 회의 결정(A 상세설계 §12.3)과 D `layout.yaml` v0을 코드에 반영했습니다(셀 앞자리 둘, 파레트마다 볼트 A·B, N3, 구역 `HZ_CELL_1`·`HZ_CELL_2`). A 쪽에 닿는 것이 셋입니다.
- **알림 내용:**

  | # | 바뀐 것 | E 동작 | A 쪽에서 볼 것(E 제안) |
  |---|---|---|---|
  | ① | 교대 구역이 셀 자리마다 | 구역 이름은 D `layout.yaml` `zones`(A 연결부 `vda_connector.yaml`과 같음). 잠금 우선은 **구역마다**: 그 셀의 파레트가 차거나 그 구역에 로봇 작업이 있을 때만 그 구역이 이동 로봇 우선 | **분류 팔(C 실행기)은 놓을 상자 표 항목의 `slot_id`가 속한 구역을 잡아 주세요**(볼트 A·B가 같은 `CELL_n`). 파레트가 넘어가면 표의 `slot_id`가 바뀌므로, 옛 구역은 한 건을 마친 뒤 반납하고 새 구역을 잡으면 됩니다. E는 넘어간 셀 구역에 이동 로봇 우선을 걸지 않습니다 |
  | ② | 교체 | 쓰는 파레트의 A·B 중 하나라도 차면 같은 판단 주기에 셀의 대기 파레트로 표를 넘김(두 종류 세대 +1씩, `HOLD` 없음). 대기 파레트가 없을 때만 볼트 A·B 둘 다 `~/set_sort_plan` `HOLD` | 바뀐 것 없음(§9.2·§9.6 그대로) |
  | ③ | E 임시 보관 자리 `STORE_1`·`STORE_2` | D v0에 빈 파레트 자리가 없어 E 설정에 임시로 둠(좌표 world (−7.425, −1.50)·(−7.425, −2.65)). 빈 셀은 출하장에서 비운 파레트로 먼저 채우고, 없으면 이 자리에서 가져옴 | 연결부 node 표·B 도킹 자리에 없으므로 **실제 로봇은 이 자리로 가는 order를 받지 못합니다**(`NO_ROUTE` 등 거부 → E는 사용자 대기로 둠). D가 위치를 정하면 그 이름·좌표로 바뀝니다(ED-04). 이 자리의 빈 파레트 P3·P4의 `loadId`는 `pallet_p3`·`pallet_p4`(E 설정) — Gazebo 모델은 아직 없습니다 |

- **질문:** ①의 「분류 팔이 표의 `slot_id` 구역을 잡음」이 C 실행기 구현과 맞는지 알려 주세요. 다르면(예: 팔이 구역 하나만 쥠) E 잠금 우선 규칙을 맞추겠습니다.
- **제안 기한:** 12/8(A·E 연동 전).
- **미회신 영향:** E는 ①대로 둡니다. 팔이 넘어간 셀 구역을 잡지 않으면 그 셀에 놓을 때 잠금 없이 들어가게 됩니다.
- **근거:** E 상세설계 0.3 §4.5·§4.6·§5.3·§7, A 상세설계 §4.2.1·§12.3, D `layout.yaml` v0.

**담당자 A 회신 (2026-12-04)**

- **판정:** ① 동의 — E 안이 C 실행기 구현과 맞습니다(A 결정 2026-12-04 「가」). ②·③ 확인함.
- **구체안:** ① 분류 팔(C 실행 관리자)은 놓을 상자 표 항목의 `slot_id`가 속한 구역(D `layout.yaml` `slots[].zone_id`)을 쥐고 임대를 갱신합니다. 볼트 A·B는 같은 `CELL_n`이라 같은 구역이고, 쥐고 있으면 다시 요청하지 않습니다. 넘김 요청(`handover_requested`)이 오면 들고 있는 한 건을 마치고 HOME을 확인한 뒤 `RELEASE`합니다. 표의 `slot_id`가 바뀌면 HOME 확인 → 옛 구역 반납 → 새 구역 요청 순서이고, **두 구역을 함께 쥐지 않습니다**(팔은 한 번에 구역 하나). 너트 자리(`CELL_NUT`, `zone_id` 빈 값)는 잠그지 않습니다. 잠금을 못 받으면 그 목표를 거부합니다(`SortPart` 결과 사유 `ZONE_LOCK_NOT_GRANTED`, 표에 없거나 빈 `slot_id`는 `ZONE_LOCK_UNKNOWN_SLOT`). `QUEUED`·`HELD_BY_OTHER`에만 다시 묻고 상한은 2 s(가안), `AGENT_OFF`·서비스 없음·응답 없음은 바로 거부합니다. 켜는 옵션은 C 실행 관리자 `--zone-lock-enabled`(기본 꺼짐, `--logistics`일 때만 켜짐)입니다. 넘김 직후 그 구역 목표는 `ACQUIRE`가 `QUEUED`로 돌아와 거부되므로 그동안 벨트 부품이 그냥 지나갈 수 있습니다(E가 넘김을 거는 때의 설계상 결과). ② 교체 규칙은 A 쪽 바뀐 것 없음(§9.2·§9.6 그대로). ③ `STORE_1`·`STORE_2`가 연결부 node 표에 없어 그 자리로 가는 order는 거부되는 것이 맞습니다. D가 자리를 정하면 연결부 node 표에 넣겠습니다(ED-04).
- **근거:** [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §5.5 「지금 상태 — 분류 팔 잠금」·§9.6, `robot_ws/src/robot_server_package/robot_server_package/arm_zone_lock.py`·`sort_manager.py`(A 작업 기록 #578, 구현함), D `config/logistics/layout.yaml` `slots[]`.
- **영향 담당:** A(분류 팔 잠금 구현), E(구역 이름·넘김 요청), D(`layout.yaml` `zone_id`).
- **결정 시점:** ① 확정(2026-12-04). 기다림 상한 2 s·다시 묻는 간격 0.5 s는 분류 한 건 시간을 잰 뒤 고칩니다.
- **미결 영향:** Gazebo와 실제 E로는 아직 확인하지 않았습니다. E도 같은 D `layout.yaml` 구역 이름(`HZ_CELL_1`·`HZ_CELL_2`)을 읽습니다(#320). 잠금 옵션이 기본 꺼짐이라 켜기 전에는 지금 동작과 같습니다.

### EA-08 `STOP`에 `cancelOrder` 쓰기 (2026-12-07)

- **배경:** E의 `STOP`은 지금 로봇 위 작업을 취소하지 않고 끝까지 기다립니다(`cancelOrder`가 없던 때의 임시 동작, E 작업계획 12/6). 담당자 A 연결부에 `instantActions` 처리(`stopCharging`·`cancelOrder`, A 결정 2026-12-02, `eyetoarm_amr/instant_actions.py`)가 들어왔고, `manufacturer`·`serialNumber`도 `eyetoarm`·`amr_1`로 맞아 있는 것을 코드로 확인했습니다(12/5 알림 2건은 해결로 봅니다).
- **E 제안:** 사용자 `STOP`일 때 아직 로봇이 하는 작업이 있으면 `instantActions`로 `cancelOrder`를 보내고, 로봇 `state`에서 그 `orderId`가 끝났음을 확인한 뒤 작업을 `CANCELED`(든 파레트가 있으면 `BLOCKED`)로 정리합니다. 12/8에 A 회신(아래)에 맞춰 구현했습니다(가짜 로봇으로만 확인, 실제 연결부는 연동 때).
- **질문:**

  | # | 질문 | E가 가정한 것 |
  |---|---|---|
  | ① | 주행 중 `cancelOrder`를 받으면 그 자리에서 멈추나요? | 멈추고 `state`의 `orderId`는 유지, 남은 action은 `FAILED`가 아닌 취소 표시 |
  | ② | 파레트를 든 채 취소하면 `state.loads`에 그대로 남나요? | 남음(E는 파레트를 로봇 위로 두고 사용자 결정 대기) |
  | ③ | 취소 뒤 새 `order`를 바로 받을 수 있나요? | 받음(`OTHER_ORDER_ACTIVE`로 거부되지 않음) |

- **제안 기한:** 12/8(A·E 연동 때 같이).
- **미회신 영향:** E는 `STOP`을 지금처럼 진행 작업을 끝까지 기다리는 방식으로 둡니다.
- **근거:** E 작업계획 12/6 「설계와 다른 점」, `eyetoarm_amr/instant_actions.py`, E 상세설계 §5.4.

**담당자 A 회신 (2026-12-07)**

- **판정:** 동의 — `STOP`에 `cancelOrder`를 써도 됩니다. 다만 ①의 「`FAILED`가 아닌 취소 표시」는 지금 구현과 다르고(시작 안 한 action은 `FAILED`), ③은 `cancelOrder`가 끝난 뒤부터 맞습니다. ②는 E 가정과 같습니다. 아래 동작은 이미 구현된 것(`instantActions`는 `stopCharging`·`cancelOrder` 둘만, A 결정 2026-12-02 「가」)을 코드로 확인해 적은 것입니다.
- **구체안:**

  | # | E가 가정한 것 | 지금 연결부 동작 |
  |---|---|---|
  | ① | 멈추고 `state`의 `orderId`는 유지, 남은 action은 `FAILED`가 아닌 취소 표시 | **멈춤·`orderId` 유지는 같음.** 달리는 Nav2 목표에 바로 취소를 요청합니다(기다리지 않음). `orderId`·`orderUpdateId`·`lastNodeId`·`lastNodeSequenceId`는 그대로, `nodeStates`·`edgeStates`는 비우고 `driving`은 `false`. **남은 action은 `FAILED`이고 `actionResult`가 `취소됨: cancelOrder`** 입니다(VDA 5050 3.0.0 §6.1.3: 시작 안 한 action은 `FAILED`). 취소로 멈춘 주행은 `NODE_UNREACHABLE` 오류를 내지 않습니다. 이미 돌고 있는 동작(`pick`·`drop`·충전, 도킹 포함)은 중간에 멈추지 못해 끝까지 기다린 뒤 그 결과(`FINISHED`·`FAILED`, 실패면 `ACTION_FAILED` 오류도)를 그대로 보고합니다. 주행 중 다음 node에 도착해 버렸으면 도착은 기록하고 그 node의 action은 하지 않습니다. 움직임과 동작이 모두 멈추기 전까지 `cancelOrder`는 `RUNNING`, 멈춘 뒤 `FINISHED`(`actionResult` = `<취소한 orderId> 취소됨`) |
  | ② | 남음(E는 파레트를 로봇 위로 두고 사용자 결정 대기) | **같음.** `loads`는 order와 상관없이 들기 노드의 붙음 상태(`lift/load_state`의 `attached`)로만 채우므로 취소해도 그대로 남습니다. 단 취소 때 돌던 `pick`·`drop`은 끝까지 하므로, `cancelOrder` `FINISHED` 뒤의 `loads`가 실제 결과입니다(`pick`이 끝나 붙었으면 들어 있고, `drop`이 끝났으면 비어 있음) |
  | ③ | 받음(`OTHER_ORDER_ACTIVE`로 거부되지 않음) | **`cancelOrder`가 `FINISHED`가 된 뒤의 새 `orderId`는 받습니다.** 그 전(멈추는 중)에 보내면 `OTHER_ORDER_ACTIVE`로 거부됩니다(연결부는 order를 「끝남」으로 바꾼 다음에 `cancelOrder`를 `FINISHED`로 바꾸므로, `FINISHED`를 본 뒤 보내면 안전). 취소한 것과 같은 `orderId`에 더 큰 `orderUpdateId`는 `ORDER_UPDATE_FOLLOWING_CANCEL`로 거부합니다. 「파레트 밑」·「파레트를 든 채 멈춤」 표시가 켜져 있으면 새 order는 `MOBILE_ROBOT_NOT_AVAILABLE`로 거부합니다(BA-05, 사람이 확인 서비스로 풀 때까지). 주행 중 멈춘 자리는 node가 아니므로, 새 order의 첫 node로 먼저 주행합니다(`drive_to_first_node` 기본 `true`, 가안) |

  - **E가 볼 것:** 취소가 끝났는지는 `orderId`로는 알 수 없습니다(취소 뒤에도 같은 값). E가 보낸 `cancelOrder`의 `actionId`가 `instantActionStates`에서 `FINISHED`인지로 보세요. 취소로 안 한 action과 실패한 action은 `actionStatus`가 둘 다 `FAILED`이므로 `actionResult`(`취소됨: cancelOrder`)와 `cancelOrder` 상태로 가립니다. `cancelOrder`가 `FAILED` + `NO_ORDER_TO_CANCEL`이면(실행 중 order 없음·`orderId` 다름·이미 취소 중) 그 order는 이미 끝난 것이므로 평소처럼 `actionStates`로 성공·실패를 판정하면 됩니다.
  - **교대 구역 잠금:** 취소 때 쥔 잠금은 그 자리에서는 반납하지 않고 쥔 채 둡니다(취소 시점 위치를 모름, 주행 실패 때와 같음). 반납은 다음에 다른 node에 도착할 때입니다(아래 「미결 영향」). 잠금을 기다리는 중에 취소가 오면 잠금 결과가 나올 때까지(상한 120 s, 가안) 출발하지 않고 기다린 뒤 멈추며, 그 사이 잠금을 못 받으면 `NODE_UNREACHABLE` 오류가 함께 실립니다.
- **근거:** `robot_ws/src/eyetoarm_amr/eyetoarm_amr/order_runner.py` 머리말 10~13행(취소 규칙), 25행(`취소됨: cancelOrder`), `_check_acceptable` 181~225행(188~190 파레트 밑, 198~199 취소한 order 갱신, 204~205 다른 order 실행 중), `cancel` 284~319행, `run`의 취소 분기 333·359·364·371행, `_finish` 483~510행(501행 끝남 표시 뒤 507~509행 취소 완료 알림); `instant_actions.py` `_cancel_order` 126~144행·`_cancel_finished` 146~149행; `vda_connector_node.py` 79행(`drive_to_first_node`)·`_on_load` 255~271행·`_navigate` 301~345행·`_cancel_navigation` 347~353행; `docking.py` `UnderPallet.order_block` 171~178행; `zone_lock_client.py` `acquire` 135~169행. 시험: `test/test_instant_actions.py`의 `test_cancel_while_driving_cancels_nav_and_fails_waiting_actions`·`test_cancel_reports_running_until_order_stops`·`test_cancel_during_action_that_then_fails_reports_its_failure`·`test_cancel_before_run_starts_runs_nothing`·`test_cancel_without_matching_order_fails_with_no_order_to_cancel`·`test_second_cancel_fails_and_order_after_cancel_rules`·`test_cancel_result_names_cancelled_order_even_if_new_order_arrives_first`, `test/test_cancel_navigation_ros.py` 3건(가짜 Nav2 액션 서버), `test/test_connector_core.py::test_state_carries_loads_power_position`, `test/test_under_pallet_ros.py::test_connector_reads_lift_attached_state_including_unknown`, `test/test_order_runner.py::test_other_order_active_rejected`, `test/test_under_pallet.py::test_new_order_rejected_then_accepted_after_clear`. [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §6.2 「지금 상태」·§9.9.
- **영향 담당:** E(취소 판정을 `actionStatus`가 아니라 `actionResult`·`cancelOrder` 상태로 봄, 새 order는 `cancelOrder` `FINISHED` 뒤), A(연결부).
- **결정 시점:** 12/8 A·E 연동 때 같이 확인.
- **미결 영향:**
  - **확인한 범위:** 단위 시험(가짜 MQTT·주행·서비스)과 ROS 시험(가짜 Nav2 액션 서버, 2026-12-07 위 시험 모두 통과)뿐입니다. **Gazebo·실제 Nav2·실제 MQTT 브로커에서는 확인 안 함**(12/8 연동 때 확인). 파레트를 든 채 취소한 뒤 `loads`가 남는지를 한 시험으로 본 것은 없고 코드 읽기로 확인했습니다. 잠금을 기다리는 중의 취소도 코드 읽기로만 확인했습니다.
  - **교대 구역 잠금(고침, 2026-12-07):** 취소·주행 실패 직후에는 잠금을 쥔 채 두고, 그 뒤 로봇이 다른 node에 주행해 도착하면 가려던 구역의 잠금까지 반납합니다. 같은 구역으로 다시 가는 order면 새로 요청하지 않고 쥔 채 들어갑니다. 첫 node를 주행하지 않는 설정(`drive_to_first_node=false`)에서는 다음에 주행해 도착한 node에서 반납합니다. 이 고침은 **단위 시험(가짜 잠금 서비스)만 했으며 Gazebo·실제 E `ZoneLock` 서비스로는 확인 안 함**입니다(12/8 연동에서 잠금 옵션 `zone_lock_enabled`를 켤 때 확인). 잠금 옵션은 기본 꺼짐입니다.

### EA-09 `test_cli_opencv_run_imports_no_torch` 실패: 인식 CLI stdout에 `[C handoff]` 로그가 섞임 (2026-12-08)

- **배경:** 12/8에 `origin/main`을 받아 전체 시험(`pytest tests`)을 돌렸습니다. 통과 2673·실패 4·에러 21이었고, 실패 4건 중 3건은 E가 ROS 환경을 불러놓고 돌려서 난 것이라 환경 없이 다시 돌리니 통과했습니다. **1건만 환경과 상관없이 계속 실패합니다.**
- **실패한 시험:** `tests/unit/test_ai_runner.py::AiCliTest::test_cli_opencv_run_imports_no_torch`(`PYTHONPATH=src`만 지정해 다시 돌려도 같음).
- **원인(E가 확인한 것):**
  - 시험은 `scripts/run_pipeline.py`를 OpenCV 방식으로 끝까지 돌리고 **stdout이 정확히 `0 none`** 이길 기대합니다(`assertEqual(res.stdout.strip(), "0 none")`, 667행).
  - 실제 stdout은 5줄입니다. 앞 4줄이 `[C handoff] kind=RUN_START`·`RESULT`(`valid=False reason=CALIBRATION_MISMATCH`)·`INPUT_STATUS`(`END_OF_STREAM`)·`RUN_END`(`exit_code` 0)이고, 마지막 줄이 `0 none`입니다. stderr는 비어 있습니다.
  - 마지막 줄이 `0 none`이므로 **종료 코드 0, torch·ultralytics 미로드라는 시험의 본뜻은 만족**합니다. 코드 결함이 아니라 시험이 stdout에 로그가 섞이는 것을 가정하지 않은 것으로 보입니다.
  - 로그는 `scripts/run_pipeline.py` 880~881행에서 `HandoffProbe`를 항상 켜고 `src/eyetoarm/vision/c_handoff_probe.py`가 stdout에 `print`해서 나옵니다.
- **E가 모르는 것:** 이 프로브가 어느 커밋에서 기본으로 켜졌는지는 확인하지 않았습니다(최근 `ee136cb`를 의심했으나 검증 안 함). 프로브를 stdout에 찍는 것이 의도인지도 모릅니다.
- **E 제안(둘 중 하나, 정하는 쪽은 A):**

  | # | 방법 | 비고 |
  |---|---|---|
  | ① | 시험에서 `res.stdout.strip().splitlines()[-1]`처럼 마지막 줄만 비교 | 가장 작은 고침. 시험 의도(torch 미로드) 그대로 |
  | ② | 프로브 로그를 stderr로 보냄 | 다른 곳이 stdout 로그를 읽고 있다면 영향이 있어 범위가 큼 |

- **질문:** 위 둘 중 어느 쪽으로 하시겠습니까? 인식 파이프라인(`scripts/run_pipeline.py`·`vision/`)을 지금 고치는 분이 A가 아니면 해당 담당을 알려 주세요.
- **제안 기한:** 12/9(연동 전 시험을 초록으로 만들기 위함).
- **미회신 영향:** E는 이 시험을 「기존 실패」로 두고, E 작업의 회귀로 세지 않습니다. E 코드는 고치지 않습니다.
- **근거:** 12/8 전체 시험 결과, `tests/unit/test_ai_runner.py` 653~667행, `scripts/run_pipeline.py` 880~881행, `src/eyetoarm/vision/c_handoff_probe.py`.
- **참고(같은 시험에서 본 환경 문제, 요청 아님):** `PySide6`가 없으면 `test_d_*` 17개 파일이 수집 단계에서 에러가 나고, `tests/tcp/cam_test.py`는 카메라 서버가 없으면 연결 거부로 에러가 납니다. `tests/integration/test_gripper_one_third.py` 4건 에러는 원인을 아직 보지 못했습니다.

**담당자 A 회신 (2026-12-09)** (2026-12-10 보탬 참조: 고침)

- **판정:** ①로 합니다(A 결정 2026-12-09). 시험이 표준 출력의 마지막 줄만 `0 none`과 비교하게 A가 고칩니다. **아직 고치지 않았습니다.** ②(로그를 오류 출력으로 보냄)는 하지 않습니다. 통합 실행에서 이 로그를 화면으로 보고 있고, 출력 자리를 바꾸면 범위가 커지기 때문입니다.
- **담당:** 인식 실행 프로그램(`scripts/run_pipeline.py`)과 결과 넘김 로그(`src/eyetoarm/vision/c_handoff_probe.py`)는 A가 고칩니다.
- **A 확인(2026-12-09, `main` `1259ddf`):** 이 시험은 지금도 실패합니다. 표준 출력 앞에 `[C handoff]` 줄이 섞이고 마지막 줄은 `0 none`입니다(E가 적은 것과 같음).
- **참고:** A가 이 로그를 영상 한 장마다 찍는 줄 대신 약 1초 요약 줄로 줄이는 변경을 준비하고 있습니다. 그 변경이 들어가도 시작·끝 줄과 요약 줄이 남으므로, 이 시험은 ① 없이는 통과하지 않습니다.
- **근거:** `main` `1259ddf`. `tests/unit/test_ai_runner.py` 653행(시험 시작)·667행(`assertEqual(res.stdout.strip(), "0 none", …)`), `scripts/run_pipeline.py` 893행(`HandoffProbe()`), `src/eyetoarm/vision/c_handoff_probe.py` 209·226행(`[C handoff]`를 표준 출력에 `print`). 시험 실행: `PYTHONPATH=src python3 -m pytest tests/unit/test_ai_runner.py -k test_cli_opencv_run_imports_no_torch` → 1건 실패(667행).
- **영향 담당:** A(시험 고침), E(「기존 실패」 표시).
- **미결 영향:** ①을 넣기 전까지 이 시험은 계속 실패하고, E는 지금처럼 「기존 실패」로 둡니다.

**담당자 A 회신 보탬 (2026-12-10)**

- **①을 넣었습니다:** PR #391(커밋 `6c1cbf1`)로 `main`에 들어갔습니다(`main` `697f6a6`). 시험은 이제 표준 출력의 마지막 줄만 `0 none`과 비교하고, 표준 출력이 비어 있으면 「프로브 출력이 비어 있음」이라는 뜻이 보이는 메시지로 실패합니다. 인식 코드와 실행 프로그램(`scripts/run_pipeline.py`)은 바꾸지 않았습니다.
- **로그 줄이기도 들어갔습니다:** 위 「참고」에 적은 변경이 PR #388(커밋 `dcaa670`)로 `main`에 들어갔습니다. 기본은 약 1초에 요약 한 줄이고, 실행 인자 `log_handoff_frames:=true`(인식 프로그램을 직접 돌릴 때는 `--log-handoff-frames`)를 주면 예전처럼 영상 한 장마다 줄을 찍습니다.
- **A 확인(2026-12-10, `main` `697f6a6`):** `PYTHONPATH=src python3 -m pytest tests/unit/test_ai_runner.py -q` → 28건 모두 통과(`test_cli_opencv_run_imports_no_torch` 포함).
- **E 할 일:** 이 시험을 「기존 실패」에서 빼도 됩니다.
- **확인하지 않은 것:** 이 변경 뒤 전체 시험(`pytest tests`)은 다시 돌리지 않았습니다. 확인한 것은 위 파일 하나입니다.
- **근거:** `main` `697f6a6`. `tests/unit/test_ai_runner.py` 653행(시험 시작)·672행(마지막 줄 비교), `scripts/run_pipeline.py` 119행(`--log-handoff-frames`)·895행(`HandoffProbe(frame_log=…)`).

### EA-10 E가 끊겼을 때 분류 팔이 멈추는지 확인하는 방법 (복구 ⑤, 2026-12-09)

- **배경:** E 작업계획 12/9의 복구 시나리오 ⑤ 「E 끊김 시 분류 팔 멈춤」은 E의 시나리오 하네스(가짜 분류 팔)로는 확인할 수 없어 아직 실행하지 못했습니다(하네스의 S4·S6은 로봇 끊김·E 재시작으로 다른 장면입니다). E 쪽에서 할 수 있는 확인과 A 쪽 구현을 코드로 맞춰 보았습니다.
- **E가 아는 것(근거 있음):**
  - A 구현: 물류 연동을 켠 실행은 놓을 상자 표를 3 s 넘게 못 받으면(또는 아직 못 받았으면) 새 목표를 `PLACE_TABLE_TIMEOUT`(임시 이름)으로 받지 않습니다(`sort_manager.py` 1196~1198행, 시험 `test_place_table_538.py`의 `test_stale_table_refuses_new_goals_and_is_recorded`). 다시 받으면 목표를 받습니다.
  - E 쪽 확인(12/8): 실제 E 노드에 A의 `PlaceTableView`를 붙여, E를 멈춘 3.7 s 뒤 표가 「오래됨」이 되는 것을 확인했습니다. 즉 E가 끊겼을 때 표가 「오래됨」이 되는 부분까지는 두 쪽이 따로 확인되었습니다.
- **E가 모르는 것:**
  1. **E를 실제로 끄고 실제 C 실행 관리자(분류 팔)를 돌려** 새 목표가 `PLACE_TABLE_TIMEOUT`으로 거절되는 것(두 쪽을 이어서 본 것). 12/8에는 실제 분류 팔 없이 가짜 `get_run`·`BinCount`만 썼습니다.
  2. **교대 구역 잠금이 오래된 경우:** A 상세설계 §5.6 「지금 상태」에 「교대 구역 잠금이 오래된 경우는 아직 보지 않습니다」(2026-12-02)라고 되어 있습니다. E가 끊긴 동안 분류 팔이 구역 임대를 쥔 채 갱신하지 못하는 상황, 또는 E가 잠금을 허가하지 못하는 상황에서 팔이 어떻게 되는지는 E가 모릅니다.
  3. **진행 중이던 한 건:** E가 끊긴 순간 팔이 하던 한 건(들고 있는 부품)은 끝까지 놓는지, 멈추는지. 새 목표만 거절하는지.
  4. **E가 다시 켜진 뒤:** E는 다시 켜지면 `PAUSED`로 시작합니다(상세설계 §9). 그때 분류 팔이 표를 다시 받는 즉시 새 목표를 받는지, 사용자 `RESUME` 뒤에야 받는지. (E 쪽은 확인함: `agent_node`는 운전 모드와 상관없이 `place_table_republish_s`마다 표를 다시 내므로 `PAUSED`여도 표는 갱신됩니다. 이때 팔이 목표를 받는지는 팔 쪽 판단입니다.)
- **요청:** 아래 순서로 E와 같이 확인하거나, 이미 확인한 것이 있으면 알려 주세요. (E는 `standalone.launch.py` 없이 E 노드만 띄웁니다.)

  | # | 확인 | 기대 |
  |---|---|---|
  | ① | 실제 C 실행 관리자(`--logistics` 켬)와 E를 띄워 분류를 돌린 뒤 E 노드만 끔 | 3 s 뒤 새 목표가 `PLACE_TABLE_TIMEOUT`으로 거절됨, 팔은 정지·실행 기록에 「오래됨」 |
  | ② | E를 끄기 직전 팔이 구역 임대를 쥐고 있었던 경우 | 임대가 만료되거나 팔이 구역을 반납해 AMR이 들어올 수 있는지, 아니면 계속 쥐는지(E가 없으니 AMR도 없음) |
  | ③ | 팔이 한 건을 들고 있던 중에 E를 끔 | 그 건을 끝까지 놓는지 확인 |
  | ④ | E를 다시 켬(`PAUSED`로 시작) → `RESUME` | 표를 받는 즉시 새 목표를 받는지, 또는 `RESUME` 뒤에야 받는지 |

- **제안 기한:** 12/10 통합 전(안 되면 통합 첫날 점검 항목으로).
- **미회신 영향:** E는 복구 ⑤를 달성으로 표시하지 않고 「표 오래됨까지 확인(양쪽 따로), 연결 확인 못 함」으로 기록합니다.
- **근거:** E 작업계획 §5 12/9 ⑤, E 상세설계 §9, A 로봇 실행 상세설계 §5.6(2026-12-02, A 작업 기록 #538), `robot_ws/src/robot_server_package/robot_server_package/sort_manager.py` 1196~1198행.

**담당자 A 회신 (2026-12-09)**

- **판정:** 12/10 통합 첫날 점검 항목으로 받습니다(A 결정 2026-12-09). E 요청의 ①~④를 통합 첫날 E와 같이 확인합니다. 통합 전에 A가 따로 확인한 것은 없습니다.
- **A가 지금 아는 것(코드를 읽은 것):**
  - ① 물류 연동을 켠 실행은 놓을 상자 표가 3 s 넘게 오래되면 새 목표를 `PLACE_TABLE_TIMEOUT`으로 받지 않습니다. E가 적은 `sort_manager.py` 1196~1198행이 지금 `main`에서도 맞습니다.
  - ②·③ 분류 팔은 구역을 쥔 동안 임대가 끝나기 전에 같은 `lease_id`로 다시 요청해 갱신합니다. 갱신 실패·`LEASE_MISMATCH`·`AGENT_OFF`·서비스 없음이면 새 목표를 받지 않고, 진행 중인 한 건은 든 채 멈추지 않고 끝까지 합니다.
  - A 확인(2026-12-09, Gazebo, 통합 실행 파일): 분류 팔이 `HZ_CELL_1`을 허가받은 뒤 임대 20 s가 끝나자 E가 만료(`LEASE_EXPIRED`)로 풀었습니다. E 판단 규칙은 팔이 구역 밖이고 빈손일 때만 만료로 풀므로, 그때 E는 팔을 구역 밖·빈손으로 본 것입니다. A가 팔 위치를 따로 확인하지는 않았습니다. 갱신이 없었던 이유는 A가 아직 모릅니다. ②를 볼 때 같이 봅니다.
  - ④ E를 다시 켠 뒤 분류 팔이 언제 새 목표를 받는지는 A도 통합에서 본 적이 없습니다. [A 협업 요청](A담당_협업_요청_초안.md) E-14(E를 다시 켜면 운전 모드가 일시 정지로 되살아남)와 이어지는 항목입니다.
- **한계:** 12/10에는 놓을 상자 관측 문제([A 협업 요청](A담당_협업_요청_초안.md) B-25) 때문에 볼트가 놓이지 않을 수 있습니다. 그 경우 ③(팔이 든 채로 E를 끔)은 그날 볼 수 없습니다.
- **근거:** `main` `1259ddf`. `robot_ws/src/robot_server_package/robot_server_package/sort_manager.py` 1196~1198행, `robot_ws/src/robot_server_package/robot_server_package/arm_zone_lock.py` 머리 주석 7행(임대 갱신)·12~13행(갱신 실패 등이면 새 목표 거부, 진행 중인 한 건은 끝까지), `robot_ws/src/central_agent/config_warehouse/agent.yaml` 10행(`lease_s: 20.0`), `robot_ws/src/central_agent/central_agent/planner.py` 468~473행(`arm_lease_done`: 임대가 끝났고 팔 사본이 오래되지 않았으며 구역 밖·빈손일 때만)·447~449·492~493행(그때 `LEASE_EXPIRED`로 풂).
- **영향 담당:** A(분류 팔 실행 관리자·구역 잠금), E(중앙 에이전트 끄기·켜기).
- **결정 시점:** 12/10 통합 첫날.
- **미결 영향:** 확인 전까지 E 복구 ⑤는 E가 적은 대로 「양쪽 따로 확인」 상태입니다.

### EA-11 12/10 통합 실행: C 실행 관리자 설정·이동 로봇 연결부 확인 (2026-12-09)

- **배경:** E 쪽 통합 실행 명령을 [E 통합 실행 명령](E담당_통합_실행_명령.md)에 정리했습니다. 정리하면서 A 협업 요청 E-11·E-12에 적힌 아래 문제가 `main`(2026-12-09)에서도 그대로인 것을 확인했습니다. 통합 날 분류 팔이 E의 표를 쓰는지가 걸려 있어 올립니다.
- **확인할 내용:**
  1. **C 실행 관리자 `--logistics`·`--zone-lock-enabled`:** `scripts/c_stack.launch.py`가 `sort_goal_receiver`에 이 두 인자를 넘기지 않습니다(두 문자열이 파일에 없음). 꺼져 있으면 분류 팔은 E의 놓을 상자 표를 쓰지 않고 고정 좌표를 씁니다. 통합에서 어떻게 켤지(launch 인자 추가, 별도 실행 명령, 그 밖의 방법)와 누가 하는지.
  2. **이동 로봇 연결부 창고 판 실행 명령:** `eyetoarm_amr.launch.py`에 창고 판 설정(`connector_config:=…vda_connector_warehouse.yaml`, `params_file:=…amr_nodes_warehouse.yaml`)을 주는 명령이 맞는지, 그리고 연결부가 쓰는 `serialNumber`가 E `agent.yaml`의 `amr_1`·`manufacturer` `eyetoarm`과 같은지.
  3. **E 시뮬 시간:** E를 `use_sim_time:=true`로 띄우는 데 동의하는지(A 요청 E-12 덧붙임대로). E는 `/clock`이 나온 뒤에야 시작하므로 Gazebo를 먼저 띄웁니다.
  4. **분류 시작(A 요청 E-11 E 쪽 답):** E 제안은 (가) 운영자가 화면에서 **E `START`와 분류 팔 `START`를 각각 누름**이고, 순서는 **E 먼저**입니다. 분류 팔은 표를 3 s 넘게 못 받으면 새 목표를 `PLACE_TABLE_TIMEOUT`으로 거절하는 것을 코드(`sort_manager.py` 1196~1198행)로 확인했습니다. E가 먼저 표를 내야 분류 팔이 목표를 받습니다. 이 순서를 실제로 돌려 본 적은 없습니다.
- **제안 기한:** 12/10 통합 시작 전.
- **미회신 영향:** 1번이 안 되면 통합에서 분류 팔이 E 표 없이 고정 좌표로 놓습니다(E 상자 교체가 분류에 반영되지 않음). E는 위 4번 제안대로 진행합니다.
- **근거:** 2026-12-09 `main` 기준. `scripts/c_stack.launch.py`(두 인자 없음), `robot_ws/src/robot_server_package/robot_server_package/sort_manager.py` 1196~1198·1293~1304행, A 요청 E-11·E-12, [E 통합 실행 명령](E담당_통합_실행_명령.md) §3·§4.

**담당자 A 회신 (2026-12-09)**

- **판정:** 1번 풀림(PR #382로 `main` 반영), 2번 확인(따로 띄울 필요 없음), 3번 동의, 4번은 12/10 각각 누름에 동의하고 그 뒤 한 번에 시작은 A 제안(A 결정 2026-12-09). 아래는 `main`(2026-12-09, PR #382·#383·#385 병합 뒤)의 파일을 A가 읽어 확인한 것입니다.
- **구체안:**

  | # | E가 물은 것 | A 답 |
  |---|---|---|
  | 1 | C 실행 관리자 `--logistics`·`--zone-lock-enabled` | **풀림.** PR #382로 `scripts/c_stack.launch.py`에 `logistics`·`zone_lock`·`place_layout` 인자가 생겼고(기본 꺼짐), 켜면 C 실행 관리자에 `--logistics`·`--zone-lock-enabled`를 넘깁니다. 통합 실행 파일 `scripts/integration_stack.launch.py`는 `cell`·`agent`를 함께 켜면(둘 다 기본 켬) 이 값을 켜서 넘깁니다(`zone_lock` 기본 `true`). 이때 B 놓는 점 계산도 놓을 상자 표를 쓰고(`--place-table`), B 색 상자 관측기(`scripts/b_color_bin_observer.py`)도 같이 뜹니다. 띄우는 명령은 README 「통합 실행(분류 셀 + 이동 로봇 + 중앙 에이전트)」 절입니다. 12/10에는 A가 띄웁니다 |
  | 2 | 연결부 창고 판 실행 명령, `serialNumber`·`manufacturer` | **따로 띄울 필요 없음.** 통합 실행 파일이 `eyetoarm_amr.launch.py`를 창고 판 설정으로 띄웁니다. 연결부 설정은 `vda_connector_warehouse.yaml` 그대로, 노드 설정은 `amr_nodes_warehouse.yaml`의 실행용 사본입니다(사본은 MQTT 포트·교대 구역 잠금·파레트 이름·도킹 방식·길 그래프 경로만 바꿈). `amr_nodes_warehouse.yaml`의 `manufacturer: eyetoarm`·`serial_number: amr_1`은 사본에서도 그대로이고, E 창고 판 `config_warehouse/agent.yaml`의 `serials: [amr_1]`·`manufacturer: eyetoarm`과 같습니다. 파레트 이름은 `pallet_p1`·`pallet_p2`로 맞췄습니다(PR #382, E `config_warehouse/slots.yaml`의 `load_id`와 같음) |
  | 3 | E 시뮬 시간 | **동의.** 통합 실행 파일이 E `agent_node`를 `use_sim_time: True`, `restore` 기본 `false`(인자 `agent_restore`)로 띄웁니다. E는 Gazebo 월드 생성 서비스(`/world/<world_name>/create`)가 뜬 것을 확인한 뒤에 띄우므로 `/clock` 순서는 따로 맞출 필요 없습니다 |
  | 4 | 분류 시작 순서 | **12/10은 동의, 그 뒤는 A 제안.** 12/10 통합에서는 E 제안대로 E `START` 먼저, 분류 팔 `START`(`/c_sort_goal_receiver/start_run`) 다음으로 각각 누릅니다. README 「통합 실행」 절의 시작 명령도 이 순서입니다. A 확인(2026-12-09, Gazebo, 통합 실행 파일): 이 순서로 둘 다 수락됐고 놓을 상자 표가 분류 팔에 도착했습니다. 처음 확인 때 E 설정은 강의실 판 `config` 사본이었습니다. A 확인(2026-12-09, Gazebo, 격리 실행, 시뮬 속도 실시간의 약 0.36배로 공식 측정 아님): 창고 판 `config_warehouse` 사본(포트만 바꿈)으로도 E가 창고 배치(`sort_warehouse_racks_v1`, 파레트 P1·P2, 보관 자리 없음)로 떴고, `amr_1` `ONLINE`, E `START` 수락 뒤 분류 팔 `START` 수락, 놓을 상자 표 도착, 교대 구역 `HZ_CELL_1` 잠금 허가까지 확인했습니다. 볼트 목표는 모두 `INVALID_TARGET`이었습니다(B-25). A 확인(2026-12-09, Gazebo, 통합 실행 파일, 대시보드): 분류 팔 `START`만 누르고 E `START`를 누르지 않으면 분류 실행은 시작되지만, 분류 팔의 교대 구역 요청이 `AGENT_OFF`로 거절되어 팔이 움직이지 않았고 화면에는 그 사유가 나오지 않았습니다. E `START`를 누른 뒤에는 구역이 허가됐습니다. **A 제안:** 운영자가 시작을 한 번만 눌러도 E와 분류 팔이 함께 시작되게 합니다(A 요청 E-11의 (나) E `START`가 `start_run`을 부름, 또는 화면의 시작 하나가 둘을 차례로 보냄). 어느 쪽으로 할지는 E·화면 담당이 정해 주십시오. 12/10 통합 뒤에 정해도 됩니다 |

  - **E 설정 폴더:** 통합 실행 파일의 `agent_config_dir` 기본값이 PR #385로 창고 판 `robot_ws/src/central_agent/config_warehouse`로 바뀌었습니다. 인자를 따로 줄 필요 없습니다. 강의실 판으로 띄우려면 `agent_config_dir:=robot_ws/src/central_agent/config`와 그에 맞는 월드를 줍니다.
  - **알려진 한계:** 지금은 볼트가 놓이지 않습니다. B 색 상자 관측 가운데가 밀려 놓는 점이 `INVALID_TARGET`으로 거부됩니다([A 협업 요청](A담당_협업_요청_초안.md) B-25). 그래서 상자가 차지 않아 E의 운반 order까지는 이 실행 파일로 아직 확인하지 못했습니다.
  - **A 인식 Python:** PR #383으로 A 인식용 Python을 저장소 `.venv` → `.venv-a` 순서로 찾고, 둘 다 없으면 시작 전에 멈춥니다.
- **근거:** `main` 2026-12-09(PR #385 병합 `c9b0092`). `scripts/c_stack.launch.py` 45~48·122행(A 인식 Python 고르기, PR #383), 156~164행(`--place-table`), 186~189행(`--logistics`·`--zone-lock-enabled`), 251~257행(`logistics`·`zone_lock`·`place_layout` 인자). `scripts/a_python_select.py` 5~7·16행(`.venv` → `.venv-a`, 없으면 멈춤). `scripts/integration_stack.launch.py` 21행(강의실 판 띄우기), 64·122행(`agent_config_dir` 기본 `config_warehouse`), 104행(`zone_lock`), 109행(`pallets`), 117~118행(창고 판 설정), 124행(`agent_restore`), 221~235행(C에 `logistics`·`zone_lock` 넘김, B 관측기), 245~249행(E `use_sim_time`·`restore`), 266~268·279~280행(노드 설정 사본, 연결부 실행), 294행 `_after_world`(월드 생성 서비스 확인 뒤 E·이동 로봇). `scripts/integration_setup.py` 100~125행(`amr_params_copy`). `robot_ws/src/eyetoarm_amr/config/amr_nodes_warehouse.yaml` 22~23행·51행. `robot_ws/src/central_agent/config_warehouse/agent.yaml` 26·36행, `slots.yaml` 37~38행. README 「통합 실행(분류 셀 + 이동 로봇 + 중앙 에이전트)」.
- **영향 담당:** A(통합 실행 파일·분류 팔·연결부, 12/10 실행), E(시작 순서, 한 번에 시작하는 방법), 화면 담당(한 번에 시작하는 방법), B(B-25 관측 가운데).
- **결정 시점:** 1~3번 확정(2026-12-09). 4번은 12/10 각각 누름까지 확정, 한 번에 시작하는 방법은 E·화면 담당이 정함(12/10 통합 뒤도 됨). E 설정 폴더 기본값은 PR #385로 창고 판이 됨(2026-12-09).
- **미결 영향:** 창고 판 `config_warehouse` 사본으로는 분류 시작·놓을 상자 표·교대 구역 잠금까지 확인했고(격리 실행, 공식 측정 아님), 볼트 놓기와 E 운반 order는 아직 확인하지 못했습니다. B-25가 풀리기 전에는 통합 실행에서 볼트가 놓이지 않아 상자 개수가 늘지 않습니다. 시작을 한 번에 하는 방법은 미결입니다.

### EA-12 LLM 조언 시연 장면: 선택지 ① 동의 여부와 시연 조건 (2026-12-10, A 요청 E-19 후속)

- **배경:** A 요청 E-19(계획 판단에 LLM 넣기) 질문 3 「시연에 넣을 장면」에 E가 측정한 결과를 회신했습니다([§9 E-19](#e-19-중앙-에이전트의-계획-판단에-llm-넣기) 3번). 요약하면 이렇습니다.
  - A 기준선 속도(볼트 1분 2개 = 30 s에 1개)에서는 LLM을 부르게 되는 판단(후보가 둘 이상, 첫 후보가 P0~P2가 아님)이 2시간 동안 **0회**였습니다. 분류가 2 s 간격 이하로 빠를 때만 생깁니다(시뮬레이션, 12/10 통합 기록이 아님).
  - 그래서 시연에서 LLM을 보이려면 **① 시험용 시나리오로 후보가 갈리게 만들거나, ② LLM이 의미 있는 판단 지점을 따로 설계**해야 합니다. ②는 설계가 더 필요해 12/14 전에는 어렵습니다. **E 제안은 ①입니다.**
  - E는 ①을 위한 시험용 시나리오 `S10`을 만들었습니다(`ros2 run central_agent run_scenarios S10 --llm ollama`, 가짜 분류 팔·가짜 이동 로봇, 분류 간격 0.5 s). 실제 실행기(ROS 노드·MQTT·가짜 상대)로 LLM 없이 통과(57.7 s), `--llm ollama`로도 통과(97.8 s)하고 LLM이 고른 배정 2건이 이유와 함께 사건 기록에 남았습니다(Ollama `qwen2.5:3b`, 로딩 뒤 0.5~1.2 s). Gazebo·실제 연결부와는 돌려 보지 못했습니다. ②를 나중에 더할 수 있게 장면을 `LLM_SCENES`로 모아 두었습니다.
- **확인할 내용:**
  1. **① 동의 여부:** 시연의 LLM 장면을 **가짜 분류 팔(`fake_bin_counts`)과 가짜 이동 로봇이 도는 시험용 시나리오**로 보이는 것에 동의하는지. 실제 분류 팔은 Gazebo에서 30 s에 1개 속도라 후보가 갈리지 않습니다. 실제 분류 팔·Gazebo로 보이고 싶다면, 분류 팔을 빠르게(2 s 간격 이하) 돌리는 시험용 설정이 있는지, 가능한지 알려 주세요(E는 판단하지 못함).
  2. **발표에서의 설명:** 「실제 속도에서는 규칙으로 충분했고, LLM은 후보가 갈릴 때만 개입한다」고 **측정 결과 그대로** 말하는 데 동의하는지. 시연이 실제 운영 효과를 보여 준다는 인상을 주지 않게 하려는 것입니다.
  3. **시연 PC:** Ollama(로컬 모델)를 시연 PC에서 돌릴 수 있는지(E가 쓴 PC는 RTX 3050, 메모리 15 GB에서 `qwen2.5:3b`가 로딩 뒤 0.5~1.2 s, 첫 로딩 약 10 s). 발표장 인터넷이 되는지(Claude API 보조에 필요, 안 되면 Ollama만 씀).
  4. **이동 로봇이 서 있는 시간:** 후보가 갈리면 그 로봇의 배정을 LLM 답이 올 때까지 **최대 3 s** 미룹니다(그 뒤엔 규칙 순위). 이동 로봇 연결부(A) 쪽 변경은 없고, 로봇이 후보가 갈릴 때마다 잠깐 서 있을 수 있다는 것에 문제가 없는지.
  5. **일정:** 12/14 시연본 고정 전에 E가 할 일(Claude API 실제 호출 확인, Gazebo·실제 연결부와 함께 확인)과, A가 할 일(위 1~4 회신, 시연 시나리오 순서에 S10 넣기)을 정합니다.
- **제안 기한:** 12/11(12/14 시연본 고정 전, 시험 시간이 필요).
- **미회신 영향:** E는 ①로 S10을 시연용으로 준비하고, LLM은 기본 꺼짐으로 둡니다. 시연에서 LLM을 켤지는 A 회신 뒤에 정합니다.
- **근거:** [E 중앙 에이전트 상세설계](E담당_중앙에이전트_상세설계.md) §6.4, A 요청 E-19, `robot_ws/src/central_agent/central_agent/tools/scenarios.py`(`S10`·`LLM_SCENES`), `tools/run_scenarios.py`(`--llm`), 협업 요청 §9 E-19 3번(측정 표).

**담당자 A 회신 (2026-12-10)**

- **판정:** ①·②·④ 동의, ③ 시연 PC의 Ollama·Claude API·발표장 인터넷 가능(A 결정 2026-12-10). ①에는 실제 Gazebo 이동 로봇과 함께 보이는 판을 E에게 확인 요청합니다. ⑤는 아래 할 일과 기준일로 답합니다.
- **구체안:**

  | # | E가 물은 것 | A 답 |
  |---|---|---|
  | 1 | LLM 장면을 시험용 시나리오(S10)로 보이는 것 | **동의.** 시연의 LLM 장면은 S10(가짜 분류 팔·가짜 이동 로봇)을 기본으로 확보합니다. 추가로 실제 Gazebo의 이동 로봇과 함께 보이는 판을 시도하고 싶습니다. 방법은 `fake_bin_counts`를 상자를 채우는 장치로 쓰는 것입니다. 실제 분류 팔(Gazebo)은 볼트 하나에 시뮬레이션 시간으로 약 7 s가 걸리고(A 확인, 12/10 Gazebo 회차), 2 s 이하로 빠르게 돌리는 시험용 설정은 없습니다. 이 판에 대해 아래 (가)·(나)를 E에게 묻습니다 |
  | 2 | 발표에서의 설명 | **동의.** 「실제 속도에서는 규칙으로 충분했고, LLM은 후보가 갈릴 때만 개입한다」고 측정 결과 그대로 설명합니다 |
  | 3 | 시연 PC의 Ollama, 발표장 인터넷 | 시연 PC에서 Ollama를 돌릴 수 있습니다. Claude API를 쓸 수 있고 발표장 인터넷도 됩니다(A 확인). 저장소가 공개이므로 API 키는 환경 변수로만 받고 저장소·설정 파일·기록에 남기지 않습니다 |
  | 4 | 이동 로봇이 최대 3 s 서 있는 것 | **동의.** 최대 3 s 미룸은 이동 로봇 연결부 쪽 변경 없이 받습니다 |
  | 5 | 12/14 고정 전 할 일 | A: ①~④ 회신(이 블록), 시연 시나리오 순서에 S10 넣기, EA-13 원인 조사(진행 중). E: Claude API 실제 호출 확인, ①의 (가)·(나) 답. 기준일은 12/14 시연본 고정입니다 |

  - **(가)** `fake_bin_counts`를 실제 분류 팔 대신 켜서 실제 이동 로봇·연결부와 함께 돌릴 수 있는지 알려 주십시오. 실제 분류 팔과 함께 켜면 개수와 C 실행 관리자 이름이 겹칩니다. 그래서 실제 분류 팔을 끄고 대신 쓰는 방식인지, 셀이나 부품 종류를 나누는 방식인지도 알려 주십시오.
  - **(나)** 그 경우 운반이 몇 번 끝나야 후보가 갈리는지, 실제 시간으로 몇 분 안에 갈리는지 알려 주십시오.
  - 이 판은 EA-13(첫 운반 실패)이 풀린 뒤에 가능합니다. 12/14 고정 전에 안 되면 S10만 씁니다.
- **근거:** A 결정 2026-12-10. `robot_ws/src/central_agent/central_agent/tools/fake_bin_counts.py`(진짜 C 실행 관리자와 같은 이름 `c_sort_goal_receiver`로 뜨며 둘을 함께 띄우지 않는다고 적혀 있음, `~/bin_count` 발행), `tools/scenarios.py`(`S10`). 볼트 하나 약 7 s는 A 확인(12/10 Gazebo 회차)입니다.
- **영향 담당:** A(시연 시나리오 순서, EA-13 원인 조사), E(Claude API 확인, (가)·(나) 답, API 키 다루기).
- **결정 시점:** ①~④ 확정(2026-12-10). 실제 Gazebo 이동 로봇 판을 쓸지는 (가)·(나) 답과 EA-13 결과를 보고 12/14 시연본 고정 전에 정합니다.
- **미결 영향:** (가)·(나)와 EA-13이 풀리지 않으면 LLM 장면은 S10만 씁니다. 상자를 채우는 장치와 실제 이동 로봇을 함께 돌려 본 적은 아직 없습니다.

### EA-13 통합 실행에서 첫 운반이 `NODE_UNREACHABLE`로 실패 (이동 로봇 연결부, 2026-12-10)

- **배경:** E가 12/10에 이 PC에서 통합 실행 파일을 돌려 분류 → 상자 참 → 교체 → 지시까지 진짜로 확인했습니다. E는 order `T1#1`을 정상으로 냈고 연결부가 받았으나(`state` `nodeStates CELL_1`·`SHIP_2`, `pick`·`drop` `WAITING`), 이동 로봇이 `CELL_1` 앞에서 `NODE_UNREACHABLE`로 실패했습니다. E는 실패를 `BLOCKED`(사용자 대기)로 처리했을 뿐 E 쪽 결함은 아닌 것으로 봅니다.
- **재현 방법(E가 이 PC 한 대에서 한 순서, 2026-12-10 12:30, `e/central-agent` `7e1d753` = `origin/main` `cfb667a` 병합):**
  1. `source /opt/ros/jazzy/setup.bash && source robot_ws/install/setup.bash && ros2 launch scripts/integration_stack.launch.py`(헤드리스, 브로커 `localhost:1883` 기존, A 인식은 `.venv-a`).
  2. Nav2 활성화(`Managed nodes are active`) 뒤 `ros2 run central_agent agent_cmd START`, `ros2 service call /c_sort_goal_receiver/start_run std_srvs/srv/Trigger`(`RUN_STARTED`).
  3. 첫 교체를 빨리 보려고 `agent_cmd SET_MAX_COUNT BOLT_A 3`, `SET_MAX_COUNT BOLT_B 3`(시험용).
  4. BOLT_B가 3/3이 되면 E가 `T1 MOVE_PALLET P1 CELL_1→SHIP_2`(order `T1#1`)를 냄. 이동 로봇이 길 그래프로 `CELL_1` 앞까지 가서 정밀 도착·방향 맞춤(spin 5.7°)까지 하고, 그 뒤 E가 `T1` `RUNNING`→`FAILED`(`NODE_UNREACHABLE`)를 받음(시뮬 148 s, 지시 65 s에서 83 s 뒤). 이어서 `T2`(`CELL_2`)도 시뮬 153 s에 같은 코드로 실패.
- **확인할 내용:**
  1. `T1#1`이 `NODE_UNREACHABLE`로 끝난 연결부 쪽 이유. 「정밀 도착」·spin 뒤에 무엇이 실패 조건이 됐는지.
  2. `T2#1`의 오류 글 「출발 위치 모름, AMCL이 CELL_1 직선 줄 위라 움직이지 않음(돌 수 없는 줄, 사람 확인)」: `T1` 실패 뒤 로봇이 `CELL_1` 줄 위에 서 있어 다음 order(`CELL_2`)를 못 낸다는 뜻으로 보이는데 맞는지. 맞다면 첫 실패 뒤 `RETRY`가 가능한 자리인지, 아니면 사람이 로봇을 옮겨야 하는지.
  3. 이 설정에서 한 번 운반(`pick`·`drop`)이 끝까지 되는 값(도킹 자리·정밀 도착 허용 오차 등)이 따로 있는지, 시뮬 속도(rtf 0.13~0.15)가 느린 PC라 시간 제한에 걸린 것인지.
- **근거(로그, 모두 이 PC):**
  - E 사건 기록: `logs/integration_20261210_123013/agent_events/central_agent-20261210-123017.jsonl`(`"task_id":"T1"`·`"T2"` 줄, `NODE_UNREACHABLE`).
  - 통합 실행 전체 로그: `logs/integration_20261210_123013/integration_stack.log`(`vda_connector-23` 줄, 「그래프 길 CELL_1」「정밀 도착 BT」「spin 각」 다음에 실패).
  - VDA `state`(12:3x에 받은 값): `vda5050/v3/eyetoarm/amr_1/state` `errors` = `NODE_UNREACHABLE`·`CRITICAL`, 설명 「주행 실패: 출발 위치 모름, AMCL (0.21, -2.89)이 CELL_1 직선 줄 위라 움직이지 않음(돌 수 없는 줄, 사람 확인)」, 참조 `nodeId CELL_2`(이건 `T2#1`의 오류이고 `T1#1`의 오류 글은 못 받음).
  - `logs/`는 Git에 안 올라가니 필요하면 E에게 알려 주세요(복사해 드립니다).
- **제안 기한:** 12/10 통합(같이 돌리는 자리) 전. 안 되면 통합 자리에서 같이 재현.
- **미회신 영향:** E는 한 번 운반(`pick`·`drop`)과 도중 `STOP`, 복구 `RETRY`를 달성으로 표시하지 못합니다.
- **근거:** E 결함 목록 EF-01([E 통합시험 결과](E담당_통합시험_결과.md) §2), 쌍 요청 EB-03(B).
- **영향 담당:** A(이동 로봇 연결부), B(주행·도킹), E(결과 확인).
- **결정 시점:** 12/10 통합.

**담당자 A 회신 (2026-12-11)**

- **결론:** 이 PC의 실패는 연결부(A)가 직선 주행 결과를 벽시계로 기다린 것이 원인입니다(A 확인). E 쪽 결함은 아닙니다. 같은 자리(`TP_CELL_1 → PRE_CELL_1` 셀 직선)에서 12-10 저녁 통합 실행에서는 다른 원인(충돌 감지 멈춤)으로도 실패했으므로 아래에 함께 적습니다.
- **확인할 내용 1 (A 확인):** 정밀 도착·방향 맞춤은 성공했습니다. 그 뒤 2.6 m 직선 주행 결과를 연결부가 **벽시계** 62 s만 기다리고 취소해 `NODE_UNREACHABLE`이 됐습니다. Nav2 쪽 시간 여유(52 s)는 시뮬 시간이라 시뮬이 느리면 연결부가 먼저 포기합니다.
  - 같은 PC의 다른 통합 실행(12-10 13:33, RTF 약 0.30)에서 같은 실패를 확인했습니다. 오류 글: 「주행 실패: edge TP_CELL_1→PRE_CELL_1 drive 실패, 셀 직선 구간: 다시 시도 안 함: drive_on_heading: drive_on_heading 2.600 m 결과 없음(62 s), 취소 요청」. 직선 동안 시뮬 시간은 17.8 s만 흘렀습니다(필요 26 s).
  - E 실행의 멈춘 자리(0.21, −2.89)는 직선 시작에서 0.86 m입니다. RTF 0.14에서 벽시계 62 s ≈ 시뮬 8.7 s × 0.10 m/s = 0.87 m와 맞아 같은 원인으로 봅니다(A 추정). E 통합 로그의 `vda_connector` 줄(「결과 없음(62 s)」)을 받으면 확정합니다.
- **두 번째 원인 (12-10 저녁 통합 실행, A 추정):** 같은 직선에서 `drive_on_heading`이 `COLLISION_AHEAD`(723)로 멈췄습니다. 회전 지점에서 `spin`이 약 10° 넘게 돌아 그 방향 그대로 곧게 가면서 벨트 쪽으로 0.165 m(= 0.917 m × sin 10.2°) 밀린 것으로 봅니다. B가 `spin` 넘침(감속 한도 불일치)을 고쳤고(B 요청서 §9.2 2026-12-10 줄), A는 곧게 가기 전에 방향을 다시 재어 2°를 넘으면 다시 돌거나 곧게 가지 않게 고치는 중입니다(BA-11).
- **확인할 내용 2 (A 확인):** E 해석이 맞습니다.
  - 직선 줄 위에서 실패하면 연결부가 그래프 위치를 「모름」으로 둡니다. 다음 order는 AMCL이 셀 직선 줄 위라는 이유로 움직이지 않습니다. 줄 안에서 돌지 않게 막아 둔 것입니다.
  - 이 자리에서는 `RETRY`(수동·자동)도 같은 이유로 바로 다시 실패합니다. 지금은 사람이 로봇을 줄 밖(통로나 `TP_CELL_1` 둘레)으로 옮긴 뒤 `RETRY`해야 합니다.
  - A가 줄 위 복구를 넣었습니다(A 결정 2026-12-11, 단위 시험 확인, Gazebo 미확인). 다음 시작 때 AMCL 위치가 줄 위이고 방향이 줄과 맞으며 멈춘 뒤 새 위치 추정이 있으면, 돌지 않고 회전 지점까지 곧게 후진한 뒤 이어 갑니다. 조건이 맞지 않으면 지금처럼 움직이지 않습니다.
- **확인할 내용 3 (A 확인):** 시간 제한에 걸린 것이 맞습니다.
  - 셀 줄 직선은 RTF 약 0.42 미만이면 언제나 실패했습니다. 도킹(120 s)·풀기(60 s)·navigate(300 s) 기다림도 벽시계라 RTF 0.13~0.15에서 걸릴 수 있었습니다(A 추정).
  - 한 번 운반이 끝까지 되는 값을 따로 맞춰 둔 것은 없습니다. 정밀 도착 허용 오차는 이번 실패와 관계없습니다.
- **A 조치:** 시뮬 실행이면 연결부와 들기 노드가 결과를 시뮬 시간으로 기다리게 고치는 중입니다(BA-10과 같은 건). 시뮬 시계가 벽시계 30 s 동안 전혀 흐르지 않을 때만 「시계 멈춤」으로 실패합니다. 단위·ROS 시험으로 확인했고, 같은 순서(`SET_MAX_COUNT 3`)로 Gazebo에서 다시 돌린 결과를 이 항목에 적겠습니다.
- **B-21과의 관계:** E 실행은 B-21(비용 지도 스캔 이름, AMCL 반 칸 보정) 전이었습니다. 원인은 연결부 기다림이라 B-21과 관계없습니다(A 확인).
- **영향 담당:** A(연결부 기다림, 방향 검사, 줄 위 복구), B(`spin` 넘침 고침).
- **미결 영향:** Gazebo 재현 전까지 E는 한 번 운반을 달성으로 표시하지 않습니다.

## 4. 담당자 B(인식·주행)에게 요청 (3건)

### EB-01 놓을 상자 표에 맞춘 색 상자 관측

- **배경:** 인식·주행 기능은 E가 지정한 자리 근처의 색 상자 위치를 관측해 「현재 놓을 상자 표」에 맞춰 냅니다(계획 §2.8.3 2번).
- **E 제안:** E가 내는 표의 각 항목 `(part_class → bin_id, pallet_id, slot_id, color)`과 `generation`을 받아, 관측 결과에 같은 `bin_id`·`generation`을 붙여 냅니다. 표가 바뀌면 옛 세대 관측은 버립니다.
- **확인할 내용:** 관측에 필요한 값이 표에 더 있는지(예: 자리 중심 좌표·찾는 범위는 지도·좌표 기능에서 받을지), 관측이 실패할 때 E가 알아야 하는지.
- **제안 기한:** 12/6.
- **미회신 영향:** E는 표 형식(EX-01)대로 내고, 관측 쪽 맞춤은 12/7~12/9 연동 때 합니다.
- **근거:** E 상세설계 §4.7, 계획 §2.8.3.

**담당자 B 회신 ([B 협업 요청 초안](B담당_협업_요청_초안.md) §9.0·§9.2, 2026-12-02, E가 옮겨 적음)**

- **판정:** 동의.
- **관측 방법:** 놓을 상자 표(`PlaceTable`)의 `slot_id` 근처에서 그 항목의 `color` 상자를 찾고, 결과에 같은 `bin_id`·`generation`(그 종류의 세대, `PlaceTableEntry` 값 그대로)을 붙여 냅니다(`b_color_bin_observer.py` `on_table`).
- **세대가 바뀔 때:** 표가 바뀌면 다음 영상부터 새 세대로 내고, 옛 세대 관측은 내지 않습니다.
- **E가 물은 것:**
  - 자리 중심 좌표·찾는 범위는 표에 더하지 않고 담당자 D 자리 목록에서 받습니다.
  - 상자를 못 찾으면 「못 찾음」으로 내서 E도 알 수 있게 합니다.
- **관측 필드:** D의 `BinObservation` 안에 종류별 세대를 넣는 것과 같습니다(§8 안건 22).

### EB-02 12/10 통합에서 색 상자 관측 노드를 띄우는 방법 (2026-12-09)

- **배경:** A 요청 E-12 2번과 같은 건의 E 쪽 확인입니다. 색 상자 관측기(`scripts/b_color_bin_observer.py`)는 E 표(`/central_agent/place_table`)를 받으면 그 항목의 자리만 찾고, 받지 못하면 세 색을 모두 찾습니다(A 요청 E-12 배경). 통합 launch(`c_stack.launch.py`)에는 E·B 노드가 들어 있지 않습니다.
- **확인할 내용:** 통합에서 관측기를 띄우는 명령(`--layout`에 창고 판 배치를 줄지, `--plane-z`), `ROS_DOMAIN_ID`, **E보다 먼저 띄워도 되는지**(E는 표를 1 s마다 다시 내므로 늦게 떠도 받을 수 있다고 봄, 확인 필요).
- **제안 기한:** 12/10 통합 시작 전.
- **미회신 영향:** E는 표를 내는 것까지만 하고, 관측기를 같이 띄우는 일은 B 명령을 받은 뒤 통합 실행 순서에 넣습니다.
- **근거:** A 요청 E-12, `scripts/b_color_bin_observer.py`, [E 통합 실행 명령](E담당_통합_실행_명령.md) §4.

### EB-03 통합 실행에서 이동 로봇이 `CELL_1`에서 막혀 첫 운반이 실패 (주행·도킹, 2026-12-10)

- **배경:** EA-13과 같은 건을 B(주행·도킹)에게도 올립니다. 이동 로봇이 길 그래프로 `CELL_1` 앞까지 가서 정밀 도착 BT(`b_nav_to_pose_precise.xml`)와 방향 맞춤까지 한 뒤 `NODE_UNREACHABLE`로 실패했습니다. 연결부(A)의 판정인지 주행·Nav2(B) 쪽인지 E는 가를 수 없습니다.
- **재현 방법(E가 이 PC 한 대에서 한 순서, 2026-12-10 12:30, `e/central-agent` `7e1d753` = `origin/main` `cfb667a` 병합):**
  1. `source /opt/ros/jazzy/setup.bash && source robot_ws/install/setup.bash && ros2 launch scripts/integration_stack.launch.py`(헤드리스, 브로커 `localhost:1883` 기존, A 인식은 `.venv-a`).
  2. Nav2 활성화(`Managed nodes are active`) 뒤 `ros2 run central_agent agent_cmd START`, `ros2 service call /c_sort_goal_receiver/start_run std_srvs/srv/Trigger`(`RUN_STARTED`).
  3. 첫 교체를 빨리 보려고 `agent_cmd SET_MAX_COUNT BOLT_A 3`, `SET_MAX_COUNT BOLT_B 3`(시험용).
  4. BOLT_B가 3/3이 되면 E가 `T1 MOVE_PALLET P1 CELL_1→SHIP_2`(order `T1#1`)를 냄. 이동 로봇이 길 그래프로 `CELL_1` 앞까지 가서 정밀 도착·방향 맞춤(spin 5.7°)까지 하고, 그 뒤 E가 `T1` `RUNNING`→`FAILED`(`NODE_UNREACHABLE`)를 받음(시뮬 148 s, 지시 65 s에서 83 s 뒤). 이어서 `T2`(`CELL_2`)도 시뮬 153 s에 같은 코드로 실패.
- **확인할 내용:**
  1. `CELL_1` 도킹 지점 위치·방향이 창고 판 도킹 목록(`candidate_docks.yaml`)과 맞는지, 로봇이 선 AMCL 위치 `(0.21, -2.89)`와 비교.
  2. 정밀 도착 뒤 도킹 서버(`docking_server`, `pallet_dock`)가 시작됐는지, 시작 전에 막혔는지. 로그: `logs/integration_20261210_123013/integration_stack.log`의 `amr_nav2`·`docking_server` 줄.
  3. 위치 모름 처리: 「그래프 위치 모름: AMCL (-2.98, 1.00) → 가까운 통로 node AISLE_L_F」로 시작한 로봇이 `CELL_1` 직선 줄 위에서 「돌 수 없는 줄」이 되는 조건.
- **근거(로그, 모두 이 PC):**
  - E 사건 기록: `logs/integration_20261210_123013/agent_events/central_agent-20261210-123017.jsonl`(`"task_id":"T1"`·`"T2"` 줄, `NODE_UNREACHABLE`).
  - 통합 실행 전체 로그: `logs/integration_20261210_123013/integration_stack.log`(`vda_connector-23` 줄, 「그래프 길 CELL_1」「정밀 도착 BT」「spin 각」 다음에 실패).
  - VDA `state`(12:3x에 받은 값): `vda5050/v3/eyetoarm/amr_1/state` `errors` = `NODE_UNREACHABLE`·`CRITICAL`, 설명 「주행 실패: 출발 위치 모름, AMCL (0.21, -2.89)이 CELL_1 직선 줄 위라 움직이지 않음(돌 수 없는 줄, 사람 확인)」, 참조 `nodeId CELL_2`(이건 `T2#1`의 오류이고 `T1#1`의 오류 글은 못 받음).
  - `logs/`는 Git에 안 올라가니 필요하면 E에게 알려 주세요(복사해 드립니다).
- **제안 기한:** 12/10 통합(같이 돌리는 자리) 전. 안 되면 통합 자리에서 같이 재현.
- **미회신 영향:** E는 한 번 운반과 `STOP`·복구 `RETRY`를 달성으로 표시하지 못합니다.
- **근거:** E 결함 목록 EF-01, 쌍 요청 EA-13(A).
- **영향 담당:** B(주행·도킹), A(이동 로봇 연결부), E.
- **결정 시점:** 12/10 통합.

## 5. 담당자 C(통신·화면)에게 요청 (8건)

### EC-01 물류 연동 시작·일시정지·정지와 자동 복구 스위치 명령

- **배경:** 물류 연동은 사용자 「시작」 한 번 승인 아래 E가 지시를 냅니다. 사용자는 언제든 멈추거나 끌 수 있습니다(계획 §2.1, §2.8 계약 미결 「물류 연동 시작·정지 명령과 상태」). [C GUI 상세설계](C담당_GUI_상세설계.md) 0.1에 따르면 대시보드는 **Windows PySide6 앱**이고, 연결 방식은 「브로커를 통한 메시지인지, 별도 API인지」로 열려 있습니다(C 설계 §3·§6.2).
- **E 제안 (0.2에서 바꿈: ROS 2 직접 호출 → MQTT 경유):** Windows 대시보드에는 ROS 2가 없으므로, 대시보드가 VDA `state`를 보려고 어차피 접속하는 **같은 MQTT 브로커**로 E와도 주고받습니다. E 노드가 MQTT ↔ ROS 사이를 잇고, ROS 쪽 정의(`AgentCommand.srv`·`AgentStatus.msg`)는 그대로 둡니다.

  | 토픽(제안, VDA 토픽과 따로) | 방향 | 내용 |
  |---|---|---|
  | `eyetoarm/agent/command` | 화면 → E | JSON `{request_id, command, task_id, flag, part_class, max_count, requester}`. `command`: `START`/`PAUSE`/`RESUME`/`STOP`/`SET_AUTO_RECOVERY`/`RETRY`/`CANCEL`/`SET_MAX_COUNT` |
  | `eyetoarm/agent/command_reply` | E → 화면 | JSON `{request_id, accepted, reason, mode, run_id}` |
  | `eyetoarm/agent/status` | E → 화면 | EC-03 상태(JSON, retained) |

  - **요청 ID와 중복 처리(C 설계 §6.2 「중복 요청 처리」):** 화면이 요청마다 새 `request_id`를 붙입니다. E는 최근 `request_id`를 기억해, 같은 ID가 다시 오면 **다시 실행하지 않고 같은 응답만 다시** 보냅니다(재접속 뒤 재전송에 안전).
  - **요청 접수와 실제 상태의 구분(C 설계 §5.4):** `command_reply.accepted`는 「받아들임」만 뜻합니다. 실제로 멈췄는지는 상태의 `mode`(`STOPPING` → `OFF`)로 봅니다. 「시작 요청 중」은 화면이 응답을 기다리는 동안의 화면 쪽 상태입니다.
  - QoS 1(제안). E 운전 상태는 `OFF` / `RUNNING` / `PAUSED` / `STOPPING`(E 상세설계 §4.1).
- **확인할 내용:** MQTT 경유에 동의하는지(TCP 서버 경유가 낫다면 그 이유), 토픽 이름, QoS, 명령·상태 이름.
- **제안 기한:** 12/2.
- **미회신 영향:** E는 실행 인자로 시작·정지하는 시험 모드로만 동작합니다.
- **근거:** E 상세설계 §3.1·§4.1, C GUI 상세설계 §3·§5.4·§6.2.

**담당자 C 회신 (2026-12-01)**

Windows 대시보드 ↔ 중앙 에이전트는 VDA 5050과 같은 MQTT 브로커를 사용해 JSON으로 통신하는 방식에 동의합니다. Windows에서 WSL 브로커의 MQTT 메시지를 수신하는 시험도 확인했습니다.

토픽은 `eyetoarm/agent/command`(대시보드 → E), `eyetoarm/agent/command_reply`(E → 대시보드), `eyetoarm/agent/status`(E → 대시보드)로 하고, 세 토픽 모두 QoS 1을 제안합니다. 상태만 retained로 발행하고, 명령과 응답에는 retain을 사용하지 않습니다.

대시보드는 새 조작마다 `request_id`를 발급하고, 같은 요청을 재전송할 때는 기존 ID를 사용하겠습니다. E에서 동일 ID가 다시 들어오면 동작을 한 번만 실행하고 기존 응답을 다시 보내 주세요.

`command_reply.accepted`는 명령이 접수됐다는 뜻으로 처리하겠습니다. 예를 들어 `STOP`이 접수되면 화면에 ‘정지 요청 중’을 표시하고, E 상태가 `OFF`로 확인되면 ‘정지됨’으로 바꾸겠습니다. 명령과 상태 이름은 E 제안대로 맞추고, 위 토픽·QoS·retain 규칙을 12/2 계약에서 확정하면 됩니다.

### EC-02 MQTT 토픽 앞부분·VDA 메시지 형식 초안 공유

- **배경:** 통신·화면 기능이 11/30~12/2에 VDA 5050 범위 확인, MQTT 중계 구성, 메시지 형식 초안을 맡았습니다(계획 §8). E는 `order`를 보내고 `state`를 받는 쪽입니다.
- **요청:** 토픽 구조 `interfaceName/majorVersion/manufacturer/serialNumber/topic`의 실제 값, 브로커 주소·포트, 메시지 형식 초안(파이썬 자료형이나 JSON 예시)을 E도 쓸 수 있게 공유해 주세요. E는 형식 검사를 같은 코드로 하고 싶습니다.
- **추가 요청 (0.2, C GUI 설계 §6.1 확인 뒤):**
  - **`instantActions`를 범위에 넣어 주세요.** C 설계는 「필요성이 합의되면 추가」로 두었는데, E는 충전을 멈출 때 `stopCharging`을 `instantActions`로 보내야 합니다(E 상세설계 §5.4·§6.3). 작업 취소(`cancelOrder`)도 쓸 수 있으면 좋습니다(선택).
  - **Windows에서 브로커 접속:** mosquitto 2.0은 기본 설정으로 같은 컴퓨터(localhost)의 접속만 받습니다. Windows 대시보드가 WSL 안의 브로커에 붙으려면 접속받는 주소(`listener`)와 인증 설정이 필요합니다. 설정 파일을 공유해 주시면 E도 같은 설정으로 시험합니다.
- **제안 기한:** 12/2.
- **미회신 영향:** E는 계획 §2.8.1 필수 필드 표대로 임시 형식을 만들고 12/3 이후 맞춥니다. `instantActions`가 없으면 충전은 `order`의 `stopCharging` action으로 대신합니다.
- **근거:** 계획 §2.8.1, C GUI 상세설계 §3·§6.1.

**담당자 C 회신 (2026-12-01)**

VDA 5050 3.0.0 기준 `order.json`과 `state.json` 예제를 작성했습니다. WSL의 Mosquitto에서 두 메시지를 발행했고, Windows에서 `127.0.0.1:1883`으로 접속해 두 메시지 모두 수신했습니다. 예제는 [order.json](../protocol/examples/vda5050/order.json)과 [state.json](../protocol/examples/vda5050/state.json)에서 확인할 수 있습니다.

예제의 `manufacturer`와 `serialNumber`는 시험용 값입니다. 실제 연동 토픽은 E 제안대로 `vda5050/v3/eyetoarm/amr_1/{order,state,instantActions}`를 사용하고, JSON 본문의 `manufacturer`는 `eyetoarm`, `serialNumber`는 `amr_1`로 맞추는 안을 제안합니다. 브로커의 실제 접속 주소와 `listener`·인증 설정은 A·E 실행 환경을 기준으로 확정하겠습니다.

충전 중단에 필요한 `stopCharging`은 `instantActions`에 포함하는 방향으로 제안합니다. `pick`·`drop`은 VDA 5050 3.0.0에 정의된 동작이므로 그 이름을 사용하고, 시뮬레이션에서 넘겨야 할 매개변수는 A의 이동 로봇 연결부와 맞추겠습니다. `cancelOrder` 사용 범위도 함께 정하겠습니다.

### EC-03 화면이 읽을 E 상태

- **배경:** 화면은 지도·로봇 위치(계획 §8), 「에이전트 복구 중」·「사용자 승인 대기」 표시(§2.8 계약 미결)를 맡습니다. 또 상자 개수는 C 발행(상자 단위)과 E 등록부(파레트 단위) 중 **한 곳만** 읽기로 했습니다(C 설계 §5.3도 같은 원칙).
- **E 제안:** E는 상태 하나(`eyetoarm/agent/status`, EC-01)로 운전 상태, 작업 목록(id·종류·상태·실패 원인·VDA `orderId`), 파레트 등록부(파레트·자리·상자별 개수·최대 개수·채움 정도), 교대 구역 잠금 보유자, 사용자 결정 대기 목록을 냅니다. **개수는 E 등록부를 읽는 것**을 제안합니다(파레트를 옮겨도 개수가 따라가므로).
- **C GUI 설계와 맞출 것 (0.2):**

  | C 설계 | E 제안 |
  |---|---|
  | 스냅샷·변경 이벤트·이벤트 순번·재접속 동기화(§6.2·§7) | 상태는 **매번 전체 스냅샷**(1 s마다 + 바뀔 때)이고 retained라 재접속 즉시 최신 값을 받습니다. 순번 `status_seq`를 붙여 늦게 온 옛 스냅샷은 버릴 수 있게 합니다. 변경 이벤트를 따로 두지 않습니다 |
  | 물류 연동 상태: 꺼짐·시작 요청 중·실행 중·정지 요청 중·정지됨·오류(§5.1) | E 상태는 `OFF`(꺼짐·정지됨)·`RUNNING`·**`PAUSED`(일시정지: 새 작업은 안 내고 진행 중 작업은 끝냄)**·`STOPPING`(정지 요청 중). C 목록에 **`PAUSED`가 없어** 더해 주세요. 「오류/확인 필요」는 `blocked_task_ids`·`arm_lock_waiting_user`가 있을 때로 판단 |
  | 복구 승인(§5.4) | **두 갈래입니다.** ① 분류 팔 잠금: 사용자 복구는 지금처럼 TCP 서버 → C 실행 관리자(`RECOVER`). E는 `arm_lock_waiting_user`·`arm_lock_cause`로 대기만 보여 줌. ② 이동 로봇 작업 실패·너트 교체 확인: E에 `RETRY`/`CANCEL`(`task_id`). 화면이 두 길을 나눠 보내야 합니다 |
  | 너트 파레트 교체 | E는 너트 빼기 작업을 `BLOCKED`(`NUT_SWAP_NEEDS_USER`)로 두고 알림을 냅니다. 사용자가 너트 공급을 멈춘 뒤 `RETRY`하면 진행합니다(E 상세설계 §5.3) |
  | 계획된 경로·다음 지점(§5.2) | 지금 E 상태에는 작업의 출발·도착 자리만 있습니다. 경로 node가 필요하면 VDA `order`의 node 목록을 화면이 직접 볼지, E가 상태에 넣을지 정해 주세요 |
  | 오래됨 판정(§5.1) | E는 사본·놓을 상자 표에 3 s를 씁니다(12/2 계약에서 확정). 같은 값을 제안 |

- **확인할 내용:** 화면에 필요한 항목 더하기·빼기, 발행 주기, 개수를 어느 쪽에서 읽을지, 위 표.
- **제안 기한:** 12/6.
- **미회신 영향:** E는 위 내용으로 발행하고 화면 연동은 12/7~12/9에 맞춥니다.
- **근거:** E 상세설계 §3.1·§4·§10, C GUI 상세설계 §5·§6.2·§7.

**담당자 C 회신 (2026-12-01)**

대시보드는 상자별 현재 개수와 최대 개수를 E의 파레트 등록부 상태에서 읽는 방향을 제안합니다. 화면 구현과 시험에 사용할 `eyetoarm/agent/status` 전체 스냅샷 예시를 공유해 주세요. `PAUSED`, 복구 승인 대기, 작업 실패가 각각 어떤 필드로 나타나는지 확인하고 싶습니다. 계획 경로와 다음 지점은 VDA `order`에서 읽을지, E 상태에 포함할지 함께 정하겠습니다.

**담당자 C 후속 회신 초안 (2026-12-02)**

정상 운영·일시정지·사용자 확인 대기 예제 3개를 확인했고 [GUI 상세설계 §5.5](C담당_GUI_상세설계.md)에 표시 기준을 정리했습니다. 전체 상태 스냅샷 1초 주기와 `status_seq`를 사용하는 임시안에 동의합니다.

`PAUSED` 상태에서는 상단에 일시정지를 표시하고, 진행 중인 각 작업은 E가 보고하는 상태를 그대로 보여주겠습니다. 실패 사유는 해당 작업에 표시하고 `blocked_task_ids`에 들어오면 사용자 확인 대기로 표시하겠습니다.

분류 팔의 사용자 복구는 기존 TCP의 `RECOVER`, 이동 로봇 작업의 재시도·취소는 E에 `task_id`를 전달하는 안에 동의합니다. 다음 목표 지점은 VDA `order`와 `state`를 대조하는 안으로 B와 협의 중입니다. Nav2 계획 경로의 전달 방식은 별도로 협의합니다.

### EC-04 대시보드 상자 최대 개수를 E에 전하는 방법

- **배경:** 계획 v2.5(A 결정 2026-12-01)로 상자 최대 개수(= 「꽉 참」)는 **대시보드(통신·화면 기능)에서 설정**하고 기본값은 10입니다(팀 회의 2026-12-01). 꽉 찼는지 판단해 파레트 교체를 시작하는 것은 E이므로 이 값이 E에 와야 하는데, 전달 경로는 「E·담당자 C가 정함」으로 남아 있습니다. 담당자 D는 상자 크기로 본 최대 개수 상한(대시보드 입력 상한)을 줍니다.
- **E 제안:** 대시보드가 E 명령(EC-01 `eyetoarm/agent/command`, ROS 쪽은 `AgentCommand`)의 `SET_MAX_COUNT`로 `part_class`(`BOLT_A`/`BOLT_B`/`NUT`)와 `max_count`를 보냅니다. 응답은 `accepted`·`reason`(상한을 넘으면 `OVER_LIMIT`). 지금 값과 개수는 E 상태 토픽 `AgentStatus`의 `BinInfo.max_count`·`count`로 화면에 돌려줍니다(EC-03). 메시지 초안: E 상세설계 §3.1.
- **질문 (회신 부탁드립니다):**

  | 질문 | E 제안 | 다르면 알려 주세요 |
  |---|---|---|
  | ① 전달 방법 | 시작·정지 명령(EC-01)과 같은 **MQTT 명령 토픽**(0.2에서 바꿈: 대시보드가 Windows 앱이라 ROS 2 직접 호출이 어려움) | TCP 서버를 거치는 쪽이 낫다면 그 방식. EC-01과 같은 길로 정하면 됨 |
  | ② 입력 단위 | **부품 종류별** 하나씩(볼트 A·볼트 B·너트). 파레트를 바꾸면 상자가 바뀌지만 같은 종류의 상자는 크기가 같으므로, 새로 들어오는 상자에도 같은 값을 씀 | 계획서 문구는 「상자별」입니다. 화면에서 상자(`bin_id`)마다 따로 받으려는 것이면 알려 주세요 |
  | ③ 지금 값 표시 | 화면은 E `AgentStatus`에서 설정값·개수를 읽음. 거절(`OVER_LIMIT`)은 응답의 `reason`으로 표시 | 화면이 설정값을 자기 쪽에 따로 들고 있으려는 것이면 어느 쪽 값이 기준인지 정해야 함 |
  | ④ 바꾸는 시점 | 실행 중에도 바꿀 수 있음. 새 값이 지금 개수보다 작거나 같으면 그 상자는 바로 `FULL`이 되어 교체를 시작함 | 실행 중 변경을 막으려면 알려 주세요 |

- **제안 기한:** 12/6(EC-01과 같은 길이면 12/2에 함께).
- **미회신 영향:** E는 기본값 10을 쓰고, 시험에서는 실행 인자·설정 파일로 값을 바꿉니다. 화면에서 바꾼 값은 E에 반영되지 않습니다.
- **근거:** 계획 v2.5 §2.8 「값 미결」 표 「상자 교체 기준」, §3 C·E 칸, E 상세설계 §3.1·§4.4, 메시지 초안 `AgentCommand.srv`·`BinInfo.msg`.

**담당자 C 회신 (2026-12-01)**

`SET_MAX_COUNT`는 시작·정지와 같은 MQTT 명령 토픽을 사용하는 방향에 동의합니다. 요청과 성공·상한 초과(`OVER_LIMIT`) 응답 JSON 예시를 공유해 주세요. 부품 종류별 설정과 실행 중 변경 허용 여부를 협의하고, 적용된 `max_count`가 상태 스냅샷에 반영되는 시점을 확인하고 싶습니다.

**담당자 C 후속 회신 초안 (2026-12-02)**

[명령 예제](../protocol/examples/agent_command/README.md)의 요청·성공·상한 초과 JSON을 확인했습니다. 볼트 A·볼트 B·너트의 최대 개수를 종류별로 설정하고 운전 중 변경을 허용하는 임시안에 동의합니다.

화면은 `request_id`로 응답을 연결하고 표시값은 E의 `AgentStatus`에서 갱신합니다. 상태가 명령 응답보다 먼저 도착해도 최신 스냅샷의 값을 표시합니다. `OVER_LIMIT`가 오면 거절 사유와 마지막으로 확인한 적용값을 보여줍니다.

E가 공유한 예제 기준으로 새 최대 개수가 현재 개수 이하이면 상자가 즉시 `FULL`이 되고, 운전 중에는 교체 판단에 들어갑니다. 새로 들어오는 같은 종류 상자에도 그 설정을 쓰는 것으로 이해했습니다. 화면에서 적용 전에 이를 안내할 수 있도록 실제 연동에서 두 경우와 상태 반영 시점을 함께 확인하고 싶습니다.

### EC-05 E 재시작·`run_id` 형식 변경 알림 (화면 동작 확인)

- **배경:** 2026-12-02 E 변경 중 화면 동작에 영향이 있는 것이 세 가지입니다. 메시지 필드·토픽(EC-01·EC-03)은 바뀌지 않았습니다. 근거 PR: [#272](https://github.com/didgustmd23/EyetoArm/pull/272)(이슈 #269), [#273](https://github.com/didgustmd23/EyetoArm/pull/273).
- **알림 내용:**

  | # | 바뀐 것 | 전 | 지금 | 화면에서 할 일(E 제안) |
  |---|---|---|---|---|
  | ① | E를 다시 켰을 때 운전 상태 | 꺼짐(`OFF`)에서 새로 시작 | 상태 파일에서 등록부·작업·세대를 복원하고, 꺼질 때 `RUNNING`이었어도 **`PAUSED`로 시작**(E 상세설계 §9) | 재접속 뒤 `mode` = `PAUSED`이면 사용자가 상태를 확인하고 `RESUME`을 보냄(예: 「재개」 버튼을 보여 줌 — 화면 설계는 C가 정함) |
  | ② | 대시보드에서 바꾼 최대 개수(EC-04 `SET_MAX_COUNT`) | E를 다시 켜면 시작값(10)으로 돌아감 | 재시작 뒤에도 **유지** | 재접속 때 상태 스냅샷의 `pallets[].bin.max_count`를 보고, 원하는 값과 다를 때만 다시 보냄 |
  | ③ | `run_id` 형식(EC-03 `AgentStatus.run_id`, 명령 응답 `run_id`) | `RUN-20261202-01`(같은 날 E를 다시 켜면 번호가 겹침) | **`RUN-20261202-140000`**(시작한 날짜·시각, E 컴퓨터 시계. 같은 초에 다시 시작하면 `-2`) | 같은지만 비교하고 안의 숫자는 해석하지 않음 |

  `status_seq`는 재시작 뒤에도 줄지 않습니다. 지금처럼 「받은 값보다 작거나 같으면 버림」 규칙을 그대로 쓰면 됩니다. 예시 JSON(`docs/protocol/examples/agent_status/`·`agent_command/`)도 새 `run_id` 형식으로 고쳤고, 설명은 [`agent_command/README.md`](../protocol/examples/agent_command/README.md) 「E 재시작」, [`agent_status/README.md`](../protocol/examples/agent_status/README.md) 「`run_id`」에 있습니다.

- **질문 (회신 부탁드립니다):**

  | 질문 | E 제안 | 다르면 알려 주세요 |
  |---|---|---|
  | ① 재시작 뒤 `PAUSED` | 화면이 `PAUSED`를 보여 주고 사용자가 `RESUME` | E가 저장 당시 운전 상태(`RUNNING`)로 바로 이어 가야 하면 알려 주세요(사람 확인 없이 다시 움직이는 것이라 E는 `PAUSED`를 제안) |
  | ② 최대 개수 유지 | E 상태가 기준. 화면은 표시만, 다를 때만 다시 보냄 | 화면이 켤 때마다 자기 설정값을 E에 다시 보내는 방식이면 알려 주세요(그래도 동작은 같음) |
  | ③ `run_id` | 문자열로 비교만 함 | 화면이나 기록이 `run_id`의 번호(`-01`)를 읽고 있었다면 알려 주세요 |

- **제안 기한:** 12/7(통신·화면 연동 전).
- **미회신 영향:** E는 위 동작대로 둡니다. 화면이 재시작 뒤 `RESUME`을 보내지 않으면 E는 `PAUSED`로 멈춰 있습니다(새 작업 없음, 진행 중 작업은 끝까지).
- **근거:** E 상세설계 §4.1(운전 상태)·§9(끊김·재시작), 이슈 #269, PR #272·#273, 메시지 `AgentStatus.msg`·`AgentCommand.srv`.

### EC-06 상태 `pallets[]` 모양 변경과 너트 「개수 0」 명령 `EMPTY_BIN` (2026-12-04)

- **배경:** 12/2 팀 회의에서 파레트 구성이 바뀌어(파레트 하나에 볼트 A·B 상자 둘, 너트는 운반 안 함, A 상세설계 §12.3) E 상태 스냅샷의 파레트 모양이 바뀌었습니다. 토픽·QoS·다른 필드는 그대로입니다.
- **알림 내용:**

  | # | 바뀐 것 | 전 | 지금 |
  |---|---|---|---|
  | ① | `pallets[]` | `part_class`, `bin`(하나) | `part_class` 없음, **`bins`(목록: 볼트 파레트 `BOLT_A`·`BOLT_B`, 너트 셀 `NUT`)**, 파레트 채움 `fill`(가장 찬 상자) 추가 |
  | ② | 자리 이름 | `CELL_BOLT_A` 등 | D `layout.yaml`: `CELL_1`·`CELL_2`(쓰는 파레트 `ACTIVE` + 대기 파레트 `STAGED`), `CELL_NUT`, `SHIP_1`·`SHIP_2`, `CHARGER_1`, `PARK`. E 임시 `STORE_1`·`STORE_2` |
  | ③ | 너트 교체 확인 | `BLOCKED` 작업(`NUT_SWAP_NEEDS_USER`) + `RETRY` | 작업 없음. 너트 셀 파레트 `PN`이 `FULL_WAITING`이면 사람이 비운 뒤 **`EMPTY_BIN`**(`part_class` = `NUT`) → 개수 0 |
  | ④ | 교대 구역 | `HZ_CELL` 하나 | `HZ_CELL_1`·`HZ_CELL_2` |

  예시 JSON 셋을 새 모양으로 다시 만들었고(`docs/protocol/examples/agent_status/`, README 「2026-12-04 바뀐 점」), `EMPTY_BIN` 예시와 설명은 `agent_command/`에 있습니다. 메시지 정의 `PalletInfo.msg`·`AgentCommand.srv`도 고쳤습니다.

- **질문 (회신 부탁드립니다):**

  | 질문 | E 제안 | 다르면 알려 주세요 |
  |---|---|---|
  | ① 상자 표시 | 파레트마다 `bins[]`의 `count`/`max_count`를 상자별로 보여 줌 | 화면이 파레트당 상자 하나를 전제로 만들어져 있으면 알려 주세요 |
  | ② `EMPTY_BIN` 이름·형식 | `command` = `EMPTY_BIN`, `part_class` = `NUT`(12/2 안건 #21 「임시안으로 진행」) | 다른 이름·형식(예: 버튼 이름에 맞춘 것)이 좋으면 알려 주세요 |
  | ③ 너트 꽉 참 알림 | 화면이 `CELL_NUT` 파레트의 `FULL_WAITING`을 「너트 상자 비우기」로 보여 줌 | E가 따로 알림 필드를 내야 하면 알려 주세요 |

- **제안 기한:** 12/7(통신·화면 연동 전).
- **화면 코드에서 바꿔야 할 곳(E가 확인, 2026-12-04):** `dashboard-client/src/eyetoarm/gui/logistics.py` 108~112행이 `pallet["bin"]`을 읽어 새 상태에서는 `KeyError: 'bin'`으로 멈춥니다. 같은 파일 `TASK_REASONS`의 `NUT_SWAP_NEEDS_USER`는 더 나오지 않습니다. `tests/test_logistics_display.py` 5개는 새 예시(`status_running.json`)를 읽어 같은 이유로 실패합니다(옛 예시로는 통과). E는 화면 코드를 고치지 않았습니다. `bins` 목록을 돌며 상자마다 한 줄씩 보여 주면 됩니다(예: `볼트 A · P2/sort_bin_bolt_a · 6 / 10`).
- **미회신 영향:** E는 위 모양대로 냅니다. 화면을 고치기 전까지는 물류 화면이 E 상태를 받으면 멈춥니다.
- **근거:** E 상세설계 0.3 §3.1·§4.4·§5.3, A 상세설계 §12.3, 12/2 안건 #21.

**담당자 C 회신 (2026-12-07)**

- `pallets[].bins[]`의 상자별 개수 표시와 `EMPTY_BIN`(`part_class: NUT`) 명령은 대시보드에 반영되어 있습니다. 고정 너트 상자가 있는 경우에만 버튼을 활성화하고, 사람이 비운 것을 확인하는 대화상자에서 승인한 뒤 명령을 보냅니다.
- `CELL_NUT` 파레트 상태가 `FULL_WAITING`이면 「너트 상자 비우기」 알림을 표시하도록 보완했습니다. 별도 알림 필드는 필요하지 않습니다.
- 확인: GUI 물류 표시·명령 단위시험 통과. 실제 Windows 화면과 E MQTT 연결은 EC-07 확인에 기록합니다.

### EC-07 12/7 화면 연동 확인 (2026-12-07)

- **배경:** 12/7 연동의 완료 기준은 「화면 버튼으로 S1이 시작·정지되고, S2의 사용자 승인이 화면에서 됨」입니다. E 쪽은 준비를 마쳤고, 화면은 Windows 앱이라 E가 이 컴퓨터(WSL)에서 직접 돌려 볼 수 없습니다.
- **E 쪽 확인 결과 (2026-12-07):**
  - `ros2 run central_agent agent_cmd`로 화면과 같은 JSON 명령을 보내 `START`(→ `RUNNING`, `run_id` 받음)·`PAUSE`·`RESUME`·`STOP`은 `accepted: true`, 없는 작업의 `RETRY`는 `UNKNOWN_TASK`로 거절되는 것을 확인했습니다. 상태 `status_seq`는 계속 올라갑니다.
  - 하네스 시나리오 11개(S1~S9·S2A·S7A) 모두 통과(`20261207-094119`). **일시정지 중에도 찬 상자는 표에서 내립니다**(S7A): 화면에서 `PAUSE`를 눌러도 분류 팔이 찬 상자에 계속 놓지 않습니다.
  - 코드를 읽어 본 것(실행은 못 함): `dashboard-client/src/eyetoarm/gui/agent_commands.py`가 명령 JSON을 만들고 `window.py`가 쓰며, `logistics.py`는 `pallets[].bins`를 읽도록 고쳐진 것으로 보입니다(EC-06 ①).
- **요청:** Windows 대시보드로 아래를 확인하고 결과(되는 것·안 되는 것)를 알려 주세요. E는 `ros2 launch central_agent standalone.launch.py`(E + 가짜 로봇 + 가짜 분류 팔)를 띄워 두고, 화면은 `--mqtt-status --mqtt-host 127.0.0.1`로 붙입니다.

  | # | 확인 | 기대 |
  |---|---|---|
  | ① | 상태 표시 | 파레트(상자별 개수)·로봇·구역·작업이 보이고 멈추지 않음 |
  | ② | `START` | 화면이 `RUNNING`으로 바뀌고 개수가 오르다 교체가 한 바퀴 돎(S1) |
  | ③ | `PAUSE`·`RESUME`·`STOP` | 일시정지 중 새 운반 없음(상자가 차면 표만 바뀜), `STOP` 뒤 `OFF` |
  | ④ | 붙이기 전 실패 → `RETRY` | 가짜 로봇을 `fail:=pick`으로 띄우면 화면에 사용자 대기(`ACTION_FAILED`)가 뜨고, 화면의 `RETRY`로 교체가 끝까지 감(S2) |
  | ⑤ | 재시작 | E를 껐다 켜면 화면이 `PAUSED`를 보여 주고 `RESUME`으로 이어 감(EC-05 ①) |

- **제안 기한:** 12/7(오늘, 12/8 A 연동 전).
- **미회신 영향:** E는 지금 모양대로 둡니다. 화면 쪽에서 안 되는 것이 나오면 12/8까지 E 쪽 원인과 화면 쪽 원인을 나눠 봅니다(`agent_cmd`는 E 단독 확인 수단).
- **근거:** E 작업계획 §5 12/7, E 상세설계 §4.1, EC-01·EC-03·EC-05·EC-06.

**담당자 C 확인 결과 (2026-12-07)**

- GUI 코드 검토 및 단위시험: `pallets[].bins[]` 표시, `EMPTY_BIN` 명령 빌드, 최신 상태가 없을 때 명령 잠금 동작을 확인했습니다. 물류 표시·명령 관련 12개 시험 통과.
- WSL 중앙 에이전트 가짜 로봇 시나리오: S1~S9·S2A·S7A **11/11 통과**. 결과: `outputs/central_agent/scenarios/20261207-154340/results.json`.
- Windows GUI 실연동 스모크 확인(가짜 AMR·가짜 분류 팔, 실물 로봇 미사용): ① 로봇·작업·상자 상태와 수량 표시 확인. 지도는 안내 문구 상태이고 구역 잠금 표시는 없어 ①은 부분 확인입니다. ② `START` 후 `RUNNING`, 상자 수량 변경 및 파레트 교체 흐름 확인. ③ `PAUSE`·`RESUME` 동작과 `STOP` 후 `OFF` 확인. ④ `fail:=pick`에서 `ACTION_FAILED`·재시도 버튼 표시, `RETRY` 접수 후 `T1#2` 성공 확인. ⑤ E 재시작 뒤 `PAUSED` 복원과 화면 `RESUME` 접수 확인.
- **미완료 항목 및 후속 확인:** 지도·구역 잠금 표시는 D 담당 지도 작업과 대시보드 연동이 완료된 뒤 C가 화면에서 재확인합니다. 해당 확인 전까지 EC-07은 부분 완료로 기록합니다.
- 범위: 위 연동은 로컬 MQTT의 E 시뮬레이션과 가짜 구성요소로 확인했습니다. 실물 로봇 검증은 하지 않았습니다. EC-06 `FULL_WAITING` 너트 상자 안내는 GUI 단위시험에서 확인했으며, 이 라이브 시나리오에서는 해당 상태의 MQTT 유입을 별도로 만들지 않았습니다.

### EC-08 12/10 통합 실행: 화면에서 E·분류 팔 시작 방법 (2026-12-09)

- **배경:** E `START`는 E 안의 모드만 `RUNNING`으로 바꾸고 C 실행 관리자 `~/start_run`을 부르지 않습니다(A 요청 E-11). 화면(C TCP 서버의 START)은 분류 팔 쪽만 시작합니다. 그래서 통합에서는 화면에서 E `START`와 분류 팔 `START`를 따로 눌러야 합니다.
- **확인할 내용:**
  1. 화면에서 두 `START`를 각각 누를 수 있는지(EC-01의 E 명령 버튼과 분류 팔 시작 버튼이 둘 다 있는지), E 먼저 누르는 순서가 화면 안내에서도 자연스러운지.
  2. 한쪽만 시작됐을 때 화면에 어떻게 보이는지(E는 `RUNNING`인데 분류가 안 도는 경우, 반대의 경우). 분류 팔이 E 표를 못 받으면 새 목표를 `PLACE_TABLE_TIMEOUT`으로 거절하므로, 이 이유가 화면에 보이면 원인을 알기 쉬움.
  3. C 실행 관리자를 `--logistics`·`--zone-lock-enabled`로 띄우는 것(EA-11 1번)과 `ROS_DOMAIN_ID`를 C 쪽에서 어떻게 맞추는지.
- **제안 기한:** 12/10 통합 시작 전.
- **미회신 영향:** E는 지금 모양대로 둡니다. 통합 날 운영자가 두 `START`를 각각 누르는 방식으로 진행하고, 화면에서 안 보이는 것은 `agent_cmd status --watch`로 E 쪽을 확인합니다.
- **근거:** A 요청 E-11, EC-01·EC-07, [E 통합 실행 명령](E담당_통합_실행_명령.md) §4.

## 6. 담당자 D(지도·좌표)에게 요청 (6건)

### ED-01 자리 목록과 예비(`STAGE`) 자리

- **배경:** E는 자리 단위로 파레트 위치를 관리하고 VDA node로 지시합니다. 파레트 교체 때 빈 파레트를 셀 옆에 미리 둘 자리가 있으면 분류가 멈추는 시간이 짧아집니다(E 상세설계 §5.3).
- **요청:** 창고 배치를 정할 때 아래 자리 목록을 설정 파일로 주세요: `slot_id`, 종류(`CELL`/`STAGE`/`STORE`/`DRAIN`/`CHARGER`/`PARK`), VDA `nodeId`, 지도 좌표, 교대 구역 안인지. 특히 분류 셀 옆에 볼트·너트 `STAGE` 자리를 둘 수 있는지 알려 주세요.
- **제안 기한:** 12/2(창고 배치 확정과 함께).
- **미회신 영향:** E는 `STAGE` 자리가 있다고 가정하고 구현하며, 없으면 교체 계획을 「빼고 → 가져오기」 순서로 바꿉니다.
- **근거:** E 상세설계 §4.5·§5.3, 계획 §8 D 칸 「창고 배치 확정」.

**담당자 D 답 ([D 상세설계](D담당_지도_좌표_상세설계.md) 0.1 §4.5·§4.6·§9.2, 2026-12-01, 정식 전달은 12/2 예정)**

- 자리 12개 이름은 E와 같습니다. 좌표·θ는 D §4.5 표(셀 볼트 A·B는 (0.90, −0.27)·(0.90, 0.25), 예비·대기 자리는 x 2.50 등).
- **`STAGE`는 둘 수 있음, 종류마다 하나씩 통로 건너편**(셀 바로 옆은 꽉 찬 파레트를 뺄 때 길을 막음). 교대 구역 밖입니다.
- 교대 구역은 v0에 `HZ_CELL` 하나(셀 세 자리와 도킹 경로 끝). 자리별로 나눌지는 12/8에 A·E·D가 정함.
- VDA `nodeId`는 자리 `slot_id` 그대로, 지점은 `PRE_*`·`AISLE_*`. 너트 셀은 너트 안 결정 전까지 `transport: false`.
- 파일은 `config/logistics/layout.yaml`(v0 12/2, v1 12/6).

### ED-02 상자 교체 기준값

- **배경:** 상자별 최대 개수와 「꽉 참」·「꽉 참에 가까움」은 지도·좌표 기능이 정합니다(계획 §2.8 값 미결 표).
- **E 제안:** 부품 종류별 `(max_count, full_at, near_full_at)`를 설정 파일 하나로. E는 파레트의 채움 정도를 그 파레트에서 **가장 찬 상자**로 봅니다(볼트 A·B가 한 파레트이므로).
- **확인할 내용:** 값, 「가장 찬 상자」 기준에 동의하는지.
- **제안 기한:** 12/6.
- **미회신 영향:** E는 시험용 임시값으로 구현합니다.
- **근거:** E 상세설계 §4.4.
- **참고:** 위 E 제안은 계획 2.4 시점의 안입니다. 2.5에서 최대 개수는 대시보드(담당자 C)로, 파레트는 상자 하나로 바뀌어 「가장 찬 상자」 기준은 필요 없어졌습니다(E 상세설계 §4.4도 고침).

**담당자 D 답 (D 상세설계 0.1 §8, 2026-12-01)**

- 「꽉 참에 가까움」은 개수 하나가 아니라 **종류별 앞당김 개수 `lead_count`**로 냅니다. E는 `near_full_count = max(1, max_count − lead_count)`로 계산합니다. 빈 파레트를 가져오는 가장 긴 시간 동안 들어올 개수로 계산합니다(§8.3).
- 최대 개수 상한 `max_count_cap`은 상자에 부품을 채워 보는 실측으로 냅니다(§8.4).
- 파일은 `config/logistics/bin_thresholds.yaml`(v0 12/6 그래프 어림, 12/8 실측).

### ED-03 지점 그래프의 거리

- **배경:** 배터리 규칙에서 작업을 맡기기 전에 예상 소모(경로 길이 × 주행 소모)를 어림합니다(E 상세설계 §6.3).
- **요청:** 지점·경로 그래프를 만들 때 edge마다 길이(m)를 넣어 주세요.
- **제안 기한:** 12/6.
- **미회신 영향:** E는 자리 좌표 사이 직선 거리로 어림합니다.
- **근거:** 계획 §8 D 칸 「지점·경로 그래프」.

**담당자 D 답 (D 상세설계 0.1 §6·§9.3, 2026-12-01)**

- `config/logistics/graph.yaml`의 edge마다 `length_m`과 출처 `length_source`(`STRAIGHT` → `NAV2_PLAN` → `DRIVEN`)를 넣습니다. 12/4 직선 길이, 12/6 Nav2 경로 길이, 12/8 주행 기록.
- edge마다 지나는 교대 구역 목록 `zones`가 붙고, 방향 그래프이며 회전은 통로 node에서만 합니다.

**E 회신 (2026-12-01) — D 상세설계 §14 「E에게 넘길 것」에 대한 답**

1. **이름·좌표: 모두 D 안을 따릅니다.** 구역 이름은 `HANDOVER` 대신 `HZ_CELL`, VDA `nodeId`는 `slot_id` 그대로·지점은 `PRE_*`·`AISLE_*`(E 설정의 `n_…` 소문자 이름은 버림), 자리 좌표·θ는 D §4.5 값(E 설정의 좌표는 배터리 어림용 임시값이었음). `layout.yaml`·`graph.yaml`이 나오면 E는 그 파일을 직접 읽고 자기 `slots.yaml`은 없앨 계획이므로, E 자리 표에 필요한 필드(`slot_id`·`kind`·`part_class`·`vda_node_id`·`zone_id`·`pose`·`transport`)가 모두 들어 있으면 됩니다. 충전소 반경 안 지점(`PRE_CHARGER_1`·`AISLE_S3`)은 대기 자리로 쓰지 않습니다(E는 할 일이 없을 때 `PARK`만 씀).
2. **`lead_count`: 모양에 동의합니다.** E는 `near_full_count = max(1, 최대 − lead_count(c))`로 계산합니다. 담당자 A 요청(E-05)으로 E 임시값도 이미 같은 식(`max(1, 최대 − 3)`)으로 바뀌었습니다. 대시보드에서 최대 개수를 바꿔도 `lead_count`는 그대로 두고 매번 다시 계산하며, `lead_count`가 `null`이면 임시값 3을 씁니다. `max_count_cap`은 대시보드 입력 검사와 E의 `SET_MAX_COUNT` 거절(`OVER_LIMIT`)에 씁니다.
3. **「오래됨」 시계: SIM_TIME 판정에 동의합니다.** `PlaceTable.publish_stamp_ns`는 E 노드의 SIM_TIME(`/clock`)입니다. 재발행 1 s·오래됨 3 s 값은 12/2 계약에서 A와 함께 확정합니다.
4. **세대 형식: E 메시지를 `int64`로 맞추자고 제안합니다.** `SortPart.place_table_generation`(A)이 `int64`이므로 E의 `PlaceTableEntry.generation`·`BinInfo.place_table_generation`을 `int64`로 바꾸면 D의 범위 검사(D §7.1 8번)가 필요 없습니다. 12/2 계약에서 A와 정합니다.
5. **충전 중 작업 끼워 넣기(D §8.3 `T_busy_max`): 끼워 넣는 쪽으로 바꾸겠습니다.** 「꽉 참」 운반(P1)이 기다리고 있고 배터리가 낮음 기준(30 %)보다 높으면 E가 충전을 멈추고(`stopCharging`) 운반을 맡깁니다(운반 뒤 예상 잔량이 위험 기준 15 % 위일 때만). 그래서 `T_busy_max`에는 충전 시간을 넣지 않고 운반 한 건의 가장 긴 시간이면 됩니다. 「꽉 참에 가까움」 단계의 미리 가져다 두기(P3)는 충전을 끊지 않습니다.
6. **질문 — 교대 구역 수(D §4.6):** 구역이 `HZ_CELL` 하나면 볼트 A 파레트를 바꾸는 동안 팔이 볼트 B에도 놓지 못해 계획 §2.8.2 「다른 종류는 분류 계속」이 깨집니다. E 코드는 자리마다 구역을 지정할 수 있게(`layout.yaml`의 `zone_id`) 고쳐 두겠습니다. v0부터 자리별 구역(`HZ_BOLT_A`·`HZ_BOLT_B`·`HZ_NUT`)으로 내고, 12/8 경로 확인에서 팔이 이웃 파레트 위를 지나면 하나로 합치는 순서는 어떨까요?
7. **질문 — 너트 N3(D §4.3):** 담당자 A가 N3을 고르면 E는 `transport: false`인 자리의 파레트를 옮기는 작업을 만들지 않습니다. 너트 상자가 「꽉 참」이 되면 화면 알림만 내고, 사람이 비운 뒤 화면에서 개수를 0으로 되돌리는 명령을 받습니다(이 명령은 E가 담당자 C와 추가로 정함). `layout.yaml`의 자리에 `transport` 값을 꼭 넣어 주세요.
8. **알림 — 잠금 우선 바꾸는 시점:** D §8.3 계산 예처럼 `lead_count`가 7이면 개수 3부터 「꽉 참에 가까움」이라, 지금 E 규칙(「꽉 참에 가까움」에서 잠금 우선 쪽을 이동 로봇으로)대로면 거의 내내 이동 로봇 우선이 됩니다. 미리 가져다 두기는 예비 자리(구역 밖) 작업이라 잠금이 필요 없으므로, E는 **우선 쪽 바꾸기를 「꽉 참」 또는 실제 구역 작업이 생길 때로 늦추겠습니다**(E 상세설계 §7 고칠 예정). D 계산의 `t_lock_wait`(팔이 한 건을 마치고 HOME으로 가는 시간)와 뜻이 같은지 확인 부탁드립니다.

**담당자 D 회신 (2026-12-02)**

(문서 반영, 외부 발송 아님. 위 「E 회신」 1~8에 대한 D 답이고, 자세한 것과 D가 E에게 묻는 것 DE-01~DE-04는 [D 협업 요청 초안 4~5주차 절](D담당_협업_요청_초안.md#45주차-물류-연동--지도좌표-협업-요청-2026-12-02)에 있습니다. §8 결론 칸은 고치지 않았습니다.)

**먼저 알림: 12/2 A 결정으로 자리 이름·구역 이름이 바뀝니다.** 셀 안 파레트는 앞자리 둘 P1 (0.19, −0.50)·P2 (0.19, 0.50)이고 파레트마다 볼트 A·B 상자 둘입니다(A 결정 2026-12-02). 너트는 운반하지 않습니다(N3, 12/1 팀 회의 결정)([A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §4.2·§4.2.1, §12.1 D12·D14). A 문서는 앞자리 파레트 둘을 「12/2 팀 회의 확정」으로 적었는데 이 문서 §8은 「12/2 회의 안 열림」이라, 어느 회의인지 D는 확인하지 못했습니다. §8 #7·#23 결론 칸을 A D14와 12/2 결정에 맞춰 주시기 바랍니다(DE-04). 그래서 D 상세설계 0.1의 셀 자리와 이름을 다음처럼 바꾸자고 제안합니다 [제안].

- 셀 자리는 자리별 이름 `CELL_1`(0.19, −0.50, θ +π/2)·`CELL_2`(0.19, 0.50, θ −π/2), 너트는 `CELL_NUT`(파레트 없음, `transport: false`).
- 없애는 이름: `CELL_BOLT_A`·`CELL_BOLT_B`·`STAGE_BOLT_A`·`STAGE_BOLT_B`·`STAGE_NUT`. 셀 밖 자리는 `STAGE_1` (0.19, −2.10)·`STAGE_2` (0.19, 2.10)·`DRAIN` (−0.55, −2.10)·`STORE_1`·`STORE_2` (−1.30·−0.55, 2.10)·`CHARGER_1` (−2.10, −0.55)·`PARK` (−2.10, 0.55)입니다. `STAGE`는 셀 자리마다 같은 통로 node에 하나씩 두어 `STAGE_n` → `CELL_n`이 각 1.60 m입니다(하나뿐이면 `STAGE_1` → `CELL_2`가 7.18 m). `DRAIN`은 남쪽 하나라 `CELL_2` → `DRAIN`이 6.44 m로 길어 앞당김 계산은 `CELL_2` 기준입니다. 예비 파레트 수는 E가 정해 주세요(DE-02). 값은 `config/logistics/layout.yaml` v0, 근거는 [D 상세설계](D담당_지도_좌표_상세설계.md) 0.2 §4.5 [제안, 측정 전]. 충전 반경 0.8 m 안 지점은 `PRE_CHARGER_1`(0.650 m)·`AISLE_W1`(0.800 m, 경계)입니다.
- **(같은 날 추가: 강의실로 바뀜)** 위 셀 밖 자리(`STAGE_*`·`DRAIN`·`STORE_*`, `CHARGER_1`·`PARK` (−2.10, ∓0.55))는 쓰지 않습니다. 사용자 결정으로 셀을 강의실 지도로 옮겨 자리는 `CELL_1`·`CELL_2`·`CELL_NUT`, 충전소 = 대기소 같은 자리 `CHARGER_1`·`PARK` world (−7.425, 5.50, −π/2), 출하장 `SHIP_1`·`SHIP_2`(kind `DRAIN`, world (−7.425, 0.80)·(−7.425, −0.35), `SHIP_2`는 `SHIP_1`을 지나서만 감)이고, `STAGE`·`STORE`는 미정(사용자 결정 대기)입니다. `map_id` `sort_classroom_v0`. 요청은 DE-05([D 협업 요청 초안 4~5주차 절 ⑤](D담당_협업_요청_초안.md#45주차-물류-연동--지도좌표-협업-요청-2026-12-02)).
- 구역은 `HZ_CELL_1`·`HZ_CELL_2`(너트 자리는 구역 없음). 위 회신 1의 `HZ_CELL`과 §8 #23의 `HZ_BOLT_A`·`HZ_BOLT_B`·`HZ_NUT`은 이 이름으로 바뀝니다.
- CELL 자리에 종류가 둘이라 자리의 `part_class` 대신 상자 목록(종류, 파레트 좌표 오프셋)을 둡니다(DE-01).

1. **이름·좌표:** 확인했습니다. 회신 1의 필드(`slot_id`·`kind`·`part_class`·`vda_node_id`·`zone_id`·`pose`·`transport`)는 모두 `layout.yaml`에 넣고, CELL 자리만 `part_class` 대신 상자 목록입니다. 이름은 위 알림대로 바뀝니다.
2. **`lead_count`:** 동의 확인. 다만 파레트에 상자가 둘이 되어 「꽉 참에 가까움」 계산이 어떻게 바뀌는지는 12/6 v0 때 다시 계산하며 지금은 미정입니다. 「파레트의 두 상자 가운데 하나가 차면 파레트째 교체」 규칙을 등록부가 어떻게 다루는지 먼저 여쭙니다(DE-02). 그때까지 `lead_count`는 `null`(E 임시값 3)입니다.
3. **「오래됨」 시계:** SIM_TIME 확정(§8 #4)으로 받습니다. 1 s·3 s는 임시값으로 씁니다.
4. **세대 형식:** `int64` 확정(§8 #6)으로 받습니다. D는 변환 없이 `SortPart.place_table_generation`에 넣습니다.
5. **충전 중 끼워 넣기:** 동의합니다(§8 #25). `T_busy_max`는 운반 한 건의 가장 긴 시간이고 충전 시간을 뺍니다.
6. **교대 구역 수:** 동의합니다(§8 #23). v0부터 자리별, 이름은 `HZ_CELL_1`·`HZ_CELL_2`, 12/8 경로 확인 뒤 합칠지 정합니다.
7. **너트 N3:** A 상세설계 §12.1 D14로 확정된 것으로 받습니다. `transport`는 모든 자리에 넣고 `CELL_NUT`만 false입니다(§8 #24 동의).
8. **잠금 우선 바꾸는 시점:** D §8.3의 `t_lock_wait`와 뜻이 같습니다. 이동 로봇이 구역 잠금을 요청한 때부터 받을 때까지, 곧 팔이 들고 있는 한 건을 마치고 HOME으로 가는 시간입니다(측정 전). `STAGE`가 구역 밖이면 미리 가져다 두기에는 잠금이 없어 앞당김 계산에서 0이므로, E가 우선 바꾸기를 늦춰도 이 항은 바뀌지 않습니다. 다만 12/2 결정으로 교체 중에도 팔은 다른 파레트에 계속 놓고 구역도 자리별이 되어, 교체 때의 잠금 대기가 분류를 멈추는지와 그 시간을 어디에 넣을지는 12/6에 다시 계산하며 지금은 미정입니다(DE-02와 함께).

### ED-04 D 질문(DE-01~05) 회신과 빈 파레트 보관 자리 요청 (2026-12-04)

E가 D `layout.yaml` v0을 직접 읽도록 코드를 바꾸면서 D의 질문([D 협업 요청 초안](D담당_협업_요청_초안.md) 4~5주차 절 DE-01~05)에 답합니다(문서 반영, E 상세설계 0.3).

**E 회신 (2026-12-04)**

1. **DE-01 이름 바꿈·상자 목록: 동의, 반영했습니다.** E는 `layout.yaml`의 `slots`(`slot_id`·`kind`·`vda_node_id`·`pose`·`zone_id`·`transport`·`bins`)와 `zones`를 직접 읽습니다. CELL 자리의 상자 목록은 E가 쓰지 않고(어느 상자가 어느 파레트에 있는지는 E 등록부), 옮기지 않는 자리(`CELL_NUT`)만 `bins`의 종류를 그 자리 종류로 씁니다. E 자리 표(`slots.yaml`)는 없애고, D 파일에 없는 것(임시 자리·자리 규칙·상자 모델·처음 파레트 배치)만 남겼습니다.
2. **DE-02 파레트째 교체 규칙:**
   - **교체 시작:** 쓰는 파레트의 상자 하나라도 `FULL`이 되는 판단 주기에 그 파레트를 표에서 내리고, 셀의 대기 파레트를 같은 주기에 올립니다(두 종류 세대 +1씩). 대기 파레트가 있으면 분류는 멈추지 않습니다.
   - **「꽉 참에 가까움」:** 상자별로 계산하고(`near_full_count`는 종류별), 파레트의 채움은 가장 찬 상자입니다. 셀에 대기 파레트를 늘 두므로 **E는 「꽉 참에 가까움」으로 작업을 만들지 않습니다**(미리 가져다 두기 없음). 빈 셀이 생기는 즉시(찬 파레트를 든 순간) 다음 대기 파레트를 채우러 갑니다. 그래서 `lead_count`의 뜻이 바뀝니다: 분류가 멈추지 않으려면 「쓰는 파레트가 차는 시간」 ≥ 「찬 파레트 빼기 + 빈 파레트 넣기」여야 하고, 아니면 다음 교체 때 `HOLD`가 생깁니다. 12/6 v0 계산은 이 조건으로 해 주세요(`lead_count`는 E가 쓰지 않아도 됨, 표시용 「꽉 참에 가까움」만 남음).
   - **덜 찬 상자의 개수:** 파레트와 함께 나가고, 출하장에서 비울 때 두 상자 모두 0으로 되돌립니다. C도 새 세대부터 0으로 셉니다(A D5).
   - **예비 파레트 수:** 셀 둘(쓰는 + 대기) + **빈 파레트 둘**(`STORE_1`·`STORE_2`). 출하장(`SHIP_1`·`SHIP_2`)은 처음에 비움. 빈 파레트는 출하장에서 비운 것을 먼저 쓰고(보관 자리를 거치지 않음), 셀이 다 차 있으면 보관 자리로 되돌립니다.
3. **DE-03 표의 `slot_id`: 맞습니다.** 볼트 A·B 항목은 쓰는 파레트가 놓인 자리 이름(`CELL_1` 또는 `CELL_2`)을 같이 가집니다. (`slot_id`, 종류)로 상자 기준 위치를 찾으면 됩니다.
4. **DE-04 §8 결론 칸: 고쳤습니다.** #7(N3)·#21·#23(자리별 구역)을 A 상세설계 §12.3(12/2 팀 회의)에 맞춰 「확정」으로 바꿨습니다(아래 §8).
5. **DE-05 자리 목록 바뀜:**
   - 출하장 `SHIP_1`·`SHIP_2`(`DRAIN`): 받습니다. **「`SHIP_2` 먼저 채우고 `SHIP_1` 먼저 비움」을 E 규칙으로 넣었습니다**: E 설정 `slot_rules`에 `SHIP_2: passes_through: [SHIP_1]` — `SHIP_1`이 비어 있을 때만 `SHIP_2`에 넣고 뺍니다. D 파일에 이런 규칙 칸을 두면 E가 그것을 읽겠습니다.
   - `PARK` = `CHARGER_1` 같은 좌표: 받습니다. E는 둘을 다른 자리로 다룹니다(node 이름이 다름). 대기(`GO_TO PARK`)는 도킹 없이 충전소 앞에서 기다리는 것(A #564)이라 E 회신 1의 「충전소 반경 안은 대기 자리로 안 씀」은 철회합니다.
   - `STAGE`·`STORE` 미정: 아래 요청.

**요청: 빈 파레트 보관 자리(`STORE`)**

- **배경:** v0에는 빈 파레트 자리가 없어, 첫 교체 뒤 빈 셀에 넣을 파레트를 가져올 곳이 출하장(비운 파레트)뿐입니다. 출하장 파레트를 비우는 데 걸리는 시간 동안 대기 파레트가 없어 볼트 분류가 멈춥니다.
- **E 임시안:** `STORE_1` world (−7.425, −1.50)·`STORE_2` (−7.425, −2.65)(출하 줄 `SHIP_2` 옆, 측정 안 함)를 E 설정에만 둡니다. A 연결부·B 도킹에 없어 실제 로봇은 갈 수 없습니다.
- **요청:** 빈 파레트 두 개를 둘 자리(이름·`pose`·접근점·`transport: true`, 구역 밖)를 `layout.yaml`에 넣어 주세요. 이름이 `STORE_1`·`STORE_2`면 E 설정의 임시 자리를 지우기만 하면 됩니다(같은 이름이 D 파일에 생기면 E가 설정 오류로 알려 줌).
- **제안 기한:** 12/6(`layout.yaml` v1).
- **미회신 영향:** 시뮬·가짜 로봇 시험은 E 임시 자리로 돌고, 실제 로봇 연동(12/8~)에서는 빈 셀을 출하장 파레트로만 채웁니다(그동안 `HOLD`가 생김).
- **근거:** E 상세설계 0.3 §4.5·§5.3, D 상세설계 §4.5·§12.


**E 후속 확인 (2026-12-07)**

- `config/logistics/layout.yaml`은 아직 v0이고 자리가 `CELL_1`·`CELL_2`·`CELL_NUT`·`CHARGER_1`·`PARK`·`SHIP_1`·`SHIP_2`뿐이라 `STORE_1`·`STORE_2`(빈 파레트 보관 자리)가 없습니다. 12/8 A와의 실제 연동에서 빈 셀을 채울 파레트가 출하장 것뿐이라, 그동안 볼트 분류가 `HOLD`로 멈출 수 있습니다.
- **질문:** `layout.yaml` v1(보관 자리 포함)이 나오는 날짜를 알려 주세요. 날짜가 12/8 이후면 E는 12/8~12/9 연동을 출하장 파레트만으로 돌립니다.

**D 회신 (2026-12-08, 문서 반영·외부 발송 아님, [D 협업 요청](D담당_협업_요청_초안.md) 「⑨ 받은 요청 답장 — 창고 판 기준으로 고침」)**

- ① DE-01·DE-03·DE-04 확인했습니다.
- ② **`STORE_1`·`STORE_2`:** 12/7에 운영 배치를 9 × 9 m 창고로 정했고, 랙 하부는 로봇이 못 들어가게 막았습니다(`01daea0`). 그래서 보관 자리는 랙 안이 아니라 **랙 뒤 통로(x −5.475 바깥) 바닥**에 둡니다. 출하장·충전소와 같은 통로라 새 회전 지점이 필요 없고, 팔 작업 반경·셀 길에서 멉니다. 좌표·접근점은 여유 계산 뒤 **창고 판 `layout.yaml` v1에 넣어 12/10(가안)**에 드립니다. 그때까지 12/8~12/9 연동을 출하장 파레트만으로 돌리는 데 동의합니다.
- ③ **DE-05 `SHIP_2: passes_through: [SHIP_1]`:** 창고 판에서는 `SHIP_1` (−6.175, −3.65)·`SHIP_2` (−5.175, −3.65)가 나란히 서고 접근점이 따로라 서로 지나가지 않습니다(`evaluation/logistics/map_coords/warehouse_slam_v1/nav2/candidate_graph.yaml`에 `passes_slots` 없음). 창고 판으로 옮길 때 `slots.yaml`의 이 규칙을 지워 주세요. 다른 까닭으로 순서를 남길지는 E가 정해 주세요.
- ④ **DE-02 교체 조건 어림:** D가 12/6에 낸 403 s·576 s는 강의실 거리 기준이라 쓰지 말아 주세요. 창고 그래프 길이로 다시 내서 알리겠습니다. `lead_count`는 `null`로 둡니다.
- ⑤ **세대 0(DE-07·DA-21 ②):** 첫 표의 세대가 0일 수 있는지, 1부터 내는지 확인 부탁드립니다(A 실행기 엄격 모드는 0을 「모름」으로 거절).
- ⑥ 12/8 통합시험에서 연결부 VDA state 간격이 1 s 대신 2.3~5.4 s로 늘어 `offline_grace_s` 5 s를 넘었고 T1이 `CONNECTION_LOST`로 막혔습니다([D 통합시험 결과](D담당_통합시험_결과.md) §6.3). 연결부(A)와 기준을 맞춰 주세요.

### ED-05 창고 판에서 `SHIP_2` 접근점이 `SHIP_1` 파레트와 겹치는지 확인 (2026-12-09)

- **배경:** A 요청 E-20(창고 판 배치 파일)에 E가 회신하면서 12/10에는 D 창고 후보 `candidate_layout.yaml`(`map_id: sort_warehouse_racks_v1`)을 그대로 읽기로 했습니다(§9 E-20). D 창고 후보 그래프(`candidate_graph.yaml`)에는 `SHIP_2`가 `SHIP_1`을 지나간다는 표시(`passes_slots`)가 없고, 파일 주석은 「`SHIP_2` 먼저 채우기 규칙 불필요 — E 확인 필요」입니다. 강의실 판 D layout v0에는 「`SHIP_2` 접근점은 `SHIP_1` 파레트와 0.02 m라 `SHIP_1`이 비어 있을 때만 `SHIP_2`에 들어갈 수 있음」이라는 규칙이 있었고, E는 이를 `slots.yaml`의 `SHIP_2: {passes_through: [SHIP_1]}`로 구현해 두었습니다.
- **질문:** 창고 판에서 `SHIP_2` 접근점이 `SHIP_1` 파레트와 겹치지 않는지 확인해 주세요. 겹치지 않는다고 확인되면 창고 판 설정에서 이 규칙을 뺍니다.
- **E의 지금 결정:** 12/10에는 규칙을 그대로 둡니다. 뺐을 때 부딪히는지 E가 검증할 수 없고, 규칙을 두면 `SHIP_2`에 넣고 빼는 순서가 보수적으로 잡힐 뿐이기 때문입니다.
- **함께 알립니다:**
  - 운영 `layout.yaml`을 창고 판으로 전환하면(D 권장안: 12/10 가안) E는 창고 판 설정 사본의 `layout_file` 한 줄만 바꿉니다.
  - 보관 자리(`STORE_1`·`STORE_2`)와 P3·P4 모델이 정해질 때까지 12/10 E는 보관 자리 없이 셀·출하장만 돕니다(A 요청 E-21, §9). 정해지면 알려 주세요.
- **제안 기한:** 12/10 통합 전.
- **미회신 영향:** E는 `SHIP_2` 규칙을 그대로 둡니다. 창고 판에서 규칙이 불필요해도 동작에는 문제가 없고, 순서가 보수적일 뿐입니다.
- **근거:** `evaluation/logistics/map_coords/warehouse_slam_v1/nav2/candidate_graph.yaml` 13행(`passes_slots` 없음), `robot_ws/src/central_agent/config/slots.yaml` 18~21행.

### ED-06 `test_d_client_day3.py` 30건이 전체 실행에서만 실패함 — 시험 격리 (2026-12-10)

- **현상:** `PYTHONPATH=src`로 `tests/unit` 전체를 돌리면(PySide6 설치, `QT_QPA_PLATFORM=offscreen`) `tests/unit/test_d_client_day3.py` 30건이 `AttributeError: module 'eyetoarm.tcp.protocol' has no attribute 'VERSION_12'`로 실패합니다(`StatusLink.__init__`, `dashboard-client/src/eyetoarm/gui/client.py` 205행). D 시험 파일(`tests/unit/test_d_*.py`)만 따로 돌리면 198건 모두 통과합니다.
- **E 확인:** 이 실패는 `main` 병합(`a34fd4d`)과 무관합니다. 병합 전 커밋 `a4f64d3`에서도 같은 30건이 실패합니다(전체 2594 통과·32 실패, 병합 후 2633 통과·30 실패. 나머지 2건은 병합 전에만 실패한 `test_ai_runner.py`·`test_b_layout_clearance.py`로 main 수정으로 풀림).
- **원인(E 추정):** `eyetoarm`이 `__init__.py` 없는 이름공간 패키지이고, `eyetoarm/tcp/protocol.py`가 두 곳에 있습니다.
  - `src/eyetoarm/tcp/protocol.py`: `VERSION = "1.1"`만 있음.
  - `dashboard-client/src/eyetoarm/tcp/protocol.py`: `VERSION_12 = "1.2"`(299행)도 있음.
  - D 시험은 파일 맨 위에서 `sys.path.insert(0, ".../dashboard-client/src")`를 하지만, 같은 프로세스에서 다른 시험이 `src/` 쪽 `eyetoarm.tcp.protocol`을 먼저 불러오면 `sys.modules`에 그쪽이 남아 D 시험이 그것을 받습니다. 어느 시험이 먼저 불러오는지까지는 E가 확인하지 못했습니다.
- **요청:** D 시험이 항상 `dashboard-client/src`의 모듈을 쓰도록 격리해 주세요. 방법은 D가 고르면 됩니다(예: `tests/unit/conftest.py`에서 경로·`sys.modules` 정리, 또는 D 시험을 `dashboard-client/tests`로 옮겨 따로 실행). 아래 둘 중 어느 쪽이든 괜찮습니다.
  1. 전체 실행(`PYTHONPATH=src python -m pytest tests/unit`)에서도 `test_d_*.py`가 통과하게 한다.
  2. 전체 실행에서 D 시험을 빼기로 하고 D 시험의 정식 실행 명령을 [D 통합시험 결과](D담당_통합시험_결과.md)에 적는다.
- **재현:** `QT_QPA_PLATFORM=offscreen PYTHONPATH=src python -m pytest tests/unit -q` → `test_d_client_day3.py` 30건 실패. `... -m pytest tests/unit/test_d_*.py -q` → 198건 통과.
- **제안 기한:** 12/10 통합 전(급하지 않으면 통합 뒤).
- **미회신 영향:** E 전체 시험에 기존 실패 30건이 계속 남아, 새 실패를 가려내기 어렵습니다. 동작에는 영향 없습니다.

## 7. 공통 (여러 담당) 요청 (2건)

### EX-01 현재 놓을 상자 표와 교대 구역 잠금 조회 형식

- **대상:** 담당자 A(분류 팔 실행·이동 로봇 연결부), 담당자 B(색 상자 관측), 담당자 D(놓는 목표 계산).
- **배경:** 두 형식 모두 E가 내고 여러 담당이 같은 것을 읽습니다(계획 §2.8 계약 미결 「현재 놓을 상자 표 형식·세대 번호」, 「교대 구역 잠금 조회」).
- **E 제안:**
  - **놓을 상자 표:** `generation`, `issued_at`, 부품 종류별 `(bin_id, pallet_id, slot_id, color)`. 활성 상자가 없는 종류는 비움. 바뀔 때 세대 +1, 바뀌지 않아도 1 s마다 같은 세대를 다시 냄. 3 s 넘게 못 받으면 받는 쪽은 「오래됨」으로 봄(분류 팔은 새 목표 받지 않음, 계획 §2.8 확정 원칙).
  - **교대 구역 잠금:** 요청 `(zone_id, requester: ARM|AMR, serial)` → 응답 `(granted, lease_id, lease_until)`; 반납 `(lease_id)`. 현재 보유자는 상태 토픽으로도 냄. 임대 시간이 지나도 E는 구역 밖임을 확인한 뒤에만 남에게 넘김.
- **확인할 내용:** 토픽·서비스 이름, 「오래됨」 3 s 동의, 임대 시간 값, 분류 팔이 「든 채 넘기지 않음」을 지키는 방법(잠금 반납 시점).
- **제안 기한:** 12/2.
- **미회신 영향:** 놓는 목표 계산(D)과 분류 팔 실행(A)이 1~3주차 고정 상자 좌표를 계속 쓰고, 교대 구역은 분류 팔 전용으로 남습니다(물류 연동을 켤 수 없음).
- **근거:** E 상세설계 §4.6·§4.7·§7, 계획 §2.8.2·§2.8.3.

**담당자 A 회신 (2026-12-01)**

(담당자 A 몫인 분류 팔 실행·이동 로봇 연결부만 답합니다.)

- **판정:** 수정 제안(A 결정 2026-12-01).
- **구체안:**
  - **놓을 상자 표 — 세대를 부품 종류별로:** `generation`을 표 하나에 하나가 아니라 종류별 항목마다 둡니다(종류별 `(bin_id, pallet_id, slot_id, color, generation)`). 한 종류의 상자(파레트)를 바꾸면 그 종류의 `generation`만 1 늘립니다. 이유: 파레트 하나에 상자 하나라(계획 2.5) 표 전체 세대 하나면 한 종류를 바꿀 때마다 다른 종류의 진행 중 목표도 버려집니다. 계획 2.5 §2.8.3도 종류별 세대로 고쳤습니다.
  - **분류 팔 쪽 사용:** `SortPart` 목표에 그 부품 종류의 세대(`place_table_generation`)를 더하고, C 실행기는 목표를 받을 때와 놓기 직전에 같은 종류의 세대와 비교해 다르면 놓지 않습니다. 활성 상자가 없는 종류는 새 목표를 받지 않습니다.
  - **교대 구역 잠금 — 분류 팔이 「든 채 넘기지 않음」을 지키는 방법:** 분류 팔은 실행 중 잠금을 매 건 요청하지 않고 임대를 갱신하며 쥡니다(기본이 분류 팔 우선이므로). E가 넘김을 원하면 상태 토픽에 넘김 요청을 내 주세요. 분류 팔은 들고 있는 한 건을 마치고 HOME(교대 구역 밖)으로 간 뒤 반납하고, 그동안 새 목표를 받지 않습니다. 다시 잠금을 받으면 새 목표를 받습니다. 이동 로봇 연결부는 node 단위로 요청·반납합니다.
- **근거:** 계획 2.5 §2.8.2·§2.8.3·「값 미결」 표 「상자를 파레트에 올리는 방식」, `SortPart.action`(지금 표 세대 없음), [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §9.6.
- **영향 담당:** E(표·잠금 발행), A(분류 팔·이동 로봇 연결부), D(`SortPart` 목표에 그 종류의 세대를 채움), B(관측에 종류별 세대를 붙임).
- **결정 시점:** 종류별 세대·잠금 쥐는 방식은 확정(12/1). **미결:** 토픽·서비스 이름, 넘김 요청 필드 이름, 1 s 재발행·3 s 「오래됨」(근거 값이 없음, 받는 쪽 기준이 재발행 주기의 몇 배인지만 맞추면 됨), 임대 시간 — 12/2 계약 때.
- **미결 영향:** 값이 정해지기 전에는 E 안의 1 s·3 s를 설정값으로 두고 구현할 수 있습니다.

### EX-02 VDA 5050 `actionType` 이름

- **대상:** 담당자 A(로봇 쪽 연결부), 담당자 C(메시지 형식).
- **배경:** 계획 §2.8 계약 미결 「VDA 5050 `actionType` 이름」.
- **E 제안:** 붙이기·들기 `pick`, 내리기·떼기 `drop`, 충전 `startCharging`/`stopCharging`. `pick`·`drop`은 VDA 2.x의 미리 정한 동작 이름이며, 3.0.0에서 같은 이름·매개변수인지 확인하지 못했습니다(계획 §2.8.1 「확인 못 함」). 3.0.0에서 다르면 3.0.0 이름을 따릅니다.
- **제안 기한:** 12/2.
- **미회신 영향:** E는 위 이름으로 구현하고 이름만 설정으로 바꿀 수 있게 둡니다.
- **근거:** E 상세설계 §5.4.

**담당자 A 회신 (2026-12-01)**

(담당자 A 몫인 로봇 쪽 연결부만 답합니다.)

- **판정:** 동의(확인 필요).
- **구체안:** `pick` = 붙이기 + 들기 판 올림, `drop` = 들기 판 내림 + 떼기, `startCharging`/`stopCharging`. 로봇 쪽 연결부는 이름 → 동작 대응을 설정 파일로 두어, 3.0.0 이름이 다르면 설정만 바꿉니다.
- **근거:** 계획 §2.8.1(「확인 못 함」: 3.0 미리 정한 동작 매개변수), [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §9.7.
- **영향 담당:** A(로봇 쪽 연결부), C(메시지 형식), E.
- **결정 시점:** 이름은 E 안대로 씁니다. **미결:** 3.0.0에서 `pick`·`drop`의 이름·매개변수가 같은지 확인(담당자 C의 VDA 범위 확인과 함께, 12/2).
- **미결 영향:** 이름이 다르게 확인되어도 설정 파일만 바꾸면 됩니다.

**담당자 C 회신 (2026-12-01)**

[VDA 5050 3.0.0 공식 명세 §6.2.3](https://github.com/VDA5050/VDA5050/blob/3.0.0/VDA5050_EN.md#623-predefined-actions)에서 `pick`·`drop`이 사전 정의된 동작임을 확인했습니다. 메시지의 `actionType`에는 이 이름을 사용하고, 시뮬레이션에서 전달할 매개변수는 A의 이동 로봇 연결부와 맞추겠습니다.

## 8. 12/2 계약 회의 안건

계획 §8 「계약 미결은 12/2까지」에 맞춰 회의에서 정할 항목입니다. 각 항목에 E 제안 값을 적었습니다. **회의에서 정해지지 않은 항목은 E 제안을 임시안으로 두고 진행**하며, 「결론」 칸에 「임시안으로 진행」이라고 적습니다. 결론이 나면 이 칸을 채우고 관련 요청(EA·EB·EC·ED·EX) 아래에도 옮깁니다.

**우선순위:** 7(너트 안), 16(화면 연결), 23(교대 구역 수)이 설계를 가장 크게 바꿉니다. 시간이 모자라면 이 셋부터 정합니다.

### 8.1 담당자 A(로봇 실행)와

| # | 정할 것 | E 제안 | 관련 요청 | 결론 |
|---|---|---|---|---|
| 1 | `get_run` 조회 주기 | 0.5 s | EA-01 | **임시안으로 진행**(12/2 회의 안 열림). 0.5 s(E 설정 `get_run_poll_period_s`) |
| 2 | 서비스·토픽 이름 | `~/recover_run`, `~/set_sort_plan`, `/c_sort_goal_receiver/bin_count`, E 쪽 `/central_agent/place_table`·`zone_lock`·`zone_lock_state` | EA-02·EA-03·EX-01 | **임시안으로 진행**(12/2 회의 안 열림). A 구현(#238)과 같은 `~/recover_run`·`~/set_sort_plan`·`~/bin_count`(= `/c_sort_goal_receiver/bin_count`), E 쪽 `/central_agent/place_table`·`zone_lock`·`zone_lock_state` |
| 3 | 거부 사유 이름, 넘김 요청 필드 이름 | `LOCK_CHANGED`·`AUTO_RECOVERY_NOT_ALLOWED`, `handover_requested` | EA-02·EX-01 | **임시안으로 진행**(12/2 회의 안 열림). `LOCK_CHANGED`·`AUTO_RECOVERY_NOT_ALLOWED`(A 구현·시험과 같음), `handover_requested` |
| 4 | 놓을 상자 표 재발행·「오래됨」, 기준 시계 | 1 s·3 s, SIM_TIME | EX-01, ED 회신 3 | **기준 시계는 확정**(SIM_TIME, D 답에 E 동의). 값은 **임시안으로 진행**(12/2 회의 안 열림). 재발행 1 s·오래됨 3 s |
| 5 | 교대 구역 잠금 임대 시간 | 20 s(임시, 분류 한 건 시간을 잰 뒤 고침) | EX-01 | **임시안으로 진행**(12/2 회의 안 열림). 20 s. 분류 한 건 시간을 잰 뒤 고침 |
| 6 | 세대 번호 형식 | E 메시지도 `int64`로 통일 | ED 회신 4 | **확정.** A는 `BinCount`·`SortPlanEntry`를 `int64`로 냄(#237·#238), E도 `PlaceTableEntry`·`BinInfo`를 `int64`로 바꿈(12/2) |
| 7 | **너트 안**(N1 벨트 높이 / N2 낮은 파레트 / N3 운반 안 함) | D 추천 N3을 12/6까지 기본값으로 | D 상세설계 §4.3, ED 회신 7 | **확정**(12/2 팀 회의, A 상세설계 §12.1 D14·§12.3, DE-04): N3(운반 안 함). E는 `transport: false` 자리의 운반 작업을 만들지 않고, 너트 상자가 차면 알림 + `EMPTY_BIN`(#21) — 코드 반영 2026-12-04 |
| 8 | 너트 `HOLD`일 때 벨트를 멈출지 | 멈추기 전까지는 사용자 확인 뒤 교체 | EA-02 | **임시안으로 진행**(12/2 회의 안 열림). 벨트는 멈추지 않고, 너트 교체는 사용자 확인 뒤(N3이면 운반 자체가 없음) |
| 9 | `BinCount` 보관 깊이(TRANSIENT_LOCAL), C 재시작 때 개수·`seq` 복원 확인 | 깊이 1, 복원 필수(복원하지 않으면 E가 개수를 옛 메시지로 버림) | EA-03, A 요청 E-08 | **복원은 확정**(A 회신 EA-03: C를 다시 켜도 개수·`seq`를 이어서 셈). 깊이는 **임시안으로 진행**(12/2 회의 안 열림). A 설계·코드의 「상자 수 이상」(기본 3). E 제안 1은 상자 셋이 한 토픽을 쓰므로 다른 상자의 마지막 값을 잃어 A 값을 따름 |
| 10 | 자동 복구 실행 전체 상한, 자동 복구 뒤 다시 시작하는 방법 | 3회, 다시 시작은 사용자 「시작」 | EA-05 | **잠금당 1회 표는 확정**(A 회신 EA-05). 실행 전체 상한·다시 시작은 **임시안으로 진행**(12/2 회의 안 열림). 3회, 다시 시작은 사용자 「시작」(설정값) |

### 8.2 담당자 A·C(VDA 5050·MQTT)와

| # | 정할 것 | E 제안 | 관련 요청 | 결론 |
|---|---|---|---|---|
| 11 | 토픽 앞부분 값(`manufacturer`, `serialNumber`), 브로커 주소·포트 | `vda5050/v3/eyetoarm/amr_1/…`, localhost:1883 | EC-02 | **토픽·본문 값 확정**(C 회신 EC-02): `vda5050/v3/eyetoarm/amr_1/…`, `manufacturer` = `eyetoarm`, `serialNumber` = `amr_1`. 브로커 주소는 **임시안으로 진행**(12/2 회의 안 열림). `localhost:1883` |
| 12 | VDA 3.0.0에서 `pick`·`drop` 이름 확인 | E 안 그대로, 다르면 설정만 바꿈 | EX-02 | **확정**(C 회신: VDA 5050 3.0.0 §6.2.3 사전 정의 동작, A 동의). 매개변수 `loadId`는 A 연결부와 맞춤(E 반영 #248) |
| 13 | `instantActions` 넣기 | 충전 멈춤(`stopCharging`)에 필요 | EC-02 | **확정**(C 회신 EC-02). `stopCharging`은 `instantActions` |
| 14 | Windows에서 WSL 브로커 접속(`listener`·인증) | 설정 파일 공유 | EC-02 | **임시안으로 진행**(12/2 회의 안 열림). C가 Windows → WSL `127.0.0.1:1883` 수신을 확인한 설정 그대로. `listener`·인증은 A·E 실행 환경에서 정해 설정 파일로 공유(C 회신) |
| 15 | VDA `state` 주기 | 1 s(12/6까지 정해도 됨) | EA-04 | **임시안으로 진행**(12/2 회의 안 열림). 1 s(12/6까지) |

### 8.3 담당자 C(통신·화면)와

| # | 정할 것 | E 제안 | 관련 요청 | 결론 |
|---|---|---|---|---|
| 16 | **화면 ↔ E 연결 방식** | MQTT 경유 JSON(`eyetoarm/agent/command`·`command_reply`·`status`) | EC-01 | **확정**(C 회신 EC-01): MQTT JSON, `eyetoarm/agent/command`·`command_reply`·`status`, QoS 1, `status`만 retained, 같은 `request_id`는 한 번만 실행 |
| 17 | 운전 상태에 `PAUSED` 추가, 상태 항목·주기 | 전체 스냅샷 1 s + `status_seq` | EC-03 | **임시안으로 진행**(12/2 회의 안 열림). 전체 스냅샷 1 s + `status_seq`, `PAUSED` 포함. 예시 #244, `PAUSED` 중 실패 설명 #253(C 확인 대기) |
| 18 | 상자 개수를 어디서 읽을지 | E 파레트 등록부(`AgentStatus`) | EC-03 | **확정**(C 회신 EC-03): E 파레트 등록부(`AgentStatus`)에서 읽음 |
| 19 | 최대 개수 입력 단위 | 부품 종류별 | EC-04 | **임시안으로 진행**(12/2 회의 안 열림). 부품 종류별, 실행 중 변경 허용. `SET_MAX_COUNT` 예시 #245(C 확인 대기) |
| 20 | 복구 두 갈래 | 분류 팔 = TCP 서버 → C 실행 관리자, 이동 로봇 = E `RETRY`/`CANCEL` | EC-03 | **임시안으로 진행**(12/2 회의 안 열림). E 제안대로(C 회신에 언급 없음) |
| 21 | **새 항목:** 너트를 사람이 비운 뒤 「개수 0」 명령 | N3이면 필요. `AgentCommand`에 명령 추가 | ED 회신 7 | **임시안으로 진행**. 명령 이름 `EMPTY_BIN`(`part_class` = `NUT`), 2026-12-04 E 코드·`AgentCommand.srv`에 넣음. 이름·형식은 C와 12/7 연동 전에 확인(EC-06) |

### 8.4 담당자 B(인식·주행)·D(지도·좌표)와

| # | 정할 것 | E 제안 | 관련 요청 | 결론 |
|---|---|---|---|---|
| 22 | 색 상자 관측 필드 | D의 `BinObservation` 안에 찬성, 종류별 세대 포함 | EB-01, D 상세설계 §7.3 | **확정.** D 안에 B 동의(12/2 회신, EB-01) |
| 23 | **교대 구역을 자리별로 나눌지** | v0부터 자리별(`HZ_BOLT_A`·`HZ_BOLT_B`·`HZ_NUT`) | ED 회신 6 | **확정**(12/2 팀 회의, A 상세설계 §12.3 ⓐ, DE-04): 셀 파레트 자리마다 `HZ_CELL_1`·`HZ_CELL_2`(D `layout.yaml` v0, A 연결부 설정과 같음). E 코드는 D 파일의 구역을 읽음(2026-12-04) |
| 24 | `layout.yaml`의 `transport` 표시, 설정 파일 위치 | `config/logistics/`, `transport` 필수 | ED 회신 1·7 | **임시안으로 진행**(12/2 회의 안 열림). `config/logistics/`, `transport` 필수 |
| 25 | 충전 중 작업 끼워 넣기 | 「꽉 참」 운반이 있고 배터리 30 % 초과면 충전을 멈추고 맡김 | ED 회신 5 | **임시안으로 진행**(12/2 회의 안 열림). E 결정대로(코드 반영 #253). D가 `T_busy_max`에서 충전 시간을 빼면 됨(D 확인 대기) |

## 9. 담당자 A 요청에 대한 E 회신

[A 협업 요청](A담당_협업_요청_초안.md) 0.57의 E-20·E-21(E 결정 2026-12-09, 초안)과 0.35·0.38·0.49·0.52·0.53·0.55·0.56의 E-01~E-11·E-13~E-19(2026-12-10, 초안)에 대한 E의 회신입니다. A 문서에는 E 회신 칸이 없어 이 문서에 둡니다.

### E-20 중앙 에이전트가 창고 판 배치 파일을 읽게 하기

**결론:** 창고 판 설정 폴더 사본으로 갑니다. 12/10에는 D `candidate_layout.yaml`을 그대로 읽습니다.

1. **방식:** `central_agent/config/`를 복사한 창고 판 설정 폴더를 하나 두고 `config_dir`로 고릅니다. 사본에서는 `slots.yaml`의 `layout_file`만 다르고 `agent_node` 코드는 고치지 않습니다(위 (가)).
   - (나) 경로 매개변수 추가는 하지 않습니다. 통합 전날 코드를 바꾸면 회귀 위험이 있습니다.
   - (다) D 운영 `layout.yaml` 전환(12/10 가안)은 기다리지 않습니다. 전환되면 사본의 `layout_file` 한 줄만 바꿉니다.
2. **파일:** E 설정 읽기가 `candidate_layout.yaml`(`map_id: sort_warehouse_racks_v1`)을 받는 것을 확인했습니다. 자리는 `CELL_1`·`CELL_2`·`CELL_NUT`·`CHARGER_1`·`PARK`·`SHIP_1`·`SHIP_2`, 구역은 `HZ_CELL_1`·`HZ_CELL_2`로 읽힙니다. **설정 폴더 사본을 만들어 확인했습니다(2026-12-09):** `robot_ws/src/central_agent/config_warehouse/`(`slots.yaml`만 다름)를 두고 `layout_file`을 저장소 기준 상대 경로로 읽는 것, 설치본(`install/.../config_warehouse`)에서 읽는 것을 확인했습니다. 시나리오 S1을 이 설정으로 돌려 통과했고(`--config-dir`·`--interval-s 2.0`, `20261209-180534`), 가짜 이동 로봇이 받은 order에 `STORE`는 없었습니다. 실행은 `ros2 run central_agent run_scenarios S1 --config-dir <설정 폴더> --interval-s 2.0`.
3. **`SHIP_2` 지나감 규칙:** 12/10에는 그대로 둡니다. D 그래프에 `passes_slots`가 없는 것은 「불필요하다」는 D의 추정이라, 뺐을 때 `SHIP_1` 파레트와 부딪히는지 E가 검증하지 못합니다. 규칙을 두면 `SHIP_2`에 넣고 빼는 순서가 보수적으로 잡힐 뿐입니다.
   - **D에게 질문:** [ED-05](#ed-05-창고-판에서-ship_2-접근점이-ship_1-파레트와-겹치는지-확인-2026-12-09)로 올렸습니다. 겹치지 않는다고 확인되면 규칙을 뺍니다.
4. **실행 명령(E-12 1번과 같은 건):** 제안은 `config_dir:=<창고 판 설정 폴더>`, `use_sim_time:=true`, `restore:=false`(첫날은 새로 시작)입니다. `restore`는 지금 기본이 켬이라 이전 상태 파일이 남아 있으면 `PAUSED`로 시작합니다. 실제 명령과 순서는 [E 통합 실행 명령](E담당_통합_실행_명령.md)에 정리했습니다(2026-12-09).

5. **D 문서와 맞춤(2026-12-09):** [D 협업 요청](D담당_협업_요청_초안.md) §⑩(0.14, 미발송 초안)의 「E에게」 글이 요청한 `slots.yaml`의 `temporary_slots`(`STORE_1`·`STORE_2`)·`initial_pallets`의 P3·P4 정리는 `config_warehouse`에 반영했습니다. `SHIP_2` `passes_through`는 D 글에 「창고 판 후보에는 규칙이 없다」고만 있어 확인 전까지 두었고, 겹치지 않는다는 확인은 [ED-05](#ed-05-창고-판에서-ship_2-접근점이-ship_1-파레트와-겹치는지-확인-2026-12-09)에서 기다립니다.

### E-21 창고 판에서 보관 자리(`STORE_1`·`STORE_2`)로 가는 운반

**결론:** 가능합니다. A 제안(12/10 첫날은 첫 번째 교체까지)을 받습니다. 판단 규칙 시험에서는 두 번째 교체까지 돌았습니다.

1. **지금 코드의 문제(확인함):** 기본 설정(보관 자리 있음)으로 첫 교체를 돌리면 이동이 `P1 CELL_1→SHIP_2`, `P3 STORE_1→CELL_1`, `P1 SHIP_2→STORE_1` 순으로 만들어집니다. 보관 자리가 든 order가 나가므로 A 연결부가 `NO_ROUTE_TO_TARGET`으로 거부합니다.
2. **끄는 방법:** 창고 판 설정 폴더 사본의 `slots.yaml`에서 `temporary_slots`를 비우고 `initial_pallets`에서 P3·P4를 뺍니다. E 코드는 고치지 않습니다. 보관 자리 종류의 자리가 없으면 판단 규칙이 그 운반을 만들지 않습니다.
3. **시험 결과(E 판단 규칙 + 가짜 로봇·가짜 분류 팔, D 창고 후보 배치, 위 설정):**
   - P1이 차면 `P1 CELL_1→SHIP_2`, 이어서 `P1 SHIP_2→CELL_1`로 갑니다. 비운 파레트가 보관 자리 대신 같은 셀로 돌아옵니다.
   - P2가 차면 같은 방식(`P2 CELL_2→SHIP_2`, `P2 SHIP_2→CELL_2`)으로 돕니다. 열린 작업이 남지 않았고 보관 자리로 가는 order는 없었습니다.
4. **화면:** 새 알림은 없습니다. 파레트가 셀과 출하장을 도는 것으로 보입니다.
5. **한계:** 위 시험과 S1은 E의 판단 규칙·가짜 로봇 기준이고 실제 A 연결부·Gazebo로는 돌리지 않았습니다. 파레트가 둘뿐이라 가짜 분류 팔이 0.5 s마다 세면(S1 기본) 비운 파레트가 돌아오기 전에 다음 파레트가 차 하네스 판정이 안 맞습니다(계속 돌고 막히지는 않음, 120 s 동안 운반 20건 성공·실패 0). 그래서 `--interval-s 2.0`으로 돌렸습니다. 비운 파레트를 같은 셀로 되돌리는 동작이 실제 월드에서 맞는지(출하장에서 비우는 동작, `pick`·`drop`)는 A 쪽 확인이 필요합니다.
6. **12/10 이후:** 보관 자리가 정해지면(D `layout.yaml` v1, 12/10 가안) E 설정에 `STORE`를 다시 넣고 P3·P4 모델도 함께 정합니다.

### E-14 E를 다시 켜면 운전 모드가 일시 정지로 되살아남

**결론:** 12/10에도 지금 규칙을 그대로 씁니다. E를 다시 켜면 `PAUSED`로 시작하고, 사람이 화면에서 `RESUME`을 누릅니다. 코드는 바꾸지 않습니다.

1. **이유:** 꺼졌다 켜진 사이에 분류 팔·이동 로봇 상태가 바뀌었을 수 있어, 자동으로 `RUNNING`에 돌아가면 보지 못한 상태에서 새 작업을 보낼 수 있습니다. 규칙은 `persistence.py` 93행에 있고 E 결정(2026-12-02)과 같습니다.
2. **누가 누르나:** 12/10 통합에서 E를 운영하는 사람(E)이 누릅니다. 재시작한 사람이 곧 `RESUME`을 누르게 둡니다.
3. **A 시험(2026-12-08) 해석:** 마지막 `HOLD`는 이 규칙대로 나온 것입니다. `PAUSED`에서는 새 작업을 만들지 않고(`planner.py` 183행), 쓸 상자가 없으면 `HOLD`를 냅니다(같은 파일 335행).
4. **C에게 확인할 것:** 화면에 「재시작 뒤 일시 정지, `RESUME` 필요」가 보이는지는 E가 확인하지 못했습니다. 상태에 `mode: PAUSED`는 실리지만 재시작 때문이라는 표시는 없습니다. 12/10 첫 시험에서 화면을 보고 확인합니다.
5. **12/10 첫날:** [E 통합 실행 명령](E담당_통합_실행_명령.md)대로 `restore:=false`로 새로 시작하므로 이 절차를 거치지 않습니다. 시험 중 E를 다시 켤 때만 해당합니다.

### E-15 분류 팔 잠금 복구 뒤 분류가 다시 시작되지 않음

**결론:** E는 `~/start_run`을 부르지 않습니다. 잠금이 풀린 뒤 분류 재시작은 처음 시작과 같이 사람이 C 화면에서 합니다. E-11과 같은 답입니다.

1. **이유:** E가 시작까지 맡으면 E가 분류 팔 실행의 주인이 됩니다. 계획 §2.1은 분류 팔 상태의 주인을 C 실행 관리자로 두고, E는 잠금 복구 승인과 분류 계획 변경만 맡습니다. 12/10 하루 전에 이 경계를 옮기지 않습니다.
2. **12/10 순서:** 잠금이 풀리면(E 자동 복구 또는 사람 복구) 운영자가 C 화면에서 분류 시작을 다시 누릅니다. 비상 정지 뒤에는 A 시험처럼 복구가 먼저이고 그 뒤에 시작입니다. 복구 전에 시작하면 `A_B_DISCARD_REQUIRED`로 거절됩니다.
3. **E가 볼 수 있는 것:** 자동 복구가 성공하면 E 기록에 남기고, 상태에는 잠금이 풀린 것만 실립니다. 「이제 분류를 다시 시작하세요」 알림은 지금 없습니다.
4. **12/10 이후 검토:** 자동 복구 성공 뒤에 한해 E가 `~/start_run`을 부르는 안은 A·C와 정한 뒤에 합니다. 이때 복구 뒤 이미 켜져 있을 때의 처리와 `STOP` 맞춤도 같이 정해야 합니다.

### E-16 E에 분류 팔 사람 복구 명령이 없음

**결론:** 12/10에는 E 명령을 늘리지 않습니다. 사람 복구(`initiator USER`)는 C 쪽에서 `~/recover_run`을 직접 부릅니다.

1. **이유:** E 명령 9개에 복구를 넣으려면 `core.py` 명령 목록·화면 명령 형식·C 화면이 함께 바뀌어야 해서 통합 하루 전에 맞추기 어렵습니다. A 시험(2026-12-08)도 C `~/recover_run`을 직접 불러 풀었습니다.
2. **E 쪽 동작:** 사람 복구로 잠금이 풀리면 E는 상태 조회(`get_run`)로 잠금이 풀린 것을 읽고 「사람 대기」(`arm_lock_waiting_user`)를 지웁니다.
3. **C에게 확인할 것:** 운영자가 어느 화면·명령으로 `~/recover_run`을 누르는지는 E가 모릅니다. C 화면에 이미 있는지, 없으면 12/10에 터미널 명령으로 하는지 알려 주세요.
4. **12/10 이후:** 화면에서 E에 보내는 `RECOVER_ARM` 같은 명령을 두는 안(E가 `initiator USER`로 부름)은 C와 형식을 정한 뒤에 합니다.

### E-17 너트 상자가 꽉 차도 운반 작업이 생기지 않음

**결론:** 의도한 동작입니다. 12/10에도 그대로 둡니다. 너트 상자는 운반하지 않고, 사람이 비운 뒤 화면에서 「개수 0」(`EMPTY_BIN`)을 보냅니다.

1. **이유:** 너트 자리는 이동 로봇이 옮기는 자리가 아닙니다(`planner.py` 261·275행). 꽉 차면 표에서 내리고 알림(「너트 상자가 꽉 참…」)을 냅니다.
2. **비우기 전 들어오는 개수:** `NOT_ACTIVE`로 버려지는 것(`registry.py` 160행)도 지금 규칙대로입니다. 12/10 시험 시간에는 너트 상자가 차지 않을 것으로 보고 이대로 둡니다.
3. **알려진 한계:** 비우기 전에 들어온 너트는 세지 않아 실제 상자 안 개수와 어긋날 수 있습니다. 비울 때 `EMPTY_BIN`이 0부터 다시 셉니다.
4. **선택:** 비우기 전 너트 분류를 `HOLD`로 멈추는 방법은 A 분류 계획(`SET_SORT_PLAN`)에 너트 항목을 넣어야 해서 12/10에는 하지 않습니다. 필요하면 12/10 이후에 정합니다.

### E-18 운반을 마친 로봇에게 대기·충전 지시가 나오지 않음

**결론:** 12/10에는 지금 설계 그대로입니다. 운반을 마친 로봇은 출하장에 선 채로 다음 운반을 기다립니다. 코드는 바꾸지 않습니다.

1. **이유:** `PARK` 지시는 로봇이 교대 구역 node에 있을 때만 나옵니다(`planner.py` 393~402행). 출하장은 교대 구역이 아니어서 A가 본 120 s 대기는 규칙대로입니다. 충전 지시는 배터리가 낮을 때만 나옵니다.
2. **12/10 영향:** 이동 로봇이 한 대이고 다음 운반이 곧 생기므로, 출하장에 서 있어도 다른 작업을 막지 않는다고 봅니다. 출하장 접근점이 `SHIP_2` 확인(ED-05) 전이라는 점은 별개입니다.
3. **12/10 이후 검토:** 할 일이 없으면 교대 구역 밖에서도 `PARK`로 보내려면 `_park_tasks`의 교대 구역 조건을 바꾸면 됩니다. 다만 그러면 출하장을 비우는 것이 다른 로봇의 접근이나 충전 자리 순서에 주는 영향을 같이 봐야 해서 A·D와 정한 뒤에 합니다.

### E-11 12-10 통합에서 분류 시작을 누가 하는지

**결론:** (가) 운영자가 화면에서 **E `START` 먼저, 그다음 분류 팔 `START`**를 각각 누릅니다. E는 C `~/start_run`을 부르지 않습니다. EA-11 4번에 대한 A 회신(2026-12-09)과 같은 내용입니다.

1. **방식:** E `START`는 E 안의 운전 모드만 `RUNNING`으로 바꾸고 `run_id`를 새로 냅니다(`core.py` 136~139행). 분류 팔 시작은 C 실행 관리자 `~/start_run`이며 지금은 C TCP 서버의 실행 제어(화면)만 부릅니다.
2. **순서:** E가 먼저입니다. 분류 팔은 놓을 상자 표를 3 s 넘게 못 받으면 새 목표를 `PLACE_TABLE_TIMEOUT`으로 거절하므로(A `sort_manager.py` 1196~1198행), 표를 내는 E가 먼저 켜져 있어야 합니다. A가 Gazebo 통합 실행 파일로 이 순서가 수락되는 것을 확인했습니다(2026-12-09).
3. **한쪽만 시작됐을 때(E가 코드로 아는 것):**
   - E `START` 없이 분류 팔만 시작하면 E는 `AGENT_OFF`로 구역 요청을 거절하고, 팔은 움직이지 않으며 화면에 사유가 없습니다(A 회신에서 확인한 것).
   - 분류 팔 없이 E만 시작하면 E는 표만 내고 개수가 오지 않아 작업이 생기지 않습니다.
   - 두 경우 모두 화면에 어느 쪽이 빠졌는지 알리는 표시는 E 상태에 없습니다. 12/10 첫 시험에서는 운영자가 순서를 지키는 것으로 해결합니다.
4. **(나) E `START`가 `~/start_run`을 부르는 안:** 12/10에는 하지 않습니다. 부를 때 분류 팔 실행이 이미 켜져 있거나 잠겨 있으면 어떻게 할지, `STOP`도 같이 맞출지를 정하지 못했고, 통합 하루 전에 E가 분류 팔 시작을 맡으면 경계가 바뀝니다(E-15와 같은 이유).
5. **12/10 이후:** 한 번에 시작하는 방법은 E와 화면 담당(C)이 정합니다. 통합 뒤에 정해도 됩니다. 정해지면 E-15(복구 뒤 재시작)도 같은 방법으로 맞춥니다.
6. **한계:** 이 순서는 A의 Gazebo 확인이고 E가 실제 화면으로 돌려 본 것은 아닙니다. 12/10 첫 시험에서 확인합니다.

### E-13 연결 끊김 판정의 시계 기준

**결론:** 12/10에는 E 코드를 바꾸지 않습니다. 판정은 지금처럼 노드 시계(`use_sim_time:=true`) 기준으로 두고 `offline_grace_s`도 5 s로 둡니다.

1. **단조 시계로 바꿀 수 있는지(질문 1):** 바꿀 수 있습니다. `last_seen_ns`(`vda.py` 262행)와 판정 시각(`vda.py` 363행)을 같은 단조 시계로 재면 되고, 판정 타이머만 따로 돌립니다. 하지만 12/10에는 하지 않습니다.
   - A가 `state` 타이머를 단조 시계로 바꿔(A 결정 2026-12-08) 간격이 1 s 안팎으로 돌아오면, 시스템 시계 조정에 따른 5 s 넘는 공백은 `state`를 내는 쪽에서 이미 없어집니다.
   - E를 모의 시간으로 돌리는 것은 통합 실행 명령에서 정한 것입니다(교대 구역 임대 만료를 A 연결부와 같은 시계로 보기 위해). 판정 하나만 다른 시계로 가면 한 노드에서 시계가 둘이 되어, 12/10 하루 전에 만들기에는 회귀 위험이 있습니다.
2. **다른 판정(질문 2):** 잠금 만료(`lease_until_ns`)와 수락 시한은 지금 기준 그대로 둡니다. 잠금 만료는 A 연결부의 잠금 시계(노드 시계)와 같아야 합니다.
3. **`offline_grace_s`(질문 3):** 5 s로 둡니다. A의 수정 뒤 `state` 간격이 1 s 안팎이면 5배의 여유가 있습니다. 12/10에 `CONNECTION_LOST`가 거짓으로 나오면 설정 값만 10 s로 올립니다(코드 변경 없음, `agent.yaml`).
4. **알려진 한계:**
   - 모의 시간 기준이라 Gazebo 시계가 멈추면 E의 시계도 멈춰서, 그동안 실제 끊김을 알아채지 못합니다. 시계가 다시 흐르면 5 s 뒤에 판정합니다.
   - A의 수정 뒤에도 E가 이 공백을 다시 재 본 것은 아닙니다(D 통합시험 2026-12-08 이후 재측정 없음). 12/10 통합에서 `state` 간격과 T1 상태를 같이 봅니다.
5. **12/10 이후:** 거짓 `CONNECTION_LOST`가 남거나 시계 멈춤이 문제가 되면 위 1번의 단조 시계 안을 A와 맞춰 적용합니다. 이때 연결부 `state`의 `timestamp`(벽시계)와 E의 받은 시각 기준이 섞이지 않게 함께 정합니다.

### E-01~E-08 코드 검토 요청(0.35)

**결론:** 여덟 건 모두 이미 고쳤습니다. 2026-12-01 커밋 `de16dd9`(`fix(central_agent): address owner A code review (E-01..E-08)`)에 들어 있고, 알림이 늦었습니다. A 재현 케이스는 단위 시험으로 옮겼습니다. 2026-12-10에 현재 코드와 다시 대조했고 `test_registry.py`·`test_config.py` 58건이 통과했습니다.

| 항목 | 고친 방법 | 위치 |
|---|---|---|
| **E-01** 옛 실행의 늦은 `BinCount` | A 제안 ①②를 모두 반영. 더 작은 `run_epoch` 메시지는 이상 사건 **`OLD_RUN`**으로 기록하고 버리며 `last_count_seq`도 건드리지 않음 | `registry.py` `apply_count` |
| **E-02** 내리기 실패 시 예약 소실 | A 제안 중 두 번째 방법. 자리(점유·예약·종류)와 상태(전이·자리 종류·빈 상자·활성 조건)를 먼저 모두 검사하고 통과해야 바꿈. 실패하면 아무것도 바뀌지 않음 | `registry.py` `drop_from_robot` |
| **E-03** 찬 파레트를 빈 상태로 내림, 자리 종류 불일치 | ① 빈 상자여야 하는 상태(`EMPTY_READY`·`STAGED`·`ACTIVE`)는 개수 0 확인. ② 상태별 자리 종류 표 추가 | `registry.py` `EMPTY_STATES`·`SLOT_KINDS` |
| **E-04** 최대 개수를 낮췄다 올리면 D 값이 사라짐 | D가 준 원래 값을 `d_near_full`에 따로 두고, 쓰는 값은 그때마다 `min(D 값, 최대)`로 계산 | `config.py` `effective_near_full`, `registry.py` `set_max_count` |
| **E-05** 빈 상자도 「꽉 참에 가까움」 | 하한을 1로(`max(1, 최대 − 여유)`). A 제안 중 첫 번째 규칙 | `config.py` `effective_near_full` |
| **E-06** `max_count: 0`이 10으로 바뀜 | `None`일 때만 기본값을 쓰고, 0 이하는 `ConfigError` | `config.py` |
| **E-07** 주석·예시·설정 오류 | `AgentCommand.srv` 사유 주석에 `BAD_VALUE`·`UNKNOWN_PART_CLASS` 추가, `ZoneLock.srv` 예시를 `HZ_CELL_1`로 맞춤, 설정 읽기의 생 `ValueError`·`KeyError`를 항목 이름을 붙인 `ConfigError`로 바꿈 | `AgentCommand.srv`, `ZoneLock.srv`, `config.py` |
| **E-08** C 재시작 뒤에도 개수 이어서 셈 | ① `COUNT_WENT_DOWN`(같은 세대에서 개수가 줄면 버림) 그대로 둠. A가 보기에도 맞다는 확인에 동의. ② 실행 키가 바뀌어도 `seq`를 0으로 되돌리지 않음(E-01과 같은 수정) | `registry.py` `apply_count` |

**E-03에서 A 제안과 다른 점:** 상태별 자리 종류 표는 다음과 같습니다. `STAGED`는 `STAGE`뿐 아니라 `CELL`도 허용합니다(셀 앞자리의 대기 파레트, 12/2 팀 회의 §12.3). `EMPTY_READY`는 `STORE`와 `DRAIN`(비운 직후 대기 자리로 옮기기 전)을 허용합니다.

| 상태 | 놓을 수 있는 자리 종류 |
|---|---|
| `ACTIVE`·`FULL_WAITING` | `CELL` |
| `STAGED` | `STAGE`·`CELL` |
| `AT_DRAIN`·`EMPTIED` | `DRAIN` |
| `EMPTY_READY` | `STORE`·`DRAIN` |

**한계:** 확인은 단위 시험까지입니다. 실제 C 실행 관리자 재시작이나 Gazebo에서 `OLD_RUN`·`COUNT_WENT_DOWN`이 나오는지는 E가 돌려 보지 못했습니다. A가 통합에서 관찰하는 이상 사건 목록에 `OLD_RUN`을 더해 주세요.

### E-09 `bin_id`는 놓을 상자 표의 값을 C가 그대로 씀 — E 표·등록부를 파레트당 상자 둘로

**결론:** 네 가지 모두 이미 반영돼 있습니다. 2026-12-10에 현재 코드와 대조했고, 기본 설정과 창고 판 설정으로 놓을 상자 표를 만들어 값을 확인했습니다(E 시험 303건 통과, 2건 skip).

1. **표의 `bin_id`:** `<pallet_id>/<상자 이름>`으로 냅니다. 기본·창고 판 설정 모두 `BOLT_A` → `P1/sort_bin_bolt_a`, `BOLT_B` → `P1/sort_bin_bolt_b`, `NUT` → `PN/sort_bin_nut`입니다. 대기 파레트가 쓰는 상자가 되면 같은 형식으로 `P2/…`·`P3/…`처럼 바뀝니다. C가 이 값을 그대로 `BinCount.bin_id`에 쓰면 E 등록부가 상자를 찾습니다.
2. **파레트당 상자 둘:** `PalletInfo`는 상자 목록 `BinInfo[] bins`를 갖고(볼트 파레트는 `BOLT_A`·`BOLT_B`, 너트 자리는 `NUT`), `slots.yaml`의 `initial_pallets`는 파레트마다 `bins: [BOLT_A, BOLT_B]`입니다. 「파레트 하나에 상자 하나」 주석은 「볼트 파레트에 상자 둘」로 고쳤습니다. 너트는 파레트 없이 놓인 상자라 한 상자 파레트로 다룹니다(12/2 팀 회의).
3. **교체:** 볼트 두 종류의 세대를 함께 올립니다. 파레트가 `ACTIVE`에서 나가면 그 파레트 상자마다, 들어오면 상자마다 세대가 1씩 늘고 표 두 항목이 모두 바뀝니다(`registry.py` `_apply_state`). 덜 찬 상자도 함께 나가며, 비운 파레트(`EMPTIED`)는 두 상자의 `count`·`seq`를 0으로 돌립니다.
4. **VDA `loadId`:** `pick`·`drop`에 파레트의 `load_id`를 넣습니다(`vda.py` `load_id_of`). 값은 Gazebo 파레트 엔티티 이름으로 맞췄습니다(P1 `pallet_p1`, P2 `pallet_p2`). 로봇 쪽 규칙(영문·숫자·`_`만)에 맞지 않으면 order를 만들지 않고 오류로 처리합니다.

**남은 것:**
- 기본 설정의 P3·P4(`pallet_p3`·`pallet_p4`)는 아직 Gazebo 모델이 없습니다. 보관 자리와 함께 정해질 때까지, 창고 판 설정 폴더 사본은 P3·P4와 보관 자리를 뺀 채로 씁니다([§9 E-21](#e-21-창고-판에서-보관-자리store_1store_2로-가는-운반)).
- 위 확인은 E의 단위 시험과 설정 읽기까지입니다. C가 실제로 표의 `bin_id`를 `BinCount`에 쓰는 것을 E가 통합에서 돌려 본 것은 아닙니다. 12/10 통합에서 `UNKNOWN_BIN` 이상 사건이 나오지 않는지 봅니다.

### E-10 교대 구역은 파레트 자리별 두 구역

**결론:** 세 가지 모두 이미 반영돼 있습니다. 2026-12-10에 현재 설정을 읽어 확인했습니다.

1. **구역 id:** `HZ_CELL_1`·`HZ_CELL_2`입니다. E는 구역 이름을 직접 적지 않고 D 배치 파일의 `zones`에서 읽습니다(`config.py`). 기본 설정과 창고 판 설정 모두 `('HZ_CELL_1', 'HZ_CELL_2')`로 읽혔고, `agent.yaml`의 `zone_lock`에는 임대 시간(`lease_s`)만 남았습니다(`HANDOVER`는 없음).
2. **자리·node 이름:** 자리와 `vda_node_id`도 D 배치 파일에서 직접 읽습니다(E 회신, ED-03 「E 회신 (2026-12-01)」 1번). `CELL_1`(`HZ_CELL_1`)·`CELL_2`(`HZ_CELL_2`), 구역 밖은 `CELL_NUT`·`CHARGER_1`·`PARK`·`SHIP_1`·`SHIP_2`입니다. 이 설정으로 order의 `nodeId`가 A 연결부 표의 이름과 같아집니다. A 후속(2026-12-03)이 요청한 `agent.yaml`의 구역 이름과 `slots.yaml`의 자리 이름 두 가지도 이것으로 됩니다.
3. **A 연결부:** A 쪽도 같은 이름입니다(`vda_connector.yaml`·`vda_connector_warehouse.yaml`의 `zone_lock.zones`: `HZ_CELL_1: [CELL_1]`, `HZ_CELL_2: [CELL_2]`). 이름이 서로 달라 잠금을 못 받는 일은 지금 설정에서는 없습니다.

**남은 것:**
- `vda_connector.yaml` 주석에는 아직 「E agent.yaml은 아직 `HANDOVER` 하나」라고 적혀 있습니다. 지금은 사실과 달라서 A가 주석을 고쳐 주세요(동작에는 영향 없음).
- A가 12/9 Gazebo에서 창고 판 `HZ_CELL_1` 잠금 허가까지 확인했습니다(EA-11 회신). E가 실제 연결부와 함께 돌려 본 것은 아니고, 12/10 통합에서 구역 요청이 `UNKNOWN_ZONE`으로 거절되지 않는지 봅니다.

### E-19 중앙 에이전트의 계획 판단에 LLM 넣기

**결론:** 방향을 받습니다. 12/10 통합은 지금의 규칙 판으로 하고, LLM은 그 뒤에 붙여 12/14 시연본을 고정하기 전에 넣습니다(A 제안 8번에 동의). 아직 구현은 시작하지 않았고, 아래는 E의 제안입니다(초안).

1. **방향과 12/14 전 범위:**
   - **받습니다.** `_assign`이 후보를 하나씩 훑어 첫 작업을 고르는 구조라서(`planner.py` `_assign`), 후보를 모아 LLM에 고르게 하는 자리가 분명합니다. 교체·잠금·복구는 `_assign` 밖의 별도 함수에서 정하므로 A 제안 5번(안전은 LLM에 맡기지 않음)이 구조상 지켜집니다.
   - **12/14 전에 약속하는 범위(최소):** ① 이동 로봇이 맡을 수 있는 후보가 둘 이상일 때만 LLM이 하나를 고름 ② 답이 후보에 없거나 형식이 틀리거나 제한 시간을 넘기면 지금의 규칙 순위로 바로 넘어감 ③ 설정으로 끌 수 있고 끄면 지금과 똑같이 동작함 ④ 고른 이유와 결과를 E 기록에 남김.
   - **12/14 전에 약속하지 않는 것:** 고른 이유를 화면에 보이게 하는 것은 상태 필드를 C와 맞춰야 해서(`AgentStatus`에 담을 필드가 아직 없음), C와 형식을 정한 뒤 시간이 되면 합니다. 필드 이름은 미정입니다.
   - **알려 둘 것:** 12/10~12/14는 통합 시험과 결함 수정 기간이라 LLM 작업에 쓸 수 있는 시간이 짧습니다. 최소 범위도 시험이 부족하면 끈 채로 시연본에 넣고, 켜는 것은 시험이 통과한 뒤에 정합니다.
2. **어떤 LLM을 쓸지(E 제안):**
   - **기본: Ollama로 PC에서 돌리는 Qwen.** 발표장 인터넷, 비용, 키 노출이 없습니다. 이 일은 후보 중 하나 고르기와 한 문장 이유라서 작은 모델로 시작할 수 있고, 틀리면 규칙으로 넘어가므로 안전합니다.
   - **보조: Claude API.** 로컬 모델의 판단·형식이 부족하면 설정만 바꿔 씁니다. 속도가 중요하므로 가벼운 모델을 쓰고, 두 방식은 같은 인터페이스 뒤에 둡니다. 키는 저장소에 넣지 않고 환경 변수로만 받습니다(공개 저장소).
   - **미정:** Qwen의 크기는 이 PC에서 충분히 빠르게 도는지 확인한 뒤 정합니다(E가 아직 확인하지 못함). 발표장 인터넷 여부는 A·C가 알려 주세요.
3. **지금 시나리오에서 후보가 갈리는 장면:**
   - **E가 코드로 본 것(시뮬레이션으로 센 것이 아님):** 이동 로봇이 1대이고(`agent.yaml`), `_assign`은 로봇마다 한 번에 한 건만 줍니다. 꽉 찬 파레트 교체(P1)는 규칙이 항상 먼저 고르므로 후보가 갈리는 경우는 드뭅니다. 갈릴 만한 경우는 충전(P4)과 빈 파레트 미리 가져오기(P3)가 함께 기다릴 때, 두 셀이 거의 동시에 꽉 찰 때 정도입니다.
   - **측정 결과(2026-12-10, 시뮬레이션):** E의 실제 판단 코드에 가짜 이동 로봇 1대와 가짜 분류 팔(볼트 A·B)을 붙인 메모리 루프에서, 「후보가 둘 이상이고 첫 후보가 P0·P1·P2가 아니라서 LLM을 부르게 되는 판단」을 셌습니다(기본 강의실 설정, 이동 시간 2 s는 가정값).

     | 개수 올리는 간격 | 시간 | 후보 2개 이상 | LLM이 묻는 경우 |
     |---|---|---|---|
     | 0.5 s | 30분 | 198회 | 57회 |
     | 2 s | 30분 | 118회 | 78회 |
     | 5 s | 30분 | 0회 | 0회 |
     | 10 s | 1시간 | 0회 | 0회 |
     | **30 s(A 기준선: 1분 2개)** | 2시간 | **0회** | **0회** |
     | 30 s, 배터리 소모 빠름 / 30 %에서 시작 | 각 2시간 | 0회 | 0회 |

     - 후보가 갈린 경우는 분류가 2 s 이하로 매우 빠를 때뿐이고, 모두 빈 파레트 가져다 두기(P3)와 비운 파레트 되돌리기(P5) 사이였습니다. 충전과 운반이 함께 후보가 된 적은 한 번도 없었습니다.
     - **12/10 통합 기록이 아닙니다.** 통합은 아직 돌지 않았고, B-25로 볼트가 놓이지 않으면 개수도 오르지 않습니다. 창고 판은 보관 자리가 없어 작업이 더 적으니 후보도 더 적을 것입니다. Gazebo·실제 연결부로는 돌려 보지 못했습니다.
   - **그래서:** A의 기준선 속도에서는 LLM이 고르는 장면이 생기지 않습니다. 기능을 만들어도 시연에서 LLM이 순서를 바꾸는 모습은 보이지 않을 것입니다.
   - **시연에 넣을 장면(질문 3)의 선택지:** ① 시험용 시나리오로 분류 간격을 2 s 이하로 줄이거나 최대 개수를 낮춰 후보가 갈리게 만들어 보여 줍니다(30분에 수십 번). 기능은 보이지만 실제 운영에서 쓸모가 있다는 근거는 되지 못합니다. ② LLM이 의미 있는 판단 지점을 따로 설계합니다(예: 충전과 운반이 함께 후보가 되는 상황). 설계가 더 필요해 12/14 전에는 어렵습니다. **E 제안은 ①이고, 발표에서는 「실제 속도에서는 규칙이 충분했고 LLM은 후보가 갈릴 때만 개입한다」고 사실대로 보여 주는 것입니다.** A와 정해 주세요.
4. **LLM을 다시 부르는 때:**
   - **기본: 후보 목록이 바뀔 때만** 부르고, 고른 답을 기억해 둡니다. 판단은 1 s마다(`tick_period_s`) 돌므로 매번 부르면 같은 질문이 반복됩니다.
   - **낡은 답을 막는 보완:** 후보 목록이 같아도 배터리가 기준(`low_percent`) 아래로 내려가는 등 큰 변화가 있거나 일정 시간(값 미정, 예: 30 s)이 지나면 다시 묻습니다.
   - **답을 기다리는 시간(2026-12-10 정정):** 처음에는 「기다리지 않고 답이 오기 전에는 규칙 순위」로 쓰려 했으나, 시험해 보니 그러면 규칙이 첫 후보를 바로 배정해 후보 목록이 바뀌고 늦게 온 답이 쓸모없어졌습니다(실제 Qwen 호출 2번, 반영 0건). 그래서 후보가 갈리면 그 로봇의 배정을 **답이 올 때까지 최대 제한 시간(기본 3 s)만 미루고**, 그 뒤에도 답이 없으면 규칙 순위로 진행합니다. A 제안 4번(제한 시간 안에 답이 없으면 규칙 순위로)과 같은 뜻입니다. 이동 로봇이 후보가 갈린 때마다 최대 3 s 서 있을 수 있고, 판단 주기와 다른 작업은 막히지 않습니다. 호출은 별도 스레드에서 합니다.
5. **A 쪽에서 더 받을 정보(질문 5):** 지금은 없습니다. 구현을 시작한 뒤 필요하면 알립니다.

**이 회신에서 정하지 않은 것:** 설정 이름, 상태 필드 이름, 제한 시간, 다시 묻는 간격, Qwen 크기. 12/10 이후 구현하면서 정해 이 문서에 적습니다.
