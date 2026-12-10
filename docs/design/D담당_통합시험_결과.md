# D 담당 통합시험 결과 (2026-12-08)

문서 버전 1.3(12/10 마감) · D 담당 정리 · 근거 실행 2026-12-08 10:06~11:35 KST(§1~§8), 2026-12-10 09:21~ KST(§9 부록)

| 버전 | 날짜 | 내용 |
|---|---|---|
| 1.0 | 2026-12-08 | 1단계 D 시험(지도·좌표·주행, 회귀, GUI 하네스)과 2단계 전체 통합시험 중 D 관련 범위 |
| 1.1 | 2026-12-08 | 리뷰 반영: 내부 역할 명칭 제거, VDA 지연 시점 설명, A·C 연동 담당 표기, 탐색 방식 문장 분리 |
| 1.3 (12/10 마감) | 2026-12-10 | §9.7 run3(o1 도킹·붙이기·들기 성공, o2 실은 주행 `AISLE_R_E → AISLE_R_F` 실패 105, `SHIP_1-drop` FAILED, 파레트 든 채 남음), §9.8 최종 회귀 389 passed·1 skipped·0 failed, §9.9 E 전체 통합시험 실행 안 함, 단계별 요약과 12/11 들어가기 조건, 넘길 것 13~16. 모든 12/10 결과를 시험용 구성·1회로 표시(운영 검증 아님) |
| 1.2 (중간판) | 2026-12-10 | §9.6 run2(직접 주행 진단: Nav2 성공 응답이지만 실제 0.233 m 어긋남, `pallet_p1` 밀림, 도킹 없음, 종료 때 gazebo segfault), §9.7 오프라인 기준선과 `tester2_final` 로그, run3 진행 중으로 대기. 앞서 §9 「12/10 부록」 추가: run1 실행 조건·시작 상태, 대역 VDA order o1(`CELL_1` pick)의 셀 직선 실패(회전 넘침, `drive_on_heading` 시간 초과), 그 뒤 진단 주행, 비실시간 로그, 대기 항목(run2·마지막 회귀·E 전체 통합시험), 12/11로 넘길 것. 12/8 절은 바꾸지 않음 |

## 1. 개요

| 항목 | 내용 |
|---|---|
| 목적 | 물류창고 지도 v1·진입 금지 마스크·Nav2 구성과 D 대시보드가 통합 환경에서 기준을 지키는지 확인하고, 전체 통합시험에서 D가 맡은 고리의 결과와 경계를 기록함 |
| 1단계 기준 코드 | `e1abcfb`(「feat(d): 물류창고 지도 v1과 진입 금지 마스크 추가」, origin/main에 포함) |
| 2단계 기준 코드 | origin/main `4b03d25`(PR #348). `e1abcfb`…`4b03d25` 차이 12파일은 E `central_agent`와 B·E 문서뿐이며 **D 파일 변경 0** |
| 시험 구분 | 실제(Gazebo 또는 실제 C·D 코드) / 시험용 구성(격리 사본 설정) / 모의(가짜 발행자·카메라). 모의는 PASS로 세지 않음 |
| 수정 여부 | 시험 중 제품 코드·운영 설정을 바꾸지 않음. 결함은 근거만 기록 |
| 참고 형식 | [A 담당 통합시험 결과](A담당_통합시험_결과.md), [D 9일차 통합 준비](../gui-impl/D_9일차_통합준비.md) |
| 원자료 보관 | 모든 실행 원자료는 Git 제외 폴더 `outputs/`(작업 PC)에 있음. 아래에서 경로를 `코드`로만 적음 |

### 1.1 격리

- 1단계 주행(도메인 94)과 회귀(도메인 96·98)는 전용 ROS 도메인에서 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`로 실행했습니다.
- 2단계 전체 실시간(도메인 83)은 loopback 장치만 있는 네트워크 이름공간을 만들고, 그 안에서만 `SUBNET` 탐색을 썼습니다. 앞선 두 실행이 LOCALHOST 탐색에서 매번 다른 Nav2 참가자를 놓쳐 기동이 멈췄기 때문이며, 시험 조정자의 승인을 받았습니다. 이름공간 밖 네트워크로는 나가지 않습니다.
- Gazebo는 실행마다 새 `GZ_PARTITION`. C 포트 47090/47092/47093과 MQTT는 127.0.0.1 전용(2단계 MQTT 18830). 공용 브로커 1883에는 접속하지 않음.
- Qt는 `QT_QPA_PLATFORM=offscreen`.

## 2. 결과 요약

| 묶음 | 성격 | 판정 |
|---|---|---|
| D 지도·좌표·주행 | 실제 Gazebo, 시험용 구성, 3회 | **PASS**(이 구성에서): 목표 34/34, 접근점 6곳 N1 기준 안, 계획 270개 문제 0. 원자료 독립 재계산 일치. CELL_1 여유 0.9 mm |
| D 회귀(비실시간) | 실제 코드 시험 | 지도·물류 PASS. **D GUI/TCP 시험 335/6/1(실패 6 함수)** |
| D GUI 하네스(1단계) | 실제 D GUI + 실제 C 서버 코드 격리 실행 + 모의 카메라 | 장면 9/9 PASS |
| D GUI 실연결(2단계) | 실제 D GUI ↔ 실제 C 서비스 | **FAIL**: 탑뷰 0프레임(월드에 탑뷰 카메라 없음). C 상태·그리퍼·링크 영상·단절 표시는 통과. E(MQTT) 표시 미검증 |
| 전체 end-to-end 중 D 고리 | 실제 | 주행은 출발했으나 **PRE 정밀 도착 실패**, 도킹·적재 미실행. 전체 통합은 불통과 |

## 3. D 지도·좌표·주행 (1단계, 실제 Gazebo)

### 3.1 구성 (시험용)

| 항목 | 값 |
|---|---|
| 지도 | [`sort_warehouse_racks_v1.yaml`](../../evaluation/logistics/map_coords/warehouse_slam_v1/map/sort_warehouse_racks_v1.yaml) / `.pgm`(400×400, 0.025 m, 원점 (−7.475, −5.0)). md5 pgm `4a92043d…`, yaml `9bbe0cbe…` |
| 진입 금지 | [`sort_warehouse_racks_v1_keepout.yaml`](../../evaluation/logistics/map_coords/warehouse_slam_v1/keepout/sort_warehouse_racks_v1_keepout.yaml) / `.pgm`. md5 pgm `56743e2f…`, yaml `73588b7b…`. 전역 costmap에만 적용 |
| 로봇 | 라이다 높이 0.06 m 사본([`amr_lowdeck_lidar06`](../../evaluation/logistics/map_coords/warehouse_slam_v1/record/robot/amr_lowdeck_lidar06/model.sdf)) |
| AMCL | 반 칸(+0.0125, +0.0125) 보정 지도를 **AMCL에만** 사용(`--amcl-map-comp`), 별도 프로필 [`amcl_profile_v1.yaml`](../../evaluation/logistics/map_coords/warehouse_slam_v1/nav2/amcl_profile_v1.yaml). costmap·planner는 원본 지도 |
| 주행 옵션 | `--nomotion --reverse-backup`(셀 경로는 분리 후진). 정지 후 no-motion AMCL 갱신을 기다려 측정 |
| 실행기 | [`run_nav2_v1.sh`](../../evaluation/logistics/map_coords/warehouse_slam_v1/nav2/run_nav2_v1.sh) `--go --domain 94 --amcl-map-comp --amcl-profile …/amcl_profile_v1.yaml --trial-opts "--nomotion --reverse-backup --tour <tour>"`, 접근점 좌표 [`candidate_layout.yaml`](../../evaluation/logistics/map_coords/warehouse_slam_v1/nav2/candidate_layout.yaml) |

이 구성은 운영 설정이 아닙니다. 라이다 높이·AMCL 반 칸 보정·프로필을 운영에 반영할지는 별도 결정이 필요합니다. 이전 합격 기록과 구성 근거: [warehouse_slam_v1 RESULT](../../evaluation/logistics/map_coords/warehouse_slam_v1/RESULT.md), [nav2 RESULT](../../evaluation/logistics/map_coords/warehouse_slam_v1/nav2/RESULT.md).

### 3.2 결과 (기준 N1: 정지 표본 TF 오차 ≤ 0.03 m 그리고 ≤ 2°)

| 경로(실행 ID) | 목표 | 접근점 | TF 최악 | 각도 | 정지 표본 | /plan 문제 | 외곽 최소 여유 · 랙 겹침 · keepout |
|---|---|---|---|---|---|---|---|
| n4_ship_charger (`20261208_100852`) | 22/22 | PRE_SHIP_1 | 19.7 mm | 0.11° | 60/60 | 0/170 | 0.153 m · 0 · 0 |
| | | PRE_SHIP_2 | 15.9 mm | 0.25° | 60/60 | | |
| | | PRE_CHARGER_1 | 16.2 mm | 0.33° | 60/60 | | |
| | | PRE_PARK | 19.1 mm | 0.34° | 60/60 | | |
| cell2 (`20261208_101502`) | 5/5 | PRE_CELL_2 | 24.6 mm | 0.09° | 59/59 | 0/40 | 0.0916 m · 0 · 0 |
| cell1 (`20261208_101756`) | 7/7 | PRE_CELL_1 | **29.1 mm** | 0.04° | 59/59 | 0/60 | 0.0818 m · 0 · 0 |

- **합계 34/34 목표 SUCCEEDED, 접근점 6/6 기준 안, 계획 270개 문제 0.** n4_ship_charger는 안쪽 통로 양쪽을 모두 주행했습니다.
- 각도는 원자료 독립 재계산 값입니다. 실행기 출력은 SHIP_2 0.28°, CELL_2 0.15°로 표기 차이가 있으나 둘 다 기준(2°)에 한참 못 미칩니다.
- 도착−목표 거리는 49–63 mm입니다(참고, 판정 밖. 정밀 도착 허용값과 별개).
- 정답 기록: 세 실행 모두 앞뒤 0 ms, 최대 빈틈 0.018 s로 덮음. 새 crash dump 0.

**원자료 독립 재계산**(주행 실행과 별도로 기록만 다시 계산): 실행기 판정과 같습니다.
- N1 6/6, 접근점마다 정지 뒤 새 AMCL posterior가 정확히 1개.
- N4 침범 0: 실제 주행 자세 21,308개에서 랙 겹침 0·keepout 0(랙 최소 0.153 m). 계획 270개는 진행 방향 기준 최소 0.127 m, 모든 방향 가정 최소 0.117 m.
- 벨트 keepout은 모든 방향 가정 시 CELL 접근점에서 경계값 0.000 m이나, 실제 주행 최소 여유는 0.042 m이고 접촉 0입니다.

### 3.3 CELL_1 여유

- PRE_CELL_1은 29.1 mm로 기준 30 mm까지 **0.9 mm**입니다.
- 정지 표본을 11가지 방식으로 바꿔 골라도 모두 29.1 mm입니다. 정지 구간 동안 map→odom 갱신이 0회라 오차가 posterior 하나로 정해지기 때문입니다. 표본 선택으로 판정이 바뀌지 않습니다.
- 같은 구성의 이전 실행(04:17~04:30)은 26.7 mm였습니다. 실행 간 차이 2.4 mm가 여유 0.9 mm보다 커서, **다음 실행에서 기준을 넘을 수 있습니다**(기록만, 새 기준 아님).

| 접근점 | 이전 실행 | 이번 실행 |
|---|---|---|
| PRE_CELL_1 | 26.7 mm | 29.1 mm |
| PRE_CELL_2 | 23.1 mm | 24.6 mm |
| PRE_SHIP_1 | 23.0 mm | 19.7 mm |
| PRE_SHIP_2 | 15.7 mm | 15.9 mm |
| PRE_CHARGER_1 | 19.7 mm | 16.2 mm |
| PRE_PARK | 20.8 mm | 19.1 mm |

### 3.4 입증하지 않은 것

- 도킹, 파레트 들기·내리기, 출고.
- 전체 경로를 한 번에 도는 운영형 주행.
- 긴 후진(이전 실행에서 후진 중 벨트 겹침 실패 유형). 셀 경로는 분리 후진으로 피했을 뿐 해결이 아닙니다.
- 반복 강건성(접근점당 실행 1회).

## 4. D 회귀 (1단계 비실시간, `e1abcfb`)

수행: 독립 시험 담당, 10:06~10:20, 도메인 96·98, Gazebo 없음.

| 묶음 | 결과 | 판정 |
|---|---|---|
| 물류 시험 `tests/logistics`(새 인터페이스 overlay) | 95/95 | PASS |
| 창고 지도 QA [`test_check_warehouse_map.py`](../../evaluation/logistics/map_coords/warehouse_slam_v1/qa/test_check_warehouse_map.py) | 5/5 | PASS |
| C 놓을 상자 표·구역 잠금 시험(소스 + overlay) | 50/50 | PASS |
| 독립 지도 QA: [`check_warehouse_map.py`](../../evaluation/logistics/map_coords/warehouse_slam_v1/qa/check_warehouse_map.py), map_server 재로딩 3/3, 그래프 2판 `map_id` 일치, SHIP_1→CELL_1 경로 20.185 m·`HZ_CELL_1` | 7 검사 | PASS |
| **D GUI/TCP·지도 단위·통합시험 24파일(시험 함수 342개)** | **335 통과 / 6 실패 / 1 skip** | **FAIL** |

위 묶음은 서로 다른 시험이며 합산하지 않습니다. 오래된 `robot_ws/install`로 돌린 설치본 판(수집 오류 2)은 환경 문제라 표에서 뺐습니다.

**GUI/TCP 실패 6 함수 (2회 재현, 2단계 `4b03d25` 회귀에서도 같은 메시지로 재현)**

| # | 시험 | 실제 | 원인 | 분류 |
|---|---|---|---|---|
| F1 | `test_d_relay_gui` RelayCli 1(subTest 3) | `TypeError: fake() got an unexpected keyword argument 'agent_status'` | `abfb775`에서 `MainWindow.__init__`에 `agent_status` 추가, 시험 대역이 따라가지 않음 | 시험 갱신 누락 |
| F2 | `test_d_endpoint_gui` 2 | 같은 TypeError | F1과 같음 | 시험 갱신 누락 |
| F3 | `test_d_page_motion` 1 | Ctrl+3 제목 기대 「평가·기록」, 실제 「물류 관제」 | 물류 관제 화면 추가로 순서가 바뀐 것으로 보임(미확인) | 시험 기대값 |
| F4 | `test_d_gui_accessibility`(당시 이름 `test_d_day7_gui`) 1(150·200 %) | 「미전송 · TCP 1.2 필요」 필요 폭 116 px, 실제 112 px | `window.py` 문구. offscreen 글꼴 차이 가능성 | 화면 결함 후보 |
| F5 | `test_d_wsl_status_link`(당시 이름 `test_d_day7_wsl`) 1 | `ValueError: not a drive-letter path` | Windows 전제 시험에 Linux skip 조건 없음 | 시험 조건 누락 |

공용 포트 47090/47092/47093 사용·충돌 0건(시험 소켓은 모두 127.0.0.1 임시 포트).

원자료: `outputs/integration_20261208/d_offline/`(`RESULT.md`, `s1*`·`s2*`·`s3*` 로그·XML).

## 5. D 대시보드 GUI

### 5.1 1단계 하네스 (`e1abcfb`, 10:09~10:14)

| 구성 | 사용한 것 | 구분 |
|---|---|---|
| D GUI | `dashboard-client/src`의 `StatusLink`·`RelayViewReceiver`·`MainWindow`, 진입점 `python -m eyetoarm.gui.window` | 실제 D 코드 |
| C 명령 TCP | `robot_server_package.tcp_server.TcpServer` + `ExecutionManager(UnconfiguredRobotBackend())`, ROS 없음 | 실제 C 코드, 격리 실행 |
| C 영상 | `display_relay.LatestFrameServer`(ETV1) | 실제 C 코드, 격리 실행 |
| 카메라 | 3채널 JPEG 30 Hz 생성기 | **모의** |

TCP 1.2 시나리오(실행 ID `run_v12`):

| 장면 | 확인 | 판정 |
|---|---|---|
| 접속 직후 | 명령 TCP 연결, 3채널 LIVE 27.5~27.9 fps, 「미준비 · ROS_DISCONNECTED …」 | PASS |
| 프레임만 4 s 끊김 / 재개 | 3채널 「중단」 배지·「현재 모습 아님」 / LIVE 복귀 | PASS |
| 영상 중계 종료 / 재기동 | 옛 프레임 지우고 「C 영상 중계 연결 안 됨」, 명령 TCP는 유지 / 자동 재접속 28.0 fps | PASS |
| 명령 TCP 종료 / 재기동 | 「끊김 · 재접속 대기」, 옛 준비 값 미표시, 분류 버튼 비활성 / 약 1.43 s 재시도 후 복귀 | PASS |
| 둘 다 종료 / 재기동 | 둘 다 끊김 표시 / 둘 다 자동 복귀 | PASS |

- C가 받은 요청은 GET_STATUS 34건뿐(조작 명령·재접속 후 재송신 0).
- TCP 1.1: 접속·표시 동일, 분류 버튼은 「미전송 · C TCP 1.2 필요」.
- 실제 모드 물류 관제 화면의 창고 지도는 자리 표시만 있습니다(지도 데이터 경로 없음).

원자료: `outputs/integration_20261208/d_gui/`(`run_v12/`의 캡처 12장·`gui_session.jsonl`·`c_side_requests.json`, `cli/`).

### 5.2 2단계 실연결 (`4b03d25` 스택, 실제 C 서비스·실제 Gazebo 영상)

관찰자 1개만 offscreen으로 접속했고 버튼은 누르지 않았습니다.

| 실행 | 스택 | 결과 |
|---|---|---|
| run1 (10:35~10:46) | 2차 스택 `20261208_103403`(Nav2 기동 실패로 무효 처리된 실행) | TX GET_STATUS 585·다른 명령 0. GUI가 실제 C 상태 「미준비 · RECOVERY_FAILED」를 그대로 표시. 그리퍼·링크 실제 Gazebo 영상 LIVE 35.5~38.8 fps. **탑뷰 0프레임**. 단절 표시 정상 |
| run2 (10:49~11:03) | 3차 유효 스택 `20261208_104750`(C 명령 기록 초기화 뒤) | TX GET_STATUS 779 / RX STATUS 779 + RUN_STATUS 2, 다른 명령 0. RECOVERY_FAILED 0건, ROS_DISCONNECTED·SCENE_NOT_READY는 끝까지 남음. GUI 실행 상태가 C 원문과 일치(IDLE → RUNNING → STOP_REQUESTED → STOPPED). 그리퍼·링크 LIVE 약 28 fps. **탑뷰 0프레임**. 11:03:36 종료 표시 통과 |

| 항목 | 판정 | 근거 |
|---|---|---|
| 실제 C 연결·상태 표시 | PASS | 위 표. C 원문과 GUI 표시 일치 |
| 실제 영상(그리퍼·링크) | PASS | 실제 Gazebo 화면 LIVE |
| **탑뷰** | **FAIL** | 창고 랙 월드 사본에 탑뷰(overview) 카메라 모델이 없어 relay `fixed`(`/overview_cam/image`) 입력이 0. GUI는 「수신 대기」로 표시. 탑뷰 입력이 있을 때의 D 표시는 이번에 확인하지 못함 |
| E 상태(MQTT) 표시 | **미검증** | GUI MQTT는 paho-mqtt 2.x가 필요한데 환경은 1.6.1뿐이고 설치가 거절됨. raw 구독기로 E·VDA 원문 1,317건을 받았으나 **GUI 표시가 아님** |
| 관찰 | 미확인 | C RUNNING 중 allowed=[STOP]인데 GUI START 버튼이 활성 모양(누르지 않아 송신 차단 여부 미확인) |

원자료: `outputs/integration_20261208/project_gui/`(`README.md`, `live/run1/`, `live/run2/`의 캡처·`gui_session.jsonl`·`mqtt_raw_rx.jsonl`).

## 6. 전체 통합시험에서 D의 경계 (`4b03d25`, 실행 `20261208_104750`)

전체 end-to-end(분류 → 꽉 참 → 지시 → 주행·도킹 → 옮김 → 상태 → 복구)는 **불통과**입니다. D 지도·Nav2 구성은 1단계와 같은 시험용 구성(§3.1)을 썼습니다. 아래는 D가 맡은 주행 고리와, 그 앞뒤 의존성만 적습니다.

### 6.1 D 앞단 의존성 (D 원인 아님)

| 고리 | 결과 | D 영향 |
|---|---|---|
| A→C 분류·놓기 | **FAIL**: A가 놓는 점을 고정 상자 (720, −50, 180) mm로 보내 C 물류 배치(P1-A (235, −350, 100) mm)와 맞지 않아 `INVALID_TARGET`. 실제 C `BinCount` 0건 | 운반 지시가 생기지 않음 |
| 시험 개입 | 벽 밖 부품 시드 1개(C 공급기 교착 우회), **모의 BinCount 1건**(원자료의 `sort_job_id` 필드에 `MOCK` 표시, `seq=1000000`) | 이후 E 작업·잠금·주문은 실제 동작이나 출발점이 모의 |
| E → 연결부 | PASS(실제): MOVE_PALLET 생성, 구역 잠금 `HZ_CELL_1` AMR 부여, VDA order `T1#1` → 연결부 → Nav2 정밀 도착 BT | — |

### 6.2 D 주행 고리 (실제)

| 항목 | 결과 |
|---|---|
| 출발 → PRE_CELL_1 접근 | (−6.23, 2.80)에서 출발해 PRE 목표 (0.16, −1.15, θ 1.5708)로 실제 주행 |
| 접근 경과(VDA 보고 위치 기준 목표까지 거리) | 10:57:31.199 0.2157 m → 33.549 **0.0884 m** → 35.967 0.0606 m → 38.511 **0.0495 m** |
| 정밀 도착 | **실패**: 「Failed to make progress」, spin 실패(10:57:08)·backup 실패(10:58:49)·spin 실패(11:00:04). 11:00:10 연결부가 `NODE_UNREACHABLE` CRITICAL(「Nav2 시간 초과(300.0 s)」) 내고 목표 취소 |
| 최종 보고 자세 | (0.1496574, −1.1015923, θ −0.9026459). 10:57:38.511부터 11:03:06.651까지 연속 142개 state에서 같은 값. 목표 대비 **위치 4.95 cm, 방향 약 142°** 차이 |
| 도킹·적재 | **미실행**: `dock_robot` 호출 없음, `load_state attached:false` |
| 활성 주문 STOP | PASS(실제): STOP → `cancelOrder T2#1` → 연결부 「Nav2 목표 취소 요청」 → Nav2 `Goal canceled` → 약 1 s 뒤 FINISHED → 잠금 반납 |

- **위 위치는 모두 AMCL 추정값(VDA state)이며 Gazebo 정답 위치는 측정하지 않았습니다.** 1단계와 달리 정답 대조가 없어, 이 실패가 AMCL 오차인지·목표 허용값인지·회전 공간 부족인지는 **미확인**입니다. 위치는 가깝지만 방향이 크게 어긋난 채 진척이 멈춘 형태입니다.
- 1단계 cell1 경로(PASS)는 `--nomotion --reverse-backup` 시험 주행기였고, 2단계는 연결부의 정밀 도착 BT(`b_nav_to_pose_precise.xml`)로 다른 출발점에서 왔습니다. 조건이 달라 1단계 PASS가 이 경로를 보장하지 않습니다.

### 6.3 D 뒷단 의존성

| 고리 | 결과 |
|---|---|
| E 연결 판정 | **FAIL(실제, 주행 실패와 별개)**: 주행 목표 실행 중 연결부 VDA state 간격이 설정 1.0 s 대신 2.3–2.9 s로 늘었고, 약 35 s마다 4–5.6 s 공백이 있었습니다(3 s 초과 23회, 5 s 초과 11회). 10:58:00→10:58:05의 5.42 s 공백이 E `offline_grace_s` 5 s를 넘어 E가 T1을 `CONNECTION_LOST`로 BLOCKED했습니다. 이때는 10:57:38 이후 보고 위치가 더 바뀌지 않던 상태(§6.2)였고, 연결부의 `NODE_UNREACHABLE`보다 약 2분 먼저입니다. 지연 원인은 미확인 |
| E↔C 운전 연동 | E START/STOP은 C 분류 run을 시작·정지하지 않음(4b03d25 기준 의도된 흐름). 운영자가 E와 C를 각각 조작해야 함 |
| D 대시보드 | §5.2. 탑뷰 없음, E 표시 미검증 |

원자료: `outputs/integration_20261208/project_live/`(`RESULT_20261208.md`, `GAPS.md`, `runs/20261208_104750/`의 `results.jsonl`·`interventions.txt`·`obs/mqtt.txt`·`logs/`). 종합 결과: `outputs/integration_20261208/RESULT.md`.

## 7. 남은 항목

| # | 항목 | 담당·결정 | 근거 |
|---|---|---|---|
| 1 | CELL_1 여유 0.9 mm, 실행 간 차이 2.4 mm. 반복 실행으로 분포 확인 필요 | D | §3.3 |
| 2 | 2단계 PRE_CELL_1 정밀 도착 실패의 Gazebo 정답 대조와 원인(AMCL·허용값·회전 공간) | D | §6.2 |
| 3 | 도킹·파레트 들기·SHIP 내리기 실시간 검증(창고 v1) | D·AMR | §3.4, §6.2 |
| 4 | 시험용 구성(라이다 0.06 m, AMCL 반 칸 보정, `amcl_profile_v1`, 연결부 `dock_mode nav2`)의 운영 반영 여부 | D·팀 결정 | §3.1 |
| 5 | GUI 시험 F1~F5 갱신, F4 실제 화면 확인 | D | §4 |
| 6 | 창고 월드에 탑뷰 카메라 추가 후 D 탑뷰 표시 확인 | 월드·C, 확인 D | §5.2 |
| 7 | paho-mqtt 2.x 환경에서 GUI의 E 상태(물류 관제) 표시 검증 | D | §5.2 |
| 8 | 실제 모드 물류 관제 화면의 창고 지도 데이터 경로 | D | §5.1 |
| 9 | 연결부 VDA state 주기와 E 끊김 기준(3 s/5 s) 정합 | AMR·E | §6.3 |
| 10 | A 놓는 점 ↔ C 물류 배치 연결 | A·C 연동 문제(물류 어댑터 담당 미확정) | §6.1 |
| 11 | GUI 관찰: RUNNING 중 START 버튼 활성 모양, 포트 입력칸 5자리 잘림, 「Gazebo 화면 원본」 잘림, 「자리」 배지 문구 | D | §5 |

## 8. 실행 ID·원자료 위치

| 실행 | 기준 | 원자료(Git 제외, 작업 PC) |
|---|---|---|
| 주행 `20261208_100852`, `20261208_101502`, `20261208_101756` | `e1abcfb`, 도메인 94 | `outputs/warehouse_slam_v1/nav2/runs/<ID>/`, 요약 `outputs/integration_20261208/d_nav/`, 독립 재계산 `outputs/integration_20261208/d_nav/tester/` |
| 회귀 S1~S3 | `e1abcfb` | `outputs/integration_20261208/d_offline/` |
| GUI 하네스 `run_v12` | `e1abcfb` | `outputs/integration_20261208/d_gui/` |
| 전체 실시간 `20261208_102916`·`103403`(Nav2 탐색 실패, 무효), `104708`(브로커 권한 실패, 무효), **`104750`(유효)** | `4b03d25` 스냅샷 | `outputs/integration_20261208/project_live/runs/<ID>/` |
| GUI 실연결 run1·run2 | `4b03d25` 스택 | `outputs/integration_20261208/project_gui/live/` |
| 2단계 비실시간 회귀 | `4b03d25` 스냅샷 | `outputs/integration_20261208/project_offline/`(`SUMMARY.md`) |

저장소에서 바로 볼 수 있는 근거: [warehouse_slam_v1 RESULT](../../evaluation/logistics/map_coords/warehouse_slam_v1/RESULT.md), [nav2 README](../../evaluation/logistics/map_coords/warehouse_slam_v1/nav2/README.md), [nav2 RESULT](../../evaluation/logistics/map_coords/warehouse_slam_v1/nav2/RESULT.md), [keepout 메모](../../evaluation/logistics/map_coords/warehouse_slam_v1/keepout/KEEPOUT_NOTES.md), [D 지도·좌표 상세설계](D담당_지도_좌표_상세설계.md), [D GUI·TCP 상세설계](D담당_GUI_TCP_상세설계.md), [dashboard-client 안내](../../dashboard-client/README.md).

## 9. 12/10 부록 (D 10일차 시험, 12/8과 별개)

**상태: 마감판(2026-12-10, 09:43 기록까지).** 이 절에는 `outputs/d_day10/`의 기록에서 D가 다시 읽어 확인한 것만 적습니다. run1~run3과 마지막 비실시간 회귀는 끝난 기록입니다. 모두 이동 로봇 단독 격리 시험이며, **운영 배포 검증이 아닙니다**(§9.2 마지막 줄). E 전체 통합시험은 실행하지 않았습니다. 위 §1~§8(12/8)의 결과는 이 절의 근거로 쓰지 않습니다. 12/9 이전 시험과 앞으로 할 시험도 「관측」으로 적지 않습니다.

- 시험 계획: [D 지도·좌표 상세설계 §10 「12/10 도킹 시험 개선안」](D담당_지도_좌표_상세설계.md). 그 절의 구성 A2·단계 P0~P7·판정 이름(PASS/FAIL/UNVERIFIED)을 씁니다.
- 받은 요청 답장: [D 협업 요청 초안](D담당_협업_요청_초안.md) 「⑪ 12/10 받은 요청 정리와 답장」. o1 회차를 A·B에 알리는 미발송 글은 같은 문서 「⑫ 12/10 격리 시험 o1 회차」에 있습니다.
- 원자료(Git 제외): `outputs/d_day10/`. 시험은 tester1이 했고, 아래 숫자는 D가 `run1/evidence_o1/raw_truth.csv`·`raw_tf.csv`·`actions.jsonl`, `run1/s0_launch.log`, `run1/rec/mqtt.log`에서 다시 계산했습니다.

### 9.1 시험 구분 — 대역 VDA order이고 E 전체 통합시험이 아님

| 구분 | 이번 run1 o1 | E 전체(FULL) 통합시험 |
|---|---|---|
| order를 낸 쪽 | **시험이 MQTT로 직접 넣은 대역 order**(`outputs/d_day10/orders/o1_cell1_pick.json`, `orderId` `t1-d10-o1-cell1-pick`, node `CELL_1` 하나에 pick `pallet_p1`) | E `central_agent`가 계획해서 냄 |
| E 실행 | 띄우지 않음(`run1/s0_launch.log`에 `central_agent` 프로세스 없음) | 실행 |
| 팔·분류·카메라 | 없음 | 있음 |
| 이 부록에서 | 관측 | **결과 없음.** 이 부록에 E 전체 통합시험 기록은 없음 |

### 9.2 run1 실행 조건

| 항목 | 값 | 근거 |
|---|---|---|
| 실행 파일 | `scripts/integration_stack.launch.py`. 통합 실행 폴더 `logs/integration_20261210_092201` | `run1/s0_launch.log` 3행 |
| 설치본 | 격리 overlay `outputs/d_day10/overlay`(`eyetoarm_amr`·`central_agent`를 작업 트리 `robot_ws/src`에서 빌드, 09:20). 그때 HEAD는 `6b3ff83`이지만 **정확한 빌드 커밋은 기록에 없음** | `overlay/log/build_*/events.log` |
| 격리 | tester1 전용 네트워크 이름공간, `ROS_DOMAIN_ID` 173, `SUBNET` 탐색, `GZ_PARTITION` `d_day10_t1` | `runner/ns.sh` |
| MQTT | 실행 파일이 띄운 브로커는 시작하자마자 죽음(exit 1, 「Error setting groups whilst dropping privileges」). 그래서 시험 측 브로커 `127.0.0.1:18839`를 따로 띄움 | `s0_launch.log` 8~9행, `runner/mosquitto_18839.conf` |
| 지도·AMCL | 원본 지도 `sort_warehouse_racks_v1.yaml`(반 칸 보정 없음), AMCL은 `amcl_profile_v1` 값(`alpha1` 0.05·`sigma_hit` 0.05·`max_beams` 181)이고 입력 `scan` | `run1/s1_health.txt`, `run1/integration_run_dir/amr_nav2_params.yaml` 4·20·31·40행 |
| costmap·충돌 감시 | 입력 `scan_filtered`, 전역 `keepout_filter`, 지역 필터 없음 | 같은 params 149·181·352행, `s1_health.txt` |
| 연결부 | `drive_mode: graph`, `route_layout_file` = 후보 `candidate_layout.yaml`, `map_id` `sort_warehouse_racks_v1`, 정밀 도착 BT 켬, 도킹 nav2 | `integration_run_dir/amr_nodes.yaml`, `run1/conn.log` |
| 배치·진입 | D 창고 후보, 셀 **y 방향 진입**(D-20 서쪽 +x는 반영 안 함) | `candidate_docks.yaml` |
| 월드·파레트 | 통합 실행 월드 사본, `pallet_p1` (0.16, −0.50, 0)·`pallet_p2` (0.16, 0.50, π) | `integration_run_dir/sort_warehouse_racks_integration.sdf` 272행, `s1_health.txt` |
| 로봇 시작 | (−2.975, 1.000, 0) | `s1_health.txt` |
| 시뮬 배율 | 기록 구간 sim 177.552~414.014 s(236.5 s) / 벽시계 241.4 s → 약 0.98 | `evidence_o1/raw_truth.csv` |
| 계획서 구성과 비교 | 실행 파일·지도·AMCL·스캔은 **A2**와 같음. 그러나 overlay 설치본, 시험 측 브로커, E 없음, 대역 order라서 계획서 기준으로 **운영 판정 자격 없음**(시험용 구성) | 상세설계 §10 「구성 구분과 운영 판정 자격」 |

### 9.3 run1 시작 상태 (S1, 09:22:51) — 관측

- lifecycle 9개 active: `map_server`·`amcl`·`controller_server`·`planner_server`·`bt_navigator`·`docking_server`·`filter_mask_server`·`costmap_filter_info_server`·`collision_monitor`.
- `/scan` 9.520 Hz, `scan_filtered` 9.992 Hz.
- `lift` 노드가 떠 있고 `load_state`는 `{"attached": false, "pallet_id": null, "lifted": false}`.
- `docking_server`가 `candidate_docks.yaml`에서 도킹 자리 5개를 읽음(`s0_launch.log` 326~327행).
- AMCL·TF·Gazebo 정답이 모두 (−2.975, 1.000, 0)이었습니다. 생성 자세를 초기 자세로 준 결과일 뿐이고, 위치 찾기 정확도의 근거는 아닙니다.
- **판정(P0):** PASS. 다만 시험용 구성입니다(위 표 마지막 줄).

### 9.4 run1 o1: `CELL_1` pick — 셀 직선에서 실패 (관측)

시각은 KST 벽시계이고 괄호 안은 sim 시각(s)입니다. 자세는 Gazebo 정답이며 x·y는 m, yaw는 도(°)입니다.

| 시각 | 사건 | 값 | 근거 |
|---|---|---|---|
| 09:24:40.150 | order 받음, state `driving` | `CELL_1-pick` WAITING | `rec/mqtt.log` |
| 09:24:40 (≈153.6) | 연결부 길 | 「그래프 위치 모름: AMCL (−2.98, 1.00) → 가까운 통로 node AISLE_L_F」. 길 `AISLE_L_F → AISLE_B_L → TP_SHIP_1 → TP_SHIP_2 → AISLE_R_F → AISLE_R_E → TP_CELL_1 → PRE_CELL_1` | `conn.log` |
| ~ (228.08) | `TP_CELL_1`까지 navigate | 7개 navigate 모두 SUCCEEDED 상태가 기록됨. 이 가운데 첫 목표(수락 sim 153.75)는 기록기가 `/clock`을 받기 전에 재전달된 줄(`recv_sim_t` 0)로만 남아 끝 시각이 없고, 나머지 6개는 sim 시각과 함께 SUCCEEDED. 길(node 7개)은 `conn.log`의 「그래프 길」 줄로 확인. 마지막 `TP_CELL_1`은 정밀 도착 BT | `evidence_o1/actions.jsonl`, `conn.log` |
| (228.06) | `TP_CELL_1` 도착 판정 때 | 정답 (0.1322, −3.6842, 89.48°). node (0.16, −3.75)와 차 0.071 m(x −0.028, y +0.066). TF − 정답 0.0395 m·−0.45°(**아직 도는 중의 표본 하나**, TF stamp에 가장 가까운 정답과 비교. 정지 뒤 고정 창을 쓰는 N1 기준 0.03 m·2°와 직접 비교하지 않음) | `raw_truth.csv`, `raw_tf.csv` |
| (228.06→228.5) | 도착 판정 뒤에도 회전 | 89.48° → **97.96°**(+8.5°) | `raw_truth.csv` |
| 09:25:57.96 (229.03) | 연결부 회전 명령 | 「멈춘 뒤 AMCL 방향 98.5° → 줄 방향 90.0°, 상대 −8.5°」. `spin` −0.15 rad, 0.5 s 뒤 「spin completed successfully」 | `s0_launch.log` 496~499행 |
| (229.03→≈230.0) | 실제 회전 | 97.96° → **79.80°**(−18.16°, 명령보다 약 9.7° 더 돎). 이후 끝날 때까지 79.80°로 그대로 | `raw_truth.csv` |
| 09:25:58.47 (229.54) | `drive_on_heading` 2.600 m 시작 | 시작 정답 (0.1321, −3.6847, 87.13°)(아직 도는 중), TF − 정답 0.0050 m·0.80° | `s0_launch.log` 500행 |
| 09:26:02.97 (≈234.0) | 충돌 감시 | 「Robot to approach for 1.2 s away from collision」. 그때 정답 (0.208, −3.262) | `s0_launch.log` 501행 |
| 09:26:50.67 (281.56) | 직진 시간 초과 | 「Exceeded time allowance … drive_on_heading failed」. 정답 (0.2969, −2.7674, 79.80°): 2.6 m 가운데 0.917 m 감, x는 0.132 → 0.297(**+0.165 m, 벨트 쪽**). TF − 정답 0.0212 m·0.51° | `s0_launch.log` 503~505행, `raw_truth.csv`, `raw_tf.csv` |
| 09:26:50.686 | VDA state | `NODE_UNREACHABLE`(CRITICAL) 「주행 실패: edge TP_CELL_1→PRE_CELL_1 drive 실패, 셀 직선 구간: 다시 시도 안 함: drive_on_heading: drive_on_heading 2.600 m 실패: error_code=721 TIMEOUT (상태 6)」, `CELL_1-pick` FAILED | `rec/mqtt.log` |
| 끝까지 | 파레트 | `pallet_p1`·`pallet_p2`는 처음 자리 그대로(최대 dz 0.0 m) | `evidence_o1/d10_analyse.txt` |

- TF − 정답은 같은 sim 시각에서 비교했습니다(TF stamp에 가장 가까운 정답 표본, 차 ≤ 0.013 s).
- 정답 기록은 order보다 늦게 시작했습니다(`evidence_o1`는 sim 177.552부터, `rec/truth.csv`는 137.862부터). 그래서 `AISLE_L_F`~`TP_SHIP_*` 구간은 `evidence_o1`에 없습니다.
- `d10_analyse.txt`의 「정지 구간」 node 이름(`AISLE_R_F` 등)은 분석기가 가장 가까운 node를 붙인 것입니다. 실제 정지 위치와 맞지 않아 이 표에는 쓰지 않았습니다.

**실패 단계와 판정.**

| 단계(계획서) | 판정 | 사유 |
|---|---|---|
| P0 시작 관문 | PASS(시험용 구성) | §9.3 |
| P1 `PRE_CELL_1` 도착 | **FAIL** | `TP_CELL_1 → PRE_CELL_1` 셀 직선 2.6 m에서 시간 초과, `PRE_CELL_1`에 가지 못함 |
| P2 빈 도킹 ~ P5 빠져나오기 | UNVERIFIED (`NOT_REACHED`) | 앞 단계 실패 |
| 셀 진입 직선 한계 ①② | UNVERIFIED (`NOT_REACHED`) | 셀 직선(`PRE_CELL_1` → `CELL_1`)까지 가지 못함. 실패한 구간은 그 앞의 `TP_CELL_1` → `PRE_CELL_1`임 |

D 해석(확인 안 됨): 도착 판정 뒤의 관성 회전(+8.5°)과 회전 넘침(−18.16°)으로 직진 방향이 줄에서 10.2° 틀어졌습니다. `drive_on_heading`은 방향을 고치지 않으므로 벨트 쪽으로 밀렸고, 충돌 감시 감속에 걸려 시간 안에 못 간 것으로 봅니다. 감속을 일으킨 장애물이 벨트였는지, 실제로 닿았는지는 확인하지 않았습니다.

### 9.5 run1 o1 뒤 진단 주행 (o1 결과 아님, tester1 진단)

| 시각 | 내용 | 근거 |
|---|---|---|
| 09:28:03~09:28:34 (357.6~383.3) | 정밀 도착 BT로 `navigate_to_pose` `PRE_CELL_1` (0.16, −1.15) → `error_code` 208, ABORTED | `run1/s2b_nav_pre_cell1.txt`, `actions.jsonl` |
| 같은 구간 | planner 「Failed to create plan with tolerance of: 0.500000」 반복(출발 (0.29, −2.75) 등), 복구 동작 spin 1.57 rad·backup·wait | `s0_launch.log` 508행부터 |
| 끝 (414.0) | 정답 (0.6061, −2.7363, −78.19°). x가 벨트 판 x 0.45(상세설계 §6.4)보다 +x 쪽 | `raw_truth.csv` |
| 09:29:05 | run1 멈춤. 시험 측 메모 「robot stuck under conveyor」 | `outputs/d_day10/progress.txt` |

컨베이어 아래 끼임은 시험 측 메모이고, D는 접촉을 따로 확인하지 않았습니다. 확인한 것은 위의 정답 위치뿐입니다.

### 9.6 run2: 정답 출발 자세에서 `PRE_CELL_1`로 바로 `navigate_to_pose` (진단, 연결부·길 그래프를 거치지 않음)

**조건.** 실행 파일 `integration_stack.launch.py`(통합 실행 폴더 `logs/integration_20261210_092948`), `GZ_PARTITION` `d_day10_t2`, 도메인 173이며 나머지는 run1과 같은 설치본·지도·AMCL·스캔 설정입니다. 시작 상태(S1, 09:30:35)는 lifecycle 9개 active, `/scan` 9.895 Hz, `scan_filtered` 8.941 Hz, `load_state` attached false, AMCL·TF·정답 모두 생성 자세 (−2.975, 1.000, 0)였습니다(`run2/s1_health.txt`). 시험 측이 VDA order 없이 정밀 도착 BT로 `PRE_CELL_1` (0.16, −1.15, +π/2)에 `navigate_to_pose`를 직접 보냈습니다. 연결부의 길 그래프·셀 직선·도킹을 거치지 않으므로 **o1 재시험이 아니고**, 계획서 단계 판정에도 넣지 않습니다. 증거 기록은 order 전에 시작했습니다(`run2/evidence/meta.json` start_wall 09:30:24, 정답 sim 29.903~266.372 s, 모델마다 14 202행).

| 시각(KST, sim s) | 사건 | 값 | 근거 |
|---|---|---|---|
| 09:31:49 (108.43) | 목표 받음 | 정답 출발 (−2.975, 1.000, 0°) | `run2/evidence/actions.jsonl`, `raw_truth.csv` |
| (≈118.5~157.6) | 셀 서쪽에서 멈춤 | 정답 약 (−0.33, −0.61, −54.4°). 직선으로 대각 접근했고 길 그래프 경로가 아님 | `raw_truth.csv` |
| 09:32:08~09:33:34 | 진행 못 함 | controller 「Failed to make progress」 8회, 복구 동작 spin 1회·wait 1회·backup 1회, 충돌 감시 「approach」 여러 번 | `run2/s0_launch.log` 398~555행 |
| (163.6) | `pallet_p1` 처음 움직임 | (0.160, −0.500, 0°) → (0.168, −0.494, 1.8°). 그때 로봇 정답 (−0.301, −0.630) | `raw_truth.csv` |
| (≈188~218) | `pallet_p1` 크게 밀림 | 로봇이 (−0.22, −0.68)에서 (−0.07, −1.19)로 가는 동안 파레트가 (0.178, −0.521, 8.2°) → (0.046, −0.820, **57.0°**) | `raw_truth.csv` |
| 09:33:39 (217.91) | Nav2 결과 | 「Reached the goal!」·「Goal succeeded」, `error_code` 0, **SUCCEEDED** | `run2/s0_launch.log` 567~568행, `run2/s2_nav_pre_cell1.txt` |
| 끝 (266.39) | 실제 자세 | 정답 (−0.070, −1.186, 93.27°): `PRE_CELL_1`에서 **0.233 m**(x −0.230). 같은 시각 TF (0.158, −1.188, 93.18°) → TF − 정답 **0.228 m** | `raw_truth.csv`, `raw_tf.csv` |
| 끝까지 | 도킹·들기 | `dock_robot` 호출 없음(`actions.jsonl`에 `navigate_to_pose`·`follow_path`만 있음), `load_state` 변화 없음, `pallet_p2`는 그대로 | `actions.jsonl`, `tester2_final/an_run2_093704.stdout` |
| 09:34:28 | run2 멈춤 | 시험 측 메모 「pallet_p1 pushed by direct nav」 | `progress.txt` |
| 멈출 때 | 종료 오류 | SIGINT 뒤 노드들 exit −2·Python traceback, 그리고 **gazebo 「Segmentation fault (core dumped)」**(종료 중) | `s0_launch.log` 588~855행 |

- 파레트 이동 합계: 위치 0.340 m(dx −0.114, dy −0.320), yaw +57.0°. 파레트는 로봇이 바로 옆에 있을 때 움직였습니다. 접촉면이나 접촉 순간은 따로 확인하지 않았습니다.
- **D 해석(확인 안 됨):** Nav2는 TF 기준으로 목표에 닿았다고 판정했지만, 실제로는 0.23 m 떨어진 곳에 있었습니다. 위치 찾기가 0.228 m 틀린 상태에서 「성공」을 낸 것이고, 그 오차가 파레트와 엉킨 뒤에 커졌는지는 따로 보지 않았습니다. 이 회차는 Nav2 「SUCCEEDED」만으로 도착을 믿으면 안 된다는 근거입니다.
- 독립 재분석: `tester2_final/an_run2_093704.stdout`(분석기 `d10_evidence` 2판, git `6b3ff83`)의 파레트 시작·끝 값과 첫 이동 sim 163.621이 위와 같습니다.

### 9.7 run3: `TP_CELL_1`에서 생성, 대역 VDA o1(`CELL_1` pick)·o2(`SHIP_1` drop)

**조건.** run1과 같은 실행 파일·설치본·지도·AMCL·스캔 설정이고, `GZ_PARTITION` `d_day10_t3`입니다. 다른 점은 로봇을 **`TP_CELL_1` (0.16, −3.75, +π/2)에 생성**한 것입니다. AMCL 초기 자세도 같은 값이어서 출발 위치·방향 오차가 0입니다. 그래서 run1에서 실패한 길(시작 자리 → `TP_CELL_1`, 회전)을 건너뛴 **유리한 출발**입니다. 시작 상태(S1, 09:35:35)는 lifecycle 9개 active, `/scan` 10.002 Hz, `scan_filtered` 8.046 Hz, `load_state` attached false입니다(`run3/s1_health.txt`). 증거 기록은 order 전에 시작했고(09:35:23), 기록 판(분석기 `d10_evidence` 2판, git `6b3ff83`)이 `run3/evidence/meta.json`에 있습니다. `run3/evidence/d10_analyse.txt`는 09:37:20에 만든 것이라 **o1만** 담고 있어서, o2는 `run3/mqtt.log`·`run3/s0_launch.log`·`raw_truth.csv`로 확인했습니다.

**o1 `t1-d10-r3-o1-cell1-pick` — 도킹·붙이기·들기 성공 (관측).** 시각은 KST, 괄호 안은 sim s입니다.

| 시각 | 사건 | 값 | 근거 |
|---|---|---|---|
| 09:36:35 (94.5) | order 받음 | 길 `TP_CELL_1 → PRE_CELL_1`, 회전 생략(상대 −0.0°가 2.0° 미만) | `run3/conn.log`, `s0_launch.log` 387~397행 |
| 09:36:35~09:37:02 | 셀 직선 `drive_on_heading` | 성공(26.4 s 벽시계). 도킹 시작 순간 정답 (0.160, −1.1449, 90.0°)로 `PRE_CELL_1`에서 5.1 mm. 시험 측 보고(`outputs/d_day10/REPORT.md` 27행)의 PRE 끝 판정 값은 (0.1600, −1.1466, 90.00°), 앞뒤 +3.3 mm·옆 0·yaw 0, TF − 정답 0.011 m·−0.14°(뽑은 시각이 달라 두 값을 함께 적음) | `s0_launch.log` 398~399행, `raw_truth.csv` |
| 09:37:02~09:37:08.8 (120.94~127.64) | `dock_robot` `CELL_1` | 처음 약 0.38 s 「Lost detection or did not detect」 19줄 → 「파레트 새로 잡음」 → 「Docking was successful!」. 액션 SUCCEEDED | `s0_launch.log` 400~425행, `evidence/actions.jsonl` |
| 끝 자세 | 정답 − 자리·파레트 | 받은 끝 시각: 앞뒤 −17.7 mm·옆 −0.5 mm·−0.122°. **+1 s 보간(판정 값): 앞뒤 −7.7 mm·옆 −0.5 mm·−0.121°**. TF − 정답 0.0145 m·0.195° | `evidence/d10_analyse.txt` |
| 09:37:10.1~09:37:11.1 | 붙이기·올림 | 「pallet_p1 플러그인 더함」, 「pallet_p1 붙임·올림(도킹 신호 확인)」. VDA `loads` `pallet_p1`(09:37:10.13), `CELL_1-pick` FINISHED(09:37:11.06) | `s0_launch.log` 426~432행, `run3/mqtt.log` |
| 들린 높이 | 정답 `pallet_p1` z | 처음 올라간 sim 128.947, 분석 구간 최대 +0.0489 m, 그 뒤 관측 약 +0.050 m. `pallet_p2`는 그대로 | `d10_analyse.txt`, `raw_truth.csv` |

계획서 기준 판정(시험용 구성, 1회):

- P2: 끝 자세가 옆 ±0.02 m·앞뒤 ±0.03 m·±3° 안이라 **PASS**. 다리 통과식과 다리 겹침은 이 분석에 없어 **UNVERIFIED**(`NO_EVIDENCE`)입니다.
- P3: **PASS**. 「들기 뒤 5 s 동안 상대 자세 변화」는 계산하지 않았지만, o2 동안 파레트와 로봇의 상대 yaw가 −89.88°로 계속 같았습니다.

**o2 `t1-d10-r3-o2-ship1-drop` — 실은 채 출발, 통로에서 실패 (관측).** order는 node `CELL_1`(동작 없음) → `SHIP_1`(drop `pallet_p1`)입니다.

| 시각 | 사건 | 값 | 근거 |
|---|---|---|---|
| 09:37:46.9 | order 받음, `driving` | 연결부 「그래프 길 CELL_1: CELL_1 → TP_CELL_1 → PRE_CELL_1」 | `s0_launch.log` 433행, `mqtt.log` |
| 09:37:46.9~09:38:19.9 | 뒤로(backup) 1 | 성공. 정답 (0.1605, −0.5077) → (0.1536, −3.7609), 파레트가 같이 옴(z 0.049) | `s0_launch.log` 434~436행, `raw_truth.csv` |
| 09:38:20.7~09:38:46.9 | 앞으로 `drive_on_heading` | 회전 생략(−0.5°), 성공. 정답 (0.1591, −1.1751) = `PRE_CELL_1` 근처까지 다시 들어감. VDA `lastNodeId`는 `CELL_1` 그대로 | `s0_launch.log` 438~442행 |
| 09:38:46.9 | 다음 길 | 「그래프 길 SHIP_1: CELL_1 → TP_CELL_1 → AISLE_R_E → AISLE_R_F → TP_SHIP_2 → TP_SHIP_1 → PRE_SHIP_1」 | `s0_launch.log` 443행 |
| 09:38:46.9~09:39:20.1 | 뒤로(backup) 2 | 성공. 끝 정답 (0.1522, **−4.2677**): `TP_CELL_1`(y −3.75)보다 0.52 m 더 뒤 | `s0_launch.log` 444~446행, `raw_truth.csv` |
| 09:39:20~09:39:39 (258.25~277.37) | navigate 1 | planner 「Aborting handle」 여러 번, 복구 동작 spin·wait·backup 뒤 SUCCEEDED. 그때 정답 (0.007, −3.203, 56.4°) | `s0_launch.log` 449~504행, `actions.jsonl` |
| 09:39:39~09:42:38 (277.38~455.93) | navigate 2 | controller 「Failed to make progress」 반복, spin 「Exceeded time allowance」 실패, wait·backup 반복 → ABORTED | `s0_launch.log` 517행~끝, `actions.jsonl` |
| 09:42:38.229 | VDA state | `NODE_UNREACHABLE`(CRITICAL) 「주행 실패: edge AISLE_R_E→AISLE_R_F navigate 실패: Nav2 상태 6, error_code=105」, `SHIP_1-drop` **FAILED**, `loads` `pallet_p1` 그대로 | `run3/mqtt.log` 483~484행 |
| 09:42:42 | o2 끝(시험 측 메모) | | `progress.txt` |
| 마지막 표본 (sim 487.60) | 최종 상태 | 로봇 정답 (0.2775, −3.2554, 41.3°), `pallet_p1` (0.283, −3.250, z 0.050, −48.6°)로 **든 채 남음**, `pallet_p2` 그대로 | `raw_truth.csv` |

- 실은 채 셀 직선을 지나간 구간(09:37:46.9~09:39:20.1, y가 벨트 받침 범위 −3.02~−0.5 안인 표본)에서 로봇 정답 x는 0.152~0.1605, yaw 차는 ≤ 0.12°였습니다. 상세설계 §10 「셀 진입 직선 한계」의 ② 여유는 최소 0.019 m, ①은 0.049 m입니다. 계획서 P4의 「`SHIP_1`에서 실어 와 `CELL_1`로 들어감」과는 다른 동작이고, 1회입니다.
- **판정(계획서 기준, 시험용 구성):** P4 실은 주행 **FAIL**(`AISLE_R_E → AISLE_R_F`). P4 내려놓기·`HZ_CELL_1` 잠금은 UNVERIFIED(`NOT_REACHED`, 이 order에는 셀 구역 진입이 없음). P5 빠져나오기는 동작(뒤로 두 번)은 됐지만 계획서 P5 기준(파레트 내려놓은 뒤 빈 로봇)과 다른 상황이라 판정하지 않습니다.
- **D 해석(확인 안 됨):** 첫 node `CELL_1`에 이미 서 있는데도 연결부가 `TP_CELL_1`로 물러났다가 `PRE_CELL_1`까지 다시 들어갔고, 두 번째 뒤로 가기는 `TP_CELL_1`을 0.52 m 지나쳤습니다. 이것이 그 뒤 통로 navigate 실패와 이어지는지는 따로 보지 않았습니다.

### 9.8 비실시간 점검 (로그 끝 줄만 인용)

로그에 실행 명령과 대상 시험 목록이 남아 있지 않아, 파일 이름과 끝 줄 결과만 적습니다.

| 로그 (`outputs/d_day10/`) | 결과 |
|---|---|
| `graph_checks.log` | 후보 그래프 `graph_tools check` OK(node 21·edge 40, `sort_warehouse_racks_v1`), 강의실 운영 그래프 OK(node 18·edge 34, `sort_classroom_v1`), `wh_nav2_v1.py check` RESULT OK(KNOWN 4: 셀 자리 ↔ 접근점·접근점 → 회전 지점), exit 0 |
| `node_grid_check.log` | node 21개 가운데 2개 표시: `CELL_1`·`CELL_2` `keepout_min5x5=0`(나머지 254). 이 값이 무엇을 뜻하는지는 이 부록에서 판정하지 않음 |
| `pytest_d_core_plain.log` | 172 passed, 21 skipped |
| `pytest_d_core_ros.log` | 195 passed, 1 skipped(`PlaceTable` 없이 빌드된 인터페이스) |
| `pytest_place_target_runtime_ros.log` | 15 passed(「PlaceTable ok」, domain 215) |
| `pytest_ae_dock_config_ros.log` | 182 passed, 2 skipped(`eyetoarm_amr` 미설치 1, `EYETOARM_VDA_SCHEMA_DIR` 없음 1) |
| `pytest_precise_arrival_launch_overlay.log` | 4 passed |
| `pytest_d10_evidence_plain.log` | 3 passed(분석기 `d10_evidence` **1판** 시험. 2판 시험·창고 전체 시험 수와 섞지 않음) |
| `tester2_final/pytest_d_core.log`(09:36, 최종) | 191 passed |
| `tester2_final/pytest_place_target_runtime.log`(09:37, 최종) | 15 passed |
| `tester2_final/pytest_ae_dock.log`(09:36, 최종) | 183 passed, 1 skipped(`EYETOARM_VDA_SCHEMA_DIR` 없음) |

- **마지막 회귀(최종, `outputs/d_day10/tester2_final/`):** D 핵심 `pytest_d_core.log` 191 passed + `PlaceTable` 실행 `pytest_place_target_runtime.log` 15 passed(09:37:40) + A·E 도킹 설정 `pytest_ae_dock.log` 183 passed·1 skipped = **389 passed, 1 skipped, 0 failed**. 건너뛴 1개는 VDA 공식 스키마 사본 경로가 없어서입니다(`test_under_pallet.py:126`).
- 아래 두 줄은 그보다 앞선 회차의 숫자이며, 최종 숫자와 섞지 않습니다.
- 앞선 회차(09:22~09:31) 기준선: D 핵심 ROS 195 passed·1 skipped, `PlaceTable` 다시 돌린 것 15 passed, A·E 도킹 설정 182 passed·2 skipped, 실행 파일 overlay 다시 돌린 것 4 passed. 이 수는 위 `outputs/d_day10/pytest_*.log` 끝 줄과 같습니다.
- 앞선 회차와 최종 회차의 숫자 차이(195/1 → 191, 182/2 → 183/1)는 대상과 명령이 기록에 없어 이유를 판정하지 않습니다. 비실시간 시험이 통과했다는 것은 Gazebo 동작이나 운영 배포를 검증했다는 뜻이 아닙니다.
- VDA 공식 스키마 사본 경로(`EYETOARM_VDA_SCHEMA_DIR`)가 없어 건너뛴 시험(`test_under_pallet.py:126`)은 두 회차 모두에 남아 있습니다.

### 9.9 대기와 실행 안 한 것

| 항목 | 지금 상태 |
|---|---|
| run2 | 끝남(§9.6) |
| run3 | 끝남(§9.7). o1 성공, o2 실패 |
| 마지막 회귀 | 끝남(§9.8, 389 passed·1 skipped·0 failed) |
| 시험 측(tester1) 종료 보고 | `outputs/d_day10/REPORT.md`(52행). 시험 프로세스 정리 완료. 「지금 그대로는 E·FULL end-to-end를 재현할 수 없다」는 시험 측 판단(46~47행)은 판단이며 이 부록의 관측이 아님 |
| E 전체(FULL) 통합시험 | **실행 안 함.** run1~run3은 E 없이 대역 order로 돌린 이동 로봇 단독 시험 |

**12/10 단계별 결과 요약 (계획서 P0~P5, 모두 시험용 구성·회수 1).**

| 단계 | 결과 | 회차 |
|---|---|---|
| P0 시작 관문 | PASS 3/3 | run1·run2·run3 |
| P1 접근점(`PRE_CELL_1`) 도착 | run1 o1 FAIL(셀 직선 시간 초과), run3 PASS(`TP_CELL_1` 정확한 자세에서 출발, 3.3~5.1 mm). run2 직접 주행은 판정에 넣지 않음(Nav2 성공 응답, 실제 0.233 m) | §9.4·§9.6·§9.7 |
| P2 빈 도킹 `CELL_1` | PASS 1/1(앞뒤 −7.7 mm·옆 −0.5 mm·−0.12°), 다리 통과식 UNVERIFIED | run3 |
| P3 들기 | PASS 1/1(z 분석 구간 최대 +0.0489 m, 그 뒤 관측 약 +0.050 m) | run3 |
| P4 실은 주행 | FAIL 0/1(`AISLE_R_E → AISLE_R_F`, 105) | run3 o2 |
| P4 내려놓기·잠금, P5 | UNVERIFIED(`NOT_REACHED`) | |
| `SHIP_1` 도킹·들기 | 12/10 실행 안 함 | |

**12/11 들어가기 조건 (D 제안).** ① 실은 주행 실패(105)와 o2 길 되돌기·뒤로 지나침의 원인을 연결부·Nav2 로그로 가른 뒤에 다시 돌림. ② 출발을 `TP_CELL_1` 생성이 아니라 길 그래프 주행으로 하고, run1의 회전 넘침(§9.4)을 함께 봄. ③ 도착 판정을 Nav2 결과만으로 하지 않고 정답·TF로 대조함(run2). ④ 12/10 결과는 모두 1회·시험용 구성이므로, 상세설계 §10의 반복 횟수와 A2 자격 조건을 채우기 전에는 운영 검증으로 쓰지 않음.

### 9.10 12/11로 넘길 것

| # | 항목 | 담당·결정 | 근거 |
|---|---|---|---|
| 1 | 도착 판정 뒤 관성 회전(+8.5°)과 `spin` 넘침(명령 −8.5°, 실제 −18.16°). A B-24와 같은 현상인지 | A·B, D 기록 | §9.4, 협업 요청 ⑫ |
| 2 | 셀 직선 `drive_on_heading`이 열린 고리라 방향 오차가 옆 밀림이 됨(0.917 m에 +0.165 m). 닫힌 고리 직진이나 출발 전 방향 확인 | A(연결부)·B | §9.4 |
| 3 | 셀 진입 방향: 지금 후보는 y 방향. A D-20(서쪽 +x)은 D가 채택하지 않았고, 따로 비교할 대상 | D·A | 상세설계 §10 「진입 방향 대조」 |
| 4 | `TP_CELL_1` 도착 판정 때 TF − 정답 0.0395 m(회전 중 표본 하나). 다음 회차는 정지 뒤 고정 창(N1 방식)으로 다시 잼 | D·B | §9.4 |
| 5 | 실행 파일의 MQTT 브로커 권한 실패(exit 1) | 실행 파일 담당 | §9.2 |
| 6 | 증거 기록이 order보다 늦게 시작함. 다음 회차는 order 전에 기록을 시작 | 시험 측 | §9.4 |
| 7 | E 전체 통합시험(12/10 실행 안 함) | E·전원 | §9.9 |
| 8 | `node_grid_check`의 `CELL_1`·`CELL_2` keepout 표시가 무엇을 뜻하는지 | D | §9.8 |
| 9 | 내려놓기·`SHIP_1` 도킹·들기는 12/10에 한 번도 하지 않음. 도킹·들기는 run3 1회뿐 | D·A·B | §9.7 |
| 10 | run2: Nav2 SUCCEEDED인데 실제로는 `PRE_CELL_1`에서 0.233 m, TF − 정답 0.228 m. 도착 판정을 Nav2 결과만으로 하지 않음(정답·TF 대조) | D·B | §9.6 |
| 11 | run2: 그래프를 거치지 않은 직접 주행이 셀 서쪽에서 `pallet_p1`을 0.340 m·57° 밀어냄. 셀 둘레 keepout이나 진입 제한 | D·B | §9.6 |
| 12 | run2 종료 때 gazebo Segmentation fault(core dumped). 종료 절차 | 시험 측 | §9.6 |
| 13 | run3 o2: 실은 주행 `AISLE_R_E → AISLE_R_F` navigate 실패(Nav2 상태 6, `error_code` 105), `SHIP_1-drop` FAILED, 파레트를 든 채 (0.28, −3.25)에 남음 | A(연결부)·B(Nav2) | §9.7 |
| 14 | run3 o2: 이미 `CELL_1`에 있는데 `TP_CELL_1`로 물러났다가 `PRE_CELL_1`까지 다시 들어감, 두 번째 뒤로 가기가 `TP_CELL_1`을 0.52 m 지나침 | A(연결부) | §9.7 |
| 15 | run3은 `TP_CELL_1` 정확한 자세에서 출발했음. 길 그래프로 와서 도킹·들기를 하는 회차는 아직 없음 | D·시험 측 | §9.7 |
| 16 | P2 다리 통과식·다리 겹침 계산을 분석기에 넣음 | D | §9.7 |
