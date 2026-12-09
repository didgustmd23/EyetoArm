# D 담당 통합시험 결과 (2026-12-08)

문서 버전 1.1 · D 담당 정리 · 근거 실행 2026-12-08 10:06~11:35 KST

| 버전 | 날짜 | 내용 |
|---|---|---|
| 1.0 | 2026-12-08 | 1단계 D 시험(지도·좌표·주행, 회귀, GUI 하네스)과 2단계 전체 통합시험 중 D 관련 범위 |
| 1.1 | 2026-12-08 | 리뷰 반영: 내부 역할 명칭 제거, VDA 지연 시점 설명, A·C 연동 담당 표기, 탐색 방식 문장 분리 |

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
