# D 12/9 통합 전 점검 리허설 결과 (2026-12-09)

문서 상태: **최종판(6판)**. 모든 단계 판정을 적었습니다. 독립 검토에서 AMCL 조건 표기를 정정했습니다(§11).

**G5 관문 종합: 전체 통과 아님.** 2·4·5·6단계는 통과했습니다. 1단계는 팔 포함 기동이 실패하고 팔 없는 기동만 통과했습니다. 3단계는 **FAIL** 입니다: 네 번의 `SHIP_1` pick 시도(R3 2회, R4 2회) 모두 파레트를 들지 못했고, `CELL_1` 이동·내려놓기·잠금에 이르지 못했습니다. 12/10 에는 파레트 운반을 시연 대안에서 빼고, 분류는 고정 상자 경로를 씁니다(§9).

- 단계 정의: [D담당_지도_좌표_상세설계.md §10 「12/9(수) 통합 전 점검 리허설」](../../../../docs/design/D담당_지도_좌표_상세설계.md). 이 파일이 7단계(기록 저장)입니다.
- 12/8 결과: [D담당_통합시험_결과.md](../../../../docs/design/D담당_통합시험_결과.md)
- 표시: **관측** = 실제 실행한 값(원자료 경로를 적음). **미검증** = 실행하지 않았거나 근거가 없는 것. **시험용 구성** = 운영 설정이 아닌 사본으로 돌린 것.
- 원자료 `outputs/rehearsal_20261209/…`는 Git 제외 폴더(작업 PC)에 있습니다(§10).

## 0. 단계별 기준 코드

작업 브랜치(`codex/gui-tcp-gimbal`, 로컬 `fb7ddc0`)는 바꾸지 않았습니다. origin/main 은 2026-12-09 fetch 기준 `197a2c9`(PR #367)이고, 두 판의 D 파일(`config/logistics`·`evaluation/logistics`·`src/eyetoarm/logistics`·`tests/logistics`) 차이는 0입니다.

| 단계 | 돌린 코드 | 비고 |
|---|---|---|
| 1 전체 기동 R1·R2, 3 전체 운반 R3·R4 | origin/main `197a2c9` 임시 스냅샷(저장소 밖)과 그 빌드 | 월드는 고치기 전 D Nav2 생성기 출력(Sensors 2개). R3·R4 는 그중 하나를 손으로 지운 사본(§4) |
| 1 D 단독 기동, 3 D 단독 길 주행 | 로컬 작업 트리 `fb7ddc0` 의 스크립트·launch(`robot_ws/install` 빌드 판은 기록 안 함) | 월드만 다름: 1 은 `fb7ddc0` 월드, 3 단독은 R3·R4 와 같은 손으로 고친 `197a2c9` 생성 사본 |
| 2, 3 정적 점검 | 로컬 `fb7ddc0` 의 D 파일(= `197a2c9`) | |
| 4~6 | origin/main `197a2c9` 임시 스냅샷 + 전용 overlay | `495e4ce`(놓을 상자 표 연결)는 `197a2c9` 의 조상 |
| GUI 시험, 생성기 수정 | 로컬 `fb7ddc0` + 커밋하지 않은 변경 | §7 |

로컬 `fb7ddc0` 로봇 모델은 라이다 0.04 m 라 지도(0.06 m)와 맞지 않습니다. 모든 주행은 라이다 0.06 m 평가용 로봇 사본(`amr_lowdeck_lidar06`)으로 했습니다.

## 1. 12/8 근거 (요약)

| 시각 | 내용 | 결과 |
|---|---|---|
| 오전 10:06~11:35 | 창고 v1 주행(시험용 구성, `e1abcfb`) / 전체 통합 `20261208_104750`(`4b03d25`) | 접근점 6/6 기준 안(PRE_CELL_1 29.1 mm, 여유 0.9 mm) / 전체 통합 불통과: PRE_CELL_1 정밀 도착 실패, 도킹 미실행 |
| 오후 15:04~15:58 | 정밀 도착 비교(`outputs/precise_arrival_20261208/live/RESULT.md`) | 실제 도착은 B3 조합만 3/3(yaw 경계), 나머지 0/3. 모두 시험용 사본 설정 |
| 오후 16:16~16:34 | CELL_1 파레트 도킹(`outputs/d8_docking_20261208/live/RESULT.md`) | `dock_robot` SUCCEEDED 3/3, 끝 자세 기준 안, 다리 겹침 0, `t_dock` sim 6.85~6.90 s. 리프트·undock·내려놓기·다른 자리는 안 함 |

12/8 계획 항목: `docking.yaml` 은 만들지 않음(CELL_1 한 자리, 시험용 구성 실측뿐). edge `DRIVEN` 0개. `bin_thresholds.yaml` 은 입력 넷 중 `t_dock` 만 있어 만들지 않음. `HZ_CELL_1`·`HZ_CELL_2` 를 합칠지는 결정 기록이 없고 자리별로 쓰이는 중. B 실제 관측 → 놓는 목표는 미검증.

## 2. 2단계: 판·`mapId`·라이다 높이 — PASS

```bash
PYTHONPATH=src python3 -m eyetoarm.logistics.graph_tools check        # OK: node 18, edge 34, map_id sort_classroom_v1
C=evaluation/logistics/map_coords/warehouse_slam_v1
PYTHONPATH=src python3 -m eyetoarm.logistics.graph_tools --graph $C/nav2/candidate_graph.yaml --layout $C/nav2/candidate_layout.yaml check
                                                                     # OK: node 21, edge 40, map_id sort_warehouse_racks_v1
```

| 묶음 | 판 · `map_id` | 지도 `lidar_z` | 로봇(origin/main) |
|---|---|---|---|
| 강의실 운영 `config/logistics` | v0 · `sort_classroom_v1`(layout·graph) | 0.06 | 0.06 |
| 창고 후보(`status: CANDIDATE`) | v0 · `sort_warehouse_racks_v1`(layout·graph) | 0.06 | 0.06 |

`tests/logistics` 94 통과·1 skip, 창고 지도 QA 5/5, 창고 지도 md5(pgm `4a92043d…`, yaml `9bbe0cbe…`)는 12/8 과 같습니다. `docking.yaml`·`bin_thresholds.yaml` 은 없어서 대상이 아닙니다. 도구는 `map_id` 만 보므로 라이다 높이는 손으로 대조했습니다. 남은 표기 불일치(고치지 않음): 강의실 연결부 `amr_nodes.yaml` `map_id: map`(가안), 강의실 지도 머리 `lidar_z_status=A_draft_unconfirmed`, `candidate_layout.yaml` 「지도 아직 없음」 주석.

## 3. 경로 구분

| 판 | `graph_tools path SHIP_1 CELL_1` | 길이 | 쓰임 |
|---|---|---|---|
| 강의실 `sort_classroom_v1` | SHIP_1 → PRE_SHIP_1 → TP_SHIP → AISLE_M_B → AISLE_R_B → TP_CELL_1 → PRE_CELL_1 → CELL_1 | 20.185 m | 정적 점검만. 설계 문서 이름 경로와 같음 |
| 창고 후보 `sort_warehouse_racks_v1` | SHIP_1 → PRE_SHIP_1 → TP_SHIP_1 → TP_SHIP_2 → AISLE_R_F → AISLE_R_E → TP_CELL_1 → PRE_CELL_1 → CELL_1 | 11.385 m | 12/9 주행(§5) |

길이는 그래프 edge `length_m` 의 합이고, 두 그래프의 edge 는 모두 `length_source: STRAIGHT`(node 사이 직선)입니다. **주행으로 잰 값(`DRIVEN`)이 아닙니다.** 두 판 모두 잠금 edge `PRE_CELL_1__CELL_1`(`docking: true`, `zones: [HZ_CELL_1]`)와 연결부 `zone_lock` `HZ_CELL_1: [CELL_1]` 이 맞습니다(정적 PASS). 창고 판 파일은 모두 `CANDIDATE` 이고 운영 설정을 대신하지 않습니다.

## 4. 1단계: 월드·지도·Nav2 기동

| 실행 | 구성 | 결과 |
|---|---|---|
| R1 `r1_105042`(10:50) | 팔(UR5) 포함, 생성 월드(Sensors 2개) | **FAIL**. `sim.log`: UR5 하드웨어 초기화 뒤 `Scene already exists with name: scene` → `SensorsPrivate::WaitForInit()` 에서 Segmentation fault → gazebo **종료 코드 139**. 컨트롤러 spawner 들도 뒤이어 종료 |
| D 단독(10:57, `d_startup/`) | 팔 없음, `fb7ddc0` 월드(Sensors 0개 → 생성기가 1개 넣음), 도메인 189 | **PASS**. 시작부터 약 26 s 에 lifecycle 7개 active, `/scan` 9.993 Hz, 목표 보내지 않음, 정리 뒤 남은 프로세스 0 |
| R2 `r2_110134`(11:01) | 팔 없음, R1 과 같은 생성 월드 | **FAIL**. 같은 `Scene already exists`·`WaitForInit` Segmentation fault. E 에이전트 준비 시간 초과 |
| R3 `r3_110431`(11:04) | 팔 없음, Sensors 중복을 손으로 지운 월드 | 기동 **PASS**. lifecycle 11개 active(도킹·충돌 감시 포함), `scan_filtered` 9.955 Hz, E·연결부 준비 11:05:06 |

- R1·R2 와 R3 의 월드 차이는 Sensors plugin 수(2 → 1, `launch_evidence/world/world_fix.diff`)뿐입니다. 관측한 것은 R1·R2 가 같은 메시지·같은 함수에서 멈췄다는 것까지이며, 139 의 원인을 이 중복이라고 증명하지는 않았습니다.
- 생성기는 고쳤습니다(§7). 고친 생성기 출력으로 origin/main 월드를 띄운 짧은 확인에서 `/clock` 이 0.003 → 8.084 s 로 흘렀고 충돌 표시는 0입니다(`world_generator_smoke/`). 그 `run.txt` 의 「server alive: no」 줄은 setsid 부모 프로세스를 본 것이고, 실제 gz 서버는 약 17 s 에 살아 있었습니다(같은 파일 CORRECTION 줄).
- 기동 직후 위치가 정답과 같은 것은 초기 자세를 생성 자세로 주고 움직이지 않았기 때문이며, 위치 찾기 정확도의 근거가 아닙니다.

**1단계 판정: 팔 포함 기동 FAIL(고친 생성기로 팔 포함 재실행은 하지 않음) / 팔 없는 기동 PASS.**

## 5. 3단계: `SHIP_1` → `CELL_1` 빈 파레트 운반

### 5.1 R3·R4 전체 연결(팔 없음) — FAIL

구성: origin/main `197a2c9` 스냅샷, 팔 없음, Sensors 1개 월드, 라이다 0.06 사본 로봇, 전용 mosquitto `127.0.0.1:18861`, 실제 E `central_agent`(구역 잠금 서비스, 창고 후보 layout) + 실제 VDA 연결부(길 그래프 주행·정밀 도착·도킹 nav2·잠금 켬). **창고 연결부 설정 `vda_connector_warehouse.yaml` 에는 `route_graph` 가 없어서, 시험 측이 D `candidate_graph.yaml` edge 를 옮긴 임시 `route_graph` 를 사본에 넣었습니다**(운영 설정 아님). **R3·R4 의 AMCL·costmap 도 시험용 구성입니다**: AMCL 은 반 칸(원점 +0.0125 m) 보정 지도 `amcl_map_compensated.yaml` 과 `amcl_profile_v1` 을 썼고, 지역 voxel·전역 obstacle·collision_monitor 의 입력 topic 을 `scan` → `scan_filtered` 로 바꿨습니다(AMCL 은 원본 `scan`). 근거: `outputs/rehearsal_20261209/d_vda/REPORT.md` 「시험용 사본 설정」, `d_vda/runner/gen/params/`(`amr_nav2_params_wh_v1.yaml` 과 `.orig.yaml` 차이 3줄, `amcl_map_compensated.yaml`). `ROS_DOMAIN_ID` 61, LOCALHOST. **order 는 E 가 만든 것이 아니라 시험이 MQTT 로 직접 넣었습니다**: node `SHIP_1`(pick `pallet_p1`) → `CELL_1`(drop).

| | 첫 시도 `t1-d1209-ship1-cell1`(11:06:12) | 재시도 `t1-d1209-ship1-cell1-retry1`(11:11:33) |
|---|---|---|
| 길 | 연결부가 AMCL (−6.23, 2.80) → `AISLE_B_L` 로 잡고 `AISLE_B_L → TP_SHIP_1 → PRE_SHIP_1`(정밀 도착 BT). navigate 두 번 `Goal succeeded`, 정지 뒤 spin 보정 +4.5° | 첫 시도가 멈춘 자리에서 바로 pick |
| 도킹 | 11:06:37 시작. 0.37 s 뒤 첫 감지 성공 → 약 2.0 s 뒤 감지 끊김 → 재시도 모두 「Failed dock detection」 → 11:06:44.5 abort. 로그상 abort 0.28 s 뒤 감지기가 「파레트 새로 잡음」을 남김 | 11:11:33 시작, 바로 감지 성공 → 11:11:40.5 「Docking was successful!」 |
| 도킹 전 정지(Gazebo 정답) | (−6.1654, −2.9711, −91.83°). PRE_SHIP_1 대비 0.030 m·−1.83°, AMCL − 정답 0.061 m | 도킹 끝: (−6.1751, −3.6434, −1.5727 rad). `SHIP_1` (−6.175, −3.65, −1.5708) 대비 **6.6 mm·0.1°** |
| 붙이기 | 도달 안 함 | 「pallet_p1 플러그인 더함」 뒤 「붙음 확인 시간 초과(3.0 s)… 들지 않음」. 감지기들은 `load_state` 가 `attached: null` 이라 읽지 못함 |
| VDA 결과 | `ACTION_FAILED` CRITICAL: 「pick 실패: dock_robot SHIP_1 실패(붙이기 전): … error_code=904 (상태 6)」 | `UNDER_PALLET` FATAL + `ACTION_FAILED` CRITICAL: 「도킹 뒤 pick 실패, 파레트 붙음 여부 모름, 움직이지 않음」 |
| 미도달 | 들기, `CELL_1` 이동·내려놓기, `HZ_CELL_1` 잠금 요청 | 같음 |

- 첫 시도의 감지 끊김 원인은 확인하지 않았습니다. 위는 로그 순서뿐입니다.
- 재시도의 붙음 확인 실패에 대해 시험 측은 「로봇 생성 때 `pallets:=pallet_p1,pallet_p2` 를 주지 않아 붙이기용 joint bridge 가 뜨지 않았다」고 보고했습니다. 시험 구성 문제로 보고된 것이며, 이 문서에서 따로 확인하지는 않았습니다.
- R3 원자료는 종료(11:12:33) 뒤 다시 복사했습니다(`launch_evidence/`).

**R4 `r4_111300`(11:13)**: R3 과 같은 구성에, 로봇 생성 때 두 파레트의 붙이기·떼기·상태 bridge 를 띄움(`spawn.log` 의 `pallet/pallet_p1·p2/{attach,detach,state}` bridge 생성 줄로 확인).

| | 첫 시도 `t1-d1209-r4-ship1-cell1`(11:14:18) | 재시도 `t1-d1209-r4-retry1`(11:15:05) |
|---|---|---|
| 길 | `AISLE_B_L → TP_SHIP_1 → PRE_SHIP_1`(정밀 도착 BT), spin 보정 +3.8° | `PRE_SHIP_1` 에서 바로 pick |
| 도킹 전 정지(Gazebo 정답, `stops.txt`) | (−6.1715, −2.9907, −98.68°). PRE_SHIP_1 대비 0.0099 m·−8.68°, AMCL − 정답 0.041 m | (−6.1623, −3.0146, −85.40°). PRE_SHIP_1 대비 0.0194 m·+4.60°, AMCL − 정답 0.033 m |
| 도킹 | 11:14:42.9 시작 → 0.33 s 뒤 첫 감지 성공 → 감지 실패로 재시도 → 11:14:49.372 「Failed to dock, all retries have been used」 | 11:15:05.0 시작, 바로 첫 감지 성공 → 감지 실패로 재시도 → 11:15:11.337 같은 abort |
| 감지기 | abort 0.291 s 뒤 「파레트 새로 잡음」 로그 | abort 0.191 s 뒤 같은 로그 |
| VDA 결과 | `ACTION_FAILED` CRITICAL, 「dock_robot SHIP_1 실패(붙이기 전): … error_code=904 (상태 6)」 | 같음 |
| 미도달 | 붙이기·들기, `CELL_1` 이동·내려놓기, `HZ_CELL_1` 잠금 요청 | 같음 |

- 네 번의 pick 가운데 도킹이 끝난 것은 R3 재시도 한 번(6.6 mm·0.1°)이고, 그때는 붙이기 bridge 가 없었습니다. bridge 를 띄운 R4 에서는 도킹 자체가 두 번 모두 감지 실패로 끝났습니다. 감지 실패의 원인은 확인하지 않았습니다.
- PRE_SHIP_1 에는 길 그래프로 4/4 도착했습니다(시간 초과 0). 다만 R4 첫 시도 정지 yaw −8.68° 는 접근점 기준 ±5° 밖이고(재시도 +4.60° 는 경계 안), AMCL − 정답은 0.033~0.061 m 로 0.03 m 를 넘는 때가 있어, 정밀 도착을 믿을 만하다고 하지 않습니다.
- 정리: 시험 측 보고(`d_vda/REPORT.md` 「정리」)에 따르면 띄운 프로세스 그룹만 내렸고, 파티션 남은 프로세스 0, 포트 18861 닫힘, 도메인 61 ros2 daemon 정지. 이 문서에서 따로 확인하지는 않았습니다.
- R1~R4 의 시험 측 보고서: `outputs/rehearsal_20261209/d_vda/REPORT.md`.

### 5.2 D 단독 길 주행(팔·E·잠금·리프트 없음)

`d_route_recovery/`, 11:02~11:05, 도메인 190. 생성 월드에서 Sensors 중복을 손으로 지운 사본, AMCL 은 B 원본 설정. 경로 `AISLE_B_L → TP_SHIP_1 → TP_SHIP_2 → AISLE_R_F → AISLE_R_E → TP_CELL_1 → PRE_CELL_1`.

| 확인 | 관측 |
|---|---|
| Nav2 목표 | 7/7 SUCCEEDED |
| 계획 | `/plan` 59개 중 문제 0, 랙 겹침 0, keepout 0 |
| PRE_CELL_1 도착(Gazebo 정답 − 목표) | **0.1045 m · 9.49°**(옆 0.1025 m). 기준 0.05 m·5° 밖 |
| PRE_CELL_1 추정(TF − 정답) | **0.080 m · 3.09°**(AMCL 0.067 m). 기준 0.03 m·2° 밖 |
| 판정 | **FAIL**(PRE_CELL_1) |

12/8 의 PRE_CELL_1 통과는 반 칸 AMCL 보정·`amcl_profile_v1`·PRE 전용 허용값을 쓴 시험용 구성이었고, 이번에는 그것들을 쓰지 않았습니다.

### 5.3 3단계 판정

**FAIL.** 길 그래프 정적 점검과 잠금 edge 는 맞고(§3), D 단독 길 주행은 Nav2 목표 7/7 을 마쳤지만 PRE_CELL_1 정답이 허용 밖입니다(§5.2). 전체 연결에서는 파레트를 든 운반이 한 번도 일어나지 않았습니다(§5.1).

## 6. 4~6단계: 놓는 목표 세대·오래됨·연동 끔 — PASS(격리 조건)

origin/main `197a2c9` 스냅샷, `ROS_DOMAIN_ID` 187·LOCALHOST, Gazebo·로봇·카메라·C·MQTT 브로커 없음. 시계와 B 관측은 합성입니다. E 표는 ① 실제 E 등록부로 만든 표, ② **실제 E `agent_node`**(MQTT 는 닫힌 포트, 상태·사건 기록 끔). **E 노드는 강의실 판 `layout.yaml`(`sort_classroom_v1`)을 읽었습니다.**

| 단계 | 관측 |
|---|---|
| 4 세대 올림 | 옛 세대 1 관측 거부(`PLACE_OBS_MISSING`), 새 세대 3 관측 → 세대 3 목표 [95, 345, 280] mm. 교체 중이면 `PLACE_CLASS_HOLD`, `T_obs_ttl`(0.25 s)보다 오래된 관측은 거부 |
| 5 E 표 멈춤 | 3.0 s 까지 목표, 3 s + 1 ns 부터 `PLACE_TABLE_STALE`, 고정 상자로 대신하지 않음, E 재개 뒤 다시 목표. 실제 E 정지: 마지막 정상 2.91 s, 첫 오래됨 3.01 s |
| 6 연동 끔 | `FIXED`, 세대 0, `frames.yaml` [720, −50, 180] mm |

묶음 ① 11/11, ② 4/4 PASS. 실제 `SortPart`·C 집기·놓기·카메라·B 인식기·실제 교체 흐름은 시험하지 않았습니다. 재현은 `outputs/rehearsal_20261209/d_steps456/README.md` 를 봅니다. 스크립트 출처는 같은 폴더 `PROVENANCE.txt` 에 있습니다(원본과 `cmp` 동일, 원본 수정 시각이 로그보다 앞섬, 스크립트 md5).

## 7. GUI와 생성기 수정

| 항목 | 결과 |
|---|---|
| GUI 시험 F1~F5 | 시험 5파일만 고침(제품 코드 아님, 커밋 안 함). HEAD `fb7ddc0` 에서 **144 통과·1 skip**(명시적으로 켜야 도는 시험). 독립 검토 PASS, 지적(검사할 쪽 수 3 → 4) 반영 뒤 재검토 PASS |
| origin/main 격리 실행의 별도 실패 | `test_d_client_v12.TimeoutAndCorrelation.test_two_stage_recover_timeout_clears_wait_without_resending` 이 fixture 문제로 실패하는 것이 재현됨. F1~F5 와 다른 건이며 미해결, 따로 추적 |
| GUI 남은 것 | 탑뷰: `197a2c9` 월드에 `overview_cam` 이 들어왔으나 GUI 로 확인 안 함. E(MQTT) 표시 미검증 |
| 생성기 `wh_nav2_v1.py world` | 원본에 Sensors 가 없을 때만 넣고, world 바로 아래 하나면 원본 글자 그대로 둠, 중복·다른 위치면 멈춤(XML 로 셈). 새 시험 `test_wh_nav2_world.py` 6개, 창고 QA·`tests/logistics` 와 합쳐 105 통과·1 skip. Sensors 없는 원본의 출력은 고치기 전과 바이트 동일. 독립 검토 PASS. 커밋 안 함 |

## 8. 단계별 판정

| 순서 | 단계 | 판정 | 근거 |
|---|---|---|---|
| 1 | 월드·지도·Nav2 기동 | 팔 포함 **FAIL** / 팔 없음 **PASS** | §4 |
| 2 | 판·`mapId`·`lidar_z` | **PASS** | §2 |
| 3 | `SHIP_1` → `CELL_1` 운반 | **FAIL**. 정적 점검 PASS. 전체 연결 pick 4회 모두 들기 전 실패(R3·R4 도킹 904 세 번, R3 재시도 도킹 통과 뒤 붙음 확인 실패). D 단독 길 Nav2 7/7 이나 PRE_CELL_1 정답 허용 밖 | §3, §5 |
| 4 | 세대 올림 | **PASS**(격리, 합성 시계·관측) | §6 |
| 5 | E 표 멈춤 | **PASS**(격리, 실제 E 노드 포함) | §6 |
| 6 | 연동 끔 | **PASS**(격리) | §6 |
| 7 | 기록 저장 | **완료**(이 파일, §10 원자료) | |
| — | GUI | 시험 PASS·독립 재검토 PASS / 탑뷰·E 표시 미검증 | §7 |
| — | 생성기 수정 | 시험 PASS·독립 검토 PASS / 팔 포함 기동 재실행 안 함 | §4, §7 |
| G5 | 종합 | **전체 통과 아님** | |

## 9. 12/10 결정과 대안

| 항목 | 12/10 에 쓰는 것 |
|---|---|
| 분류 놓는 자리 | **리허설 대안: 물류 연동 끔, 고정 상자 경로(격리 확인만).** 6단계에서 격리 확인했으나 실제 분류 동작으로는 돌리지 않았습니다. 놓을 상자 표 경로는 표가 멈추거나 관측이 없으면 목표를 만들지 않으므로(4·5단계), 켜면 그 볼트는 건너뜁니다. 자동으로 고정 상자로 바뀌지 않으므로 끄고 켜는 것은 운영자 판단 |
| 파레트 운반(3단계) | **리허설 대안: 시연에서 뺌, 연동 미완으로 기록(배치 결정 아님).** 12/9 에 파레트를 든 운반은 한 번도 없었습니다. 조건을 나눠 보면: §5.2 D 단독 길 주행은 **B 원본 AMCL** 로 PRE_CELL_1 도착이 기준 밖이었고, §5.1 R3·R4 는 **반 칸 보정 지도 + `amcl_profile_v1` 시험용 구성**을 쓰고도 SHIP_1 에서 도킹 904·붙음 확인 실패와 PRE_SHIP_1 yaw −8.68° 가 났습니다. 12/8 의 PRE 전용으로 좁힌 목표 허용값은 이와 별개이며 이번 연결 실행에서는 시험하지 않았습니다. 계획했던 SHIP → CELL 파레트 처리는 12/10 대안이 보여 주는 범위에 들어가지 않습니다 |
| 기동 | 고친 생성기(§7) 월드. 팔 포함 기동은 고친 생성기로 다시 확인해야 함 |
| 지도 판 | 미정. 4~6단계 E 노드는 강의실 판, 1·3단계 주행은 창고 후보 판 |
| `docking.yaml`·`bin_thresholds.yaml` | 없음. 도킹은 B 운영 params, `lead_count` 는 그래프 어림(`ESTIMATED`)으로 두고 「실측 아님」을 기록 |
| edge 길이 | `STRAIGHT` 유지 |
| 도킹 안전 | 도킹 구간은 collision_monitor 를 거치지 않음(12/8 확인). 안전 근거로 쓰지 않음 |
| GUI | 탑뷰가 0프레임이면 C 상태·그리퍼·링크 영상으로 시연하고 결함으로 기록 |

## 10. 원자료 (`outputs/rehearsal_20261209/`, Git 제외)

| 폴더 | 내용 |
|---|---|
| `launch_evidence/` | R1~R4 run 폴더 사본(`cp -a`; R3·R4 는 종료 뒤 복사), 파일별 md5 `COPY_MD5.txt`, 복사 시각 `COPIED_AT.txt`, 생성 월드 md5·Sensors 수·차이(`world/`), `README.md` |
| `d_vda/` | 시험 측 보관본: 보고서 `REPORT.md`, 실행 스크립트(`runner/`), 보낸 VDA order JSON 4개, 생성 월드, R1~R4 run 폴더(R4 는 `launch_evidence/r4_111300/` 과 `diff -rq` 동일) |
| `d_startup/` | 1단계 D 단독 기동(`stage1.txt`, `runner_manifest.json`, 스크립트·로그) |
| `d_route_recovery/` | 3단계 D 단독 길 주행(`analyse.txt`, `trial/analyse.json`, 원자료 CSV, `world_fix.diff`, 중복 월드로 실패한 첫 시도 `attempt1_dup_sensors/`) |
| `world_generator_smoke/` | 고친 생성기 + origin/main 월드 기동 확인(`gen.txt`, `run.txt`, `world.log`) |
| `d_steps456/` | 4~6단계 스크립트·로그·`README.md`·`PROVENANCE.txt`·`SOURCE_MD5.txt` |

## 11. 검토와 바꾸지 않은 것

- 독립 검토에서 AMCL 조건 표기를 정정: §5.1 에 R3·R4 의 AMCL(반 칸 보정 지도·`amcl_profile_v1`)과 `scan_filtered` costmap 시험용 구성을 적고, §9 파레트 운반 줄에서 §5.2(B 원본 AMCL)와 §5.1(보정 시험용 구성)을 나눔. 최종 확인은 시험 조정자가 합니다.
- 이 문서 작업에서는 운영 설정, 시험 코드, 월드 SDF 를 바꾸지 않았고 커밋·푸시도 하지 않았습니다. §7 의 변경은 각각 별도 작업에서 한 것입니다.
