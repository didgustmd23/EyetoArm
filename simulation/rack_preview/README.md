# 랙 3열 물류창고 (9 × 9 m, 운영 배치)

D 지도·좌표 파트의 Gazebo 창고 배치입니다. 시각 시안이 아니라 운영 배치로 확정했습니다(D 결정 2026-12-07). 작은 물류창고 안에 분류 셀(벨트·UR5e·셀 파레트), 랙 3열, 충전소, 출하장을 둡니다.

- 방 크기(9 × 9 m), 랙·설비 배치, 좌표 원점은 2026-12-07 사용자가 GUI 로 확인한 **강의실 겉모양 랙 판**과 같습니다.
- 그 위에 겉모양만 물류창고로 바꿨습니다: 금속 패널 벽, 콘크리트 바닥, 노란 안전선, 출하장 쪽의 닫힌 셔터(시각용).
- 창고 겉모양 판은 별도 검증 세션에서 Gazebo GUI 로 띄워 표시를 확인했습니다(아래 「검증」). **사용자의 창고 겉모양 승인은 아직입니다.** 사용자가 승인한 것은 강의실 겉모양 판입니다.

이 월드는 **겉모양과 배치만** 정합니다.
- 도킹·충전·주행·팔 동작·벨트 구동은 검증하지 않았습니다.
- 저장소 지도·Nav2·`config/logistics/layout.yaml`·`graph.yaml`·keepout 은 이 창고 판으로 옮기지 않았습니다(아래 「운영 상태」).
- 배치는 운영 배치로 확정했습니다(D 결정 2026-12-07, `docs/design/C담당_협업_요청_초안.md` CD-05 D 답신).

![전체 화면(창고 겉모양): 랙 3열, 충전소(왼쪽 아래), 출하장 빨간 매트와 닫힌 셔터(오른쪽 아래)](facilities_overview.png)

캡처 3 장(`facilities_overview.png`, `charging_dock_detail.png`, `shipping_stage_detail.png`)은 창고 겉모양 월드 `worlds/sort_warehouse_racks.sdf` 를 Gazebo GUI 에 띄워 찍은 것입니다(2026-12-07 별도 검증 세션). 이전 강의실 겉모양 판 캡처를 같은 파일 이름으로 바꿨습니다.

## 구성

```
simulation/rack_preview/
├── README.md
├── preview_up.sh                       # GUI 미리보기 실행 스크립트
├── worlds/sort_warehouse_racks.sdf     # 기본 월드, 물류창고 겉모양(world 이름 sort_cell)
├── models/
│   ├── conveyor_belt_compact_6m/       # 6 m 벨트
│   ├── charging_dock_preview/          # 충전소 겉모양
│   ├── shipping_stage_preview/         # 출하장 바닥 도색
│   └── rack_slots/meshes/upright_slots.stl   # 랙 기둥 구멍 메시(1440 삼각형)
├── facilities_overview.png             # GUI 캡처(전체)
├── charging_dock_detail.png            # 충전소 가까이
└── shipping_stage_detail.png           # 출하장 가까이
```

월드는 저장소 `simulation/models` 의 다음 모델도 씁니다:
- `amr_lowdeck`
- `pallet_bolt_ab`
- `sort_bin_nut`

## 실행

저장소 루트에서 실행합니다. 필요한 것은 ROS 2 Jazzy, 빌드된 `robot_ws`, gz-sim 8 입니다.

```bash
simulation/rack_preview/preview_up.sh            # 시작(기본 월드 = worlds/sort_warehouse_racks.sdf)
simulation/rack_preview/preview_up.sh --status   # 실행 여부
simulation/rack_preview/preview_up.sh --camera   # 실행 중인 GUI 에 보기 카메라 자세를 다시 보냄
simulation/rack_preview/preview_up.sh --down     # 이 스크립트가 띄운 프로세스 그룹만 종료
```

- `scripts/sim_sort_cell.launch.py` 를 `world:=<월드> gui:=true` 로 실행합니다. UR5e·2F-85 와 컨트롤러 spawner 가 원점에 생깁니다.
- Nav2·RViz·집기 흐름은 켜지 않습니다.
- 실행 환경을 분리합니다: `ROS_DOMAIN_ID=74`, `GZ_PARTITION=eyetoarm_compact_preview_1207`.
- `GZ_SIM_RESOURCE_PATH` 에 이 디렉터리의 `models/` 와 `simulation/models` 를 붙입니다.
- 실행 로그와 PID 파일은 `_workspace/compact_gazebo/run/` 에 씁니다. 이 디렉터리는 Git 에 올리지 않는 로컬 출력입니다.
- 기본 보기 카메라 자세는 `-2.65 0 8.5 0 1.55 0` 입니다(x y z roll pitch yaw, m·rad, 방 위에서 거의 수직으로 내려다봄). `PREVIEW_CAM_POSE` 로 바꿀 수 있습니다.
- 다른 월드는 `PREVIEW_WORLD=<sdf>` 로 고릅니다.

정적 검사:

```bash
SDF_PATH=$PWD/simulation/models:$PWD/simulation/rack_preview/models \
  gz sdf -k simulation/rack_preview/worlds/sort_warehouse_racks.sdf
```

## 좌표계

- **world** = 팔 받침 `base_link` 원점. `simulation/worlds/sort_classroom.sdf`·`layout.yaml` 과 같습니다.
- 월드 이름은 `sort_cell` 입니다. 기존 launch·노드가 이 이름을 고정값으로 씁니다.
- **강의실 좌표 c**: 창고 겉모양으로 바꿨지만 좌표 이름과 원점은 기존 12 × 10 m 강의실 좌표 그대로 씁니다(저장소 `layout.yaml` 의 `classroom_pose` 와 같은 축). +x 는 오른쪽, +y 는 앞벽(벨트 쪽 벽)입니다. 이 9 × 9 m 창고 방의 가운데는 강의실 (0, 0.5) 입니다.
  - `x_w = y_c − 2.975`, `y_w = −x_c`, `yaw_w = yaw_c − π/2`
  - 반대 방향: `x_c = −y_w`, `y_c = x_w + 2.975`
- 앞벽(y_c 5.0)과 팔 받침(강의실 (0, 2.975))은 기존 12 × 10 m 강의실 판과 같은 자리입니다. 그래서 팔·벨트·셀 파레트의 world 값은 그대로입니다.

## 배치·치수 (월드 SDF 값)

### 방·벨트·셀

| 요소 | 강의실 c | world | 치수·비고 |
|---|---|---|---|
| 방 안쪽 | x −4.5~4.5, y −4.0~5.0 | — | 9.0 × 9.0 m. 벽 두께 0.10, 높이 2.60 (충돌 있음). 겉모양은 금속 패널 |
| 바닥 | — | 중심 (−2.475, 0) | 14 × 14 m 충돌 평면. 겉모양은 콘크리트 |
| 벨트 `conveyor` | x 3.0~−3.0, y 3.525 | (0.55, 0), yaw π/2 | `conveyor_belt_compact_6m`. 원래 `conveyor_belt`(1.26 m)를 `conveyor_belt_long` 과 같은 방법으로 6.00 m 로 늘림. 벨트 윗면 z 0.100. 진행 화살표 없음 |
| 너트 상자 `bin_nut` | (−3.07, 3.525) | (0.55, 3.07) | `sort_bin_nut`, 벨트 끝 + 0.07 |
| 셀 파레트 `pallet_p1` | (0.50, 3.135) | (0.16, −0.50), yaw 0 | `pallet_bolt_ab` |
| 셀 파레트 `pallet_p2` | (−0.50, 3.135) | (0.16, 0.50), yaw π | `pallet_bolt_ab` |
| UR5e | (0, 2.975) | 원점 | 월드에 없음. launch 가 생성 |

벨트 모델에는 TrackController 가 들어 있습니다. 이 미리보기는 속도 명령을 연결하지 않습니다.

### 랙 3열 (`rack_left` · `rack_center` · `rack_right`)

모두 정적 모델이고, 랙마다 link 1 개입니다.

| 항목 | 값 |
|---|---|
| 중심 x_c | −2.0 / 0.0 / +2.0 |
| 외곽 | 0.70 (x) × 4.00 (y, y_c −2.50~1.50) × 1.60 m. 발판 포함 x ±0.35 안 |
| 안쪽 통로 2 개 | 1.30 m (x_c −1.65~−0.35, 0.35~1.65) |
| 뒤 가로 통로 | 1.50 m (y_c −4.0~−2.5) |
| 바깥 여유 | 벽까지 2.15 m(양쪽) |
| 칸 | 2 m 칸 2 개. 기둥틀 y_c −2.45 / −0.50 / 1.45 |
| 선반 | 3 단. 윗면 z 0.20 / 0.85 / 1.50. 맨 아래 빔 아랫면 z 0.10 |

겉모양:
- 파란 기둥 0.07 m 각. 통로 쪽 면에 50 mm 간격 구멍 2 줄.
- 주황 계단형 빔과 끝 걸쇠판.
- 아연도금 회색 선반판(칸마다 2 장).
- 기둥틀마다 옅은 회색 가로 띠 3 개와 대각 가새 2 개.
- 발판과 앵커 볼트 머리.
- 상자 4 개.

충돌은 기둥·빔·선반판과, 랙마다 하나씩 둔 **하부 차단 상자**(`c_underside_block`)입니다. 나머지는 겉모양만입니다.

하부 차단 상자:
- 크기: 랙 외곽과 같은 0.70 × 4.00 m, 높이는 바닥부터 0.10 m. visual 은 없습니다.
- 위치: 강의실 (x_c, −0.5), x_c = −2.0 / 0.0 / +2.0. world 범위는 x −5.475~−1.475, y 는 rack_left 1.65~2.35 · rack_center −0.35~0.35 · rack_right −2.35~−1.65 입니다.
- 랙 좌표·통로 폭(1.30 / 1.30 m, 뒤 1.50 m)·겉모양은 바뀌지 않습니다.
- 목적: `amr_lowdeck` 차체(z 0.015~0.06)와 바퀴(z 0~0.06)는 맨 아래 빔(z 0.10)보다 낮습니다. 상자가 없으면 기둥 사이로 랙 밑에 물리적으로 들어갈 수 있습니다.

참고한 겉모양:
- Mecalux M7 heavy-duty
- SSI SCHAEFER WR600 카탈로그 p.11
- AR Longspan 안내서 p.1

**인증·구조 계산된 랙이 아닙니다.**

### 충전소 = 대기 (`charger_1`, `charging_dock_preview`)

![충전소(창고 겉모양)](charging_dock_detail.png)

- 위치: 강의실 (−3.60, −3.25), 방향 0°. world (−6.225, 3.600), yaw −π/2.
- 로컬 규칙은 저장소 `charging_station` 과 같습니다. 원점 = 패드 가운데 바닥이고, 로봇은 로컬 +x(강의실 오른쪽)에서 들어옵니다.
- 함체: 로컬 x −0.505~−0.325 × y ±0.24 × z 0~0.28. 충돌 상자는 이것 1 개뿐입니다.
- 겉모양만인 부분:
  - 바닥 충전판 0.60 × 0.44 m
  - 구리 접점 띠
  - 녹색 앞 가장자리(PARK 공유 표시)
  - 상태등
- 참고: MiR Charge 48V 의 겉모양(로고·외부 자산 없음).
- **충전·전기·도킹 기능은 없습니다.**

### 출하장 (`ship_mat_red`, `shipping_stage_preview`)

![출하장 빨간 매트와 닫힌 셔터(창고 겉모양)](shipping_stage_detail.png)

- world (−5.650, −3.650), yaw −π/2. 로컬 축 = 강의실 축.
- 빨간 매트: 강의실 x 3.15~4.15, y −3.70~−1.65 (1.00 × 2.05 m).
- 칸 가운데: SHIP_1 (3.65, −3.20), SHIP_2 (3.65, −2.20).
- 바닥 표시:
  - 흰 U 자 칸 테두리(안쪽 0.58 m, 열린 쪽 = 랙 통로 쪽)
  - 칸 사이 점선
  - 번호 01·02
  - 진입 갈매기표
- 바닥 도색만 있습니다(collision 없음). 파레트는 놓지 않았습니다.

### 이동 로봇 (`amr1`, 저장소 `amr_lowdeck`)

- 위치: 강의실 (−1.0, 0) 왼쪽 안쪽 통로, 앞벽 쪽을 봄. world (−2.975, 1.000), yaw 0. 양옆 랙까지 각 0.50 m.
- 월드에 Sensors 시스템이 없어서 라이다·IMU 는 돌지 않습니다. 주행 명령도 보내지 않습니다.

### 월드 시스템

`Physics`, `UserCommands`, `SceneBroadcaster` 만 있습니다(물리 1 ms).

### 창고 겉모양 (시각 전용)

- 벽: 금속 패널 겉모양. 방 안쪽 치수와 충돌 범위는 그대로입니다.
- 바닥: 콘크리트 겉모양.
- 노란 안전선: 바닥 도색 표시입니다. 주행 제한·keepout 이 아닙니다.
- 출하장 쪽 셔터: 닫힌 상태의 겉모양만 있습니다. 열고 닫는 동작이나 통과할 수 있는 출입구는 없습니다.

## 운영 상태

이 창고 배치를 운영 배치로 확정했습니다(D 결정 2026-12-07). 아래 표의 강의실 판 지도·`layout.yaml`·`graph.yaml`은 형식이 창고 판과 같아 화면 개발·시험에 쓰는 개발용 임시 자료이고, 운영 기준은 아닙니다(`docs/design/C담당_협업_요청_초안.md` CD-05 D 답신). 창고 판 지도·`layout.yaml`·`graph.yaml`·keepout 은 같은 답신의 「아직 전달하지 못하는 것」에 있습니다.

| 항목 | 강의실 판(개발용 임시 자료) | 이 창고 판 |
|---|---|---|
| 월드 | `simulation/worlds/sort_classroom.sdf` (12 × 10 m, 책상, 벨트 9.60 m) | `worlds/sort_warehouse_racks.sdf` |
| 저장 지도·SLAM | `config/logistics/map/sort_classroom_v1.yaml` | 랙 판 지도 없음(매핑 안 함) |
| layout / graph | version 0, map_id `sort_classroom_v1` | 랙 판 자리·경로 없음 |
| 자리 좌표 | CHARGER_1 = PARK 강의실 (−5.50, −4.45). SHIP_1·SHIP_2 강의실 y −4.45 | 충전소 (−3.60, −3.25), SHIP (3.65, −3.20 / −2.20) 로 **다름**. CELL_1/2 는 같음 |
| 매핑 시작 자세 | world (−2.975, 1.65, 0) | AMR world (−2.975, 1.000, 0) 로 **다름** |
| Nav2 | `scripts/amr_nav2.launch.py` + `sort_classroom.sdf` | 랙 판으로 실행한 적 없음 |
| keepout | 저장소에 추적된 keepout 없음. 12 × 10 책상 판 마스크(`sort_classroom_desk_keepout`)는 로컬 미추적 시연 파일 | 저장소에 없음. Nav2 용 랙 keepout 은 따로 만들어야 함(하부 차단 상자는 물리 차단만 함) |

### 243 코스트는 구형 책상 시연 값

- `lethal_override_cost 243` 은 12 × 10 책상 판 keepout 시연에서 고른 값입니다. 로컬 `scripts/d_classroom_keepout_preview.launch.py` 의 `escape_override:=true` 설정이고, 저장소에는 포함되지 않았습니다. Jazzy 기본은 override false·252 입니다.
- **이 창고 판에는 쓰이지 않습니다.** 랙 판에는 지도·costmap·keepout 이 없습니다.

### 랙 밑 진입과 라이다 높이

- 저장소 `amr_lowdeck` 모델의 2D 라이다 높이는 현재 0.04 m 입니다. A 는 #336 에서 0.06 m 를 확정했지만, 모델에는 아직 반영되지 않았습니다.
- 두 높이 모두 랙 맨 아래 빔 아랫면(0.10 m)보다 낮아서, 라이다 평면에서는 기둥만 보입니다.
- Gazebo 물리에서는 하부 차단 상자(위 「랙 3열」)가 로봇의 랙 밑 진입을 막습니다.
- 하지만 이 상자에는 visual 이 없습니다. gpu_lidar 는 visual 만 보므로 스캔과 SLAM 지도에는 나타나지 않고, 랙 바닥 안은 지도에서 계속 free 로 나옵니다.
- 그래서 Nav2 경로 계획에는 랙 외곽 keepout 이 따로 필요합니다. 물리 차단은 계획을 대신하지 않습니다.

## 검증

확인함(2026-12-07):
- `gz sdf -k` → `Valid.` 대상: 창고 겉모양 월드 `worlds/sort_warehouse_racks.sdf`(위 정적 검사 명령)와 `charging_dock_preview`·`shipping_stage_preview`·`conveyor_belt_compact_6m`. 경고는 `amr_lowdeck` 의 기존 `gz_frame_id` 뿐입니다.
- 랙 외곽·통로 폭을 SDF 파서로 계산: 통로 1.30 / 1.30 m, 뒤 1.50 m, 높이 ≤ 1.60 m.
- 실제 Gazebo 실행(별도 검증 세션, 2026-12-07): 창고 겉모양 월드가 정상으로 열렸고, UR5e 가 생성되고 컨트롤러가 활성화됐습니다. GUI 표시를 확인하고 위 캡처 3 장(전체·충전소·출하장 셔터)을 찍었습니다.
- 사용자 GUI 확인은 강의실 겉모양 판에 대해서만 받았습니다. **창고 겉모양에 대한 사용자 승인은 아직입니다.** 주행 시험도 하지 않았습니다(아래 「확인하지 않음」).

- 랙 하부 차단 상자를 넣은 월드도 `gz sdf -k` → `Valid.` 입니다.
- 실제 Gazebo 물리 진입 시험(2026-12-07, tester2)을 했습니다. 차단 전 월드에서는 로봇이 세 랙 모두 밑으로 들어갔고(왼쪽 랙 y 2.20 까지), 차단 후에는 세 랙 모두 외곽 면에서 멈췄습니다.

| 시험 | 시작 (x, y, 방향) | 차단 전 월드 | 차단 후 월드 |
|---|---|---|---|
| 왼쪽 랙 옆면, 기둥 사이로 +y | (−4.45, 1.00, +π/2) | y 2.200 까지 들어감(앞면이 랙 안 0.75 m) | y **1.450** 에서 멈춤(앞면 = 랙 면 1.65) |
| 가운데 랙 앞면, −x | (−0.80, 0.00, π) | x −2.008 까지 들어감(0.73 m) | x **−1.275** 에서 멈춤(랙 면 −1.475) |
| 오른쪽 랙 뒷면, +x | (−6.15, −2.00, 0) | x −4.937 까지 들어감(0.74 m) | x **−5.675** 에서 멈춤(랙 면 −5.475) |
| 왼쪽 안쪽 통로 y 1.0, −x (정상 통로 회귀) | (−2.975, 1.00, π) | 막힘 없음 | 막힘 없음, 약 2.99 m 주행 |

- 차단 후 랙 면을 넘은 최댓값은 가운데 랙 접촉 순간의 0.1 mm(0.0001 m)이고, 이후 0 으로 돌아왔습니다. 접촉 계산 오차 수준입니다. 왼쪽·오른쪽은 0 입니다.
- 접촉 뒤 위치가 그대로 유지됐고, 차체가 상자 위로 올라타지 않았습니다(z 최대 약 3e-8 m, 방향 변화 없음).
- 시험 방법: tester2 가 Gazebo 서버만 헤드리스로 띄우고(ROS·GUI 없음, 격리 파티션) 0.15 m/s 로 8 초 밀었습니다. 배속은 약 1.00 입니다. 정답 위치는 `/world/sort_cell/pose/info` 에서 읽었습니다.
- 시험한 차단 후 월드의 md5 `44de924e…` 는 지금 저장소 작업 사본과 같습니다. 차단 전 월드는 커밋 `eb726fc` 판(md5 `52c4da7f…`)입니다.
- 이 시험은 Gazebo 물리만 봤습니다. 저장소 지도와 Nav2 에는 반영하지 않았고, Nav2 용 랙 keepout 마스크 후보 `evaluation/logistics/map_coords/warehouse_slam_v0/keepout/rack_keepout_v0.yaml` 도 연결하지 않았습니다.
- 자료: `evaluation/logistics/map_coords/warehouse_slam_v0/keepout/physics_test/RESULT.md`, `logs/new.json`, `logs/old_head_left.json`, `logs/old_head_rest.json`, `logs/old_head_aisle.json`


확인하지 않음:
- AMR 주행·경로·회전
- 충전소 도킹·충전
- 출하장 파레트 내려놓기
- 팔 집기·놓기, 벨트 구동
- 라이다 인식, SLAM, Nav2
- 렌더링 프레임 속도
