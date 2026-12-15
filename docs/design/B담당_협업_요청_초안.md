# B 담당 협업 요청 초안 (A·C)

문서 버전 0.20 · 작성 B담당 · 2026-12-01 (v0.20: §9에 4~5주차 인식·주행 협업 요청 추가, A·C·D·E 대상)
**목적:** B(보정·좌표)가 A·C와 **무엇을 주고받는지**, **누가 무엇을 맡는지**를 확정하기 위한 요청서입니다.

> ### ✍️ 답하는 방법
> 남은 질문 줄 뒤에 `👉 A 답:` / `👉 C 답:`으로 적거나, 단톡방에 `C-6: 대기열 좋아요`처럼 **번호: 답**으로 보내 주세요.
>
> **A가 답할 곳:** §8.2 (A-1·A-6·A-7). A-1·A-2·A-7은 A 답을 받아 B 선택을 회신했습니다(§8.2 「B 선택」). A-8은 A 구현(`4edf845`, PR #84로 main 반영)으로 해결했습니다.
> **C가 답할 곳:** §8.3 (C-10~C-12, C-15·C-16), §0.1은 확인만. C-1~C-7은 C 답(2026-11-16)을 받아 §0에 반영했습니다. C-14(인터페이스 패키지)는 B가 만들었습니다.
>
> **v0.19(2026-11-24):** B-14 집는 높이 보정(BOLT_A −2 mm)을 B에서 빼고 C 한 곳에 둠(§8.5).
>
> **v0.18(2026-11-23):** A 요청 B-14(육각 머리 볼트 규격) 반영(§8.5).
>
> **v0.17(2026-11-22):** A 요청 B-11·B-12 반영 완료(§8.5), B-13은 C `c_stack.launch.py`로 대신, C-16에 B 회신, 통합 시험 결과(§8.6)를 적었습니다.
>
> v0.8(2026-11-16): A·C가 이미 답해 확정된 질문(옛 §0~§5)은 지우고 §0 표 한 장으로 줄였습니다. 원래 질문과 답 원문은 git 기록(PR #67 이전 버전)에 있습니다.

---

## 0. 확정된 것 — A·C가 더 고칠 것 없음

A·C 답(2026-11-12~16)으로 정해진 것입니다. 이 표의 내용은 A·C가 다시 답하거나 고칠 필요가 없습니다.

| 항목 | 결정 | 근거 |
|---|---|---|
| 벨트 | 멈추지 않고 이동 중 집기. 비상·이상 정지 뒤 재시작할 때만 이전 목표·관측을 버리고 새 프레임으로 재검출 | A 답 (옛 §0), C 회신 |
| 일정 | 11/22 통합, 11/23~25 시험·발표 준비, 11/26 발표. 범위는 컨베이어 볼트·너트 분류만 | A 답, 팀 결정 |
| 카메라 | 3대(관전·링크·그리퍼). A 운영 검출 입력은 링크 카메라 | A 답 |
| 카메라 이름·토픽 | 링크: `link_cam_link` / 광학 `link_cam_optical_frame` / 장착 `upper_arm_link` / `/link_cam/image`·`/link_cam/camera_info`. 그리퍼: `gripper_cam_optical_frame` / 장착 `robotiq_85_base_link` / `/gripper_cam/image`·`/gripper_cam/depth_image`·`/gripper_cam/camera_info` | C 답 CB-1 |
| 카메라 위치 | 찍은 시각(SIM_TIME)의 TF로 조회. B는 `world → link_cam_optical_frame`을 사진마다 읽음 | C 답 CB-2, C 요청 CB-01 |
| 찍은 시각 필드 (A→B) | `FramePacket.timestamp_ms`·`timestamp_base`(`SIM_TIME`)·`ros_stamp_ns`(이미지 `header.stamp`). `received_monotonic_ns`는 쓰지 않음 | A 답 AB-4 |
| 카메라 이름 필드 (A→B) | `FramePacket.optical_frame`(TF 조회용), `source_id`(입력 이름)는 따로 | A 답 AB-5 |
| A→B 전달 | 같은 파이프라인 안 공통 자료형·함수 호출. 원본 픽셀(`raw`), 왜곡 보정은 B가 한 번 | A 답, AB-1 |
| 상자 위치 | B가 작업 좌표로 정해 C에 줌, C가 월드·실행 설정에 반영 | C 답 CB-4 |
| 로봇 프레임 | 기준 `base_link`, 팔 끝 `tool0`. 그리퍼 오프셋(G → `tool0`)은 C가 적용 | C 답 CB-5 |
| IK·경로·충돌 | C가 MoveIt으로 계산·실행. B는 관절 각도가 아니라 **작업 좌표 파지 목표 후보**를 보냄 | C 답 IK-1·IK-2 |
| 단위 (B→C) | 위치 mm, 방향 쿼터니언 [x, y, z, w] | C 답 IK-1 |
| 관절 제한 | C의 URDF·MoveIt 설정을 따름 | C 답 IK-3 |
| 잡는 시점 예측 | B는 관측 위치·찍은 시각을 보내고, C가 도착 시점 위치를 계산 | C 답 (옛 §4.2, B안) |
| 팔이 닿는 벨트 구간 | **B가 계산, C가 확인** | C 답 (옛 §4.3) |
| 지나친 볼트 | 포기 | C 답 (옛 §4.3) |
| B→C 전달 방식 | **ROS 액션.** 액션 클라이언트 B, 액션 서버 C. 이름 `/sort_part`, 정의 `robot_ws/src/eyetoarm_interfaces/action/SortPart.action` | C 답 C-1·C-6 |
| 액션 필드 이름 | B 제안(§7.2) 그대로. `grasp_pose_candidates`, `opening_width_mm` | C 답 C-2 |
| `goal_id` | ROS 액션 goal UUID와 같은 값 | C 답 C-3 |
| 목표 유효 기한 | `valid_until_ns = capture_stamp_ns + 2 s`(SIM_TIME). B 설정 `config/robot/frames.yaml`의 `goal_ttl_s: 2.0`. C는 실행 직전 지났으면 실행하지 않고 `EXPIRED`. 벨트 측정 뒤 숫자만 조정 | C 답 C-4, C-9 합의 (2026-11-20, B 제안 C 수락) |
| 벨트 속도 | **C 설정값.** 나중에 D에서 속도 신호를 받을 예정. B는 관측 위치와 찍은 시각만 보냄 | C 답 C-5 |
| center 영상 | 분류 액션과 분리해 토픽 `/b/center_overlay/image`로 | C 답 C-6 |
| center 영상 ↔ 목표 짝 맞추기 | 영상은 `eyetoarm_interfaces/msg/CenterOverlay`로 `/b/center_overlay`(영상 + `source_id`·`image_seq`·`capture_generation`·`generation`·`job_seq`·`capture_stamp_ns`·`timestamp_base`·`calibration_id`, `/sort_part` 목표와 같은 값). 잡기·놓기 좌표는 `/sort_part`로만. A 실시간 단일 경로(`live_center_display`)는 A에 같은 메시지 요청 중 | C 요청 (2026-11-20), B 구현 `1001ca7`·`d36d969` |
| 감시 자세 | C가 `shoulder_pan` −0.60 rad(나머지 초기값)을 시뮬레이션에서 먼저 시험 → 가림·충돌·집기 영향 확인 뒤 확정. 카메라 장착 각도 변경은 시험 결과에 따라 검토 | C 답 C-7 |
| 재시작 | 정지 전 목표·관측·대기 데이터를 버리고 재시작 뒤 새 데이터로 처리 | A·C 대면 합의 (2026-11-15) |
| `world`와 `base_link` | 같은 위치(이동 0, 회전 0). B 좌표를 그대로 `base_link` 좌표로 씀 | B 확인 (2026-11-17, `tf2_echo world base_link`) |
| 표시 단위 (B→D) | B가 mm로 한 번 변환, D는 재변환 안 함. 너트는 `theta_valid=false`·`theta_deg=null` | D 확인 (DB-01) |
| 보정 번호·카메라 이름 입력 | A의 링크 카메라 ROS 입력(`inputs/ros_image.py`)이 B `from_camera_info()`로 `calibration_id`를 만들고 `optical_frame`·`ros_stamp_ns`를 채움. 실제 값은 11/18 공동 시험에서 확인 | A 구현 (11/17 main) |
| 클래스 이름 | B는 `bolt`·`nut`·`BOLT_A`·`BOLT_B`·`NUT`을 모두 받고 규격은 길이로 다시 판정 → A가 2/3클래스 중 무엇을 고르든 B 수정 불필요 | B 구현 |
| 볼트 두 끝점 입력 (A-8) | 공통형 `PlanarObservation.axis_endpoints_px` [[머리 끝], [축 끝]] (원본 픽셀). 볼트는 `observed_face="axis"`면 `calc_contour` 없이 유효, `b_gate`도 같은 조건. B 코드는 수정 없이 맞음 | A 구현 `4edf845` (main 반영 2026-11-18) |
| 액션 양식 (C-14) | `robot_ws/src/eyetoarm_interfaces`: `action/SortPart.action`, `msg/GraspCandidate.msg`. C 서버는 이 양식을 씀 | B 구현 `a361b0c` |

## 0.1 B가 정한 것 (2026-11-17) — 확인만 부탁드려요

B 몫(C 합의 「B 계산·C 확인」, C 요청 CB-02·CB-05)이라 B가 값을 정했습니다. 다르면 알려 주세요.

| 항목 | B 결정 | 위치 |
|---|---|---|
| 집는 구간 | 벨트 **y −450 ~ +450 mm**. 밖이면 목표를 보내지 않음(`SKIP OUT_OF_REACH`). +450을 지난 볼트는 포기 | `frames.yaml` `pick_zone` |
| 높이 | 집기 = 볼트 종류별 축 중심(BOLT_A 102 mm, BOLT_B 105 mm, B-12), 다가가기 205 mm, 들어올리기 250 mm, 놓기 180 mm(상자 위 100 mm). 목표에 `approach_height_mm`·`lift_height_mm`로 실음 | `frames.yaml` `heights`, `grasp.py` |
| 그리퍼 벌림 | 20 mm | `part_specs.json` |
| 상자 위치 | BOLT_A (720, −50), BOLT_B (720, 170) mm(90° 돌림, 간격 6 cm), NUT (550, 700) mm. 벨트 건너편으로 옮겨 팔 회전·거리 단축 | `frames.yaml`, `sort_cell.sdf` |
| 같은 부품 다시 보내지 않기 | A가 목록 후보마다 싣는 추적 번호(B-11)를 목표의 `part_track_id`로 씀. 같은 `part_track_id`는 C 결과를 받을 때까지 한 번만 보냄(`SKIP ALREADY_SENT`). `run_epoch`가 바뀌면 기억을 비움. `part_track_id`가 없으면 거르지 않음 | `b_stage.py` `release()` |
| 옛 목표 버리는 조건 | 목표에 `run_epoch`·`generation`·찍은 시각을 실음. 지금 값과 다르거나 유효 기한이 지나면 C가 실행하지 않음 | `b_stage.correlation_keys()` |

## 0.2 남은 것 한눈에 (다른 파트와 정해야 하는 것만)

| 누구 | 남은 것 | 자세히 |
|---|---|---|
| A | 너트 윗면 테두리 추출(A-1 남은 부분, 지금은 볼트만 B로 옴). 짧은 볼트 M3×20이 카메라에서 멀면 `AXIS_HEAD_AMBIGUOUS`로 빠짐(A 결과서 F2·V2) | §8.2, §8.6 |
| C | C-16 재시험(B-12 반영 뒤 Pb), `/sort_part` 실행기 연결(C-12, 지금 `EXECUTION_NOT_CONFIGURED`), `sort_job_id`·`run_epoch` 전달(C-10), Gazebo 물리 엔진 결정(Bullet이면 그리퍼가 닫히지 않음, §8.6) | §8.3, §8.6 |
| B | C 실행기가 연결되면 C 서버와 `/sort_part` 실제 집기 시험(B 시험 서버로는 2026-11-22 성공) | §8.6 |

---

## 6. 받은 요청 회신

다른 담당이 B에게 보낸 요청의 답을 여기에 모읍니다. 요청한 문서에는 이 절을 가리키는 한 줄만 남깁니다.

### DB-01 (D → B) 규격·측정값과 중심점 영상

**B 답신(2026-11-16):**

- **단위:** B 내부 계산은 m. B가 내보내는 결과(C 액션·표시 JSON)는 위치·길이 **mm**, 각도 **deg**로 B가 한 번만 변환합니다. D는 다시 변환하지 않습니다.
- **각도:** `theta_deg`는 작업 좌표 +X에서 반시계 방향, 0~180°. 너트는 `theta_valid=false`, `theta_deg=null`(방향 없음).
- **규격 판정 기준(볼트는 머리 포함 전체 길이):**

| 규격 | 부품 | 기준 | 허용 범위 | 상자 |
| --- | --- | --- | --- | --- |
| BOLT_A | 육각 M3×20 (B-14, 2026-11-23. 전: 둥근 머리 M3×20, M6×12) | 22 mm | 17~27 mm | A 상자 (720, −50) mm |
| BOLT_B | 육각 M6×40 (B-14) | 44 mm | 36~52 mm (B-14. 전: 39~52) | B 상자 (720, 170) mm |
| NUT | M6 | 맞변 약 10 mm | 7~14 mm | 너트 상자 (550, 700) mm |
| UNRESOLVED | 판정 불가 | — | — | 집지 않음 |

- **판정 규칙:** 길이÷폭 ≥ 1.5 → 볼트(길이로 A/B), 아니면 크기로 NUT, 어디에도 맞지 않으면 UNRESOLVED.
- **무효 사유와 책임:** `CALIBRATION_MISMATCH`(A), `CONTOUR_TOO_SMALL`(A), `ASPECT_TOO_LOW`(B), `LENGTH_OUT_OF_RANGE`(B), `NUT_SIZE_OUT_OF_RANGE`(B).
- **결과 JSON 예시(시뮬레이션 실측값):**

```json
{"source_id": "link_cam", "image_seq": 1532, "part_track_id": 7, "calibration_id": "cal-02deec24c525",
 "spec": "BOLT_B", "class_name": "bolt", "valid": true, "reason": null, "reason_owner": null,
 "center_w_mm": [538.9, -151.2], "theta_deg": 176.6, "theta_valid": true,
 "length_mm": 49.7, "width_mm": 7.2}
```

```json
{"source_id": "link_cam", "image_seq": 1532, "part_track_id": 8, "calibration_id": "cal-02deec24c525",
 "spec": "NUT", "class_name": "nut", "valid": true, "reason": null, "reason_owner": null,
 "center_w_mm": [550.7, 0.1], "theta_deg": null, "theta_valid": false,
 "length_mm": 10.6, "width_mm": 9.9}
```

- **center 주석 영상:** 링크 카메라 원본 사진 위에 B 결과(윤곽·중심점·방향 화살표·규격·길이)를 그린 영상. 원본과 같은 `source_id`·`image_seq`·촬영 시각(`header.stamp`)·`frame_id`(`link_cam_optical_frame`)를 그대로 씁니다. ROS 토픽 `/b/center_overlay/image`로 C에 보내는 것을 제안합니다(이름은 C와 11/17 확정).
- **C에 보내는 조건:** `valid=true`인 결과만 집기 목표로 보냅니다. 무효 결과는 표시용으로만 보내고 사유를 붙입니다.

### DB-02 (D → B) B→C 액션 단위와 관측 상관

**B 답신(2026-11-16):** C 회신(§0 확정 표)에 맞춰 아래로 정했습니다. C는 11/17·11/19 확인 일정에서 최종 확인해 주세요.

| # | 항목 | 결정 |
| --- | --- | --- |
| 1 | 단위 | 위치 **mm**, 방향 **쿼터니언 [x, y, z, w]**. B 내부는 m, 내보낼 때 B가 한 번만 변환 |
| 2 | 기준 좌표 | `base_link` (= `world`, 로봇 바닥이 원점) |
| 3 | 움직이는 벨트 | B는 **찍은 위치 + 찍은 시각(SIM_TIME, ns)**만 보냄. 벨트 속도·잡는 시점 예측은 C |
| 4 | 잡는 방향 | 집게 가운데 프레임 G: z = 아래, x = 손가락 닫히는 방향 = 볼트 각도 + 90°. 180° 다른 후보 **2개**, C가 선택 |
| 5 | 잡는 점 | G 기준 (볼트 무게중심, 높이 = 벨트 위 5 mm = 105 mm). G → `tool0` 오프셋은 C가 적용 |
| 6 | 너트 | 집지 않음 → `PASS_THROUGH` (벨트 끝 너트 상자로 흘러감) |
| 7 | 놓는 곳 | 상자 가운데, 상자 윗면 위 100 mm (z = 180 mm), 집게 벌림 20 mm |
| 8 | 보내는 조건 | `valid=true` 볼트만 `PICK_PLACE`. 무효·판정 불가는 `SKIP` + 사유 |

- **관측 → 목표 → 실행 연결 키:** `source_id`, `image_seq`, `part_track_id`, `calibration_id`, `capture_stamp`(SIM_TIME ns). A 관측의 키를 B가 바꾸지 않고 그대로 넘깁니다(A B-07).
- **목표 예시(`PICK_PLACE`, 긴 볼트):**

```json
{"kind": "PICK_PLACE", "frame_id": "base_link", "source_id": "link_cam", "image_seq": 1532,
 "part_track_id": 7, "capture_stamp": {"base": "SIM_TIME", "ns": 94264000000},
 "calibration_id": "cal-02deec24c525", "spec": "BOLT_B", "reason": null,
 "observed_position_mm": [538.9, -151.2, 105.0],
 "grasp_candidates": [
   {"position_mm": [538.9, -151.2, 105.0], "orientation_xyzw": [0.6858, -0.7278, 0.0, 0.0], "closing_yaw_deg": -93.4},
   {"position_mm": [538.9, -151.2, 105.0], "orientation_xyzw": [0.7278, 0.6858, 0.0, 0.0], "closing_yaw_deg": 86.6}],
 "gripper_opening_mm": 20.0,
 "place": {"bin": "BOLT_B", "position_mm": [720.0, 170.0, 180.0], "orientation_xyzw": [0.7071, 0.7071, 0.0, 0.0]}}
```

- **구현:** `src/eyetoarm/transforms/grasp.py`의 `build_sort_goal()`이 이 사전을 만듭니다. ROS 액션 메시지 필드 이름은 C의 액션 정의가 나오면 이 사전에서 그대로 옮깁니다.

**B 답신 보충 (2026-11-18, D 확인의 남은 질문).** D 협업 요청 DB-01 「미회신으로 남김」 ③④, DB-02 「정책 질문」·「집계 보호」에 대한 B 답입니다.

| 질문 | B 답 |
|---|---|
| 무효·판정 불가 볼트가 C 정지 경로를 타나 | **안 탑니다.** 벨트는 멈추지 않으므로(§0) 무효·`UNRESOLVED`·집는 구간 밖(`OUT_OF_REACH`) 볼트는 `SKIP`으로 C에 보내지 않고, 벨트 끝 너트 상자 쪽으로 그냥 지나갑니다. `ISOLATE_STOP`(벨트 정지·격리)은 이번 범위(11/26)에서 쓰지 않는 것을 제안합니다. C 확인 필요 |
| 집계 | **B 결과로 수량을 세지 않는 데 동의합니다.** B 결과(`result_dict`)는 부품마다가 아니라 사진마다 나와서(40 Hz) 같은 부품이 여러 번 나옵니다. 정상 상자 수량은 C가 확인한 도착만 셉니다(D 제안과 같음). 너트 상자로 흘러간 볼트를 "미분류 통과"로 따로 셀지는 C가 도착 부품의 규격을 구분할 수 있는지에 달려 있어 C 확인이 필요합니다 |
| 화면 표시 | B 결과의 `valid=false`·`reason`·`reason_owner`로 "미판정"을 표시할 수 있습니다. 단, 집는 구간 밖(`OUT_OF_REACH`)·중복(`ALREADY_SENT`)은 C 목표에만 있고 `result_dict`에는 없습니다(`valid=true`로 나옴). D가 필요하면 B가 `result_dict`에 `goal_kind`·`goal_reason`을 추가합니다 |
| ③ `part_track_id`가 null | A-6 합의 전까지 null입니다. D는 추정해 채우지 않습니다(D 확인과 같음) |
| ④ `/b/center_overlay/image` 담당 | 발행은 B(`scripts/b_live_view.py --publish`, 토픽 이름 C 답 C-6 확정), C→D로 보내는 것은 C입니다 |

---

## 7. C에게 액션 정의 제안 (B → C)

**제안 (C 확정 전).** C가 B→C ROS 액션 메시지를 만들 때 그대로 옮겨 쓸 수 있도록, B가 이미 만드는 목표 사전(`BStage.process()` → `goal`)의 필드와 액션 필드를 1:1로 맞춘 제안입니다. 11/19 C 확인 일정(C 상세설계 §16.11)에서 확정합니다. 근거: §0 확정 표, §6 DB-02 B 답신, C 상세설계 「goal 필드 (안)」(벨트 정지 전제 부분 제외).

### 7.1 바뀐 전제 (C 상세설계 안과 다른 점)

| 항목 | C 상세설계 「goal 필드 (안)」 | 이 제안 |
|---|---|---|
| goal 종류 | `STOP_FOR_PICK`·`PICK_PLACE`·`PASS_THROUGH`·`ABORT_CYCLE` | **`PICK_PLACE`·`PASS_THROUGH` 2개.** 벨트를 멈추지 않으므로 `STOP_FOR_PICK`·`ABORT_CYCLE`·`sort_cycle_id`·`stop_goal_id`는 쓰지 않음 |
| 길이 단위 | m | **mm** (C 회신 IK-1) |
| 파지 목표 | 집기 시점 위치 | **찍은 위치 + 찍은 시각.** 집기 시점 예측은 C (§0) |
| `SKIP` | — | B 안에서만 쓰는 값. **C로 보내지 않음** (기록·표시용) |

### 7.2 액션 정의 (제안)

C의 인터페이스 패키지에 둘 파일 예시입니다. 패키지·액션 이름은 C가 정합니다.

```
# SortPart.action (제안)
# ---------- goal ----------
string goal_id                 # B가 goal마다 새로 (UUID)
string goal_kind               # "PICK_PLACE" | "PASS_THROUGH"
string sort_job_id             # C가 START 때 발급, B가 그대로
int64  run_epoch               # C 실행 세대
string part_track_id           # A 추적 ID (A 확인 필요)
string part_class              # "BOLT_A" | "BOLT_B" | "NUT"
string source_id
int64  image_seq
int64  capture_generation
int64  generation
int64  job_seq
int64  capture_stamp_ns        # 찍은 시각, SIM_TIME (ns)
string timestamp_base          # "SIM_TIME"
string frame_id                # "base_link"
float64[3] observed_position_mm
GraspCandidate[] grasp_pose_candidates   # PICK_PLACE만, 2개
float64 opening_width_mm                 # PICK_PLACE만
string  place_bin                        # PICK_PLACE만: "BOLT_A" | "BOLT_B"
float64[3] place_position_mm             # PICK_PLACE만
float64[4] place_orientation_xyzw        # PICK_PLACE만
string calibration_id
---
# ---------- result ----------
string status                  # "SUCCEEDED" | "FAILED" | "CANCELED"
string reason                  # 실패 사유 (C 사유 목록), 지나친 볼트는 "MISSED"(§0 포기)
int64  arrived_stamp_ns        # 상자 도착 확인 시각 (SIM_TIME)
---
# ---------- feedback ----------
string stage                   # "ACCEPTED" | "PLANNING" | "EXECUTING" | ...

# GraspCandidate.msg (제안)
float64[3] position_mm         # 집게 가운데 G
float64[4] orientation_xyzw    # G: z 아래, x = 손가락 닫히는 방향
float64    closing_yaw_deg
```

### 7.3 B 목표 사전 → 액션 필드 대응

B 코드는 지금 아래 사전을 만듭니다(`src/eyetoarm/transforms/grasp.py`·`b_stage.py`). C가 액션 클라이언트를 B 쪽에 둘지, B가 둘지 정하면 이 표대로 옮깁니다.

| B 사전 키 | 액션 필드 | 비고 |
|---|---|---|
| `goal_id` | `goal_id` | |
| `kind` | `goal_kind` | `SKIP`은 보내지 않음 |
| `sort_job_id`, `run_epoch` | 같음 | 파이프라인이 C에게 받아 `BStage`에 넣음 |
| `part_track_id` | 같음 | A 자료형에 아직 없음 → A 확인 |
| `spec` | `part_class` | |
| `source_id`, `image_seq`, `capture_generation`, `generation`, `job_seq` | 같음 | A 관측 값 그대로 |
| `capture_stamp.ns` | `capture_stamp_ns` | |
| `timestamp_base` | 같음 | |
| `frame_id` | 같음 | `base_link` |
| `observed_position_mm` | 같음 | |
| `grasp_candidates[]` | `grasp_pose_candidates[]` | `position_mm`·`orientation_xyzw`·`closing_yaw_deg` |
| `gripper_opening_mm` | `opening_width_mm` | |
| `place.bin` / `place.position_mm` / `place.orientation_xyzw` | `place_bin` / `place_position_mm` / `place_orientation_xyzw` | |
| `calibration_id` | 같음 | |

### 7.4 예시 (긴 볼트, `PICK_PLACE`)

```json
{"goal_id": "3f1c…", "kind": "PICK_PLACE", "sort_job_id": "job-1", "run_epoch": 1,
 "part_track_id": 7, "spec": "BOLT_B", "source_id": "link_cam", "image_seq": 1532,
 "capture_generation": 0, "generation": 0, "job_seq": 41,
 "capture_stamp": {"base": "SIM_TIME", "ns": 94264000000}, "timestamp_base": "SIM_TIME",
 "frame_id": "base_link", "observed_position_mm": [538.9, -151.2, 105.0],
 "grasp_candidates": [
   {"position_mm": [538.9, -151.2, 105.0], "orientation_xyzw": [0.6858, -0.7278, 0.0, 0.0], "closing_yaw_deg": -93.4},
   {"position_mm": [538.9, -151.2, 105.0], "orientation_xyzw": [0.7278, 0.6858, 0.0, 0.0], "closing_yaw_deg": 86.6}],
 "gripper_opening_mm": 20.0,
 "place": {"bin": "BOLT_B", "position_mm": [720.0, 170.0, 180.0], "orientation_xyzw": [0.7071, 0.7071, 0.0, 0.0]},
 "calibration_id": "cal-02deec24c525", "reason": null}
```

### 7.5 C에게 확인할 것 → C 답 받음 (2026-11-16)

C-1~C-5는 모두 답을 받아 §0 확정 표에 옮겼습니다. 요약: 액션 클라이언트 B·서버 C, 이름 `/sort_part`, 필드 이름은 B 제안대로, `goal_id` = ROS goal UUID, 유효 기한 필드 필요(허용 시간은 측정 뒤), 벨트 속도는 C 설정값.

---

## 8. 연결 전 확인 (main 코드 대조, 2026-11-16)

main 코드(PR #62 기준)를 B 연결 관점에서 대조한 결과입니다. B 코드는 준비되어 있고(`BStage`), 아래가 채워져야 A→B→C가 실제로 이어집니다.

### 8.1 연결 방법 (A 실행기)

A 실행기 `vision/pipeline_runner.run()`에 이미 B 자리 `b_consumer(frame, obs)`가 있고, A 검사(`b_gate`)를 통과한 유효 관측만 들어옵니다. B는 같은 순서의 `BStage.consume(frame, obs)`를 제공합니다.

```python
stage = BStage.from_config(repo_root, CameraProfile.from_camera_info(info_msg), RosTfLookup(tf_buffer))
client = SortPartClient(node, stage)      # transforms/sort_part_client.py (B 구현 40ea046)
stage.on_output = client.send             # B 목표를 ROS 액션 /sort_part로 (C 답 C-1·C-6). 결과가 오면 stage.release()
run(..., b_consumer=stage.consume)
```

### 8.2 A에게 확인 (A 답할 곳)

A-3(클래스 이름)·A-4(보정 번호)·A-5(ROS 카메라 입력)는 해결돼 §0으로 옮겼습니다.


| # | 현재 main 상태 | 질문 |
|---|---|---|
| A-1 | OpenCV·YOLO 검출 모두 관측이 항상 `valid=False`, `calc_contour=None`(표시용 1단계) → `b_gate`를 통과하지 못해 B가 불리지 않음 | 계산용 윗면 윤곽을 내는 유효 관측은 언제 나오나요? (11/18 연결 목표) |
| A-2 | YOLO 분할 마스크는 **전체 물체 마스크**(옆면 포함). B는 윗면 평면(z = 105 mm)으로 투영해 길이를 재므로, 옆면이 섞이면 길이가 길게 나옴 | YOLO 경로에서 `calc_contour`에 넣을 윤곽은 윗면 윤곽인가요, 전체 마스크인가요? 전체 마스크라면 B가 보정할지 같이 정해요 |
| A-6 | `PlanarObservation`에 `part_track_id` 칸이 없음 | 같은 부품을 묶는 번호는 어디서 받나요? (없으면 B 목표의 `part_track_id`는 비어서 감) |
| A-7 | `scripts/run_pipeline.py`는 아직 `profile=None`이고 `b_consumer`도 연결 전 → B가 불리지 않음 | 프로파일을 채우고 `b_consumer=stage.consume`을 연결하는 걸 11/18 공동 시험 때 같이 할까요? B도 시험에 참여해도 될까요? |
| A-8 | 공통형 `PlanarObservation`(`common/types.py`)은 `valid=True`이면 `observed_face`·`calc_contour`·`selected_index`가 모두 있어야 함(187~192줄). B가 고른 볼트 입력(머리 끝·축 끝 두 점)은 담을 칸이 없고, 윤곽 없이 유효로 만들면 거부됨 | ① 새 칸 `axis_endpoints_px: [[u_head, v_head], [u_tip, v_tip]]`(원본 픽셀, `pixel_basis` 따름, 순서 = 머리 끝 → 축 끝) 추가 ② 볼트는 `calc_contour` 대신 `axis_endpoints_px`가 있으면 유효로 인정(`observed_face`는 예: `"axis"`) ③ `b_gate`도 같은 조건으로 통과. 너트는 지금 규칙 그대로(`top_face` + 윗면 테두리 `calc_contour`). B는 이미 받을 준비가 됨(`from_observation()`) |

**A 답 (2026-11-17, A 작성).**

**A-1 👉 A 답:**
- 현재 A 관측은 OpenCV·YOLO 모두 표시용이며 `valid=False`, `observed_face=None`, `calc_contour=None`입니다. `b_gate`를 통과하지 못하므로 실제 B 계산으로 전달되지 않습니다.
- **유효 관측 제공은 A-2의 계산 입력 선택과 A의 실제 영상 추출·품질 검증 후 진행합니다.** 준비한 기준 후보 자료 전체에서 B가 필요한 항목·기준 높이·입력 형식을 선택하면, A는 선택된 입력을 실제 RGB에서 추출하는 방법을 검증하겠습니다. 검증 없이 전체 실루엣을 계산용으로 올리거나 `valid=True`로만 바꾸지는 않습니다.
- **제공 일정은 아직 확정하지 않았습니다.** B의 입력 선택 후 구현·검증 범위를 확인해 공유하겠습니다. 현재 상태에서 11/18 이전 유효 관측 제공을 약속하는 것은 아닙니다.
- **11/18 공동 시험은 우선 저장 입력·시험용 관측으로 경로를 점검하는 범위를 제안합니다.** A→B 배선, 원본 프레임·관측 식별자, 보정 프로파일과 촬영 시각의 TF·`calibration_id` 대응을 확인하되, 시험용 관측 통과를 실제 검출 관측의 유효화나 운영 성능 검증으로 보고하지 않습니다. 구체적인 배선·시험 조건은 A-7에서 함께 정리합니다.
- 실제 계산용 관측의 유효화와 실시간 B 호출 제한(D13) 해제는 별도 검증 후 결정하며, 공동 시험을 이유로 자동 해제하지 않습니다.

**A-2 👉 A 답:**
- **현재는 윗면 윤곽과 전체 마스크 모두 `calc_contour`에 넣지 않습니다.** YOLO 출력은 옆면이 포함된 전체 물체 마스크이며 표시용으로만 사용합니다. 계산용 관측은 `observed_face=None`, `calc_contour=None`, `valid=False`를 유지합니다.
- **앞으로의 계산 입력은 B와 정하고자 합니다.** 전체 마스크를 B가 보정해 사용할지, 별도 면·축·특징을 A가 추출해 제공할지 검토해 주세요. 전체 실루엣을 계산용으로 넘기지 않는 기존 계약은 합의 전까지 유지합니다. B가 필요한 입력과 계산 방식을 선택하면 A는 해당 입력의 실제 RGB 추출 가능성을 검증하겠습니다.
- 선택을 돕기 위해 **계산 기준 후보 전체를 B에 전달**하기로 했습니다. A가 특정 기준을 미리 채택한 것은 아닙니다.
  - **볼트:** 축 중심선, 머리 끝(가상 기준점)·축 끝, 머리·축 경계, 위치 후보 Pa(머리 포함 총길이 중점)·Pb(축 부분 중심). 두 위치 후보는 모델 기준 3 mm 차이입니다. 머리 포함 총길이 18/46 mm 기준은 유지합니다.
  - **너트:** 축과 최상면 평면의 교점(가상 중심), 최상면 바깥 경계, 육각 외곽, 구멍 경계입니다.
- 준비 자료는 링크 카메라·초록 벨트 Gazebo 자료 **12사례(짧은 볼트·긴 볼트·너트 각 4)**에 모델 기하·정답 자세·카메라 정보를 적용한 **모델 기반 정답 예시**입니다. 실루엣으로 B 계산을 수행했거나 실제 RGB에서 특징을 추출한 결과가 아닙니다. 가상점·내부 축선은 투영 위치만 정답이며 자기 가림은 미검증입니다.
- 공유 자료: [후보 자료·사례별 이미지](images/a_b_computation_reference/README.md), [12사례 모아보기](images/a_b_computation_reference/contact_sheet.png), [기준 정의](images/a_b_computation_reference/reference_definition.md), [기준 좌표 정본](images/a_b_computation_reference/reference_points_r1.jsonl). 원본 작업 증거는 로컬 `_workspace/evidence/2026-11-17-computation-reference-pilot/`에 보존합니다. A 검수표 52문항의 전체 판정은 B 전달의 선행조건이 아닙니다.
- 현재 정적 평가 배치의 볼트 축 높이는 105.0 mm, 너트 최상면은 105.7 mm입니다. 해당 모델·배치의 정답값이며 운영 투영 높이로 확정한 값은 아닙니다. 계산에 사용할 기준점·기준 높이·입력 형식은 B에서 정해 주세요(파지 기준은 필요시 C와 확인).
- 너트 최상면 외곽은 기존 윤곽 필드로 표현 가능한 후보지만, RGB 추출·오차 검증·운영 유효화는 아직 하지 않았습니다. 볼트 축·끝점을 선택한다면 단일 `calc_contour`에 가짜 면 윤곽으로 넣지 않고 별도 입력 계약을 정리합니다.
- 이번 후보 자료 전달 자체는 운영 계약·공통형·유효 조건을 변경하지 않습니다. 계산 기준과 추출 방법의 검증 후 유효 관측 제공 범위·시점을 A-1에 반영하겠습니다.

**A-6 👉 A 답:**
- 같은 부품을 묶는 번호는 **A 파이프라인의 프레임 간 추적에서 생성**하기로 정했고, 1차 구현을 착수 했습니다. 현재 구현 완료나 B 전달 완료 상태는 아닙니다.
- 검출된 인스턴스마다 같은 부품으로 판단하는 동안 같은 `part_track_id`를 유지하고, 모호하면 번호를 확정하지 않습니다. `image_seq`·`job_seq`를 추적 번호로 대신 쓰지 않습니다.
- **1차 범위:** A 내부 추적 상태기와 실행기 연결, 검출 창·JSONL·A→C 전달 자료에 ID와 추적 상태를 표시합니다. 현재 관측이 표시용(`valid=False`)인 점과 실시간 B 호출 제한은 유지하며, 이 단계에서 B의 중복 목표 전송 방지가 완성되는 것은 아닙니다.
- ID는 프로세스 수명의 발급기에서 재사용 없이 발급하며, 실행·추적기 객체가 바뀌어도 같은 발급기를 사용합니다. 프로세스 재시작은 `track_namespace`로 구분합니다.
- 링크 카메라가 팔과 움직이므로, 1차 픽셀 기반 추적은 **표시·기록용 실험**입니다. 카메라 이동 의심 시 트랙을 종료하지만, 팔 이동을 넘는 동일 부품 판정이나 운영 중복 집기 방지는 보장하지 않습니다.
- **B 전달 단계:** A-1의 유효 관측 연결과 연속 추적 검증 후, `PlanarObservation.part_track_id` 추가 및 B·D 소비 호환을 확인합니다. B에는 해당 관측의 출처 인스턴스 ID를 보존해 전달하며, 1차 실험 결과를 계산용 관측으로 바로 올리지 않습니다.
- B 전달 전에 함께 정할 것은 중복 방지 키의 범위(`run_id`·`source_id`·namespace 포함 여부), ID 자료형·빈값 표현, C 결과 미수신 시 대기 목표의 만료·해제 처리입니다.

**A-7 👉 A 답:**
- B도 공동 시험에 참여해 주세요. A-1과 맞춰 **11/18 시험은 우선 저장 입력·시험용 관측으로 A→B 경로를 확인하는 범위를 제안**합니다. 실제 계산용 관측 제공이나 실시간 제한 해제 완료를 뜻하지 않습니다.
- **보정 프로파일은 두 종류를 함께 구성합니다.**
  - B 계산용 `CameraProfile`: 링크 카메라 `camera_info`에서 내부 행렬·왜곡 계수·해상도·광학 프레임을 가져옵니다. `from_camera_info(info)`는 `eyetoarm.calibration.profile`의 모듈 함수입니다.
  - A 전달 검사용 `SourceProfile`: 입력 이름·해상도·크롭·`calibration_id`를 설정하고 `PipelineSettings.profile`에 연결합니다.
  - 프레임, A의 적용 조건, B의 카메라 프로파일이 **같은 보정 번호**를 사용하도록 구성하고 불일치 시 B 계산에 들어가지 않는지 확인합니다.
- **TF는 저장소만 만들지 않고 수신 흐름까지 구성합니다.**
  - TF 발행자가 로봇 관절 상태에 따른 좌표 변환을 `/tf`·`/tf_static`으로 발행합니다.
  - 같은 프로세스에 TF `Buffer`와 `TransformListener`를 만들고, Listener가 받은 변환을 Buffer에 저장할 ROS executor·`spin` 실행 흐름과 시작·종료 소유권을 정합니다.
  - B의 `RosTfLookup(buffer)`는 **현재 시각이 아니라 프레임의 촬영 시각(`ros_stamp_ns`)**에 해당하는 `world → optical_frame`을 조회합니다. 변환이 없을 때 최신 TF로 대신 계산하지 않고 실패·계산 생략 처리를 확인합니다.
  - 저장 입력 시험에는 촬영 시각에 대응하는 저장 TF를 사용합니다. 카메라 자세가 고정된 시험에 한해 그 자세의 `StaticTfLookup`을 사용할 수 있으며, 움직이는 팔의 저장 영상에 고정 TF를 임의로 적용하지 않습니다.
- **A→B 연결:** `BStage.from_config(repo_root, camera_profile, tf_lookup)`을 구성하고 `run(..., b_consumer=stage.consume)`으로 연결합니다. 시험용 관측·프로파일·TF가 일치하는 정상 경로와 식별자·보정·TF 불일치 경로를 함께 점검합니다.
- **실시간 입력 제한:** 현재 A 실행기의 실시간 `b_consumer` 거부(D13)는 유지합니다. 실제 계산용 입력의 합의·추출 검증과 실시간 수신·TF 시험 후 해제 여부를 별도로 정하며, 공동 시험을 이유로 자동 해제하지 않습니다.
- **호출·실행 경계:** B 호출은 A 제어 흐름에서 동기로 실행되므로 TF 조회(현재 기본 대기 0.05 s)와 후속 처리의 시간 상한·실패 반환을 함께 정합니다. ROS 수신 executor를 막아 TF 조회가 스스로 지연되지 않도록 실행 구조를 확인합니다. 시험의 B 출력은 기록·검증용으로 받고, 실제 로봇 액션 송신은 B·C 연결 시험 단계로 분리합니다.

**A-8 ✅ A 구현 (`4edf845`, PR #84로 main 반영 2026-11-18).** 제안 ①②③ 그대로 들어갔습니다. `axis_endpoints_px` 칸 추가, 볼트는 `observed_face="axis"`면 `calc_contour` 없이 유효, `b_gate`도 같은 조건. B 코드는 수정 없이 맞음(B 시험 54개와 `test_a8_axis_to_b.py` 통과, B담당 확인). 남은 것은 A-1(실제 영상에서 두 끝점 추출·오차 검증)입니다.

**B 회신 (2026-11-18, main `6a814d1` 확인).** 아래 네 가지 모두 B가 수락합니다. B 시험과 A→B 연결 시험 158개 통과를 확인했습니다.

| 항목 | B 답 |
|---|---|
| A-8 세부 규칙 | 수락. `axis_endpoints_px` float64 (2, 2), 0행 = 머리 끝·1행 = 축 끝, `observed_face="axis"`면 `calc_contour=None`, 볼트만(너트 거부) |
| `transforms/live_tf_buffer.py` (B 검토 대상 제안) | 수락(B 폴더에 두는 것 동의). 찍은 시각 정확 조회·최신 TF 대체 없음·시각 0 거부가 B `RosTfLookup` 규칙과 같습니다 |
| `transforms/observation_envelope_adapter.py` (B 검토 대상 제안) | 수락, B 입구로 씁니다. B 계산은 지금처럼 `stage.consume`만, 확장 자료는 받기만 하고 계산에 안 씀(합의 뒤 추가) |
| 시간 상한 (40 Hz 변경 뒤) | 그대로 유지: TF 대기 50 ms, B 계산 20 ms. B 계산은 보통 1~2 ms라 40 Hz(25 ms 간격)에서도 충분하고, 밀린 사진은 A 건너뛰기 대기열이 처리 |
| **B→C 연결 전 조건** | 지금은 `on_output` 미연결이라 문제없음. 단, `part_track_id`가 확장(`tracking`)에만 있어 B 중복 거르기가 작동하지 않으므로, B→C 연결 전에 ① A-6 `part_track_id`를 B에 넘기는 방법 합의(공통형 칸 또는 `tracking` 확장을 B가 사용) ② 그 전까지 B 액션 클라이언트는 **C 결과를 기다리는 목표가 있으면 새 목표를 보내지 않음**(팔 1대, §16.3 사이클과 같음) ③ C-9·C-10 답이 필요합니다 |

**B 선택 (2026-11-17, A-1·A-2·A-7 답에 대한 회신).** A 후보 자료(`images/a_b_computation_reference/`, r1)를 보고 B가 계산 입력·기준을 정했습니다.

| 항목 | B 선택 | 이유 |
|---|---|---|
| 볼트 입력 | **머리 끝(`B_head_end`)·축 끝(`B_tip_end`) 픽셀 두 점**, 어느 쪽이 머리인지 구분. 전체 마스크·윤곽은 쓰지 않음 | 두 점이 축 위의 점이라 높이가 축 높이 105.0 mm로 정확히 정해짐 → 높이 오차가 없음. 길이·각도·위치를 두 점에서 바로 계산 |
| 볼트 입력 계약(제안) | `PlanarObservation`에 새 칸 `axis_endpoints_px: [[u_head, v_head], [u_tip, v_tip]]`(원본 픽셀, `pixel_basis` 따름). 볼트 유효 관측은 이 칸만 있으면 되고 `calc_contour`는 없어도 됨 | A 답: "볼트 축·끝점을 고르면 단일 `calc_contour`에 가짜 면 윤곽으로 넣지 않고 별도 입력 계약" |
| 볼트 길이·각도 | 길이 = 두 점 거리(머리 포함 총길이 18/46 mm, 기존 기준 유지). 각도 = 머리→끝 축 방향, 0~180° 주기 | 기존 판정 규칙 그대로 |
| 볼트 위치 기준 | **보고 위치 = Pa(총길이 중점)**, **집는 점 = Pb(축 가운데) = Pa에서 축 끝 쪽으로 머리 높이의 절반**(BOLT_B 3 mm, BOLT_A M3×20 1.5 mm, 2026-11-22 B-12) | 두 끝점만으로 둘 다 계산됨. 집게는 몸통(Ø6)을 잡음. 파지점은 C 확인(§8.3 C-16) |
| 너트 입력 | 기존 계약 그대로: `observed_face="top_face"`, `calc_contour` = **윗면 바깥 테두리(r 5.0 원)**. 위치 = 테두리 가운데(`N_center_top`), 각도 안 씀 | A 답: 현재 자료형으로 표현 가능 |
| 기준 높이 | **볼트 105.0 mm, 너트 105.7 mm** (종류별). `part_specs.json`의 `plane_z`. 이후 너트 105.2 mm(11/20), BOLT_A M3×20 102 mm(11/22 B-12)로 고침 | A 후보 자료 r1 정적 배치 정답값, Gazebo 실측 |
| B 호출 시간 상한 (A-7) | TF 대기 50 ms(`RosTfLookup`), B 계산 20 ms. TF 없음 `SKIP TF_UNAVAILABLE`, 계산 초과 `SKIP B_TIMEOUT`. 예외를 던지지 않고 결과로 돌려줌 | B 계산은 보통 1~2 ms |
| 11/18 공동 시험 | A 제안 범위에 동의: 저장 입력·시험용 관측으로 A→B 배선, 식별자, 보정 번호, 촬영 시각 TF 대응만 확인. 실시간 호출 제한(D13)은 유지 | — |

B 코드 반영: `work_result.compute_bolt_from_endpoints()`, `class_plane_z()`, `from_observation()`이 `axis_endpoints_px`를 받으면 두 점 경로로 계산, C 목표의 집는 후보 위치는 Pb, `BStage.compute_budget_ms`. 남은 A 일: 두 끝점·너트 윗면 테두리를 실제 RGB에서 뽑는 방법·오차 검증(A-1). 공통형 `axis_endpoints_px` 추가와 유효 규칙 변경(A-8)은 완료(`4edf845`).

**B-09 B 회신 (2026-11-19, A 협업 요청 B-09 「같은 프레임의 여러 물체 관측과 대상 선택」).** A 상세설계 §5.2 「후보 목록의 필드와 타입 (B-09 협의안)」을 기준으로 답합니다. Gazebo 시험 150프레임이 모두 `MULTIPLE_OBJECTS`였으므로 목록 형식이 정해져야 B가 실제 관측을 받을 수 있습니다.

| 질문 | B 답 | 이유 |
|---|---|---|
| 목록 형식 | A 안(`FrameObservations` + `ObjectObservation`) **그대로 수락** | 지금 B 입력과 같은 정보를 프레임 공통·후보별로 나눈 것 |
| 최대 개수 | **8개.** 넘으면 B가 앞 8개(`instance_index` 순)만 계산하고 잘린 수를 기록 | B 계산은 후보 하나에 1~2 ms라 8개면 계산 상한 20 ms 안 |
| TF 위치 (U-4) | **프레임 공통 `tf` 하나** (A 안 그대로). 촬영 시각·광학 프레임이 맞지 않으면 그 프레임 전체를 `SKIP TF_UNAVAILABLE` | 지금 봉투와 같은 방식, 사진마다 TF 한 번 |
| 결과 대응 | B 결과(표시 사전)마다 `instance_index`를 붙여 후보별로 돌려줌 + 선택한 후보 번호 | D 화면이 부품별 결과를 보여 줄 수 있음 |
| 대상 선택(우선순위) | ① 집을 수 있는 볼트만(유효·각도 있음·집는 구간 안) ② 그중 **작업 좌표 y가 가장 큰 것**(벨트 끝에 가장 가까운 것) ③ y 차이 5 mm 이내면 `instance_index`가 작은 것 | 벨트가 −y → +y로 가므로 y가 큰 볼트가 곧 집는 구간(+450 mm)을 벗어남 |
| 볼트가 없을 때 | 너트 중 y가 가장 큰 것 하나를 `PASS_THROUGH` | 지금 규칙과 같음 |
| C에 보내는 수 | **한 사진에 목표 1개.** 나머지 후보는 B 결과(표시)로만 남김 | 팔 1대. B 클라이언트도 같은 종류가 결과 대기 중이면 안 보냄(§8.2 B 회신) |
| C 실패·거절 때 다음 후보 | 같은 사진의 다음 후보를 보내지 않고 **다음 사진에서 다시 고름** | 벨트가 움직여 옛 사진 위치는 이미 틀림 |
| 시간 여유 | 지금은 쓰지 않음. C-09 답(집기 가능 구간·예상 처리 시간)이 오면 곧 구간을 벗어날 볼트를 건너뛰는 조건을 추가 | 벨트 속도는 C 설정값이라 B가 모름(C-5) |
| 옛 방식과 호환 | 지금 `BStage.process(관측, 프레임)`은 유지하고 목록용 `BStage.process_frame(목록)`을 새로 추가 | A 전환 동안 둘 다 동작 |

B 코드(`process_frame`)는 A가 이 답에 동의하면 만듭니다. 형식이 바뀌면 다시 짜야 하기 때문입니다.

**B 구현 (2026-11-20, A 동의 2026-11-19 뒤).** `BStage.process_frame(목록 봉투)`를 만들었습니다(`src/eyetoarm/transforms/b_stage.py`). 위 표 그대로입니다.
- 입력: A 목록 봉투 `eyetoarm.b_input/2`(`list_envelope.make_list_envelope`). 다른 버전이면 `ValueError`. TF는 봉투의 프레임 공통 `tf`만 씀(없으면 사진 전체 `SKIP TF_UNAVAILABLE`).
- 앞 8개만 계산, 잘린 수는 `truncated`. 고르기: `PICK_PLACE` 볼트 중 y 최대(5 mm 이내 동률은 작은 `instance_index`) → 없으면 `PASS_THROUGH` 너트 y 최대 → 없으면 고르지 않음.
- C(`on_output`)로는 고른 1개만. 안 고른 후보의 보낼 수 있는 목표는 **`SKIP NOT_SELECTED`**(새 이유, C로 가지 않음).
- 계산 시간 상한 20 ms는 **사진 한 장 전체** 시간 기준(이 표 「최대 개수」 행의 약속). 이 PC 측정: 볼트 1개 중앙값 0.05 ms, 상위 1% 0.27 ms → 8개 약 2 ms.
- 돌려주는 값(JSON 사전, A 기록기가 그대로 씀): `version`(`eyetoarm.b_frame_output/1`)·`candidate_count`·`computed`·`truncated`·`selected_instance_index`·`selection`(`BOLT_MAX_Y`/`NUT_MAX_Y`/`TF_UNAVAILABLE`/`NONE`)·`frame_compute_ms`·`goal`·`results`(후보별 표시 사전 + `instance_index`·`selected`·`goal_kind`·`goal_reason`).
- 기존 `BStage.process`·`consume`(단계 T)은 그대로입니다.
- **A 확인 요청:** A 시험 2개(`test_live_stage_l.py::test_no_process_frame_refused`, `test_stage_l_cli.py::test_no_process_frame_refused_before_files`)는 `process_frame`이 없다는 전제라 이제 실패합니다. 두 번째 시험은 실제 `BStage.process_frame`으로 종료 0(`b_list_calls=1 candidates_sent=1`)이 나와 연결 자체는 동작합니다. 시험 수정은 A 파일이라 B가 고치지 않았습니다.
- **D 알림:** 새 이유 `NOT_SELECTED`와 후보별 `instance_index`·`selected`·`goal_kind`·`goal_reason`이 결과에 생겼습니다(DB-02 보충 「화면 표시」 행에서 제안한 `goal_kind`·`goal_reason`). C에게는 C-09로 집기 가능 구간·처리 시간 제공 방식을 함께 묻습니다.

### 8.3 C에게 확인·회신 → C-6·C-7 답 반영, C-9~C-12·C-15·C-16 회신

C-6(전달 방식)·C-7(감시 자세)은 C 답을 §0에 옮겼습니다. C-8(벨트 속도)은 C-5 답으로 정리됐습니다(C 설정값, B는 보내지 않음).

질문 목록 (C 회신은 아래에 기록):

| # | 질문 |
|---|---|
| C-9 | 목표 유효 허용 시간(찍은 시각 + 몇 ms)은 언제 정하나요? 정해지면 B가 목표에 `valid_until_ns`를 넣습니다 |
| C-10 | `sort_job_id`·`run_epoch`는 B가 어떻게 받나요? (액션 서버가 START 때 알려 주는 토픽·서비스, 또는 액션 goal에 C가 채움) |
| C-11 | 벨트를 움직이게 하는 설정(시뮬레이션 모델)은 누가 만드나요? 감시 자세 시험 결과는 언제 나오나요? |
| C-12 | 취소·중복 goal·C 재시작 때 C 동작 규칙. (높이는 B가 정함 §0.1. B 쪽은 같은 `part_track_id`를 결과 전까지 한 번만 보냄) |
| ~~C-14~~ | ✅ **B가 만듦** (`a361b0c`): `robot_ws/src/eyetoarm_interfaces`의 `action/SortPart.action`·`msg/GraspCandidate.msg`. 필드는 §7.2 제안 그대로. C는 액션 서버에서 이 양식을 쓰면 됩니다. 바꿀 점이 있으면 알려 주세요 |
| C-15 | 볼트 상자를 벨트 건너편으로 옮겼습니다(2026-11-17): BOLT_A (720, −50), BOLT_B (720, 170) mm, 90° 돌림. 먼 모서리 0.79~0.82 m, 놓는 높이 180 mm에서 팔이 닿는지, 벨트 위로 지날 때 충돌이 없는지 확인 부탁드립니다 |
| C-16 | 볼트 집는 점은 **축 가운데 Pb**(머리 포함 중점에서 축 끝 쪽 3 mm, 높이 105 mm)로 보냅니다. 짧은 볼트(BOLT_A)는 축이 12 mm라 집게 손가락이 머리에 걸리지 않는지 확인 부탁드립니다 |

#### C 회신 (2026-11-20)

**C-09 회신:** 유효 허용 시간은 임의로 정하지 않고, C가 벨트 속도와 집기·이동 시간을 측정한 뒤 정하겠습니다. 기준 시각은 `SIM_TIME`으로 하고, 측정 결과를 B에 전달하면 B가 `valid_until_ns`를 목표에 넣습니다. 기한이 지난 목표는 C가 실행하지 않고 만료 처리합니다.

**C-9 확정 (2026-11-20, B 제안 → C 수락):** 촬영 시각 + **2초**. 근거: B는 사진마다 새 목표를 만들고 C 결과를 기다리는 동안에는 새 목표를 보내지 않으므로, C가 받는 목표는 거의 방금 찍은 사진에서 나옵니다. 2초면 처리·전송 지연은 견디고 오래된 위치는 막습니다. B 구현: `goal_ttl_s: 2.0` → `valid_until_ns`. 벨트 속도·집기 시간 측정 뒤 숫자만 바꿉니다.

**C-10 회신:** B는 C가 작업 시작 후 제공하는 조회 서비스를 통해 `sort_job_id`와 `run_epoch`를 받는 방식으로 제안합니다. 서비스 이름과 응답 필드는 액션 연결 전에 확정하겠습니다.

**C 추가 회신 (2026-11-23):** 실행 정보 조회 서비스는 `/c_sort_goal_receiver/get_run`이며, `GetSortRun` 응답의 `active`, `sort_job_id`, `run_epoch`를 사용합니다. B는 조회한 작업 ID와 실행 epoch를 `/sort_part` 목표에 넣도록 구현했습니다. 코드상 연결은 반영되어 있으며, 실제 C 관리형 실행 경로에서의 통합 확인은 별도로 남아 있습니다.

**C-11 회신:** Gazebo 벨트 구동 설정과 초기 속도·방향은 C가 구성하겠습니다. 추후 D에서 벨트 제어 신호를 보내는 방식은 신호 계약이 정해지면 연결하겠습니다. 감시 자세는 `shoulder_pan=-0.60 rad`, 나머지 관절은 초기값으로 설정해 팔 가림·충돌·집기 영향을 시뮬레이션에서 확인하고 결과를 공유하겠습니다.

**C-12 회신:** 같은 goal ID와 내용이 다시 오면 기존 작업 상태나 결과를 반환하고, 같은 ID에 다른 내용이 오면 거부하겠습니다. 취소 요청 접수와 실제 정지 확인은 구분하고, 정지 확인 후 취소 결과를 반환하겠습니다. C 재시작으로 `run_epoch`가 바뀌면 이전 goal은 자동 재개하지 않고 실행을 거부하겠습니다. 세부 응답 코드는 액션 인터페이스 통합 때 맞추겠습니다.

**C-15 회신:** BOLT_A `(720, -50) mm`, BOLT_B `(720, 170) mm`의 중앙과 먼 모서리 `(780, -130) mm`, `(780, 250) mm`를 놓기 높이 `z=180 mm`에서 계획했습니다. 반지름 26 mm 구 형태의 시험용 부품을 그리퍼에 부착한 조건에서도 네 목표 모두 충돌 검사 IK와 경로 계획이 성공했습니다. 계획만 수행했으며 로봇은 움직이지 않았습니다. 현재 관절 자세에서 출발하고 `tool0`-그리퍼 중심 오프셋 `0.12 m`를 적용한 근사 형상 기준 시험이며, 실제 볼트 형상과 집기 직후 자세를 반영한 경로는 추후 재검증이 필요합니다.

**C-16 회신:** B가 정한 파지점 `Pb`(볼트 전체 중점에서 축 끝 방향으로 3 mm 이동한 축 중앙, 높이 `105 mm`)와 두 파지 방향 후보를 MoveIt에서 확인했습니다. 최대 닫힘 관절값 `0.8 rad`에서 두 후보 모두 그리퍼 안쪽 관절과 볼트 머리의 충돌이 검출됐습니다. 파지점 `Pb`와 후보 자세 조정은 B 담당이므로, B가 목표를 조정하면 C가 MoveIt으로 재시험하겠습니다.

**C-16 B 회신 (2026-11-22):** C 시험 때 BOLT_A가 M6×12(축 12 mm)라 Pb가 머리 밑 6 mm였습니다. B-12로 M3×20을 반영해 **Pb = 축 한가운데**가 됐습니다: BOLT_A 머리 밑 10 mm·높이 102 mm, BOLT_B 머리 밑 20 mm·높이 105 mm. B 시험 서버(DART 엔진)로 두 볼트 모두 집어 상자에 넣었습니다(§8.6). 이 값으로 MoveIt 재시험 부탁드립니다.

**C-16 재시험 회신 (2026-11-23, B-12 적용):** B가 갱신한 규격과 파지점을 기준으로 재시험했습니다. BOLT_A(M3×20)는 축 중앙 Pb, 높이 102 mm(머리 밑 10 mm); BOLT_B(M6×40)는 축 중앙 Pb, 높이 105 mm(머리 밑 20 mm)입니다. 이 조건에서 MoveIt 충돌 확인과 경로 계획이 통과했고, 집기 재시험도 두 규격 모두 성공했습니다. 실제 집기 확인은 DART Gazebo의 B 시험 서버에서 수행했으며, 두 볼트를 각 상자에 넣었습니다(§8.6). 이는 B 시험 서버 결과이며 C 관리형 `/sort_part` 경로가 검증됐다는 뜻은 아닙니다. 2026-11-20의 0.8 rad 두 자세 충돌 결과는 당시 M6×12 기준의 과거 결과로 남깁니다.

### 8.4 B 반영 (2026-11-16 오후)

D 확인(DB-01 미회신 ①②)과 C 요청 CB-05, B→C 제안 1에 맞춰 B 코드에 먼저 넣었습니다. 팀 합의에 따라 이름·형식은 바꿀 수 있습니다.

| 항목 | 반영 | 위치 |
|---|---|---|
| 연결 키 부착 (D ①, CB-05) | C 목표와 D 표시 사전(`result_dict`)에 같은 키 `run_id`·`capture_generation`·`generation`·`job_seq`·`detector_config_id`·`timestamp_ms`·`timestamp_base`·`capture_stamp_ns`를 B가 붙임. C 목표에는 `goal_id`·`sort_job_id`·`run_epoch`도 | `b_stage.correlation_keys()` |
| 픽셀 중심 (D ②) | 표시 사전에 `center_px` [u, v] (원본 사진 기준, 소수 1자리). TF가 없거나 중심을 못 구하면 `null` | `BStage._center_px()` |
| C 대기열 넘기기 (B→C 제안 1, **C가 ROS 액션을 골라 운영에는 안 씀**. 시험·같은 프로세스 임시 연결용으로만 남김) | `stage.on_output = make_c_handoff(loop, sort_goal_queue)` — `loop.call_soon_threadsafe`로 넣음, `PICK_PLACE`·`PASS_THROUGH`만, 가득 차면 가장 오래된 목표를 버림, `stats`에 보낸·건너뛴·버린 수 | `b_stage.make_c_handoff()` |

### 8.5 A 요청 회신 (B-11·B-12·B-13 2026-11-22, B-14 2026-11-23)

| 요청 | B 반영 | 위치 |
|---|---|---|
| B-14 육각 머리 | A 제안 값 그대로 반영: 전체 길이 BOLT_A 22·BOLT_B 44 mm, 머리 높이 k 2·4 mm(Pb는 Pa에서 축 끝 쪽 1·2 mm), BOLT_B `length_min` 36 mm, BOLT_A `plane_z` 102.7 mm(BOLT_B 105 mm 그대로). `head_diameter`는 맞모서리 e(6.35·11.55 mm, 기록용, 계산에 안 씀). 정확도 도구 면적 중심 BOLT_A −8.1·BOLT_B −16.5 mm(A 계산과 같음). **A 확인 부탁:** `ai_s1_09_axis_m2_viewbias.json`의 BOLT_A `fit_plane_z_m` 0.102는 B 102.7 mm와 0.7 mm 차이라 허용(±0.5 mm)을 넘어 시작이 거부됩니다(A 시야 보정 재측정 몫). `config/robot/b_c_test_vectors.json` `bolt_a_along_x`도 보고·집기 102.7 mm로 바꿈. **집는 높이:** 2026-11-23 C 서버(`sort_goal_receiver`, 벨트 정지 경로)로 육각 M3×20을 축 가운데 높이에서 집으면 MISSED·PART_LOST_BEFORE_RELEASE로 놓쳐 BOLT_A만 `grasp_z_offset` −2 mm를 넣었으나(`d91d48b`), C 이동·자동 분류 경로(`_moving_grasp`)가 C `pick_bolt_demo` `GRASP_HEIGHT_OFFSET` −2 mm를 또 더해 합쳐 −4 mm가 되므로 **2026-11-24 B에서 뺐습니다(0).** 보정은 C 한 곳에만 둡니다. **C 확인 부탁:** 벨트 정지 경로(`--moving-belt` 없음)에도 같은 −2 mm가 들어가야 작은 볼트가 잡힙니다(11-23 B 시험) | `part_specs.json`, `accuracy.py`, `grasp.py`, `b_c_test_vectors.json`, `test_b_transforms.py` |
| B-12 M3×20 | BOLT_A M3×20(23 mm, 머리 Ø5×3, 축 Ø3), 길이 범위 BOLT_A 17~27·BOLT_B 39~52 mm(`length_min`·`length_max`), 기본 높이 105 mm로 종류를 고른 뒤 그 종류 높이(BOLT_A 102 mm)로 다시 계산, Pb의 머리 높이도 종류별. `length_tolerance`(0.006)는 A 코드 호환으로 남김 | `part_specs.json`, `work_result.py`, PR #137·#138 |
| B-11 추적 번호 | 목록 후보의 A 추적 번호를 결과·목표 `part_track_id`로 싣고 같은 번호는 C 결과 전까지 한 번만 보냄 | `b_stage._candidate_view`, PR #137 |
| B-1 (결과서) | B 시험 서버 축 반지름 BOLT_A 1.5 mm·BOLT_B 3 mm | `b_sim_sort_part_server.py`, PR #137 |
| L-N1 (결과서) | 시험 서버 손끝 길이를 데모 상수와 분리(0.0533 m), 실패 단계 기록. 원인은 물리 엔진(§8.6) | PR #140·#143 |
| B-13 | C의 `c_stack.launch.py`가 같은 A·B 설정(`ai_s1_08_axis_m2_viewbias.json`, `--b-input list --b-center-overlay`)으로 한 번에 실행하므로 이것을 씀. B의 `dashboard_stack.launch.py`는 쓰지 않음 | 팀 합의 |

### 8.6 B 통합 시험 결과 (2026-11-22)

자세한 표: B담당 시험 결과 정리 문서. 기록은 B담당 PC `logs/`.

| 시험 | 결과 |
|---|---|
| B 좌표 정확도 (긴 볼트 8개 위치·각도, 로봇 안 움직임, `scripts/b_accuracy_probe.py`) | 위치 오차 평균 1.6 mm, 최대 2.6 mm. 각도 최대 0.8°. 종류 8/8 |
| 실제 집기 (DART, A·B 실시간 + `--tracking` + B 시험 서버) | 짧은 볼트(y −100 mm)·긴 볼트 둘 다 상자 넣기 성공. B 집는 점 오차 약 1.4 mm. `ALREADY_SENT` 중복 방지 동작 |
| 물리 엔진 | Bullet(11/21부터 기본값): 그리퍼가 볼트를 물고 떨려 닫기 시간 초과, C 데모(11/20 판)도 같음. DART(`physics_engine:=gz-physics-dartsim-plugin`): 성공 |
| 중심점 영상 | B CenterOverlay → C 중계 → D 대시보드 center 화면 표시 확인 |


---

## 9. 4~5주차 물류 연동 — 인식·주행 협업 요청 (B담당, 2026-12-01)

> 4~5주차에 **B파트 담당자**가 맡은 기능은 **인식·주행**(Nav2 주행·파레트 밑 도킹·색 상자 관측·충전소 도킹)입니다. 설계는 [B 인식·주행 상세설계](B담당_인식주행_상세설계.md)에 있습니다. 답은 각 줄의 `👉 답:` 칸이나 단톡방에 `BA-01: 동의`처럼 보내 주세요.

### 9.0 받은 요청과 B파트 담당자 답 (제안)

| 번호 | 보낸 쪽 | 요청 | B파트 담당자 답 (제안) |
|---|---|---|---|
| EB-01 | E | 놓을 상자 표에 맞춘 색 상자 관측 | 동의. `PlaceTable`의 `slot_id` 근처에서 `color` 상자를 찾고, 결과에 같은 `bin_id`·`generation`을 붙여 냄. 옛 세대 관측은 버림. 자리 중심 좌표·찾는 범위는 D 자리 목록에서 받음. 못 찾으면 「못 찾음」으로 내서 E도 알 수 있게 함 (상세설계 §5) |
| A §8 | A | 도킹 완료 신호와 판정 기준 | `opennav_docking`의 `dock_robot` 액션 결과를 그대로 신호로 씀(별도 토픽 없음). 성공 = 허용 오차 이내 정지, 실패 = 파레트 안 든 상태라 자동 재시도 1회 대상 (상세설계 §4.2) |
| A §8 | A | 들기 뒤 Nav2 외곽 바꾸는 시점 | A의 들기 완료 직후. 외곽 0.40 × 0.30 m → 0.48 × 0.48 m. 방법은 확인 중 (상세설계 §3.3) |
| C GUI §11 | C | 지도·로봇 좌표계·경로 자료 형식 | AMCL 위치와 Nav2 경로(`nav_msgs/Path`)를 `map` 프레임으로 냄. 화면 쪽 변환 방식은 C와 정함 |
| CB-07 | C | 주행 위치·경로 토픽명·`frame_id`·샘플 (C 협업 요청 CB-07, 2026-12-01) | 아래 §9.3 (2026-12-02, Nav2 실행으로 받은 실제 메시지) |

### 9.1 B파트 담당자가 요청하는 것

| 번호 | 대상 | 요청 | 왜 필요한가 | 제안 기한 |
|---|---|---|---|---|
| BA-01 | A | 주행·도킹 호출 방식 확인: A 연결부가 Nav2 `navigate_to_pose`, `dock_robot`/`undock_robot` 액션을 부르는 방식에 동의하는지 | 계획 §2.8.1 3번(node → Nav2 주행·도킹 호출)의 구체 형식 | 12/2 |
| BA-02 | A | 들기 완료를 B가 알 수 있는 신호(토픽 또는 액션 결과) | 외곽을 바꿀 시점 | 12/6 |
| BA-03 | A | 파레트 모델 치수가 바뀌면 알림(다리 위치·간격) | 도킹 정렬이 다리 위치로 판단함. 옆 여유 각 0.06 m뿐 | 수시 |
| BD-01 | D | 저장 지도 파일 위치, `map` 프레임 이름, 분류 셀 좌표(`world`)와 맞추는 방법 | Nav2·AMCL 입력 | 12/2 |
| BD-02 | D | 자리별 「준비 자세」(파레트 앞 접근 위치)와 도킹 목표·허용 오차 | 도킹 순서 1·4단계(상세설계 §4.1) | 12/6 |
| BD-03 | D | 충전소 위치·도킹 자세 | 충전소 도킹 | 12/6 |
| BD-04 | D | 색 상자 관측 결과(상세설계 §5.3)를 놓는 목표 계산에 쓰는 형식 | B 출력 → D 입력 | 12/6 |
| BE-01 | E | `PlaceTable` 재발행 주기와 「오래됨」 기준 확인 | 옛 표로 관측하지 않으려고 | 12/2 |
| BC-01 | C | 화면에 필요한 주행 정보(위치·경로·도킹 상태)와 받는 방법 | 화면 표시 | 12/6 |
| BA-04 | A | **`dock_id`는 파레트 이름이 아니라 자리(VDA node) 이름으로.** A 연결부는 `dock_ids` 표가 비어 있으면 파레트 이름(`pallet_bolt_a`)을 `dock_id`로 보냄(`robot_ws/src/eyetoarm_amr/config/vda_connector.yaml` 13~15행). B 도킹 목록 `config/nav2/docks.yaml`은 D 자리 이름(`CELL_BOLT_A`·`CELL_BOLT_B`·`CHARGER_1`, D §4.5)을 씀. 파레트는 자리를 옮겨 다니므로 도킹 위치는 자리마다 고정이고, 파레트 이름 → 자리 표는 파레트가 옮겨지면 틀림. 제안: `dock_robot`의 `dock_id` = 그 `pick` 차례의 node 이름(D `layout.yaml`의 `vda_node_id`) | 이대로면 `dock_robot`이 「dock_id 없음」으로 실패 | 12/3 |
| BA-05 | A | **빠져나오기(`undock_robot`) 실패 뒤에는 이동 명령을 보내지 말아 주세요.** B 실측에서 부하가 클 때 TF 시각 어긋남으로 8회 중 1회 실패했고(Jazzy 도킹 서버에 허용 시간 설정 없음), 그 상태에서 이동하면 파레트 밑에서 돌다 다리에 닿음. A 상세설계 §6의 「`undock_robot` 실패 → `drop` 실패·사용자 확인」이면 충분함. 자동으로 `undock_robot`만 한 번 더 부르는 것(로봇은 직선 후진만 함)은 A가 정해 주세요 | 파레트·로봇 충돌 방지 | 12/6 |
| BD-05·BA-06 | D·A | **셀 자리를 벨트 반대쪽(−x)으로 3 cm 이상 빼 주세요 — 라이다·장애물 지도에서 벨트 프레임 레일이 x 0.420까지 장애물로 보여 파레트를 든 로봇의 벨트 옆 직진 여유가 모자람.** (2026-12-03 정정: 처음엔 「다리가 레일과 1 cm 충돌」이라 썼으나, `conveyor_belt_long/model.sdf`의 충돌 형상은 벨트 판 `belt_top`(x 0.45~0.65) 하나뿐이고 프레임 레일은 겉모양(visual)만이라 **Gazebo 물리 충돌은 없음**. D 계산(DA-05) 「벨트 판 x 0.45와 틈 0.02 m」는 물리로는 맞음.) 그러나 `gpu_lidar`는 겉모양을 보므로 레일(x 0.420, 높이 0.036~0.096 m, `frame.stl` 면 단위 계산, `CELL_1`·`CELL_2` 구간 전체)이 장애물 지도에 들어가고, 로봇 가운데 x 0.19 경로에서 레일까지 0.230 m(0.05 m 격자 실측 0.225 m) < 파레트(0.48 m) 든 로봇이 지나는 데 필요한 0.255 m(B `scripts/b_layout_clearance.py`). 벨트 판 기준으로도 0.260 m(여유 0.005 m). 빈 로봇은 괜찮음. 실물이면 레일은 몸체라 다리와 겹침. 자리 x 0.19 → **0.16 이하**를 제안. 팔이 상자에 닿는지(A), `layout.yaml`·DA-05·DA-13·DB-03 값(D)을 같이 봐 주세요. 참고: 지금 강의실 월드의 1~3주차 볼트 상자(x 0.66~0.78)도 프레임 겉모양(x 0.69까지)과 0.03 m 겹쳐 보임 | 벨트 옆 4.80 m 직진에서 Nav2가 파레트 든 경로를 못 만들 수 있음. B 도킹 정확도(DB-03)로는 풀 수 없는 배치 문제 | 12/4 |
| BA-07·BD-06 | A·D | **충전소 진입 방향: 앞으로 들어가기(자리 θ +π/2)로 정해 주세요.** 지금 Nav2 도킹(`ros-jazzy-opennav-docking` 1.3.14)은 「뒤로 들어가기」(`dock_backwards`)가 도킹 서버 전체에 하나뿐이라(`libopennav_docking_core.so`, 도킹 종류별 방향 설정 없음) **충전소만 뒤로 들어가게 할 수 없음**. 켜면 파레트 도킹도 뒤로 들어가 앞쪽 라이다로 다리를 못 봄. 지금 `CHARGER_1` θ −π/2(뒤로 진입, DA-14 D 제안)이면 준비 자세가 (−7.425, 6.15)로 교실 벽(y 5.95) 밖. **앞으로 들어가기**면 θ +π/2(로봇이 기둥을 보고 멈춤, DA-14에 D가 적은 「앞으로면 θ 180°」와 같음), 준비 자세 (−7.425, 4.85) = `PRE_CHARGER_1`. 빠져나올 때는 0.65 m 후진(교실 열린 쪽). 다른 안: (나) 충전소 전용 도킹 서버를 하나 더 띄움(A 연결부가 다른 액션 이름을 불러야 함) (다) 도킹 없이 `PRE_CHARGER_1`에서 충전(충전 반경 0.8 m 안). B가 (가)를 Gazebo로 시험함: 6/6 성공·6/6 D 허용 안(§9.2 2026-12-03) | 충전소 도킹이 지금 값으로는 시작부터 실패함(준비 자세가 벽 밖) | 12/4 |
| BA-08 | A | **셀 자리에 내려놓기(`drop`) 전에 `dock_robot`을 자리 자세로 불러 주세요(인식 없는 새 도킹 종류 `place_dock`).** 지금 `drop`은 `dock_robot` 없이 `navigate_to_pose`로만 들어가고(`robot_ws/src/eyetoarm_amr/eyetoarm_amr/docking.py:6`) 끝 허용이 xy 0.25 m(`config/nav2/amr_nav2_params.yaml:97`). 파레트를 들면 B 인식기가 아무것도 안 내서(`scripts/b_pallet_dock_detector.py:22`, #277) 지금 `pallet_dock`(인식 사용)으로는 내려놓기 도킹을 못 함. 제안: `PRE_CELL_*`까지 `navigate_to_pose` → `DockRobot` 목표 `use_dock_id=false`, `dock_pose`=자리 자세(`map` 프레임, `layout.yaml`의 `CELL_*`), `dock_type="place_dock"`, `navigate_to_staging_pose=false`(지금 `pick`과 같음, `nav2_dock_client.py:4`). 이 필드들은 `nav2_msgs/action/DockRobot.action` 목표에 있음. 서버는 이 목표로 임시 자리를 만들고(`docking_server.cpp:374~388`, `dock_type`이 등록된 종류가 아니면 `DOCK_NOT_VALID`) 준비 자세 이동은 건너뜀(254~257행). `place_dock`(`SimpleNonChargingDock`, `use_external_detection_pose: false`, `staging_x_offset: -0.65`)은 B가 `amr_nav2_params.yaml`에 넣음. 성공하면 서버가 `place_dock`을 기억해(362~366행) 그 뒤 `undock_robot`(빈 `dock_type`)은 그 종류로 지금처럼 직선 0.65 m 후진. 이 `dock_robot`이 실패하면 파레트를 든 채라, 내려놓지 않고 멈출지·재시도할지는 A가 정해 주세요. **지금 흐름의 빠져나오기는 안전함(참고):** `pick` 때 `dock_robot` 성공으로 서버가 `pallet_dock`을 기억하고(362~366행) `pick`~`drop` 사이에 `undock_robot`이 없어(`docking.py:80~111`) `drop` 뒤 `undock_robot`(빈 값, `nav2_dock_client.py:6`)도 `pallet_dock`으로 처리됨(602~605행) → 지금 로봇 자세에서 직선 0.65 m 후진(622·632행, `simple_non_charging_dock.cpp:135~141`). 단 그 사이 도킹 서버가 다시 켜지면 기억이 비고, 도킹 종류가 둘 이상이라 빈 값으로는 종류를 못 찾아(`dock_database.cpp:133~142`) `DOCK_NOT_VALID` 실패 → BA-05대로 사용자 확인. 근거 소스는 `ros-jazzy-opennav-docking` 1.3.14 GitHub 태그(설치본에는 헤더만 있어 같은 판 소스로 확인; 설치 바이너리와 한 줄씩 맞춰 보지는 않음 — 미확인) | DA-05 벨트 쪽 옆 ≤ 0.011 m·≤ 2°를 지키려면 마지막 0.65 m를 매 주기 바로잡는 도킹 제어기로 들어가야 함(§9.2 DB-03 회신). B 실측(12/3, `CELL_1` 6회): 6/6 성공, 방향 −0.2~+1.2°(≤ 2° 지킴), 옆 110~182 mm(AMCL 오차라 ≤ 0.011 m는 못 지킴) — 일반 주행 허용 0.25 m보다 낫고 방향을 맞추는 필요조건이며, 옆은 B 벨트 레일 인식으로 따로 바로잡음(시험 12/6) | 12/6 |
| BD-07 | D | **셀 길 옆 벨트 안쪽(레일 x 0.42~0.44 뒤)의 점유 칸을 지도에서 빼거나, 셀 길에서 라이다가 실제로 보는 것만 남긴 지도를 주세요(방법은 D가 정함).** D 지도 `sort_classroom_v1`은 셀 근처에서 레일 뒤 약 0.2 m(x 약 0.62)와 x 약 0.80에도 점유 선이 있는데, 셀 길의 라이다(0.04·0.06 m)는 앞 레일에 가려 이 선을 못 봄 | **B-22(셀 길 AMCL 벨트 쪽 +57~+159 mm)의 원인으로 봄.** AMCL `likelihood_field`는 가려짐을 따지지 않아, 로봇을 벨트 쪽으로 0.2 m 옮기면 레일에 맞은 점이 그 뒤 선에 겹쳐 정답의 84~90% 점수를 받음(셀 준비 자세·내려놓은 자리, B 오프라인 계산) → 평균이 벨트 쪽으로 밀림. 가려짐을 따지는 `beam` 모델로 바꾸면 Gazebo에서 옆 치우침이 사라졌으나 값 조정 중(B 상세설계 §7.1). 지도에서 빼면 AMCL 설정을 바꾸지 않고 풀릴 수 있음 | 12/9 |
| BD-08·BA-09 | D·A | **(2026-12-08 요청) 셀 길에서 파레트를 든 로봇이 설 자리와 돌 자리가 모자람 — 셀 줄 x 0.16과 준비 자세를 같이 다시 정해 주세요.** ① 셀 줄 x 0.16에서 파레트를 든 외곽(0.48 × 0.48, 반 폭 0.24 m) 가장자리 x 0.40, 레일 x 0.41 → 빈틈 0.01 m. Nav2 내접 반지름 0.25 m 안이라 경로 계획이 그 줄로 곧게 오지 못하고, 끝에서 옆으로 꺾다 `collision_monitor`에 막힘(B 상세설계 §7.1 12/8 행들). ② 제자리 회전은 몸 가운데 x ≤ 0.07에서만 됨(대각 반지름 0.34 m). ③ 지금 원래 지도에서 셀 길이 되는 것은 AMCL이 벨트 쪽으로 약 0.1 m 틀려 로봇이 실제로는 x 0.01~0.08에 서기 때문(BD-07을 고치면 사라짐). **B 시험(레일 뒤 선을 지운 지도 사본):** 준비 자세 x 0.16 → 준비 자세에서 멈춤, x 0.08 → 도착 8/8이나 2번 약 1분 멈춤·`place_dock` 7/8. **묻는 것:** (가) 셀 줄을 −x로 옮길 수 있는지(팔 닿는 거리 DA-05와 함께, BD-05·BA-06과 같은 방향) (나) 파레트 윗판 높이가 레일·벨트 프레임보다 높아 실제로는 위로 지나가는지(그렇다면 셀 길에서는 외곽을 몸체로 둘 수 있음) (다) 준비 자세 `PRE_CELL_*`의 x를 0.07 이하로 두고 마지막 옆 맞춤은 도킹이 하는 안에 동의하는지 | 레일 뒤 선을 지운 지도(BD-07)를 쓰면 셀 길이 막힘 | BD-07과 함께 | 원래 지도의 AMCL 치우침에 기대는 지금 상태 |
| BA-10 | A | **(2026-12-10) 연결부 Nav2 결과 기다림을 벽시계에서 시뮬 시계로.** `nav2_motion.py` 26~29행 `_wait`가 `threading.Event.wait(timeout_s)`(벽시계)로 기다림. 시뮬이 실시간보다 느리면 Nav2가 시뮬 시계로 아직 도는 중인데 연결부가 먼저 실패로 끊음. `vda_connector_node.py` 109행 `dock_timeout_s` 120·93행 `nav_timeout_s` 300·110행 `undock_timeout_s` 60도 같은 문제 **B 패치 초안(2026-12-11):** [`docs/design/patches/BA-10_sim_wait.patch`](patches/BA-10_sim_wait.patch) — 새 `sim_wait.py`(use_sim_time이면 노드 시계로 한도, 벽시계 상한 ×20), nav·dock·undock·motion·settle 결과 기다림을 시뮬 시계로, 접수·서비스·잠금은 벽시계 유지. main `84ab8a8`에 `git apply` 됨, 시험 `test_sim_wait.py` 4개 추가·관련 72 passed. Gazebo 저 RTF 미검증. 위험: Gazebo가 멈추면 실패 보고가 최대 ×20 늦음 | 비실시간 회차(E EF-01, D §9 비실시간 로그)에서 B 동작이 끝나기 전 실패로 보고됨 | 12/11 |
| BA-11 | A | **(2026-12-10) 셀 직선 `drive_on_heading` 전에 방향 검사(2° 넘으면 직진하지 않음).** `graph_drive.py` `_spin` 뒤 멈춘 위치 추정으로 줄 방향과 차를 다시 재서 2°를 넘으면 다시 돌거나 실패. `drive_on_heading`은 방향을 고치지 않아 run1에서 10.2° 틀어진 채 0.917 m에 +0.165 m(= 0.917·sin 10.2°) 벨트 쪽으로 밀림(D 통합시험 §9.4). B는 spin 넘침 원인(감속 한도 불일치)을 `config/nav2/amr_nav2_params.yaml` `behavior_server`에서 고침(§9.2 2026-12-10 행) | spin을 고친 뒤에도 AMCL·도착 뒤 관성 회전 몫이 남음. 다시 재서 도는 방식(A B-24에서 뺀 것)은 spin이 맞아야 쓸 수 있음 | 12/11 |
| BA-12 | A | **(2026-12-10) run3 o2 불필요한 후퇴·0.52 m 지나침 원인 확인.** 이미 `CELL_1`에 있는데 `TP_CELL_1`로 물러났다가 `PRE_CELL_1`까지 다시 들어갔고, 두 번째 `backup`이 `TP_CELL_1`(y −3.75)을 지나 y −4.2677에서 멈춤(D 통합시험 §9.7 375행, §9.10 14번) | 그 뒤 navigate가 105로 실패(D §9.7 377~378행). 연결부 길 만들기 쪽이라 B가 못 고침 | 12/11 |
| BA-13 | A | **(2026-12-10) 창고 설정에 `dock_mode: nav2`·`dock_check: topic`·`drop_zone` 넣기.** main `amr_nodes_warehouse.yaml`은 `dock_mode: none`(15행)·`dock_check: distance`(53행), `vda_connector_warehouse.yaml`에 `drop_zone` 없음. 넣으면 `test_warehouse_config.py`의 강의실 판과 다른 값 목록(`WH_DIFF`)도 같이 고쳐야 함. 도킹 DB는 B launch 기본 `config/nav2/docks.yaml`이 이미 창고 값(`scripts/amr_nav2.launch.py` 148행)이라 `docks:=` 지정은 필요 없음 | 창고 판에서 Nav2 도킹·출하 칸 바닥 구역 검사가 꺼진 채 돎([운송 시나리오](../scenarios/운송_시나리오.md) 시작 조건·표 11번) | 12/11 |
| BA-14 | A | **철회(2026-12-11 Gazebo: 파레트 든 채 TP_CELL_1 ↔ AISLE_R_E ↔ AISLE_R_F 왕복, 멈춘 자리 TF − 정답 평균/최대 `scan` 32/57 mm, `scan_filtered` 63/108 mm, 방향 0.8/2.2° · 0.5/1.0°. run3 o2의 0.57 m 이상 오차 재현 안 됨. RTF ≈ 0.7·`navigate_to_pose`만, 연결부 그래프 주행 아님).** 다리는 라이다에 보이나(든 뒤 0.40 m 안 점 `scan` 59·`scan_filtered` 41) AMCL `z_rand` 0.5라 둔감한 것으로 봄(추정). 남은 원인 후보(추정): 통합의 낮은 RTF(≈ 0.1)에서 AMCL 갱신·TF 지연. 아래는 철회 전 원래 내용. **(2026-12-10, 가설·검증 전) 통합 실행에서 AMCL도 다리 지운 스캔(`scan_filtered`)으로.** run3 o2 navigate 1(→ `AISLE_R_E`)이 SUCCEEDED인데 정답 (0.007, −3.203)이 목표 (−0.60, −3.75)에서 0.82 m. 도착 허용이 xy 0.25 m(`config/nav2/amr_nav2_params.yaml` 103행)라 AMCL 오차가 0.57 m 이상이었던 셈(D 통합시험 §9.7 376행). 파레트를 들면 다리가 라이다에 계속 보이는데 AMCL은 다리 지우기 전 스캔을 씀(`config/nav2/amr_nav2_params.yaml` 51행 `scan_topic: scan`, `scripts/integration_stack.launch.py` 116행·`scripts/integration_setup.py` 132행 「AMCL은 scan 그대로」). 통합 실행 사본(`nav2_params_copy`)에서만 바꾸고, B 단독 `amr_nav2.launch.py`는 다리 지우기 필터가 없으니 `scan` 유지. 파레트를 든 채 주행해 TF − 정답을 비교한 뒤 확정(A·B 같이) | 들고 가는 동안 위치를 크게 잃으면 Nav2 성공 응답이어도 실제로 엉뚱한 곳에 섬(run3 o2 105 실패 전 단계) | 12/11 |
| BA-15 | A | **(2026-12-10, 오프라인 계산·Gazebo 미검증) 그래프 위치를 모를 때 진입 node를 「가장 가까운 node」가 아니라 「목적지까지 가장 짧은 AISLE node」로.** 지금은 `graph_drive.py` 137행 `nearest_turn_node`(`route_graph.py` 142행)로 AMCL에서 가장 가까운 회전·통로 node로 감. 12/10 17:14 실행에서 출발 (−2.98, 1.00) → `CELL_1`이 `AISLE_L_F`로 들어가 랙을 한 바퀴 돎(연결부 로그 「그래프 위치 모름 … → 가까운 통로 node AISLE_L_F」). 제안: AISLE kind node 가운데 「AMCL에서 곧은 거리 + 목적지까지 `shortest` 길이」가 가장 작은 것(`_start_node`에 goal 전달, `graph_drive.py` 124·170행). 계산(D 지도+keepout 격자, 로봇 반지름 0.25 m 띄운 최단 길 + 그래프 길): `CELL_1` 24.6 → 9.8 m(`AISLE_R_E`), `SHIP_1` 14.9 → 10.2 m, `SHIP_2` 15.9 → 10.3 m, `CHARGER_1` 9.3 → 4.6 m, `CELL_2` 7.9 m 같음. 곧은 거리로 골라도 격자 길로 고른 것과 같은 node. TP_* node는 진입 navigate가 정밀 BT 없이 가서(`graph_drive.py` 144행) 바로 이어지는 직선이 위험하므로 후보에서 뺌. `test_graph_drive.py` 242행도 새 기준으로 | 위치를 모르는 출발마다 불필요하게 길게 돌고, 벽시계 한도·AMCL 오차에 노출되는 시간이 늘어남 | 12/11 |
| BA-16 | A | **(2026-12-11) `integration_stack.launch.py` 278~280행 `amr_nav2` 호출 인자에 `"pallets": ",".join(pallets)` 한 줄 추가.** B 단독 `amr_nav2.launch.py`에서 파레트 붙이기 브리지가 없어 들기가 안 됨(작업자 Gazebo 확인) → B가 `pallets` 인자(기본 `pallet_p1,pallet_p2`)를 선언해 `amr_spawn`으로 넘기려 함. 그런데 `test_integration_stack_launch.py::test_default_plan_includes_everything_with_explicit_arguments`가 하위 launch 인자를 모두 명시해 넘기길 요구해 A 한 줄이 먼저 필요함(통합은 `spawn:=false`라 동작 영향 없음). A 반영 뒤 B 변경을 올림 | B 단독 실행에서 파레트 들기 시험 불가(작업자가 브리지를 손으로 띄워 우회) | 12/11 |
| BD-09 | D | **(2026-12-10) 도착 판정을 Nav2 결과만으로 하지 말고 TF − 정답 대조를 같이.** run2에서 Nav2는 성공 응답이었지만 실제 `PRE_CELL_1`에서 0.233 m, TF − 정답 0.228 m(D 통합시험 §9.6 338행). 정지 뒤 고정 창(N1 방식)으로 | B 도착 판정(정밀 도착 BT)은 TF(AMCL) 기준이라 AMCL 오차는 B가 스스로 못 봄 | 12/11 |
| BD-10 | D | **(2026-12-10) run3 navigate 1 끝의 `raw_tf` 값.** D §9.7 376행에는 정답 (0.007, −3.203, 56.4°)만 있음. 같은 시각 TF 값이 있어야 105 실패가 AMCL 오차인지 경로 문제인지 B가 가를 수 있음 | BA-12와 함께 run3 o2 원인 가르기 | 12/11 |
| BA-17 | A | **(2026-12-12) 다리 지우기 필터 여유 `polygon_padding` 0.015 → 0.03.** `config/scan_filter.yaml`과 값을 고정한 `test_scan_filter_config.py` 26행, 노드 기본값(`scan_footprint_filter_node.py` 48행)을 같이 바꿔 주세요. 지금 경계(0.24 + 0.015 = 0.255 m)를 든 파레트의 앞다리 점이 2~6 mm 벗어나(도킹 때 파레트 가운데가 base_link와 조금 어긋남 + 라이다 잡음 σ 5 mm) 자기 다리가 장애물로 찍힘. **A가 고쳐 main에 반영(PR #442, §9.2).** **그 전에 B가 같은 값의 패치로 시험(12/13, 같은 main, Gazebo 화면·RViz 켬, CPU 부하·팔·에이전트 없음, RTF 0.64):** 편도 운반 24/24를 다시 시도 없이 성공, Collision Ahead 0, 새어 나온 스캔 편도당 0~18장. CPU 부하를 건 패치 시험과 팔 포함 전체 통합은 안 함 | E EB-05의 「Collision Ahead」 원인(§9.2 12/12 EB-05). 주의: 파레트 가장자리 3 cm 안의 실제 물체도 지워짐 | 12/14 |
| BA-18 | A(영향 E) | **(2026-12-13) 들기 노드가 도킹 신호(`dock/state`)를 짧은 한도까지 기다린 뒤 판정하게 해 주세요(예: 1~2 s, 값은 A가 정함).** CPU 부하 시험에서 `pick` 4번 중 1번이 「도킹 확인 안 됨: 도킹 신호 None, 들지 않음」으로 실패했습니다. `docking_server`의 「Docking was successful!」(1797088922.2756) 9 ms 뒤에 들기 노드가 거절(1797088922.2850)했습니다. **부하 없이도 났습니다(12/13, Gazebo 화면·RViz 켬, `cd6b5e3` + 로컬 B 변경):** 2번째 `pick`에서 도킹 성공(1797092370.0389) 5 ms 뒤 같은 글로 거절(1797092370.0440). 지금까지 `pick` 20번 중 4번입니다(부하·화면 없음 0/4, CPU 부하 36개 1/4, 화면 켬 3/12). 화면을 켠 마지막 시험의 2번은 다시 시도해 모두 성공했습니다. 코드로 본 원인: `docking.py` 477행이 신호 토픽을 낸 바로 뒤 들기 서비스를 부르는데, `lift_node.py`는 토픽을 입력 노드 실행기에서, 서비스를 다른 실행기에서 처리해 순서가 보장되지 않습니다. `_dock_from_topic`(200~206행)은 기다리지 않고 한 번만 봅니다. **A가 고쳐 main에 반영(PR #442, §9.2).** 그 전의 B 시험 패치 — 신호가 올 때까지 최대 2 s(가안, 벽시계) 기다린 뒤 판정. **BA-17과 같은 시험에서 「도킹 확인 안 됨」 0/24.** 24번 중 7번은 `pick`이 신호보다 먼저 처리됐고(고치기 전이면 실패할 경우) 0.5~1.2 ms 기다려 성공했습니다(시험 사본에만 넣은 측정 줄로 잼, 패치에는 없음). 신호를 0.3 s 늦추는 시험도 패치에 들어 있습니다. 알아 둘 점: 신호가 정말 없거나 다른 파레트면 실패가 2 s 늦어지고, 그동안 들기 노드의 다른 서비스도 기다립니다 | 도킹에 성공하고도 `pick`이 `ACTION_FAILED`가 됨. 붙이기 전에 빠져나와 안전하게 실패하고 E가 다시 시도할 수 있음. 들기 노드를 둘로 나눈 #750 때문에 새로 생겼는지는 확인 안 함 | 12/14 |
| BA-19 | A(영향 E) | **(2026-12-13) 놓을 점을 못 정해 건너뛰는 일이 이어지면 로그에 다시 한 줄 남겨 주세요(E EB-06 3번).** `scripts/run_pipeline.py`의 `_PlaceTableProvider`는 건너뛴 이유를 이유마다 처음 한 번만 적습니다(`_noted`, 1580~1593행). 그래서 12/13 E 실행에서 `PLACE_OBS_MISSING` 985건이 이어졌는데 화면 로그에는 나오지 않았습니다. 제안: 같은 이유가 이어지면 N초마다(예: 30 s, 값은 A가 정함) 「이유, 이어진 시간, 건수」를 한 줄 적고, 놓을 점이 다시 정해지면(`TABLE`) 풀림을 한 줄 적기. 결정 내용은 바뀌지 않습니다 | E는 요청을 B에 냈지만 파일과 이 기능(#608)이 A 것이라 A에 넘깁니다. 로그만의 문제라 시연 동작에는 영향 없음 | 12/14 뒤도 됨 → **(12/15) A 고침, main 반영(PR #463, `61107e3`)** |
| BA-20 | A | **(2026-12-13) 도킹에 성공한 뒤 로봇이 멈춘 것을 보고 `pick`을 보내 주세요(시연 뒤도 됨).** 최신 main `7ab95cf` 통합 실행에서 출하장의 빈 파레트를 다시 들 때마다 파레트가 로봇 진행 방향으로 약 1 cm 밀렸습니다(들기 노드 자세 기록, 뗌 → 다시 붙임: P2 y −3.7065 → −3.7163, P1 y −3.6989 → −3.7083, 2/2). P2는 「Docking was successful」 17 ms(벽시계) 뒤에 붙었습니다. 로봇이 다 멈추기 전에 붙어 함께 미끄러진 것으로 봅니다(추정, 밀리는 순간의 자세 기록은 없음). **(2026-12-14 보충) PR #452를 넣은 재실행에서도 3/3(9.2·9.9·9.9 mm)이라 합쳐 5/5이고, 셀에서는 벨트 쪽이라 여유가 작습니다:** `CELL_2`의 P2가 T5 들 때 x 0.1648 → 0.1747로 밀려, 벨트 레일(x 0.42, `frame.stl`)까지 원래 20 mm이던 틈이 방향 0.68°까지 넣어 계산하면 약 2.5 mm만 남았습니다. Gazebo 벨트는 충돌 모양이 `belt_top`뿐이고 레일은 겉모양만 있어 닿아도 시뮬에는 나타나지 않습니다. 실제 로봇에서 셀 파레트를 들기 전에는 고쳐야 합니다. 첫 들기 2번은 파레트가 처음 자리 그대로였습니다. 제안: 충전소의 `charger_settle_s`처럼 짧게 기다리거나 속도 0을 확인 | 운반에는 지장이 없었고 4번째 운반 중에 실행을 끝내 쌓이는지는 확인하지 못함 | 시연(Gazebo) 뒤, 실제 로봇 전 → **(12/15) 아직 열림**(`43957a5..d4758f8`에 관련 커밋 없음) |
| BA-21 | A·C | **(2026-12-14) 시뮬이 느릴 때 볼트 목표가 `TRACK_LOST`로 실패하는 것과 종류가 어긋나는 것 확인.** PR #452를 넣은 전체 실행에서 끝난 볼트 목표 19건 중 16건 성공, 3건 실패(모두 볼트 B: `TRACK_LOST` 2, `TRACK_CLASS_MISMATCH` 1). **① A:** `live_slot.py`는 영상이 **벽시계 1.0 s**(`frame_timeout_s`) 끊기면 추적을 초기화합니다. 영상 간격이 시뮬 0.067 s라 RTF 약 0.067 아래에서는 정상 영상도 한도를 넘습니다. 이번 실행(RTF 약 0.06~0.18)의 `track_stream.jsonl`에 `frame_timeout` 950·`reconnect` 1129건, 앞 실행(RTF 약 0.12~0.17)은 둘 다 0건. 제안: 시뮬에서는 시뮬 시각으로 재거나 한도를 늘리기. **② C:** `gazebo_sort_executor.py` 752~758행은 앞 목표 때 남은 메시지를 새 추적기에 먼저 넣습니다. 그 사이 `tracker_epoch`가 바뀌었으면 옛 값이 기준이 되어 `track_stream_tracker.py` 158행에서 바로 `TRACK_LOST`가 됩니다(목표 `91b0b43f`, 실패한 줄은 로그에 없어 추정). 제안: 목표 capture보다 앞선 메시지의 epoch는 기준으로 쓰지 않기. **③ A:** 목표 `db84ae23`은 첫 확정 사진(길이 33.0 mm, 볼트 A)에 종류가 고정된 채 다음 사진(38.8 mm, 볼트 B)으로 목표가 나가 어긋났습니다(`track_class_lock.py`, 첫 사진이 짧게 재진 이유는 미확인) | 실패한 뒤에도 다음 볼트로 이어져 실행은 멈추지 않았음. 시연 때는 Gazebo 창을 하나만 띄우고 충전기를 꽂아 RTF를 높게 두는 것을 권함 | ①·②는 시연 전이면 좋음, ③은 뒤도 됨 → **(12/15) ①·②·③ A 고침, main 반영(PR #463: ① `af45600`, ② `e0be089`, ③ `fd997a1`)** |
| BA-22 | A(영향 C) | **(2026-12-15) 시뮬이 느릴 때 `live_sort_part`가 C 결과를 기다리는 한도(`result_limit_s`)를 시뮬 시각으로 재 주세요(BA-21 ①과 같은 방식).** main `d4758f8` 전체 통합 실행(`logs/integration_20261215_095514`, 통합 세션 stack 로그 13042~13577행)에서, 이 목표 구간 RTF는 약 0.055였습니다(시뮬 7.3 s / 벽시계 133 s). C 목표 `92dcb6ab`(BOLT_A)는 `B_GOAL_RECEIVED`(벽시계 1797300097.2)부터 `BIN_COUNT`(1797300234.8)까지 벽시계 137 s가 걸렸습니다. A `src/eyetoarm/vision/live_sort_part.py`는 `result_limit_s` 120 s(104행 `DEFAULT_RESULT_WATCH`)를 266행에서 단조 벽시계(`time.monotonic_ns`)로 재고 383행에서 한도와 비교해 1797300215.6에 `UNKNOWN RESULT_TIMEOUT`으로 끝냈습니다. 그리고 바로 다음 목표 `42c1cc58`을 보냈고, C가 1797300216.25에 `status=FAILED reason=BUSY`로 거절했습니다. 원래 목표는 실제로 성공했습니다(`BIN_COUNT P1/sort_bin_bolt_a count=1`). 제안: 시뮬에서는 시뮬 시각으로 재고 벽시계 상한을 따로 두거나(BA-21 ①의 `live_slot.py`처럼), 앞 목표의 C 결과가 올 때까지 다음 목표를 보내지 않기 | 낮은 RTF에서 분류 한 건이 `UNKNOWN`으로 기록되고 다음 목표 하나가 `BUSY`로 버려짐. 볼트를 잃지는 않음(`BIN_COUNT`로 들어감). `BUSY`로 버려진 목표를 다시 보냈는지는 확인 못 함. 실행 전체(`stack_run1.log`)에서 `RESULT_TIMEOUT` 3건(`92dcb6ab` 13502행·`9c104ae6` 14049행·`7faea0ac` 16968행), C의 `BUSY` 거절 2건(`42c1cc58` 13505행·`d7164a50` 16981행). `9c104ae6`도 실제로는 성공(14090행 `BIN_COUNT`) | 시연(Gazebo) 전이면 좋음 |
| BA-23 | A | **(2026-12-15) keepout 필터의 수명 관리자 `lifecycle_manager_filters`에도 `bond_timeout` 30 s를 넣어 주세요.** 이 관리자는 `scripts/integration_stack.launch.py` 458행에서 만들고, 설정은 `scripts/integration_setup.py` 282~284행(`keepout_filter_servers.yaml`)에 `use_sim_time`·`autostart`·`node_names`만 있어 Nav2 기본 4 s(벽시계)입니다. B는 Nav2 쪽 관리자를 30 s로 올렸습니다(§9.2 12/15 Nav2 heartbeat 행). 제안: 282행 사전에 `"bond_timeout": 30.0` 한 줄 | 아직 꺼진 적은 없음. 꺼지면 keepout 지도가 사라져 로봇이 막힌 곳으로 경로를 낼 수 있음 | 시연(Gazebo) 전이면 좋음 → **(12/15) A 고침, main 반영(PR #469, `843f4e0`)** |
| BA-24 | E·A | **(2026-12-15, 시연 뒤 참조) 출하장에서 빈 파레트를 다시 들지 않게 해 주세요.** 지금은 꽉 찬 파레트를 출하장에 내려놓고(`SWAP`) 비운 뒤(`EMPTY_PALLET`) 나중에 다시 들어 셀로 돌려놓습니다(`planner.py:343-376`). 두 가지 안: ① 출하장에 내려놓고 조금 뒤로 빠졌다가, 비운 것으로 보고 다시 들어 셀로 가져감 ② 내려놓지 않고 잠깐 기다렸다가 비운 것으로 보고 그대로 셀로 가져감. B는 ②를 권합니다: 다시 들 때 생기는 약 1 cm 밀림(BA-20, 8번 중 8번)이 생기지 않고, 출하장 도킹·빠져나오기·다시 들기가 빠져 실패할 기회가 줄어듭니다. 또 SHIP_2는 SHIP_1 안쪽이라(`slots.yaml` `passes_through`) 지금은 두 파레트가 거의 같이 차면 먼저 나간 파레트가 뒤에 들어온 파레트가 나갈 때까지 못 돌아옵니다(12/15 통합 실행 `logs/integration_20261215_194024`, 볼트 상한 3: T1 P1→SHIP_2 끝난 뒤 T2 P2→SHIP_1, P1 복귀 대기). ①은 출하 장면이 남지만 BA-20을 함께 고쳐야 합니다 | 출하장에서 다시 들 때마다 파레트가 밀리고, 두 파레트가 같이 차면 복귀가 늦어짐. 실제 장비에서는 ②도 사람이 비우는 동안 로봇이 기다리는 시간을 정해야 함 | 시연 뒤 |
| BA-25 | A | **(2026-12-15) 통합 스택이 B Nav2 launch 프로세스를 끊기 전 기다림을 5 s에서 15 s로 늘려 주세요.** `scripts/integration_stack.launch.py:269-270` `_launch_process`의 `ExecuteProcess`에 `sigterm_timeout="15"`, `sigkill_timeout="5"`를 넣으면 됩니다. 지금은 launch 기본값(5 s)이라 Ctrl+C 5 s 뒤 B launch 프로세스에 SIGTERM이 가고, SIGTERM을 받은 launch는 자식을 두고 바로 끝납니다(`launch/launch_service.py:204-210`). 그래서 B가 F15(종료 뒤 `velocity_smoother` 남음)를 막으려고 B launch 종료 대기를 2+2 s로 줄였는데(PR #467), 운반 중에는 Nav2 수명 관리 정리에 약 5.2 s가 걸려(12/15 GPU 실행 로그: Ctrl+C `…878.17` → 관리자 정리 끝 `…883.34`) `collision_monitor`(−15)·`route_server`(255)·`docking_server`(SIGKILL) 등이 비정상 종료됐습니다(통합 시험 피드백). B는 B launch를 8+2 s로 되돌릴 준비를 로컬에 해 두었고(`scripts/amr_nav2.launch.py:144-145`, 시험 `test_outer_waits_longer_than_inner`), 이 값은 바깥 기다림이 10 s보다 길어야 고아가 생기지 않으므로 A 수정과 같이 올립니다 | 운반 중 종료 때 Nav2 노드가 정리 중에 끊겨 비정상 종료. B만 늘리면 F15 고아가 다시 생길 수 있음 | 시연 전이면 좋음(시연 뒤도 됨) |

### 9.2 회신 기록

| 날짜 | 누가 | 번호 | 내용 |
|---|---|---|---|
| 2026-12-01 | 담당자 A | BA-01 | **동의(A 결정).** 지점 이동은 A 연결부(`eyetoarm_amr` 패키지 `vda_connector` 노드)가 Nav2 `navigate_to_pose`(`nav2_msgs/NavigateToPose`) 액션을 부릅니다(지금 구현). `dock_robot`·`undock_robot` 호출은 아직 없어 B 안대로 넣습니다(A 일정 12/3~12/6). `dock_robot` 성공 결과를 들기 노드의 도킹 확인으로 씁니다. 지금은 Gazebo 자세로 본 로봇-파레트 수평 거리 0.10 m 이하(가안) 또는 도킹 토픽 입력으로 확인합니다. 도킹 실패는 붙이기 전 실패라 자동 재시도 1회 대상입니다. 액션 이름은 로봇 이름공간을 붙인 `/amr1/…`입니다. 근거: [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §5.2 D8·§6, `robot_ws/src/eyetoarm_amr/eyetoarm_amr/vda_connector_node.py`·`lift_node.py` |
| 2026-12-01 | 담당자 A | BA-02 | 들기 노드가 `/amr1/lift/load_state`(`std_msgs/String`, JSON `{"attached", "pallet_id"}`, TRANSIENT_LOCAL)를 냅니다. 지금은 파레트가 **붙었음을 확인한 때** `attached: true`가 되고, 들기 판 0.03 m(±5 mm) 올림 확인은 그 뒤 `pick` 동작 성공으로 끝납니다. 내려놓고 뗀 뒤에는 `attached: false`입니다. 외곽을 바꿀 신호로 쓰도록 올림 확인 뒤를 이 토픽에서 알 수 있게(예: 필드 `lifted` 추가) 12/6까지 맞춥니다. JSON 문자열 형식을 바꿔야 하면 같이 맞춥니다. 근거: [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §4.3, `robot_ws/src/eyetoarm_amr/eyetoarm_amr/lift_node.py`·`lift_sequence.py` |
| 2026-12-01 | 담당자 A | BA-03 | **동의(A 결정).** 지금 파레트 치수(가안, A 작업 기록 #470): 윗판 0.48 × 0.48 × 0.02 m, 윗판 밑면 높이 0.20 m(윗면 0.22 m), 다리 0.03 × 0.03 m 네 귀퉁이, 다리 중심 x·y ±0.225 m(다리 안쪽 간격 0.42 m). 치수가 바뀌면 이 표에 회신 행을 더해 알립니다. 파레트 크기는 담당자 D와 12/2에 정합니다([D 지도·좌표 상세설계](D담당_지도_좌표_상세설계.md) §12). 근거: [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §4.2, `simulation/models/pallet/model.sdf`, `scripts/pallet_sdf.py` |
| 2026-12-02 | B → D | D 12/2 넘김: `BinObservation` 필드(D §7.3) | **동의.** `scripts/b_color_bin_observer.py`가 D 안과 같은 이름으로 냄: `stamp_ns`(SIM_TIME), `frame_id`=`world`, `camera`=`overview_cam`, `color`, `part_class`, `slot_id`, `generation`, `center_m`. `top_z_m`·`yaw_rad`는 아직 재지 않아 `null`(D 「모르면 NaN」), `confidence`는 지금 찾음 1·못 찾음 0. B가 더 넣은 것: `found`, `bin_id`, `plane_z_m`(중심을 내린 평면 = 상자 바닥 높이). 메시지 파일을 `eyetoarm_interfaces/msg/BinObservation.msg`로 둘지 D와 정할 때까지 `/b/bin_observations`에 `std_msgs/String` JSON으로 냄 |
| 2026-12-02 | B → D | 관측 정확도 (측정) | sort_cell 관전 카메라 실제 영상 1장, Gazebo 상자 자리(`frames.yaml` `bins`)와 비교. 평면 z 0.00: 볼트 A **1.1 cm**, 볼트 B **0.4 cm**, 너트 6.3 cm. 평면 z 0.04: 2.5·2.6·2.9 cm. 놓는 목표는 볼트만(D §7)이라 기본 평면 = 상자 바닥(0.00). 모두 D `r_match` 0.10 m 안. 파레트 위 상자는 `--plane-z`로 바닥 높이(약 0.22, D §4.2)를 줌. 한 장·고정 자리 측정이라 12/8 실측에서 다시 잼 |
| 2026-12-02 | B → D·A | 벨트 색 (발견) | **컨베이어 벨트가 초록**(HSV H 68~69, S 151~156)이라 볼트 B 상자 초록(H 74~75, S 100~108)과 가까움. 처음 색 구간으로는 벨트를 상자로 잡아 오차 0.26~0.30 m. 초록 구간을 H 72~80·S 85~130으로 좁혀 벨트 픽셀 0개 확인. 조명·월드가 바뀌면 다시 재야 함. 상자 색이나 벨트 색을 바꿀 때는 B에 알려 주세요(A 월드 소유) |
| 2026-12-02 | B → D | `T_obs_ttl` | 카메라는 40 Hz(`overview_camera/model.sdf` 19행)지만 B 노드의 실제 발행 주기는 **아직 재지 않음**. D 안(B 주기의 3배)에는 동의하고, 값은 발행 주기를 잰 뒤 답함 |
| 2026-12-02 | B → D | 지도 해상도 0.05 m | **동의.** 파레트는 지도에서 빠지고(D §5.2) 도킹 마지막 정렬은 B 인식이 맡으므로 지도 해상도가 다리 간격(0.42 m)을 풀 필요가 없음. 12/7 위치 찾기 시험에서 모자라면 0.025 m로 |
| 2026-12-02 | B → D | 도킹 방식(D §6.4 ①·②) | **① 파레트 인식 기준 정렬에 동의**(B 상세설계 §4.1 2번 라이다 다리 인식과 같음). 지금 Nav2 설정(`config/nav2/amr_nav2_params.yaml`)은 `use_external_detection_pose: false`라 기준 자세로만 들어가는 상태이므로, 12/3~12/6에 다리 인식 자세를 넣는 쪽으로 바꿈. 도킹 목록 `config/nav2/docks.yaml`은 D §4.5 자리 가안(`CELL_BOLT_A`·`CELL_BOLT_B`·`CHARGER_1`)으로 바꿔 둠 |
| 2026-12-02 | B (정리) | — | B가 임시로 만든 시험 월드·지도(`b_nav_test`)는 지움. 창고 배치·지도는 D, 월드 파일 반영은 A 몫(D §2.1). `scripts/amr_nav2.launch.py`는 이제 `map:=`(D 저장 지도)을 꼭 받음 |
| 2026-12-02 | B (A 회신 받음) | BA-01·BA-02 | 확인. ① 들기 완료 신호: main에 `/amr1/lift/load_state` JSON `lifted` 필드가 들어옴(`lift_node.py` 11행). **B는 `lifted: true`를 외곽 바꿈(0.40 × 0.30 → 0.48 × 0.48 m) 신호로, `lifted: false`를 되돌림 신호로 씀.** ② 도킹 호출: A `dock_mode: nav2`(기본 `none`)에서 `dock_robot`을 `navigate_to_staging_pose: false`로 부름 → 준비 자세까지는 A가 `navigate_to_pose`로 데려온다는 뜻으로 받음. `dock_id`는 BA-04 |
| 2026-12-02 | B → E | 놓을 상자 표 형식(E 상세설계 §4.7 「B 회신 대기」) | **동의.** B 관측은 표 항목(`PlaceTableEntry`)의 그 종류 `generation`을 그대로 붙여 냄(`b_color_bin_observer.py` `on_table`). 표가 바뀌면 다음 영상부터 새 세대로 내고 옛 세대 관측은 내지 않음. E 12/2 회의 #22(`BinObservation`, 종류별 세대)와 같음 |
| 2026-12-02 | B (D 받음) | D §4.4·§5.4·§10 | B 할 일로 받음: ① 파레트 위로 높아진 상자가 링크 카메라의 벨트 시야를 가리는지 확인(D §4.4, 측정 전) ② 12/7 D 지도로 Nav2·AMCL 띄우고 위치 찾기 정확도(기준 안 0.03 m·2°)·수렴 시간 함께 잼 ③ 12/8 도킹 허용 오차 실측 |
| 2026-12-02 | B → D | `T_obs_ttl` (값) | **제안: 0.25 s (SIM_TIME).** 실측(sort_cell): 관측 간격 25 ms(카메라 40 Hz 모든 장 처리), 받는 쪽에서 본 관측 나이 최대 **80 ms**. D 안 「주기의 3배」= 75 ms는 최대 나이보다 짧아 정상 관측도 버림 → 최대 나이 80 ms + 주기 3배 75 ms에 여유를 둔 0.25 s. 창고 월드·부하가 바뀌면 다시 잼(B 상세설계 §7.1) |
| 2026-12-02 | B → D | 도킹 허용 오차 실측(D §6.4 「측정 전」) | 라이다 다리 인식 도킹 구현(B 상세설계 §4.3). B 임시 월드 실측 4회: 앞뒤 −4.6~−10.3 mm, 옆 −2.1~−3.4 mm, 방향 +1.5~1.9° → D 안(±0.03 m, ±0.02 m, ±3°) 안. 처음 제어 설정(`k_phi` 3)은 방향 +3.6~4.4°로 D 안을 넘어 8로 바꿈. 파레트는 밀리지 않음. 12/8 D 지도·A 파레트 월드에서 다시 잼 |
| 2026-12-02 | B → A | 도킹·외곽 연결 (알림) | ① `amr_nav2.launch.py`가 다리 인식기(`/amr1/detected_dock_pose`)와 외곽 전환 노드를 기본으로 띄움. ② A가 `dock_robot`을 `navigate_to_staging_pose: false`로 부르면 **로봇이 파레트 가운데 0.65 m 앞, 파레트 쪽을 본 자세에 있어야** 다리를 찾음(인식기는 로봇 앞 35° 안의 다리 짝만 처음 잡음). ③ 외곽은 `lift/load_state`의 `lifted`만 봄 |
| 2026-12-02 | B → C | BC-01 (C §9.4 질문) | 최신 경로 = `/amr1/plan`의 `header.stamp`가 가장 큰 것(`map`, SIM_TIME, 이동 중 약 1초마다 통째로 다시 옴). 끝·폐기 신호 = `/amr1/navigate_to_pose/_action/status`의 SUCCEEDED·CANCELED·ABORTED(Nav2는 빈 경로를 보내지 않음). 도킹 마지막 0.65 m는 경로 없음. Gazebo 측정 근거는 §9.5 |
| 2026-12-02 | D → B | BD-01 | 점유 지도는 `config/logistics/map/sort_classroom_v<n>.pgm`·`.yaml`입니다. 12/3에 `simulation/worlds/sort_classroom.sdf`에서 처음 매핑하고 D 상세설계 §5.4를 통과한 판을 전달합니다. 배치 v0의 `map_id`는 `sort_classroom_v0`입니다. 프레임은 `map`이며 시작 자세 world (−2.975, 1.65, 0)에서 매핑하고 저장 YAML의 원점을 보정해 `world`와 맞춥니다(§5.3). 창고 지도 v0는 첫 시도 기록입니다. 협업 요청은 [D 협업 요청 초안 4~5주차 절](D담당_협업_요청_초안.md#45주차-물류-연동--지도좌표-협업-요청-2026-12-02) DB-07에 있습니다(문서 반영). |
| 2026-12-02 | D → B | BD-02 | 준비 자세 = 접근점 `PRE_*`(도킹 목표에서 진입 반대쪽 0.65 m, D §6.3). 도킹 목표는 파레트 가운데에 `base_link`, 향은 자리 θ. 12/2 A 결정으로 셀 자리가 `CELL_1`(0.19, −0.50, θ +π/2)·`CELL_2`(0.19, 0.50, θ −π/2)로 바뀌고 v0 값은 오늘 `config/logistics/layout.yaml`, `docking.yaml`은 12/6, 허용 오차는 D §6.4. 셀 자리 내려놓기 옆 방향 허용은 벨트 틈 2 cm 때문에 다시 정함(D 요청 DB-03), `docks.yaml` 이름 바꿈 요청은 DB-04 |
| 2026-12-02 | D → B | BD-03 | `CHARGER_1`과 `PARK`는 같은 위치(world −7.425, 5.50, −π/2)입니다. 출하장은 `SHIP_1`·`SHIP_2`이고 `STAGE` 위치는 사용자 결정 대기입니다. 도킹 자세는 12/6 `docking.yaml`에 제공하며 충전소 허용 오차안은 ±0.10 m·±10°입니다. 셀은 회전 지점부터 4.80 m 직진하며 그중 4.56 m를 벨트 옆으로 지납니다(DB-07). |
| 2026-12-02 | D → B | BD-04 | B가 내는 `/b/bin_observations`(`std_msgs/String` JSON, 위 12/2 행)를 그대로 입력으로 받음. `found`·`bin_id`·`plane_z_m`도 받음(`found` 거짓은 후보에서 뺌). `top_z_m`가 `null`이면 자리 기준 높이를 씀. msg 파일로 옮길지는 12/6에 정함. 셀에 같은 색 상자가 둘이 되어 (`slot_id`, 종류)별 상자 기준 위치를 `layout.yaml`에 넣음(D 요청 DB-05) |
| 2026-12-02 | B → D | DB-05 (같은 색 상자 둘) | **반영.** `b_color_bin_observer.py --layout config/logistics/layout.yaml`이 `slots[].bins[]`의 (`slot_id`, 종류)별 기준 가운데에서 `r_match` 0.10 m 안의 가장 가까운 색 영역을 고름. 평면 높이 = 기준 z − 0.04(상자 바닥, 파레트 위 0.22 m), 출력 `plane_z_m`에 그대로. E 표가 없으면 layout의 모든 (자리, 종류)를 냄. 합성 영상 시험: 셀 둘·같은 색 둘씩에서 4개 모두 제자리, 오차 1 cm 안(`tests/unit/test_b_color_bin_observer.py`). layout에 없는 `slot_id`(옛 이름)는 예전처럼 가장 큰 영역 |
| 2026-12-02 | B → D | DB-07 (너트 상자, 발견) | **강의실 월드의 너트 상자 (0.55, 4.87)는 `overview_cam` 화면 밖**(투영 u ≈ 3410 px, 화면 폭 960; 카메라 자세는 `sort_classroom.sdf`·`sort_cell.sdf` 같음). 볼트 상자 4개는 화면 안(u 175~599). B 관측은 너트에 `found: false`, `in_view: false`(새 필드)를 냄. 너트는 운반하지 않는 고정 상자(D14)라 **D는 너트 놓는 목표에 `layout.yaml` 기준 위치를 써 주세요(BD-04 「found 거짓은 후보에서 뺌」 그대로).** 너트 상자를 카메라로 봐야 하면 카메라 추가가 필요 — A·D가 정함 |
| 2026-12-02 | B → D | DB-06·DB-07 (시작 자세, 지도 경로) | **동의.** 매핑·위치 찾기 모두 world (−2.975, 1.65, θ 0)으로 띄움: `amr_nav2.launch.py ... world_name:=sort_cell map:=config/logistics/map/sort_classroom_v<n>.yaml x:=-2.975 y:=1.65 yaw:=0.0`(x·y·yaw가 로봇 생성과 AMCL 초기 자세에 함께 들어감, launch 44행). launch 머리말의 계획 경로를 `sort_classroom_v<n>`·`sort_classroom.sdf`로 고침. 기본값 (0, 0)은 강의실에서 팔 받침 자리라 쓰지 않음. 도킹 목록 이름(DB-04)·벨트 옆 정확도(DB-03)는 B 다른 작업으로 따로 회신 |
| 2026-12-02 | B → D·A | 충전소 도킹 실측 (알림) | B 시험 월드에 A `charging_station`을 놓고 6회씩(인식 없이 자리 자세로 들어감). `docking_threshold` 0.10이면 0/6이 D 허용(±0.10 m·±10°) 안 — 앞뒤 −143~−185 mm(덜 들어감)·방향 4.7~12.7°. **0.03으로 바꿈**(`amr_nav2_params.yaml` `charger_dock`): 3/6 허용 안, 앞뒤 평균 −73 mm, 방향 2.0~5.6°. 남는 옆 약 −100 mm는 AMCL 위치 오차(서 있을 때 잰 TF 오차 94 mm). D 저장 지도로 AMCL이 좋아지는지 12/7에 보고, 그래도 넘으면 충전소 뒤 기둥(라이다 평면에 보임, A 모델 주석)을 인식하는 방법을 B가 제안함. 또 빠져나오기 TF 실패(BA-05 원인)를 줄이려 도킹 제어기 `transform_tolerance` 0.1 → 0.3 s(TF 지연 실측 최대 0.142 s) |
| 2026-12-02 | 담당자 A | BA-04 | **동의(A 결정).** `dock_robot`의 `dock_id`는 그 `pick`이 붙은 VDA node의 `nodeId`(D `layout.yaml`의 `vda_node_id`)로 합니다. 파레트 이름(`loadId`)은 붙일 파레트를 고르는 데만 씁니다(들기 서비스 `lift/{loadId}/…`, 도킹 신호 `dock/state`). `dock_ids` 표는 열쇠가 `nodeId`이고 이름이 다를 때만 쓰는 덮어쓰기입니다(표에 없으면 `nodeId` 그대로). `pick`이 edge에 붙어 도킹할 자리를 모르면 도킹·붙이기 없이 그 `pick`을 실패로 끝냅니다. **구현함(사본, A 작업 기록 #540, 커밋 전)** — `main` `139b515`은 아직 예전대로 표가 비면 파레트 이름을 보냄(`robot_ws/src/eyetoarm_amr/config/vda_connector.yaml` 13~15행, `robot_ws/src/eyetoarm_amr/eyetoarm_amr/docking.py` 40~42·87행). 근거: [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §6.1·§8 |
| 2026-12-02 | 담당자 A | BA-05 | **동의(A 결정).** `undock_robot`이 실패하면 연결부가 자동으로 **한 번만** 다시 부릅니다(로봇은 직선 후진만 함). 그래도 실패하면 `drop`을 실패(`FAILED`)로 끝내고 「파레트 밑에 있음」 상태를 켭니다. 그동안 VDA `state` `errors`에 `UNDER_PALLET`(`FATAL`, 프로젝트 이름)을 싣고, 새 `order`와 같은 `orderId` 갱신은 모두 `MOBILE_ROBOT_NOT_AVAILABLE`로 거부해 로봇을 움직이지 않습니다. `instantActions`(`cancelOrder`·`stopCharging`)는 받습니다. 사람이 위치를 확인한 뒤 연결부 서비스 `~/clear_under_pallet`(`std_srvs/Trigger`, 이름 임시)로 풉니다(연결부를 다시 켜도 풀림). **구현함(사본, A 작업 기록 #540, 커밋 전)** — `main` `139b515`은 아직 다시 부르지 않고 `drop`을 실패로 끝내기만 하며 새 `order` 거부도 없음(`robot_ws/src/eyetoarm_amr/eyetoarm_amr/docking.py` 108~111행). 근거: [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §5.2 「이동 로봇 실패」(D8)·§6.1·§8 |
| 2026-12-02 | 담당자 A | (알림) 로봇·파레트 높이 변경, B 검토 4번 | **A 결정(#542).** 로봇·파레트를 낮춤: 파레트 윗면 0.100 m(컨베이어 윗면과 같음), 판 두께 0.015 m, 다리 높이 0.085 m(다리 굵기 0.03 m·안쪽 간격 0.42 m·바깥 0.48 × 0.48 m는 그대로), 로봇 몸체 z 0.015~0.060 m, 라이다 평면 **0.04 m**(예전 0.08 m), 들기 판 윗면 0.074 → 0.124 m(들기 폭 **0.05 m**, 예전 0.03 m). 도킹할 때(들기 전)는 라이다가 파레트 밑면 0.085 m 아래라 다리를 봅니다. **A 코드 검토 4번(운반 중 들고 있는 파레트 다리가 라이다 평면에 남아 충돌 감시가 멈춤)은 A 쪽에서 해결:** 들면 다리 밑이 0.05 m(허용 하한 0.045 m)로 라이다 0.04 m보다 높아 운반 중 자기 다리를 보지 않습니다. B가 자기 다리 점을 걸러낼 필요는 없습니다. B 코드에는 라이다·다리 높이 고정값이 없어(다리 간격 ±0.225 m·굵기 0.03 m만) 수치 변경은 없을 것으로 봅니다. 모델: `simulation/models/amr_lowdeck`, `pallet*`, 근거: A 로봇실행 상세설계 §4.1 |
| 2026-12-03 | 담당자 A | BD-05·BA-06 | **수락(A 결정).** 셀 자리 x를 0.19 → 0.16 이하로 옮기는 데 동의합니다. 팔 도달을 다시 계산했습니다(C 실행기 경로 식, Gazebo 아님, A 작업 기록 #556): x 0.16·0.13 모두 네 상자 24/24 해, 그리퍼–옆 상자 최소 0.101·0.103 m(기준 0.05), 받침 회전 최대 114°·119°, 놓기 전 먼저 올림 필요 없음. 참고로 0.07까지 계산상 한계 없음. 값은 D가 정하고(`layout.yaml`·DA-05·DA-13), A는 정해진 x로 실행기 상자 설정(`config/robot/bin_layout_pallets.yaml`)과 설계서 §4.2.1을 고칩니다. B 통로 폭 도구를 A 라이다 높이 0.04 m로 돌려도 셀 진입로 결과(0.225 m)는 같았습니다. 근거: A 로봇실행 상세설계 §4.2.1 |
| 2026-12-03 | 담당자 A | BA-07 | **수락(A 결정).** 충전소는 앞으로 들어가기(자리 θ +π/2, 준비 자세 `PRE_CHARGER_1`). A 연결부가 `startCharging` 앞에 `dock_robot`(`dock_id` = 그 node `CHARGER_1`, BA-04 규칙)을 부르고, 충전 뒤에는 다음 order가 로봇을 움직이기 전에 `undock_robot`(2회까지)을 부릅니다. 도킹이 실패하면 충전하지 않고 `startCharging`을 실패로 끝냅니다. 충전소 모델 방향은 D 값(BD-06)을 따릅니다. 근거: A 로봇실행 상세설계 §6.2 |
| 2026-12-03 | B → A·D | BA-07·BD-06 (충전소 앞으로 진입, 시험 결과) | **(가) 앞으로 들어가기는 동작함.** 강의실 월드 `sort_classroom.sdf`(충전소 `charger_1` (−7.425, 5.50))에서 `CHARGER_1` θ만 +π/2로 바꾼 도킹 목록 사본으로 6회(매번 `TP_SHIP` (−7.425, 1.65)에서 출발, 준비 자세 = `PRE_CHARGER_1` (−7.425, 4.85)). **도킹 6/6 성공·재시도 0, 빠져나오기 5/5 성공, D 허용(±0.10 m·±10°) 6/6 안.** 앞뒤 −42.5~+13.4 mm(평균 −22.1), 옆 −76.4~−23.4 mm(평균 −47.4), 방향 −0.8~+0.9°, 도킹 16.6~18.9 s. 로봇이 기둥을 보고 서도 기둥 앞면(자리에서 0.325 m)과 몸체 앞(0.20 m) 사이가 0.125 m 남음. 한계: D 저장 지도가 아직 없어 **월드에서 잘라 만든 지도**(라이다 평면 0.08 m, `b_layout_clearance.py` 격자)로 AMCL을 돌림 — 12/2 시험(B 시험 월드 사본 (3.2, −1.3)·다른 지도, 3/6 허용 안)보다 옆 오차가 작은 것은 지도 차이일 수 있음. D 저장 지도로 12/7에 다시 잼 |
| 2026-12-03 | B → D | DB-03 (셀 진입 옆 정확도, 초안 + B 실측) | **결론: 각도 ≤ 2°는 지킴(−0.2~+1.2°), 벨트 쪽 옆 ≤ 0.011 m는 못 지킴(옆 110~182 mm).** 원인은 제어기가 아니라 AMCL 위치 추정 오차. BA-08(내려놓기 전 `dock_robot`)은 일반 주행 허용 0.25 m보다 낫고 방향을 맞추는 **필요조건**이지만 그것만으로는 모자람 → B가 벨트 레일 인식으로 옆을 바로잡는 방법을 시험함(아래). 지금 흐름은 「바로잡는 도킹」이 아니라 Nav2 주행 끝(허용 0.25 m)이라 DA-05를 지킬 수 없음. 지금 A `drop`은 `dock_robot` 없이 `navigate_to_pose`로 자리까지 감(`robot_ws/src/eyetoarm_amr/eyetoarm_amr/docking.py:6`, xy 허용 0.25 m `config/nav2/amr_nav2_params.yaml:97`). 파레트를 들면 B 인식기가 멈춰(`scripts/b_pallet_dock_detector.py:22`) 인식 기준 도킹도 못 함. **둘째 질문 답: BA-08대로 하면 마지막 0.65 m는 「바로잡는 주행」.** Nav2 도킹 제어기는 50 Hz(`amr_nav2_params.yaml:356`)마다 지금 로봇 자세에서 목표까지 거리·각을 다시 재고(`opennav_docking` 1.3.14 `docking_server.cpp:437~448`) 곡률을 새로 냄(`nav2_graceful_controller` `smooth_control_law.cpp:114~123`, 위치와 향을 함께 맞춤, `k_phi` 8·`k_delta` 2). 한계 셋: ① 목표는 시작 때 `odom`에 한 번 고정되고(273행) 인식이 없으면 바뀌지 않음(`simple_non_charging_dock.cpp:154~157`) — 시작 순간의 AMCL 위치 오차가 끝까지 남음(인식 없는 충전소 진입 옆 −23~−76 mm, 위 12/3 행). ② 바퀴 미끄럼 같은 `odom` 어긋남은 못 바로잡음. ③ 목표를 0.25 m 더 앞으로 늘려 잡고 가다(444~447행) 자리에서 `docking_threshold` 안에 들면 멈춤(`simple_non_charging_dock.cpp:244`) — 멈춘 뒤 옆 오차는 그 거리만큼 남을 수 있음. **B 실측(2026-12-03, BA-08 방식):** 강의실 월드 `sort_classroom.sdf`, 월드에서 자른 지도, 임시 설정 사본에 `place_dock` 추가, `CELL_1` (0.19, −0.50, +π/2), 매회 (0.19, −2.0)에서 출발, 파레트 안 듦, 6회. 도킹 6/6 성공·재시도 0, 빠져나오기 5/5, 걸린 시간 26.8~38.1 s. 끝 오차: 앞뒤 −27.9~+27.7 mm(평균 +6.6), **옆 +110.5~+182.1 mm(평균 +136.4, 6/6 로봇 왼쪽 = 월드 −x, 벨트 반대쪽)**, 방향 −0.2~+1.2°. 파레트가 벨트 옆을 지나는 마지막 0.37 m 동안 옆 +110~+191 mm(Gazebo 정답 자세 약 2 Hz 기록) — 들어가는 동안 줄지 않음. 도킹 끝에서 AMCL·TF 추정이 정답과 125.7 mm(옆 −118.1 mm, 방향 −3.0°) 어긋남(`scripts/b_amcl_accuracy.py`) → 위 한계 ①(목표가 시작 때 `odom`에 고정)과 맞음. `docking_threshold` 0.02에서 시간 초과 0/6(≤ 0.011은 안 재봄 — 미확인). DB-07의 회전 지점 → 자리 4.80 m 중 도킹 제어기 구간은 끝 0.65 m(`staging_x_offset` −0.65)뿐이고, 앞 4.15 m Nav2 경로 추종(`RegulatedPurePursuitController`, `amr_nav2_params.yaml:100`)은 **안 잼**(끝 0.65 m의 옆 오차가 이미 AMCL로 정해지므로). **위험:** 이번엔 6/6 −x 쪽이었으나 방향은 AMCL 치우침에 달려 있음(왜 −x인지는 미확인). 같은 크기가 벨트 쪽(+x)으로 나면 벨트 판(틈 0.02 m)에 닿음. **B 다음 제안:** 내려놓기 진입 때 라이다로 벨트 프레임 레일(x 0.420 직선)을 보고 옆을 바로잡는 인식(파레트 인식기처럼 `detected_dock_pose`를 냄). 아직 개발 전이며 12/6 목표로 B가 시험함. BD-05·BA-06(자리를 −x로)과 함께 봐 주세요. **한계:** 월드에서 자른 지도(D SLAM 지도 아님), 파레트를 안 든 상태(든 파레트 다리가 라이다를 가려 더 나빠질 수 있음), `CELL_1`만, 6회 |
| 2026-12-03 | B → D·A | DB-03·BA-08 (후속: 레일 인식으로 옆 바로잡기) | **레일 인식을 쓰면 DA-05를 지킴.** 파레트를 든 동안 라이다로 벨트 프레임 레일(x 0.420 직선)을 찾아 도킹 목표의 옆·방향을 매 스캔 바로잡는 인식기 `scripts/b_rail_dock_detector.py`를 만듦(파레트 인식기와 같은 토픽, `attached`로 번갈아 냄). Gazebo 강의실 `CELL_1` 6회: **옆 +0.0~+2.6 mm·방향 −1.6~+0.1°(인식 없음 +110~+182 mm)**, 앞뒤 +2.3~+43.4 mm. **D에 확인할 것: 내려놓기 앞뒤 허용** — 레일은 앞뒤를 모르고 AMCL 몫이 남아 파레트 도킹 앞뒤 ±0.03 m는 6회 중 2회 넘음. 허용이 ±0.03이면 셀 앞뒤 기준(예: 벨트 끝·팔 받침 같은 앞쪽 고정물)을 B가 찾아봄. A에게: BA-08(`drop` 전에 `dock_robot`, `dock_type: place_dock`)은 그대로 필요함 — 레일 인식은 `dock_robot` 안에서만 쓰임. **BD-05 실측 근거 추가:** 파레트를 든 외곽(0.48 m)으로 셀 진입로를 빠져나오는 Nav2 주행이 5/5 「경로 못 만듦」 — 자리 x 0.19 → 0.16 이하(A 수락함)를 D가 `layout.yaml`에 넣어 주세요. 한계: `CELL_1`만 6회(상세설계 §7.1) |
| 2026-12-04 | 담당자 A | BA-08 | **수락(A 결정 2026-12-03).** 셀 자리(`CELL_1`·`CELL_2`) `drop` 앞에 A 연결부가 `dock_robot`을 부릅니다: `use_dock_id` false, `dock_pose` = 자리 자세(`map`, 지금 D `layout.yaml` v0 `CELL_1` (0.19, −0.50, +π/2)·`CELL_2` (0.19, 0.50, −π/2), D가 BD-05로 x를 바꾸면 A 설정 `vda_connector.yaml` `place_dock.poses`를 따라 고침), `dock_type` `place_dock`, `navigate_to_staging_pose` false. 성공하면 들기 노드 `drop` → `undock_robot`이고, 이때 `undock_robot` 목표의 `dock_type`을 `place_dock`으로 채웁니다(도킹 서버가 다시 켜져 기억이 비어도 빠져나오게). 출하장·충전소와 그 밖의 `undock_robot`(빈 값)은 그대로입니다. **실패 처리(A 결정 「나」):** 첫 `dock_robot`이 실패하면 `undock_robot`(`dock_type` `place_dock`)으로 한 번 물러났다가 `dock_robot`을 한 번 더 부릅니다. 물러나기는 지금 자세에서 직선 0.65 m 후진입니다(opennav_docking 1.3.14 `docking_server.cpp` 602~605·622·631~632행, `simple_non_charging_dock.cpp` 135~143행으로 확인, 회전 없음). 물러나기가 실패하면 다시 도킹하지 않습니다. 물러나기 실패나 두 번째도 실패면 파레트를 든 채 멈춥니다: 들기 `drop`을 부르지 않고 `drop` 실패, VDA `state` `errors`에 `PLACE_DOCK_FAILED`(`FATAL`, 프로젝트 이름)를 싣고 새 `order`를 거부하며, 사람이 확인한 뒤 연결부 서비스 `~/clear_under_pallet`(`std_srvs/Trigger`, BA-05와 같은 서비스)로 풉니다. 참고: 첫 `dock_robot` 안의 서버 재시도(`max_retries` 3)가 준비 자세로 되돌아가는 주행은 도킹 제어기 주행이라 직선이 보장되지 않습니다(B 설정). **구현함(사본, A 작업 기록 #568, 커밋 전).** 남은 것: Gazebo 확인(레일 인식기와 이어서). 근거: [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §6.2·§8 |
| 2026-12-04 | D → B (받음) | 지도 상태(D 협업 요청 초안 ⑥, D 상세설계 §14 12/3) | **지도 전달 보류, 아직 넘겨받은 지도 없음.** `sort_classroom_v0`(slam_toolbox 0.05 m)은 D §5.4 「지도 = 월드」 미달, `sort_classroom_v1`(odom 중심 0.025 m)은 통과했지만 옛 로봇(라이다 0.08 m) 판이라 둘 다 커밋·전달 안 함. 새 로봇(라이다 0.04 m)은 벨트 받침을 거의 못 봐 D가 A에 라이다 높이 조정을 요청(DA-17, 참조 B). 회신 뒤 D가 지도를 다시 만듦 |
| 2026-12-04 | B (A 회신 받음) | DA-17 (라이다 높이, B 영향) | A가 #318에서 회신: 라이다 높이만 바꾸지 않고, 운반 중 든 파레트 다리를 `laser_filters`로 스캔에서 지우고 외곽을 파레트 크기로 냄(라이다 가안 0.06 m). B가 할 일은 A 협업 요청 B-19(Nav2·도킹 인식기가 지운 스캔·외곽 토픽을 받도록)로 이어감 |
| 2026-12-04 | B → A | B-19 (운반 중 지운 스캔·외곽, A 협업 요청 0.41) | **방향(운반 중 자기 파레트 다리를 스캔에서 지움)에 동의.** **외곽 발행 겹침:** Nav2 외곽은 B가 이미 바꾸고 있음 — `scripts/b_footprint_switcher.py`가 `lift/load_state` `lifted` true면 0.48 × 0.48 m, false면 0.40 × 0.30 m를 `local_costmap/footprint`·`global_costmap/footprint`에 1 s마다 다시 냄(#276·#278), `scripts/amr_nav2.launch.py` 106·117행에서 기본으로 뜸. 동작 서버·충돌 감시는 costmap의 `published_footprint`를 받으므로(`config/nav2/amr_nav2_params.yaml` 235·236·342행) 이 노드가 떠 있으면 든 외곽으로 검사함. A도 같은 토픽에 내면 발행자가 둘이 되어 외곽이 오갈 수 있음(「모를 때」 규칙도 A 파레트 크기, B 그대로 둠으로 다름) → **외곽 발행은 지금처럼 B가 맡음(B 결정 2026-12-04, B 상세설계 §3.3·위 9.0 「A §8 들기 뒤 외곽 바꾸는 시점」).** A는 필터용 다각형만 내고 Nav2 외곽 토픽(`*_costmap/footprint`)에는 내지 말아 주세요. **메시지 형식:** Jazzy costmap(1.3.14)이 받는 외곽은 `geometry_msgs/Polygon`(`/opt/ros/jazzy/include/nav2_costmap_2d/nav2_costmap_2d/costmap_2d_ros.hpp` 361행). `PolygonStamped`는 costmap이 내는 `published_footprint`(355행)라 A 상세설계 §4.1 2번 형식과 다름. **① Nav2:** 지역 지도 `voxel_layer`·전역 지도 `obstacle_layer`(155·187행)·충돌 감시(352행)·AMCL(49행)의 스캔을 `scan_filtered`로 바꿀 수 있음(토픽 이름만 바꿈). 도킹 서버 충돌 확인은 지금처럼 끔(379행). **② 인식기:** 레일 인식기는 지운 스캔(파레트를 든 동안 돌고, 앞 다리(옆 ±0.225 m)가 레일(옆 0.23 m, `layout.yaml` CELL_1 x 0.19 ↔ 레일 x 0.420)에 붙어 찍힘). 파레트 인식기는 들기 전에만 돌아 원래 스캔 그대로. **③ 라이다 높이:** A가 높이를 확정해 알리면 `b_layout_clearance.py` `LIDAR_Z`(36행)·레일 인식기 `LIDAR_Z_M`·`RAIL_MAP`(48·51행)을 바꾸고 다리·레일 인식을 다시 잼. A 필터 노드가 생기면(`ros-jazzy-laser-filters` 이 PC 미설치) 위 설정을 바꿔 시험함 **12/4 ② 준비:** 두 인식기에 `--scan`(기본 `scan`), `amr_nav2.launch.py` 인자 `pallet_scan`·`rail_scan`(기본 `scan`). 필터가 생기면 `rail_scan:=scan_filtered`만 바꿈 |
| 2026-12-04 | B → A | B-16 (도킹 시작 옆 오차·받침 가까운 다리, A 협업 요청 0.40) | **① 준비 자세에서만 도착 허용 좁히기: 가능.** 지금 도착 판정은 하나뿐(`config/nav2/amr_nav2_params.yaml` 88행 `goal_checker_plugins`, 100·101행 xy·yaw 0.25). B가 정밀 도착 판정(예: xy 0.05 m)과 그것을 쓰는 BT 파일을 만들고, A는 준비 자세로 가는 `navigate_to_pose` 요청의 `behavior_tree` 칸에 그 파일 경로만 넣음(Jazzy `NavigateToPose.action`의 `behavior_tree`, `nav2_tree_nodes.xml` 166행 `FollowPath` `goal_checker_id`). 도킹 중 인식을 놓친 원인(error_code 904)은 확정 못 함(B도 12/3에 6회 중 2회 같은 시간 초과) → A 시험 기록(bag·로그)을 받으면 봄. **② 받침이 뒤 다리와 1 cm: A가 본 현상은 코드 동작과 맞음.** 인식기가 0.02 m 안 점을 한 덩어리로 묶어(`scripts/b_pallet_dock_detector.py` 46·89행) 받침과 다리가 한 덩어리가 되고, 다리 폭 기준 0.08 m(43·99행)를 넘어 다리 후보에서 빠짐. 받침 크기(D-16)가 정해지면 그 형상으로 합성 스캔 시험 뒤 처리를 넣음 **12/4 ① 구현:** `precise_goal_checker`(xy·yaw 0.05, 임시)와 `config/nav2/bt/b_nav_to_pose_precise.xml`. **A가 할 일:** 준비 자세로 가는 `navigate_to_pose` 요청의 `behavior_tree`에 그 파일 절대 경로(저장소 루트 + `config/nav2/bt/b_nav_to_pose_precise.xml`)를 넣음. 다른 주행은 그대로(빈 값 = B 기본 BT). B Gazebo 5회: 준비 자세 참값 옆 ≤ 71 mm·방향 ≤ 6.8°(보통 판정 옆 ≤ 199 mm), 남은 오차는 위치 찾기 몫(B 상세설계 §7.1). **12/4 ② 먼저 넣음(받침 크기 전):** 폭이 넓어 빠지던 덩어리에서 받침 면(점이 가장 많이 올라가는 직선, 0.006 m 안·5점 이상, 가안)을 빼고 그 앞 좁은 조각을 다리 후보로 둠(`scripts/b_pallet_dock_detector.py` `occluding_pieces`). 합성 스캔 630자세에서 참 파레트 놓침: 틈 0/0.5/1/1.5/2 cm일 때 403/401/331/175/40 → 모든 틈에서 18~20(받침 없을 때 20). 가짜 짝은 오목 모서리만 293 → 310, 나머지 같음. 스캔 한 장 최악 3.7 ms(전 약 1 ms). 시험 `tests/unit/test_b_pallet_dock_detector.py`(받침 틈·폭은 인자). D-16 받침 크기가 정해지면 그 값으로 다시 잼 |
| 2026-12-04 | B → A·D | B-17 (전역 경로가 파레트 밑을 지남, A 협업 요청 0.40) | **제안: 파레트 자리를 전역 지도에만 출입 금지 구역(keepout)으로 둠**(지도를 둘로 나누지 않음). D-18의 벨트·팔 받침 출입 금지 지도에 파레트 자리를 함께 넣어 주세요(D). AMCL은 원래 지도를 쓰므로 위치 추정에 영향 없음. 파레트 밑으로 드나들 때는 경로 계획기를 쓰지 않음 — 들어갈 때 도킹 제어기(충돌 검사 끔, `amr_nav2_params.yaml` 379행), 나올 때 `undock_robot`·`backup`(B-18) — 그래서 NavFn 출발 칸 문제에 걸리지 않음. 지역 지도에는 넣지 않음(동작 서버 충돌 검사가 막히지 않게) |
| 2026-12-04 | B → A | B-18 (통로 node에서만 회전, 셀 직선 구간, A 협업 요청 0.40) | **① 출발 제자리 회전:** 경로 방향과 로봇 방향 차가 0.785 rad(45°)를 넘을 때만 제자리에서 돌고, 그 아래는 곡선으로 따라감. 도착 때는 목표 방향으로 제자리 회전(`amr_nav2_params.yaml` 120~122행). → Nav2를 통로 node 사이에서만 쓰면 회전은 통로 node에서만 생김. 접근점처럼 셀 줄 안 지점을 Nav2 목표로 주면 그 자리에서 돌 수 있으므로 셀 4.15 m는 `drive_on_heading`·`backup`으로만. **② 직선 동작 사용: 이견 없음.** `undock_robot`은 충돌 검사를 하지 않아 막히지 않음. `backup`·`drive_on_heading`은 지역 지도와 파레트 크기 외곽(0.48 m)으로 충돌을 검사함(233·235행). 셀 자리 x 0.19에서는 파레트 끝 0.43이 레일 x 0.420을 넘어 막힐 수 있음(B 12/3 실측: 같은 조건 Nav2 경로 계획 5/5 실패, 위 DB-03·BA-08 후속 행). 셀 자리 x ≤ 0.16(BD-05, A 수락)이 D `layout.yaml`에 들어간 뒤 B가 Gazebo로 두 동작이 막히지 않는지 시험함 |
| 2026-12-06 | B (알림) → D·A | 12/6 혼자 동작 판정 | **달성 아님(B 상세설계 §8).** 강의실 월드에서 출하장 파레트 도킹 → 셀 내려놓기(레일 인식) → 충전소 도킹을 한 바퀴로 이어 5바퀴: 단계 37/38 성공. 파레트 도킹 D 허용 3/5(방향 −6.1°·−3.6°), 충전소 2/4(옆 −104.5·−106.0 mm), 셀 내려놓기 옆 5/5·방향 4/5. **셀에서 나가는 주행 1/5 실패:** 빠져나온 뒤 AMCL이 진입선보다 벨트 쪽 0.10 m에 있다고 봐 경로를 못 만들었고, 복구 동작이 로봇을 벨트 프레임 밑으로 밀어 넣음(레일 visual만, 몸 안 막힘). 임시 지도라 원인은 추정. B가 기다리는 것: **D** — 저장 지도(이것으로 다시 잼), 셀 자리 x ≤ 0.16(BD-05·BA-06), 셀 내려놓기 앞뒤 허용값(앞뒤 +3.7~+77.6 mm), `CHARGER_1` θ +π/2(BA-07, `layout.yaml`은 아직 후진 진입). **A** — 들기·운반 중 스캔 필터(B-19), 라이다 높이 확정. 수치는 B 상세설계 §7.1 「12/6 혼자 동작 판정」 행 |
| 2026-12-06 | B → D | BD-05·BA-06 (셀 자리 x 0.16, 시험 결과) | **D 결정(12/4, x 0.16)을 실측으로 확인.** (이 행을 쓸 때 D 결정이 main에 아직 없어 「권함」으로 썼다가 #327을 받고 고침.) 강의실 월드·B 임시 지도에서 셀 길 왕복 4회씩: 두 안 모두 8/8 성공, 내려놓은 실제 몸체~레일 빈틈 0.19안 0.083 m → **0.16안 0.113 m(+30 mm)**, 옆 +2.3~+4.6 mm(DA-05 지킴). B 레일 인식기는 `layout.yaml` 자리 x를 그대로 따라가므로 D가 `CELL_1`·`CELL_2`·`PRE_CELL_*`·`TP_CELL_*`의 x만 바꾸면 됨. **D에게 알릴 것:** ① 셀 길에서 AMCL 위치가 늘 벨트 쪽으로 +22~+137 mm 틀림(임시 지도, 원인 확인 안 됨) — D 지도에서 같은 시험을 다시 하니 지도 받는 대로 알려 주세요. ② 내려놓기 앞뒤 −90.5~+146.2 mm(AMCL 앞뒤 오차, 레일로 못 고침) — DB-03의 앞뒤 허용값이 필요합니다. 수치는 B 상세설계 §7.1 「셀 길 반복」 행 |
| 2026-12-06 | B (D 받음, #327) | D 협업 요청 0.11 「B 고칠 곳」 표 | **반영.** `config/nav2/docks.yaml` `CELL_1`·`CELL_2` x 0.19 → 0.16, `CHARGER_1` θ −1.5708 → +1.5708. `tests/unit/test_b_color_bin_observer.py` `REFS` → (0.235·0.085, ∓0.35, 0.14), `plane_z_m` 0.22 → 0.100(같은 파일 97행의 옛 높이 0.26도 `REFS` 값으로 바꿈 — 안 바꾸면 「기준에서 먼 상자」 시험이 실패), `b_color_bin_observer.py` 주석 0.22 → 0.100, 사용 예 x 0.16(`amr_nav2.launch.py`·`b_dock_trials.py`). B 계산 시험 154개 통과, 색 관측 `--selftest` OK |
| 2026-12-06 | B → D·A | D 지도 v1로 12/6 혼자 동작 (알림) | **D 지도에서 혼자 동작 달성(B 상세설계 §8).** 출하장 도킹 → 셀 내려놓기 → 충전소 도킹 3바퀴 단계 24/24, 파레트·충전소 D 허용 3/3, 내려놓기 옆·방향 3/3. **D에게:** ① 셀 길에서 AMCL이 벨트 쪽으로 +57~+125 mm 틀림(B 임시 지도와 같은 쪽·크기 → 지도 탓 아님, 원인 확인 안 됨) ② 내려놓기 앞뒤 −145~+58 mm — 앞뒤 허용값 필요(DB-03). **A에게:** v1은 라이다 0.06 m 가안 지도, Gazebo 로봇은 0.04 m로 돌림 — 라이다 높이 확정 뒤 다시 잼(B-19 ③) |
| 2026-12-07 | B (알림) → D | 셀 길 AMCL 벨트 쪽 오차 — 지도 탓 아님 | 정답 자세에서 스캔을 D 지도 v1에 맞춰 보니 가장 잘 맞는 자리가 정답 옆 ±20 mm 안 → **D 지도는 맞음, D가 고칠 것 없음.** AMCL 측정 모델 폭을 좁혀도 오차가 그대로라 B가 다른 원인(방향 −2~−9°가 늘 한쪽, odom·IMU)을 봄. 수치는 B 상세설계 §7.1 「셀 길 AMCL 오차 원인」 행 |
| 2026-12-07 | B → A | B-20 (라이다 0.06 m 레일 옆 다리·레일 인식기 입력, A 협업 요청 0.45) | **먼저 알릴 것: A 시험 자리는 옛 x 0.19.** D가 12/4에 셀 자리를 x 0.16으로 바꿨고(#327, `config/logistics/layout.yaml` 35·45·101·102행) B는 12/6에 따랐지만, A 설정 `robot_ws/src/eyetoarm_amr/config/vda_connector.yaml` 12·13·37·38행은 아직 0.19. x 0.16이면 벨트 쪽 다리 바깥 면 0.400과 레일 앞면 0.420 사이가 0.020 m(0.19일 때는 다리가 레일 선에 −0.010 m 걸침). **B 합성 시험**(강의실 월드 z 단면 + 파레트 다리 레이캐스트, A 라이다 181점·σ 5 mm, 준비 자세 30장·옆 0/±0.1/±0.2 m에서 곧게 들어가기 61장씩. 합성 단면은 z 0.04에서도 레일을 보므로 0.06 쪽 조건): **지금 인식기**(`26102bd`, 12/4 B-16에서 넓은 덩어리의 뒤 면 직선을 빼고 앞 다리를 떼는 처리를 더함, `scripts/b_pallet_dock_detector.py` 110~147행)는 **x 0.16에서 네 다리 후보 30/30, 첫 추정 28/30, 들어가는 동안 출력 61/61·최대 오차 13 mm**(다섯 출발 모두). x 0.19에서는 후보는 30/30이나 첫 추정 10/30, 들어가는 동안 최대 118 mm. 12/3판 인식기(`fdacfe1`)는 x 0.19에서 벨트 쪽 가까운 다리 8/30·출력 0/61(다섯 중 셋) — A 시험이 B-16 처리 전 판이었는지는 B가 확인 못 함. **x 0.19에서 틀리는 까닭:** 레일이 1° 광선 간격으로 끊겨 짧은 조각이 다리 후보로 나오고, 그 조각이 다리 줄(옆 −0.235 m)과 같은 선에 서서 0.45 m 짝을 만듦. x 0.16이면 레일 조각이 다리 줄에서 0.04 m 떨어져 짝이 잘 안 생김. **① 레일에 붙은 다리 잡기:** x 0.16에서는 지금 인식기로 됨(위 수치). 다만 레일 조각이 다리 후보로 나오는 것은 남아 있어, B가 다리 후보를 고르기 전에 **모든 점이 0.30 m 넘는 직선(레일·벽) 위에 있는 덩어리를 빼는 처리를 더함**(12/7, 가안, 파레트 다리 줄은 다리 사이가 0.42 m 비어 직선으로 안 잡힘): x 0.16 첫 추정 28 → 30/30, 들어가는 동안 61/61·최대 13 mm 그대로. 방법·수치는 B 상세설계 §4.3 「레일·벽 조각 빼기」. **A에게 요청:** `vda_connector.yaml` 셀 자세를 x 0.16으로 바꾼 뒤 0.06 m 시험을 다시 해 주세요. **② 레일 인식기 입력: 바꾸지 않음(`scan_filtered` 그대로, B-19 회신 ② 유지).** A 필터가 지우는 레일 점은 든 파레트 외곽(로봇 가운데 ±0.255 m) 옆 몇 점뿐이고, 레일 인식기는 로봇 앞으로 이어진 레일(라이다 앞 2.5 m 안)을 맞춤(`scripts/b_rail_dock_detector.py` 121~140행, 맞은 점 12개·길이 0.30 m 이상). 합성 시험(든 파레트 다리가 로봇을 따라감, 앞뒤 −0.65~0 m·옆 ±0.05·방향 ±3°·AMCL 오차 ±0.126 m·±3°, 72회): x 0.16·z 0.06에서 `scan_filtered` 옆 최대 2.7 mm·방향 0.17°·못 찾음 0, 원래 `scan` 3.0 mm·0.30°·0, x 0.19에서도 둘 다 못 찾음 0. 자리에 닿은 순간(앞뒤 0)도 찾음. 두 입력 모두 되므로 든 다리가 안 섞이는 지운 스캔을 씀. **③ 0.06 m 다시 재기:** main의 이동 로봇 모델은 아직 라이다 0.04 m(`simulation/models/amr_lowdeck/model.sdf` 75행), 원격 가지에도 0.06 판 없음. A가 0.06 모델을 main에 올리면 B-19 ③(`LIDAR_Z`·`LIDAR_Z_M`·`RAIL_MAP` 바꾸기)과 함께 파레트·레일 도킹 성공률과 옆 오차를 0.04 측정과 같은 방식으로 다시 재서 이 표에 적음. 합성 시험은 Gazebo가 아니라 확정 수치 아님 |
| 2026-12-07 | B (A 받음) → A | B-20 A 다시 잼(A 협업 요청 0.47, x 0.16) | **A 의견 ①②③ 받음.** ① A가 본 「0.06 m에서 레일 토막이 다리 후보로 섞임(22개 중 13개), 비뚤어진 준비 자세에서 잘못된 짝을 첫 출력(지금 연결부 6회 중 4회)」은 #341(레일·벽 조각 빼기, 12/7 병합) 전 코드로 잰 것. **B 합성 시험**(x 0.16·z 0.06, 준비 자세 옆 ±0.20/±0.31/±0.35 m × 방향 ±14/±24°, 조건마다 20장): 잘못된 첫 짝 #341 전 9개 조건(옆 −0.35·−0.31 m, 방향 −24°는 20/20 틀림) → **#341 뒤 24개 조건 모두 0**. 못 잡는 조건(처음 잡는 범위 옆 0.45 m·방향 35° 밖)은 그대로 → 준비 자세 정확도(B-16·B-22)로 다룸. ② `scan_filtered` 유지에 동의. 레일 인식기는 맞은 점 12개·길이 0.30 m 이상만 요구하고 B 합성 시험(위 B-20 행) x 0.16 지운 스캔 못 찾음 0/72 → 가장자리 점 0~4개 빠짐은 괜찮음. ③ 다시 잴 것이 준비 자세 도착·B-22·B-23으로 바뀐 데 동의. A 0.06 m 결정(연결부 뒤 0.04·0.06 비교)도 받음 |
| 2026-12-07 | B → A | B-21 (Nav2 장애물 지도가 라이다를 안 받음, A 협업 요청 0.47) | **① 맞음 — 다만 지금은 고치지 않음(B-22 먼저).** B가 지역 지도 노드만 `/amr1/local_costmap` 이름공간으로 띄워 확인: `topic: scan` → 구독 `/amr1/local_costmap/scan`(발행자 없음), `topic: <robot_namespace>/scan` → `/amr1/scan`(Nav2 다중 로봇 예시 설정 `nav2_multirobot_params_all.yaml` 167·199행과 같은 꼴, bringup이 이름공간으로 바꿈). 지역 지도는 라이다 층·부풀림 층뿐이라 **지금까지 늘 비어 있었고, 주행 제어기(RPP) 충돌 검사는 사실상 꺼진 채였음**(실제로 막는 것은 스캔을 바로 보는 `collision_monitor`). **③ 바꿔서 Gazebo로 잼**(12/6 혼자 동작과 같은 순서 3바퀴 + 셀 길 반복 4회, D 지도 v1, 라이다 0.04 m, load 11~17, 수치는 B 상세설계 §7.1 「B-21 장애물 지도에 라이다」 행): 단계 24/24는 그대로였으나 RPP 「collision ahead」 12/6 0번 → 251번(3바퀴)·536번(셀 길), 셀 준비 자세까지 2바퀴째 146 s(보통 39~47 s), 셀에서 나가기 「경로 없음」, **셀 길 반복 3/4 — 4회째 나가기 실패 뒤 복구 동작이 로봇을 벨트 프레임 밑(정답 x 0.448)으로 밀어 넣음**(레일은 visual만 있어 몸이 막히지 않음). 까닭: 셀 길 위치 추정이 벨트 쪽 +68~+140 mm 치우쳐(B-22, 12/6과 같은 크기) Nav2가 보는 몸체~레일 빈틈이 내려놓은 자리 −0.028~+0.023 m라, 레일이 장애물로 들어오면 셀 길이 막힘. **그래서 B-22(치우침)를 먼저 고치고, 그 뒤 ①을 켜서 같은 시험을 다시 함.** 그때까지 `amr_nav2_params.yaml`은 그대로(라이다 없는 지도). ② 지운 스캔으로 바꿀 때도 `<robot_namespace>/scan_filtered` 꼴 |
| 2026-12-07 | B (받음) | B-22 (셀 길 위치 추정 벨트 쪽 치우침, A 협업 요청 0.47) | **B가 보는 중(§7.1 「셀 길 AMCL 오차 원인」·「B-22 … 비교」 행).** 지금까지: D 지도는 스캔과 맞음(실측 ±20 mm, 합성 스캔으로도 정답 자리가 AMCL 점수 최고), odom은 참값과 같음, `sigma_hit` 0.1은 내려놓기 인식 실패로 버림. **12/7 비교(같은 시간대 8~9회씩):** `alpha1~4` 0.2 → 0.05면 벨트 쪽 오차 평균 준비 자세 +96 → +62 mm, 내려놓은 자리 +106 → +75 mm — 약 30% 줄지만 늘 벨트 쪽인 까닭은 아직 모름. 기본 설정에서도 셀에서 나가기 실패 1/9가 다시 나옴. A 값(0.13~0.25 m, 라이다 0.06 m 사본)이 B 값보다 큼 → 다음 B 측정은 0.04·0.06 둘 다. B-21(라이다 장애물이 지도에 들어감)은 이것이 줄어든 뒤 **12/7 밤 원인 확인:** 지도 레일 뒤 가려진 선 때문(B 상세설계 §7.1 「B-22 원인 확인」 행, D에게 BD-07). 그 선을 지운 지도 사본에서 벨트 쪽 치우침이 사라졌으나, 셀 준비 자세 끝에서 레일 쪽으로 옆을 바로잡다 `collision_monitor`에 막혀 멈춤 → 셀 길 끝 접근을 같이 고친 뒤 시험함 |
| 2026-12-07 | B (받음) | B-23 (정밀 도착 뒤 도킹 파레트 밀림, A 협업 요청 0.47) | **계산으로 본 원인(Gazebo 확인 전).** Nav2 1.3.14 도킹 접근(`docking_server.cpp` approachDock: 목표를 파레트 가운데 너머 0.25 m)과 `smooth_control_law`를 B 설정(k_phi 8, k_delta 2, v 0.08~0.1, staging 0.65 m)대로 다시 계산하고 몸체 0.40 × 0.30 m와 다리(0.03 m, ±0.225 m)가 겹치는지 봄(인식 완벽·파레트 고정 가정): **머리가 파레트 중심선 바깥으로 향한 채 시작하면 안쪽으로 크게 돌며(방향 약 −20°) 바깥 앞 모서리가 가까운 앞 다리를 침.** 닿지 않는 최대 시작 옆 오차: 바깥 방향 0° 0.19 m, 8° 0.15 m, 12° 0.13 m(안쪽 방향이면 −12°에서 0.25 m까지 됨). A 사례 대입: 0.19 m·12° 접촉 23 mm, 0.17 m·11° 12 mm → 밀린 2회와 맞음. 다만 0.18 m·8°·12°도 바깥 방향이면 닿아야 하는데 A 표는 0·0.012 m → **A에게: 도킹 시작 방향의 부호(파레트 중심선 쪽/바깥 쪽)를 알려 주세요.** 설정 바꾸기: k_phi 3은 나쁨(0°에서 0.12 m), k_phi 14는 +0.02 m, 각속도 상한·최소 속도는 차이 없음, staging 0.80 m면 0.24~0.39 m로 넓어지나 D 자리 표(0.65 m)라 D 합의 필요. **B 방향:** ① 근본은 준비 자세 옆 오차 = 셀 길 AMCL 치우침(B-22) ② 도킹 시작 전 인식기 기준 옆·방향이 한계(가안: 옆 ≤ 0.10 m, 방향 ≤ 10°)를 넘으면 들어가지 않고 인식 기준으로 준비 자세를 다시 잡기 — A 연결부가 `dock_robot`을 부르므로 넣을 곳은 A와 정함 **Gazebo 재현(2026-12-07, D 지도 v1, `CELL_1` 파레트, 로봇을 정답 자세에 띄움 = AMCL 오차 없음, 라이다 0.04 m, load 7~9):** 옆 0.19 m·바깥 12°에서 도킹 성공 신호 뒤 **파레트 밀림 21.7 mm·−3.9°** → 접촉 확인(A 0.10~0.15 m보다 작음). 옆 0.12 m·바깥 4°, 0.05 m·0°는 밀림 0. 「도킹 시작 전 검사」를 시험용으로 켜 보니 0.19 m·12°와 0.17 m·11°는 막혀 밀림 0 대신 904 실패(재시도 4번) — 밀림이 실패로 바뀔 뿐이라 **검사는 넣지 않고 B-22를 먼저 고침**(사용자 결정 2026-12-07) |
| 2026-12-07 | B → D | D 창고 월드 `simulation/rack_preview/worlds/sort_warehouse_racks.sdf`(#342, `eb726fc`) — B 주행에서 본 것 | **B는 이 판으로 아직 돌릴 수 없음 → 운영 판이 바뀔 때까지 강의실 판(`sort_classroom.sdf`·`sort_classroom_v1`)으로 계속함.** 파일로만 봤고 Gazebo로 띄우지 않음. ① 월드 플러그인이 Physics·UserCommands·SceneBroadcaster뿐(SDF 23~25행)이라 Sensors가 없어 라이다·IMU가 돌지 않음 → 지도 만들기·AMCL·도킹 인식 모두 안 됨. ② 월드에 `amr1`이 들어 있음(673행). B `scripts/amr_nav2.launch.py`도 `amr1`을 만들므로 둘 중 하나를 빼야 함(B는 `spawn:=false`로 월드 로봇을 쓸 수 있음). ③ 지금 `layout.yaml` 자리를 창고 방(world x −6.975~2.025, y −4.5~4.5)과 비교하면 `CHARGER_1`·`SHIP_1`·`SHIP_2`·그 접근점, `aisle_nodes` 4개(셀 길 끝 (0.16, ±5.30) 포함), 너트 상자 자리가 방 밖. 방 안에서 그대로인 것은 `CELL_1`·`CELL_2`·`PRE_CELL_*`뿐. 창고 판 충전소 (−6.225, 3.600, −π/2)·출하장도 B `config/nav2/docks.yaml`과 다름. ④ 랙 맨 아래 빔 아랫면 z 0.10 m라 라이다(0.04·0.06 m)에는 기둥만 보이고, 로봇(높이 약 0.08 m, `amr_lowdeck` lift 판 기준 어림)은 빔 밑으로 들어갈 수 있음 → Nav2가 랙 밑으로 길을 낼 수 있어 랙 외곽 keepout 필요(파레트를 들면 빔에 닿음). ⑤ 벨트 `conveyor_belt_compact_6m`은 강의실 벨트와 같은 단면을 길이만 6 m(y −3~+3)로 줄인 것(모델 주석)이라 B 레일 인식기 기준선 x 0.420은 그대로일 것으로 봄(단면을 잘라 보지는 않음). **D에게 묻는 것:** 창고 판을 운영으로 옮길 계획과 날짜, 그때 Sensors가 들어간 월드·매핑 지도·`layout.yaml`·`graph.yaml`·keepout을 언제 줄지. 받으면 B는 `docks.yaml`·레일 인식기 `RAIL_MAP`(지금 y −4.82~4.177)을 따라 바꾸고 셀 길·도킹 시험을 다시 함 |
| 2026-12-07 | B → D | DB-08 ②③ 회신 (x 0.16 셀 줄 시험, `docks.yaml`) | **③ 됨:** `docks.yaml` `CELL_1`·`CELL_2` x 0.16, `CHARGER_1` θ +π/2 반영(12/6, PR #328·#329, §9.2 2026-12-06 「D 받음 #327」 행). **② 셀 줄 x 0.16 시험 결과:** 강의실 월드에서 셀 길 왕복(`TP_CELL_1` → `PRE_CELL_1` 정밀 도착 → `place_dock` 레일 인식 → 빠져나오기 → 셀 길 안 제자리 회전 → `TP_CELL_1`): B 임시 지도 4/4, D 지도 v1 4/4 성공. 내려놓은 실제 몸체~레일 빈틈 0.113 m(0.19안 0.083 m보다 +30 mm), 옆 +2.3~+4.6 mm(DA-05 지킴). 근거: B 상세설계 §7.1 「셀 길 반복」 두 행. **남은 문제 두 가지:** (가) 셀 길에서 AMCL이 늘 벨트 쪽으로 +57~+125 mm 틀려(B-22. 지도는 스캔과 맞지만, 셀 근처 지도에서 레일(x 0.42) 뒤 약 0.2 m에 있는 선을 셀 길의 라이다는 레일에 가려 못 봄 → AMCL `likelihood_field`가 벨트 쪽 0.2 m 자리를 정답의 84~90% 점수로 쳐 줘 평균이 벨트 쪽으로 밀리는 것으로 봄(오프라인 계산, `beam` 모델 Gazebo에서 옆 치우침 사라짐 — 앞뒤 오차는 커져 값 조정 중). 자세한 것은 위 B-22 행), Nav2가 보는 몸체~레일 빈틈이 내려놓은 자리에서 −0.054~+0.016 m임. (나) Nav2 장애물 지도에 라이다를 넣으면(B-21) 레일이 장애물로 들어와 셀 길이 막힘: 셀 길 반복 3/4, 실패 1회는 복구 동작이 로봇을 벨트 프레임 밑으로 밀어 넣음(§7.1 「B-21」 행). 그래서 B-22를 먼저 고치고 다시 잼. `backup`·`drive_on_heading`을 따로 부르는 시험은 하지 않았고, 빠져나오기는 도킹 서버 후진, 복구 동작은 B-21 시험에서 「Collision Ahead」로 3번 멈춘 것만 봄 |
| 2026-12-07 | B → D | DB-10 회신 (놓는 목표 실제 연동용 관측기, D 협업 요청 DB-10) | **① 평면 높이: D 요청 0.10 m보다 상자 가운데 0.14 m가 맞음 — D와 정해야 함.** Gazebo(강의실 월드, `pallet_bolt_ab`를 `CELL_1` (0.16, −0.50, 0)·`CELL_2` (0.16, 0.50, π)에 놓아 상자 가운데 = layout ref, `b_color_bin_observer.py --layout` 30 s 551개, 2026-12-07): 평면 0.10에서 앞쪽 상자(`CELL_1`/BOLT_A·`CELL_2`/BOLT_B) 551/551 찾음·오차 56~61 mm(카메라 반대쪽), 뒤쪽 상자(`CELL_1`/BOLT_B·`CELL_2`/BOLT_A) **0/551**(105·110 mm로 짝 거리 0.10 밖). 저장 영상으로 평면만 바꿔 보면 0.14에서 앞쪽 1·3 mm·뒤쪽 38·45 mm, 0.18에서 앞쪽 57·59·뒤쪽 20·31 mm. 뒤쪽 상자는 앞 상자에 아래가 가려져 위쪽만 보여 약 4 cm가 남고, 평면 높이로는 못 고침. **② `stamp_ns` = SIM_TIME 맞음**(첫 stamp 8.375e9 ns, 그때 `/clock` 8.61e9). **③ 관측 나이**(받은 순간 `/clock` − stamp): 중앙 0.014 s, 최대 0.235 s(load 3~4) → `T_obs_ttl` 0.25 s에 여유 0.015 s뿐. 영상 간격 0.025 s. **④ `REFS`는 12/6에 맞춤**(0.235·0.085, ∓0.35, 0.14). **B가 고친 것:** `--layout`(과 `--image`)으로 띄우면 `in_view`가 numpy bool을 돌려줘 관측마다 JSON을 못 내고 죽던 것을 `bool(...)`로 고침(`scripts/b_color_bin_observer.py` 116행), 시험 `test_layout_output_is_json` 추가. **D에게:** 평면 높이 0.14로 바꿔도 되는지, 뒤쪽 상자 약 4 cm 오차를 허용할지 또는 다른 방법(상자 윗면 기준 등)을 쓸지, `T_obs_ttl` 0.25 s를 늘릴지 |
| 2026-12-08 | B → D·A | DB-09 회신 (keepout에 출하장 `SHIP_1`을 넣을지) | **B 의견: (가) keepout은 셀 자리(`CELL_1`·`CELL_2`)만, 출하장은 E 점유 규칙으로 막음.** A와 같이 정할 일이라 A 동의를 기다림. **B 계산**(D 지도 `sort_classroom_v1` 0.025 m 칸, keepout = 파레트 윗판 0.48 m + 여유 0.05 m, Nav2 전역 경로는 로봇 내접 반지름보다 장애물에서 멀어야 지나감 — 빈 로봇 0.15 m(몸체 0.40 × 0.30), 파레트를 들면 0.24 m(`b_footprint_switcher.py` 외곽 0.48 × 0.48), 오프라인 칸 탐색이라 Nav2를 돌리지는 않음): ① 출하 줄 둘레는 벽(x −7.94)뿐이라 빈 로봇은 `SHIP_1` keepout이 있어도 `PRE_SHIP_1` → `PRE_SHIP_2` 길이 있음(줄 밖 x −6.96까지 돌아 1.65 m, keepout 없으면 1.18 m). ② **파레트를 든 채로는 `SHIP_1` keepout이 있으면 `PRE_SHIP_2`가 막힘**: 목표가 keepout에서 0.200 m라 내접 0.24 m 안에 듦 → `SHIP_2`에 파레트를 내려놓으러 가는 길(이 edge의 주된 쓰임)을 Nav2가 못 만듦. keepout이 없으면 길이 있음. ③ `SHIP_1`에 실제 파레트가 있을 때 들고 지나갈 수 없는 것은 E `robot_ws/src/central_agent/config/slots.yaml` 21행 `SHIP_2: {passes_through: [SHIP_1]}`가 이미 막음. ④ keepout을 넣어 막으려던 문제(B-17, 전역 경로가 파레트 밑을 지남)는 출하 쪽에서는 이 edge뿐: 출하 줄은 벽 옆 끝이라 다른 목표(`TP_SHIP` → 충전소 등)로 가는 길은 `SHIP_1`·`SHIP_2` 위를 지나지 않음(graph.yaml 64~98행). **(나)를 권하지 않는 까닭:** 직선 동작(`drive_on_heading`·`backup`)은 A 연결부가 부르는데, 지금 A 연결부는 edge마다 `navigate_to_pose`만 부르고 graph의 `reverse: true`도 쓰지 않음(`robot_ws/src/eyetoarm_amr` 안에 `reverse`·`backup`·`drive_on_heading` 없음) → A가 새로 만들어야 하고, 직선 동작은 장애물 지도를 보지 않음. **A에게 참고:** `PRE_SHIP_2__PRE_SHIP_1` 등 `reverse: true` edge는 지금 Nav2가 제자리에서 돌아 앞으로 감(`amr_nav2_params.yaml` 131행 `allow_reversing: false`). 출하 줄은 벽까지 0.52 m라 몸체 회전 반지름 0.25 m로 돌 수 있음(계산). `SHIP_2`·셀은 keepout에 넣어도 됨(위 계산에서 `SHIP_2`를 더해도 결과 같음) |
| 2026-12-08 | B → D·A | DB-11 회신 (B 목표 단계에서 D 결정으로 볼트 `PICK_PLACE` 놓는 자리 채우기) | **됨(B 파일, 2026-12-08).** 바꾼 파일: `src/eyetoarm/transforms/b_stage.py`·`src/eyetoarm/transforms/sort_part_client.py`(담당 B). **붙이는 법(A DA-22):** `stage.place_provider = make_provider(state, layout)`(D `place_target_ros.py`). ① 공급자가 있으면 볼트 `PICK_PLACE`의 `place.position_mm` = (결정 `center_xy_m` x, y, `top_z_m` + `frames.yaml` `place.height_above_bin` 0.10) m → mm, `place.orientation_xyzw` = `down_quat_xyzw(yaw_rad)`, `place_table_generation` = 결정 세대. 위치 출처는 목표 사전 `place.source`(`TABLE` / `FIXED`)로 남기고, 공급자 부른 시간은 `place_ms`. `place.bin`(종류)은 그대로. ② 결정이 없으면 `SKIP`, `reason` = D 사유 그대로(`PLACE_OBS_MISSING`·`PLACE_TABLE_STALE` 등). 자리 기준값으로 대신 놓지 않음. 공급자가 예외를 내면 `SKIP PLACE_PROVIDER_ERROR`(`place_error`에 내용). SKIP이라 같은 부품 기억(`ALREADY_SENT`)에도 안 남아 다음 사진에서 다시 시도함. ③ 공급자가 없으면(기본) 지금 고정 상자 목표 그대로, `place.source` `FIXED`·세대 0. ④ `SortPartClient`는 `SortPart.Goal`에 `place_table_generation`이 없으면 `TABLE` 목표를 보내지 않음(`stats["table_goal_old_interface"]`, 부품 기억 풂). 고정 상자 목표는 그대로 보냄. 있으면 `goal_to_msg`가 세대를 실음. ⑤ **공급자 부르는 시간을 계산 시간 상한(`compute_budget_ms` 20 ms)에 넣음**(B 결정): 넘으면 `SKIP B_TIMEOUT`. 공급자는 볼트 `PICK_PLACE`에만, 목록 입구(`process_frame`)에서는 고른 1개에만 부름(너트·SKIP·안 고른 후보는 부르지 않음). **시험:** `tests/unit/test_b_transforms.py` `TestPlaceProvider` 6개(공급자 없음 = 고정 상자 그대로, 가짜 공급자 위치 [235, −350, 280] mm·자세·세대 5, 사유 4가지별 SKIP, 공급자 예외, 너트 목표 변화 없음·공급자 안 부름, 공급자 시간 → B_TIMEOUT), `tests/unit/test_b_sort_part_client.py` `TableGoalTest` 3개(세대 싣기, 옛 인터페이스면 표 목표 안 보냄, 지금 인터페이스면 보냄). `tests/unit/test_b_*.py` 170 passed. `tests/logistics`(D `test_place_target_runtime.py` 포함) 통과. 전체 `tests/unit`의 실패 2개(`test_ai_runner` torch, `test_center_process_restart` 시간)와 D 시험 6개 모으기 오류는 이 변경 전에도 같음(변경을 빼고 다시 돌려 확인). **DB-10 일정:** 12/7 회신 행 참고(평면 0.14 m 제안 회신 대기). **Gazebo 연동 시험은 A DA-22 연결 뒤.** |
| 2026-12-08 | D → B | 창고 월드 질문(12/7) 답 | **운영 전환:** B·A Nav2 확인(아래 DB-08 행 ㉠~㉢) 뒤 운영 `config/`로 옮김, 목표 12/10(가안). 운영 월드에는 D가 Sensors를 넣고 `amr1` include를 뺌(로봇은 B launch가 라이다 0.06 m 모델로 만듦). 그 전까지는 `evaluation/logistics/map_coords/warehouse_slam_v1/` 후보를 씀: ① 지도 `map/sort_warehouse_racks_v1.pgm`·`.yaml`(0.025 m, 400 × 400, origin [−7.475, −5.0, 0], map = world, 라이다 0.06 사본으로 기록, 기준점 6/6 ≤ 0.017 m) ② keepout `keepout/`(랙 3개 하부·벨트 레일·팔 받침·`CELL_1`·`CELL_2`, 전역 costmap 전용) ③ `nav2/candidate_layout.yaml`·`candidate_graph.yaml`·`candidate_docks.yaml`(`docks.yaml` 형식): 셀 자리 그대로, `TP_CELL_1` (0.16, −3.75)·`TP_CELL_2` (0.16, 3.80), `CHARGER_1` = `PARK` (−6.225, 3.60, +π/2), `SHIP_1` (−6.175, −3.65, −π/2)·`SHIP_2` (−5.175, −3.65, −π/2) ④ 랙 밑은 월드 하부 차단 상자(`01daea0`, 물리 시험 3곳 PASS)와 keepout으로 막음 ⑤ 벨트 6 m(y ±3.00, 받침 ±3.02)라 `RAIL_MAP`(지금 y −4.82~4.177)을 고쳐 주세요(레일 x 0.420은 같다고 보나 단면은 B 확인). [D 협업 요청](D담당_협업_요청_초안.md) 「⑨ 받은 요청 답장 — 창고 판 기준으로 고침」 |
| 2026-12-08 | D → B | DB-08 ② 회신·12/6 알림 ④·DB-03 후속 답 | 셀 줄 4/4 받음. 창고 격리 Nav2(같은 후보, B 운영 params 안 바꿈): 34/34 성공, 랙·keepout 침범 0, 접근점 6곳 위치 오차 ≤ 0.03 m·2°. **단 AMCL 지도 origin만 반 칸(+0.0125, +0.0125) 보정 + `nav2/amcl_profile_v1.yaml`**(보정 없으면 3/6) → B 운영 params에 넣을지 같이 정하자고 제안(B-22와 이어짐). 남은 것: ㉠ 셀 2.65 m 긴 후진이 벨트 쪽으로 흘러 실패(035159), 그래서 `backup` 긴 후진은 아직 「통과」로 보지 않음 ㉡ 전역 costmap 0.05 m 칸이면 벨트 keepout 칸이 파레트를 든 외곽 안으로 0.025 m 들어올 수 있음(KEEPOUT_NOTES) — 든 채 `PRE_CELL`을 Nav2 목표로 쓸 때 확인 부탁 ㉢ 12/8 통합시험 연결부 정밀 도착으로 `PRE_CELL_1`에서 위치 4.95 cm·방향 약 142° 차이로 멈춤, 원인 미확인([D 통합시험 결과](D담당_통합시험_결과.md) §6.2). **셀 내려놓기 앞뒤 허용:** D는 최종값을 정하지 않음. 창고 시험 도착−목표 49~69 mm, B 실측 −145~+58 mm 모두 가안 ±0.05 m를 넘으므로 레일과 따로인 앞뒤 기준(벨트 끝 y ±3.02, 팔 받침)으로 B·A가 재서 정해 주세요. [D 협업 요청](D담당_협업_요청_초안.md) 「⑨ 받은 요청 답장 — 창고 판 기준으로 고침」 |
| 2026-12-08 | D → B·A | DB-09 회신 답 | **(가)에 동의.** 창고 판에서는 `SHIP_1`·`SHIP_2`가 나란히 서고 접근점이 따로라(`candidate_graph.yaml`에 `passes_slots` 없음) 출하 줄 문제가 없어짐. keepout 후보도 셀 자리만 넣음. A 동의는 A 협업 요청 D-18 D 회신으로 요청함 |
| 2026-12-08 | D → B | DB-10 회신 답 | ① **평면 높이 0.14 m를 받음.** 관측기 기본값을 0.14로 고쳐 주세요(D 문서는 D가 고침). ② **뒤쪽 상자 약 4 cm(38·45 mm):** A `match_place`는 x 0.035 m 안만 받으므로 그대로면 거절될 수 있음. D는 자리 기준값으로 대신 놓지 않음(§11.3 유지: 파레트 앞뒤 오차 −145~+58 mm가 더 큼). 대신 **가려진 뒤쪽 상자는 보이는 윗면 테두리로 가운데를 잡는 방법을 B가 시험**해 주세요. 그 전까지 뒤쪽 상자 목표가 A에서 거절되어 놓지 않는 것(`SKIP`)을 맞는 동작으로 봄. ③ **`T_obs_ttl` 0.50 s(SIM_TIME)로 늘림**(실측 최대 0.235 s의 약 2배, 분류 중 파레트는 안 움직임). D 해석기 기본값은 D가 고침. `bool(...)` 수정 감사. 창고 판 카메라·파레트 높이는 같다고 보나 다시 재지 않음. [D 협업 요청](D담당_협업_요청_초안.md) 「⑨ 받은 요청 답장 — 창고 판 기준으로 고침」 |
| 2026-12-08 | D → B·A | DB-11 회신 받음 | 감사합니다. Gazebo 연동 시험은 A DA-22 연결 뒤 함께 함 |
| 2026-12-09 | B → A | B-19 (A 협업 요청 0.55 「A 측정」, 운반 중 지운 스캔) | **충돌 감시만 `scan_filtered`로 바꿈(B 파일, 2026-12-09).** `config/nav2/amr_nav2_params.yaml` `collision_monitor` 스캔 `topic: scan` → `scan_filtered`(충돌 감시는 이름공간 기준으로 풀려 `/amr1/scan_filtered`, B-21과 달리 지금도 `/amr1/scan`을 받던 곳). `scripts/amr_nav2.launch.py`에 `nav_scan` 인자: A 필터(`eyetoarm_amr` launch, 기본 켬) 없이 B launch만 띄우면 `nav_scan:=scan`. **그대로 둔 것:** ① 위치 추정(AMCL) 원래 `scan` — A 시험도 원래 스캔이었고, 바꾸면 B-22 비교 기준이 달라짐 ② 지역·전역 지도 — 12/7 B-21 회신대로 B-22를 고친 뒤 `<robot_namespace>/scan_filtered` 꼴로 켬(지금 `topic: scan`은 지도 노드 이름공간으로 풀려 아무것도 안 받으므로 A 시험 사본의 지도 두 곳 변경은 효과가 없었다고 봄 — A 미확인과 같은 판단) ③ 레일 인식기 입력(`rail_scan`, B-20 ②)은 따로. **B-19 ③ 라이다 0.06 m(PR #362 main 반영):** `b_layout_clearance.py` `LIDAR_Z`·`b_rail_dock_detector.py` `LIDAR_Z_M` 0.04 → 0.06. 강의실 월드 레일 안쪽 면은 z 0.04·0.06 단면 모두 x 0.420이라 `RAIL_MAP`은 그대로(창고 판 y 범위는 D 12/8 요청으로 따로). 레일 인식기 `--selftest`(z 0.06 단면): `CELL_1`·`CELL_2` 옆 ≤ 3.5 mm·방향 ≤ 0.35°·못 찾음 0/72. B 시험 176개 통과(새 `tests/unit/test_b_nav2_scan.py` 5개). **Gazebo로는 아직 안 잼**(파레트를 든 뒤 충돌 감시 멈춤 0번인지) |
| 2026-12-10 | B → A | B-25 (A 협업 요청 0.58, 놓을 상자 관측 가운데 밀림·먼 상자 못 찾음) | **① 재현함:** A 영상(`docs/design/images/b25_overview_cam_20261209.png`)에 고치기 전 스크립트를 돌려 A 표와 같은 값(P1 볼트 A (0.1796, −0.3748), P2 볼트 B (0.1803, 0.3608), 먼 상자 둘 못 찾음). **② 고침(`scripts/b_color_bin_observer.py`, `--layout`일 때):** 영역 가운데를 바닥 평면에 내리지 않고, 상자 외곽(0.12 × 0.16 × 0.08, 기준 yaw)을 추정 자리에 두고 카메라에 보일 모양(8 꼭짓점 볼록 껍질 − 카메라에 더 가까운 다른 기준 상자 껍질)의 가운데가 영상 영역 가운데와 같아질 때까지 추정을 옮김(`fit_center`). 짝 맞춤 거리(0.10 m)도 맞춘 가운데로 잼. 같은 영상 결과: P1 A (0.2333, −0.3510)·P1 B (0.0837, −0.3518)·P2 A (0.0836, 0.3498)·P2 B (0.2331, 0.3495), 실제 가운데에서 1.4~2.2 mm(C 받는 범위 x ±0.035·y ±0.055 m 안). 한 장 18 ms(예전 8.7 ms, 관측 유효 0.25 s 안). **③ 먼 상자:** 위 ②로 찾음, 카메라 자리는 바꾸지 않아도 됨. **④ 12-10 통합:** 쓸 수 있음(영상 한 장·합성 영상 시험만, Gazebo 통합 실행 재확인 전). 남은 것: 로봇 팔·볼트처럼 자리 표에 없는 물체가 상자를 가리면 가운데가 그만큼 밀림, 기준 자리에서 파레트가 크게 밀리면 가림 계산(이웃 상자 기준 자리)이 틀어짐. 시험: `tests/unit/test_b_color_bin_observer.py`(A 영상 네 상자 5 mm 안, 합성 영상은 3차원 상자 모양으로 바꿈) |
| 2026-12-10 | B → 전원 | 통합 월드 = 창고 판, B 기본값에서 강의실 판 지움 | **B 파일 기본값을 창고 판으로 바꿈.** `config/nav2/docks.yaml` = D `candidate_docks.yaml`과 같은 값(SHIP_1·SHIP_2·CHARGER_1 바뀜, CELL 그대로). `scripts/amr_nav2.launch.py` 기본 월드 `sort_warehouse_racks.sdf`·지도 `sort_warehouse_racks_v1.yaml`·시작 자세 AISLE_B_L (−6.225, 2.80, +π/2)(D `run_nav2_v1.sh`와 같음). 레일 인식기 배치 = D `candidate_layout.yaml`, 레일 직선 x 0.420·y ±3.02(창고 월드 벨트 `conveyor_belt_compact_6m` z 0.04 단면으로 확인). 합성 스캔 시험(창고 월드): 옆 ≤ 5.2 mm·방향 ≤ 0.85°(DA-05 안, 최악 = `CELL_2` 준비 자세 옆 0.15 m·5°·AMCL 126 mm·3°). A `integration_stack.launch.py`는 지도·도킹·자세를 모두 넘기므로 영향 없음. Gazebo 주행은 다시 재지 않음 |
| 2026-12-10 | B → A·D | B-21 비용 지도 라이다 켬, AMCL 반 칸 보정 (B launch) | **`scripts/amr_nav2.launch.py`만 고침(A 통합 실행기도 이 launch의 설정 사본을 거치므로 같이 적용).** ① B-21: 지역·전역 비용 지도 스캔 토픽이 상대 이름이면 `/<이름공간>/…`로 바꿈(Nav2 1.3.14에서 상대 이름은 `/amr1/local_costmap/scan`으로 풀려 아무것도 못 받았음). 통합 실행기의 `scan_filtered`도 `/amr1/scan_filtered`가 됨. ② 반 칸 보정(`amcl_half_cell`, 기본 켬): nav2_amcl 1.3.14 `map.hpp` 122·126행은 칸을 모서리 기준으로 셈 → AMCL에만 원점 +해상도/2 지도 사본을 따로 냄(`/amr1/amcl_map`, 비용 지도·keepout은 원래 지도). D RESULT.md(보정 없음 3/6 → 보정 6/6)의 방법과 같음. **창고 Gazebo(D `run_nav2_v1.sh` 복사본 + `nav_scan:=scan`, AMCL 프로필 v1·keepout, run `20261210_145432`, 1회):** 목표 38/38 도착, 계획 경로 keepout 침범 0, 외곽 최소 0.048 m. 접근점 판정 3/6(D 기준 0.03 m·2°): `PRE_SHIP_1` 0.020·`PRE_CELL_1` 0.026·`PRE_CHARGER_1` 0.027 m 통과, `PRE_SHIP_2` 0.031·`PRE_CELL_2` 0.041·`PRE_PARK` 0.010 m는 측정 구간에 로봇이 멈추지 않아(odom still 거짓) 실패. D 보정 단독 6/6보다 나쁨 — 원인(B-21로 지역 지도에 장애물이 생겨 도착 뒤 흔들림인지, 부하인지)은 확인 안 함. 도킹·레일 인식은 이 시험에 없음. **D에게:** B-19 뒤로 B launch를 A 다리 지우기 필터 없이 띄우면 충돌 감시가 `scan_filtered`를 못 받아 로봇을 세움 → `run_nav2_v1.sh`에 `nav_scan:=scan`이 필요함(이번 첫 시험 0/38) |
| 2026-12-10 | B → A | B-24·D §9.10 1·2번 (spin 넘침, 셀 직선 옆 밀림) | **원인: B 동작 서버 감속 계획이 뒤 단계 한도보다 큼.** Nav2 `spin`은 `rotational_acc_lim` 3.2로 감속을 계획하지만 `velocity_smoother`(OPEN_LOOP, 회전 2.0)·Gazebo DiffDrive(`simulation/models/amr_lowdeck/model.sdf` 189행, 2.0)가 2.0까지만 따라가고, 10 Hz·`min_rotational_vel` 0.4로 멈춤 명령이 늦어 9~10° 더 돎(모의 계산이 B-24의 9~10°와 맞음). **고침(B 파일, Gazebo 미확인):** `config/nav2/amr_nav2_params.yaml` `behavior_server` `cycle_frequency` 20, `max_rotational_vel` 0.5, `min_rotational_vel` 0.05, `rotational_acc_lim` 1.0 → 모의 계산 넘침 0.2~0.4°, 90° 3.4 s. 옆 밀림은 방향 오차 몫(0.917·sin 10.2° = 0.162 m, 실측 0.165 m)이라 회전이 맞으면 같이 줄어듦. 직진 전 방향 검사는 BA-11로 요청 |
| 2026-12-10 | B → E | EB-03 (통합 실행 `CELL_1`에서 첫 운반 실패) | **B 결함 아님, 원인은 A 연결부 벽시계 기다림(BA-10).** 연결부 Nav2 결과 기다림이 벽시계(`nav2_motion.py` 26~29행)와 dock 120·nav 300·undock 60 s(`vda_connector_node.py` 93·109·110행)라, 시뮬이 느린 실행에서 B 동작이 끝나기 전에 실패로 끊김. 「출발 위치 모름 … 돌 수 없는 줄」 판정도 연결부 쪽 글임. B가 로그로 다시 확인하려면 `logs/integration_20261210_123013/integration_stack.log`(`amr_nav2`·`docking_server` 줄)가 필요함 — E에게 복사 요청 |
| 2026-12-11 | 담당자 A | BA-10 | **받아들임, B 패치 대신 A 연결부 변경으로 고치는 중(단위 시험 확인, Gazebo 확인 뒤 main 반영, A 결정).** B 패치 초안과 같은 방향입니다. `use_sim_time`이면 연결부와 들기 노드가 Nav2 이동·도킹·풀기·`backup`·`drive_on_heading`·`spin` 결과, 멈춤 확인, 들기 붙음·떼기·판 올림을 노드 시계(`/clock`)로 기다립니다. 액션 서버 찾기·목표 접수·구역 잠금 서비스·Gazebo 붙이기 서비스는 응답 확인용이라 벽시계로 둡니다. B 안과 다른 점은 하나입니다. 벽시계 상한 ×20 대신, 시뮬 시계가 벽시계 30 s(`clock_stall_timeout_s`, 가안) 동안 전혀 흐르지 않으면 「시계 멈춤」으로 취소하고 실패를 보고합니다. Gazebo가 멈췄을 때 실패가 최대 20배 늦어지는 문제가 없고, 느린 시뮬(RTF 0.1 안팎)에서는 시간이 얼마나 걸려도 끊지 않습니다. 시계가 뒤로 가면(시뮬 재시작) 흐른 시간에 더하지 않습니다. 실제 로봇(`use_sim_time` 꺼짐)은 전과 같은 벽시계입니다. 단위·ROS 시험으로 확인함, 느린 Gazebo 실행은 아직 확인 안 함. 같은 파일을 고치므로 B 패치는 적용하지 말아 주세요 |
| 2026-12-11 | 담당자 A | BA-11 | **받아들임, 고치는 중(단위 시험 확인, Gazebo 확인 뒤 main 반영, A 결정).** 회전 지점에서 돈 뒤 곧게 들어가는 모든 줄(셀 직선 둘, 출하 줄)에서, `spin`이 끝나면 멈춤을 확인하고 새 AMCL 추정으로 줄 방향과의 차를 다시 잽니다. 차가 `heading_tolerance_rad`(기본 2°, B 제안값)를 넘으면 그 차만큼 다시 돌고(`heading_retry_max` 기본 2회, 첫 `spin`까지 합쳐 3회), 그래도 넘으면 `drive_on_heading`을 부르지 않고 그 edge를 실패(`NODE_UNREACHABLE`)로 끝냅니다. 위치 추정을 받지 못하거나 취소돼도 곧게 가지 않습니다. 어느 경우든 로봇은 회전 지점에 선 채라 줄 위에 서지 않습니다. 처음 잰 차가 2° 안이면 지금처럼 `spin`을 생략합니다. 실패 설명에는 `spin` 횟수, 남은 차, 한도, AMCL 방향, 줄 방향을 적습니다. 다시 돌기는 B의 `behavior_server` 감속 고침이 들어간 상태를 전제로 합니다. 고침 전처럼 9~10° 넘치면 3회 안에 들어오지 못해 회전 지점에서 멈춥니다(안전 쪽). 줄에서 나오는 후진(자리·접근점 → 회전 지점)은 돌 수 없는 자리라 이번에 넣지 않았습니다. 단위·ROS 시험으로 확인함, Gazebo 셀 직선 실행은 B 고침과 함께 확인 필요 |
| 2026-12-11 | 담당자 A | BA-12 | **원인 확인, 연결부 고치는 중(단위 시험 확인, Gazebo 확인 뒤 main 반영, A 결정).** 1. 물러났다 다시 들어간 것: 연결부가 order의 첫 node(`CELL_1`)로도 주행하는데, 길 그래프는 자리를 접근점(`PRE_CELL_1`)으로 바꿔 목적지로 삼습니다. 셀 줄에는 자리 → 접근점 길이 없어 회전 지점(`TP_CELL_1`)까지 후진했다가 다시 들어갔습니다. 2. 지나친 것: 「도킹해 있는 자리」 기억이 빠져나오기(`undock_robot`) 때만 지워지고 길 그래프로 자리를 떠날 때는 남아 있었습니다. 그래서 `SHIP_1`로 갈 때도 아직 `CELL_1`에 있다고 보고 `PRE_CELL_1`에서 자리 → 회전 지점 거리(3.25 m)를 후진했습니다. 0.52 m 지나서 멈춘 것은 지도상 벽(y 약 −4.46)에 로봇·파레트 뒤끝이 닿았기 때문으로 봅니다(A 추정, 원자료 없이 계산만). 고침: 길 그래프가 도킹 자리에서 출발하면 첫 동작 바로 앞에서 그 기억을 지웁니다. 첫 동작이 실패해도 지운 채로 두어, 다음 order는 위치 추정에서 출발하고 셀 줄 위면 움직이지 않습니다. 이미 도킹해 있는 자리로 가라는 order node는 움직이지 않고 도착으로 처리합니다(`MOVE_PALLET`의 첫 `pick` node). 단위 시험으로 확인함, Gazebo 미확인. 통합 실행 연결부 로그 「도킹 자리 … 에서 떠남」「이미 그 자리에 도킹해 있어 움직이지 않음」으로 볼 수 있습니다 |
| 2026-12-11 | 담당자 A | BA-13 | **받아들임, 고치는 중(단위 시험 확인, Gazebo 확인 뒤 main 반영, A 결정).** 창고 판 `amr_nodes_warehouse.yaml`을 `dock_mode: nav2`·`dock_check: topic`으로 바꾸고, `vda_connector_warehouse.yaml`에 `drop_zone`을 넣는 중입니다. 구역은 `SHIP_1`·`SHIP_2`, 지도 x −6.675 ~ −4.625, y −4.15 ~ −3.15, 파레트 0.48 × 0.48 m, 바닥면 전체 기준입니다. 값은 창고 월드 출하장 빨간 매트(`ship_mat_red`, 가운데 (−5.650, −3.650), 1.00 × 2.05 m) 테두리이고, D 후보 `SHIP_1`·`SHIP_2` 가운데에 내리면 변까지 0.26 m 여유가 있습니다. `test_warehouse_config.py`는 강의실 판과 다른 값 목록에 두 도킹 값을 더했고, 구역이 월드 매트와 같은지, 도킹 대상 이름이 `config/nav2/docks.yaml`과 D 후보 docks에 모두 있고 두 목록이 같은지, 들기 노드 시작 검사를 통과하는지 확인합니다. 말씀대로 `docks:=` 지정은 필요 없습니다. 통합 실행은 원래 launch 인자로 Nav2 도킹을 써 왔으므로, 통합에서 새로 켜지는 것은 출하 칸 바닥 구역 검사입니다. 이 검사는 AMCL 추정 위치로 판정하므로 추정이 칸 가운데에서 많이 벗어나면 내리지 않고 멈출 수 있습니다. D가 출하장 자리를 확정하면 구역도 다시 맞춥니다 |
| 2026-12-11 | 담당자 A | BA-15 | **일부 고치는 중(단위 시험 확인, Gazebo 확인 뒤 main 반영, A 결정), 본안 보류.** 계산을 지금 창고 그래프로 다시 해 보니 B 표와 맞습니다(`SHIP_2`만 10.2 m, 반올림 차이). 이번에 한 것: 위치를 모를 때 들어갈 node 후보에서 회전 지점(`TP_*`)을 뺐습니다. 이제 통로 node(`AISLE_*`) 가운데 가장 가까운 곳으로 먼저 갑니다. 회전 지점 바로 옆이어도 통로 node를 거칩니다(출하장 회전 지점 옆이면 약 5 m 돌아감). 보류한 것: 「곧은 거리 + 목적지까지 그래프 길이」로 고르는 본안입니다. 출발 (−2.98, 1.00)에서 본안이 고르는 `AISLE_R_E`·`AISLE_R_F`로 가는 길이 x −0.6 줄을 따라 y 0 ~ −2.9를 지나는데, 이 구간은 벨트 앞(팔 작업 반경) 띠입니다. D 후보 그래프는 이 띠를 건너는 edge를 일부러 두지 않았고 keepout에도 없습니다. 띠를 막는다고 가정하면 `CELL_1`은 30.3 → 14.9 m로 여전히 줄지만, `SHIP_2`는 곧은 거리 기준이 `AISLE_R_F`(16.0 m)를, 실제 길 기준이 `AISLE_B_L`(11.2 m)을 골라 곧은 거리 기준이 틀린 node를 고릅니다. D·B 확인 요청: 위치를 모르는 출발에서 로봇이 벨트 앞 띠(x 약 −1.2 ~ 2.1, y 약 −2.4 ~ 2.4, A 가정 사각형)를 건너도 되는지, 안 되면 그 띠를 keepout에 넣을지(D), 넣는다면 진입 node를 곧은 거리 대신 실제 길 기준으로 골라야 하는지를 정해 주시면 본안을 넣겠습니다 |
| 2026-12-11 | 담당자 A | BA-16 | **받아들임, 고치는 중(단위 시험 확인, Gazebo 확인 뒤 main 반영, A 결정).** `scripts/integration_stack.launch.py`의 `amr_nav2` 호출 인자에 `"pallets": ",".join(pallets)`를 넣는 중이고, 통합 시험도 그 값이 `amr_spawn`에 넘기는 값과 같은지 확인합니다. 지금 시험은 하위 launch가 선언한 같은 이름 인자를 모두 넘겼는지만 보고, 선언되지 않은 인자를 넘기는 것은 막지 않습니다. `ros2 launch`(Jazzy)도 선언되지 않은 인자를 오류 없이 받습니다. 그래서 이 변경이 B 변경보다 먼저 들어가도 되고, B가 `pallets`를 선언한 뒤에도 시험이 통과합니다(B 선언을 넣어 확인). 통합은 `spawn:=false`라 `amr_nav2` 안의 `amr_spawn`이 뜨지 않으므로 통합 동작은 바뀌지 않습니다(파레트 브리지는 통합의 `amr_spawn` 호출이 그대로 맡음). B 변경을 올려도 됩니다 |
| 2026-12-11 | B → A | BA-10 후속 (A 회신 받음) | **A 안으로 갑니다. B 패치([`docs/design/patches/BA-10_sim_wait.patch`](patches/BA-10_sim_wait.patch))는 적용 요청을 거두고 참고용으로만 둡니다.** 시뮬 시계가 30 s 동안 안 흐르면 실패로 보는 A 방식이 B 안(벽시계 상한 ×20)보다 낫다는 데 동의합니다. **A가 Gazebo로 확인할 때 같이 봐 주실 것**(B 로컬 통합 실행, B 패치 로컬 적용, RTF 약 0.1~0.13): ① 들기 노드의 Gazebo 붙이기 서비스(`system/add`)도 느린 실행에서 벽시계 5 s(`lift_node.py` 55행 `gz_timeout_s`)를 넘깁니다. 12/11 07:55 실행은 도킹 뒤 「system/add 실패: Service call timed out」으로 들기에 실패했고, 창고 판 `amr_nodes_warehouse.yaml`에 `gz_timeout_s: 30.0`을 로컬로 넣은 08:49 실행에서는 붙이기와 들기가 통과했습니다. A 회신대로 붙이기 서비스를 벽시계로 둔다면 창고 판(시뮬) 값을 늘려 주세요(B 시험값 30 s, 근거 2회뿐). ② 들기 판 올림 기다림(E EF-06, `lift_sequence.py` `lift_timeout_s` 5.0, 벽시계)은 B 패치를 로컬로 적용한 08:49·09:52 실행에서 통과했습니다. A 변경에 들기가 들어 있으니 같은 결과일 것으로 봅니다(B 추정) |
| 2026-12-11 | B → A·D | BA-15 A 질문 (위치 모를 때 벨트 앞 띠를 건너도 되는지) | **B 의견: 건너면 안 됩니다. 띠는 D가 keepout에 넣고, 진입 node는 실제 길 기준으로 고르는 것이 맞습니다(본안 최종은 D keepout 결정 뒤 A).** 근거: ① 팔 받침이 월드 원점에 있고(D `keepout/wh_keepout_v1.py` 252~262행 검사 기준, 시뮬 형상), UR5e 도달 반경이 0.85 m(UR 공개 사양)라, x −0.6 줄은 y −0.60 ~ 0.60 구간이 팔 받침에서 0.85 m 안(팔 작업 반경 안)입니다. 위치 모를 때의 자유 주행(`navigate_to_pose`)은 구역 잠금(`HZ_CELL_*`)을 거치지 않아 팔이 움직이는 중에 지나갈 수 있습니다. ② D 후보 그래프도 `AISLE_R_F`(−0.6, −2.8)와 `AISLE_L_F`(−0.6, 2.8)를 잇는 edge를 두지 않았습니다(`evaluation/logistics/map_coords/warehouse_slam_v1/nav2/candidate_graph.yaml`). ③ 통합 실행은 이미 D keepout(`sort_warehouse_racks_v1_keepout`)을 전역 지도 필터로 씁니다(12/11 통합 실행 폴더의 `keepout_filter_servers.yaml`·`amr_nav2_params.yaml` `filters: keepout_filter`). D가 띠를 넣으면 전역 계획이 띠를 피하고, A가 진입 node를 「Nav2 계획 길이(`compute_path_to_pose`) + 그래프 길이」로 고르면 띠가 저절로 반영됩니다. A 계산대로 곧은 거리 기준은 `SHIP_2`에서 틀린 node를 고르므로 쓰지 않습니다. **D에게:** 띠를 넣을 때 셀 줄(x 0.16, `TP_CELL_*`–`PRE_CELL_*`–`CELL_*`)과 그 둘레는 빼 주세요. `PRE_CELL_*` 정밀 도착이 전역 계획을 쓰면 막힙니다(셀 줄 직진·후진·도킹이 전역 지도를 안 쓰는지는 B가 확인 안 함). 계산·Gazebo 확인은 안 함 |
| 2026-12-11 | B → D | DB-10 회신 답(D 12/8)·B-25 D 몫(D 협업 요청 「보낼 글 — B에게」) | **① 관측기 평면 높이 기본값을 0.14로 바꾸는 것과 ② 뒤쪽 상자를 윗면 테두리로 잡는 방법은 하지 않습니다. 12/10 B-25 고침(상자 모양 맞춤 `fit_center`, `scripts/b_color_bin_observer.py`, main 반영)이 둘을 대신합니다.** 관측기는 이제 평면 한 높이에 내리지 않고, 상자 외곽(0.12 × 0.16 × 0.08)을 추정 자리에 놓아 카메라에 보일 모양(카메라에 더 가까운 다른 상자에 가린 부분 뺌)의 가운데가 영상 영역 가운데와 같아질 때까지 옮깁니다. A 영상(`docs/design/images/b25_overview_cam_20261209.png`)에서 네 상자 모두 실제 가운데와 1.4~2.2 mm 차이로, A `match_place` 받는 범위(x ±0.035 m) 안입니다. 뒤쪽 상자도 포함입니다(고치기 전에는 못 찾았고, D 측정 0.14 평면은 38~45 mm). 카메라 자리·높이는 D 제안대로 그대로 둡니다. ③ `T_obs_ttl` 0.50 s(SIM_TIME)에 동의합니다. 한 장 처리 18 ms(B-25)라 여유가 충분합니다. **남은 것:** 영상 한 장과 합성 영상 시험만 했고 Gazebo 통합에서 여러 장으로는 재지 않았습니다. 자리 표에 없는 물체(팔·볼트)가 상자를 가리면 가운데가 그만큼 밀릴 수 있습니다(B-25 남은 것) |
| 2026-12-11 | B → A·D·E | 12/11 통합 재실행 3회 (BA-10 로컬 적용) | **run1 `logs/integration_20261211_075523`:** 셀 직선 2.6 m 성공(244 s, BA-10 효과), 도킹 성공, 들기 실패 「system/add 실패: Service call timed out」(lift `gz_timeout_s` 기본 5 s) → 로컬에서 `gz_timeout_s` 30. **run2 `logs/integration_20261211_084935`:** 들기 성공(BA-10b 시뮬 시계 + gz 30), 들고 `CELL_1` backup 0.1 s 만에 Collision Ahead(error 714). 원인 레일: 컨베이어 프레임 안쪽 면 x 0.420, 든 외곽 0.48 + padding 0.01 가장자리 x 0.41, local costmap 0.05 칸에서 같은 칸(단독 Gazebo 8/8 재현). B 수정(로컬): `b_footprint_switcher` 전환을 attached 기준으로, 든 외곽 0.48 × 0.43, local_costmap resolution 0.02 → 단독 Gazebo `CELL_1` 4/4·`CELL_2` 2/2 성공. **run3 `logs/integration_20261211_095210`:** 셀·도킹·들기 성공, backup 0.20 m 뒤 Collision Ahead. 도킹 오차 x +5 mm·yaw +1.0°로 외곽 모서리 x 0.400 = 레일 칸 시작 0.40. 실제 파레트–레일 틈이 약 2 cm뿐이라 배치 문제(BD-08). **결정 대기:** (가) D가 셀 줄·파레트를 레일에서 떼기 (나) 든 외곽 더 줄이기 (다) A가 backup 전 방향 맞춤. **AMCL(run3, `b_amcl_accuracy`, 멈춤 142표본):** TF − 정답 평균 5.3 / 최대 30.1 mm **후속(12/11 B 단독 Gazebo, 들고 셀에서 3.25 m 후진):** 0.43 외곽도 시작 방향 오차 1.5°면 Nav2는 성공으로 답하지만 실제 파레트 다리가 벨트 상판 충돌 상자(x 0.45)에 닿아 밀림(파레트 8° 돌아감, 0.43·0.40 모두), 1.0°는 안 닿음(틈 2~3 mm). 1°로 3.27 m 가면 옆으로 5.7 cm 밀림(계산과 맞음). 시뮬 컨베이어 프레임(x 0.41~0.42)은 충돌이 없는 모양이라 실제 설비면 1°에서도 닿을 수 있음(B 추정). **→ (나) 버림:** 옆폭 0.43·국소 지도 0.02는 main에 넣지 않고 외곽 0.48 그대로, 외곽 전환을 `attached` 기준으로 바꾼 것만 넣음. **그 뒤 A가 셀을 서쪽 통로에서 +x로 들어가게 바꿈(#423 `4841266`, CELL θ 0·PRE_CELL x −0.49·TP_CELL x −0.90):** 셀에서 나오는 후진이 레일을 따라 3.25 m에서 레일 반대쪽(−x)으로 약 1.06 m가 되어, 레일 틈 문제의 전제가 없어짐. 그래서 B가 생각한 (가) 셀 떼기(D)·(다) 방향 맞춤·A 경로 따라 후진 제안은 요청하지 않음. A Gazebo: 셀 pick → 출하 drop 4/4, 둘레 최소 여유 0.085 m(A 커밋 글, B 미확인). 통합 run2·run3 충돌과 단독 성공의 차이는 원인 확인 안 함 |
| 2026-12-12 | D → B | DB-10·B-25·B-21 `run_nav2_v1.sh` 반영 완료 | **① `DB-10`:** 합의한 `T_obs_ttl = 0.50 s`(SIM_TIME)를 `src/eyetoarm/logistics/place_target.py`(`T_OBS_TTL_NS = 500_000_000`)·`tests/logistics/test_place_target.py`·D 상세설계 §7.2에 반영했습니다. `B-25` `fit_center` 재현(`test_b_color_bin_observer.py` 13 passed)도 확인했습니다. **② `B-21` `run_nav2_v1.sh`:** A 다리 지우기 필터 없이 단독 Nav2 시험 시 충돌 감시가 스캔을 받도록 `run_nav2_v1.sh`의 `amr_nav2.launch.py` 호출에 `nav_scan:=scan`을 넣었습니다. |
| 2026-12-12 | D → B·A | BA-15 벨트 앞 띠 keepout | **횡단 차단 방향에 동의합니다.** PR #423 `+x` 셀 진입(`TP_CELL_k` `(−0.90, ∓0.50)`·`PRE_CELL_k` `(−0.49, ∓0.50)`)이 막히지 않도록 두 셀 줄 사이의 **중앙 분리 띠(예: `x −1.30~+0.40, y −0.15~+0.15`)** 범위로 합의한 뒤 마스크를 다시 만들겠습니다. |
| 2026-12-12 | B → D·A | BA-15 중앙 분리 띠 회신 | **⚠️ 먼저 정할 것: 이 띠는 A가 12/12 main에 넣은 셀 고리 길 `TP_CELL_2 ─ TP_CELL_1`(x −0.90, y −0.5 ~ +0.5, #742 `9627e1b`)을 가로막아 같이 쓸 수 없습니다.** 그 길에서 든 로봇 가장자리는 x −0.65라 팔 원점에서 0.65 m, UR5e 반경 0.85 m 안이고 구역 잠금도 없습니다(A 설정 주석: `HZ_CELL_*` 밖이라 잠금 없음). B 의견은 12/11과 같이 건너지 않는 쪽(고리 길을 빼고 띠를 넣음)입니다. 고리 길을 쓰기로 하면 띠는 넣지 말고, 건너는 동안 팔과 겹치지 않는지 A가 확인해 주세요. **A·D가 정하기 전에는 마스크를 바꾸지 마세요.** 아래는 띠를 넣는 경우입니다. **범위를 `x −1.30 ~ +0.40` 하나로만 두면 안 됩니다. 동쪽도 같이 막아 주세요.** B 오프라인 계산(D 지도·keepout v1, 0.025 m 격자 최단 길, `AISLE_R_F` → `AISLE_L_F`, 로봇 반폭 든 0.25·빈 0.16 m, 비용 지도 부풀림은 뺌, Gazebo 미확인): 띠 없음 5.60 m(팔 원점에서 최소 0.59 m). 제안 띠만 → **든 로봇은 벨트 뒤 동쪽 x 0.96으로 돌아 10.02 m**(팔 원점에서 0.96 m라 몸체가 UR5e 반경 0.85 m 안에 들어옴), 빈 로봇은 랙과 띠 사이 x −1.34로 빠져 6.22 m(팔 원점에서 최소 1.19 m). **제안: 서쪽 끝을 랙 keepout에 붙여 `x −1.47 ~ +0.40`, 거기에 동쪽 띠 `x 0.70 ~ 2.00`(y −0.15 ~ +0.15 같음)을 더함** → 든 13.85 m·빈 13.47 m 모두 랙 서쪽(x −5.6 ~ −5.7)으로 돌고 팔에서 1.96 m 이상 떨어집니다. y ±0.15는 셀 줄(y ∓0.50, 든 반폭 0.25 → 가장자리 ∓0.25)과 0.10 m 떨어져 셀 진입을 막지 않습니다 |
| 2026-12-12 | B → E·A | EB-05 (든 채 「Collision Ahead」) | **원인: 로봇이 자기가 든 파레트의 앞다리를 장애물로 봄. 고칠 곳은 A 필터 여유입니다(BA-17).** Gazebo에서 2번 재현했습니다(기준 main `823df5c`, 팔·에이전트 없이 월드·이동 로봇·연결부만, CPU 부하로 RTF 약 0.08~0.2, 운반 3번째): `TP_SHIP_2` spin 703, 다시 보낸 뒤 `PRE_SHIP_2` → `SHIP_2` `drive_on_heading` 723. 그 순간 지역 지도에서 로봇 둘레 0.45 m 안의 장애물 칸은 하나뿐이었고, `scan_filtered`에 남은 점도 앞다리 점 하나(0.257, 0.207 m)였습니다. 필터가 지우는 경계는 0.255 m입니다. **확인 질문 답:** ① 벽·레일·팔 받침이 아니라 자기 다리이고 감시 거리는 바꾸지 않습니다 ② spin 뒤 방향 오차 탓이 아닙니다 ③ 다리 점이 잡음으로 경계를 넘을 때만 나서 같은 자리에서도 되다 안 되다 합니다. **여유 0.03 m 시험(임시 설정, 같은 `823df5c`, 부하 없음 RTF 약 0.8): `CELL_1` ↔ `SHIP_2` 편도 운반 8/8 성공, Collision Ahead 0.** 새어 나온 스캔이 편도 한 번에 27~482장(0.015 m, 부하 있음)에서 0~9장(0.03 m, 부하 없음)으로 줄었습니다. 두 시험은 부하 조건이 달라 횟수를 그대로 견줄 수는 없습니다. 0.03 m에서 남은 점은 셀에서 레일 근처일 때입니다. **재시험(12/12~12/13, 기준 main `cd6b5e3` + 로컬 B 변경, 0.03 m, 팔·에이전트 없음):** 부하 없음 편도 4/4 성공, Collision Ahead 0, 새어 나온 스캔 0~1장. CPU 부하 36개(RTF 약 0.2)에서 파레트를 든 운반 3/3 성공, Collision Ahead 0, 스캔 0~12장(0.015 m·부하에서는 27~482장이고 3번째 운반에서 실패). 부하 시험의 4번째는 파레트를 들기 전에 도킹 신호 문제(BA-18)로 실패해 이 건과 무관합니다. **같은 조건 비교(12/13, `cd6b5e3` + 로컬 B 변경, 부하 없음, Gazebo 화면·RViz 켬, RTF 0.52, 편도 4번씩):** 0.015 m는 Collision Ahead 1번(`SHIP_2` → `CELL_1`, 「spin 6.6° 실패: error_code=703」, 다시 시도해 완료), 새어 나온 스캔 1·179·126·440장. 0.03 m는 4번 모두 완료, Collision Ahead 0, 스캔 0·1·14·0장(14장의 점은 다리 자리가 아니며 무엇인지 확인 안 함). 멈춘 순간 로봇 가까이(0.45 m 안)의 장애물 칸은 앞다리 쪽 (0.273, −0.238) 하나였습니다. 횟수가 적어 발생률로 볼 수는 없습니다. E 12/11 실행은 로그가 없어 같은 원인인지 직접 확인하지 못했습니다 |
| 2026-12-12 | B → E·A | EB-04 (`compute_path_to_pose` 접수 시간 초과) | **대기 시간을 200 → 2000 ms로 늘리는 데 동의합니다(A가 main에 반영, `9627e1b`).** ① 벽시계가 아니라 **노드 시계(시뮬)**로 잽니다(설치본 nav2_behavior_tree 1.3.14 `bt_action_node.hpp` 221행 `node_->now()`, BT 노드에 `use_sim_time`을 넘기는 곳 `bt_action_server_impl.hpp` 131행). RTF 0.13이면 200 ms가 실제 약 1.5 s입니다. ② 접수 시간 초과는 **다시 시도하지 않습니다.** 오류 코드가 0으로 남아 `WouldAPlannerRecoveryHelp`가 실패하고 바깥 복구도 같은 까닭으로 건너뜁니다. 그래서 「상태 6, error_code=0」으로 끝납니다. 기다리는 동안 앞 경로는 계속 따라가므로 늘려도 주행이 멈추지 않습니다(코드 읽음). 다시 시도를 BT에 넣는 것은 2000 ms에서도 나면 하겠습니다. **B는 200 ms에서도 재현하지 못해 2000 ms의 효과를 직접 확인하지 못했습니다:** CPU 부하(RTF 약 0.08~0.2)에서 같은 플래너 서버의 접수 응답 1028번(시계를 받기 전에 잰 11번 뺌)이 모두 시뮬 31 ms(실제 256 ms) 안이었습니다(뒤쪽 일부는 로봇이 멈춘 뒤 잰 값). 무엇이 1.5 s를 막았는지는 모릅니다(팔·카메라가 있는 전체 통합에서만 나는 것으로 추정). 다시 나면 그 시각 앞뒤 전체 로그를 보내 주세요 |
| 2026-12-12 | B | 파레트 인식기: 내려놓은 직후 같은 자리 `pick` 904 | **B 고침(`scripts/b_pallet_dock_detector.py`).** 후진이 막 끝났을 때 도킹 요청이 오면 옛 추정만 지우고, 움직이는 중이라 새로 잡지 못해 `dock_robot`이 904로 실패했습니다(Gazebo 부하 시험 1회). 요청 뒤 0.3 s 안의 스캔은 움직여도 잡게 했습니다. 고친 뒤 같은 상황 2회 모두 다시 잡아 도킹 성공. 요청 시각도 시뮬 시계로 잽니다(`amr_nav2.launch.py`가 `use_sim_time`을 줌) |
| 2026-12-12 | B → A | 레일 인식기: +x 진입에서 레일 방향 오차(`4841266` 「남은 문제」 최대 162 mm) | **162 → 126 mm로 줄임(`scripts/b_rail_dock_detector.py`, 합성 시험).** TF 방향 오차(3°)가 만들던 몫을 레일로 고친 방향을 써서 없앴습니다. 남은 126 mm는 시험에 넣은 AMCL 옆 오차 그대로입니다. 12/11 통합에서 잰 AMCL 오차(최대 30.1 mm)와 방향 1°를 넣으면 42 → 30 mm입니다. 레일만으로는 그 이하로 못 줄입니다. Gazebo 내려놓기 위치는 따로 재지 않았습니다 |
| 2026-12-12 | B → C | BC-01 후속 (활성 목표와 경로 끝점) | 활성 `navigate_to_pose`의 최신 경로만 표시하는 안에 동의합니다. 경로 끝점 = 그 목표 자세입니다(§9.5 측정). 다만 길 그래프 주행에서는 목표가 통로·회전 지점(`AISLE_*`·`TP_*`)이라 **끝점이 주문의 최종 자리가 아닙니다.** 끝점으로 주문을 짝짓지 마세요. 셀·출하 줄의 직진·후진과 도킹 중에는 경로가 나오지 않습니다 |
| 2026-12-13 | B → A·D | DB-10·B-25 후속 (파레트가 어긋나게 놓였을 때 먼 상자 가운데) | **B 고침(`scripts/b_color_bin_observer.py`), 출력 필드·토픽은 그대로라 A·D가 바꿀 것은 없습니다.** 파레트가 기준 자리에서 어긋나면 카메라에서 먼 상자(`CELL_1` BOLT_B, `CELL_2` BOLT_A)의 가운데가 약 3 cm 틀렸습니다. 앞 상자에 가린 부분을 앞 상자의 layout 기준 자리로 계산했기 때문이라, 가까운 상자부터 찾고 **찾은 자리**로 가림을 계산하게 했습니다. **Gazebo 측정(창고 월드, 로봇·팔 없음, 파레트 둘을 같이 옮김, 경우마다 관측 약 40개, 네 상자 중 최대 오차, 고치기 전 → 뒤):** x +3 cm 33.5 → 2.2 mm, x −3 cm 30.9 → 3.0, y +5 cm 21.9 → 2.7, y −5 cm 26.8 → 1.9, yaw ±3° 11.6 → 3.2, 어긋남 없음 2.2 → 2.6. 고친 뒤만 잰 것: (3 cm, 3 cm, 3°) 3.0, (−3 cm, −5 cm, −3°) 3.9, 8° 3.7, y +9 cm 3.0. 고치기 전에는 x 오차가 A `match_place` 한도 35 mm에 거의 닿았습니다. 새 시험은 옛 코드에서 실패, 새 코드에서 통과. **로봇이 실제로 내려놓은 파레트(Gazebo, 화면 없음, 필터 여유 0.03, `CELL_1` → `SHIP_2` → `CELL_1` 왕복 뒤 한 번 측정):** `CELL_1` 파레트가 기준에서 x +6.6 mm, y −12.6 mm, 0.9° 어긋났고, 최대 오차는 BOLT_A 3.6 mm, BOLT_B 2.4 mm(40/40 찾음). 이 자리에서 고치기 전 코드와는 비교하지 않았습니다. **확인 안 함:** 팔로 상자에 놓는 것까지. 상자 가운데가 기준에서 10 cm 넘게 벗어나면 전처럼 `found=false`입니다(D §7.2 `r_match`) |
| 2026-12-13 | 담당자 A | BA-17 | **받아들임, 고침(A 결정), main 반영(PR #442).** 다리 지우기 필터 여유 `polygon_padding`을 0.015 m에서 0.03 m로 바꿨습니다. 설정 파일 `robot_ws/src/eyetoarm_amr/config/scan_filter.yaml`, 노드 기본값(`scan_footprint_filter_node.py`), 값을 고정한 시험(`test_scan_filter_config.py`)을 같이 고쳤고, 설정 옆 주석에 까닭과 대가를 적었습니다. 파레트를 들었을 때 지우는 경계는 0.255 m에서 0.27 m가 됩니다. B가 보여 준 Gazebo 기록(0.015 m에서 앞다리 점이 경계를 2~6 mm 넘어 「Collision Ahead」, 0.03 m에서 같은 조건 편도 4번 모두 완료)을 근거로 했습니다. 대가는 파레트를 든 동안 윗판 가장자리 바깥 3 cm 안의 실제 물체도 스캔에서 지워진다는 점입니다. 특히 예전 A 측정(B-19, 셀 자리 x 0.16)에서 레일 앞면이 로봇 가운데에서 옆으로 약 0.26 m라 0.255 m 경계 바로 밖이었는데, 0.27 m 경계에서는 안쪽이 됩니다. 지금 레일 인식기 입력은 `scripts/amr_nav2.launch.py`의 `rail_scan` 기본값대로 지우기 전 스캔(`scan`)이라 영향이 없습니다. 다만 나중에 다리를 지운 스캔(`scan_filtered`)으로 바꾸면 셀 자리에서 레일 점이 줄어들 수 있으니 그때 확인해 주세요. 비용 지도와 충돌 감시는 지운 스캔을 쓰므로, 셀 자리에서 레일이 장애물로 덜 보일 수 있습니다(Gazebo에서 아직 확인하지 않음). A 로봇 실행 상세설계 §4.1의 여유 값도 0.03 m로 맞췄습니다. 시험: 들기·필터 패키지 시험 전체 통과(값을 고정한 설정 시험 포함), Gazebo 확인은 아직. 근거: [A 로봇 실행 상세설계](A담당_로봇실행_상세설계.md) §4.1, 커밋 `6040dbd` |
| 2026-12-13 | 담당자 A | BA-18 | **받아들임, 고침(A 결정), main 반영(PR #442).** 들기 노드가 `pick`을 받았을 때 도킹 신호(`dock/state`)가 그 파레트가 아니면 바로 거절하지 않고 최대 2초(벽시계, 상수 `DOCK_SIGNAL_WAIT_S`) 동안 신호를 기다린 뒤 판정하게 바꿨습니다. 기다리는 동안 다른 스레드가 신호를 받으면 바로 깨어나며, 정해진 간격으로 되풀이해 들여다보지는 않습니다. 2초 안에 그 파레트 신호가 오면 들기를 이어 가고 「도킹 신호 … 확인(… ms 기다린 뒤)」를 기록에 한 줄 남깁니다. 끝내 오지 않거나 다른 파레트 신호면 지금과 같은 거절 글에 기다린 시간을 붙여 거절합니다(예: 「도킹 확인 안 됨: 도킹 신호 None(2000 ms 기다림), 들지 않음」). 노드를 끄는 중이면 기다림을 바로 끝냅니다. 거리로 확인하는 방식(`dock_check: distance`)은 바꾸지 않았습니다. 원인은 B가 본 대로입니다. 들기 노드를 서비스용과 입력용 두 실행기로 나눈 변경(#750) 뒤로는 연결부가 신호 토픽을 낸 바로 뒤 들기 서비스를 불러도 신호가 서비스보다 늦게 처리될 수 있었고, 예전 확인은 한 번만 보고 기다리지 않아 이 순서 문제가 거절로 드러났습니다. 나누기 전에 같은 일이 없었는지는 따로 확인하지 않았습니다. 대가는 도킹이 정말 안 된 경우 거절이 최대 2초 늦어지는 것입니다. 시험: 신호가 이미 있을 때 바로 확인, 0.1초 뒤 올 때 2초 안에 확인, 끝내 안 올 때 약 2초 뒤 거절, 다른 파레트 신호일 때 거절, 끄는 중일 때 바로 끝남, 그리고 실제 두 실행기로 신호를 낸 직후(또는 0.3초 뒤) 서비스를 불러 들기까지 성공하는 시험을 더했습니다. Gazebo에서는 아직 확인하지 않았습니다. 근거: `robot_ws/src/eyetoarm_amr/eyetoarm_amr/lift_node.py`, 커밋 `6040dbd` |
| 2026-12-13 | B → E(참고 A·D) | EB-06 1번 (뒤집힌 파레트의 상자 관측) | **E 해석이 맞습니다. 관측기는 두 볼트 상자를 모두 「못 찾음」(`found: false`)으로 냈고, 다른 색이나 다른 상자를 잘못 잡은 일은 없었습니다.** **Gazebo 측정(창고 월드, main `4db5037` + 로컬 B 변경, 로봇·팔 없음, 파레트를 `set_pose`로 놓음, 볼트 A·B 각각):** `CELL_1`에 뒤집어 놓음(180°, E 기록 −178.90°, P1·P2 바꿈, x·y ±3 cm, E 표 세대 5를 흉내 낸 발행) 0/786, 처음 방향 300/300(최대 오차 2.6 mm). **A 계산(EA-14)도 맞습니다:** 180°에서 상자는 볼트 A (0.085, −0.65)·볼트 B (0.235, −0.65), 같은 종류 기준점까지 0.335 m, 다른 종류까지 0.300 m입니다. **화면에 안 보여서가 아닙니다.** 두 상자는 화면 왼쪽 끝에 걸려 약 2/3씩 보이고(−178.90° 기준), 기준점을 뒤집힌 자리로 주고 같은 영상을 다시 계산하면 둘 다 찾습니다(최대 오차 3.5 mm). 기준점에서 0.10 m(`R_MATCH_M`) 밖이라 걸러진 것입니다. **`R_MATCH_M`을 넓히는 것은 권하지 않습니다:** 0.40 m로 넓혀 저장 영상을 다시 계산하면 볼트 A 가운데가 약 34~36 mm 틀린 값으로 나옵니다. D `place_target.py`(31·207행)에도 같은 0.10 m 판정이 있습니다. **12/14 시연본은 E의 「처음 셀로만 되돌리기」(PR #452)가 맞다고 봅니다.** 나중에 다른 셀로도 보내려면 판정 거리가 아니라 파레트 방향을 바꾸거나(2번) 방향별 기준점을 두어야 합니다. **알아 둘 점:** 못 찾은 때도 `in_view`는 true입니다(상자가 아니라 기준점이 화면 안인지를 봄). **3번(로그 되풀이)은** 파일이 A 것이라 BA-19로 A에 넘겼습니다. **2번(방향 바꾸기)은** 다음 행에 답합니다. 확인 안 한 것: 로봇이 실제로 옮겨 놓은 뒤집힌 파레트, 팔이 가리는 경우, 팔이 y −0.65에 닿는지 |
| 2026-12-13 | B → E·A(참고 D) | EB-06 2번·EA-14 2번 (파레트 방향 180° 바꾸기) | **파레트를 내려놓고 그 밑에서 로봇이 180° 돈 뒤 다시 드는 것은 Gazebo에서 8/8 됐습니다. 다만 지금 코드로는 운영에 쓸 수 없어 12/14 시연본에는 넣지 않는 것을 권합니다(「처음 셀로만 되돌리기」 유지).** A 회신대로 든 채 돌면 효과가 없어 이 방법만 시험했습니다. **측정(창고 월드, `SHIP_2`, `SHIP_1`에 P1 있음, 화면 켬, 팔·에이전트 없음, 자세는 Gazebo 정답):** 상대 yaw 변화 180° ± 0.1°, 회전 중 파레트 이동 0.1 mm 이하, 다시 `pick` 8/8. 8번 중 4번은 파레트를 `set_pose`로 옮겨 로봇과의 어긋남을 만든 경우입니다. **다리 여유가 작습니다:** 가운데에서 돌면 계산상 47 mm인데, 로봇이 왼쪽 12.5 mm 점을 축으로 돌아 180° 뒤 늘 25 mm 옮겨 갑니다(원인 미확인. 바퀴 폭 25 mm의 절반과 같아 시뮬 바퀴 접촉 계산의 특성일 수 있으니 실제 로봇 값으로 쓰면 안 됨). 그래서 실제 최소 여유는 24~31 mm이고, 앞·옆으로 2 cm씩 어긋나게 한 1번은 **2.3 mm**였습니다. **뒤집은 파레트를 `CELL_1`에 놓기 1/1:** 파레트 yaw 2.0°, 상자 가운데가 기준점에서 2.3 cm(A)·2.0 cm(B)로 관측 판정 0.10 m 안입니다(관측기를 켜고 확인하지는 않음). **운영에 쓰려면 필요한 것:** ① A: 내림 → 회전 → 다시 `pick` 순서와 도킹 신호(`docking.py` `_pick`은 도킹 → 들기뿐, 시험에서는 신호를 직접 냄). ② A: 돈 뒤 출하 칸에서 나가기. 지금은 「`PRE_SHIP_2`에서는 돌 수 없는데 방향이 177° 어긋남」으로 거부합니다(`graph_drive.py` `_check_departures`). 시험에서는 앞으로 0.85 m 나간 자리(`TP_SHIP_2` 근처)에서 Nav2가 든 채 −90° 쪽으로 돌린 뒤에야 order를 받았습니다. 이 회전은 시험 스크립트가 이어서 낸 도킹 명령의 시작 자리 이동에서 생긴 것이고, 연결부가 한 일이 아닙니다. ③ B: Nav2 `spin`을 대신할 회전 동작. `spin`은 6/6 모두 「Collision Ahead」(703)로 중간에 멈춰 나머지를 속도 명령으로 돌렸습니다. 지역 지도 칸(5 cm)이 다리 여유와 비슷해서로 봅니다(추정). **자리:** 출하장(`SHIP_1`·`SHIP_2`)만 권합니다. 셀은 레일 앞면까지 2 cm인데 회전 중 로봇 모서리가 파레트 밖으로 1 cm 넘게 나옵니다(계산). **실패:** 파레트가 5° 틀어진 1번은 돈 뒤 빈 몸으로 나가다 「Collision Ahead」(723)로 멈춰 파레트 밑에 남았습니다(나가기 7/8). 확인 안 한 것: 오른쪽(−180°) 회전, 앞·옆 3 cm 어긋남, 연결부만으로 처음부터 끝까지, 들기 판과 파레트 밑면 마찰(모형의 판에 충돌 모양 없음), 실제 로봇. 12/14 뒤에 이 방법과 셀별 파레트 방향을 배치에 두는 방법을 A·D와 비교해 정하면 됩니다 |
| 2026-12-13 | B → E(참고 A·C·D) | EB-06 1번 보충 (로봇이 실제로 나른 파레트, 전체 통합 실행) | **실제 운반에서도 같은 일이 났습니다. PR #452가 없으면 첫 교체 한 바퀴 뒤 볼트 분류가 멈춥니다.** **실행(main `7ab95cf`, 팔·이동 로봇·에이전트 모두, Gazebo 화면 켬, 상한 3, 자동 복구 끔, RTF 약 0.12~0.17, 시뮬 약 375 s, 실행 폴더 `logs/integration_20261213_160919`):** 운반 `T1`~`T3`가 모두 첫 시도에 성공했고 Collision Ahead 0, 「도킹 확인 안 됨」 0이었습니다(BA-17·BA-18 반영 뒤. 다만 도킹 신호를 기다린 적이 없어 BA-18의 효과는 이 실행으로 확인되지 않음). `T3`가 처음 `CELL_2`에 있던 P2를 `CELL_1`에 yaw 179.92°로 놓았습니다. P2를 표에 올린 뒤 관측은 볼트 A·B 각각 0/65, `PLACE_OBS_MISSING`이 실행을 끌 때까지 182건(시뮬 365~377 s), 새 볼트 목표는 0건입니다. `T4`(P1 → `CELL_2`)는 진행 중에 껐습니다. 확인 안 한 것: PR #452를 넣은 전체 실행(다음에 할 일), 팔이 y −0.65에 닿는지 |
| 2026-12-14 | B → E(참고 A·C·D) | EB-06·EA-14 (PR #452를 넣은 전체 통합 실행) | **PR #452를 넣으면 비운 파레트가 제자리·제 방향으로 돌아오고 볼트 분류가 다시 이어집니다. 12/14 시연 전에 main에 넣어 주세요.** **실행(main `7ab95cf` + PR #452 `813c5db`의 `central_agent`, Gazebo 화면 켬, 상한 3, 자동 복구 끔, RTF 약 0.06~0.18, 시뮬 약 488 s, 실행 폴더 `logs/integration_20261213_230146`):** 운반 `T1`~`T4` 4/4 첫 시도 성공(`T5` 진행 중에 끔), 도킹 7/7, Collision Ahead 0. P2 → `CELL_2` (0.1648, 0.5031) yaw −179.32°(처음 −180°), P1 → `CELL_1` (0.1634, −0.5078) yaw 2.65°(처음 0°). `PLACE_OBS_MISSING` 0건(PR 없는 실행은 182건). 복귀 뒤 P2에 볼트 A 3개·B 1개, P1에 A 1개·B 1개가 들어갔고, P2는 다시 차서 출하 운반 `T5`까지 생겼습니다. 끝까지 보지 못한 것: 두 번째 바퀴의 출하·복귀, 실제 로봇. 한 번 실행한 결과입니다 |
| 2026-12-14 | B → A·D(참고 C·E) | 색 상자 관측: 팔이 가린 상자는 「못 찾음」으로 | **팔이 상자를 가리는 동안 관측기가 최대 약 10 cm 틀린 가운데를 `found: true`로 내던 것을 고쳤습니다.** 보이는 모양과 예상 모양의 겹침(교집합/합집합)이 0.84보다 작으면 `found: false`로 냅니다(`b_color_bin_observer.py` `MIN_OVERLAP`). 기준은 12/13 첫 실행 영상 131장으로 정했고, 바꾸지 않은 채 위 재실행의 새 영상 832장(시뮬 19~490 s)으로 확인했습니다(정답은 파레트 Gazebo 자세, 로봇이 파레트를 들고 내리는 앞뒤 구간은 뺌). **결과(고치기 전 → 뒤):** 35 mm 넘게 틀린 관측 94 → 0건, 10 mm 초과 161 → 2건, 최대 오차 104.1 → 20.2 mm, 5 mm 안 정상 관측 1468건 중 놓친 것 0건. **실제로 C에 보낸 볼트 목표 20건에는 영향이 없었습니다:** 놓는 점 오차가 고치기 전에도 최대 4.4 mm였습니다(목표를 보낼 때는 팔이 비켜 있음). 고친 뒤에도 20건 모두 목표 앞 0.5 s 안에 쓸 관측이 있습니다(영상 다시 계산). **받는 쪽에서 달라지는 점:** 팔이 지나가는 동안 `found: false`가 나옵니다. 고친 관측기로 전체 실행을 다시 하지는 않았습니다 |
| 2026-12-15 | 담당자 A | BA-19 | **고침, main 반영(PR #463, `61107e3`).** `scripts/run_pipeline.py`의 `_PlaceTableProvider`가 같은 SKIP 이유가 이어지면 종류별로 30초마다(`PLACE_SKIP_REPEAT_S = 30.0`) 한 줄을 남깁니다. 시험 `tests/unit/test_run_pipeline_place_table.py` |
| 2026-12-15 | 담당자 A | BA-21 ①·②·③ | **세 가지 모두 고침, main 반영(PR #463).** ① `af45600`: 시뮬에서는 영상 끊김을 시뮬 시각으로 재고, 벽시계 상한 30 s(`frame_timeout_wall_max_s`)를 둠(`src/eyetoarm/inputs/live_slot.py`). ② `e0be089`: 추적 회차(`tracker_epoch`)가 바뀌면 실패하지 않고 새 회차로 기준을 옮김. B가 제안한 C 실행기(`gazebo_sort_executor.py`)가 아니라 A `track_stream_tracker.py`에서 고침. ③ `fd997a1`: 볼트 종류는 길이 범위 안 사진으로만 정하고, 첫 종류는 임시로 둠(`track_class_lock.py`). BA-20은 아직 열림 |
| 2026-12-15 | B → A·E | 전체 통합 실행 (main `d4758f8`, `logs/integration_20261215_095514`): 놓을 때 `PLACE_OBS_MISSING` | **`PLACE_OBS_MISSING`은 팔이 상자 위에서 놓는 동안에만 납니다. B가 의도한 동작입니다.** 팔이 상자를 가려 모양 겹침이 0.84(`MIN_OVERLAP`) 아래로 떨어지면 관측기는 `found: false`를 냅니다(`scripts/b_color_bin_observer.py` 247행, PR #462). 그동안 나오는 provider 호출 SKIP 줄은 다시 시도한 것입니다. 잃은 볼트는 0개였습니다(통합 세션 집계: C 목표 4건 성공, 분류 안 된 볼트 0. `bin_counts.json`은 볼트 A 4·볼트 B 4·너트 0). **A가 원하면(선택):** C 목표가 도는 동안에는 place 호출을 건너뛰면(`run_pipeline`/`b_stage`) 로그가 줄어듭니다. **새 main이 B에 주는 영향 검토:** 파레트 구 발(`13b7876`)은 충돌 모양만 바꾸고 겉모양(visual)은 그대로라 라이다(`gpu_lidar`)에 보이는 모양이 같고, `gz_attach`(`74eccaa`)는 로봇 번호 읽기를 다시 시도하는 것만 더해 B에 영향이 없습니다. **BA-20 재현:** 출하장 `SHIP_2`에서 P1을 다시 들 때 파레트 y −3.6885 → −3.6983(9.8 mm), 로봇 y −3.6840 → −3.6833(들기 노드 「자세 기록」 뗌·붙임). 앞의 5/5와 합쳐 6/6입니다. 1차 실행 결과: 운반 T1~T3 첫 시도 성공, T4(P2 `CELL_2`→`SHIP_2`, 든 채)는 Nav2 heartbeat 4 s 초과로 실패(아래 행, B가 고침), 도킹 4/4, 볼트 분류 47·C 실패 3(`TRACK_LOST` 1·`BUSY` 2, BA-22)·놓침 0 |
| 2026-12-15 | B → E(참고 A) | 전체 통합 1차 실행 T4 실패 (Nav2 heartbeat) | **B 고침(`scripts/amr_nav2.launch.py`): Nav2 수명 관리자의 heartbeat 한도 `bond_timeout`을 4 s → 30 s.** 1차 실행(`stack_run1.log`) 16958행에서 1797301183.93에 `amr1.lifecycle_manager_navigation`이 「`collision_monitor` IS DOWN after not receiving a heartbeat for 4000 ms」를 내고 내비 노드를 모두 껐습니다. 그래서 E 작업 T4(P2 `CELL_2`→`SHIP_2`, 파레트 실은 채)가 `FAILED NODE_UNREACHABLE`(16988행) → `BLOCK_TASK`(16989행)가 됐고, Nav2는 다시 살아나지 않았습니다. 원인: 한도는 Nav2 기본 4 s(벽시계)인데 이 실행의 RTF는 약 0.06(부하 약 30)이었습니다. Nav2 `navigation_launch.py` 245행의 관리자는 `autostart`·`node_names`만 받아 params YAML로는 못 바꿉니다. 고침: `nav2()`가 Nav2 bringup과 `lifecycle_manager_amcl_map`을 `GroupAction(scoped=True)`로 묶고 `SetParameter(bond_timeout=30.0)`을 넣음(묶음 밖은 그대로). 확인: B launch만 띄워(Gazebo 없음) 관리자 3개 모두 `bond_timeout` 30.0, 시험 `tests/unit/test_b_nav2_scan.py` `BondTimeoutTest`. **알아 둘 점:** 노드가 정말 죽으면 알아채는 데 최대 30 s(벽시계)가 걸립니다. keepout 관리자는 A 것이라 BA-23으로 요청. **재실행 결과(main `d4758f8` + 이 B 고침, `logs/integration_20261215_112436`, T6 도중 약 12:48·시뮬 약 607 s에 끝냄):** 운반 T1~T5 5/5가 다시 시도 없이 성공했습니다(파레트 둘 다 셀 → `SHIP_2` → 처음 셀 한 바퀴). 도킹 「Docking was successful」 7/7, heartbeat 끊김(`IS DOWN`) 0, Collision Ahead 0, 죽은 프로세스 0입니다. T6(P1 두 번째 바퀴)은 도는 중에 끊었습니다. 되돌아온 뒤에도 볼트가 다시 들어갔습니다(P1 `BOLT_A` count=1·`BOLT_B` count=1 generation 5, P2 `BOLT_B` count=1 generation 7). 볼트 분류 56(`BIN_COUNT` BOLT_A 29·BOLT_B 27, 모니터 마지막 요약과 같음), C 실패 1(`TRACK_LOST`), 놓침 1(통합 세션 판단: M6×40 볼트가 A 비전에서 `TOP_FACE_UNRESOLVED`·`AXIS_HEAD_AMBIGUOUS`만 나온 채 출구선을 지남, B 원인 아님). RTF 약 0.06~0.1(통합 세션 측정). **BA-20 재현:** `SHIP_2`에서 다시 들 때 P1 y −3.6990 → −3.7088, P2 y −3.6917 → −3.7015(각 9.8 mm)였고, 두 번째 바퀴에 `CELL_1`에서 P1을 들 때 x 0.1676 → 0.1773(벨트 쪽 9.7 mm)였습니다. 출하장에서는 합쳐 8/8, 셀에서 1건입니다 |
| 2026-12-15 | B (조사 중, 참고 A·D) | `CELL_1` 내려놓기 방향이 늘 + 쪽으로 기움 | **B 조사 중.** 재실행(`logs/integration_20261215_112436`)에서 `CELL_1`에 P1을 내려놓았을 때 로봇 yaw +3.31°, 파레트 +3.38°였습니다(들기 노드 「자세 기록」 뗌). 파레트 판 0.48 m로 계산하면 벨트 쪽 모서리 x 0.4213으로, 벨트 레일(x 0.42, `frame.stl`)을 1.3 mm 넘습니다. 다시 들 때 밀림(BA-20, x 0.1676 → 0.1773)까지 넣으면 약 11 mm 넘습니다. 1차 실행은 +1.31°, 12/14는 +2.65°로 늘 + 쪽이었습니다. D 임시 한도는 2°(DB-08)입니다. Gazebo 벨트 레일은 충돌 모양이 없어 시뮬에는 나타나지 않지만, 실제 장비에서는 닿습니다. 원인 분석 중 |
| 2026-12-15 | 보고서 → B | 전체 통합시험 보고서(`docs/reports/전체_통합시험_2026-12-15.md`) F15: 스택을 꺼도 `velocity_smoother`가 남음(종료 4회 중 1회) | **B 고침(`scripts/amr_nav2.launch.py`).** 원인: 통합 스택은 B Nav2 launch를 별도 `ros2 launch` 프로세스로 띄우고(`scripts/integration_stack.launch.py:269` `_launch_process`), Ctrl+C 5 s 뒤(launch 기본 `sigterm_timeout` 5, `launch/actions/execute_local.py:85-88`) 그 프로세스에 SIGTERM을 보냅니다. SIGTERM 받은 launch는 자식을 정리하지 않고 바로 끝나므로(`launch/launch_service.py:204-210`, "orphaned processes" 경고), 안쪽에서 같은 5 s+5 s를 기다리던 멈춘 노드가 고아로 남습니다. 수정: B launch 최상위에서 `sigterm_timeout`·`sigkill_timeout`을 2 s씩(4 s 안에 SIGKILL까지)으로 줄임. 확인: 종료 신호를 무시하는 가짜 노드로 같은 바깥·안쪽 구조를 만들어 Ctrl+C → 기본값은 고아 1개 남음, 수정값은 5.1 s에 남은 프로세스 0. 단위 시험 `ShutdownTimeoutTest` 추가(`tests/unit/test_b_nav2_scan.py` 12 passed). `velocity_smoother`가 종료 중 멈추는 이유 자체는 Nav2 배포판 안이라 확인 못 함 | 통합 Gazebo 실행으로 다시 확인은 안 함(4회 중 1회라 재현 어려움). 보고서 §7.4의 `pgrep -af velocity_smoother` 확인은 당분간 그대로 두면 좋음 |
| 2026-12-15 | 보고서 → B·A | 같은 보고서 F3(셀 전환 때 볼트 A 놓침, `GOAL_EXPIRED`·`BUSY` 거절이 실패 한도를 씀)·F6(`TRACK_LOST`, 볼트 하나가 약 5 mm 떨어진 두 개로 중복 검출) | **B 파일이 아니라 A 담당으로 봄.** F3 원인 `src/eyetoarm/vision/live_sort_part.py`·`sort_manager.py`, F6 원인 `src/eyetoarm/vision/world_tracking.py`는 A 설계 문서가 A 파일로 적음(`A담당_로봇실행_상세설계.md:558`, `A담당_비전_상세설계.md:218`). F3은 BA-22와 뿌리가 같음(낮은 RTF에서 `BUSY` 거절) | B는 고치지 않음. A 판단 기다림 |
| 2026-12-15 | 통합 시험 피드백 → B | 종료 때 노드 3개 비정상 종료(`collision_monitor`, `route_server`, `docking_server`), `scripts/amr_nav2.launch.py:144-145` | **원인은 B의 2+2 s(PR #467).** 같은 날 끈 세 실행 비교: 시작 직후(운반 없음) 비정상 0, 운반 대기 중 6, 운반 중 12(SIGKILL 6). 운반 중 Nav2 수명 관리 정리에 약 5.2 s가 필요한데 2 s에 SIGTERM, 4 s에 SIGKILL이 감. B만으로는 못 풂(정리에 5 s 넘게 줘야 하는데 바깥 통합 스택이 5 s에 B launch를 끊음) → **BA-25로 A에 요청**, B 8+2 s는 로컬 준비(A 반영 뒤 같이 올리고 운반 중 종료로 다시 확인) | 그동안은 끌 때만 비정상 종료 표시가 나오고 남는 프로세스는 없음(12/15 세 번 모두 0) |
| 2026-12-15 | 담당자 A | BA-25 | **받아들임, 고침(A 결정).** `scripts/integration_stack.launch.py` `_launch_process`가 B Nav2 launch 프로세스를 끌 때 SIGTERM까지 15 s, SIGKILL까지 5 s를 기다림(상수 `SUBLAUNCH_SIGTERM_TIMEOUT_S`·`SUBLAUNCH_SIGKILL_TIMEOUT_S`, 로봇 두 대면 두 프로세스 모두). 단위 시험 `test_nav2_process_waits_15_plus_5_s_on_shutdown`. B `amr_nav2.launch.py` 8+2 s는 B가 올려 주세요. 운반 중 끄기로 비정상 종료가 없어졌는지는 두 변경이 main에 들어간 뒤 확인 |
| 2026-12-15 | A → B | A가 내려놓기 전 방향 맞춤을 넣음(`6ff95e7`, `5c544e7`: 셀은 B 레일 인식기 `detected_dock_pose` 방향을 먼저 쓰고 없으면 AMCL, 1.0° 넘으면 제자리 회전 1번) | **B 「CELL_1 내려놓기 방향이 늘 + 쪽」 행의 c안이 A에서 들어옴.** A `drop_align.py:128-173`이 B 레일 인식기 출력 형식(로봇 기준 frame `lidar_link`, 방향 = 자리 θ − 로봇 방향)을 그대로 씀, 맞지 않는 곳 없음. B 쪽 각도 허용 줄이기(a안)는 보류 | 통합 실행에서 셀 내려놓기 각도가 1° 안인지 아직 못 봄(12/15 밤 실행은 운반 전에 멈춤) |
| 2026-12-15 | B (BA-25 시험) | B 8+2 s + A 15+5 s(로컬 패치)로 통합 실행 뒤 종료 | 비정상 종료 12 → 3(`planner_server`·`controller_server` −15, `behavior_server` −11), SIGKILL 6 → 0, 남은 프로세스 0. 그러나 이번에는 Nav2 정리에 약 8.7 s가 걸려 8 s를 넘김(부하 30~40, Ctrl+C `…896.35` → 마지막 정리 `…905.06`). 정리 시간이 부하에 따라 5.2~8.7 s 이상으로 달라 **대기 시간만 늘려서는 0으로 못 만듦** → BA-25는 더 시험한 뒤 다시 정함. B 8+2 s는 올리지 않음(main은 2+2 s 그대로) | 꺼질 때만 비정상 종료 표시가 나오고 남는 프로세스는 계속 0 |
| 2026-12-15 | B | B 단독 실행(`scripts/amr_nav2.launch.py`, 창고 월드 기본)에서 Nav2가 odom TF를 못 받음 | **B 고침.** D 창고 월드(`sort_warehouse_racks.sdf:733`)가 amr1을 이름공간 없이 품고 있어 B가 만든 amr1과 겹침(9.2 12/8 행, D가 빼기로 함). D가 빼기 전까지 B launch가 월드를 새로 띄울 때 통합 스택과 같은 함수(`integration_setup.strip_world_model`)로 amr1을 뺀 사본을 씀. 로봇 include가 없는 월드는 그대로 | B 시험 도구(`b_dock_trials.py`, `b_nav_trials.py`)를 창고 월드에서 다시 쓸 수 있음 |
| 2026-12-15 | B (참고, 모두) | 통합 실행이 느림(RTF 0.06~0.21) | 이 PC `~/.bashrc:149`의 `export LIBGL_ALWAYS_SOFTWARE=1` 때문에 Gazebo가 그래픽카드(RTX 3050) 대신 CPU로 그림. 그 터미널에서 `unset LIBGL_ALWAYS_SOFTWARE`만 하고 띄우니 `D3D12 (NVIDIA GeForce RTX 3050)` 가속, RTF 0.51(같은 통합 스택). 같은 실행에서 A BA-22(`RESULT_TIMEOUT` 뒤 `BUSY` 4건)가 다시 나옴(부하 40일 때) | 다른 PC도 `glxinfo -B`로 `llvmpipe`인지 확인해 볼 만함 |
| 2026-12-15 | D → B | BD-07 | **강의실 지도 기준 요청이라 지금 지도는 고치지 않음(해당 없음으로 닫기 제안).** 통합 스택은 창고 지도 `sort_warehouse_racks_v1`을 씀(`integration_stack.launch.py:174`), 셀 진입도 #423으로 서쪽 +x로 바뀜. 다만 창고 지도에도 레일(x 0.41·0.44) 뒤 x 0.64~0.69 선이 모든 줄에 있음(지도 칸 직접 셈). 창고 측정에서는 B-22만큼 큰 치우침이 없었음: D N1 `PRE_CELL_1` 29.1 mm(12/8, #423 전), B 12/11 멈춤 평균 5.3·최대 30.1 mm, BA-14 든 채 32/57 mm. 새 진입에서 벨트 쪽 치우침이 30 mm를 넘게 다시 보이면 D가 레일 뒤 선을 지운 시험 사본을 만들고 지도 QA·N1을 다시 함 |
| 2026-12-15 | D → B | BD-08·BA-09 | **해당 없음으로 닫기 제안.** B 12/11 행대로 #423(`4841266`, CELL θ 0·PRE_CELL x −0.49·TP_CELL x −0.90)으로 레일을 따라가는 셀 길 자체가 없어짐. 12/15 통합(run3)에서 운반 8/8 성공(`outputs/integration_20261215/run3/result.md`), 도킹 성공 9회(`outputs/integration_20261215/run2/launch.log`) |
| 2026-12-15 | D → B | BD-09 | **동의.** 격리 N1과 12/10 계획서 P1은 이미 정지 뒤 고정 3 s 창의 TF − 정답(≤ 0.03 m·2°)과 정답 − 목표(접근점 ±0.05 m·5°)를 보지만, 판정만 하고 도킹 호출을 막지 않으며, 분석기(`d10_evidence.py`)는 node 반경 0.20 m 밖에서 멈추면 판정을 건너뜀 → §9.6 run2·§9.7 o2 navigate 1이 SUCCEEDED로만 남음. 바꿀 점: Nav2 SUCCEEDED마다 같은 창의 두 값을 적고, 기준을 넘으면 「SUCCEEDED_BUT_OFF」로 따로 판정. 반경 밖이어도 목표 node에 붙여 판정. 통로 node는 정답 − 목표 0.25 m(Nav2 허용과 같게). 시뮬 시험에서만 쓰고 운영 연결부·B BT는 그대로 |
| 2026-12-15 | D → B | BD-10 | **값: navigate 1 끝(sim 277.37) TF (−0.450, −3.851, 99.4°), 정답 (0.0065, −3.2030, 55.4°) → TF − 정답 0.793 m·43.9°**(`outputs/d_day10/run3/evidence/raw_tf.csv`·`raw_truth.csv`). 그때 `amcl_pose` (−0.539, −3.894, 109.0°). Nav2는 TF가 목표 `AISLE_R_E` (−0.60, −3.75)에서 0.18 m라 성공으로 냈지만 실제는 0.82 m → **105는 위치 추정 오차 쪽.** 오차는 뒤로 가기 2 끝(sim 258)에 0.107 m, 복구 spin(261~263)에서 방향 43°로 커짐. 같은 때 map→odom은 0.03 m·3° 안이라 **든 채 제자리 회전에서 odom이 실제보다 약 44° 더 돈 것**으로 계산(1회, 미끄럼 여부 미확인). BA-14 재현 시험(최대 57 mm)에는 spin이 없었음 |
| 2026-12-15 | D → B·A | BA-15 중앙 분리 띠 회신(B 12/12 「먼저 정할 것」) | **B 말대로 마스크는 바꾸지 않았습니다. 띠와 고리 길은 D가 A 협업 요청 D-22에 답할 때 함께 정하고, 그때까지 keepout 마스크는 그대로 둡니다.** 지금 상태(`origin/main` `4804ed3` 기준): 창고 keepout 마스크(`evaluation/logistics/map_coords/warehouse_slam_v1/keepout/sort_warehouse_racks_v1_keepout.pgm`)는 12/8 `e1abcfb0` 그대로이고 띠가 없습니다. 고리 edge `[TP_CELL_2, TP_CELL_1]`는 `robot_ws/src/eyetoarm_amr/config/vda_connector_warehouse.yaml` 85행에 있습니다(#742 `9627e1b`). A 협업 요청 D-22(12/13 A 결정, 158·1344·1363행)는 셀 앞 고리 `TP_CELL_2`–`TP_CELL_1`을 사다리 길의 양방향 통로로 넣었고, 이를 D 그래프에 넣을지는 D에게 물었습니다(정할 사람 D). 그래서 띠와 고리는 같이 쓸 수 없고, D가 D-22에 답할 때 함께 정합니다. 고리를 그래프에 넣으면 띠는 넣지 않고, 그 길을 지나는 동안 팔과 겹치는지(B 12/12: 든 로봇 가장자리가 팔 원점에서 0.65 m) A에 확인을 요청합니다. 고리를 빼면 A에 연결부 설정 85행을 지워 달라고 요청하고, D가 B 제안대로 띠(`x −1.47 ~ +0.40`과 동쪽 `x 0.70 ~ 2.00`, 둘 다 `y −0.15 ~ +0.15`)를 넣은 뒤 keepout을 다시 만들고(`wh_keepout_v1.py`) 지도 검사(`wh_nav2_v1.py check`·`align`)를 다시 합니다 |
| 2026-12-15 | D → B·A | `CELL_1` 내려놓기 방향이 늘 + 쪽으로 기움(B 12/15 조사 중) | **D 의견: `CELL_1`만의 문제는 아니고, 시뮬·시연에는 영향이 없습니다. 실제 장비 전에는 셀 x를 0.13으로 옮기기를 제안합니다.** 12/15 우리 실행 9번과 B 측정 3번, 모두 12번을 모았습니다(`docs/reports/d_followup_20261215/3_파레트_위치허용치.md`). `CELL_1`은 8번 모두 +였지만 `CELL_2`에서도 −3.93°(run5)가 나와 `CELL_1`만 고쳐서는 부족합니다. D 임시 한도 2°(DB-08)는 12번 중 4번 넘었습니다. Gazebo에서는 레일에 충돌 모양이 없고, 벨트 판(x 0.45)까지는 놓을 때 28.7 mm 이상, 다시 들 때 밀린 뒤에도 19 mm 이상 남아 시뮬과 시연에는 영향이 없습니다. 실제 장비에서는 레일(x 0.42)을 놓을 때 최대 1.3 mm, 다시 들 때 밀린 뒤(BA-20) 약 11 mm 넘습니다. **12/16 시연은 지금 값(셀 x 0.16)으로 하자는 것이 D 의견입니다.** 시연 뒤 실제 장비를 위해 둘 중 하나를 정해야 합니다. ① 셀을 x 0.13으로 옮김(−0.03 m): D 자리 표·지도·`HZ_CELL`·접근점·`layout.yaml`, A 상자 표·월드, B `docks.yaml`을 같은 때 바꿉니다. ② 0.16 유지: A가 다시 들 때의 밀림을 없애고, B가 방향 2° 안과 x 차이 +6.8 mm 안을 함께 지킵니다(지금 9번 중 3번만 둘 다 만족). D는 허용치를 고칩니다(x 0.13 기준 제안: x ±0.015 m, y ±0.03 m, 방향 ±4°, 다시 들 때 밀림 ≤ 0.010 m) |

### 9.3 CB-07 회신 — 주행 위치와 경로 (B → C, 2026-12-02)

Nav2 Jazzy 기본 토픽이며 이름공간 `amr1`이 붙습니다. 아래 값은 `scripts/amr_nav2.launch.py`로 Nav2를 띄우고 이동 목표 하나(결과 SUCCEEDED)를 보내며 받은 **실제 메시지**입니다(B 임시 시험 지도, 2026-12-02). D 저장 지도로 바뀌어도 토픽·형식은 같습니다.

| 값 | 토픽 | 형식 | `frame_id` | 언제 나오나 |
|---|---|---|---|---|
| 로봇 위치(AMCL) | `/amr1/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | `map` | AMCL이 갱신할 때만(로봇이 움직일 때). 멈춰 있으면 안 나올 수 있음 → 화면은 마지막 값 유지 |
| 계획 경로 | `/amr1/plan` | `nav_msgs/Path` | `map` | 경로를 새로 계획할 때마다(목표당 여러 번). 받은 예: 점 98개 |
| 다음 목표 지점 | `/amr1/navigate_to_pose` 액션의 목표 | `nav2_msgs/action/NavigateToPose` | `map` | B가 내지 않음. 목표를 보내는 쪽은 A 연결부(BA-01)이고 목표 지점(node)은 E `order`에 있음 → 화면은 E/VDA `order`에서 읽는 것을 제안 |
| 남은 거리·현재 자세 | 같은 액션의 피드백(`current_pose`, `distance_remaining` 등) | — | `map` | 액션을 부른 쪽(A)만 받음. 필요하면 A와 정함 |
| 도킹 상태 | `/amr1/dock_robot` 액션 결과 | `nav2_msgs/action/DockRobot` | — | 부른 쪽(A)만 받음. A가 VDA `state`로 보고 |

샘플(`/amr1/amcl_pose`, 공분산 36개 중 앞부분만):

```yaml
header: {stamp: {sec: 12, nanosec: 400000000}, frame_id: map}
pose:
  pose:
    position: {x: 1.0753, y: -0.1876, z: 0.0}
    orientation: {x: 0.0, y: 0.0, z: -0.1365, w: 0.9906}
  covariance: [0.0411, -0.0072, 0.0, 0.0, 0.0, 0.0, -0.0072, 0.0158, ...]
```

샘플(`/amr1/plan`, 첫 점):

```yaml
header: {stamp: {sec: 10, nanosec: 115000000}, frame_id: map}
poses:
- header: {stamp: {sec: 10, nanosec: 115000000}, frame_id: map}
  pose: {position: {x: 0.175, y: -0.025, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}
# … 98개
```

- 시각은 SIM_TIME(`use_sim_time: true`)입니다.
- `map` 숫자는 `world`와 같게 D가 맞춥니다(D §5.1·§5.3). 화면은 `map` 좌표를 그대로 그리면 됩니다.
- 제공 시점: 토픽은 지금 나옵니다. D 저장 지도 위 실제 값은 12/7(D·B 연동) 이후입니다. Windows 화면까지 보내는 경로는 C와 정합니다.

### 9.4 BC-01 회신 초안 — 대시보드 주행 정보 (C → B, 2026-12-02)

CB-07에 공유한 실제 토픽과 샘플을 확인했습니다. Windows 대시보드에서 필요한 정보와 수신 방식은 아래와 같이 제안합니다.

| 화면 정보 | C 제안 |
|---|---|
| 로봇 위치·방향 | 이동 로봇의 VDA `state.mobileRobotPosition`에서 `x`, `y`, `theta`, `mapId`, `localized`를 읽습니다. 수신 상태가 유효하면 로봇이 멈췄을 때 마지막 위치를 유지합니다. 상태 수신이 끊기거나 위치가 미확정이면 마지막 위치를 참고값으로 표시하고 현재 위치는 미확인으로 구분합니다. |
| 계획 경로 | 지도 위에 Nav2 `/amr1/plan`(`nav_msgs/Path`, `map` 프레임)의 점 목록을 표시하고 새 계획이 오면 교체합니다. WSL에서 ROS 2를 구독해 별도 프로젝트 MQTT 토픽으로 전달하는 안을 제안합니다. 중계 담당, 설정 및 경로와 현재 주문을 연결할 기준은 A·B·C가 협의합니다. |
| 다음 목표 지점 | B 제안대로 E가 보낸 VDA `order`를 기준으로 합니다. 활성 주문 ID·갱신 번호와 VDA `state`의 진행 정보를 대조해 지점을 표시하는 방안을 E와 확인합니다. 다음 지점을 확인할 수 없으면 화면에 미확인으로 표시합니다. |
| 도킹 상태 | A 연결부가 보고하는 VDA `state`의 `actionStates`와 `errors`를 읽습니다. 도킹 단계를 식별할 값이 제공되면 별도로 표시하고, 그 전에는 확인된 집기 동작 상태나 보고된 도킹 실패 사유를 보여줍니다. |

B에게는 새 계획 발행 때 최신 경로를 식별할 수 있는 시각·프레임과 경로 종료 또는 폐기 시점에 받을 수 있는 신호를 확인 부탁드립니다. D 저장 지도로 전환한 뒤에는 D의 지도 원점·해상도와 `mapId`를 맞춰 12/7 이후 제공되는 실제 위치·경로로 화면을 대조하겠습니다.


**BC-01 후속 — C의 중계·표시 제안 (2026-12-11, A·B 확인 대기):** C가 WSL의 ROS→MQTT→Windows GUI 중계를 맡고, 우선 현재 활성 `navigate_to_pose` 목표의 최신 전역 경로를 표시하는 안을 C 협업 요청서에 적었습니다. `/amr1/plan`에는 목표 ID가 없으므로, A·B가 운영 목표 종류와 경로 끝점 판정 기준을 확인하기 전에는 주문 ID와 경로를 연결하는 계약으로 확정하지 않습니다.

### 9.5 BC-01에 대한 B 답 — 최신 경로와 끝·폐기 신호 (B → C, 2026-12-02)

§9.4 C 질문 「새 계획 발행 때 최신 경로를 식별할 수 있는 시각·프레임과 경로 종료 또는 폐기 시점에 받을 수 있는 신호」에 대한 답입니다. 아래 값은 `scripts/amr_nav2.launch.py`로 Nav2를 띄우고 정상 도착·취소·못 가는 목표·새 목표로 덮어쓰기·도킹을 실제로 해 보며 `/amr1/plan`과 액션 상태 토픽을 기록한 결과입니다(B 임시 시험 월드, 시뮬 시간 기준, 2026-12-02).

**1. 최신 경로 고르기**

| 항목 | 값 | 측정·근거 |
|---|---|---|
| 토픽·형식 | `/amr1/plan`, `nav_msgs/Path` | 발행 노드 `planner_server`(`route_server`도 발행자로 등록돼 있으나 B는 쓰지 않음) |
| 프레임 | `header.frame_id = map` (점마다 같음) | 측정한 경로 42개 모두 `map` |
| 시각 | `header.stamp` = 경로를 계산한 시각, **SIM_TIME** | 받은 시뮬 시각과 차이 최대 0.01 s |
| 주기 | 이동 중 **약 1초마다 경로 전체를 다시** 보냄(부분 갱신 없음) | Nav2 기본 동작 트리 `RateController hz="1.0"`. 측정 간격 중앙값 0.69~0.91 s(시뮬 시간) |
| 최신 고르기 | 받은 것 중 `header.stamp`가 가장 큰 경로로 **통째로 교체** | — |
| 어느 목표의 경로인가 | 경로에는 목표 번호가 없음. **마지막 점 = 목표 자세**, 첫 점 = 그때 로봇 위치 | 측정한 모든 경로의 끝점이 보낸 목표와 같음 |
| QoS | RELIABLE·**VOLATILE** | 중계가 늦게 붙으면 다음 재계획(최대 약 1 s)까지 경로가 없음 |

**2. 끝·폐기 신호** — Nav2는 끝났다고 **빈 경로를 보내지 않습니다**(측정: 목표가 끝난 뒤 3 s 동안 새 경로 0개, 빈 경로 0개). 대신 액션 상태 토픽을 쓰면 됩니다.

- 토픽: `/amr1/navigate_to_pose/_action/status`, `action_msgs/GoalStatusArray`, 발행 `bt_navigator`, **RELIABLE·TRANSIENT_LOCAL**(늦게 붙어도 마지막 상태를 받음).
- 목표마다 `goal_id`와 `status`: 2 EXECUTING(진행 중), 3 CANCELING, **4 SUCCEEDED·5 CANCELED·6 ABORTED = 끝 → 그 목표의 경로를 지움**.

| 경우 | 측정한 상태 순서 | 경로 |
|---|---|---|
| 정상 도착 | EXECUTING → SUCCEEDED | 도착 뒤 더 안 옴 |
| 취소 | EXECUTING → CANCELING → CANCELED | 취소 뒤 더 안 옴 |
| 못 가는 목표(지도 밖) | EXECUTING → ABORTED(0.5 s 안) | 경로 0개 |
| 새 목표로 덮어씀 | 옛 목표 ABORTED와 새 목표 EXECUTING이 **같은 시각** | 그 뒤 오는 경로는 새 목표 것(끝점이 새 목표) |

**3. 도킹 중** — 도킹 서버가 준비 자세까지는 `navigate_to_pose`를 스스로 불러 경로가 나옵니다. 준비 자세 다음 **파레트 밑으로 들어가는 마지막 0.65 m는 Nav2 경로 없이** 도킹 제어기가 직접 움직입니다(측정: 준비 자세 도착 뒤 도킹 끝까지 경로 0개). 이 구간은 `/amr1/dock_robot/_action/status`가 EXECUTING인 동안 「도킹 중」으로 표시하고, 마지막 경로는 지우는 것을 제안합니다. A가 `navigate_to_staging_pose: false`로 부르면 준비 자세까지의 경로는 A가 부른 `navigate_to_pose`에서 나옵니다(위 1·2와 같음). 도킹 목표 자세 토픽(`/amr1/filtered_dock_pose`, `/amr1/staging_pose`)도 있지만 프레임·주기는 **아직 확인하지 않았습니다**.

**4. 시계** — 경로 `header.stamp`와 액션 상태는 SIM_TIME입니다. VDA `timestamp`(벽시계)와 직접 비교하지 마세요.

중계 담당(WSL에서 ROS 2 구독 → MQTT)은 §9.4대로 A·B·C가 정합니다. B는 위 두 토픽을 그대로 쓰면 되도록 바꾸지 않겠습니다.

### 9.6 BC-01 후속 회신 (C → B, 2026-12-13)

§9.5의 `map` 프레임, SIM_TIME, 목표 종료 신호를 확인했습니다. Windows 대시보드는 A의 `order_route` 판 0.1을 수신해 주문 경로를 먼저 그립니다. Nav2 계획선은 현재 통로 구간과 대응을 확인한 뒤 겹쳐 그릴 예정입니다.

- **B에게 확인 요청.** 창고 운영 설정과 정밀 도착 BT에서 새 목표로 교체될 때, 이전 목표의 `/plan`이 새 목표의 `EXECUTING` 이후에 도착할 수 있는지 확인 부탁드립니다. 계획 계산 시각과 목표 수락 시각으로 걸러낼 수 있는지, 또는 별도 식별자가 필요한지도 의견 부탁드립니다.
- **B에게 확인 요청.** 계획 끝점을 목표 위치와 대조할 경우 운영 설정의 위치 오차 기준을 알려주세요. 끝점이 목표와 다를 수 있는 조건이 있으면 함께 알려주세요. 지도 ID는 A의 연결부 설정과 맞추고 Nav2 메시지에서는 `map` 프레임을 확인하겠습니다.
- **A와 함께 협의할 부분.** `/plan`에 목표 UUID가 없으므로, A 연결부가 Nav2 목표 UUID와 주문 ID·갱신 번호·`routeSeq`·`currentStep`의 대응을 제공할 수 있는지 확인이 필요합니다. 이 대응으로 취소·실패·목표 교체 때 해당 구간의 계획선만 지우는 방안을 제안합니다.

### 9.7 BC-01 §9.6에 대한 B 답 — 늦게 온 경로 거르기와 끝점 기준 (B → C, 참고 A, 2026-12-13)

Nav2 1.3.14 소스와 main `1bc512a` 설정을 읽고 답합니다. **1~3은 코드로 확인한 내용이고, Gazebo 측정 결과는 4에 있습니다.**

**1. 이전 목표의 `/plan`이 새 목표 `EXECUTING` 뒤에 올 수 있는가 → 올 수 있습니다.** §9.5의 「덮어쓴 뒤 오는 경로는 새 목표 것」은 그때 측정한 결과이고 보장은 아닙니다.

- Nav2는 새 목표를 받는 즉시 `EXECUTING`으로 알리고, 실제 교체는 동작 트리의 다음 반복(`bt_loop_duration` 10 ms)에서 합니다. `planner_server`는 이미 시작한 계산을 교체 요청으로는 멈추지 않고(취소만 확인) 끝나면 경로를 냅니다.
- **동작 트리가 다르면 교체되지 않습니다.** 기본 BT로 가는 중에 정밀 도착 BT 목표를 보내면(반대도 같음) `bt_navigator`가 새 목표를 끝내고(`ABORTED`) **옛 목표를 계속 달립니다**(`navigate_to_pose.cpp` `onPreempt`). 그러니 `EXECUTING`을 봤다고 옛 경로를 바로 지우지 말고, 옛 목표가 끝 상태(4·5·6)가 됐는지로 지워 주세요.
- 다만 **지금 A 연결부는 보통 덮어쓰지 않습니다.** 목표 하나의 결과를 받은 뒤 다음 목표를 보냅니다(`vda_connector_node.py` `_navigate`). 시간 초과나 시계 멈춤 때는 취소를 요청만 하고 돌아오므로, 그 직후 새 목표가 오면 겹칠 수 있습니다.

**거르는 방법(별도 식별자 없이, 화면 표시용):** 아래를 모두 만족할 때만 그립니다.

| 조건 | 까닭 |
|---|---|
| 경로 `header.stamp` ≥ 지금 목표의 `goal_info.stamp` | `header.stamp`는 경로 계산을 **시작한** 시각, `goal_info.stamp`는 목표를 받아들인 시각. 둘 다 SIM_TIME. 앞서 시작한 옛 계산이 빠짐 |
| 경로 끝점과 지금 목표의 xy 거리 ≤ 0.05 m | 새 목표를 받은 직후, 교체 전에 시작한 옛 목표 계산은 시각만으로 안 걸러짐 |
| 지금 목표의 상태가 `EXECUTING` | 끝난 목표의 경로를 다시 그리지 않게 |

시각 하나로는 부족하고 끝점까지 같이 보면 표시용으로 충분하다고 봅니다. 같은 자리로 가는 목표가 이어지면(`PRE_CHARGER_1`과 `PRE_PARK`는 좌표가 같음) 끝점으로 구분되지 않지만 그려지는 목적지는 같습니다. **주문 단계와 정확히 묶으려면 A가 목표 UUID 대응을 주어야 합니다**(§9.6 셋째 항목에 동의).

**2. 끝점 오차 기준**

- **도착 오차와 경로 끝점 오차는 다릅니다.** 로봇이 멈추는 허용 오차는 일반 이동 0.25 m·0.25 rad, 정밀 도착(`CELL_1`·`CELL_2`·`SHIP_1`·`SHIP_2`·`CHARGER_1`) 0.05 m·0.05 rad입니다(`amr_nav2_params.yaml`). 이 값은 경로 끝점과 대조할 때 쓰지 마세요.
- **목표에 갈 수 있으면 경로 끝점은 목표 자세와 같습니다.** 그래서 대조 기준은 0.05 m(지도 한 칸)를 제안합니다. 창고 길에서 가장 가까운 연결점 간격 0.15 m(`AISLE_B_L` ─ `PRE_CHARGER_1`)보다 작아 이웃 점과 헷갈리지 않습니다.
- **끝점이 목표와 달라지는 조건:** 목표 칸이 막혀(장애물·금지 구역) 갈 수 없으면 Navfn이 `tolerance` 0.5 m 안에서 갈 수 있는 가장 가까운 점을 끝점으로 씁니다. x·y 각각 ±0.5 m를 찾으므로 최대 약 0.71 m까지 벗어나고, 방향은 목표 방향 그대로입니다. 이때는 위 기준에 안 맞아 그리지 않거나 「목표 막힘」으로 따로 표시해 주세요. 그 안에도 갈 곳이 없으면 경로가 나오지 않습니다.

**3. 경로가 원래 없는 구간.** 창고 설정은 길 그래프 주행(`drive_mode: graph`)이라 통로 연결 하나마다 `navigate_to_pose` 목표를 새로 보냅니다. 셀·출하 줄의 직선 이동(`drive_on_heading`·`backup`)과 제자리 회전(`spin`), 도킹 마지막 구간에는 `/plan`이 없습니다. 이 구간은 `order_route`만 그려 주세요.

**4. Gazebo 측정(2026-12-13).** 창고 설정, main `1bc512a` 주행 파일, 화면·CPU 부하 없음, RTF 0.63. 통로 위 점으로 가는 중에 새 목표를 보내고 시뮬 3 s 동안 관찰했습니다. 위 답과 어긋난 결과는 없었습니다.

| 시험 | 결과 |
|---|---|
| 같은 BT로 덮어쓰기(기본 5번, 정밀 5번) | 10번 모두 옛 목표 `ABORTED`, 새 목표로 바뀜. 새 목표 `EXECUTING` 뒤에 온 옛 경로 **0번** |
| 다른 BT로 덮어쓰기(기본 → 정밀 2번, 정밀 → 기본 2번) | 4번 모두 **새 목표가 `ABORTED`, 옛 목표는 `EXECUTING` 유지.** 옛 경로가 5개씩 더 왔고 `header.stamp`가 새 목표 `goal_info.stamp`보다 0.08~2.96 s **늦음** → 시각만으로는 못 거르고 끝점·상태를 같이 봐야 함 |
| 갈 수 있는 목표의 경로 끝점 | 덮어쓰기 시험의 경로 99개 모두 보낸 목표와 거리 0.000 m |
| 막힌 칸(비용 99 이상)을 목표로 6곳 | 끝점이 0~0.325 m 벗어남(1곳은 목표 그대로) |

**측정으로 확인하지 못한 것:** 같은 BT로 덮어쓸 때 옛 경로가 늦게 오는 경우(10번에서는 안 나왔지만 코드로는 가능하고, 시뮬이 느릴 때는 재지 않음), 끝점이 벗어나는 최대값 0.71 m(코드로 계산한 값).
### 9.8 BC-01 B의 후속 답변에 대한 C 회신 초안 (C → B, 2026-12-13, 미발송)

§9.7의 경로 필터 기준을 화면 표시용으로 수용합니다. 현재 목표가 `EXECUTING`이고, 경로의 `header.stamp`가 목표 수락 시각 이상이며, 경로 끝점과 목표 위치의 xy 거리가 0.05 m 이내일 때 Nav2 계획선을 표시하겠습니다. 경로는 `map` 프레임과 SIM_TIME을 사용하고, 도착 허용 오차 0.25 m/0.05 m를 경로 끝점 필터에 대신 쓰지 않겠습니다. 목표가 막혀 끝점 오차가 기준을 벗어나는 경우는 계획선을 그리지 않고, 주문 경로를 계속 표시하겠습니다.

이 규칙은 표시 적합성을 위한 필터입니다. 같은 좌표를 향하는 목표 사이에서는 경로만으로 주문 단계를 식별할 수 없으므로, 주문 `routeSeq`·`currentStep`과 정확히 연결하려면 A 연결부의 목표 UUID 대응 정보가 필요합니다. 현재 GUI에는 주문 경로 표시와 시험용 Nav2 경로 모의 기능이 있지만, 일반 통합 실행에서 `/plan`·목표 상태를 MQTT로 중계해 위 기준으로 겹쳐 그리는 공동 검증은 완료 기록을 확인하지 못했습니다. A·B와 중계 계약 및 목표 종료 이벤트 연결을 정한 뒤 통합시험 결과를 보충하겠습니다.
