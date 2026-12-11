# E 통합 실행 명령 (12/10 통합용)

문서 버전 0.1 · E 작성 · 2026-12-09 · A 요청 E-12 1번(E 쪽)에 대한 답입니다. 다른 담당(A·B·C) 몫은 「확인 필요」로 표시하고, E가 직접 확인한 것과 코드·문서에서 읽은 것을 구분해 적었습니다.

## 1. E 중앙 에이전트 띄우는 명령 (E가 이 컴퓨터에서 확인함, 2026-12-09)

```bash
cd ~/EyetoArm/robot_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash          # colcon build --packages-select central_agent 뒤
ros2 run central_agent agent_node --ros-args \
  -p config_dir:=$PWD/install/central_agent/share/central_agent/config_warehouse \
  -p use_sim_time:=true \
  -p restore:=false
```

| 항목 | 값 | 이유 |
|---|---|---|
| `config_dir` | 창고 판 설정 폴더 `config_warehouse` | D 창고 후보 배치를 읽고 보관 자리·P3·P4가 없음(A 요청 E-20·E-21, 협업 요청서 §9) |
| `use_sim_time` | `true` | 교대 구역 임대 만료는 A 연결부가 시뮬 시간으로 봄(A 요청 E-12 덧붙임). E만 벽시계면 임대가 곧바로 끝나거나 오래 남을 수 있음(A가 코드로 읽어 낸 것) |
| `restore` | `false` | 첫날은 새로 시작. 기본(`true`)은 이전 상태 파일을 복원해 `PAUSED`로 시작함. `false`면 상태 파일을 덮어씀 |

**확인한 것:** 위 명령으로 노드가 떠서 창고 판 배치(`sort_warehouse_racks_v1`, 자리 7개, 구역 `HZ_CELL_1`·`HZ_CELL_2`, 파레트 3개)를 읽고, MQTT에 붙어 `eyetoarm/agent/command`와 `vda5050/v3/eyetoarm/amr_1/state`·`connection`을 구독하고, 첫 tick에서 운전 상태 `OFF`로 시작했습니다(`use_sim_time` 없이 확인).

**2026-12-10 추가 확인:** 가짜 `/clock` 발행기(ROS 2 `rosgraph_msgs/Clock`)로 `/clock`이 없을 때는 대기, 있을 때는 정상 시작해 `OFF`로 도는 것을 확인했습니다. 진짜 Gazebo `/clock`으로는 아직 못 봤습니다.

**주의 — `use_sim_time:=true`는 `/clock`이 와야 시작합니다.** `/clock` 없이 띄우면 「use_sim_time: /clock을 받은 뒤 복원·시작」이라는 한 줄만 찍고 기다립니다(고장이 아님). 그래서 Gazebo(시뮬 시간)를 먼저 띄운 뒤 E를 띄웁니다. 이 경우(`/clock` 받은 뒤 정상 시작)는 이 컴퓨터에 Gazebo가 없어 E가 직접 확인하지 못했습니다.

## 2. 같이 맞출 값

| 항목 | 값 | 상태 |
|---|---|---|
| MQTT 주소·포트 | `localhost:1883` (`agent.yaml`) | E가 확인함. 다른 컴퓨터를 쓰면 `agent.yaml` `mqtt.host`를 바꿔야 함(매개변수로는 못 바꿈) |
| 토픽 | `vda5050/v3/eyetoarm/<serial>/…`, 화면 `eyetoarm/agent/{command,command_reply,status}` | `agent.yaml` 기준 |
| 이동 로봇 이름 | `amr_1` (`agent.yaml` `amr.serials`) | A 연결부의 `serialNumber`와 같아야 함. **확인 필요(A)** |
| `ROS_DOMAIN_ID`·`GZ_PARTITION` | C 스택을 띄운 터미널과 같은 값 | 값은 아직 정해지지 않음. **확인 필요(전원)** |
| 주문 길 토픽(A 요청 E-22, 2026-12-11) | `eyetoarm/amr/amr_1/order_route`, 이동 로봇 연결부 → 화면(E는 읽지 않음), QoS 0, retained, 끄기는 연결부 설정 `order_route_enabled` | A 구현 중, main 반영 전. 형식 판 0.1(A 제안, C와 정함) |
| 한 PC에서 한 벌만 | 가짜 이동 로봇·가짜 분류 팔(`fake_amr`, `fake_bin_counts`, `standalone.launch.py`)을 같이 띄우지 않음 | 진짜와 같은 이름을 씀(하네스 README) |

## 3. 띄우는 순서 (E 제안)

1. MQTT 브로커: `systemctl is-active mosquitto` → `active`
2. Gazebo·C 스택: 기존 `scripts/c_stack.launch.py` 방식(`서버-대시보드 실행.md`). 월드 기본값은 창고 판 `sort_warehouse_racks.sdf`
3. A 이동 로봇 연결부: `eyetoarm_amr.launch.py`에 창고 판 설정(`connector_config:=…vda_connector_warehouse.yaml`, `params_file:=…amr_nodes_warehouse.yaml`) **확인 필요(A)**
4. **E 중앙 에이전트**(위 §1 명령). `/clock`이 나온 뒤
5. 화면(Windows 대시보드)
6. 시작: **E `START` 먼저, 그다음 분류 `START`** (아래 §4)

## 4. 아직 정해지지 않은 것 (통합 전 확인)

요청은 협업 요청서에 올렸습니다: [EA-11](E담당_협업_요청_초안.md#ea-11-1210-통합-실행-c-실행-관리자-설정이동-로봇-연결부-확인-2026-12-09)(A) · EB-02(B) · EC-08(C).

| # | 내용 | 누가 | 근거 |
|---|---|---|---|
| 1 | **C 실행 관리자가 E 표·잠금을 쓰게 켜기.** `c_stack.launch.py`는 C 실행 관리자에 `--logistics`·`--zone-lock-enabled`를 넘기지 않음(2026-12-09 `main`에서 다시 확인, 두 문자열 없음). 이 둘이 꺼져 있으면 분류 팔은 E의 놓을 상자 표를 쓰지 않고 1~3주차 고정 상자 좌표를 씀 | A·C | A 요청 E-12, `sort_manager.py` 인자 |
| 2 | **분류 시작을 누가 하는지.** E `START`는 E 안의 모드만 `RUNNING`으로 바꾸고 C `~/start_run`을 부르지 않음. 그래서 운영자가 화면에서 E `START`와 분류 팔 `START`를 각각 눌러야 함(가) | E·C | A 요청 E-11 |
| 3 | 두 `START`의 순서. E 제안은 **E 먼저**: 분류 팔은 표를 3 s 넘게 못 받으면 새 목표를 `PLACE_TABLE_TIMEOUT`으로 거절하므로(코드), 표가 나오는 E를 먼저 켜는 쪽이 자연스러움. 이 순서 자체는 E가 실제로 돌려 보지 못함 | E·C·A | A `sort_manager.py` 1196~1198행 |
| 4 | B 상자 관측 노드 명령(`--layout`, `--plane-z`)과 E와의 순서 | B | A 요청 E-12 2번 |
| 5 | 통합 월드가 강의실(`sort_classroom.sdf`)인지 창고인지. 창고면 A 연결부도 창고 판 설정이어야 하고, E는 위 `config_warehouse`, 강의실이면 기본 `config`를 씀 | 전원 | A 요청 E-12 3번 |

## 5. 상태 확인과 끄기·다시 켜기

```bash
ros2 run central_agent agent_cmd status --watch        # E 상태 요약(화면 없이)
ros2 run central_agent agent_cmd START                 # 화면과 같은 JSON 명령
mosquitto_sub -t 'eyetoarm/agent/status' -v            # E가 내는 상태(스냅샷)
```

- **끄기:** E 터미널에서 Ctrl+C. 상태 파일(`outputs/central_agent/state.json`)에 저장되고, 진행 중인 로봇 작업은 로봇이 끝까지 합니다.
- **다시 켜기:** `restore`를 주지 않으면(기본 `true`) 상태 파일을 복원해 **`PAUSED`로 시작**합니다. 화면(또는 `agent_cmd RESUME`)에서 `RESUME`을 보내면 이어 갑니다. 새로 시작하려면 `restore:=false`.
- **사건 기록:** `outputs/central_agent/logs/central_agent-<시각>.jsonl`(평가 §10.6 재료).

## 6. 12/10 E 쪽 범위

- 12/10에는 **보관 자리 없이 셀·출하장만** 운반합니다(A 요청 E-21, `config_warehouse`). 파레트는 P1·P2뿐이라 비운 파레트가 같은 셀로 돌아옵니다. 보관 자리와 P3·P4가 정해지면 `config_warehouse`에 다시 넣습니다.
- `SHIP_2` 지나감 규칙은 D 확인(ED-05) 전까지 그대로 둡니다.
- 위 시험은 가짜 이동 로봇·가짜 분류 팔 기준이며, 실제 A 연결부·Gazebo로 돌려 본 적은 없습니다.
