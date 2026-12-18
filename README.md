# EyetoArm

**카메라 영상으로 컨베이어 위 볼트·너트를 인식해 Gazebo의 UR5e가 규격별로 분류하고, 이어서 분류 팔이 채운 상자를 이동 로봇이 옮기는 물류 연동을 붙이는 프로젝트입니다.**

EyetoArm · 5인 팀(A~E) · 5주(3주차 중간 발표, 2026-12-16 최종 발표) · 전체 통합시험 마침(2026-12-15 기준)

![EyetoArm 시연 (Gazebo 시뮬레이션 + D 운영 GUI, 배속 편집)](docs/images/eyetoarm_intro.gif)

## 프로젝트 취지

카메라 좌표계를 로봇 작업 좌표계로 바꾸는 **로봇 비전의 핵심 과정**을 입증합니다. 영상 처리 결과를 실제 설비가 쓸 수 있는 숫자(mm·도)로 만들어 보내는 경험이 목표입니다.

## 달성 목표

- 볼트·너트를 영상에서 검출하고 볼트 규격을 판정
- 평면 캘리브레이션으로 px → mm 좌표 변환
- 가상 로봇이 볼트를 규격별 상자에 넣고 너트를 공통 상자로 보내며, 실제 도착을 확인해 수량을 집계
- 분류 팔이 채운 상자를 이동 로봇이 파레트째 옮기고, 중앙 에이전트가 로봇 상태를 모아 작업을 계획·복구(4~5주차 물류 연동)
- 좌표 패킷을 가상 로봇 TCP 서버로 송신하고 수신 확인

## 프로젝트 범위

| 단계 | 비전 | 로봇 시뮬레이션 |
|---|---|---|
| 1~3주차 · 컨베이어 분류 | 볼트 2규격·너트 1규격 검출(OpenCV 기준선과 AI 분할 후보 비교), 작업대 기준 위치·장축각과 규격 판정 | 벨트 정지 → 정지 확인 → 재검출 → 2지 그리퍼 부착 기반 집기 → 볼트 규격별 상자 투입. 너트는 끝의 공통 상자로 배출. 3주차 중간 발표 |
| 4~5주차 · 물류 연동(중앙 에이전트·상자 운반 이동 로봇·SLAM·Nav2·VDA 5050) | 놓을 상자의 색·위치 찾기(상자가 찼는지는 영상이 아니라 개수 기록으로 판단), 도킹 정렬 확인용 인식, 라이다 SLAM 지도와 저장 지도 위 자기 위치 찾기 | 중앙 에이전트 작업 계획 → VDA 5050 작업 지시 → Nav2 주행·파레트 밑 도킹 → 들어 올려 옮김 → 상태 보고·실패 시 복구. 12/10~12/15 통합 시험, 2026-12-16 최종 발표 |

전체 일정은 **5주 고정**입니다. 볼트 규격별 상자 2개와 너트 공통 상자는 현재 논의안이며, 최종 부품 모델은 M3×20(BOLT_A)·M6×40(BOLT_B) 볼트(축 길이로 구분)와 M6 너트입니다. BOLT_A는 2026-11-20 팀 회의에서 그리퍼 크기 때문에 M6×12에서 M3×20으로 바꿨고, B 규격에는 길이 범위(BOLT_A 17~27 mm, BOLT_B 39~52 mm)와 종류별 기준 높이가 들어가 있습니다. 사람 자세 제어는 2026-11-30 A 결정으로 일정에서 빠졌고, 4~5주차 물류 연동의 미결 사항은 [시스템 계획 §2.8](docs/architecture/시스템_아키텍처_및_프로젝트_계획.md)에 있습니다. 5주 최소 구현안은 Gazebo 부착 기반 시연, 2지 그리퍼 1종, 한 개씩 겹침 없는 공급이며 이는 우선순위 제안입니다. 6D ArUco·PnP, 그리퍼 4종 교체, 움직이는 벨트 위 연속 집기, 실물·마찰 파지, 실제 로봇 구동은 후속 범위입니다. TCP 1.1의 6D 정의는 그대로 유지합니다.

영상 입력은 저장 영상, Gazebo 카메라를 지원하도록 설계했습니다. 입력마다 보정 정보를 따로 관리합니다. 1~3주차 분류 입력은 저장 자료와 Gazebo입니다.

AI 검출은 YOLOv8n-seg 분할 모델 **S1-08**을 운영 모델로 채택했습니다(2026-11-21). 클래스는 볼트·너트 2개이고 볼트 규격은 B가 끝점 길이로 판정합니다. 볼트 양 끝점은 마스크에서 M2 방식으로 뽑습니다. Gazebo 장면에서 약한 자세(가로로 놓인 M3×20 등)를 보강한 재학습 후보(S1-09)는 평가 중이고 채택하지 않았으며, 교체는 미리 정한 합격 기준을 통과한 뒤 결정합니다. Gazebo 자료 없이 실사진만으로 다시 학습한 회전 실험(S1-10a·b·c)은 모두 합격 기준에 못 미쳐 운영에 반영하지 않았습니다([A AI 전처리·학습 보고서](docs/reports/A_AI_전처리_학습_보고서.ipynb) §6.5.1). OpenCV 경로는 기준선으로 남아 있습니다. 상세 기준은 [A 상세설계 §7.1](docs/design/A담당_비전_상세설계.md#71-ai-기반-평면-검출)을 따릅니다.

**담당 흐름(1~3주차 분류).** A가 인식하고, B가 좌표·규격·목표를 계산하며, C가 로봇·그리퍼·벨트를 실행하고, D가 조작·통신·상태를 표시합니다. 별도의 자동운전 모드는 없습니다. GUI에서 `START`하면 C가 준비를 확인하고 A·B 파이프라인을 활성화해 A 검출 → B 계산 → B가 C에 ROS 액션 목표 → C 로봇 실행이 이어지며, 정상 사이클은 부품마다 다시 승인하지 않습니다(A 확정). C는 기존 TCP 서버를 유지하면서 신규 로봇 실행(분류 순서, 단일 실행 관리자 중재, 정지·복구, 분류 목표 액션 서버)을 맡았습니다. 4~5주차에는 담당을 바꿔 맡고 중앙 에이전트 담당 E가 더해졌습니다(아래 「팀 역할과 검증」). 지금 구현과 시험 결과는 아래 「구현 상태」를 봅니다.

## 시스템 구성

D 운영 GUI는 **Windows**, A·B·C·E와 ROS 2·MoveIt 2·Nav2·Gazebo는 **WSL2**에서 실행합니다(A 확정). 아래 그림은 main 현재 구현(창고 통합 실행)의 개요입니다. 바깥 영역은 실행 자리(Gazebo 시뮬레이션 / WSL2 ROS 2 / Windows 대시보드 / MQTT 브로커), 안쪽 점선 영역은 기능(분류 셀 / 물류 운반 / 관제)이고, 상자마다 4~5주차 담당자(A~E)를 적었습니다. 「C 분류 실행」처럼 이름 앞 글자는 1~3주차 부품 이름입니다. 프로세스·통로 구성도와 미결 사항은 [시스템 계획 §2.1](docs/architecture/시스템_아키텍처_및_프로젝트_계획.md#21-시스템-아키텍처-v11), 데이터 흐름과 근거는 [§2.1.1](docs/architecture/시스템_아키텍처_및_프로젝트_계획.md#211-구현-구성도와-데이터-흐름-v18-2026-11-25-main-735d514-기준)을 기준으로 합니다.

![EyetoArm 시스템 개요 (main 기준, Archify)](docs/images/system_overview.svg)

[대화형 구성도 보기](https://didgustmd23.github.io/EyetoArm/images/system_overview.html) (저장소 파일: [system_overview.html](docs/images/system_overview.html))

그림 원본 정의는 [docs/images/system_overview.archify.json](docs/images/system_overview.archify.json)(Archify, main `f0a5ea1` 기준)입니다. 기준 구성은 창고 통합 실행(`scripts/integration_stack.launch.py` 기본값)이며, MQTT 브로커와 D 대시보드는 이 실행이 띄우지 않아 따로 띄웁니다. 사람 자세 제어는 설계 기록이라 그림에서 뺐습니다(A 결정 2026-11-30). C TCP 서버는 1.1·1.2를 같은 포트(47090)에서 받습니다.

- **자동 분류:** 목표는 GUI를 거치지 않고 B→C ROS 액션으로 전달합니다. C가 목표를 검증·계획·실행·취소하고 결과를 책임집니다.
- **GUI 명령:** C TCP 서버는 TCP 1.1 수동 이동과 TCP 1.2 분류 제어를 같은 포트에서 지원합니다. 대시보드에서 `--tcp-version 1.2`를 선택하면 START·STOP·E-STOP·RECOVER를 ROS 관리 실행 서비스에 전달합니다. `STOP` 접수 응답과 정지 완료 상태는 구분되며, E-STOP은 소프트웨어 요청이지 안전 정격 하드웨어 정지 장치가 아닙니다.
- **수동 이동(별도 경로):** GUI에서 사용자가 유효한 목표를 확정하면 TCP 1.1 `MOVE` 1건을 보내고, 서버가 수락해 로봇 베이스 기준 접근 목표를 계산합니다. 정상 진행 상태는 `ACK → PLANNING → MOVING → REACHED`이며 실패 시 `FAILED`입니다. `ACK`는 명령 수락, `REACHED`는 실제 시뮬레이션 끝단이 명령 목표의 위치·방향 허용치 안에 들어왔다는 뜻입니다. 분류 작업 중 수동 `MOVE` 거부 방식은 제안입니다.
- **연결 끊김:** GUI와 TCP 서버 사이 연결이 끊기는 것은 취소나 정지 완료가 아닙니다. 서버가 이미 수락한 작업은 계속 처리하고, 재접속 후 GUI는 `GET_STATUS`로 상태를 확인합니다. 수동 이동 취소는 `CANCEL`, 분류 정지는 `STOP`입니다.
- **영상 표시:** 영상은 로봇 명령 TCP로 보내지 않습니다. C 영상 중계기(`display_relay`, 포트 47092)가 링크 raw·A 검출(detect)·B 중심점(center)과 그리퍼·탑뷰 영상을 Windows GUI로 전달합니다. A 검출 영상은 중계기 입력 포트 47093으로 넘깁니다.
- **운반 주문:** 중앙 에이전트(E, `central_agent`)가 운반 작업을 정해 VDA 5050 3.0 `order`를 MQTT로 이동 로봇 연결부(`eyetoarm_amr`)에 보냅니다. 연결부는 길 그래프를 따라 Nav2로 주행·도킹하고, 들기 노드로 파레트를 붙여 옮긴 뒤 상태를 MQTT로 돌려줍니다. 분류 팔과 이동 로봇은 교대 구역에 들어가기 전에 중앙 에이전트의 구역 잠금(`/central_agent/zone_lock`)을 받습니다.
- **수량:** C는 상자 도착 확인 때마다 상자별 개수(`/c_sort_goal_receiver/bin_count`)를 중앙 에이전트에 보냅니다. 중앙 에이전트는 이 개수로 상자 교체를 판단하고, 지금 놓을 상자 표(`/central_agent/place_table`)를 내 C와 B가 놓을 상자를 정하게 합니다.
- **관제:** 중앙 에이전트는 상태를 MQTT `eyetoarm/agent/status`로 내고 `eyetoarm/agent/command`로 명령을 받습니다. D 대시보드는 `--mqtt-status`를 켤 때만 이 상태를 보고 명령을 보내며, 이동 로봇 연결부가 내는 주문 길(`eyetoarm/amr/+/order_route`)을 받아 물류 지도에 그립니다.

## 개발 환경

A 담당 Python 의존성은 가상환경에서 `pip install -r requirements.txt`로 설치합니다(실시간 AI 실행은 `a_python`을 주지 않으면 저장소 `.venv`, 없으면 `.venv-a`의 Python을 찾아 씁니다. 자세한 것은 아래 설치 안내). ROS·Gazebo·드라이버 선행조건과 설치·확인 절차는 [A 개발환경 설치 안내](docs/setup/A_개발환경_설치.md)를 따릅니다. 새 환경은 pip OpenCV를 사용하며 기존 `.venv`는 유지합니다.

현재 선택한 [S1-08 모델 가중치·실행 안내](models/vision/s1_08/README.md)는 저장소에 포함합니다. 학습 데이터와 전체 학습 출력은 포함하지 않습니다.

| 구분 | 구성 |
|---|---|
| 호스트 | Windows 11(D 운영 GUI), WSL2 Ubuntu 24.04 LTS(A·B·C·E·ROS·Gazebo, Gazebo 창은 WSLg) |
| 로봇 | ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, `ros2_control`, UR5e |
| 영상·GUI | WSL2: Python, OpenCV, NumPy / Windows: PySide6 GUI |
| 통신 | GUI↔C: TCP 프로토콜 `1.1`(수동 이동) 및 `1.2`(실행 제어), UTF-8 줄바꿈 구분 JSON. B→C: ROS 2 액션 `/sort_part`. 중앙 에이전트↔이동 로봇·화면: MQTT(VDA 5050 3.0). 영상은 ROS 2 토픽과 C 영상 중계기로 전달하고 명령 TCP에 넣지 않음 |
| Gazebo 렌더링 | WSL2에서는 `GALLIUM_DRIVER=d3d12`와 `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`로 GPU 렌더링을 씁니다. 없으면 CPU 렌더링이 되어 카메라가 약 6 fps로 떨어집니다. GPU 렌더링에서 Gazebo 메모리가 계속 늘면 `MESA_EXTENSION_OVERRIDE="-GL_ARB_multi_draw_indirect -GL_ARB_draw_indirect"`를 더합니다([A 상세설계 §6](docs/design/A담당_비전_상세설계.md)). 통합 실행(`scripts/integration_stack.launch.py`)과 분류 셀 단독 실행(`scripts/sim_sort_cell.launch.py`)은 인자 `mesa_mdi_workaround`(기본 켬)로 이 Mesa 메모리 누수 우회를 자동으로 넣고, 셸에 값이 이미 있으면 그대로 둡니다. 그 밖의 실행은 각자 실행 환경에서 설정합니다 |

## 실행

저장소 맨 위에서 ROS와 작업공간 환경을 불러온 뒤 실행합니다. C 코드나 Gazebo 서버 변경을 반영하려면 `robot_ws`에서 `colcon build --packages-select robot_server_package ur5e_moveit_config`로 다시 빌드합니다.

```bash
source /opt/ros/jazzy/setup.bash
source robot_ws/install/setup.bash
ros2 launch scripts/c_stack.launch.py gui:=false start_a:=true start_b:=true
```

- `c_stack.launch.py`는 Gazebo 분류 셀, C TCP 서버·영상 중계기, A 실시간 검출(AI 추론은 별도 프로세스), B 목록 처리·중심점 발행을 함께 띄웁니다. 실시간 경로에서는 팔·그리퍼 영역의 오검출 제외가 기본으로 켜집니다.
- **실행 방식 `run_mode`**(기본 `single`): 같은 `ROS_DOMAIN_ID`·`GZ_PARTITION`에 이전 실행에서 남은 Gazebo·노드가 있으면 섞여서 컨트롤러 오류·검출 중단이 납니다.
  - `run_mode:=single`(기본): 시작 전에 같은 도메인·파티션의 남은 Gazebo·노드를 정리(SIGINT → 10초 → SIGTERM → 5초 → SIGKILL)한 뒤 실행합니다. 기본 포트(47090·47092·47093)를 다른 프로세스가 쓰고 있으면 그 프로세스는 끄지 않고 시작을 거부합니다. 다른 도메인·파티션의 실행은 건드리지 않습니다.
  - `run_mode:=multi`: 남은 Gazebo가 있어도 경고만 출력하고 실행합니다(여러 실행을 일부러 함께 띄울 때).
  - 끌 때(Ctrl+C·`kill`·터미널 창 닫기) 이 실행이 띄운 프로세스만 정리합니다. 처리 기록은 `logs/c_stack_guard_<시각>.log`에 남습니다.
  - 예: `ros2 launch scripts/c_stack.launch.py auto_sort:=true`(단일) / `ros2 launch scripts/c_stack.launch.py auto_sort:=true run_mode:=multi`
  - 이 처리는 `c_stack.launch.py`와 `dashboard_up.sh`(`dashboard_stack.launch.py`)에 있습니다. `sim_sort_cell.launch.py`를 단독으로 띄운 뒤에는 `pgrep -af 'eyetoarm_gz_server|gz sim'`으로 남은 Gazebo가 없는지 확인합니다.
- **AI 설정 `ai_config`**(기본: 운영 모델 S1-08에 90° 돌린 추론을 켠 `config/vision/ai_s1_08_axis_m2_viewbias_rot90.json`. 돌린 추론 없이 돌리려면 `config/vision/ai_s1_08_axis_m2_viewbias.json`): 다른 모델로 돌릴 때만 줍니다. 상대 경로는 저장소 맨 위 기준이고, 파일이 없으면 아무것도 띄우지 않고 멈춥니다. 예: `ros2 launch scripts/c_stack.launch.py auto_sort:=true ai_config:=config/vision/ai_s1_09_axis_m2_viewbias.json`
- 컨베이어를 움직이려면 `ros2 run ros_gz_bridge parameter_bridge /world/sort_cell/set_pose@ros_gz_interfaces/srv/SetEntityPose`를 따로 띄웁니다. 모든 터미널의 `ROS_DOMAIN_ID`·`GZ_PARTITION`이 같아야 합니다.
- Windows 대시보드 실행과 외부 PC 연결은 [서버-대시보드 실행](docs/design/서버-대시보드%20실행.md)과 [대시보드 한 번에 실행](docs/design/대시보드_한번에_실행.md)을 따릅니다.
- A 파이프라인 단독 실행(저장 영상·실시간·옵션)은 `scripts/run_pipeline.py --help`와 [A 상세설계](docs/design/A담당_비전_상세설계.md) §3·§6·§9를 봅니다.

### 통합 실행(분류 셀 + 이동 로봇 + 중앙 에이전트)

창고 월드에서 분류 셀, 이동 로봇(생성·Nav2·VDA 연결부), 중앙 에이전트를 한 번에 띄웁니다. 저장소 맨 위에서 실행하며, MQTT 브로커(기본 `localhost:1883`)가 떠 있어야 합니다. A 인식 Python은 저장소 `.venv`, 없으면 위 설치 안내의 `.venv-a`를 쓰고(`a_python:=<경로>`로 바꿀 수 있음), 둘 다 없으면 아무것도 띄우지 않고 멈춥니다. 인식 없이 띄우려면 `start_a:=false`를 줍니다.

```bash
source /opt/ros/jazzy/setup.bash
source robot_ws/install/setup.bash
ros2 launch scripts/integration_stack.launch.py
```

다 뜬 뒤(Nav2 활성화·`/c_sort_goal_receiver/start_run` 서비스 확인) 실행을 시작합니다. launch 자체는 실행을 시작하지 않습니다.

```bash
ros2 run central_agent agent_cmd START
ros2 service call /c_sort_goal_receiver/start_run std_srvs/srv/Trigger
```

D 대시보드(TCP 1.2와 `--mqtt-status`)를 띄웠으면 중앙 START와 분류 START·STOP·E-STOP·RECOVER를 대시보드 버튼으로 해도 됩니다. 2026-12-15 전체 통합시험은 `ros2 launch scripts/integration_stack.launch.py gui:=true run_mode:=single`과 대시보드 버튼으로 진행했습니다.

- **켜고 끄기**: `cell`(분류 셀: `c_stack.launch.py`. 시작 부품은 `start_parts:=`로 빼면 넣지 않음), `amr`(이동 로봇), `agent`(중앙 에이전트)는 기본으로 모두 켜집니다. `gui:=true`면 Gazebo 화면을 띄웁니다. `cell:=false`면 팔·인식·C 없이 월드와 `/clock`만 띄웁니다. `cell:=true`이고 `agent:=true`면 B가 중앙 에이전트의 놓을 상자 표로 놓는 점을 정하도록(`--place-table`) B 색 상자 관측기(`scripts/b_color_bin_observer.py`)도 함께 띄웁니다.
- **인식 로그**: A 인식은 C 연결부로 넘긴 결과·영상을 약 1초에 한 줄(`[C handoff] summary …`)로 요약해 찍습니다. 예전처럼 영상 한 장마다 `[C handoff] kind=RESULT …`·`FRAME …` 줄을 보려면 `log_handoff_frames:=true`를 줍니다(`c_stack.launch.py`도 같은 인자, `run_pipeline.py`는 `--log-handoff-frames`).
- **MQTT**: `mqtt_port`(기본 1883)가 이동 로봇 연결부 설정에 들어가며, 에이전트 설정 폴더(`agent_config_dir`)의 `agent.yaml` 포트와 다르면 아무것도 띄우지 않고 멈춥니다. 자기 PC 안에서만 시험할 때는 `broker:=true mqtt_port:=<포트>`로 127.0.0.1 전용 브로커를 함께 띄우고, 같은 포트를 쓴 에이전트 설정 폴더를 줍니다.
- **에이전트 설정**: `agent_config_dir` 기본값은 창고 판 `robot_ws/src/central_agent/config_warehouse`(D 창고 후보 배치, 운반 파레트 P1·P2와 운반하지 않는 너트 상자 PN, `slots.yaml` 36~39행)입니다. 강의실 판으로 띄우려면 `agent_config_dir:=robot_ws/src/central_agent/config`와 그에 맞는 월드(`world:=`)를 줍니다.
- **격리**: 여러 사람이 한 PC에서 띄울 때는 `ros_domain_id:=<번호> gz_partition:=<이름>`을 줍니다(셸에서 export해도 같음). 시작 전 같은 도메인·파티션의 남은 Gazebo·노드 정리는 `c_stack.launch.py`의 `run_mode`를 그대로 따릅니다.
- **실행 폴더**: `logs/integration_<시각>/`에 이번 실행에 쓴 사본(월드에서 `amr1`을 빼고 C 공급기가 첫 부품을 만들 수 있게 시작 부품을 넣은 사본, 이동 로봇·Nav2·keepout 설정 사본)과 에이전트 상태·사건 기록, C 실행 상태가 남습니다. 원본 설정은 고치지 않습니다.
- **경로 인자**: 지도(`map`), keepout 마스크(`keepout_mask`), 도킹 위치(`docks`), Nav2 설정(`nav2_params`), AMCL 프로필(`amcl_profile`), 이동 로봇 노드 설정(`amr_params`), 연결부 설정(`connector_config`), 경로 그래프(`route_layout`), B 놓는 점 계산용 D 자리 표(`place_layout`, CELL 상자 중심이 C 상자 표 `bin_layout`과 같아야 함)를 바꿔 줄 수 있습니다. 상대 경로는 저장소 맨 위 기준이고, 없는 파일이면 시작 전에 멈춥니다. 전체 목록은 `ros2 launch scripts/integration_stack.launch.py --show-args`로 봅니다.
- **이동 로봇 주행**: 창고 설정(`amr_nodes_warehouse.yaml`)의 길 그래프 주행(`drive_mode: graph`, D 후보 layout)과 출하 칸 내려놓기 확인을 그대로 씁니다. 설정 사본에서는 `route_layout_file`을 저장소 맨 위 기준 절대 경로로 바꿔 넣으므로 다른 폴더에서 띄워도 찾습니다.

#### 통합 실행 측정(수정 전후 비교)

같은 절차로 여러 번 돌려 분류·물류 지표를 비교할 때 씁니다. 한 번은 기동 → 준비 확인(Nav2 활성 줄과 `start_run` 서비스, 300 s 한도) → 중앙 START·분류 START → 시뮬 600 s 동안 사람 개입 없음 → 분류 STOP·중앙 STOP → 종료 순서입니다. Gazebo 화면은 끕니다(화면 부하가 실시간 비율을 흔들기 때문). 측정할 코드는 빌드한 저장소 사본(worktree)으로 따로 두고, 그 사본의 `logs/`가 비어 있어야 시작합니다.

```bash
# 전용 브로커(127.0.0.1:18831)로 한 번: 같은 PC의 다른 MQTT 시험과 섞이지 않음
scripts/integration_measure.sh --broker-port 18831 <worktree> <결과 폴더> <실행 이름>
# 여러 번 잰 결과를 표로(평균·최소·최대)
python3 scripts/integration_metrics.py <결과 폴더1> <결과 폴더2> <결과 폴더3> --md 결과.md --json 결과.json
```

- **선택**: `--broker-port`가 없으면 공용 브로커(`--mqtt-port`, 기본 1883)를 씁니다. 도메인 `--domain`(기본 231, 셸의 값은 쓰지 않음), 시뮬 길이 `--sim-span`(기본 600 s), A 인식 Python `--a-python`, 에이전트 설정 원본 `--agent-config`. 전체는 `--help`로 봅니다.
- **전용 브로커**: launch에 `broker:=true mqtt_port:=<포트>`를 주고, 에이전트 설정 사본(포트만 바꿈)을 `agent_config_dir:=`로 넘기며, 중앙 START·STOP과 MQTT 기록도 같은 포트로 합니다. 그 포트를 이미 누가 쓰면 기동하지 않고 멈춥니다(종료 코드 5). 중앙 에이전트가 START를 받지 못하면 측정을 멈춥니다(종료 코드 6).
- **결과 폴더**: `meta.env`(커밋·도메인·포트·준비·START·STOP 시각, `result`), `launch.log`, `clock.csv`(벽시계 대 시뮬 시각), `home.csv`(팔과 HOME의 거리), `mqtt.jsonl`(그 브로커의 MQTT 전체), `load.log`(PC 부하), `wt_logs/`(그 실행의 분류 사건 기록·에이전트 사건 기록), `leftover.txt`(끝난 뒤 남은 프로세스, 0줄이어야 함).
- **지표**: `integration_metrics.py`는 분류 성공률·목표→상자·목표→HOME 시간, 볼트 보류, 물류 한 바퀴(만재→복귀), 구역 동시 보유, 배터리, 실시간 비율(3분 구간)을 냅니다. 같은 VDA 토픽에 다른 발행자의 상태가 섞이면 「외부 VDA 상태 발행(측정 오염)」으로 셉니다. 0이 아닌 회차는 비교에서 뺍니다.
- PC 부하(`load.log`)가 회차마다 다르면 실시간 비율과 시간 지표가 달라집니다. 같은 PC에서 다른 무거운 작업이 겹친 회차는 따로 표시합니다.

## 팀 역할과 검증

| 담당 | 역할 |
|---|---|
| A | 공통 영상 입력, 카메라 영상 입력·검출·추적·관측 출력(정지 후 재검출 포함), 볼트/너트 데이터·라벨·학습, 통신 시험, 평가 결과 취합 |
| B | 카메라 보정, 좌표 변환, 규격 판정, 파지점·개구폭·목적지 좌표, 작업 범위, 독립 정답 및 오차 평가 |
| C | 기존 TCP 서버 유지, **신규 로봇 실행**: 경로 계획·실행, 그리퍼·벨트 실행, 분류 순서, 실행 피드백(벨트 정지·접촉·부착·보유·상자 도착 확인) 구성·판정과 수량 집계, 단일 실행 관리자 중재(운전 모드 없음), 정지·복구, 분류 목표 액션 서버, 로봇·그리퍼·벨트 모델·실행 구성 |
| D | Windows PySide6 GUI, TCP 클라이언트(수동 `MOVE`와 `START`·`STOP`·`RECOVER`), 송수신 기록, 분류 작업·벨트·그리퍼 상태와 상자별 수량 표시, TCP 명세 개정 제안 초안, 시뮬레이션 외형 자산 |
| E | (4~5주차부터 참가, 교대 없음) **중앙 에이전트**: 분류 팔·이동 로봇 상태 수집, 파레트 등록부와 상자별 개수로 상자 교체(운반) 판단, 지금 놓을 상자 표 발행, 교대 구역 잠금, VDA 5050 작업 지시와 이동 로봇 배정, 멈춤·실패 감지와 복구 결정(분류 팔과는 C 실행 관리자의 서비스·조회로만 말함) |

위 표의 A~D는 1~3주차 담당입니다. 4~5주차 물류 연동은 기능을 내용 이름으로 나누고 담당을 바꿔 맡습니다(담당자 A → 로봇 실행 기능, 담당자 B → 인식·주행 기능, 담당자 C → 통신·화면 기능, 담당자 D → 지도·좌표 기능, 담당자 E → 중앙 에이전트 기능, [시스템 계획 §3](docs/architecture/시스템_아키텍처_및_프로젝트_계획.md)).

분류 정확도·볼트 규격별 정밀도/재현율·상자 투입·누락/중복·너트 도착·처리 시간·정지 복구를 평가합니다. 4~5주차 물류 연동은 운반 성공률·도킹 위치·각도 오차·지시에서 운반 완료까지 시간·복구 성공률·분류 처리량 회귀 등을 지표로 씁니다(시스템 계획 §10.6, 기준값 일부는 정할 것). 정답은 공급 순서표와 독립 측정·시뮬레이터 정답 기록에서 얻습니다. 3주차 말 분류 실행본을 보존하고 중간 발표를 했고, 12/10~12/15 통합 시험을 마쳤으며, 2026-12-16에 최종 발표를 진행합니다. 1~3주차 A→B→C→D 통합 시험 결과와 남은 결함은 [A 통합시험 결과서](docs/design/A담당_통합시험_결과.md)에, 4~5주차 전체 통합시험 결과는 [2026-12-10 보고서](docs/reports/전체_통합시험_2026-12-10.md)와 [2026-12-15 최종 보고서](docs/reports/전체_통합시험_2026-12-15.md)에 있습니다.

## 프로젝트 폴더 구조

```text
EyetoArm/
├── src/eyetoarm/       # Python 애플리케이션
│   ├── common/         # 공통 자료형·유틸리티
│   ├── inputs/         # 저장 영상·ROS 영상·그리퍼 깊이 입력
│   ├── vision/         # A 검출(OpenCV·AI)·끝점·추적·실시간 파이프라인
│   ├── calibration/    # 렌즈·평면 보정 처리(B)
│   ├── transforms/     # 좌표 변환·규격 판정·집기 목표(B)
│   ├── training/       # AI 학습·평가 실행 도구(A)
│   ├── commtest/       # TCP 통신 시험 도구(A)
│   ├── sorteval/       # 분류 결과 취합·판정 도구(A)
│   ├── pendant/        # 수동 조작 보조
│   ├── logistics/      # 물류 지도·좌표 도구(자리 배치·지점 그래프·놓는 목표 계산)
│   └── tcp/            # TCP 패킷·클라이언트 공통 처리
├── robot_ws/src/       # ROS 2 패키지
│   ├── robot_server_package/  # C TCP 서버·영상 중계기·분류 실행 관리
│   ├── eyetoarm_interfaces/   # 공용 메시지·서비스·액션
│   ├── ur5e_moveit_config/    # MoveIt 설정
│   ├── central_agent/         # 중앙 에이전트(E)
│   └── eyetoarm_amr/          # 이동 로봇 쪽 VDA 5050 연결부·배터리·파레트 들기
├── dashboard-client/   # D Windows 대시보드
├── models/vision/      # AI 가중치(운영 S1-08, 평가 후보 S1-09)
├── simulation/
│   ├── worlds/         # Gazebo 분류 셀·창고·강의실 월드
│   ├── models/         # 부품·상자·파레트·이동 로봇·충전소·로봇 외형 자료
│   └── rack_preview/   # 창고 선반·출하대 미리 보기
├── config/
│   ├── calibration/    # 보정 프로파일·B 부품 규격(part_specs.json)
│   ├── vision/         # A 검출·추적·실시간 설정
│   ├── training/       # 학습 설정
│   ├── sources/        # 영상 입력 설정
│   ├── tcp/            # 서버·클라이언트 공통 통신 설정
│   ├── dds/            # 대용량 영상용 DDS 설정
│   ├── gui/            # 대시보드 설정
│   ├── logistics/      # 물류 지도·자리 배치·지점 그래프
│   ├── nav2/           # 이동 로봇 Nav2 설정·도킹 위치
│   └── robot/          # 프레임·작업 범위·좌표 변환·도달 허용치
├── data/
│   ├── samples/        # 공유 가능한 소규모 예제 영상·이미지
│   ├── splits/         # 학습 자료 분할 목록
│   ├── derived/        # 평가·학습용 가공 자료 (Git 제외)
│   └── raw/            # 로컬 촬영 원본 (Git 제외)
├── evaluation/
│   ├── ground_truth/   # 독립 정답·측정 조건
│   ├── results/        # 선별한 평가표·최종 결과
│   └── logistics/      # 물류 지도·좌표 검증 기록
├── scripts/            # 실행(launch·run_pipeline)·시험·평가 보조 스크립트
├── tests/
│   ├── unit/           # 모듈 단위 검증
│   ├── integration/    # TCP·영상·로봇 통합 검증
│   ├── logistics/      # 물류 지도·좌표 도구 검증
│   ├── tcp/            # C TCP 시험 서버·공급기 시험
│   └── support/        # 시험 보조 코드
├── recordings/         # 로컬 녹화 영상 (Git 제외)
├── rosbags/            # 로컬 ROS 2 토픽 기록 (Git 제외)
└── docs/
    ├── architecture/   # 시스템 아키텍처·개발 계획
    ├── design/         # 담당별 상세설계·협업 요청·실행 안내·통합시험 결과
    ├── setup/          # 개발환경 설치 안내
    ├── protocol/       # TCP 규약·스키마·시험 벡터
    ├── reports/        # 전체 통합시험·분석 보고서
    ├── scenarios/      # 물류 연동 흐름 시나리오
    ├── gui-impl/       # D 대시보드 구현 기록
    └── images/         # README 구성도·소개 GIF
```

**구현 상태(2026-12-15).** 창고 통합 실행(`scripts/integration_stack.launch.py`)으로 분류 셀(A 인식 → B 계산 → C 분류 실행), 이동 로봇(Nav2 주행·파레트 들기·VDA 5050 연결부), 중앙 에이전트(상자 교체 판단·놓을 상자 표·교대 구역 잠금)가 함께 돌고, Windows D 대시보드로 조작합니다(사람 자세 제어는 2026-11-30 A 결정으로 일정에서 빠짐). 2026-12-15 전체 통합시험(라이브 4회와 자동 회귀 시험)의 결론은 다음과 같습니다([최종 보고서](docs/reports/전체_통합시험_2026-12-15.md) §1).

- 정상 흐름은 동작합니다. 분류 → 만재 → 파레트 교체 → 출하 → 복귀 → 분류 재개가 이어졌고, 볼트 상한 10개로 돌린 실행에서 교체 세 번, 볼트 63개 분류, 운반 8건 모두 첫 시도 성공이었습니다.
- 가장 큰 문제는 비상 정지 뒤 복구입니다. 부품을 쥐고 옮기는 중에 E-STOP을 누르고 바로 `RECOVER`를 누르면 거절됩니다. 보고서 §7.3 순서(`STOP` 먼저)로는 7번 모두 복구됐지만 횟수가 적어 성공률로 볼 수는 없습니다.
- 두 기준은 미달입니다. 판별부터 HOME까지 8초 이하(잰 값 약 9.0~9.5초)와 실시간 배율 0.90(시작 뒤 0.68~0.73)입니다.
- 시연은 조건부 가능입니다. 볼트 상한은 기본값 10을 쓰고, E-STOP 뒤에는 §7.3 순서를 따르며, E-STOP은 분류 팔과 벨트만 멈추고 이동 로봇은 계속 움직인다는 점을 미리 알립니다.

결과는 모두 적은 횟수의 실행에서 나왔습니다. 기능별 상태와 남은 결함은 위 보고서, 담당별 통합시험 결과서, 각 담당 상세설계를 봅니다.

보정·공유 설정과 최종 평가 자료는 Git으로 관리합니다. 로컬 원본·녹화·rosbag은 각 보관 폴더를 사용하고, 실행 중 생성되는 로그와 임시 결과는 `.gitignore`에 지정된 `logs/`·`outputs/`에 둡니다. 로컬 전용 설정은 `config/*.local.*` 또는 `.env`에 보관합니다.

## 설계 문서

전체 문서 구성은 [문서 안내](docs/README.md)를 참고합니다.

- [시스템 아키텍처와 5주 계획](docs/architecture/시스템_아키텍처_및_프로젝트_계획.md)
- [A 담당 비전 상세설계](docs/design/A담당_비전_상세설계.md)
- [A 담당 로봇 실행 상세설계 (4~5주차 물류 연동)](docs/design/A담당_로봇실행_상세설계.md)
- [B 담당 보정·좌표 상세설계](docs/design/B담당_보정_좌표_상세설계.md)
- [C 담당 로봇 서버 상세설계](docs/design/C담당_로봇서버_상세설계.md)
- [D 담당 GUI·TCP 상세설계](docs/design/D담당_GUI_TCP_상세설계.md)
- 4~5주차 물류 연동: [B 담당 인식·주행 상세설계](docs/design/B담당_인식주행_상세설계.md), [C 담당 GUI·물류 통신 상세설계](docs/design/C담당_GUI_상세설계.md), [D 담당 지도·좌표 상세설계](docs/design/D담당_지도_좌표_상세설계.md), [E 담당 중앙 에이전트 상세설계](docs/design/E담당_중앙에이전트_상세설계.md), [E 담당 작업 계획](docs/design/E담당_작업계획.md), [E 통합 실행 명령](docs/design/E담당_통합_실행_명령.md), [물류 연동 시나리오](docs/scenarios/README.md)
- 컨베이어 분류(1~3주)·사람 자세 제어(설계 기록, 일정에서 빠짐)·그리퍼·로봇 실행의 기능 상세는 2026-11-11에 별도 문서를 없애고 시스템 계획 §2.6·§2.7과 A §13·B §15·C §16~§18·D §A.11에 통합했습니다.
- [TCP 패킷 정의서](docs/protocol/TCP_프로토콜_명세서.md), [요청·응답 JSON 스키마와 시험 벡터](docs/protocol/)
- 담당 간 협업 요청: [A](docs/design/A담당_협업_요청_초안.md)·[B](docs/design/B담당_협업_요청_초안.md)·[C](docs/design/C담당_협업_요청_초안.md)·[D](docs/design/D담당_협업_요청_초안.md)·[E](docs/design/E담당_협업_요청_초안.md)
- 통합시험 결과: [A 통합시험 결과서](docs/design/A담당_통합시험_결과.md)(1~3주차 분류), [D 담당 통합시험 결과](docs/design/D담당_통합시험_결과.md), [E 담당 통합 실행 기록·결함 목록](docs/design/E담당_통합시험_결과.md), 전체 통합시험 [2026-12-10](docs/reports/전체_통합시험_2026-12-10.md)·[2026-12-15 최종](docs/reports/전체_통합시험_2026-12-15.md)

메시지 필드, 응답 구분, 재전송·취소·복구의 세부 규칙은 TCP 패킷 정의서를 기준으로 합니다.
