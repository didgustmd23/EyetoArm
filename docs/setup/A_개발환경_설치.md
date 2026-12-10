# A 담당 Python 환경 설치

대상은 WSL2 Ubuntu 24.04, Python 3.12, NVIDIA GPU/CUDA 12.8용 PyTorch를 사용하는 A 담당 환경입니다. ROS·Gazebo와 드라이버가 준비돼 있으면 Python 패키지는 `pip install -r requirements.txt` 한 번으로 설치합니다. Windows D 운영 GUI 환경은 이 가이드의 대상이 아닙니다.

## 1. 시스템 선행조건

- WSL에서 `nvidia-smi`가 동작하는 NVIDIA 드라이버.
- Ubuntu 기본 Python 3.12와 venv/pip. 없으면 `sudo apt install python3.12-venv python3-pip`.
- 실시간 카메라 입력에는 ROS 2 Jazzy의 rclpy·cv_bridge, 시뮬레이션에는 Gazebo·ros_gz·로봇 패키지가 필요합니다. 기존 설치 목록은 [requirements.txt](../../requirements.txt)의 시스템 패키지 주석과 [시뮬레이션 안내](../../simulation/README.md)를 참고합니다. pip가 설치하는 항목이 아닙니다.
- OpenCV 창을 띄우려면 WSLg가 필요합니다. Linux GUI 라이브러리가 없다면 `sudo apt install libgl1 libglib2.0-0`도 필요할 수 있습니다.

## 2. 새 가상환경과 Python 패키지 설치

기존 학습·평가 환경 `.venv`를 변경하지 않도록 새 환경은 별도 경로 `.venv-a`에 만듭니다. 이 문서의 「새 환경」은 `.venv-a`, 「기존 `.venv`」는 그전부터 있던 환경을 뜻합니다. 경로가 이미 있으면 새 이름을 사용하고 덮어쓰지 않습니다. ROS 시스템 Python 패키지를 참조할 수 있도록 `--system-site-packages`를 지정합니다.

```bash
cd ~/EyetoArm
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv-a
source .venv-a/bin/activate
pip install -r requirements.txt
```

2026-11-17 사용자 결정에 따라 **새 환경은 pip OpenCV 4.11.0을 사용**합니다. 기존 `.venv`의 apt OpenCV 4.6 환경과 다르며, 설치 파일 변경만으로 기존 실행 환경이 갱신되지는 않습니다. apt 패키지를 삭제하거나 시스템 Python에 sudo pip로 설치하지 않습니다. 같은 가상환경에 다른 OpenCV 배포판(headless·contrib)을 함께 설치하지 않습니다.

PyTorch는 공식 CUDA 12.8 인덱스에서 `torch==2.11.0+cu128`, `torchvision==0.26.0+cu128`을 설치합니다. CUDA 런타임 관련 Python 패키지 용량이 크므로 디스크 공간과 다운로드 시간이 필요합니다. NVIDIA 드라이버는 별도이며 GPU가 없는 PC나 다른 OS/아키텍처용 구성은 이 파일의 대상이 아닙니다.

## 3. 설치 확인

```bash
python -m pip check
python -c "import sys, cv2, numpy, torch, ultralytics; print(sys.executable); print('OpenCV', cv2.__version__, cv2.__file__); print('NumPy', numpy.__version__); print('torch', torch.__version__, 'CUDA', torch.version.cuda, 'GPU', torch.cuda.is_available()); print('Ultralytics', ultralytics.__version__)"
python -c "import rclpy, cv_bridge; print('ROS imports OK')"
```

예상 버전은 OpenCV 4.11.0, NumPy 1.26.4, torch 2.11.0+cu128, Ultralytics 8.4.211입니다. GPU를 사용하는 PC에서는 `GPU True`를 확인합니다. `cv2.__file__`이 새 가상환경 안을 가리키는지도 확인합니다. ROS import가 실패하면 같은 터미널에서 Jazzy setup을 불러왔는지 확인합니다.

## 4. A 검출 확인 창 실행

```bash
cd ~/EyetoArm
source /opt/ros/jazzy/setup.bash
source .venv-a/bin/activate
export ROS_DOMAIN_ID=42
export YOLO_AUTOINSTALL=false
export YOLO_OFFLINE=1
PYTHONPATH="src${PYTHONPATH:+:$PYTHONPATH}" python scripts/view_live_detection.py \
  --ai-config config/vision/ai_s1_08_live.json --tracking
```

Gazebo와 링크 카메라 브리지는 별도 터미널에서 먼저 실행합니다. ROS의 PYTHONPATH를 유지하도록 `PYTHONPATH=src`만으로 덮어쓰지 않습니다. 현재 S1-08 설정은 저장소에 포함한 [모델 가중치](../../models/vision/s1_08/README.md)를 사용합니다. pip는 가중치를 설치하지 않으며 Git에서 받은 `models/vision/s1_08/best.pt`의 SHA가 설정과 일치해야 합니다. 다른 실험 모델·학습 데이터·학습 출력은 별도 로컬 산출물입니다.

**실행 파일이 쓰는 파이썬.** 실행 파일은 A 인식을 위에서 켠 가상환경이 아니라 저장소 안의 정해진 자리에서 찾은 파이썬으로 띄웁니다.

- 분류 셀(`scripts/c_stack.launch.py`)과 통합 실행 파일(`scripts/integration_stack.launch.py`): `a_python`을 주지 않으면 `<저장소>/.venv/bin/python` → `<저장소>/.venv-a/bin/python` 순서로 찾고, 둘 다 없으면 시작 전에 멈추고 알립니다.
- 다른 자리에 환경을 만들었으면 `a_python:=<환경 경로>/bin/python`으로 직접 줍니다. A 인식 없이 띄우려면 `start_a:=false`를 줍니다.
- 대시보드 실행 파일(`scripts/dashboard_stack.launch.py`)의 A YOLO 검출(`yolo:=true`)은 `<저장소>/.venv-a/bin/python`만 씁니다. 없으면 YOLO만 빼고 알립니다.
- 새 환경 `.venv-a`(OpenCV 4.11)로 분류 셀·통합 실행의 A 인식을 띄우는 것은 아직 확인하지 않았습니다(§5).

## 5. 검증 범위

새 환경은 OpenCV 버전이 달라 기존 apt 환경의 학습·추론·ROS/GUI 시험 결과를 새 환경의 동작 확인으로 취급하지 않습니다. 위 import·CUDA 확인, 저장 입력 검출, ROS 수신·실제 창 표시 순서로 확인합니다. 실제 수행한 검사와 미실행 항목은 변경 보고에 구분해 기록합니다.

## 6. 4~5주차 로봇 실행 기능(담당자 A) 설치·확인

4~5주차에 담당자 A는 로봇 실행 기능(이동 로봇 모델·VDA 5050 로봇 쪽 연결부·배터리)을 맡습니다([계획서 §3 「4~5주차 담당 확정」·§2.8](../architecture/시스템_아키텍처_및_프로젝트_계획.md), A 결정 2026-11-30). 위 1~5절의 비전 환경과 따로, 아래를 설치·확인합니다.

**MQTT(VDA 5050 메시지 중계).** 계획서 §2.5 「물류 연동 통신」과 같습니다.

```bash
sudo apt install -y mosquitto mosquitto-clients python3-paho-mqtt
systemctl is-active mosquitto            # active
mosquitto_sub -t eyetoarm/test -C 1 &    # 다른 창에서 받기
mosquitto_pub -t eyetoarm/test -m hello  # 받는 쪽에 hello가 찍히면 됨
python3 -c "import paho.mqtt; print(paho.mqtt.__version__)"
```

- 시스템 Python에 apt 판으로 설치합니다. 확인한 판: mosquitto 2.0.18, paho-mqtt 1.6.1. pip의 paho-mqtt 2.x 판과는 사용법이 다르므로 A 가상환경(새 환경 `.venv-a`, 기존 `.venv` 모두)에 pip로 따로 설치하지 않습니다.
- 메시지 형식·토픽은 계획서 §2.8.1을 따릅니다.

**이미 설치돼 있는지 확인만 하는 것(ROS 2 Jazzy·Gazebo).** 2026-11-30 이 PC에서 확인한 판입니다(A 작업 기록 #468).

| 항목 | 확인한 판 | 확인 명령 |
|---|---|---|
| Nav2(도킹 서버 `opennav_docking` 포함) | 1.3.13~1.3.14 | `source /opt/ros/jazzy/setup.bash && ros2 pkg list \| grep -E '^(nav2_bringup\|opennav_docking)$'` |
| `slam_toolbox` | 2.8.5 | `ros2 pkg list \| grep '^slam_toolbox$'` |
| `nav2_bringup` | 1.3.14 | 위 Nav2 명령과 같음 |
| Gazebo(gz sim) | 8.15.0 | `gz sim --versions` |

없으면 ROS 2 Jazzy 패키지(`ros-jazzy-…`)로 설치합니다. 패키지 이름은 정할 것입니다.

**이동 로봇 모델 확인.** 저상형 이동 로봇 모델(`simulation/models/amr_lowdeck`, 계획서 §2.8 범위 2번)의 SDF 검사와 시험입니다.

```bash
gz sdf -k simulation/models/amr_lowdeck/model.sdf
python3 -m pytest tests/integration/test_amr_lowdeck_model.py -q
```

`gz sdf -k` 검사는 gz 명령이 있는 WSL에서만 돕니다. Gazebo는 띄우지 않습니다.

**운반 상태 감지(A 결정 2026-12-04) — `laser_filters`는 검토했으나 쓰지 않음, 설치하지 않아도 됩니다.** 이동 로봇이 파레트를 들고 있을 때 자기 파레트 다리를 라이다 스캔에서 지우는 일은 A가 `eyetoarm_amr`에 둘 작은 필터 노드(가안 `scan_footprint_filter`)가 맡습니다. 처음에는 ROS 2 Jazzy 기존 패키지 `laser_filters`(2.0.10)의 다각형 필터 `LaserScanPolygonFilter`를 쓰려 했으나, 실행 파일 `scan_to_scan_filter_chain`에서는 이 필터가 외곽 토픽을 받지 못해(시작 매개변수 범위만 지움) 쓰지 않습니다. 자세한 까닭은 [A 로봇 실행 상세설계](../design/A담당_로봇실행_상세설계.md) §4.1 「운반 상태에 따른 감지」 1번입니다.

- 검토 때 이 PC에 설치한 판: 2.0.10(apt `ros-jazzy-laser-filters`, `2.0.10-5noble.20261105.111804`, 2026-12-04). 이미 설치했으면 그대로 두어도 되고, 새 PC에는 설치하지 않습니다.

## 이력

| 날짜 | 내용 |
|---|---|
| 2026-11-30 | A 결정 2026-11-30: §6 「4~5주차 로봇 실행 기능(담당자 A) 설치·확인」 추가(MQTT 설치, Nav2·`slam_toolbox`·`nav2_bringup`·gz sim 확인, 이동 로봇 모델 확인) |
| 2026-12-04 | A 결정 2026-12-04(「기존 패키지 설치」, 「설치내용 문서에 반영」): §6에 「운반 상태 감지」 소항목 추가(`ros-jazzy-laser-filters` 설치 명령, 확인한 판 2.0.10, 확인 명령, 쓰는 필터 `LaserScanPolygonFilter`) |
| 2026-12-04 | A 결정 2026-12-04(「가로 진행하고 안내문서도 수정해」): §6 「운반 상태 감지」를 「`laser_filters`는 검토했으나 쓰지 않음, 설치하지 않아도 됨」으로 바꿈. 다리 지우기는 A 필터 노드. 설치 명령·확인 명령은 빼고 검토 때 판만 남김 |
| 2026-12-09 | A 결정 2026-12-09: 새 환경 이름 `.venv-a`는 그대로 두고, §4에 「실행 파일이 쓰는 파이썬」(분류 셀·통합 실행 파일은 `.venv` → `.venv-a` 순서로 찾음, `a_python`·`start_a`, 대시보드 YOLO는 `.venv-a`) 추가. §2·§6의 `.venv`·`.venv-a` 문장을 뜻이 분명하게 다듬음 |
