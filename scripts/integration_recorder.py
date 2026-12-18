"""통합 실행 측정 도구(scripts/integration_measure.sh가 부름). 제품 코드가 아니라 측정 절차의 도구다.

    python3 scripts/integration_recorder.py record <출력 폴더>
    python3 scripts/integration_recorder.py port-free <포트>
    python3 scripts/integration_recorder.py agent-config <원본 설정 폴더> <사본 폴더> <포트>

- record: /clock(시뮬 시각 대 벽시계)과 팔 HOME 거리(/joint_states)를 CSV로 남긴다. SIGINT·SIGTERM에 파일을 닫고 끝난다.
  - clock.csv: wall_s,sim_s. /clock을 받을 때마다가 아니라 벽시계 0.2 s마다 한 줄(부하를 줄임).
  - home.csv: sim_s,wall_s,dev_rad. UR5e 관절 6개와 HOME(0, −1.57, 1.57, −1.57, −1.57, 0)의 최대 차(rad).
    벽시계 0.05 s마다 한 줄. 시각은 joint_states 머리말(시뮬 시각)이다.
- port-free: 127.0.0.1의 그 포트에 이미 누가 받고 있으면 종료 코드 1(전용 브로커를 띄우기 전 검사).
- agent-config: 중앙 에이전트 설정 폴더(agent.yaml·slots.yaml·thresholds.yaml) 사본을 만들고 agent.yaml의 mqtt.port만
  바꾼다(주석 유지). slots.yaml의 상대 경로 layout_file은 원본 폴더에서 위로 찾아 절대 경로로 바꾼다(사본 폴더에서는
  못 찾으므로). launch는 에이전트 설정의 포트가 mqtt_port와 다르면 멈추므로 전용 브로커 측정에 필요하다.

rclpy는 record에서만 불러온다(나머지와 시험은 ROS 없이 돈다).
"""
import json
import re
import signal
import socket
import sys
import time
from pathlib import Path

import yaml

HOME_RAD = {"shoulder_pan_joint": 0.0, "shoulder_lift_joint": -1.57, "elbow_joint": 1.57,
            "wrist_1_joint": -1.57, "wrist_2_joint": -1.57, "wrist_3_joint": 0.0}
CLOCK_PERIOD_S = 0.2
HOME_PERIOD_S = 0.05
AGENT_FILES = ("agent.yaml", "slots.yaml", "thresholds.yaml")


def home_deviation_rad(names, positions):
    """관절 이름·값 목록에서 HOME과의 최대 차(rad). 팔 관절 6개 가운데 하나라도 없으면 None."""
    values = dict(zip(names, positions))

    if not all(name in values for name in HOME_RAD):
        return None

    return max(abs(values[name] - target) for name, target in HOME_RAD.items())


class Throttle:
    """벽시계 간격으로 솎는다. 마지막으로 통과한 시각에서 period_s가 지나야 다시 통과."""

    def __init__(self, period_s):
        """간격(s)을 받는다. 처음 한 번은 바로 통과."""
        self.period_s = period_s
        self._last = None

    def due(self, wall_s):
        """이번 시각에 기록할 차례인지 묻는다. 참이면 그 시각을 마지막 기록으로 잡는다."""
        if self._last is not None and wall_s - self._last < self.period_s:
            return False

        self._last = wall_s
        return True

    def peek(self, wall_s):
        """기록 시각을 잡지 않고 차례인지만 본다(조건이 더 남은 경우)."""
        return self._last is None or wall_s - self._last >= self.period_s


def port_free(port, host="127.0.0.1"):
    """그 주소·포트를 지금 쓸 수 있으면 참. 누가 받고 있거나(bind 실패) 연결이 되면 거짓."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.settimeout(1.0)

        # 연결이 되면 누가 받고 있다
        if probe.connect_ex((host, port)) == 0:
            return False

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        # TIME_WAIT만 남은 포트는 쓸 수 있으므로 SO_REUSEADDR(리눅스에서는 받는 소켓이 있으면 그래도 실패)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

        try:
            sock.bind((host, port))
        except OSError:
            return False

    return True


def _set_mqtt_port(text, port):
    """agent.yaml 글에서 최상위 mqtt: 블록의 port: 줄만 바꾼다(주석·나머지 줄 그대로). 없으면 ValueError."""
    lines = text.splitlines(keepends=True)
    in_mqtt = False

    for i, line in enumerate(lines):
        # 들여쓰지 않은 키가 나오면 블록이 바뀐다
        if line and not line[0].isspace() and not line.startswith("#") and line.strip():
            in_mqtt = line.split("#", 1)[0].strip() == "mqtt:"
            continue

        match = re.match(r"^(\s+port:\s*)(\d+)(.*)$", line.rstrip("\n"))

        if in_mqtt and match:
            ending = "\n" if line.endswith("\n") else ""
            lines[i] = f"{match.group(1)}{port}{match.group(3)}{ending}"
            return "".join(lines)

    raise ValueError("agent.yaml에 mqtt: 블록의 port: 줄이 없습니다")


def _absolute_layout(text, src_dir):
    """slots.yaml 글의 상대 경로 layout_file을 원본 폴더에서 위로 찾아 절대 경로로 바꾼다. 못 찾으면 FileNotFoundError."""
    rel = Path(str((yaml.safe_load(text) or {}).get("layout_file", "") or ""))

    if not str(rel) or rel.is_absolute():
        return text

    here = src_dir.resolve()
    found = next((d / rel for d in (here, *here.parents) if (d / rel).exists()), None)

    if found is None:
        raise FileNotFoundError(f"slots.yaml layout_file {rel}을 {src_dir}에서 위로 찾지 못했습니다")

    # 경로에 빈칸·특수 문자가 있어도 YAML로 읽히게 JSON 문자열(큰따옴표)로 쓴다
    return re.sub(r"(?m)^layout_file:[^\n]*$", lambda _m: f"layout_file: {json.dumps(str(found))}", text, count=1)


def agent_config_with_port(src_dir, out_dir, port):
    """에이전트 설정 폴더 사본을 만들고 mqtt.port를 port로 바꾼다. 사본 경로를 돌려준다."""
    src_dir, out_dir = Path(src_dir), Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    agent = _set_mqtt_port((src_dir / "agent.yaml").read_text(encoding="utf-8"), port)

    # 바꾼 결과를 다시 읽어 포트가 맞는지 확인(블록 판정이 틀렸으면 여기서 드러남)
    if int(yaml.safe_load(agent)["mqtt"]["port"]) != int(port):
        raise ValueError("agent.yaml mqtt.port를 바꾸지 못했습니다")

    (out_dir / "agent.yaml").write_text(agent, encoding="utf-8")

    slots = _absolute_layout((src_dir / "slots.yaml").read_text(encoding="utf-8"), src_dir)
    (out_dir / "slots.yaml").write_text(slots, encoding="utf-8")

    (out_dir / "thresholds.yaml").write_text((src_dir / "thresholds.yaml").read_text(encoding="utf-8"),
                                             encoding="utf-8")
    return out_dir


def record(out):
    """/clock·/joint_states 기록기를 돌리고 신호를 받으면 파일을 닫고 끝낸다."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState

    class Recorder(Node):
        """두 토픽을 받아 솎아서 파일에 쓴다(rclpy 한 스레드에서만 씀)."""

        def __init__(self):
            """출력 폴더에 CSV 두 개를 열고 구독을 건다."""
            super().__init__("metrics_recorder")
            self.clock_file = open(out / "clock.csv", "w", buffering=1, encoding="utf-8")
            self.home_file = open(out / "home.csv", "w", buffering=1, encoding="utf-8")
            self.clock_file.write("wall_s,sim_s\n")
            self.home_file.write("sim_s,wall_s,dev_rad\n")
            self.clock_gate = Throttle(CLOCK_PERIOD_S)
            self.home_gate = Throttle(HOME_PERIOD_S)

            self.create_subscription(Clock, "/clock", self.on_clock, 10)
            self.create_subscription(JointState, "/joint_states", self.on_joints, qos_profile_sensor_data)

        def on_clock(self, msg):
            """벽시계 0.2 s마다 시뮬 시각 한 줄."""
            wall = time.time()

            if not self.clock_gate.due(wall):
                return

            self.clock_file.write(f"{wall:.3f},{msg.clock.sec + msg.clock.nanosec * 1e-9:.3f}\n")

        def on_joints(self, msg):
            """팔 관절 6개가 모두 있으면 HOME과의 최대 차를 한 줄."""
            wall = time.time()

            if not self.home_gate.peek(wall):
                return

            dev = home_deviation_rad(msg.name, msg.position)

            if dev is None:
                return

            self.home_gate.due(wall)
            sim = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.home_file.write(f"{sim:.3f},{wall:.3f},{dev:.4f}\n")

        def close(self):
            """파일을 닫는다."""
            self.clock_file.close()
            self.home_file.close()

    out.mkdir(parents=True, exist_ok=True)
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = Recorder()
    stop = {"flag": False}

    def _stop(*_args):
        """신호를 받으면 돌기를 멈추게 한다."""
        stop["flag"] = True

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    try:
        while not stop["flag"]:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


def main(argv=None):
    """하위 명령을 골라 실행하고 종료 코드를 돌려준다."""
    args = list(sys.argv[1:] if argv is None else argv)
    usage = __doc__.split("\n\n")[1]

    if len(args) == 2 and args[0] == "record":
        record(Path(args[1]))
        return 0

    if len(args) == 2 and args[0] == "port-free":
        free = port_free(int(args[1]))
        print(f"port {args[1]}: {'free' if free else 'in use'}")
        return 0 if free else 1

    if len(args) == 4 and args[0] == "agent-config":
        print(agent_config_with_port(args[1], args[2], int(args[3])))
        return 0

    print(usage, file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main())
