"""파레트를 들면 Nav2 로봇 외곽을 파레트 크기로 바꾸는 노드 (B파트 담당자, 인식·주행).

B 상세설계 §3.3, B 협업 요청 BA-02(A 회신·구현: lift/load_state `lifted`).

입력   /amr1/lift/load_state                std_msgs/String JSON {"attached", "pallet_id", "lifted"} (A 들기 노드, TRANSIENT_LOCAL)
출력   /amr1/local_costmap/footprint        geometry_msgs/Polygon
       /amr1/global_costmap/footprint       geometry_msgs/Polygon
       (Jazzy costmap이 실행 중에 받는 토픽. 2026-12-02 `ros2 topic info`로 구독 확인)

  costmap은 이 토픽을 보관하지 않는 방식(VOLATILE)으로 받으므로, 한 번만 보내면 costmap이 늦게 뜨거나
  다시 켜질 때 놓치고 설정 파일 외곽(0.40 x 0.30)으로 돌아감(#276). 그래서 지금 외곽을 REPUBLISH_S마다
  다시 보냄. load_state를 아직 못 받았으면 아무것도 보내지 않음(설정 파일 외곽 그대로).

  attached: true  → 파레트 윗판 0.48 x 0.48 m (base_link가 파레트 가운데, D §6.3)
  attached: false → 몸체 0.40 x 0.30 m (amr_nav2_params.yaml footprint와 같음)
  attached가 없거나 true/false(JSON bool)가 아니면(null = A 「붙음 여부 모름」) 경고하고 지금 외곽을 그대로 둠(#278)

  바꾸는 시점이 lifted가 아니라 attached인 까닭(2026-12-11 통합 logs/integration_20261211_084935): lifted로 바꾸면
  pick 응답 직후 backup이 3 ms 뒤 시작해, 국소 지도가 새 외곽 안(들기 전 찍힌 다리 칸)을 지우기 전에 모의 후진이
  다리 칸을 지나 「Collision Ahead」. 붙음은 도킹 뒤 제자리에서 오고 들기 시간 동안 지도가 여러 번 갱신됨.
  파레트 밑에 붙어 있으면 다리가 이미 외곽 자리에 있으므로 이때부터 큰 외곽이 맞음.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/b_footprint_switcher.py [--ns amr1]
"""
import argparse
import json
import sys

BODY = (0.40, 0.30)      # 로봇 몸체 (계획 §2.8 값 표)
PALLET = (0.48, 0.48)    # 파레트 윗판 (A 상세설계 §4.2, BA-03). 옆폭 0.43은 12/11 Gazebo에서 실제 파레트가 벨트에 닿아 버림
REPUBLISH_S = 1.0        # 지금 외곽을 다시 보내는 주기 (#276)


def rect(size):
    hx, hy = size[0] / 2, size[1] / 2
    return [(hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy)]


def footprint_for(state_json: str):
    """load_state JSON → 외곽 꼭짓점 목록. 읽을 수 없으면 None(바꾸지 않음).

    attached는 JSON bool만 받음: 문자열 "false"를 참으로 보거나 키가 없을 때 작은 외곽으로 가지 않게(#278).
    """
    try:
        attached = json.loads(state_json).get("attached")
    except (ValueError, AttributeError):
        return None
    if not isinstance(attached, bool):
        return None
    return rect(PALLET if attached else BODY)


def run_ros(ns):
    import rclpy
    from geometry_msgs.msg import Point32, Polygon
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    class Switcher(Node):
        def __init__(self):
            super().__init__("b_footprint_switcher", namespace=ns)
            self.current = None
            self.pubs = [self.create_publisher(Polygon, f"{c}/footprint", 10)
                         for c in ("local_costmap", "global_costmap")]
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, "lift/load_state", self.on_state, latched)
            self.create_timer(REPUBLISH_S, self.publish_current)

        def publish_current(self):
            if self.current is None:
                return
            poly = Polygon(points=[Point32(x=x, y=y, z=0.0) for x, y in self.current])
            for p in self.pubs:
                p.publish(poly)

        def on_state(self, msg):
            fp = footprint_for(msg.data)
            if fp is None:
                self.get_logger().warn(f"load_state를 읽지 못함: {msg.data!r}")
                return
            changed = fp != self.current
            self.current = fp
            self.publish_current()
            if changed:
                self.get_logger().info(f"외곽 → {fp[0][0] * 2:.2f} x {fp[0][1] * 2:.2f} m")

    rclpy.init()
    node = Switcher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--ns", default="amr1", help="로봇 이름공간")
    sys.exit(run_ros(ap.parse_args().ns))
