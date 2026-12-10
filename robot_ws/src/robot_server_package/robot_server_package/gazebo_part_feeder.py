"""Gazebo part supply for managed moving-belt sort runs."""
from gz.msgs10.double_pb2 import Double
import math
import random
import logging
from pathlib import Path
import subprocess
import time
from uuid import uuid4

from threading import Lock

from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V



# 생성 자리(투입구). #693(A 결정 2026-12-10): 고정 조망 카메라(overview_cam)가 벨트 폭 전체(x 0.45~0.65)를 보는
# 구간 y −0.515 ~ 0.82 m 바로 안쪽. 시야 계산: 조망 카메라 자세 (1.489, 0.131, 1.04, rpy 0 0.6025 3.1237)
# (sort_warehouse_racks.sdf), 수평 화각 1.0034 rad·960×720, 벨트 윗면 z 0.105. 벨트를 조금이라도 보는 구간은
# y −0.60 ~ 0.915. 예전 y −0.55는 벨트 먼 쪽 일부만 화면에 들었다.
X, Y = 0.55, -0.50
# Model, spawn height in metres.
FEED_SEQUENCE = (
    ("bolt_m3x20", 0.108),
    ("bolt_m6x40", 0.108),
    ("nut_m6", 0.1005),
)

# World-space bin centers and interior half-extents. Bolt bins are rotated 90°
# in sort_cell.sdf, so their X/Y half-extents are swapped from the model frame.
BIN_REGIONS = (
    ((0.55, 0.70), (0.075, 0.055), 1.0),   # orange bin_nut
    ((0.72, -0.05), (0.055, 0.075), 2.0), # blue bin_bolt_a
    ((0.72, 0.17), (0.055, 0.075), 2.0),  # green bin_bolt_b
)
NUT_MODEL = "nut_m6"
NUT_BIN_REGION = BIN_REGIONS[0]    # 주황 상자: 여기서 확인한 너트를 셈(#515, 설계 §9.3 후보 ①)
BIN_FLOOR_Z = 0.003
BIN_TOP_Z = 0.075
# 정리 영역 = (가운데 xy, 반폭 xy, 머무는 시간 s, (아래 z, 위 z)). 고정 판은 위 상수 그대로다.
FIXED_CLEAR_REGIONS = tuple((c, h, delay, (BIN_FLOOR_Z, BIN_TOP_Z)) for c, h, delay in BIN_REGIONS)
# 상자 자리 표(bin_layout.py)에서 정리 영역을 만들 때의 여유. 고정 상자(0.12 × 0.16, 바닥 0)에서 위 상수와 같다.
CLEAR_WALL_MARGIN_M = 0.005     # 반폭 − 0.005: (0.06, 0.08) → (0.055, 0.075)
CLEAR_FLOOR_ABOVE_M = 0.003     # 바닥 + 0.003
CLEAR_TOP_BELOW_M = 0.005       # 윗면 − 0.005: 0.08 → 0.075
BOLT_CLEAR_DELAY_S = 2.0
SPAWN_ATTEMPTS = 3       # #503 P6 (A decision): failed creates of one part before it is skipped
SPAWN_RETRY_S = 1.0      # 실패한 생성을 다시 해 보기까지 기다리는 시뮬 시간(s, #690 전에는 실제 시간)
# 기본 공급 간격(시뮬 s, A 결정 2026-12-10, #695 Gazebo 회차·창고 월드·벨트 0.012 m/s). 부품 셋 중 둘이 볼트라 볼트는
# 간격의 1.5배마다 온다. 8.0·6.5 s는 놓친 볼트 0, 5.33 s는 3개를 놓쳤다(팔의 목표 완료 간격 약 8.5 s에 여유가 없음).
SUPPLY_INTERVAL_S = 6.5
LOG = logging.getLogger(__name__)

# 나감 선(#693, A 결정 2026-12-10). 벨트 위 부품이 이 y를 지나면 화면 밖으로 나간 것으로 보고 세고 지운다.
# 조망 카메라가 벨트를 조금이라도 보는 끝(y 0.915, 위 시야 계산)보다 바깥이라 지우는 순간이 어느 카메라에도 안 찍히고,
# 링크 카메라 대기 시야 끝(0.52)·B 집는 구간 끝(0.45)·팔이 닿는 한계(|y| ≤ 0.51, config/robot/frames.yaml)보다 멀다.
# 벨트가 이보다 짧은 월드(sort_cell 원판, 벨트 끝 y 0.63)에서는 부품이 여기까지 오지 않아 예전처럼 너트 상자로 떨어진다.
EXIT_Y_M = 0.95
# 「벨트 위에 놓임」 판정. 벨트 가운데 x 0.55·폭 0.20(frames.yaml belt), 윗면 z 0.100, 부품 중심은 0.1005~0.108에 놓임.
# 팔이 든 부품은 들기 확인(2.5 cm, gazebo_sort_executor 들기 확인) 뒤라 위 한계를 넘으므로 지우지 않는다.
BELT_X_RANGE_M = (0.45, 0.65)
BELT_PART_Z_RANGE_M = (0.095, 0.13)
BOLT_MODELS = ("bolt_m3x20", "bolt_m6x40")


def clear_regions(bin_layout=None):
    """정리 영역 목록. 표가 없으면 ``FIXED_CLEAR_REGIONS``(예전 고정 상자 그대로).

    표가 있으면 너트 상자(주황, 고정 자리)와 표의 볼트 상자마다 영역 하나씩이다(#551). C 실행기와 같은 표를 써서
    파레트 상자(바닥 0.10) 안 부품도 지운다. 표 좌표는 base_link 기준이고 팔이 월드 원점에 있으므로 월드 좌표와 같다.
    """
    if bin_layout is None:
        return FIXED_CLEAR_REGIONS
    regions = [FIXED_CLEAR_REGIONS[0]]
    for spot in bin_layout.bins:
        hx, hy = spot.half_xy_m
        regions.append((spot.center_xy_m, (hx - CLEAR_WALL_MARGIN_M, hy - CLEAR_WALL_MARGIN_M), BOLT_CLEAR_DELAY_S,
                        (spot.floor_z_m + CLEAR_FLOOR_ABOVE_M, spot.top_z_m - CLEAR_TOP_BELOW_M)))
    return tuple(regions)


def gz(*args):
    result = subprocess.run(["gz", *args], capture_output=True, text=True,
                            timeout=10, check=True)
    return result.stdout


class InletMonitor:
    def __init__(self):
        self.parts = {}
        self.lock = Lock()
        self.received = None
        self.stamp_ns = None   # 마지막 자세 메시지(Pose_V 헤더)의 SIM_TIME. BinCount 시각에 씀(#515)
        self.sim_ns = None     # 부품 유무와 상관없이 마지막 자세 메시지의 SIM_TIME. 공급 간격 시계(#690)
        self.node = Node()
        if not self.node.subscribe(Pose_V, "/world/sort_cell/pose/info", self.on_poses):
            raise RuntimeError("Cannot subscribe to Gazebo pose/info")

    def on_poses(self, message):
        """자세 메시지를 받은 시각은 부품이 없어도 남긴다(#656).

        시작 부품이 없는 월드(창고 월드 등)에서는 부품 없는 메시지만 오므로, 이 시각을 남기지 않으면
        `clear()`가 「메시지를 못 받음」과 구분하지 못해 첫 부품을 영영 만들지 않는다.
        부품 위치와 그 시각(stamp_ns)은 부품이 실린 메시지에서만 바꾼다(위치가 온 메시지의 시각, #515).
        """
        positions = {p.name: (p.position.x, p.position.y, p.position.z)
                     for p in message.pose if p.name.startswith(("part_", "feed_test_"))}
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nsec

        with self.lock:
            self.received = time.monotonic()
            self.sim_ns = stamp_ns

            if positions:
                self.parts.update(positions)
                self.stamp_ns = stamp_ns

    def clear(self, previous):
        """투입구가 비어 다음 부품을 만들어도 되는지.

        자세 메시지를 한 번도 못 받았거나 2 s 넘게 끊겼으면 False. 메시지는 오는데 아는 부품이 하나도 없으면
        투입구가 빈 것으로 보고 True(#656). 직전에 만든 부품이 아직 안 보이면 False.
        """
        with self.lock:
            if self.received is None or time.monotonic() - self.received > 2:
                return False
            if previous and previous not in self.parts:
                return False
            return all(abs(x - X) > 0.06 or abs(y - Y) > 0.06 or z > 0.17
                       for x, y, z in self.parts.values())

    def sim_now_ns(self):
        """Gazebo 시뮬 시각(ns). 자세 메시지를 아직 못 받았으면 None(#690)."""
        with self.lock:
            return self.sim_ns

    def forget_parts(self):
        """알던 부품 위치를 모두 버린다(#690 시뮬 되감김). 남은 부품은 다음 자세 메시지에서 다시 채워진다.

        리셋·재시작으로 사라진 부품이 투입구에 남은 것으로 보여 `clear()`가 계속 False가 되는 것을 막는다.
        """
        with self.lock:
            self.parts.clear()

    def snapshot(self):
        with self.lock:
            return dict(self.parts)

    def snapshot_stamped(self):
        """위치들과 그 위치가 온 자세 메시지의 SIM_TIME(ns, 첫 메시지 전에는 None)."""
        with self.lock:
            return dict(self.parts), self.stamp_ns


class GazeboPartFeeder:
    # 정리 영역. 표를 받으면 __init__에서 바꾼다(클래스 값은 고정 판, #551).
    clear_regions = FIXED_CLEAR_REGIONS

    def __init__(self, root, speed=0.012, interval=SUPPLY_INTERVAL_S, bin_layout=None):
        self.models = Path(root) / "simulation" / "models"
        for model, _ in FEED_SEQUENCE:
            if not (self.models / model / "model.sdf").is_file():
                raise FileNotFoundError(model)
        self.clear_regions = clear_regions(bin_layout)
        self.inlet = InletMonitor()
        self.belt = self.inlet.node.advertise("/model/conveyor/link/link/track_cmd_vel", Double)
        self.speed = speed
        self.interval = interval
        self.run = uuid4().hex
        self.index = 0
        self.previous = None
        self.next_spawn = 0.0        # 다음 부품을 만들 시뮬 시각(s, #690). 0이면 첫 부품은 바로
        self.last_sim_s = None       # 공급 판단 때 마지막으로 본 시뮬 시각. 되감김 확인용(#690)
        self.waiting_for_clock = False  # 시뮬 시각 없음 경고를 한 번만 남기려고(#690)
        self.bin_entered = {}
        self.spawn_failures = 0  # failed creates of the current index (#503 P6)
        self.spawned = {}        # 만든 부품마다 이름 -> 모델(#515: 여기서는 너트만 셈)
        self.nut_counted = set() # 이미 알린 너트. 지우기가 실패해도 두 번 세지 않게(#515)
        self.nut_arrivals = []   # C 실행 관리자가 아직 가져가지 않은 (이름, SIM_TIME ns)(#515)
        self.exited = set()      # 나감 선을 지나 이미 센 부품. 지우기가 실패해도 두 번 세지 않게(#693)
        self.missed_bolts = {model: 0 for model in BOLT_MODELS}  # 나감 선을 지난 볼트, 종류별(#693)

    def set_running(self, running):
        if not self.belt.publish(Double(data=self.speed if running else 0.0)):
            raise RuntimeError("Gazebo belt command publish failed")

    def _remove(self, name):
        request = f'name: "{name}" type: MODEL'
        try:
            reply = gz("service", "-s", "/world/sort_cell/remove", "--reqtype",
                       "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
                       "--timeout", "5000", "--req", request)
        except (subprocess.SubprocessError, OSError) as exc:
            LOG.warning("Gazebo could not remove expired part %s: %s", name, exc)
            return False
        if "data: true" not in reply:
            LOG.warning("Gazebo refused to remove expired part %s: %s", name, reply.strip())
            return False
        with self.inlet.lock:
            self.inlet.parts.pop(name, None)
        return True

    def tick(self, spawn_enabled=True):
        """Remove sorted parts and spawn the next one when due. Returns None, or after a failed create a
        record {index, model, name, attempt, attempts, skipped, error} (#503 P6): the create is retried
        after SPAWN_RETRY_S and, after SPAWN_ATTEMPTS failures, that part is skipped and the supply goes on."""
        now = time.monotonic()
        snapshot, stamp_ns = self.inlet.snapshot_stamped()
        # Only feeder-created parts are eligible. Start the clock when a part
        # enters a sorting bin, and reset it if the part leaves.
        for name, (x, y, z) in snapshot.items():
            if not name.startswith(f"part_supply_{self.run}_"):
                continue
            if self._past_exit(x, y, z):
                self._exit(name, y, stamp_ns)
                continue
            delay = next((delay for (cx, cy), (hx, hy), delay, (low_z, high_z) in self.clear_regions
                          if abs(x - cx) <= hx and abs(y - cy) <= hy
                          and low_z <= z <= high_z), None)
            if delay is None:
                self.bin_entered.pop(name, None)
                continue
            entry = self.bin_entered.get(name)
            if entry is None or entry[1] != delay:
                entry = (now, delay)
                self.bin_entered[name] = entry
            entered = entry[0]
            if now - entered < delay:
                continue
            self._note_nut(name, x, y, stamp_ns)
            if self._remove(name):
                self.bin_entered.pop(name, None)
                self.spawned.pop(name, None)
                self.nut_counted.discard(name)

        if not spawn_enabled:
            return

        # 공급 간격은 시뮬 시간으로 잰다(#690). 시뮬이 멈추면 공급도 멈추고, RTF가 떨어져도 시뮬 간격은 그대로다.
        sim_now = self._sim_now_s()
        if sim_now is None or sim_now < self.next_spawn or not self.inlet.clear(self.previous):
            return

        model, height = FEED_SEQUENCE[self.index % len(FEED_SEQUENCE)]
        qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
        if model.startswith("bolt_"):
            # Lay the shaft flat, then turn it about the world's vertical axis.
            half_yaw = random.random() * math.pi
            s = math.sin(half_yaw) / math.sqrt(2)
            c = math.cos(half_yaw) / math.sqrt(2)
            qx, qy, qz, qw = -s, c, s, c
        name = f"part_supply_{self.run}_{self.index}"
        sdf = self.models / model / "model.sdf"
        request = (f'sdf_filename: "{sdf}" name: "{name}" '
                   f'pose {{position {{x: {X} y: {Y} z: {height}}} '
                   f'orientation {{x: {qx} y: {qy} z: {qz} w: {qw}}}}}')
        try:
            reply = gz("service", "-s", "/world/sort_cell/create", "--reqtype",
                       "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
                       "--timeout", "5000", "--req", request)
            if "data: true" not in reply:
                raise RuntimeError(f"Gazebo create failed: {reply.strip()}")
        except (subprocess.SubprocessError, OSError, RuntimeError) as exc:
            return self._spawn_failed(model, name, exc, self._sim_after_call(sim_now))

        self.spawn_failures = 0
        self.spawned[name] = model
        self.index += 1
        self.previous = name
        self.next_spawn = self._sim_after_call(sim_now) + self.interval
        return None

    def _sim_after_call(self, sim_before):
        """생성 호출(최대 10 s 막힘)이 끝난 뒤의 시뮬 시각(s). 그사이 시뮬이 흘렀으면 그 시각부터 간격을 잰다.

        호출 전 시각으로 잡으면 느린 실패 뒤 다시 해 보기가 이미 지난 시각이 되어 연달아 나간다(#503 P6 간격이
        사라짐). 새 시각이 없거나 뒤로 갔으면(되감김은 다음 판단에서 다룸) 호출 전 시각을 쓴다.
        """
        ns = self.inlet.sim_now_ns()
        return sim_before if ns is None else max(sim_before, ns / 1e9)

    def _sim_now_s(self):
        """공급 판단에 쓸 시뮬 시각(s). 못 쓰면 None(#690).

        - 자세 메시지를 아직 못 받아 시뮬 시각이 없으면 None. 경고는 그런 상태에 들어설 때 한 번만 남긴다.
        - 시뮬 시각 0은 그대로 쓴다(멈춘 채 시작한 월드의 첫 걸음). 첫 부품은 next_spawn 0이라 바로 나간다.
        - 시뮬 시각이 앞서 본 값보다 뒤로 가면(월드 리셋·Gazebo 재시작) 경고를 남기고, 다음 부품을 지금부터
          간격 하나 뒤로 다시 잡는다. 되감기 전 시각으로 잡은 next_spawn이 남으면 그만큼 공급이 멎기 때문이다.
          알던 부품 위치·직전 부품·상자 머묾도 버린다(사라진 부품 때문에 투입구가 막히지 않게).
        """
        ns = self.inlet.sim_now_ns()
        if ns is None:
            if not self.waiting_for_clock:
                LOG.warning("Part supply waits: no Gazebo sim time yet (no pose/info message)")
                self.waiting_for_clock = True
            return None
        self.waiting_for_clock = False

        now = ns / 1e9
        if self.last_sim_s is not None and now < self.last_sim_s:
            LOG.warning("Gazebo sim time went back from %.3f s to %.3f s; next part due at %.3f s; "
                        "forgetting %d known part poses", self.last_sim_s, now, now + self.interval,
                        len(self.inlet.snapshot()))
            self.next_spawn = now + self.interval
            # 리셋·재시작으로 부품이 사라졌을 수 있다. 옛 위치가 남으면 투입구가 영영 막히거나(직전 부품이 투입구에
            # 있음·아직 안 보임) 상자 정리가 없는 부품을 계속 지우려 하므로, 알던 부품과 기다리던 부품을 버린다.
            # 실제로 남아 있는 부품은 다음 자세 메시지에서 다시 채워진다.
            self.inlet.forget_parts()
            self.previous = None
            self.bin_entered.clear()
        self.last_sim_s = now
        return now

    def _note_nut(self, name, x, y, stamp_ns):
        """#515(설계 §9.3, A 결정 2026-12-01 후보 ①, 시뮬에서만): 주황 상자 안에 정해진 지연 시간만큼 머문 너트
        (지우기 바로 전 확인)를 그 상자 도착으로 본다. 부품마다 한 번만 알린다."""
        (cx, cy), (hx, hy), _delay = NUT_BIN_REGION
        if abs(x - cx) > hx or abs(y - cy) > hy:
            return
        self._count_nut(name, stamp_ns)

    def _count_nut(self, name, stamp_ns):
        """너트 도착을 한 번만 알린다. 상자 확인(#515)과 나감 선(#693)이 같은 길을 써서 두 번 세지 않는다.
        세었으면 True."""
        if self.spawned.get(name) != NUT_MODEL or name in self.nut_counted:
            return False
        self.nut_counted.add(name)
        self.nut_arrivals.append((name, stamp_ns))
        return True

    @staticmethod
    def _past_exit(x, y, z):
        """벨트 위(폭 안·윗면 높이)에 놓인 채 나감 선을 지났는지(#693). 든 부품·벨트 밖 부품은 False."""
        return (y > EXIT_Y_M and BELT_X_RANGE_M[0] <= x <= BELT_X_RANGE_M[1]
                and BELT_PART_Z_RANGE_M[0] <= z <= BELT_PART_Z_RANGE_M[1])

    def _exit(self, name, y, stamp_ns):
        """#693(A 결정 2026-12-10): 나감 선을 지난 부품을 세고 지운다.

        - 너트: 기존 너트 도착 길(`take_nut_arrivals` → C의 BinCount NUT)로 알린다. 창고 판에서는 너트 상자(y 3.07)에
          닿기 전에 지워지므로 이 길이 너트 개수를 잇는다.
        - 볼트: 종류별 「놓침」으로 세고 한 줄 경고를 남긴다(새 토픽 없음).
        세기는 이름마다 한 번. 지우기가 실패하면 `_remove`가 경고를 남기고 다음 판단에서 다시 지운다(세지는 않음).
        """
        model = self.spawned.get(name)
        if name in self.exited and model is None:
            # 이미 지운 부품이 지우기 전에 나간 자세 메시지로 다시 보인 것. 다시 세거나 지우지 않고 위치만 버린다.
            with self.inlet.lock:
                self.inlet.parts.pop(name, None)
            return
        if name not in self.exited:
            self.exited.add(name)
            if model == NUT_MODEL:
                self._count_nut(name, stamp_ns)
                LOG.info("Nut %s passed the exit line (y %.3f > %.2f); counted as a nut bin arrival",
                         name, y, EXIT_Y_M)
            elif model in self.missed_bolts:
                self.missed_bolts[model] += 1
                LOG.warning("Bolt %s (%s) passed the exit line (y %.3f > %.2f) unsorted; missed so far: %s",
                            name, model, y, EXIT_Y_M,
                            ", ".join(f"{m} {n}" for m, n in self.missed_bolts.items()))
            else:
                LOG.warning("Part %s of unknown model %s passed the exit line (y %.3f); removed without counting",
                            name, model, y)
        if self._remove(name):
            # exited는 남긴다(위 「다시 보임」 판단에 씀). 런마다 공급한 부품 수만큼만 쌓인다.
            self.bin_entered.pop(name, None)
            self.spawned.pop(name, None)
            if name == self.previous:
                # 직전 부품이 지워지면 clear()가 「아직 안 보임」으로 보고 공급을 영영 멈춘다(공급을 오래 멈춘 뒤 등).
                self.previous = None

    def take_nut_arrivals(self):
        """지난 호출 뒤 도착한 너트, 오래된 것부터: [(부품 이름, SIM_TIME ns 또는 None)]. C 실행 관리자 타이머가
        부른다(tick과 같은 프로세스·스레드)."""
        arrivals, self.nut_arrivals = self.nut_arrivals, []
        return arrivals

    def _spawn_failed(self, model, name, exc, sim_now):
        """#503 P6: 실패한 생성을 센다. 곧 다시 해 보거나, SPAWN_ATTEMPTS번 실패하면 그 부품을 건너뛴다(그때 다음
        부품은 보통 간격 뒤). sim_now는 이번 판단의 시뮬 시각(s, #690). 실패 기록을 돌려준다."""
        self.spawn_failures += 1
        record = {"index": self.index, "model": model, "name": name, "attempt": self.spawn_failures,
                  "attempts": SPAWN_ATTEMPTS, "skipped": self.spawn_failures >= SPAWN_ATTEMPTS,
                  "error": f"{type(exc).__name__}: {exc}"}
        if record["skipped"]:
            LOG.warning("Gazebo create of %s failed %d times; skipped: %s", name, self.spawn_failures, exc)
            self.spawn_failures = 0
            self.index += 1
            # The skipped part may never appear; the inlet check must not wait for it.
            self.previous = None
            self.next_spawn = sim_now + self.interval
        else:
            LOG.warning("Gazebo create of %s failed (attempt %d of %d): %s", name, self.spawn_failures,
                        SPAWN_ATTEMPTS, exc)
            self.next_spawn = sim_now + SPAWN_RETRY_S
        return record
