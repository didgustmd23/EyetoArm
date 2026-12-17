"""VDA `pick`·`drop` 앞뒤에 Nav2 도킹(`dock_robot`)·도킹 풀기(`undock_robot`)를 끼운다. ROS에 의존하지 않는다.

B 협업 요청 BA-01 회신(B 요청서 §9.2, 로봇 실행 상세설계 §4.3·§6.2, #522):
- `pick` 차례: `dock_robot`(그 `pick`이 붙은 node의 dock_id) → 성공하면 도킹 신호(`dock/state`)에 파레트 이름 →
  들기 노드 `pick`. 들기 노드는 `dock_check: topic`으로 그 신호를 보고서야 붙인다.
- `drop` 차례: 들기 노드 `drop` → 도킹 신호 풂(빈 문자열) → `undock_robot` → 다음 node.
- `dock_robot` 실패(성공 아님·오류 코드·시간 초과)는 붙이기 전 실패다. 그 `pick` 동작을 실패로 끝낸다(오류 이름은
  order_runner의 `ACTION_FAILED`, 설명에 Nav2 `error_code`). 자동 재시도 1회 대상이다(§5.2 D8).
- `dock_mode: none`(기본)이면 아무것도 끼우지 않는다(지금 동작 그대로, B의 Nav2 도킹 서버 연결 전).

B 요청 BA-04(A 결정 2026-12-02, #540): `dock_id` = 그 `pick`이 붙은 VDA node의 `nodeId`(D `layout.yaml`
`vda_node_id`, B `config/nav2/docks.yaml`과 같은 이름). 파레트는 자리를 옮겨 다니므로 도킹 위치는 자리마다 고정이다.
설정 `dock_ids`(nodeId → dock_id)는 이름이 다를 때만 쓰는 덮어쓰기다. `loadId`는 붙일 파레트를 고르는 데만 쓴다.

B 요청 BA-05(A 결정 2026-12-02, #540): `undock_robot`이 실패하면 한 번만 다시 부른다(로봇은 직선 후진만 함).
그래도 실패하면 `drop`을 실패로 끝내고(내림·뗌은 끝, 사용자 확인, D8) 로봇을 「파레트 밑에 있음」으로 표시한다
(UnderPallet). 그 동안 새 `order`는 거부한다(파레트 밑에서 돌면 다리에 닿음, B 상세설계 §4.3).

도킹 뒤 들기·내리기 실패(A 결정 2026-12-02 「나」, #551). 붙음 여부는 실패 설명 문자열이 아니라 들기 노드
상태(`lift/load_state`의 `attached`)를 DockPorts.attached로 읽어 정한다.
- `pick` 실패, 파레트가 붙지 않음: 도킹 신호 풂 → `undock_robot`(한 번 재시도, 두 번 실패면 파레트 밑) → pick 실패.
  설명에 「붙이기 전」을 넣는다(E는 붙이기 전 실패만 자동 재시도).
- `pick` 실패, 붙었거나 붙음 여부를 모름: 움직이지 않고 파레트 밑 표시, 도킹 신호는 그대로.
- `drop` 실패: 움직이지 않고 파레트 밑 표시.

충전소 도킹(B 요청 BA-07 수락, A 결정 2026-12-03 「ㄱ」, #558). 충전소도 같은 도킹 서버로 앞으로 들어간다.
- `startCharging` 차례: `dock_robot`(그 action이 붙은 node의 dock_id, BA-04 규칙) → 성공하면 충전 서비스.
  도킹하면 「충전소에 도킹해 있음」(ChargerDock)으로 기억한다. 이미 그 충전소에 도킹해 있으면 다시 도킹하지 않는다.
  node가 없거나 `dock_robot`이 실패하면 충전하지 않고 `startCharging` 실패. 파레트 밑 표시는 하지 않는다
  (충전소는 로봇이 밑으로 들어가는 구조가 아님).
- 충전 서비스 실패: `undock_robot`(2회까지) 하고 실패. 빠져나오기도 실패면 「도킹해 있음」을 그대로 둔다.
- 빠져나오기: 도킹해 있는 동안 새 order가 로봇을 움직이기 전(주행 앞, OrderRunner Ports.before_drive)과
  pick의 `dock_robot` 앞에 `undock_robot`(2회까지). 두 번 실패면 그 order를 실패로 끝낸다(CHARGER_UNDOCK_FAILED).
  새 order는 막지 않으므로 다음 order에서 다시 시도한다. instant action `stopCharging`은 충전만 멈추고 빠져나오지 않는다.

셀 내려놓기 전 도킹(B 요청 BA-08 수락, A 결정 2026-12-03 「나」, #568). 설정 표(`place_dock.poses`)에 있는 자리의 `drop`만:
- `dock_robot`(use_dock_id false, dock_pose = 그 자리 자세, dock_type `place_dock`, 준비 자세로 가지 않음) → 성공하면
  들기 `drop` → 도킹 신호 풂 → `undock_robot`(dock_type `place_dock`, 2회까지, BA-05). dock_type을 채우는 까닭: 도킹 서버가
  다시 켜져 마지막 도킹 종류를 잊어도 도킹 종류가 둘 이상이라 빈 값으로는 못 찾음(BA-08 본문).
- 첫 `dock_robot` 실패 → `undock_robot`(dock_type `place_dock`) 한 번으로 지금 자세에서 직선 후진 → `dock_robot` 한 번 더.
  직선 후진 근거: opennav_docking 1.3.14 `docking_server.cpp` 602~632행(목표 dock_type 우선, 지금 로봇 자세를 기준으로
  준비 자세를 계산), `simple_non_charging_dock.cpp` 135~143행(같은 방향으로 staging_x_offset만큼 뒤, 방향 그대로).
- 후진이 실패하거나 두 번째 `dock_robot`도 실패하면 파레트를 든 채 멈춘다: 들기 `drop`을 부르지 않고 `drop` 실패,
  PLACE_DOCK_FAILED(FATAL)로 새 order 거부, 사용자 확인 서비스(파레트 밑 표시와 같은 clear_under_pallet)로 푼다.
- 표에 없는 자리(출하장 등)·edge의 `drop`은 지금 그대로(도킹 없이 drop → undock 빈 dock_type).

칸까지 들어가 내려놓기(A 결정 2026-12-09, 길 그래프 주행일 때). DockPorts.enter_slot이 그 자리를 칸까지 들어가는
자리로 받으면(출하 칸, None이 아닌 결과):
- 접근점 → 칸 중심 직선 전진(enter_slot) → 들기 `drop` → 도킹 신호 풂 → 칸 → 접근점 직선 후진(leave_slot).
  `undock_robot`은 부르지 않는다(도킹하지 않았고, 빈 dock_type undock은 지난 도킹 종류로 0.65 m를 더 물러남).
- 들어가기 실패면 들기 `drop`을 부르지 않고 파레트를 든 채 멈춘다(셀 내려놓기 도킹 실패와 같은 PLACE_DOCK_FAILED,
  FATAL). 내린 뒤 나오기 실패면 파레트 밑 표시(UNDER_PALLET). 나오기는 다시 시도하지 않는다(일부 물러난 뒤라
  같은 거리로 다시 가면 지나침).
- 길 그래프 주행이 아니면(enter_slot이 늘 None) 지금 그대로.

바닥 구역 검사(A 결정 2026-12-09). DockConfig.drop_zone이 있고 그 자리가 검사 대상이면, 칸에 들어간 뒤 내리기 전에
로봇 추정 자세(DockPorts.drop_pose)로 파레트 바닥면이 구역 안인지 본다(drop_zone.check_drop). 밖이거나 자세를 모르면
내리지 않고 파레트를 든 채 칸 안에 멈춘다(DROP_OUTSIDE_ZONE, FATAL, clear_under_pallet로 품). 내린 뒤에 보지 않는
이유: 내린 뒤 밖으로 판정돼도 이미 놓여 있어 되돌릴 수 없다. 내리는 동안 로봇은 움직이지 않으므로 자세는 같다.

내려놓기 전 방향 바로잡기(#850). 셀 내려놓기 도킹 성공 뒤, 칸 들어가기 성공 뒤(바닥 구역 검사 전) DockPorts.align을
부른다. 도킹은 거리만 보고 끝나 방향이 남고(시뮬 3.8°·1.3°), 파레트는 로봇 방향을 따라 놓이기 때문(drop_align.py).
바로잡기는 내려놓기를 막지 않는다: 못 재거나 못 돌아도 설명만 남기고 전처럼 내린다.

들기·내리기 전 멈춤 기다림(B 요청 BA-20). 도킹 서버는 접촉 순간(아직 밀어 넣는 중) 성공을 돌려주므로, 바로 들기
`pick`을 부르면 로봇이 다 멈추기 전에 붙어 파레트가 진행 방향으로 약 1 cm 밀린다(B 측정 5/5). 들기 노드 `pick`·`drop`
바로 전에 DockPorts.lift_settle로 멈춤을 기다린다(충전소 #732와 같은 방식). 한도를 넘겨도 들기·내리기는 부르고(충전소와
같음), 실패면 설명에 기다림 결과를 붙인다. 넣지 않으면 기다리지 않는다(지금 동작 그대로).
"""
from __future__ import annotations

import copy
import math
import threading
from dataclasses import dataclass, field
from typing import Callable

from eyetoarm_amr import vda_messages as vm
from eyetoarm_amr.drop_zone import DropZone, check_drop
from eyetoarm_amr.order_runner import Outcome, valid_load_id

DOCK_MODES = ('none', 'nav2')
PICK_TYPE = 'pick'
DROP_TYPE = 'drop'
START_CHARGING_TYPE = 'startCharging'
UNDOCK_TRIES = 2                 # 처음 한 번 + 자동 재시도 한 번(BA-05, A 결정 2026-12-02)
# 이 프로젝트가 정한 오류 이름(VDA5050_EN.md 6.6.5.4 표에 로봇이 파레트 밑에 갇힌 경우에 맞는 미리 정한 이름이 없음)
UNDER_PALLET = 'UNDER_PALLET'
CLEAR_HINT = '로봇이 파레트 밑에서 빠져나왔는지 사람이 확인한 뒤 연결부 서비스 clear_under_pallet(std_srvs/Trigger)를 부름'
# 충전소에서 빠져나오지 못해 새 order를 시작하지 못함(#558). UNDER_PALLET처럼 VDA5050_EN.md 6.6.5.4 표에 맞는 미리 정한
# 이름이 없어 이 프로젝트가 정한 이름. 수준 CRITICAL: VDA 6.6.5.1·errorLevel 정의 「지금 order는 이어 갈 수 없지만 새 order는
# 받을 수 있음」. 다음 order에서 다시 빠져나오기를 시도하므로 새 order를 막는 FATAL(UNDER_PALLET)과 다르다.
CHARGER_UNDOCK_FAILED = 'CHARGER_UNDOCK_FAILED'
# 셀 내려놓기 도킹이 (후진 뒤 재시도까지) 실패해 파레트를 든 채 멈춤(#568). UNDER_PALLET처럼 VDA5050_EN.md 6.6.5.4 표에
# 맞는 미리 정한 이름이 없어 이 프로젝트가 정한 이름. 수준 FATAL: VDA 6.6.5.1 「사용자 개입이 필요하고 새 order를 받을 수 없음」
# (파레트를 든 채 셀 앞에 있어 다른 order로 움직이면 벨트·통로에 닿을 수 있음).
PLACE_DOCK_FAILED = 'PLACE_DOCK_FAILED'
PLACE_DOCK_HINT = ('로봇이 파레트를 든 채 셀 자리 앞에 멈춤. 사람이 로봇·파레트 위치를 확인하고 정리한 뒤 '
                   '연결부 서비스 clear_under_pallet(std_srvs/Trigger)를 부름')
SLOT_ENTER_HINT = ('로봇이 파레트를 든 채 칸 앞이나 칸 안에 멈춤. 사람이 로봇·파레트 위치를 확인하고 정리한 뒤 '
                   '연결부 서비스 clear_under_pallet(std_srvs/Trigger)를 부름')
# 칸 안까지 들어갔지만 내려놓을 파레트 바닥면이 출하장 바닥 구역 밖(A 결정 2026-12-09). VDA5050_EN.md 6.6.5.4 표에 맞는
# 미리 정한 이름이 없어 이 프로젝트가 정한 이름. 수준 FATAL: 파레트를 든 채 칸 안에 멈춰 사람이 확인해야 함(PLACE_DOCK_FAILED와 같은 이유)
DROP_OUTSIDE_ZONE = 'DROP_OUTSIDE_ZONE'
DROP_ZONE_HINT = ('로봇이 파레트를 든 채 칸 안에 멈춤(내려놓을 자리가 바닥 구역 밖). 사람이 로봇·파레트 위치를 확인하고 정리한 뒤 '
                  '연결부 서비스 clear_under_pallet(std_srvs/Trigger)를 부름')
DEFAULT_PLACE_DOCK_TYPE = 'place_dock'   # B config/nav2/amr_nav2_params.yaml의 도킹 종류 이름


@dataclass(frozen=True)
class PlacePose:
    """내려놓기 도킹 목표 자세(자리 자세, BA-08). 단위 m·rad."""

    x: float
    y: float
    theta: float
    frame: str = 'map'

    def __post_init__(self):
        """유한한 수와 비어 있지 않은 frame만."""
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                   for v in (self.x, self.y, self.theta)):
            raise ValueError(f'내려놓기 자세는 유한한 수: {self!r}')
        if not _name(self.frame):
            raise ValueError(f'내려놓기 자세 frame이 잘못됨: {self.frame!r}')


@dataclass(frozen=True)
class DockConfig:
    """도킹 방식, nodeId → dock_id 덮어쓰기 표(BA-04), 내려놓기 도킹 자리 표(BA-08)."""

    mode: str = 'none'                                   # 'none' | 'nav2'
    dock_ids: dict[str, str] = field(default_factory=dict)   # 표에 없으면 nodeId 그대로(BA-04)
    place_docks: dict[str, PlacePose] = field(default_factory=dict)   # nodeId → 자리 자세. 표에 있는 자리의 drop만 도킹
    place_dock_type: str = DEFAULT_PLACE_DOCK_TYPE
    drop_zone: DropZone | None = None   # 칸까지 들어가 내릴 때 파레트가 있어야 할 바닥 구역. 없으면 검사 안 함

    def __post_init__(self):
        """모르는 방식이나 비어 있는 이름은 설정 오류."""
        if self.mode not in DOCK_MODES:
            raise ValueError(f'dock_mode는 {DOCK_MODES} 가운데 하나: {self.mode!r}')
        for node_id, dock_id in self.dock_ids.items():
            if not _name(node_id) or not _name(dock_id):
                raise ValueError(f'dock_ids 항목이 잘못됨: {node_id!r} → {dock_id!r}')
        for node_id, pose in self.place_docks.items():
            if not _name(node_id) or not isinstance(pose, PlacePose):
                raise ValueError(f'place_docks 항목이 잘못됨: {node_id!r} → {pose!r}')
        if not _name(self.place_dock_type):
            raise ValueError(f'place_dock_type이 잘못됨: {self.place_dock_type!r}')
        if self.drop_zone is not None and not isinstance(self.drop_zone, DropZone):
            raise ValueError(f'drop_zone이 잘못됨: {self.drop_zone!r}')

    def dock_id_for(self, node_id: str) -> str:
        """그 자리(node)의 dock_id."""
        return self.dock_ids.get(node_id, node_id)


def _join(*notes: str) -> str:
    """빈 설명을 빼고 '; '로 잇는다."""
    return '; '.join(note for note in notes if note)


def _name(value) -> bool:
    """비어 있지 않은 문자열(앞뒤 공백 없음)인지."""
    return isinstance(value, str) and bool(value) and value == value.strip()


class UnderPallet:
    """「파레트 밑에 있음」 표시(BA-05). 빠져나오기가 두 번 실패하면 켜지고, 사용자가 확인 서비스로 끈다.

    #568: 같은 표시를 「파레트를 든 채 셀 앞에 멈춤」(PLACE_DOCK_FAILED)에도 쓴다. 둘 다 로봇이 파레트와 붙어 있거나 밑에
    있어 사람이 확인하기 전에는 움직이면 안 되는 상태라, 새 order 거부·FATAL·확인 서비스가 같다. 오류 이름과 안내만 다르다.

    켜져 있는 동안: 새 order는 거부(order_block), state `errors`에 FATAL 오류 하나(errors).
    FATAL을 고른 근거: VDA5050_EN.md 6.6.5.1 「FATAL = 사용자 개입이 필요하고 새 order를 받을 수 없음」
    (CRITICAL은 새 order를 받을 수 있음). E planner도 FATAL 로봇을 고장으로 보고 일을 주지 않는다.
    값은 메모리에만 둔다(연결부를 다시 켜면 풀림, #540 보고).
    """

    def __init__(self):
        """처음은 꺼짐."""
        self._lock = threading.Lock()
        self._error: dict | None = None

    @property
    def active(self) -> bool:
        """켜져 있는지."""
        with self._lock:
            return self._error is not None

    def mark(self, description: str, references: list[tuple[str, str]],
             error_type: str = UNDER_PALLET, hint: str = CLEAR_HINT) -> None:
        """켠다(이미 켜져 있으면 새것으로). error_type은 UNDER_PALLET, PLACE_DOCK_FAILED, DROP_OUTSIDE_ZONE."""
        err = vm.make_error(error_type, 'FATAL', description, references)
        err['errorHint'] = hint
        with self._lock:
            self._error = err

    def clear(self) -> bool:
        """끈다. 켜져 있었으면 True."""
        with self._lock:
            was, self._error = self._error is not None, None
        return was

    def errors(self) -> list[dict]:
        """state `errors`에 더할 오류(꺼져 있으면 빈 목록)."""
        with self._lock:
            return [copy.deepcopy(self._error)] if self._error is not None else []

    def order_block(self) -> str:
        """새 order를 막는 이유(꺼져 있으면 '')."""
        with self._lock:
            if self._error is None:
                return ''
            if self._error['errorType'] == DROP_OUTSIDE_ZONE:
                return f'파레트를 든 채 멈춤(내려놓을 자리가 바닥 구역 밖), 사용자 확인 전 새 order 받지 않음: {self._error["errorDescription"]}'
            if self._error['errorType'] == PLACE_DOCK_FAILED:
                return f'파레트를 든 채 멈춤(내려놓기 도킹 실패), 사용자 확인 전 새 order 받지 않음: {self._error["errorDescription"]}'
            return f'로봇이 파레트 밑에 있음(빠져나오기 실패), 사용자 확인 전 새 order 받지 않음: {self._error["errorDescription"]}'


class ChargerDock:
    """「충전소에 도킹해 있음」 기억(#558). 도킹 성공 때 켜고, 빠져나오기 성공 때 끈다. 메모리에만 둔다."""

    def __init__(self):
        """처음은 도킹 아님."""
        self._lock = threading.Lock()
        self._node_id = ''
        self._dock_id = ''

    @property
    def dock_id(self) -> str:
        """도킹해 있는 충전소의 dock_id(아니면 '')."""
        with self._lock:
            return self._dock_id

    @property
    def node_id(self) -> str:
        """도킹해 있는 충전소 자리의 nodeId(아니면 '')."""
        with self._lock:
            return self._node_id

    def remember(self, node_id: str, dock_id: str) -> None:
        """도킹함."""
        with self._lock:
            self._node_id, self._dock_id = node_id, dock_id

    def forget(self) -> None:
        """빠져나옴."""
        with self._lock:
            self._node_id, self._dock_id = '', ''


class DockedSlot:
    """로봇이 도킹해 자리에 들어가 있는지(#582 길 그래프 주행의 출발 위치). 도킹 성공 때 그 자리 nodeId, 빠져나오기
    성공 때 ''. 파레트 도킹(pick)·내려놓기 도킹·충전소 도킹 모두 같다. 메모리에만 둔다."""

    def __init__(self):
        """처음은 자리 밖."""
        self._lock = threading.Lock()
        self._node_id = ''

    @property
    def node_id(self) -> str:
        """도킹해 있는 자리 nodeId('' = 아님)."""
        with self._lock:
            return self._node_id

    def set(self, node_id: str) -> None:
        """그 자리에 도킹함."""
        with self._lock:
            self._node_id = node_id

    def clear(self) -> None:
        """빠져나옴."""
        with self._lock:
            self._node_id = ''


def check_lift_dock_mode(dock_mode: str, dock_check: str) -> None:
    """들기 노드 설정 확인: nav2 도킹이면 도킹 확인은 반드시 토픽 방식(조용히 거리 가안으로 돌지 않게)."""
    if dock_mode not in DOCK_MODES:
        raise ValueError(f'dock_mode는 {DOCK_MODES} 가운데 하나: {dock_mode!r}')
    if dock_mode == 'nav2' and dock_check != 'topic':
        raise ValueError(f"dock_mode nav2에서는 dock_check가 'topic'이어야 함(지금 {dock_check!r})")


@dataclass
class DockPorts:
    """밖과 닿는 함수(ROS 액션·토픽, 시험에서 가짜)."""

    dock: Callable[[str], Outcome]        # dock_id → dock_robot 결과
    undock: Callable[[], Outcome]         # undock_robot 결과
    announce: Callable[[str], None]       # 도킹 신호: 도킹된 파레트 이름, 빈 문자열이면 도킹 아님
    node_id: Callable[[], str]            # 지금 실행하는 action이 붙은 nodeId(edge action이면 '', OrderRunner.action_node_id)
    under_pallet: UnderPallet             # 빠져나오기 두 번 실패, 붙은 채 들기 실패, 내리기 실패면 켬(BA-05, #551)
    # 들기 노드가 알린 붙음 상태: True 붙음(어느 파레트든), False 붙지 않음, None 모름(상태를 못 받음·해석 실패).
    # 넣지 않으면 늘 모름 → 들기 실패 때 움직이지 않는 쪽(#551)
    attached: Callable[[], bool | None] = lambda: None
    charger: ChargerDock = field(default_factory=ChargerDock)   # 충전소에 도킹해 있는지(#558)
    slot: DockedSlot = field(default_factory=DockedSlot)        # 도킹해 들어가 있는 자리(#582 그래프 출발 위치)
    # 내려놓기 도킹(BA-08, #568): (자리 자세, dock_type) → dock_robot 결과(use_dock_id false). 내려놓기 표가 있으면 필수
    dock_at: Callable[[PlacePose, str], Outcome] | None = None
    # dock_type을 채운 undock_robot(BA-08). 내려놓기 표가 있으면 필수
    undock_as: Callable[[str], Outcome] | None = None
    # 칸까지 들어가 내려놓기(길 그래프 주행): nodeId → 들어가기 결과, 그 자리가 아니면 None(GraphDriver.enter_slot)
    enter_slot: Callable[[str], Outcome | None] = lambda _node_id: None
    # 내린 뒤 칸에서 접근점으로 나오기: nodeId → 결과, 그 자리가 아니면 None(GraphDriver.leave_slot)
    leave_slot: Callable[[str], Outcome | None] = lambda _node_id: None
    # 칸에 들어가 멈춘 뒤 로봇 추정 자세: ((x, y, yaw) 또는 None, 못 얻은 이유). 바닥 구역 검사에 씀
    drop_pose: Callable[[], tuple[tuple[float, float, float] | None, str]] = lambda: (None, '로봇 자세를 얻는 함수가 없음')
    # 충전소 dock_robot 성공 뒤 로봇이 멈추기를 기다림(#732): 멈췄으면 '', 아니면 설명. 도킹 서버는 접촉 순간(아직
    # 밀어 넣는 중) 성공을 돌려주므로, 바로 충전 서비스를 부르면 배터리 노드가 「움직이고 있음」으로 거부한다.
    # 넣지 않으면 기다리지 않는다(PoseSettler.wait_stopped, 길 그래프 주행일 때 연결부가 넣음)
    charger_settle: Callable[[], str] = lambda: ''
    # 내려놓기 바로 전 방향 바로잡기(#850): nodeId → 설명. 셀 도킹·칸 들어가기 뒤, drop 전에 부른다. 내려놓기를 막지
    # 않는다(못 재거나 못 돌아도 설명만 남기고 내림). 넣지 않으면 하지 않는다(drop_align.align_heading, 연결부가 넣음)
    align: Callable[[str], str] = lambda _node_id: ''
    # 들기 노드 pick·drop 바로 전에 로봇이 멈추기를 기다림(BA-20): 멈췄으면 '', 아니면 설명. 도킹 성공 직후(17 ms) 붙이면
    # 아직 움직이는 로봇과 함께 파레트가 밀린다. 넣지 않으면 기다리지 않는다(make_lift_settle, 길 그래프 주행일 때 연결부가 넣음)
    lift_settle: Callable[[], str] = lambda: ''


def make_lift_settle(settle_s: float, wait_stopped: Callable[[float, float], str], wall_limit_s: float,
                     warn: Callable[[str], None]) -> Callable[[], str] | None:
    """DockPorts.lift_settle에 넣을 함수(BA-20). settle_s 0이면 None(기다리지 않음, 지금 동작 그대로).

    wait_stopped(시뮬 상한 s, 벽시계 상한 s)는 PoseSettler.wait_stopped. 한도를 넘기면 warn으로 한 줄 남기고 설명을 돌려준다.
    settle_s가 음수·NaN·무한이면 ValueError(설정 오류는 시작할 때 드러낸다).
    """
    settle_s = float(settle_s)
    if not 0.0 <= settle_s < math.inf:
        raise ValueError(f'lift_settle_s는 0 이상 유한한 수: {settle_s}')
    if settle_s == 0.0:
        return None

    def settle() -> str:
        """멈춤 기다림 한 번. 못 기다렸으면 경고 한 줄."""
        why = wait_stopped(settle_s, wall_limit_s)
        if why:
            warn(f'들기·내리기 전 정지 기다림 한도 넘음, 그대로 진행: {why}')
        return why

    return settle


RunAction = Callable[[str, str, dict], Outcome]


def _undock_once(ports: DockPorts, dock_type: str = '') -> Outcome:
    """undock_robot 한 번. dock_type이 있으면 그 종류로(BA-08), 없으면 빈 값(서버가 마지막 도킹 종류를 씀). 예외도 실패."""
    try:
        outcome = ports.undock_as(dock_type) if dock_type else ports.undock()
    except Exception as exc:                      # 예외도 실패: 로봇은 파레트 밑일 수 있으니 표시를 건너뛰지 않음
        return Outcome(False, f'undock_robot 예외 {type(exc).__name__}: {exc}')
    if outcome.ok:
        ports.slot.clear()                        # 자리에서 빠져나옴(#582)
    return outcome


def _undock_tries(ports: DockPorts, dock_type: str = '') -> tuple[bool, list[str]]:
    """undock_robot: 실패하면 한 번만 다시(직선 후진만, BA-05). (성공 여부, 실패 설명들)."""
    failures = []
    for _ in range(UNDOCK_TRIES):
        undocked = _undock_once(ports, dock_type)
        if undocked.ok:
            return True, failures
        failures.append(undocked.detail)
    return False, failures


def _leave_charger(ports: DockPorts) -> tuple[bool, str]:
    """충전소에 도킹해 있으면 빠져나온다(2회까지). (빠져나왔거나 도킹 아님, 실패 설명). 성공하면 기억을 지운다."""
    dock_id = ports.charger.dock_id
    if not dock_id:
        return True, ''
    undocked, failures = _undock_tries(ports)
    if not undocked:
        return False, f'충전소 {dock_id}에서 undock_robot {UNDOCK_TRIES}회 실패: {" / ".join(failures)}'
    ports.charger.forget()
    return True, ''


def charger_before_drive(cfg: DockConfig, ports: DockPorts | None) -> Callable[[str], dict | None]:
    """OrderRunner Ports.before_drive에 넣을 함수: 주행 앞에 충전소에서 빠져나온다(#558).

    돌려주는 함수는 실패면 VDA 오류(CHARGER_UNDOCK_FAILED, CRITICAL, 참조 충전소 nodeId), 아니면 None.
    none 방식이면 늘 None(지금 동작 그대로).
    """
    if cfg.mode == 'none' or ports is None:
        return lambda _node_id: None

    def before_drive(node_id: str) -> dict | None:
        """node_id로 주행하기 전."""
        charger_node = ports.charger.node_id
        left, why = _leave_charger(ports)
        if left:
            return None
        refs = [('nodeId', charger_node)] if charger_node else []
        return vm.make_error(CHARGER_UNDOCK_FAILED, 'CRITICAL',
                             f'{why}, {node_id}(으)로 출발하지 않음(다음 order에서 다시 시도)', refs)

    return before_drive


def with_docking(run_action: RunAction, cfg: DockConfig, ports: DockPorts | None) -> RunAction:
    """run_action(서비스, actionType, 매개변수)에 도킹을 끼운 함수. none 방식이면 run_action 그대로."""
    if cfg.mode == 'none':
        return run_action
    if ports is None:
        raise ValueError('dock_mode nav2에는 도킹 함수(DockPorts)가 필요함')
    if cfg.place_docks and (ports.dock_at is None or ports.undock_as is None):
        raise ValueError('내려놓기 도킹 표(place_docks)에는 dock_at·undock_as 도킹 함수가 필요함')

    def run(service: str, action_type: str, params: dict) -> Outcome:
        """pick 앞에 도킹, drop 뒤에 도킹 풀기, startCharging 앞에 충전소 도킹."""
        if action_type == PICK_TYPE:
            return _pick(service, action_type, params)
        if action_type == DROP_TYPE:
            return _drop(service, action_type, params)
        if action_type == START_CHARGING_TYPE:
            return _start_charging(service, action_type, params)
        return run_action(service, action_type, params)

    def _refs(params: dict) -> list[tuple[str, str]]:
        """파레트 밑 오류 참조: 지금 nodeId와 loadId(있을 때만)."""
        node_id = ports.node_id()
        refs = [('nodeId', node_id)] if node_id else []
        load_id = params.get('loadId')
        if isinstance(load_id, str) and load_id:
            refs.append(('loadId', load_id))
        return refs

    def _lift(service: str, action_type: str, params: dict) -> Outcome:
        """동작 서비스(들기 pick·drop, 충전 startCharging). 예외도 실패로 바꾼다(뒤따르는 파레트 밑·빠져나오기 처리를 건너뛰지 않게)."""
        try:
            return run_action(service, action_type, params)
        except Exception as exc:
            return Outcome(False, f'{action_type} 예외 {type(exc).__name__}: {exc}')

    def _attached() -> bool | None:
        """들기 노드 붙음 상태. 읽다가 예외면 모름(None)."""
        try:
            value = ports.attached()
        except Exception:                         # 읽기 실패는 「모름」으로 본다: 움직이지 않는 쪽으로 감
            return None
        return value if isinstance(value, bool) else None

    def _undock(dock_type: str = '') -> tuple[bool, list[str]]:
        """undock_robot(2회까지, BA-05)."""
        return _undock_tries(ports, dock_type)

    def _dock_at(pose: PlacePose) -> Outcome:
        """내려놓기 dock_robot 한 번. 예외도 실패(파레트를 든 채 멈춤 처리를 건너뛰지 않게)."""
        try:
            return ports.dock_at(pose, cfg.place_dock_type)
        except Exception as exc:
            return Outcome(False, f'dock_robot 예외 {type(exc).__name__}: {exc}')

    def _place_dock(node_id: str, params: dict) -> tuple[bool, str]:
        """셀 자리 내려놓기 도킹(BA-08, A 결정 「나」). (도킹했는지, 설명). 실패면 PLACE_DOCK_FAILED를 켠 뒤 돌아온다."""
        pose = cfg.place_docks[node_id]
        dock_type = cfg.place_dock_type

        # 1) 첫 도킹
        first = _dock_at(pose)
        if first.ok:
            ports.slot.set(node_id)
            return True, ''

        # 2) 한 번 물러남: dock_type을 준 undock_robot = 지금 자세에서 직선 후진(재시도 없음)
        backed = _undock_once(ports, dock_type)
        if not backed.ok:
            why = f'첫 dock_robot 실패: {first.detail}; 물러나기(undock_robot {dock_type}) 실패: {backed.detail}'
            return False, _stop_holding(why, params)

        # 3) 다시 도킹(한 번)
        second = _dock_at(pose)
        if second.ok:
            ports.slot.set(node_id)
            return True, f'내려놓기 도킹 재시도 뒤 성공(첫 실패: {first.detail})'
        why = f'dock_robot 2회 실패(사이에 물러남): {first.detail} / {second.detail}'
        return False, _stop_holding(why, params)

    def _stop_holding(why: str, params: dict) -> str:
        """파레트를 든 채 멈춤: PLACE_DOCK_FAILED(FATAL)를 켜고 drop 실패 설명을 돌려준다."""
        ports.under_pallet.mark(f'셀 내려놓기 도킹 실패, 붙인 뒤(파레트 든 채) 멈춤, 내려놓지 않음: {why}',
                                _refs(params), error_type=PLACE_DOCK_FAILED, hint=PLACE_DOCK_HINT)
        return f'drop 안 함(붙인 뒤, 파레트 든 채 멈춤, 사용자 확인, D8): {why}'

    def _slot_move(move: Callable[[str], Outcome | None], node_id: str, what: str) -> Outcome | None:
        """칸 들어가기·나오기 한 번. 그 자리가 아니면 None. 예외도 실패(멈춤·파레트 밑 처리를 건너뛰지 않게)."""
        try:
            return move(node_id)
        except Exception as exc:
            return Outcome(False, f'{what} 예외 {type(exc).__name__}: {exc}')

    def _pick(service: str, action_type: str, params: dict) -> Outcome:
        """도킹 → 도킹 신호 → 들기 pick. 들기 실패면 붙음 상태에 따라 빠져나오거나 파레트 밑 표시(#551)."""
        load_id = params.get('loadId')
        if not valid_load_id(load_id):
            return Outcome(False, f'도킹할 파레트(loadId)가 없거나 잘못됨: {load_id!r}, 도킹·붙이기 안 함')
        node_id = ports.node_id()
        if not node_id:
            return Outcome(False, 'pick이 node에 붙어 있지 않아 도킹할 자리(dock_id = nodeId)를 모름, 도킹·붙이기 안 함')

        # 0) 충전소에 도킹해 있으면 먼저 빠져나옴(첫 node로 주행하지 않는 설정에서, #558)
        left, why = _leave_charger(ports)
        if not left:
            return Outcome(False, f'{why}, 파레트 도킹 안 함(붙이기 전)')

        # 1) dock_robot(dock_id = 그 자리 이름, 실패면 붙이기 전 실패)
        dock_id = cfg.dock_id_for(node_id)
        docked = ports.dock(dock_id)
        if not docked.ok:
            return Outcome(False, f'dock_robot {dock_id} 실패(붙이기 전): {docked.detail}')
        ports.slot.set(node_id)

        # 2) 들기 노드가 볼 도킹 신호
        ports.announce(load_id)

        # 3) 멈추기를 기다린 뒤 붙이기·올림(BA-20). 한도를 넘겨도 붙이고, 실패면 설명에 기다림 결과를 붙인다
        unsettled = _settle()
        picked = _lift(service, action_type, params)
        if picked.ok:
            return picked
        if unsettled:
            picked = Outcome(False, f'{picked.detail}(pick 전 정지 기다림: {unsettled})')

        # 4) 붙었거나 모름: 움직이면 파레트를 끌거나 다리에 닿을 수 있음 → 그대로 두고 사용자 확인
        attached = _attached()
        if attached is not False:
            state = '붙음' if attached else '붙음 여부 모름'
            ports.under_pallet.mark(f'도킹 뒤 pick 실패, 파레트 {state}, 움직이지 않음: {picked.detail}',
                                    _refs(params))
            return Outcome(False, f'pick 실패(파레트 {state}, 움직이지 않음, 파레트 밑, 사용자 확인, D8): '
                                  f'{picked.detail}')

        # 5) 붙지 않음: 도킹 신호 풂 → 빠져나오기 → 붙이기 전 실패로 보고(자동 재시도 대상)
        ports.announce('')
        undocked, failures = _undock()
        if not undocked:
            why = ' / '.join(failures)
            ports.under_pallet.mark(f'pick 실패(파레트 붙지 않음) 뒤 undock_robot {UNDOCK_TRIES}회 실패, '
                                    f'로봇이 파레트 밑에 있음: {why}', _refs(params))
            return Outcome(False, f'pick 실패(파레트 붙지 않음): {picked.detail}; undock_robot {UNDOCK_TRIES}회 실패'
                                  f'(파레트 밑, 사용자 확인, D8): {why}')
        retried = f' (재시도 뒤 성공, 첫 실패: {failures[0]})' if failures else ''
        return Outcome(False, f'pick 실패(붙이기 전, 빠져나옴{retried}): {picked.detail}')

    def _zone_check(node_id: str) -> tuple[str, str]:
        """바닥 구역 검사. (안일 때 덧붙일 설명, 밖이거나 판정 못 할 때 이유). 검사 대상이 아니면 ('', '')."""
        zone = cfg.drop_zone
        if zone is None or node_id not in zone.nodes:
            return '', ''
        try:
            pose, why = ports.drop_pose()
        except Exception as exc:                  # 자세를 못 얻으면 판정 못 함: 안으로 치지 않는다
            pose, why = None, f'{type(exc).__name__}: {exc}'
        if pose is None:
            return '', f'로봇 자세를 몰라 바닥 구역 안인지 판정 못 함: {why}'
        result = check_drop(zone, pose)
        return (f'바닥 구역 검사: {result.detail}', '') if result.inside else ('', f'바닥 구역 검사: {result.detail}')

    def _settle() -> str:
        """들기·내리기 바로 전 멈춤 기다림 한 번(BA-20). 예외도 설명으로만 남긴다(기다리지 않은 예전처럼 진행)."""
        try:
            return ports.lift_settle()
        except Exception as exc:                  # 기다림 실패는 들기·내리기를 막지 않음(충전소 #732와 같은 처리)
            return f'정지 기다림 예외 {type(exc).__name__}: {exc}'

    def _align(node_id: str) -> str:
        """방향 바로잡기 한 번. 예외도 설명으로만 남긴다(내려놓기는 이어 감, 전에도 바로잡지 않고 내렸음)."""
        try:
            return ports.align(node_id)
        except Exception as exc:
            return f'방향 바로잡기 예외 {type(exc).__name__}: {exc}, 그대로 내림'

    def _drop(service: str, action_type: str, params: dict) -> Outcome:
        """(셀 자리면 내려놓기 도킹 →) 들기 drop → 도킹 신호 풂 → undock_robot. drop 실패면 움직이지 않고 파레트 밑 표시(#551).

        칸까지 들어가는 자리(길 그래프 주행)면 칸 들어가기 → 들기 drop → 도킹 신호 풂 → 칸 나오기(undock_robot 없음).
        """
        # 0) 셀 자리: 내려놓기 도킹(BA-08). 실패면 drop을 부르지 않고 파레트를 든 채 멈춤
        node_id = ports.node_id()
        undock_type, docked_note = '', ''
        drive_in = False
        if node_id and node_id in cfg.place_docks:
            docked, docked_note = _place_dock(node_id, params)
            if not docked:
                return Outcome(False, docked_note)
            undock_type = cfg.place_dock_type

            # 0-1) 내려놓기 전 방향 바로잡기(#850): 도킹은 거리만 보고 끝나 방향이 남음
            docked_note = _join(docked_note, _align(node_id))
        elif node_id:
            # 0') 칸까지 들어가는 자리(길 그래프 주행): 곧게 들어감. 실패면 내리지 않고 파레트를 든 채 멈춤
            entered = _slot_move(ports.enter_slot, node_id, '칸 들어가기')
            if entered is not None:
                if not entered.ok:
                    ports.under_pallet.mark(f'칸 {node_id} 들어가기 실패, 붙인 뒤(파레트 든 채) 멈춤, 내려놓지 않음: '
                                            f'{entered.detail}', _refs(params), error_type=PLACE_DOCK_FAILED,
                                            hint=SLOT_ENTER_HINT)
                    return Outcome(False, f'drop 안 함(붙인 뒤, 파레트 든 채 멈춤, 사용자 확인, D8): {entered.detail}')
                ports.slot.set(node_id)
                drive_in, docked_note = True, entered.detail

                # 0'-1) 내려놓기 전 방향 바로잡기(#850): 바닥 구역 검사보다 먼저(돌면 파레트 바닥면이 조금 바뀜)
                docked_note = _join(docked_note, _align(node_id))

                # 0'') 바닥 구역 검사: 내리기 전에 본다. 밖이면 내리지 않고 파레트를 든 채 칸 안에 멈춤
                zone_note, outside = _zone_check(node_id)
                if outside:
                    ports.under_pallet.mark(f'칸 {node_id} 안에서 내려놓지 않음: {outside}', _refs(params),
                                            error_type=DROP_OUTSIDE_ZONE, hint=DROP_ZONE_HINT)
                    return Outcome(False, f'drop 안 함(파레트 든 채 칸 안에 멈춤, 사용자 확인, D8): {outside}')
                if zone_note:
                    docked_note = f'{docked_note}; {zone_note}'

        # 1) 멈추기를 기다린 뒤(BA-20) 내림·떼기(실패면 도킹 풀지 않고 파레트 밑 표시, 사용자 확인)
        unsettled = _settle()
        dropped = _lift(service, action_type, params)
        if not dropped.ok and unsettled:
            dropped = Outcome(False, f'{dropped.detail}(drop 전 정지 기다림: {unsettled})')
        if not dropped.ok:
            ports.under_pallet.mark(f'도킹 중 drop 실패, 움직이지 않음: {dropped.detail}', _refs(params))
            return Outcome(False, f'drop 실패(움직이지 않음, 파레트 밑, 사용자 확인, D8): {dropped.detail}')

        # 2) 도킹 신호 풂(떨어진 파레트에 다시 붙지 않게)
        ports.announce('')

        # 3') 칸에서 곧게 후진해 나옴(undock_robot 대신, 다시 시도 없음). 실패면 파레트 밑 표시
        if drive_in:
            left = _slot_move(ports.leave_slot, node_id, '칸 나오기')
            if left is None:
                left = Outcome(False, f'칸 {node_id}에서 나오는 동작이 없음')
            if not left.ok:
                ports.under_pallet.mark(f'내린 뒤 칸 {node_id}에서 나오기 실패, 로봇이 파레트 밑에 있음: {left.detail}',
                                        _refs(params))
                return Outcome(False, f'내림·뗌은 끝, 칸에서 나오기 실패(파레트 밑, 사용자 확인, D8): {left.detail}')
            ports.slot.clear()
            return Outcome(True, f'{dropped.detail}; {docked_note}; {left.detail}'.lstrip('; '))

        # 3) undock_robot: 실패하면 한 번만 다시(직선 후진만, BA-05). 셀 자리면 dock_type place_dock(BA-08)
        undocked, failures = _undock(undock_type)
        if not undocked:
            # 4) 두 번 모두 실패: 로봇은 파레트 밑에 그대로 → 새 order를 막고 사용자 확인(D8)
            why = ' / '.join(failures)
            ports.under_pallet.mark(f'undock_robot {UNDOCK_TRIES}회 실패, 로봇이 파레트 밑에 있음: {why}', _refs(params))
            return Outcome(False, f'내림·뗌은 끝, undock_robot {UNDOCK_TRIES}회 실패(파레트 밑, 사용자 확인, D8): {why}')

        retried = f' (재시도 뒤 성공, 첫 실패: {failures[0]})' if failures else ''
        note = f'; {docked_note}' if docked_note else ''
        return Outcome(True, f'{dropped.detail}; 도킹 풂{retried}{note}'.lstrip('; '))

    def _start_charging(service: str, action_type: str, params: dict) -> Outcome:
        """충전소 dock_robot → 충전 서비스. 충전 실패면 빠져나옴(#558). 파레트 밑 표시는 하지 않는다."""
        node_id = ports.node_id()
        if not node_id:
            return Outcome(False, 'startCharging이 node에 붙어 있지 않아 도킹할 충전소(dock_id = nodeId)를 모름, 충전 안 함')
        dock_id = cfg.dock_id_for(node_id)

        # 1) 도킹(이미 그 충전소에 도킹해 있으면 건너뜀. 다른 충전소면 먼저 빠져나옴)
        if ports.charger.dock_id != dock_id:
            left, why = _leave_charger(ports)
            if not left:
                return Outcome(False, f'{why}, 충전소 {dock_id}에 도킹 안 함·충전 안 함')
            docked = ports.dock(dock_id)
            if not docked.ok:
                return Outcome(False, f'dock_robot {dock_id} 실패, 충전 안 함: {docked.detail}')
            ports.charger.remember(node_id, dock_id)
            ports.slot.set(node_id)

            # 1-1) 방금 도킹했으면 멈추기를 기다림(#732). 못 기다려도 충전 서비스는 부르고 판정은 배터리 노드에 맡김
            unsettled = ports.charger_settle()
        else:
            unsettled = ''

        # 2) 충전 서비스
        charged = _lift(service, action_type, params)
        if charged.ok:
            return charged
        if unsettled:
            charged = Outcome(False, f'{charged.detail}(도킹 뒤 정지 기다림: {unsettled})')

        # 3) 충전 실패: 빠져나옴(실패하면 「도킹해 있음」을 그대로 두고 다음 order 때 다시)
        left, why = _leave_charger(ports)
        if not left:
            return Outcome(False, f'충전 실패: {charged.detail}; {why}(충전소에 도킹해 있음)')
        return Outcome(False, f'충전 실패, 충전소에서 빠져나옴: {charged.detail}')

    return run
