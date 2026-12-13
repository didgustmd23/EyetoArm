"""Arm stop detection from joint positions on the SIM clock (no ROS imports).

The executor used to require five /joint_states velocity samples at or below 0.005 rad/s
for the arm joints and the gripper joint. While the gripper holds a small bolt with its
close command active, the gripper joint velocity keeps jittering, so a stopped arm was
never confirmed (STOP_UNCONFIRMED, A #354 D-13). This detector looks only at the arm
joints and at how far they moved within a SIM-time window.
"""
from __future__ import annotations

from collections import deque

STOP_WINDOW_NS = 250_000_000      # SIM time the arm must stay within the tolerance
STOP_TOLERANCE_RAD = 1e-3         # largest change of any arm joint inside the window
STOP_LIMIT_NS = 5_000_000_000     # SIM time to wait for a confirmed stop
STOP_REAL_FACTOR = 3.             # wall-clock guard against a stopped SIM clock (limit x factor)
# #776: 바로 앞 표본과 SIM 도장이 이보다 더 벌어진 표본이 오면 그 앞 표본을 모두 버리고 새로 센다.
# /joint_states는 100-500 Hz(SIM 2-10 ms 간격)라 이어진 표본 사이가 정지 창(0.25 s)만큼 벌어지지 않는다.
# 그만큼 벌어졌다면 앞 표본은 팔 노드를 아무도 spin하지 않던 동안(목표 사이)보다 전의 것이다.
STOP_GAP_NS = STOP_WINDOW_NS


class StopDetector:
    """Keeps recent (SIM stamp, arm joint positions) samples and answers whether the arm is still."""

    def __init__(self, joints, window_ns=STOP_WINDOW_NS, tolerance_rad=STOP_TOLERANCE_RAD, gap_ns=STOP_GAP_NS):
        """이름을 준 팔 관절만 본다(그리퍼 관절은 일부러 넣지 않음). gap_ns는 #776 표본 끊김 기준(SIM ns)."""
        self.joints = tuple(joints)
        self.window_ns = int(window_ns)
        self.tolerance_rad = float(tolerance_rad)
        self.gap_ns = int(gap_ns)
        self._samples = deque()
        self._first_ns = None

    def reset(self):
        """Forget all samples (a new stop check starts from fresh feedback)."""
        self._samples.clear()
        self._first_ns = None

    def add(self, stamp_ns, positions):
        """Add one sample. `positions` maps joint name to position; samples missing an arm joint,
        with a non-increasing stamp or a non-finite value are ignored."""
        try:
            values = tuple(float(positions[name]) for name in self.joints)
        except (KeyError, TypeError, ValueError):
            return
        if any(v != v or v in (float("inf"), float("-inf")) for v in values):
            return
        stamp_ns = int(stamp_ns)
        if self._samples and stamp_ns <= self._samples[-1][0]:
            return

        # #776: 앞 표본과 끊긴 표본이면 쉬기 전의 표본을 버린다. 그대로 두면 오래된 표본이 첫 표본으로 남아
        # span_ns가 곧바로 상한을 넘고, 자세가 다르면 stopped()도 거짓이라 확인이 몇 ms 만에 실패한다.
        if self._samples and stamp_ns - self._samples[-1][0] > self.gap_ns:
            self._samples.clear()
            self._first_ns = None

        self._samples.append((stamp_ns, values))
        if self._first_ns is None:
            self._first_ns = stamp_ns
        # Keep one sample older than the window so the window is fully covered.
        while len(self._samples) > 2 and self._samples[1][0] <= stamp_ns - self.window_ns:
            self._samples.popleft()

    def span_ns(self):
        """reset 뒤(표본이 끊겼으면 끊긴 뒤) 표본이 덮는 SIM 시간(표본이 둘 미만이면 0). 정지 확인의 시계로 쓴다.
        한동안 spin하지 않은 노드의 시계는 낡았다가 첫 spin에 뛰어, 표본이 오기도 전에 확인을 끝낼 수 있기
        때문이다(#394 H-ES)."""
        if len(self._samples) < 2:
            return 0
        return self._samples[-1][0] - self._first_ns

    def stopped(self):
        """True when the kept samples span the whole window and no arm joint moved more than the tolerance."""
        if len(self._samples) < 2:
            return False
        newest = self._samples[-1][0]
        if newest - self._samples[0][0] < self.window_ns:
            return False
        recent = [values for stamp, values in self._samples if stamp >= newest - self.window_ns]
        recent.insert(0, self._samples[0][1])
        for index in range(len(self.joints)):
            column = [values[index] for values in recent]
            if max(column) - min(column) > self.tolerance_rad:
                return False
        return True
