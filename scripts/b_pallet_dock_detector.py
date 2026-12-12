"""라이다로 파레트 다리 2개를 찾아 도킹 목표 자세를 내는 노드 (B파트 담당자, 인식·주행).

B 상세설계 §4.1 2번(정렬 확인), D 지도·좌표 상세설계 §6.4 ①(도킹 마지막 정렬은 파레트 인식 기준 — B 동의 2026-12-02).
opennav_docking의 SimpleNonChargingDock이 `use_external_detection_pose: true`일 때 읽는 토픽으로 낸다.

입력   /amr1/scan                 sensor_msgs/LaserScan (앞쪽 −90°~+90°, lidar_link). --scan으로 바꿈(B-19 ②, 기본 scan)
출력   /amr1/detected_dock_pose   geometry_msgs/PoseStamped (lidar_link 기준 파레트 가운데, 방향 = 로봇이 들어갈 방향)
       → 도킹 서버가 fixed_frame(odom)으로 바꿔 씀. 도킹 목표 = 파레트 가운데에 base_link(D §6.3)

찾는 법
  1. 스캔 점을 이웃 거리로 묶고 폭이 좁은 덩어리(다리 0.03 m)만 다리 후보로 둠
     폭이 넓은 덩어리는 그 안의 뒤 면 직선(팔 받침 등)을 빼고 그 앞에 선 좁은 조각을 다리 후보로 둠(B-16: 받침 면이
     뒤 다리 뒤 1 cm면 다리와 한 덩어리로 묶여 빠졌음, tests/unit/test_b_pallet_dock_detector.py)
     모든 점이 긴 직선(레일·벽, 0.30 m 이상) 위에 있는 덩어리는 다리 후보에서 뺌(B-20: 멀리서 잘린 레일 조각이 다리 줄과 짝을 만들었음)
  2. 두 후보 사이가 다리 중심 간격 0.45 m(A 파레트: 다리 중심 ±0.225 m, BA-03)에 가까운 짝을 찾음
  3. 짝의 가운데에서 로봇 앞쪽 법선 방향으로 ±0.225 m → 앞 다리 짝이면 +, 뒤 다리 짝이면 − 가 파레트 가운데
     (로봇은 파레트에 앞으로만 들어감, D §6.1. 「로봇에서 먼 쪽」으로 정하면 뒤 다리가 라이다 바로 앞일 때 뒤집힘 — #275)
  4. 처음에는 「앞 다리」 가설 중 로봇 정면 직선에서 옆으로 가장 덜 벗어난 파레트의 가장 가까운 짝(#274: 방향으로 먼저
     줄 세우면 0.52 m 옆 파레트나 목표의 뒤 다리 짝(→ 0.45 m 착각)을 잡음 섞여 고름). 방향 35°·앞 거리 FIRST_MIN_X~FIRST_MAX_X는 거르는 한계로만. 그 뒤로는 직전 추정에 위치·방향이 가까운 가설
     (들어가는 동안 앞 다리가 옆으로 빠져 안 보여도 뒤 다리 짝으로 이어짐)
  5. 직전 추정은 odom 기준으로 들고 있다가 오도메트리로 옮겨 비교함. 몇 스캔 놓쳐도 지우지 않음(#275):
     로봇이 파레트 밑(가운데에서 UNDER_PALLET_M 안)이면 계속 유지, 밖이면 TRACK_HOLD_S 동안 못 보면 지움.
     놓친 동안은 아무것도 내지 않음 → 도킹 서버가 external_detection_timeout(1.0 s) 뒤 멈춤(잘못된 값으로 들어가지 않음)
  6. 파레트를 들고 있으면(A lift/load_state `attached: true`) 아무것도 내지 않음(#277: 들고 있는 파레트를 계속 추적해
     「가운데 = 로봇 자신」을 내던 문제). 그동안 추정은 「파레트 가운데 = 로봇 가운데」(D §6.3)로 따라 옮겨 둠 → 내려놓고
     뗀 직후(로봇이 파레트 밑)에도 맞는 추정에서 이어짐(지워 두면 뗀 직후 0.46 m 착각 — Gazebo에서 확인). 새 도킹 요청이 오면 추정을 지움 — 단 로봇이 이미 파레트 밑이면
     지우지 않음(그 자리 재시도에서 처음 규칙을 쓰면 #275의 0.45 m 착각이 다시 생김)
  7. 새 도킹 요청(파레트 밖)의 첫 출력 전에, 파레트 기준 로봇 옆 벗어남·방향을 봄(B-23). 한계(staging_check) 밖이면
     내지 않음 → 도킹 서버가 initial_perception_timeout 뒤 재시도하다 실패(904). 그대로 들어가면 몸체 앞 모서리가 가까운
     앞 다리를 쳐 파레트를 밂(A 시험 12/7 5회 중 2회 0.10·0.15 m, opennav_docking 1.3.14 제어 계산으로 같은 결과).
     한 번 통과하면 그 요청 동안은 다시 보지 않음(들어가는 중에는 방향이 크게 틀어짐)
입력 추가  /amr1/odom                        nav_msgs/Odometry (추정을 로봇 움직임만큼 옮김)
          /amr1/lift/load_state             std_msgs/String JSON {"attached", "pallet_id", "lifted"} (A, TRANSIENT_LOCAL)
          /amr1/dock_robot/_action/status   action_msgs/GoalStatusArray (새 도킹 요청 알기)

    source /opt/ros/jazzy/setup.bash
    python3 scripts/b_pallet_dock_detector.py [--ns amr1] --ros-args -p use_sim_time:=true   # 실물은 --ros-args부터 뺌
    python3 scripts/b_pallet_dock_detector.py --selftest   # ROS 없이 합성 스캔으로 확인
"""
import argparse
import math
import sys

import numpy as np

LEG_HALF_SPACING_M = 0.225   # 다리 중심 ±0.225 m (A 상세설계 §4.2, BA-03)
PAIR_SPACING_M = 2 * LEG_HALF_SPACING_M
PAIR_TOL_M = 0.04            # 짝 간격 허용(가안: 다리 폭 0.03 + 스캔 오차)
LEG_MAX_WIDTH_M = 0.08       # 다리 후보 덩어리 최대 폭(가안)
LEG_HALF_WIDTH_M = 0.015     # 라이다는 다리 앞면만 봄 → 덩어리 중심을 광선 방향으로 다리 반 폭만큼 밀어 다리 중심으로
CLUSTER_GAP_M = 0.05         # 이웃 점을 한 덩어리로 묶는 거리 상한(가안)
CLUSTER_GAP_MIN_M = 0.02     # 이웃 점 묶는 거리 = max(이 값, 거리 × 광선 각 × CLUSTER_GAP_RAYS), 상한 CLUSTER_GAP_M.
CLUSTER_GAP_RAYS = 3.0       # 같은 다리 안 이웃 점 간격은 거리 × 광선 각(0.45 m에서 약 0.008 m). 이웃 파레트 다리가
                             # 7 cm 옆이면 빈 광선 없이 0.047 m 떨어져 찍혀 고정 0.05 m로는 한 덩어리가 됨(#274, Gazebo 녹화로 확인)
BACK_LINE_TOL_M = 0.006      # 넓은 덩어리에서 뒤 면(받침) 직선 위로 보는 거리(가안: 스캔 잡음보다 크고 다리 두께 0.03 m보다 충분히 작게, B-16)
BACK_LINE_MIN_PTS = 5        # 뒤 면 직선으로 볼 최소 점 수(가안)
LONG_LINE_MIN_M = 0.30       # 이보다 긴 직선 조각(레일·벽) 위에 가운데가 오는 덩어리는 다리 후보에서 뺌(B-20, 가안).
                             # 셀 x 0.19에서는 레일이 멀수록 짧은 조각으로 잘려 다리 후보가 되고 다리 줄과 0.45 m 짝을 만들었음
LONG_LINE_TOL_M = 0.010      # 직선 위로 보는 점 거리(가안: 라이다 σ 5 mm의 2배)
LONG_LINE_GAP_M = 0.20       # 직선 방향으로 이보다 벌어지면 조각을 끊음(가안: 레일 먼 점 간격 ≤ 0.13 m, 다리 사이 0.42 m)
LONG_LINE_MIN_PTS = 6        # 조각의 최소 점 수(가안)
LONG_LINE_MAX = 4            # 찾는 직선 수 상한(가안: 레일·벽 몇 개)
LONG_LINE_REJECT_M = 0.020   # 덩어리의 모든 점이 직선에서 이 안이면 직선 조각으로 보고 뺌(가안: σ 5 mm의 4배).
                             # x 0.16 레일 옆 다리 앞면은 레일 선에서 0.02~0.05 m, 받침 앞 다리(B-16) 앞면은 0.03 m 이상이라 남음
MAX_RANGE_M = 2.0           # 이보다 먼 점은 보지 않음(준비 자세 0.65 m 앞이면 충분, 가안)
MAX_FIRST_ANGLE_RAD = math.radians(35)   # 첫 추정: 파레트 방향이 로봇 앞에서 이 각도 안(가안, 거르기만)
FIRST_MIN_X_M = 0.2          # 첫 추정: 파레트 가운데가 라이다 앞 이 거리~FIRST_MAX_X_M 안(가안). 멀리서 미리 잡지 않게(#274)
STILL_V_MPS = 0.01           # 첫 추정은 로봇이 멈춰 있을 때만(준비 자세 도착 뒤). 이동 중에 옆 파레트를 미리 잡아
STILL_W_RPS = 0.02           # 끝까지 따라가던 문제(#274, Gazebo에서 확인)
FIRST_MAX_X_M = 0.75         # 준비 자세(가운데 0.65 m 앞)에서 라이다 기준 가운데는 0.65 − 0.19 = 0.46 m (Nav2 도착 허용 0.25 m 포함)
FIRST_MAX_LATERAL_M = 0.45  # 첫 추정: 파레트 가운데가 라이다 정면 직선에서 옆으로 이 안. 없으면 옆 1.69 m의 엉뚱한 짝도
                             # 잡혔음(Gazebo 로그). 0.45 = Nav2 도착 허용 xy 0.25 + 방향 허용 0.25 rad × 라이다→가운데 0.46 m
                             # (0.46·sin 0.25 ≈ 0.11) + AMCL 약 0.09(#305: 0.35는 방향 오차가 빠져 허용 경계에서 못 잡았음).
                             # 이웃 파레트(0.52 m 옆)는 이 한계가 아니라 「옆으로 가장 덜 벗어난 것」 규칙으로 거름
REACQUIRE_SCAN_AGE_S = 0.3   # 새 도킹 요청 때, 이만큼 안의 직전 스캔에서 로봇이 멈춰 있었으면 그 스캔으로 바로 다시 고름.
                             # 나이는 스캔 시각과 노드 시계로 잼: 시뮬이면 launch가 use_sim_time을 켜 둘 다 sim(12/11 T3,
                             # 옛 「스캔 시각 + 받은 뒤 지난 벽시계」는 RTF 0.11에서 스캔 간격 0.9 s라 대개 0.3 s를 넘어 못 다시 잡음)
FIRST_LATERAL_TIE_M = 0.10   # 첫 추정: 옆 벗어남이 최소+이 안이면 같은 파레트 줄로 보고 가장 가까운 짝을 고름(가안, 이웃 간격 0.52 m보다 충분히 작게)
TRACK_GATE_M = 0.15          # 그 뒤: 직전 추정에서 이 거리 안의 가설만(가안, 10 Hz·저속이면 한 번에 수 cm)
LIDAR_X_M = 0.19             # base_link → lidar_link (A amr_lowdeck, B 상세설계 §2.1)
TRACK_HOLD_S = 3.0           # 파레트 밖에서 이만큼 못 보면 추정을 지움(가안). 도킹 서버 시간 제한 1.0 s보다 길게 → 서버가 먼저 멈춤
UNDER_PALLET_M = 0.35        # base_link가 추정 가운데에서 이 안이면 「파레트 밑」(가안: 다리 줄 0.225 + 몸체 반 길이 0.20 − 여유)
TRACK_GATE_YAW_RAD = math.radians(20)    # 그 뒤: 방향도 이 안. 파레트가 정사각이라 옆 다리 짝(앞·뒤 다리)도 간격 0.45 m로
                                         # 가운데는 맞고 방향만 90° 틀린 가설이 나오기 때문(합성 스캔 시험에서 확인)
# B-23 도킹 시작 검사(가안). opennav_docking 1.3.14 approachDock·SmoothControlLaw를 지금 설정(k_phi 8, k_delta 2,
# v 0.08~0.1, w_max 0.75, 목표 = 가운데 너머 0.25 m)으로 계산해 몸체 0.40×0.30이 다리 0.03 사각(±0.225)에 안 닿는
# 시작 옆 벗어남(준비 자세 0.65 m 앞에서): 머리가 바깥(중심선에서 멀어지는 쪽)으로 0°·4°·8°·12°·16°·20°일 때
# 0.19·0.17·0.15·0.13·0.12·0.11 m, 안쪽이면 −12°에서 0.25 m까지 됨. A 시험의 밀린 2회(옆 0.19 m·12°, 0.17 m·11°)도
# 계산에서 닿음. Gazebo 확인 전 → 인식 오차·계산 밖 요인 여유 0.03 m를 빼고, 안쪽 방향은 넓히지 않음
GATE_LAT_M = 0.16            # 머리가 바깥 0°일 때 허용 옆 벗어남(계산 0.19 − 여유 0.03)
GATE_LAT_PER_RAD = 0.29      # 바깥 방향 1 rad마다 줄이는 옆 허용(계산 약 0.005 m/°)
GATE_MAX_YAW_RAD = math.radians(20)   # 이 방향 넘게 틀어져 있으면 막음(계산한 범위 ±20°)


def scan_points(ranges, angle_min, angle_inc, range_min, range_max):
    """유효한 스캔 점 (N, 3): x, y, 광선 번호. 광선 번호는 사이에 빈 광선이 있는지 알려고 둠(#274)."""
    r = np.asarray(ranges, dtype=float)
    k = np.arange(r.size)
    a = angle_min + angle_inc * k
    ok = np.isfinite(r) & (r >= range_min) & (r <= min(range_max, MAX_RANGE_M))
    return np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), k[ok]])


def long_lines(pts):
    """스캔 점 (N, 2+)에서 레일·벽 같은 긴 직선 조각 목록 [(점, 방향, 법선, 시작, 끝)]을 돌려준다(B-20).
    점 쌍으로 직선을 세워 LONG_LINE_TOL_M 안에 가장 많은 점이 오르는 직선을 고르고(잡음에 강하게), 그 점들로 다시 맞춘 뒤
    직선 방향으로 늘어놓아 LONG_LINE_GAP_M보다 벌어진 곳에서 끊음. 길이 LONG_LINE_MIN_M·점 LONG_LINE_MIN_PTS 이상인
    조각만 둠. 파레트 다리 줄은 다리 사이 0.42 m가 비어 끊기므로 긴 조각이 안 됨. 올라간 점을 빼고 LONG_LINE_MAX개까지 되풀이."""
    g = np.asarray(pts, dtype=float)[:, :2]
    out = []
    for _ in range(LONG_LINE_MAX):
        n = len(g)
        if n < LONG_LINE_MIN_PTS:
            break
        idx = np.arange(0, n, max(1, n // 40))
        i, j = np.triu_indices(idx.size, 1)
        i, j = idx[i], idx[j]
        d = g[j] - g[i]
        ln = np.hypot(d[:, 0], d[:, 1])
        ok = ln >= 0.05
        if not ok.any():
            break
        i, d, ln = i[ok], d[ok], ln[ok]
        nrm = np.column_stack([-d[:, 1], d[:, 0]]) / ln[:, None]
        dist = np.einsum("pnk,pk->pn", g[None, :, :] - g[i][:, None, :], nrm)
        cnt = np.count_nonzero(np.abs(dist) <= LONG_LINE_TOL_M, axis=1)
        b = int(np.argmax(cnt))
        if cnt[b] < LONG_LINE_MIN_PTS:
            break
        inl = np.abs(dist[b]) <= LONG_LINE_TOL_M
        q = g[inl]
        c0 = q.mean(axis=0)
        _, _, vt = np.linalg.svd(q - c0, full_matrices=False)
        u, nv = vt[0], vt[1]
        inl = np.abs((g - c0) @ nv) <= LONG_LINE_TOL_M      # 다시 맞춘 직선으로 올라간 점
        t = np.sort((g[inl] - c0) @ u)
        cut = np.flatnonzero(np.diff(t) > LONG_LINE_GAP_M)
        for a_, b_ in zip(np.r_[0, cut + 1], np.r_[cut, t.size - 1]):
            if b_ - a_ + 1 >= LONG_LINE_MIN_PTS and t[b_] - t[a_] >= LONG_LINE_MIN_M:
                out.append((c0, u, nv, float(t[a_]), float(t[b_])))
        g = g[~inl]
    return out


def on_long_line(p, lines):
    """덩어리 점들 p (N, 2)가 모두 한 긴 직선 조각 위(법선 LONG_LINE_REJECT_M 안, 조각 끝에서 LONG_LINE_REJECT_M 안)인지
    = 레일·벽에서 잘린 조각. 다리는 앞면이 직선에서 떨어져 있어 모든 점이 오르지 않음(받침 면 앞 다리 B-16, 레일 옆 다리 B-20)."""
    for c0, u, nv, t0, t1 in lines:
        v = p - c0
        t = v @ u
        if np.all(np.abs(v @ nv) <= LONG_LINE_REJECT_M) and np.all((t >= t0 - LONG_LINE_REJECT_M) & (t <= t1 + LONG_LINE_REJECT_M)):
            return True
    return False


def leg_candidates(pts, angle_inc=math.radians(1.0)):
    """스캔 순서대로 이웃 점을 묶어 폭이 좁은 덩어리의 중심을 돌려준다.
    사이에 빈 광선이 있으면 가까워도 나눔(#274: 이웃 파레트 다리가 약 4 cm 옆이라 한 덩어리로 묶여 둘 다 빠졌음).
    긴 직선(레일·벽) 위에 가운데가 오는 덩어리는 다리 후보에서 뺌(B-20, long_lines)."""
    if len(pts) == 0:
        return []
    pts = np.asarray(pts, dtype=float)
    if pts.shape[1] == 2:
        pts = np.column_stack([pts, np.arange(len(pts))])
    lines = long_lines(pts)
    groups, cur = [], [pts[0]]
    for p in pts[1:]:
        gap = min(CLUSTER_GAP_M, max(CLUSTER_GAP_MIN_M, np.hypot(*p[:2]) * angle_inc * CLUSTER_GAP_RAYS))
        if p[2] - cur[-1][2] <= 1 and np.hypot(*(p[:2] - cur[-1][:2])) <= gap:
            cur.append(p)
        else:
            groups.append(cur)
            cur = [p]
    groups.append(cur)
    out = []
    for g in groups:
        g = np.asarray(g)[:, :2]
        pieces = [g] if np.hypot(*(g[-1] - g[0])) <= LEG_MAX_WIDTH_M else occluding_pieces(g)
        for p in pieces:
            c = p.mean(axis=0)
            if on_long_line(p, lines):
                continue
            out.append(c + LEG_HALF_WIDTH_M * c / np.hypot(*c))
    return out


def occluding_pieces(g):
    """폭이 넓어 빠지는 덩어리 g (N, 2)에서, 뒤 면 앞에 붙어 선 다리를 떼어 낸다(B-16: 팔 받침 면이 뒤 다리 뒤 1 cm면
    다리와 받침이 한 덩어리로 묶여 폭 기준으로 빠짐). 덩어리에서 점이 가장 많이 올라가는 직선(받침 면)을 찾아
    그 위(BACK_LINE_TOL_M 안)의 점을 빼고, 남은 점 중 직선보다 라이다 쪽에 있는 이웃 점 조각이 다리 폭이면 돌려줌.
    직선 하나로 다 설명되는 덩어리(벽만)는 아무것도 내지 않음 → 가짜 다리를 만들지 않음."""
    n = len(g)
    if n < BACK_LINE_MIN_PTS:
        return []
    idx = np.arange(0, n, max(1, n // 30))
    i, j = np.triu_indices(idx.size, 1)
    i, j = idx[i], idx[j]
    dvec = g[j] - g[i]
    length = np.hypot(dvec[:, 0], dvec[:, 1])
    keep = length >= LEG_MAX_WIDTH_M
    if not keep.any():
        return []
    i, dvec, length = i[keep], dvec[keep], length[keep]
    nrm = np.column_stack([-dvec[:, 1], dvec[:, 0]]) / length[:, None]
    dist = np.einsum("pnk,pk->pn", g[None, :, :] - g[i][:, None, :], nrm)   # 직선 후보 p마다 점까지 거리
    cnt = np.count_nonzero(np.abs(dist) <= BACK_LINE_TOL_M, axis=1)
    b = int(np.argmax(cnt))
    if cnt[b] < BACK_LINE_MIN_PTS:
        return []
    p0, nrm = g[i[b]], nrm[b]
    if p0 @ nrm < 0:
        nrm = -nrm                      # nrm: 라이다(원점)에서 직선 쪽으로
    dist = (g - p0) @ nrm              # 음수 = 직선보다 라이다 쪽
    front = dist < -BACK_LINE_TOL_M
    out, cur = [], []
    for k in range(n):
        if front[k]:
            cur.append(k)
        if cur and (not front[k] or k == n - 1):
            p = g[cur]
            if np.hypot(*(p[-1] - p[0])) <= LEG_MAX_WIDTH_M:
                out.append(p)
            cur = []
    return out


def hypotheses(legs):
    """다리 짝마다 (가운데 x, y, yaw, 앞다리 가설인지, 짝 가운데까지 거리) 목록."""
    out = []
    for i in range(len(legs)):
        for j in range(i + 1, len(legs)):
            p, q = legs[i], legs[j]
            if abs(np.hypot(*(q - p)) - PAIR_SPACING_M) > PAIR_TOL_M:
                continue
            m = (p + q) / 2
            d = (q - p) / np.hypot(*(q - p))
            n = np.array([d[1], -d[0]])
            if n[0] < 0:
                n = -n                      # 로봇 앞쪽(라이다 +x) = 들어가는 방향(#275)
            yaw = math.atan2(n[1], n[0])
            dist = float(np.hypot(*m))
            for front, sign in ((True, 1.0), (False, -1.0)):
                c = m + sign * LEG_HALF_SPACING_M * n
                out.append((float(c[0]), float(c[1]), yaw, front, dist))
    return out


def in_first_window(h):
    """라이다 기준 가설 h = (x, y, yaw, ...)가 처음 잡을 때 보는 시야(앞쪽, 방향·옆 한계) 안인지."""
    return h[0] > 0.0 and abs(h[2]) <= MAX_FIRST_ANGLE_RAD and abs(h[1]) <= FIRST_MAX_LATERAL_M


def _dyaw(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def choose(hyps, last):
    """직전 추정(last = (x, y, yaw) 또는 None)에 맞는 가설 하나. 없으면 None."""
    if last is None:
        firsts = [h for h in hyps if h[3] and in_first_window(h) and FIRST_MIN_X_M <= h[0] <= FIRST_MAX_X_M]
        if not firsts:
            return None
        # 정면에서 옆으로 가장 덜 벗어난 파레트(#274) → 그 파레트의 짝 중 가장 가까운 짝 = 앞 다리
        # (준비 자세에서 뒤 다리 짝도 보여 그 짝의 「앞 다리」 가설이 0.45 m 뒤 정면에 생김 — 합성 시험에서 확인)
        lat = min(abs(h[1]) for h in firsts)
        return min((h for h in firsts if abs(h[1]) <= lat + FIRST_LATERAL_TIE_M), key=lambda h: h[4])
    near = [h for h in hyps if math.hypot(h[0] - last[0], h[1] - last[1]) <= TRACK_GATE_M
            and _dyaw(h[2], last[2]) <= TRACK_GATE_YAW_RAD]
    return min(near, key=lambda h: math.hypot(h[0] - last[0], h[1] - last[1]), default=None)


def staging_check(h):
    """라이다 기준 가설 h = (x, y, yaw, ...)로 본 지금 로봇 자세가 도킹을 시작해도 다리에 안 닿는지(B-23).
    (통과, 옆 벗어남 m, 바깥 방향 rad). 옆 = 파레트 기준 base_link의 옆 자리, 바깥 방향 = 머리가 중심선에서
    멀어지는 쪽으로 틀어진 각(안쪽이면 음수)."""
    rel = _inverse(_compose((LIDAR_X_M, 0.0, 0.0), h[:3]))     # 파레트 기준 base_link
    lat = rel[1]
    yaw = math.atan2(math.sin(rel[2]), math.cos(rel[2]))
    yaw_out = yaw if lat >= 0 else -yaw
    limit = GATE_LAT_M - GATE_LAT_PER_RAD * max(0.0, yaw_out)
    return abs(lat) <= limit and abs(yaw) <= GATE_MAX_YAW_RAD, lat, yaw_out


def _compose(a, b):
    """2D 자세 a∘b. 자세 = (x, y, yaw)."""
    c, s_ = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s_ * b[1], a[1] + s_ * b[0] + c * b[1], a[2] + b[2])


def _inverse(a):
    c, s_ = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s_ * a[1], s_ * a[0] - c * a[1], -a[2])


class Tracker:
    """파레트 추정을 odom 기준으로 들고 다니는 추적기. update()는 라이다 기준 가설 하나 또는 None."""

    def __init__(self):
        self.est = None      # odom 기준 파레트 가운데 (x, y, yaw)
        self.seen_t = None   # 마지막으로 본 시각 (s)
        self.last_scan = None  # (시각, 라이다 기준 점들, 그때 라이다의 odom 자세, 멈춰 있었는지, 광선 각)
        self.request_t = None  # 직전 스캔으로 못 잡은 새 도킹 요청 시각 (s)
        self.gate_pending = False  # 새 도킹 요청의 첫 출력 전 검사가 남았는지(B-23)
        self.gate_blocked = 0      # 이번 요청에서 검사로 막은 스캔 수
        self.gate_last = None      # 마지막 검사 (통과, 옆 m, 바깥 방향 rad)

    def reset(self):
        self.est, self.seen_t = None, None

    def is_under(self, odom):
        """로봇(base_link)이 추정한 파레트 밑에 있는지."""
        if self.est is None:
            return False
        base = odom or (0.0, 0.0, 0.0)
        return math.hypot(self.est[0] - base[0], self.est[1] - base[1]) <= UNDER_PALLET_M

    def new_dock_request(self, odom, t=None):
        """새 도킹 요청: 파레트 밑이면 유지(#275 재시도). 아니면 옛 추정을 지우고(#277), 직전 스캔(REACQUIRE_SCAN_AGE_S 안)에서
        로봇이 멈춰 있었으면 그 스캔으로 바로 다시 고름 — A처럼 준비 자세에 먼저 세운 뒤 navigate_to_staging_pose: false로
        부르면, 지우기만 하고 다시 못 잡아(곧 움직이므로) 도킹 서버가 인식을 잃었음(Gazebo 녹화로 확인).
        직전 스캔을 못 쓰면(후진이 막 끝나 움직이던 스캔 등) 요청 뒤 REACQUIRE_SCAN_AGE_S 안의 스캔은 움직여도 새로 잡음
        (Gazebo 12/12: 내려놓고 바로 같은 자리 pick → 904)."""
        self.request_t = None
        if self.is_under(odom):
            return
        self.reset()
        self.gate_pending, self.gate_blocked, self.gate_last = True, 0, None
        self.request_t = t
        if self.last_scan is None or t is None:
            return
        st, pts, lidar, still, inc = self.last_scan
        if still and abs(t - st) <= REACQUIRE_SCAN_AGE_S:
            h = choose(hypotheses(leg_candidates(pts, inc)), None)
            if h is not None:
                self.est, self.seen_t = _compose(lidar, h[:3]), st

    def update(self, pts, odom, t, carrying=False, moving=False, angle_inc=math.radians(1.0)):
        """pts: 라이다 기준 점들, odom: base_link의 odom 자세(없으면 None → 움직임 없다고 봄), t: 시각(s),
        carrying: 파레트를 들고 있음(A attached) → 추정 = 로봇 가운데로 옮겨 두고 None(#277).
        moving: 로봇이 움직이는 중 → 추정이 없으면 새로 잡지 않음(#274). 이미 잡은 것은 계속 따라감."""
        base = odom or (0.0, 0.0, 0.0)
        if carrying:
            self.est, self.seen_t = base, t
            return None
        lidar = _compose(base, (LIDAR_X_M, 0.0, 0.0))
        if not moving and not self.is_under(base):
            # B-23: 파레트 밖에 멈춰 있으면 매 출력 검사. 요청 전 출력도 도킹 서버가 첫 인식으로 씀
            # (external_detection_timeout 1.0 s 안, Gazebo 12/11: 준비 자세 정지 → 요청에서 4/10 우회)
            self.gate_pending = True
        last = None
        if self.est is not None:
            under = math.hypot(self.est[0] - base[0], self.est[1] - base[1]) <= UNDER_PALLET_M
            if not under and t - self.seen_t > TRACK_HOLD_S:
                self.reset()
            else:
                last = _compose(_inverse(lidar), self.est)
                if moving and not under and not in_first_window(last):
                    # #304: 파레트 밖에서 움직이는 동안 추정이 처음 잡는 시야 밖으로 나가면 버림. 새 요청 때 목표와 무관하게
                    # 다시 잡은 파레트를, 다른 자리의 준비 자세로 도는 동안 따라가지 않게(인식기는 요청의 dock_id를 모름).
                    # A 방식(준비 자세에서 곧게 진입)에서는 목표가 늘 정면이라 버리지 않음. 멈추면 처음 규칙으로 다시 고름
                    self.reset()
                    last = None
        self.last_scan = (t, pts, lidar, not moving, angle_inc)
        just_requested = self.request_t is not None and abs(t - self.request_t) <= REACQUIRE_SCAN_AGE_S
        if last is None and moving and not just_requested:
            return None
        h = choose(hypotheses(leg_candidates(pts, angle_inc)), last)
        if h is not None:
            self.est, self.seen_t = _compose(lidar, h[:3]), t
            if self.gate_pending:
                self.gate_last = staging_check(h)
                if not self.gate_last[0]:
                    self.gate_blocked += 1
                    return None        # 추정은 들고 있되 내지 않음(B-23)
                self.gate_pending = False
        return h


def synth_scan(robot_x, robot_y, robot_yaw, pallet_x, pallet_y, pallet_yaw, lidar_x=0.19):
    """파레트 다리 4개(0.03 m 사각 기둥을 원으로 근사)만 있는 합성 스캔 (−90°~+90°, 181점)."""
    ang = np.radians(np.linspace(-90, 90, 181))
    lx = robot_x + lidar_x * math.cos(robot_yaw)
    ly = robot_y + lidar_x * math.sin(robot_yaw)
    legs = []
    for sx in (1, -1):
        for sy in (1, -1):
            ox, oy = sx * LEG_HALF_SPACING_M, sy * LEG_HALF_SPACING_M
            legs.append((pallet_x + ox * math.cos(pallet_yaw) - oy * math.sin(pallet_yaw),
                         pallet_y + ox * math.sin(pallet_yaw) + oy * math.cos(pallet_yaw)))
    ranges = np.full(ang.size, np.inf)
    for k, a in enumerate(ang):
        dx, dy = math.cos(robot_yaw + a), math.sin(robot_yaw + a)
        for cx, cy in legs:
            fx, fy = cx - lx, cy - ly
            t = fx * dx + fy * dy
            if t <= 0:
                continue
            if (fx - t * dx) ** 2 + (fy - t * dy) ** 2 <= 0.015 ** 2:
                ranges[k] = min(ranges[k], t - 0.015)
    return ranges, -math.pi / 2, math.radians(1.0), lx, ly


def _entry_run(drop=lambda s: False, dt=0.1):
    """준비 자세(파레트 가운데 0.65 m 앞, 옆 0.03 m·3° 틀어짐)에서 가운데까지 직진. drop(s)가 참인 스캔은 비움.
    (본 횟수, 스캔 수, 최악 가운데 오차 m, 최악 방향 오차 rad)"""
    pallet = (1.0, 0.0, 0.0)
    tr, worst, worst_yaw, n_ok, n = Tracker(), 0.0, 0.0, 0, 0
    for k, s in enumerate(np.linspace(0.0, 0.65, 27)):
        robot = (1.0 - 0.65 + s, 0.03, math.radians(3))
        ranges, amin, ainc, lx, ly = synth_scan(*robot, *pallet)
        pts = scan_points(ranges, amin, ainc, 0.05, 8.0)
        if drop(s):
            pts = pts[:0]
        h = tr.update(pts, robot, k * dt)
        n += 1
        if h is None:
            continue
        w = _compose(_compose(robot, (LIDAR_X_M, 0.0, 0.0)), h[:3])
        worst = max(worst, math.hypot(w[0] - pallet[0], w[1] - pallet[1]))
        worst_yaw = max(worst_yaw, _dyaw(w[2], pallet[2]))
        n_ok += 1
    return n_ok, n, worst, worst_yaw


def selftest():
    ok = True
    cases = [
        ("straight", {}, True),
        # #275: 앞 다리가 빠진 뒤(가운데 0.33~0.42 m 앞) 스캔 몇 장을 놓쳐도 같은 파레트로 이어야 함
        ("#275 drop scans late", {"drop": lambda s: 0.33 <= s <= 0.42}, False),
        # #275: 파레트 밑에서 오래(수 초) 놓쳐도 추정을 지우지 않아야 함
        ("#275 long drop under pallet", {"drop": lambda s: 0.45 <= s <= 0.60, "dt": 1.0}, False),
    ]
    for name, kw, need_all in cases:
        n_ok, n, worst, wyaw = _entry_run(**kw)
        good = worst < 0.01 and wyaw < math.radians(2) and (n_ok >= n - 2 if need_all else n_ok > 0)
        ok &= good
        print(f"[{name}] detected {n_ok}/{n}, worst {worst * 1000:.1f} mm, {math.degrees(wyaw):.2f} deg",
              "OK" if good else "FAIL")
    ok &= _selftest_277()
    ok &= _selftest_274()
    print("selftest", "OK" if ok else "FAIL")
    return 0 if ok else 1


def _selftest_277():
    """#277: 운반 중에는 내지 않고, 내려놓고 뗀 직후에는 맞는 가운데에서 이어지며,
    새 도킹 요청 때 파레트 밖이면 지우고 밑이면 유지."""
    ok = True
    pick = (1.0, 0.0, 0.0)
    drop = (2.0, 0.5, 0.3)                                    # 들고 옮겨 내려놓은 자리
    tr = Tracker()
    tr.est, tr.seen_t = pick, 0.0                             # 들기 직전 추정
    ranges, amin, ainc, _, _ = synth_scan(*pick, *pick)
    pts = scan_points(ranges, amin, ainc, 0.05, 8.0)
    tr2 = Tracker()
    tr2.est, tr2.seen_t = pick, 0.0
    h_old = tr2.update(pts, pick, 0.1)                        # 예전 동작(들기 모름): 자기 가운데를 냄
    outs = []
    for k, f in enumerate(np.linspace(0.0, 1.0, 11)):         # 들고 pick → drop 으로 이동
        robot = tuple(a + f * (b - a) for a, b in zip(pick, drop))
        r, amin, ainc, _, _ = synth_scan(*robot, *robot)
        outs.append(tr.update(scan_points(r, amin, ainc, 0.05, 8.0), robot, 1.0 + k * 0.1, carrying=True))
    silent = all(o is None for o in outs)
    r, amin, ainc, lx, ly = synth_scan(*drop, *drop)          # 뗀 직후, 로봇은 파레트 밑
    h = tr.update(scan_points(r, amin, ainc, 0.05, 8.0), drop, 3.0)
    err = None
    if h is not None:
        w = _compose(_compose(drop, (LIDAR_X_M, 0.0, 0.0)), h[:3])
        err = math.hypot(w[0] - drop[0], w[1] - drop[1])
    good = h_old is not None and silent and err is not None and err < 0.01
    ok &= good
    print(f"[#277 carrying] without load_state -> {tuple(round(v, 3) for v in h_old[:2])} (robot itself);"
          f" while attached silent={silent}; right after detach err="
          f"{'none' if err is None else f'{err * 1000:.1f} mm'}", "OK" if good else "FAIL")
    # 새 도킹 요청: 파레트 밖(0.65 m 앞)이면 지움, 밑(0.05 m 앞)이면 유지
    tr = Tracker()
    tr.est, tr.seen_t = pick, 0.0
    tr.new_dock_request((0.35, 0.0, 0.0))
    cleared_outside = tr.est is None
    tr.est, tr.seen_t = pick, 0.0
    tr.new_dock_request((0.95, 0.0, 0.0))
    kept_under = tr.est is not None
    good = cleared_outside and kept_under
    ok &= good
    print(f"[#277 new dock request] outside -> cleared {cleared_outside}, under -> kept {kept_under}",
          "OK" if good else "FAIL")
    return ok


def _selftest_274(trials=200):
    """#274: 준비 자세에서 목표 양옆 0.52 m(D CELL_BOLT_A·B 간격)에 파레트가 있고 스캔 잡음 5 mm일 때 언제나 목표를 고름.
    로봇은 준비 자세에서 옆 ±0.10 m·방향 ±5° 틀어짐까지 섞음."""
    target = (1.0, 0.0, 0.0)
    pallets = [target, (1.0, 0.52, 0.0), (1.0, -0.52, 0.0)]
    wrong = 0
    for seed in range(trials):
        rng = np.random.default_rng(seed)
        robot = (1.0 - 0.65, rng.uniform(-0.10, 0.10), math.radians(rng.uniform(-5, 5)))
        scans = [synth_scan(*robot, *p) for p in pallets]
        ranges = np.minimum.reduce([sc[0] for sc in scans]) + rng.normal(0, 0.005, scans[0][0].size)
        h = choose(hypotheses(leg_candidates(scan_points(ranges, scans[0][1], scans[0][2], 0.05, 8.0))), None)
        if h is None:
            wrong += 1
            continue
        w = _compose(_compose(robot, (LIDAR_X_M, 0.0, 0.0)), h[:3])
        if math.hypot(w[0] - target[0], w[1] - target[1]) > 0.02:
            wrong += 1
    good = wrong == 0
    print(f"[#274 neighbours at ±0.52 m, noise 5 mm] wrong or none {wrong}/{trials}", "OK" if good else "FAIL")
    # Gazebo에서 본 경우: 멀리 옆에서(옆 파레트 쪽) 출발해 준비 자세로 움직이는 동안 잡지 않고, 멈춘 뒤 목표를 잡음
    tr = Tracker()
    early = []
    for k, f in enumerate(np.linspace(0.0, 1.0, 16)):
        robot = (-0.40 + f * 0.75, -0.40 + f * 0.40, 0.0)          # (−0.40, −0.40) → 준비 자세 (0.35, 0)
        scans = [synth_scan(*robot, *p) for p in pallets]
        r = np.minimum.reduce([sc[0] for sc in scans])
        pts = scan_points(r, scans[0][1], scans[0][2], 0.05, 8.0)
        early.append(tr.update(pts, robot, k * 0.1, moving=(f < 1.0)))
    h = early[-1]
    w = None if h is None else _compose(_compose((0.35, 0.0, 0.0), (LIDAR_X_M, 0.0, 0.0)), h[:3])
    good2 = all(e is None for e in early[:-1]) and w is not None and math.hypot(w[0] - 1.0, w[1]) < 0.02
    print(f"[#274 approach while moving] picked while moving: {sum(e is not None for e in early[:-1])},"
          f" at staging -> {None if w is None else (round(w[0], 3), round(w[1], 3))}", "OK" if good2 else "FAIL")
    # Gazebo 녹화에서 본 경우: 목표 왼쪽 앞다리와 이웃 오른쪽 앞다리가 빈 광선 없이 연속 광선에 0.047 m 떨어져 찍힘
    rec = np.array([[0.272, 0.375, 144], [0.256, 0.365, 145], [0.246, 0.365, 146], [0.248, 0.382, 147],
                    [0.247, 0.395, 148], [0.264, 0.439, 149], [0.255, 0.441, 150], [0.239, 0.432, 151],
                    [0.236, 0.443, 152], [0.231, 0.453, 153]])
    n_legs = len(leg_candidates(rec))
    good3 = n_legs == 2
    print(f"[#274 legs 7 cm apart, no empty ray (Gazebo bag)] legs found {n_legs} (need 2)", "OK" if good3 else "FAIL")
    # A 방식(navigate_to_pose로 준비 자세에 먼저 세운 뒤 navigate_to_staging_pose: false): 멈춘 채 잡은 뒤 새 도킹 요청이
    # 와도 직전 스캔으로 다시 목표를 잡아야 함(지우기만 하면 곧 움직여 못 잡음 — Gazebo 녹화로 확인)
    tr = Tracker()
    staging = (0.35, 0.05, math.radians(4))
    scans = [synth_scan(*staging, *p) for p in pallets]
    r = np.minimum.reduce([sc[0] for sc in scans])
    pts = scan_points(r, scans[0][1], scans[0][2], 0.05, 8.0)
    tr.update(pts, staging, 1.0)                               # 멈춘 채 잡음
    tr.new_dock_request(staging, 1.1)                          # 0.1 s 뒤 새 요청
    kept = tr.est is not None and math.hypot(tr.est[0] - 1.0, tr.est[1]) < 0.02
    tr2 = Tracker()
    tr2.update(pts, staging, 1.0)
    tr2.new_dock_request(staging, 2.0)                         # 직전 스캔이 오래됨(0.9 s) → 다시 잡지 않음
    good4 = kept and tr2.est is None
    print(f"[A-style request at staging] re-acquired target {kept}, stale scan not used {tr2.est is None}",
          "OK" if good4 else "FAIL")
    # 처음 잡을 때 옆 한계(FIRST_MAX_LATERAL_M 0.45, #305): Nav2 허용 경계(옆 0.25 m·방향 0.25 rad)에서도 잡고,
    # 경계 안팎(라이다 기준 옆 0.40 잡음 / 0.50·0.60 안 잡음)을 봄
    def first(robot, pallet):
        r_, a_, i_, _, _ = synth_scan(*robot, *pallet)
        return choose(hypotheses(leg_candidates(scan_points(r_, a_, i_, 0.05, 8.0))), None)
    cases5 = [((0.35, -0.25, -0.25), True), ((0.35, -0.18, -math.radians(14)), True),
              ((0.35, -0.40, 0.0), True), ((0.35, -0.50, 0.0), False), ((0.35, -0.60, 0.0), False)]
    got5 = [(first(rb, (1.0, 0.0, 0.0)) is not None) == want for rb, want in cases5]
    good5 = all(got5)
    print(f"[#305 first-pick lateral limit 0.45] staging lateral/yaw cases as expected {got5}", "OK" if good5 else "FAIL")
    # #304: X 앞에 멈춰 있다가 새 요청 → X를 다시 잡음. 그 뒤 옆 0.52 m 파레트 Y의 준비 자세로 돌아 옮겨 가면(staging true)
    # X는 시야 밖으로 나가 버리고, Y 준비 자세에 멈추면 Y를 잡아야 함
    px, py = (1.0, 0.0, 0.0), (1.0, 0.52, 0.0)
    def scan2(rb):
        sc = [synth_scan(*rb, *p_) for p_ in (px, py)]
        return scan_points(np.minimum.reduce([c[0] for c in sc]), sc[0][1], sc[0][2], 0.05, 8.0)
    tr = Tracker()
    t = 0.0
    tr.update(scan2(robot), robot, t)
    tr.new_dock_request(robot, 0.1)
    picked_x = tr.est is not None and abs(tr.est[1]) < 0.02
    path = [(0.35, 0.0, math.radians(a)) for a in range(10, 91, 10)]               # 제자리 왼쪽으로 돎
    path += [(0.35, 0.52 * k / 5, math.pi / 2) for k in range(1, 6)]                # 옆으로 0.52 m
    path += [(0.35, 0.52, math.radians(a)) for a in range(80, -1, -10)]           # 다시 파레트 쪽으로 돎
    for rb in path:
        t += 0.1
        tr.update(scan2(rb), rb, t, moving=True)
    dropped = tr.est is None
    t += 0.1
    tr.update(scan2((0.35, 0.52, 0.0)), (0.35, 0.52, 0.0), t)                      # Y 준비 자세에 멈춤
    good7 = picked_x and dropped and tr.est is not None and abs(tr.est[1] - 0.52) < 0.02
    print(f"[#304 re-acquired X, moved to Y staging] X dropped while moving {dropped},"
          f" picks Y at its staging {tr.est is not None and abs(tr.est[1] - 0.52) < 0.02}", "OK" if good7 else "FAIL")
    # 12/12: 후진이 막 끝나 직전 스캔이 움직이던 것이면, 요청 바로 뒤 스캔은 움직여도 잡음. 요청한 지 오래면 #274대로 안 잡음
    def after_request(dt, req=7.05):
        tr_, rb = Tracker(), (0.35, 0.0, 0.0)
        r8, a8, i8, _, _ = synth_scan(*rb, 1.0, 0.0, 0.0)
        p8 = scan_points(r8, a8, i8, 0.05, 8.0)
        tr_.update(p8, rb, 7.0, moving=True)
        tr_.new_dock_request(rb, req)
        return tr_.update(p8, rb, 7.05 + dt, moving=True) is not None
    good8 = after_request(0.1) and not after_request(1.0) and not after_request(0.1, 1e9)   # 끝: 시계가 어긋남(벽시계)
    print("[request right after backup] next moving scan acquired, 1 s later not", "OK" if good8 else "FAIL")
    return good and good2 and good3 and good4 and good5 and good7 and good8


def run_ros(ns, scan_topic="scan"):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    import json

    from action_msgs.msg import GoalStatus, GoalStatusArray
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class Detector(Node):
        def __init__(self):
            super().__init__("b_pallet_dock_detector", namespace=ns)
            self.tracker = Tracker()
            self.odom = None
            self.moving = False
            self.carrying = False
            self.dock_goals = set()
            self.pub = self.create_publisher(PoseStamped, "detected_dock_pose", 10)
            self.create_subscription(Odometry, "odom", self.on_odom, 10)
            self.create_subscription(String, "lift/load_state", self.on_load_state, latched)
            # 액션 상태 토픽(액션 서버가 보관 QoS로 냄)으로 새 도킹 요청을 앎
            self.create_subscription(GoalStatusArray, "dock_robot/_action/status", self.on_dock_status, latched)
            self.create_subscription(LaserScan, scan_topic, self.on_scan, 10)

        def on_odom(self, msg):
            q = msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
            tw = msg.twist.twist
            self.moving = math.hypot(tw.linear.x, tw.linear.y) > STILL_V_MPS or abs(tw.angular.z) > STILL_W_RPS

        def on_load_state(self, msg):
            try:
                attached = json.loads(msg.data).get("attached")
            except (ValueError, AttributeError):
                attached = None
            if not isinstance(attached, bool):
                self.get_logger().warn(f"load_state attached를 읽지 못함, 그대로 둠: {msg.data!r}")
                return
            if attached != self.carrying:
                self.get_logger().info("파레트 붙음 → 추적 멈춤" if attached else "파레트 뗌 → 추적 다시")
            self.carrying = attached

        def on_dock_status(self, msg):
            active = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
            for st in msg.status_list:
                gid = bytes(st.goal_info.goal_id.uuid)
                if st.status in active and gid not in self.dock_goals:
                    self.dock_goals.add(gid)
                    under = self.tracker.is_under(self.odom)
                    now = self.get_clock().now().nanoseconds * 1e-9   # 스캔 시각과 같은 시계(시뮬이면 use_sim_time)
                    self.tracker.new_dock_request(self.odom, now or None)   # /clock 전(0)이면 다시 잡지 않음
                    if under:
                        what = "파레트 밑이라 추정 유지"
                    elif self.tracker.est is not None:
                        e = self.tracker.est
                        what = f"옛 추정 지우고 직전 스캔으로 다시 잡음: odom 기준 ({e[0]:.2f}, {e[1]:.2f}) m"
                    else:
                        what = "옛 추정 지움"
                    self.get_logger().info("새 도킹 요청 → " + what)

        def on_scan(self, msg):
            if self.odom is None:
                return                    # 오도메트리를 받기 전에는 잡지 않음(odom 기준 추정이 원점 기준으로 틀어짐)
            pts = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            had = self.tracker.est is not None
            h = self.tracker.update(pts, self.odom, t, carrying=self.carrying, moving=self.moving,
                                    angle_inc=msg.angle_increment)
            if h is not None and not had:
                e = self.tracker.est
                self.get_logger().info(f"파레트 새로 잡음: 라이다 기준 ({h[0]:.2f}, {h[1]:.2f}) m, odom 기준 ({e[0]:.2f}, {e[1]:.2f}) m")
            g = self.tracker.gate_blocked
            if h is None and self.tracker.gate_last is not None and g and (g == 1 or g % 20 == 0):
                _, lat, yo = self.tracker.gate_last
                self.get_logger().warn(
                    f"도킹 시작 검사로 막음(B-23, {g}번째 스캔): 파레트 기준 옆 {lat:+.3f} m, 바깥 방향 {math.degrees(yo):+.1f}° "
                    f"→ 허용 옆 {GATE_LAT_M - GATE_LAT_PER_RAD * max(0.0, yo):.3f} m·방향 ±{math.degrees(GATE_MAX_YAW_RAD):.0f}°. "
                    "들어가면 앞 다리를 밀 수 있어 내지 않음 → 준비 자세를 다시 잡아야 함")
            if h is None:
                return                    # 놓쳤거나 들고 있는 중이거나 도킹 시작 검사로 막음: 내지 않음(#275·#277·B-23)
            out = PoseStamped()
            out.header = msg.header
            out.pose.position.x, out.pose.position.y = h[0], h[1]
            out.pose.orientation.z, out.pose.orientation.w = math.sin(h[2] / 2), math.cos(h[2] / 2)
            self.pub.publish(out)

    rclpy.init()
    node = Detector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def parse_args(argv):
    """--ros-args 앞만 읽음(모르는 인자는 거부). 그 뒤는 rclpy.init()이 sys.argv에서 읽음."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--selftest", action="store_true", help="ROS 없이 합성 스캔으로 확인")
    ap.add_argument("--ns", default="amr1", help="로봇 이름공간")
    ap.add_argument("--scan", default="scan", help="스캔 토픽(이름공간 기준, B-19 ②). 들기 전에만 돌아 원래 scan이면 됨")
    return ap.parse_args(argv[:argv.index("--ros-args")] if "--ros-args" in argv else argv)


if __name__ == "__main__":
    a = parse_args(sys.argv[1:])
    sys.exit(selftest() if a.selftest else run_ros(a.ns, a.scan))
