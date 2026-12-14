#!/usr/bin/env python3
"""파레트 모델 SDF를 만든다(4~5주차 로봇 실행 기능, 로봇 실행 상세설계 §4.2).

치수는 모두 이 파일의 상수 한 곳에서 바꾼다. **가안이며, 지도·좌표 기능(담당자 D)과 함께 정한다**(A 결정 2026-12-01).
가안 출처는 A 작업 기록 #470 3.2절이다. 윗판 0.48 × 0.48 m, 다리 0.03 × 0.03 m 네 귀퉁이, 다리 안쪽 0.42 m.
이 넓이·다리 간격은 이동 로봇이 다리 사이로 지나갈 폭에서 나왔다.
높이는 A 결정(2026-12-02, #542 「파레트 높이를 컨베이어 높이에 맞춰」)으로 윗면을 컨베이어 벨트 윗면 0.100 m에 맞췄다.
윗판 두께 0.015 m, 밑면 0.085 m(예전 두께 0.02·밑면 0.20·윗면 0.22 m). 일반 파레트처럼 낮고 납작하게 하고 팔이 놓는 높이를 낮춘다.

만드는 모델(원점 = 다리 바닥면 가운데, z 0이 바닥):
- `pallet`: 파레트만.
- `pallet_bolt_ab`: **지금 배치**(A 결정 2026-12-02, 12/2 팀 회의 확정, 로봇 실행 상세설계 §4.2.1). 볼트 A·B 상자 둘을
  팔 쪽 변(모델 +y 변)을 따라 나란히 얹는다. 상자 가운데는 파레트 가운데 기준 B (−0.075, +0.15)·A (+0.075, +0.15) m,
  상자 긴 변은 모델 y축(상자 모델 기준 yaw π/2). 분류 셀의 P1·P2 두 자리에 같은 모델을 이름만 바꿔 둔다.
- `pallet_bolt_a`·`pallet_bolt_b`·`pallet_nut`: **옛 배치**(파레트 하나에 상자 하나, A 결정 2026-12-01 → 2026-12-02 바꿈).
  파레트 윗판 가운데에 상자(`sort_bin_bolt_a`·`_bolt_b`·`sort_bin_nut`와 같은 크기·색)를 **같은 링크로 묶은 모델**.
  이동 로봇 시험 월드(`amr_pallet_test.sdf`)와 시험이 쓰므로 남긴다.
  - 상자를 따로 두고 마찰로 얹으면 들고 움직일 때 미끄러질 수 있다. 접촉 계산도 늘어난다(#456: 접촉이 비용을 1.5~5.9배로 키움).
  - 상자를 DetachableJoint로 하나 더 붙이면 플러그인·관절이 늘어난다.
  - 그래서 상자 충돌 모양 5개를 파레트 링크에 직접 넣었다. 상자는 파레트와 한 몸으로 움직인다.
  - 상자 안 부품은 시뮬 정리가 지우므로 상자만 따라오면 된다.

충돌 모양: 윗판 1 + 다리 4 = 5개(파레트), 상자 하나마다 + 바닥 1 + 벽 4(상자 하나 10개, 둘 15개). 메시 충돌 없음.
`FOOT_MODELS`의 모델(`pallet_bolt_ab`)은 다리 충돌 상자를 바닥에서 `FOOT_LIFT` 띄우고 다리마다 반지름 `FOOT_R` 구(`leg_xx_foot`)를
밑에 붙인다(#818, 충돌 19개). 바닥과 닿는 점이 다리 하나당 4 → 1점으로 줄어 측정 RTF가 10.8% 올랐다(운반·내린 자세 같음).
겉모양(visual)·질량·관성은 다리 전체 높이 그대로 둔다. 옛 배치 모델은 측정하지 않아 바꾸지 않는다.
DetachableJoint의 child_link 이름은 `link`다(scripts/amr_sdf.py가 이 이름으로 붙인다).

사용: python3 scripts/pallet_sdf.py        # simulation/models/pallet*/ 다섯 모델을 다시 쓴다
      python3 scripts/pallet_sdf.py --check  # 파일이 이 스크립트 출력과 같은지만 확인(다르면 종료 코드 1)
"""
import sys
from pathlib import Path

MODELS = Path(__file__).resolve().parent.parent / "simulation" / "models"

# ---- 파레트 치수(가안, 담당자 D와 함께 정함) ----
TOP_X = 0.48          # 윗판 가로(m)
TOP_Y = 0.48          # 윗판 세로(m)
TOP_T = 0.015         # 윗판 두께(m)
UNDERSIDE_Z = 0.085   # 윗판 밑면 높이(m). 윗면 = 0.100 m(벨트 윗면, sort_cell.sdf). 이동 로봇 들기 판 내림 윗면 0.074 m보다 1.1 cm 위(amr_lowdeck)
LEG = 0.03            # 다리 단면 한 변(m), 네 귀퉁이

# ---- 다리 발(구) 충돌(#818): 바닥 접촉점을 줄여 물리 계산을 덜어 냄 ----
FOOT_MODELS = ("pallet_bolt_ab",)   # 발을 붙이는 모델. 측정(RTF +10.8%)은 이 모델에서만 함
FOOT_R = 0.003        # 발 구 반지름(m). 다리 반폭 0.015 m 안
FOOT_LIFT = 0.002     # 다리 충돌 상자 밑면을 바닥에서 띄우는 높이(m). 구 윗점 2·FOOT_R = 0.006 m와 겹쳐 틈 없음

# ---- 질량(가안, 근거 아래) ----
WOOD_DENSITY = 500.0  # kg/m³. 가안: 연목 합판 밀도 범위(약 400~600)의 가운데로 잡은 값
BIN_MASS = 0.3        # kg. 가안: 얇은 플라스틱 상자 하나의 무게로 잡은 값(근거 없음)

# ---- 상자(지금 모델 sort_bin_* 와 같은 크기, scripts/write_sim_model_sdfs.py bin_sdf) ----
BIN_X, BIN_Y, BIN_H, BIN_WALL = 0.16, 0.12, 0.08, 0.004
BINS = {  # 모델 이름 → (상자 모델 이름, ambient, diffuse) — 색은 write_sim_model_sdfs.py MATS와 같음
    "pallet_bolt_a": ("sort_bin_bolt_a", (0.108, 0.264, 0.504), (0.18, 0.44, 0.84)),
    "pallet_bolt_b": ("sort_bin_bolt_b", (0.126, 0.378, 0.228), (0.21, 0.63, 0.38)),
    "pallet_nut": ("sort_bin_nut", (0.546, 0.324, 0.102), (0.91, 0.54, 0.17)),
}
WOOD = ((0.45, 0.33, 0.20), (0.62, 0.47, 0.30))   # 겉색(ambient, diffuse)

# ---- A·B 상자 둘을 얹은 파레트(지금 배치, A 결정 2026-12-02, 12/2 팀 회의 확정) ----
BIN_EDGE_MARGIN = 0.01   # 상자와 파레트 팔 쪽 변 사이(m), 로봇 실행 상세설계 §4.2.1(#530)
BIN_GAP = 0.03           # 두 상자 사이 틈(m), #530 계산에서 정한 값
# 상자 긴 변(BIN_X)이 모델 y축을 따르므로(yaw π/2) 모델 x 폭은 BIN_Y, y 폭은 BIN_X다.
AB_DX = BIN_Y / 2 + BIN_GAP / 2                    # 상자 가운데 x 오프셋 크기 0.075 m
AB_DY = TOP_Y / 2 - BIN_EDGE_MARGIN - BIN_X / 2    # 상자 가운데 y 오프셋 0.15 m(+y = 팔 쪽 변)
MULTI_BINS = {  # 모델 이름 → [(조각 이름 앞부분, 상자 종류 키(BINS), dx, dy)] — 상자는 모두 yaw π/2
    "pallet_bolt_ab": [("bin_b", "pallet_bolt_b", -AB_DX, AB_DY), ("bin_a", "pallet_bolt_a", AB_DX, AB_DY)],
}


def leg_inner_gap():
    """다리 안쪽 틈(m): (가로, 세로). 이동 로봇이 지나가는 폭."""
    return TOP_X - 2 * LEG, TOP_Y - 2 * LEG


def top_z():
    """윗판 윗면 높이(m). 상자 바닥이 놓이는 높이."""
    return UNDERSIDE_Z + TOP_T


def leg_collisions(name, pname, center, size):
    """다리 하나의 충돌 [(이름, 중심, 모양, 크기)]. 모양은 "box"(크기 xyz) 또는 "sphere"(크기 = (반지름,)).

    FOOT_MODELS가 아니면 다리 전체 상자 하나. FOOT_MODELS면 바닥에서 FOOT_LIFT 띄운 상자(윗면 높이 그대로)와
    바닥에 닿는 발 구 하나."""
    x, y, _ = center
    sx, sy, sz = size
    if name not in FOOT_MODELS:
        return [(pname, center, "box", size)]

    box_h = sz - FOOT_LIFT
    return [(pname, (x, y, FOOT_LIFT + box_h / 2), "box", (sx, sy, box_h)),
            (f"{pname}_foot", (x, y, FOOT_R), "sphere", (FOOT_R,))]


def _fmt(v):
    """SDF용 수 글(불필요한 0 없이)."""
    return f"{v:.6g}"


def _box_inertia(m, x, y, z):
    """직육면체 관성 (ixx, iyy, izz)."""
    return m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12


def _bin_shell(prefix, dx, dy, turned):
    """상자 하나의 조각 (이름, 중심, 크기) 5개. turned면 상자 긴 변이 모델 y축(yaw π/2)이라 x·y를 바꾼다."""
    z0, w = top_z(), BIN_WALL
    shell = [("floor", (0, 0, z0 + w / 2), (BIN_X, BIN_Y, w)),
             ("wall_py", (0, BIN_Y / 2 - w / 2, z0 + BIN_H / 2), (BIN_X, w, BIN_H)),
             ("wall_ny", (0, -(BIN_Y / 2 - w / 2), z0 + BIN_H / 2), (BIN_X, w, BIN_H)),
             ("wall_px", (BIN_X / 2 - w / 2, 0, z0 + BIN_H / 2), (w, BIN_Y, BIN_H)),
             ("wall_nx", (-(BIN_X / 2 - w / 2), 0, z0 + BIN_H / 2), (w, BIN_Y, BIN_H))]
    out = []
    for name, (x, y, z), (sx, sy, sz) in shell:
        if turned:   # 상자 기준 (x, y)를 90° 돌림: (x, y) → (−y, x), 크기는 x·y 바꿈
            x, y, sx, sy = -y, x, sy, sx
        out.append((f"{prefix}_{name}", (dx + x, dy + y, z), (sx, sy, sz)))
    return out


def _bins_of(name):
    """모델 이름의 상자 목록 [(조각 이름 앞부분, 상자 종류 키, dx, dy, 돌림 여부)]. 상자 없는 파레트는 빈 목록."""
    if name in MULTI_BINS:
        return [(prefix, kind, dx, dy, True) for prefix, kind, dx, dy in MULTI_BINS[name]]
    if name in BINS:
        return [("bin", name, 0.0, 0.0, False)]
    return []


def _parts(name):
    """(이름, 중심 x y z, 크기 x y z, 질량) 목록. 질량은 관성 합산에만 쓴다. name은 모델 이름(옛 호출의 bool도 받음)."""
    if isinstance(name, bool):   # 옛 호출 _parts(with_bin): True면 상자 하나 가운데
        name = "pallet_bolt_a" if name else "pallet"
    parts = [("top", (0, 0, UNDERSIDE_Z + TOP_T / 2), (TOP_X, TOP_Y, TOP_T), WOOD_DENSITY * TOP_X * TOP_Y * TOP_T)]
    lx, ly = TOP_X / 2 - LEG / 2, TOP_Y / 2 - LEG / 2
    for leg, sx, sy in (("leg_pp", 1, 1), ("leg_pn", 1, -1), ("leg_np", -1, 1), ("leg_nn", -1, -1)):
        parts.append((leg, (sx * lx, sy * ly, UNDERSIDE_Z / 2), (LEG, LEG, UNDERSIDE_Z),
                      WOOD_DENSITY * LEG * LEG * UNDERSIDE_Z))
    for prefix, _, dx, dy, turned in _bins_of(name):
        shell = _bin_shell(prefix, dx, dy, turned)
        vols = [s[0] * s[1] * s[2] for _, _, s in shell]
        parts += [(n, c, s, BIN_MASS * v / sum(vols)) for (n, c, s), v in zip(shell, vols)]
    return parts


def mass_properties(name):
    """(전체 질량, 질량 중심 z, ixx, iyy, izz) — 상자 조각들의 평행축 정리 합. name은 모델 이름(옛 호출의 bool도 받음).

    질량 중심 x·y가 0이 아닌 모델(상자를 한쪽에 얹은 pallet_bolt_ab)은 mass_center_xy로 따로 얻는다.
    관성 곱(ixy 등)은 0으로 둔다(근사, 상자 0.6 kg이 파레트 약 2.7 kg에 비해 작음)."""
    parts = _parts(name)
    m = sum(p[3] for p in parts)
    cx = sum(p[3] * p[1][0] for p in parts) / m
    cy = sum(p[3] * p[1][1] for p in parts) / m
    cz = sum(p[3] * p[1][2] for p in parts) / m
    ixx = iyy = izz = 0.0
    for _, (x, y, z), (sx, sy, sz), pm in parts:
        a, b, c = _box_inertia(pm, sx, sy, sz)
        dx, dy, dz = x - cx, y - cy, z - cz
        ixx += a + pm * (dy * dy + dz * dz)
        iyy += b + pm * (dx * dx + dz * dz)
        izz += c + pm * (dx * dx + dy * dy)
    return m, cz, ixx, iyy, izz


def mass_center_xy(name):
    """질량 중심 (x, y)(m). 상자가 가운데에 있거나 없으면 (0, 0)."""
    parts = _parts(name)
    m = sum(p[3] for p in parts)
    return sum(p[3] * p[1][0] for p in parts) / m, sum(p[3] * p[1][1] for p in parts) / m


def model_sdf(name):
    """모델 이름(`pallet` 또는 BINS의 키)의 SDF 글."""
    bins = _bins_of(name)
    with_bin = bool(bins)
    m, cz, ixx, iyy, izz = mass_properties(name)
    cx, cy = mass_center_xy(name)
    ix, iy = leg_inner_gap()
    out = ['<?xml version="1.0"?>',
           '<!-- scripts/pallet_sdf.py가 만든 파일. 직접 고치지 말고 스크립트 상수를 바꾼 뒤 다시 만든다.',
           f'  파레트 치수는 가안(지도·좌표 기능 담당자 D와 함께 정함, A 결정 2026-12-01; 출처 A 작업 기록 #470 3.2절):',
           f'  윗판 {_fmt(TOP_X)} x {_fmt(TOP_Y)} x {_fmt(TOP_T)} m, 밑면 {_fmt(UNDERSIDE_Z)} m, 다리 {_fmt(LEG)} x {_fmt(LEG)} m 네 귀퉁이,',
           f'  다리 안쪽 {_fmt(ix)} x {_fmt(iy)} m. 원점 = 다리 바닥면 가운데. 링크 이름 link(DetachableJoint child_link).',
           f'  질량 {m:.3f} kg은 가안: 나무 밀도 {_fmt(WOOD_DENSITY)} kg/m³로 셈' + (f', 상자 {_fmt(BIN_MASS)} kg(근거 없음).' if with_bin else '.'),
           '  관성은 상자 조각들의 평행축 정리 합(스크립트가 셈). '
           + ('충돌 모양은 상자(box)와 다리 발 구(sphere) 4개, 메시 없음.' if name in FOOT_MODELS
              else '충돌 모양은 상자(box)만, 메시 없음.')]
    if name in FOOT_MODELS:
        out.append(f'  다리 충돌(#818): 상자를 바닥에서 {_fmt(FOOT_LIFT)} m 띄우고(윗면 {_fmt(UNDERSIDE_Z)} m 그대로) 다리마다 반지름 '
                   f'{_fmt(FOOT_R)} m 구(leg_xx_foot)를 밑에 붙임.')
        out.append('  바닥 접촉이 다리 하나당 4 → 1점, 측정 RTF +10.8%(운반·내린 자세 같음). visual·질량·관성은 다리 전체 높이 그대로.')
    if name in MULTI_BINS:
        out.append(f'  지금 배치(A 결정 2026-12-02, 12/2 팀 회의 확정, 로봇 실행 상세설계 §4.2.1): 상자 {len(bins)}개를 팔 쪽 변(+y)을 따라 나란히 얹음.')
        for prefix, kind, dx, dy, _ in bins:
            out.append(f'  {prefix}: {BINS[kind][0]}와 같은 크기·색, 가운데 ({_fmt(dx)}, {_fmt(dy)}) m, 긴 변이 y축(yaw π/2).')
        out.append('  상자는 파레트와 같은 링크(한 몸)다(pallet_sdf.py 머리 설명).')
    elif with_bin:
        bin_model, amb, dif = BINS[name]
        out.append(f'  윗판 가운데의 상자는 {bin_model}와 같은 크기({_fmt(BIN_X)} x {_fmt(BIN_Y)} x {_fmt(BIN_H)} m, 벽 {_fmt(BIN_WALL)} m)·색이고')
        out.append('  파레트와 같은 링크(한 몸)다: 들고 움직일 때 미끄러지지 않고 접촉·관절이 늘지 않는다(pallet_sdf.py 머리 설명).')
    out += ['-->', '<sdf version="1.9">', f'  <model name="{name}">', '    <link name="link">',
            '      <inertial>',
            f'        <pose>{cx:.6f} {cy:.6f} {cz:.6f} 0 0 0</pose>' if name in MULTI_BINS else f'        <pose>0 0 {cz:.6f} 0 0 0</pose>', f'        <mass>{m:.6f}</mass>',
            f'        <inertia><ixx>{ixx:.6g}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{iyy:.6g}</iyy><iyz>0</iyz><izz>{izz:.6g}</izz></inertia>',
            '      </inertial>']
    for pname, (x, y, z), (sx, sy, sz), _ in _parts(name):
        geo = f'<geometry><box><size>{_fmt(sx)} {_fmt(sy)} {_fmt(sz)}</size></box></geometry>'

        # 충돌: 다리는 모델에 따라 띄운 상자 + 발 구, 나머지는 겉모양과 같은 상자
        cols = (leg_collisions(name, pname, (x, y, z), (sx, sy, sz)) if pname.startswith("leg_")
                else [(pname, (x, y, z), "box", (sx, sy, sz))])
        for cname, (cx_, cy_, cz_), shape, csize in cols:
            if shape == "sphere":
                cgeo = f'<geometry><sphere><radius>{_fmt(csize[0])}</radius></sphere></geometry>'
            else:
                cgeo = f'<geometry><box><size>{" ".join(map(_fmt, csize))}</size></box></geometry>'
            out.append(f'      <collision name="{cname}"><pose>{_fmt(cx_)} {_fmt(cy_)} {_fmt(cz_)} 0 0 0</pose>{cgeo}</collision>')

        # 겉모양: 다리도 전체 높이 상자 그대로
        if not pname.startswith("bin_"):
            out.append(f'      <visual name="{pname}_visual"><pose>{_fmt(x)} {_fmt(y)} {_fmt(z)} 0 0 0</pose>{geo}')
            out.append(f'        <material><ambient>{" ".join(map(_fmt, WOOD[0]))} 1</ambient>'
                       f'<diffuse>{" ".join(map(_fmt, WOOD[1]))} 1</diffuse></material></visual>')
    for prefix, kind, dx, dy, turned in bins:
        _, amb, dif = BINS[kind]
        yaw = " 1.5708" if turned else " 0"
        out += [f'      <visual name="{prefix}_visual"><pose>{_fmt(dx)} {_fmt(dy)} {_fmt(top_z())} 0 0{yaw}</pose>',
                '        <geometry><mesh><uri>model://sort_bin/meshes/bin.stl</uri></mesh></geometry>',
                f'        <material><ambient>{" ".join(map(_fmt, amb))} 1</ambient><diffuse>{" ".join(map(_fmt, dif))} 1</diffuse>'
                '<specular>0.3 0.3 0.3 1</specular></material>',
                '      </visual>']
    out += ['    </link>', '  </model>', '</sdf>', '']
    return "\n".join(out)


def model_config(name):
    """model.config 글."""
    if name in MULTI_BINS:
        kinds = " and ".join(BINS[k][0] for _, k, _, _ in MULTI_BINS[name])
        desc = f"Pallet carrying {kinds} bins side by side as a single link (provisional size)."
    elif name == "pallet":
        desc = "Pallet (provisional size, to be fixed with the map/coordinates function)."
    else:
        desc = f"Pallet carrying one {BINS[name][0]} bin as a single link (provisional size)."
    return ('<?xml version="1.0"?>\n<model>\n'
            f'  <name>{name}</name>\n  <version>1.0</version>\n  <sdf version="1.9">model.sdf</sdf>\n'
            f'  <description>{desc} Generated by scripts/pallet_sdf.py.</description>\n</model>\n')


def names():
    """만드는 모델 이름 목록."""
    return ["pallet", *BINS, *MULTI_BINS]


def main(argv):
    """모델 파일을 쓰거나(--check면) 같은지 확인한다."""
    check = "--check" in argv
    bad = []
    for name in names():
        d = MODELS / name
        files = {d / "model.sdf": model_sdf(name), d / "model.config": model_config(name)}
        for path, text in files.items():
            if check:
                if not path.exists() or path.read_text(encoding="utf-8") != text:
                    bad.append(str(path))
            else:
                d.mkdir(parents=True, exist_ok=True)
                path.write_text(text, encoding="utf-8")
    if bad:
        print("다름:", *bad, sep="\n  ")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
