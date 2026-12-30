"""기구 확인용 장면 파일 만들기.

old/old_docs/day07/mechanism_day07.md 치수 표의 값으로 scenes/scene_<버전>_<통로>.xml 과
scenes/targets_<버전>_<통로>.json 을 만든다.
MuJoCo 없이 파이썬 표준 라이브러리만으로 돈다.

    uv run python scripts/build_scene.py            # 모든 버전·통로
    uv run python scripts/build_scene.py --version v2

버전
    v1: UR10e + L자 갈고리 집게(연결부 0.55m), 틈 0.10m, 옆에서 미끄러져 접근, 판을 눕혀 바닥에 놓기
    v2: UR20 근사 모델 + ㄷ자 틀 집게(B안), 틈 0.35m, 앞에서 접근, 볼트·볼트 공간·작업자 영역 추가
    v3: v2 와 같고 로봇만 Doosan P3020(5축, 공식 URDF 값), 판 무게는 현장 정보(두께 1cm 당 약 4kg → 5cm 판 20kg)
    v4: v3 에 손목 카메라와 레이저 점을 더함. 모드 1(금형에서 거치대로) 장면과 모드 2(거치대 안에서 옮기기) 장면을 따로 만듦
        scenes/scene_v4_<통로>.xml = 모드 1, scenes/scene_v4_mode2_<통로>.xml = 모드 2
"""
import argparse
import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "old_scenes"

# ---- 치수 표 (old/old_docs/day07/mechanism_day07.md 와 같게 유지) ----
VERSIONS = {
    "v1": dict(
        robot="ur10e",
        gripper="L",
        cart_top=0.60,          # 카트 윗면(로봇 받침) 높이 m
        robot_xy=(0.20, 0.85),  # 로봇 위치 x, |y| m (오른쪽 통로는 y 음수)
        bar_len=0.55,           # 집게 연결부: 손목 끝 → 받침판 중심 m
        hook_depth=0.035,       # 갈고리 팔이 판 두께 방향으로 들어가는 길이 m
        zone_center=(1.10, 0.85),  # 통로 바닥 내려놓기 구역 중심 x, |y|
        gap=0.10,               # 금형 앞 틈 m
        place="floor",          # 판을 눕혀 바닥에
        bolts=False,
    ),
    "v2": dict(
        robot="ur20",
        gripper="B",
        cart_top=0.60,
        robot_xy=(0.20, 0.85),
        post_len=0.10,          # ㄷ자 틀: 손목 끝 → 위 가로대 세로 기둥 m
        top_gap=0.03,           # 위 가로대와 판 윗면 사이 m
        arm_depth=0.0045,       # 좌우 팔·밑면 턱이 판 앞면 뒤로 들어가는 깊이 m (P3 1cm 를 잡아도 뒤 판과 5mm 이상)
        arm_front=0.025,        # 좌우 팔·밑면 턱이 판 앞면 앞(틈 쪽)으로 나오는 길이 m (당길 때 휘지 않게)
        arm_w=0.015,            # 좌우 팔 폭 m
        lip=0.02,               # 밑면 턱이 판 아래로 들어가는 길이 m
        zone_center=(1.10, 0.85),
        gap=0.35,               # 금형 앞 틈 m (현장 30~40cm, 넓히면 50~60cm)
        place="rack",           # 판을 세워 거치대에 (rack) / 받침대 위에 눕혀 (stand)
        rack_h=0.025,           # 거치대 받침 높이 m (집게 팔 아래끝이 바닥에 닿지 않게)
        stand_h=0.15,           # place="stand" 일 때 받침대 높이 m
        bolts=True,
    ),
}
# v3: 로봇을 P3020 으로 (판 20kg + 집게 2.1kg = 22.1kg 가 UR20 허용 20kg 을 넘어서, 12-07)
VERSIONS["v3"] = dict(VERSIONS["v2"], robot="p3020", plate_kg_per_cm=4.0,
                      legs=(0.20, 0.20),   # 받침 다리: 앞뒤(x)로 0.20m, 통로 쪽(y)으로 0.20m 더 뻗음 (12-07, 카트 넘어짐 대책)
                      sensors=True)        # 센서 기둥(금형 카메라) + 카트 앞 거치대 카메라 + 카트 윗면 귀퉁이 레이저 스캐너 4대 (12-16, 센서 설계서)
# v4: 레이저로 지정하는 두 모드 (12-23, docs/day04/scene_day04_v1.md)
VERSIONS["v4"] = dict(VERSIONS["v3"], wrist_cam=(-0.05, 0.09, 0.035, 20),   # 손목 카메라: 집게 좌표 x, y, z m 와 아래로 숙인 각도 °
                      laser_dot=True,
                      sensors="lidar",   # 카트에는 3D 라이다 2대만. 금형·거치대 카메라, 기둥, 스캐너 4대는 뺌 (12-28)
                      mode2=dict(stack=(("P1", "D6"), ("P2", "D7")),        # 처음 쌓인 판과 칸
                                 later="P3", later_xy=(2.00, 0.85)))        # 나중에 더할 판이 기다리는 곳 (로봇이 쓰지 않는 자리)
# v5: 거치대 없이 맨바닥에 놓기 (12-28, docs/day06/mechanism_day06_v1.md). 모드 1 만
#   놓을 곳은 작업자가 가리킨 지점 하나(x, y)로 받는다. 판 방향과 놓는 각도는 plan_path.py 가 그때 정한다
#   spots = 6장을 이어서 놓아 볼 때 쓰는 시험용 지점 (x, y m). 다른 지점은 --plan P1:1.21/-0.83 처럼 준다
VERSIONS["v5"] = dict(VERSIONS["v4"], place="lay", mode2=None,
                      lay_deg=25,                    # 놓는 각도 °: 집게 턱이 바닥에 안 닿고 판이 스스로 넘어갈 만큼만 (12-28)
                      row_gap=0.05,                  # 줄과 줄 사이 틈 m
                      zone_r=0.7,                    # 지정한 구역: 레이저로 가리킨 점에서 이 거리 m 안에만 놓는다 (판의 모서리까지)
                      drive_kg=1.8, grip_n=800.0,    # 집게 구동부 무게 kg (가정, 가로대에 더함 → 집게 4.0kg), 패드 한쪽이 누르는 힘 N (12-29)
                      load_max=30.0,                 # 집게를 포함해 들 수 있는 무게 kg (제조사 허용 무게)
                      wrist_max=55.0, lay_load=0.8,  # 손목 꺾기 한계 N·m (설명서의 J5 허용 모멘트), 넘으면 안 되는 비율 (임의로 정한 값)
                      lift_max=800.0, elbow_max=460.0, lift_load=0.7,   # 어깨 들기·팔꿈치 한계 N·m (설명서의 최대 허용 토크), 그중 쓸 비율 (직접 정한 값, 12-29)
                      spots=dict(right=((1.91, -0.79), (1.87, -1.24), (1.59, -1.13), (1.60, -0.64), (1.30, -1.03), (1.30, -0.64)),
                                 left=((1.85, 1.20), (1.91, 0.76), (1.61, 0.81), (1.58, 1.18), (1.28, 1.15), (1.21, 0.70))))

PLATES = [("P6", 0.05), ("P5", 0.05), ("P4", 0.04), ("P3", 0.01), ("P2", 0.04), ("P1", 0.04)]  # 금형 몸체 쪽부터
PLATE_W, PLATE_H, PLATE_Z = 0.30, 0.20, 1.50
STACK = sum(t for _, t in PLATES)        # 0.23
HOLE = (0.05, 0.03)                      # 유로 구멍 반폭, 반높이 m (표시용)
# 볼트 위치 (판 앞면 기준 y, z 오프셋 m). 귀퉁이 4 · 가장자리 4 · 유로 둘레 2
BOLTS = [(-0.12, -0.07), (0.12, -0.07), (-0.12, 0.07), (0.12, 0.07),
         (0, -0.085), (0, 0.085), (-0.135, 0), (0.135, 0),
         (-0.075, 0), (0.075, 0)]
LONG_BOLT, SHORT_BOLT = 0.15, 0.08       # 긴 볼트(P1 귀퉁이), 짧은 볼트 길이 m
ZONE_R, ZONE_EXTRA = 0.015, 0.05         # 볼트 공간 반지름, 볼트 길이에 더하는 여유 m


def fronts():
    out, x = {}, 0.0
    for name, th in PLATES:
        x += th
        out[name] = x
    return out


def ur_parts(robot):
    """models/<robot>/<robot>.xml 에서 default, asset, 몸통(body), actuator 부분을 꺼낸다."""
    s = (ROOT / "old_models" / robot / f"{robot}.xml").read_text(encoding="utf-8")
    default = re.search(r"(<default>.*</default>)\s*<asset>", s, re.S).group(1)
    asset = re.search(r"<asset>(.*?)</asset>", s, re.S).group(1)
    body = re.search(r"<worldbody>(.*?)</worldbody>", s, re.S).group(1)
    actuator = re.search(r"<actuator>(.*?)</actuator>", s, re.S).group(1)
    return default, asset, body, actuator


# ---------------------------------------------------------------- 집게
def gripper_L(p, pos, quat):
    """v1: 상하 대칭 갈고리 집게. 국소 좌표: x = 판 쪽(누르는 방향), y = 판 높이 방향, z = 연결부 방향."""
    L, d = p["bar_len"], p["hook_depth"]
    half_w = PLATE_W / 2
    arms = []
    for name, sgn in (("hook_near", -1), ("hook_far", 1)):
        zc = L + sgn * (half_w + 0.005)
        rng = "-0.05 0" if sgn < 0 else "0 0.05"
        tip_dz = -sgn * 0.0175
        arms.append(f'''
        <body name="{name}" pos="0 0 {zc:.4f}">
          <joint name="{name}" type="slide" axis="0 0 1" range="{rng}" damping="20"/>
          <geom name="{name}_arm" type="box" size="{d/2:.4f} 0.105 0.005" pos="{d/2:.4f} 0 0" rgba="0.35 0.35 0.35 1"/>
          <geom name="{name}_hook_lo" type="box" size="{d/2:.4f} 0.005 0.0175" pos="{d/2:.4f} -0.105 {tip_dz:.4f}" rgba="0.8 0.2 0.2 1"/>
          <geom name="{name}_hook_hi" type="box" size="{d/2:.4f} 0.005 0.0175" pos="{d/2:.4f} 0.105 {tip_dz:.4f}" rgba="0.8 0.2 0.2 1"/>
        </body>''')
    return f'''
                  <body name="gripper" pos="{pos}" quat="{quat}">
                    <geom name="bar" type="box" size="0.015 0.015 {(L - half_w)/2:.4f}" pos="-0.025 0 {(L - half_w)/2:.4f}" rgba="0.55 0.55 0.55 1" mass="1.5"/>
                    <geom name="backplate" type="box" size="0.005 0.09 {half_w:.4f}" pos="-0.005 0 {L:.4f}" rgba="0.3 0.3 0.3 1" mass="1.0"/>
                    <site name="tip" pos="0 0 {L:.4f}" size="0.012" rgba="1 0 1 1"/>
                    <!-- 들고 있는 판(held): 평소엔 투명·충돌 없음. 집게 좌표 y = 판 높이, z = 판 폭 -->
                    <geom name="held" type="box" size="0.025 {PLATE_H/2:.4f} {half_w:.4f}" pos="0.0255 0 {L:.4f}" rgba="0.91 0.64 0.24 0" contype="0" conaffinity="0" mass="0.001"/>{"".join(arms)}
                  </body>'''


def wrist_cam_xml(p):
    """손목 카메라: 집게 기둥 옆. 집게 좌표에서 +x(판 쪽)를 보고 z(아래)로 숙인다"""
    x, y, z, deg = p["wrist_cam"]
    c, sn = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return f'''
                    <geom name="wrist_cam_body" type="box" size="0.012 0.045 0.0125" pos="{x} {y} {z}" rgba="0.1 0.1 0.1 1" mass="0.1" group="1"/>
                    <camera name="wrist_cam" pos="{x + 0.02 * c:.4f} {y} {z + 0.02 * sn:.4f}" xyaxes="0 1 0 {sn:.4f} 0 {-c:.4f}" fovy="58"/>'''


def gripper_B(p, pos, quat):
    """v2: ㄷ자 틀 집게. 판을 위·좌우·아래 가장자리에서 감싸고, 앞면·뒷면·유로에는 닿지 않는다.
    국소 좌표: x = 판 쪽(금형 쪽, 판 두께 방향), y = 판 폭 방향, z = 손목에서 멀어지는 방향(쓸 때 아래).
    기준점 tip = 판 앞면 가운데. 손목은 tip 바로 위 H 만큼."""
    hw, hh = PLATE_W / 2, PLATE_H / 2
    post, gap_top, dep, lip = p["post_len"], p["top_gap"], p["arm_depth"], p["lip"]
    beam_t = 0.02
    H = post + beam_t + gap_top + hh                     # 손목 끝 → 판 가운데
    z_bot = H + hh                                       # 판 밑면 (집게 좌표 z)
    front, aw = p.get("arm_front", 0.0), p.get("arm_w", 0.012)
    xa, xh = (0.0005 + dep - front) / 2, (dep - 0.0005 + front) / 2   # 팔·턱: 판 앞면 앞 front ~ 뒤 dep
    pxa, pxh = 0.0005 + dep / 2, dep / 2                 # 패드: 판 옆면만 누르므로 앞면 뒤쪽만
    arm_y = hw + 0.006 + aw / 2                          # 좌우 팔 중심 (판 옆면에서 6mm 띄움)
    arm_z0, arm_z1 = post, z_bot + 0.011                 # 팔 위끝(가로대) ~ 아래끝(턱 아래)
    lip_z = z_bot + 0.001 + 0.005                        # 턱: 판 밑면에서 1mm 아래, 두께 10mm
    lip_half = (arm_y - hw + lip) / 2                    # 턱: 팔 안쪽 면 ~ 판 안쪽 2cm
    lip_y = hw - lip + lip_half
    pads = []
    for name, sg, rng in (("hook_near", -1, "0 0.004"), ("hook_far", 1, "-0.004 0")):
        pads.append(f'''
                    <body name="{name}" pos="0 {sg * (hw + 0.004):.4f} {H:.4f}">
                      <joint name="{name}" type="slide" axis="0 1 0" range="{rng}" damping="20"/>
                      <geom name="{name}_pad" type="box" size="{pxh:.4f} 0.002 0.06" pos="{pxa:.4f} 0 0" rgba="0.8 0.2 0.2 1" mass="0.1"/>
                    </body>''')
    return f'''
                  <body name="gripper" pos="{pos}" quat="{quat}">
                    <geom name="post" type="box" size="0.02 0.02 {post / 2:.4f}" pos="0 0 {post / 2:.4f}" rgba="0.55 0.55 0.55 1" mass="0.4"/>
                    <geom name="beam" type="box" size="0.02 {arm_y + aw / 2:.4f} {beam_t / 2:.4f}" pos="0 0 {post + beam_t / 2:.4f}" rgba="0.55 0.55 0.55 1" mass="{0.6 + p.get("drive_kg", 0.0):g}"/>
                    <geom name="arm_near" type="box" size="{xh:.4f} {aw / 2:.4f} {(arm_z1 - arm_z0) / 2:.4f}" pos="{xa:.4f} {-arm_y:.4f} {(arm_z0 + arm_z1) / 2:.4f}" rgba="0.35 0.35 0.35 1" mass="0.35"/>
                    <geom name="arm_far" type="box" size="{xh:.4f} {aw / 2:.4f} {(arm_z1 - arm_z0) / 2:.4f}" pos="{xa:.4f} {arm_y:.4f} {(arm_z0 + arm_z1) / 2:.4f}" rgba="0.35 0.35 0.35 1" mass="0.35"/>
                    <geom name="lip_near" type="box" size="{xh:.4f} {lip_half:.4f} 0.005" pos="{xa:.4f} {-lip_y:.4f} {lip_z:.4f}" rgba="0.35 0.35 0.35 1" mass="0.1"/>
                    <geom name="lip_far" type="box" size="{xh:.4f} {lip_half:.4f} 0.005" pos="{xa:.4f} {lip_y:.4f} {lip_z:.4f}" rgba="0.35 0.35 0.35 1" mass="0.1"/>
                    <site name="tip" pos="0 0 {H:.4f}" size="0.012" rgba="1 0 1 1"/>
                    <!-- 들고 있는 판(held): 평소엔 투명·충돌 없음. 집게 좌표 y = 판 폭, z = 판 높이 -->
                    <geom name="held" type="box" size="0.025 {hw:.4f} {hh:.4f}" pos="0.0255 0 {H:.4f}" rgba="0.91 0.64 0.24 0" contype="0" conaffinity="0" mass="0.001"/>{"".join(pads)}{wrist_cam_xml(p) if p.get("wrist_cam") else ""}
                  </body>'''


# ---------------------------------------------------------------- 손 자세
def hand_R(p, s, where):
    """손(집게 좌표)의 자세 행렬 (행 = 세계 x,y,z 성분, 열 = 집게 x,y,z 축)."""
    if p["gripper"] == "L":
        if where == "die":
            return [[-1, 0, 0], [0, 0, 1], [0, 1, 0]] if s < 0 else [[-1, 0, 0], [0, 0, -1], [0, -1, 0]]
        return [[0, -1, 0], [0, 0, 1], [-1, 0, 0]] if s < 0 else [[0, 1, 0], [0, 0, -1], [-1, 0, 0]]
    # B: 금형 쪽 = 집게 x 는 -세계x, y 는 세계 y, z 는 아래
    if where == "die" or p["place"] in ("rack", "lay"):
        return [[-1, 0, 0], [0, 1, 0], [0, 0, -1]]
    # stand: 판을 눕힘 → 집게 x(두께) = 아래, y = 세계 y, z = 세계 +x (손목이 판 옆에)
    return [[0, 0, 1], [0, 1, 0], [-1, 0, 0]]


def place_z(p, th):
    """칸에 내려놓을 때 손끝(tip) 높이. th = 판 두께"""
    if p["place"] == "floor":
        return th + 0.01
    if p["place"] == "rack":
        return p["rack_h"] + 0.006 + PLATE_H / 2         # 판 밑면이 거치대 받침 위 6mm
    if p["place"] == "lay":
        return th + PLATE_H / 2 + 0.35                       # 자리 위에 세워 든 높이 (눕히는 동작은 plan_path.py)
    return p["stand_h"] + th + 0.005


def path_spec(p, s):
    """판 1장의 손끝 경유점 (판 앞면 가운데 기준 dx, dy, dz). plan_path.py 가 읽는다."""
    if p["gripper"] == "L":
        a, pull, side = 0.045, 0.015, s * 0.65
        pre = [["판 옆", a, side, 0], ["틈 안", a, 0, 0]]
        post = [["15mm 빼냄", pull, 0, 0], ["옆으로 꺼냄", pull, side, 0]]
    else:
        pre = [["판 앞", 0.12, 0, 0]]
        post = [["15mm 빼냄", 0.015, 0, 0], ["앞으로 빼냄", 0.12, 0, 0]]
    # 기본 작업 순서: v1 은 D1 부터, v2 는 작업자가 꺼낸 순서대로 가져가도록 바깥쪽(먼 칸)부터 채움.
    # v2 는 카트 모서리에 붙은 D1·D5 를 쓰지 않음 (내려갈 때 아래팔·손목이 카트에 닿음, 12-03 확인)
    plan = ("P1:D1,P2:D2,P3:D3,P4:D4,P5:D5,P6:D6" if p["gripper"] == "L"
            else "P1:D4,P2:D3,P3:D2,P4:D8,P5:D7,P6:D6")
    if p["place"] == "lay":
        plan = ",".join(f"P{k}:?" for k in range(1, 7))   # ?: 무작위로 한 곳을 가리키고, 그 뒤로는 기억한 곳에
    return dict(pre=pre, post=post, up_z=0.90 if p["place"] == "floor" else 0.60, plan=plan,
                place=p["place"], stand_h=p.get("stand_h", 0.0), rack_h=p.get("rack_h", 0.0), plate_h=PLATE_H,
                die_R=hand_R(p, s, "die"), place_R=hand_R(p, s, "place"), bolts=p["bolts"],
                **(dict(spots={nm: [x, y] for nm, x, y in lay_spots(p, s)}, lay_deg=p["lay_deg"],
                        row_gap=p["row_gap"], zone_r=p["zone_r"], grip_n=p["grip_n"], load_max=p["load_max"], wrist_nm=p["wrist_max"] * p["lay_load"],
                        lift_nm=p["lift_max"] * p["lift_load"], elbow_nm=p["elbow_max"] * p["lift_load"]) if p["place"] == "lay" else {}))


def lay_spots(p, s):
    """맨바닥 시험용 지점 (이름, x, y)"""
    return [(f"D{k}", *v) for k, v in enumerate(p["spots"]["right" if s < 0 else "left"], 1)]


def slots(p, s):
    """바닥 칸 D1~D8 의 (이름, x, y). D1~D4 = 통로 바깥쪽 줄(금형 쪽 → 먼 쪽), D5~D8 = 라인 쪽 줄"""
    zx, zy = p["zone_center"]
    out, k = [], 1
    for row in (-0.175, 0.175):
        for col in (-0.3375, -0.1125, 0.1125, 0.3375):
            out.append((f"D{k}", zx + col, s * (zy + row * (1 if s > 0 else -1))))
            k += 1
    return out


def targets(p, s):
    """닿아야 할 곳 목록. s = -1 오른쪽 통로, +1 왼쪽 통로."""
    die_R, place_R = hand_R(p, s, "die"), hand_R(p, s, "place")
    sp = path_spec(p, s)
    fr = fronts()
    t = []
    for tag, pl in (("1", "P1"), ("2", "P6")):
        xf = fr[pl]
        t.append(dict(name=f"A{tag} {pl} 잡기", func="F-03", pos=[xf, 0.0, PLATE_Z], R=die_R))
        for k, (nm, dx, dy, dz) in enumerate(sp["post"]):
            t.append(dict(name=f"{'BC'[k]}{tag} {pl} {nm}", func="F-09" if k == 0 else "F-12",
                          pos=[xf + dx, dy, PLATE_Z + dz], R=die_R))
    if p["place"] == "lay":
        for nm, x, y in lay_spots(p, s):
            t.append(dict(name=f"{nm} 바닥 자리", func="F-20", pos=[x, y, place_z(p, 0.05)], R=place_R))
        return t
    for nm, x, y in slots(p, s):
        t.append(dict(name=f"{nm} 바닥 칸", func="F-15", pos=[x, y, place_z(p, 0.05)], R=place_R))
    return t


# ---------------------------------------------------------------- 장면
def bolt_geoms(p, s):
    """유로 구멍·볼트 머리(보이기만), 볼트 공간·작업자 영역(투명, 처음엔 충돌 꺼짐 → 코드가 필요할 때 켬)"""
    out = []
    fr = fronts()
    for name, th in PLATES:
        xf = fr[name]
        out.append(f'<geom name="{name}_hole" type="box" pos="{xf + 0.0006:.4f} 0 {PLATE_Z}" '
                   f'size="0.0005 {HOLE[0]} {HOLE[1]}" rgba="0.25 0.18 0.1 1" contype="0" conaffinity="0"/>')
        for k, (u, v) in enumerate(BOLTS):
            y, z = u, PLATE_Z + v
            out.append(f'<geom name="{name}_bolt{k}" type="cylinder" fromto="{xf - 0.001:.4f} {y:.4f} {z:.4f} '
                       f'{xf + 0.002:.4f} {y:.4f} {z:.4f}" size="0.009" rgba="0.15 0.15 0.15 1" contype="0" conaffinity="0"/>')
            length = (LONG_BOLT if (name == "P1" and k < 4) else SHORT_BOLT) + ZONE_EXTRA
            out.append(f'<geom name="zone_{name}_{k}" type="cylinder" fromto="{xf + 0.001:.4f} {y:.4f} {z:.4f} '
                       f'{xf + length:.4f} {y:.4f} {z:.4f}" size="{ZONE_R}" rgba="0.2 0.4 1 0" contype="0" conaffinity="0"/>')
        # 작업자 영역: 이 판 앞 틈 안, 작업자 쪽(로봇 반대편) 절반
        x0, x1 = xf + 0.03, xf + p["gap"] - 0.02
        y1 = -s * 0.60
        out.append(f'<geom name="zone_worker_{name}" type="box" pos="{(x0 + x1) / 2:.4f} {y1 / 2:.4f} 1.475" '
                   f'size="{(x1 - x0) / 2:.4f} {abs(y1) / 2:.4f} 0.225" rgba="1 0.5 0.2 0" contype="0" conaffinity="0"/>')
    return out


def cam_xml(name, pos, look, fovy):
    """pos 에서 look 을 바라보는 카메라. MuJoCo 카메라는 자기 -z 방향을 보고 y 가 위"""
    f = [look[i] - pos[i] for i in range(3)]
    n = sum(v * v for v in f) ** 0.5
    f = [v / n for v in f]
    r = [f[1], -f[0], 0.0]                                   # f × (0,0,1)
    n = sum(v * v for v in r) ** 0.5
    r = [v / n for v in r]
    u = [r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]]   # r × f
    xy = " ".join(f"{v:.4f}" for v in r + u)
    return f'<camera name="{name}" pos="{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}" xyaxes="{xy}" fovy="{fovy}"/>'


def scene_xml(p, s, default, asset, body, actuator, tg, mode2=False):
    rx, ry = p["robot_xy"]
    zx, zy = p["zone_center"]
    gap = p["gap"]
    m = re.search(r'<site name="attachment_site" pos="([^"]+)" quat="([^"]+)"/>', body)
    grip = (gripper_L if p["gripper"] == "L" else gripper_B)(p, m.group(1), m.group(2))
    body = body.replace(m.group(0), m.group(0) + grip)
    env = []
    box = lambda n, c, h, rgba, extra="": env.append(
        f'<geom name="{n}" type="box" pos="{c[0]:.4f} {c[1]:.4f} {c[2]:.4f}" size="{h[0]:.4f} {h[1]:.4f} {h[2]:.4f}" rgba="{rgba}" {extra}/>')
    box("extruder", (-1.70, 0, 0.60), (1.50, 0.45, 0.60), "0.75 0.75 0.75 1")
    env.append('<geom name="barrel" type="cylinder" fromto="-3.0 0 1.5 -0.2 0 1.5" size="0.20" rgba="0.6 0.6 0.6 1"/>')
    box("die", (-0.10, 0, PLATE_Z), (0.10, 0.20, 0.20), "0.45 0.45 0.45 1")
    if mode2:
        # 거치대 칸에 세워 둔 판 + 나중에 더할 판. 판 앞면이 칸 중심 x 에 온다 (내려놓을 때와 같음)
        at = {nm: (sx, sy, p["rack_h"]) for nm, sx, sy in slots(p, s)}
        lx, ly = p["mode2"]["later_xy"]
        for name, (px, py, pz) in [(n, at[d]) for n, d in p["mode2"]["stack"]] + [(p["mode2"]["later"], (lx, s * ly, 0.0))]:
            th = dict(PLATES)[name]
            box(name, (px - th / 2, py, pz + PLATE_H / 2), (th / 2 - 0.0005, PLATE_W / 2, PLATE_H / 2), "0.91 0.64 0.24 1")
    else:
        x = 0.0
        for name, th in PLATES:
            box(name, (x + th / 2, 0, PLATE_Z), (th / 2 - 0.0005, PLATE_W / 2, PLATE_H / 2), "0.91 0.64 0.24 1")
            x += th
    if p.get("laser_dot"):
        # 레이저 점: 평소엔 바닥 아래에 숨기고, 코드가 가리킨 곳으로 옮긴다
        env.append('<geom name="laser_dot" type="ellipsoid" size="0.001 0.01 0.0025" pos="0 0 -5" rgba="1 0.05 0.05 1" contype="0" conaffinity="0"/>')
    if p["bolts"] and not mode2:
        env += bolt_geoms(p, s)
    box("downstream", (STACK + gap + 2.0, 0, 0.80), (2.0, 0.40, 0.80), "0.81 0.89 0.95 1")     # 냉각수조
    for sg, nm in ((1, "neighbor_B"), (-1, "neighbor_A")):
        box(nm, (0.55, sg * 2.40, 0.85), (3.75, 0.45, 0.85), "0.85 0.85 0.85 1")
    box("cart", (rx, s * ry, p["cart_top"] / 2), (0.40, 0.35, p["cart_top"] / 2), "0.72 0.88 0.69 1")
    if p["place"] == "lay":
        # 가리킨 지점 표시 (보이기만 함)
        for nm, sx, sy in lay_spots(p, s):
            box(f"spot_{nm}", (sx, sy, 0.001), (0.03, 0.03, 0.001), "0.9 0.15 0.15 1",
                'contype="0" conaffinity="0"')
    else:
        box("zone", (zx, s * zy, 0.0025), (0.45, 0.35, 0.0025), "1 0.96 0.76 1", 'contype="0" conaffinity="0"')
    if p.get("legs"):
        # 받침 다리: 카트를 세운 뒤 내림. 라인 쪽은 냉각수조에 막혀 카트 가장자리 그대로, 통로 쪽과 앞뒤로만 뻗음
        dx, dy = p["legs"]
        for k, (sx_, yy) in enumerate(((-1, ry - 0.30), (1, ry - 0.30), (-1, ry + 0.35 + dy), (1, ry + 0.35 + dy))):
            box(f"leg_{k + 1}", (rx + sx_ * (0.40 + dx), s * yy, 0.015), (0.04, 0.04, 0.015), "0.4 0.4 0.4 1")
    if p.get("sensors") == "lidar":
        # 3D 라이다 2대: 카트 윗면의 마주 보는 두 귀퉁이. 1대가 팔에 가린 곳을 다른 1대가 본다 (12-28)
        # 1 = 앞·통로 쪽, 2 = 뒤·라인 쪽. 몸체는 뷰어에 처음부터 보이는 group 1. 광선 원점(site)은 높이 0.68m
        for k, (u, w) in enumerate(((0.35, 0.30), (-0.35, -0.30)), 1):
            lx, ly, top = rx + u, s * (ry + w), p["cart_top"]
            env.append(f'<geom name="lidar{k}" type="cylinder" pos="{lx:.4f} {ly:.4f} {top + 0.05:.4f}" size="0.04 0.05" rgba="0.15 0.35 0.8 1" group="1"/>')
            env.append(f'<site name="lidar{k}" pos="{lx:.4f} {ly:.4f} {top + 0.08:.4f}" size="0.01" rgba="0.15 0.35 0.8 1"/>')
    elif p.get("sensors"):
        # 센서 기둥: 카트 뒤(금형 쪽)·통로 쪽. 꼭대기에 금형 세트 카메라. 귀퉁이는 스캐너 자리라 안쪽으로 8cm 들임 (12-16)
        # 높이 1.25m: 2.1m 로 했더니 금형 쪽으로 뻗은 아래팔이 기둥에 자주 걸려 팔꿈치보다 낮게 (12-07)
        # 기둥·카메라·스캐너 몸체는 group 3: 센서 광선 계산(sensor_check.py)에서 자기 몸체에 막히지 않게 뺀다 (충돌 검사는 그대로)
        mx, my, mz = rx - 0.27, s * (ry + 0.22), 1.25
        env.append(f'<geom name="sensor_mast" type="cylinder" fromto="{mx:.4f} {my:.4f} {p["cart_top"]:.4f} {mx:.4f} {my:.4f} {mz:.4f}" '
                   f'size="0.03" rgba="0.3 0.3 0.3 1" group="3"/>')
        env.append(cam_xml("die_cam", (mx, my, mz + 0.05), (0.12, 0.0, PLATE_Z), 58))      # 금형 세트 카메라 (깊이)
        # 거치대 카메라: 카트 앞면 가운데, 높이 0.50m. 기둥 꼭대기에 두면 D2·D6 이 카트 윗면 모서리에 가려져 옮김 (12-16)
        env.append(cam_xml("rack_cam", (rx + 0.43, s * ry, 0.50), (zx, s * zy, 0.0), 60))
        env.append(f'<geom name="rack_cam_body" type="box" pos="{rx + 0.43:.4f} {s * ry:.4f} 0.50" size="0.03 0.05 0.03" '
                   f'rgba="0.1 0.1 0.1 1" group="3"/>')
        # 레이저 스캐너 4대: 카트 윗면 네 귀퉁이에 볼트로 고정, 높이 0.66m, 저마다 카트 바깥쪽 270° (12-16)
        # 어느 통로에 서도, 카트를 돌려 세워도 똑같이 보이게 대칭으로. 카트 모서리를 파지 않아도 됨
        # 1 = 앞·라인 쪽, 2 = 앞·통로 쪽, 3 = 뒤·라인 쪽, 4 = 뒤·통로 쪽
        for k, (u, w) in enumerate(((0.35, -0.30), (0.35, 0.30), (-0.35, -0.30), (-0.35, 0.30)), 1):
            at = f'{rx + u:.4f} {s * (ry + w):.4f} {p["cart_top"] + 0.06:.4f}'
            env.append(f'<geom name="scanner{k}" type="cylinder" pos="{at}" size="0.04 0.06" rgba="0.9 0.8 0.1 1" group="3"/>')
            env.append(f'<site name="scanner{k}" pos="{at}" size="0.01" rgba="1 0 0 1"/>')
    if p["place"] == "rack":
        # 칸마다 판 밑면을 받치는 낮은 받침 (판 폭 가운데 20cm 만. 집게 턱·팔은 그 바깥으로 내려감)
        for nm, sx, sy in slots(p, s):
            box(f"rack_{nm}", (sx - 0.025, sy, p["rack_h"] / 2), (0.05, 0.10, p["rack_h"] / 2), "0.55 0.45 0.35 1")
    if p["place"] == "stand":
        box("stand", (zx, s * zy, p["stand_h"] / 2), (0.45, 0.35, p["stand_h"] / 2), "0.7 0.6 0.5 1")
    box("worker", (-0.60, -s * 1.20, 0.85), (0.15, 0.20, 0.85), "1 0.85 0.76 0.6", 'contype="0" conaffinity="0"')
    sites = "\n    ".join(
        f'<site name="T{i}" pos="{t["pos"][0]:.4f} {t["pos"][1]:.4f} {t["pos"][2]:.4f}" size="0.015" rgba="1 0.85 0 1"/>'
        for i, t in enumerate(tg))
    side = "right" if s < 0 else "left"
    if p["gripper"] == "L":
        hooks = ('<position name="hook_near" joint="hook_near" kp="500" ctrlrange="-0.05 0"/>\n'
                 '    <position name="hook_far" joint="hook_far" kp="500" ctrlrange="0 0.05"/>')
    else:
        hooks = ('<position name="hook_near" joint="hook_near" kp="500" ctrlrange="0 0.004"/>\n'
                 '    <position name="hook_far" joint="hook_far" kp="500" ctrlrange="-0.004 0"/>')
    return f'''<mujoco model="die_change_{side}">
  <!-- scripts/build_scene.py 가 만든 파일. 직접 고치지 말고 스크립트의 치수 표를 고친다. -->
  <compiler angle="radian" meshdir="../old_models/{p["robot"]}/assets" autolimits="true"/>
  <option integrator="implicitfast"/>
  {default}
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.25 0.25 0.25" specular="0 0 0"/>
    <global azimuth="210" elevation="-25"/>
  </visual>
  <asset>{asset}
    <texture type="2d" name="grid" builtin="checker" mark="edge" rgb1="0.92 0.92 0.92" rgb2="0.85 0.85 0.85" markrgb="0.7 0.7 0.7" width="300" height="300"/>
    <material name="grid" texture="grid" texuniform="true" texrepeat="2 2"/>
  </asset>
  <worldbody>
    <light pos="0 0 4" dir="0 0 -1" directional="true"/>
    <geom name="floor" type="plane" size="0 0 0.05" material="grid"/>
    <camera name="overview" pos="{rx + 2.2:.2f} {s * 2.6:.2f} 2.6" xyaxes="{-s * 0.71:.2f} 0.71 0 -0.33 {-s * 0.33:.2f} 0.89"/>
    {chr(10).join("    " + e for e in env).strip()}
    {sites}
    <body name="robot_mount" pos="{rx:.4f} {s * ry:.4f} {p["cart_top"]:.4f}">{body}
    </body>
  </worldbody>
  <actuator>{actuator}
    {hooks}
  </actuator>
</mujoco>
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--version", default=None)
    a = ap.parse_args()
    OUT.mkdir(exist_ok=True)
    for ver, p in VERSIONS.items():
        if a.version and ver != a.version:
            continue
        default, asset, body, actuator = ur_parts(p["robot"])
        for s, side in ((-1, "right"), (1, "left")):
            tg = targets(p, s)
            (OUT / f"scene_{ver}_{side}.xml").write_text(scene_xml(p, s, default, asset, body, actuator, tg), encoding="utf-8")
            (OUT / f"targets_{ver}_{side}.json").write_text(
                json.dumps(dict(version=ver, side=side, params=p, path=path_spec(p, s), targets=tg),
                           ensure_ascii=False, indent=1), encoding="utf-8")
            if p.get("mode2"):
                (OUT / f"scene_{ver}_mode2_{side}.xml").write_text(
                    scene_xml(p, s, default, asset, body, actuator, [], mode2=True), encoding="utf-8")
                print(f"scenes/scene_{ver}_mode2_{side}.xml  판 {len(p['mode2']['stack'])}장 + 나중에 {p['mode2']['later']}")
            print(f"scenes/scene_{ver}_{side}.xml  목표 {len(tg)}곳  ({p['robot']}, 집게 {p['gripper']}, 틈 {p['gap']}m)")


if __name__ == "__main__":
    main()
