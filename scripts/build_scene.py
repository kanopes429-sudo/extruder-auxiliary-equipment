"""장면 파일 만들기: 아래 치수 표의 값으로 scenes/scene_v5_<통로>.xml 과 scenes/targets_v5_<통로>.json 을 만든다.
MuJoCo 없이 파이썬 표준 라이브러리만으로 돈다.

    uv run python scripts/build_scene.py

장면 v5: Doosan P3020(5축) + ㄷ자 틀 집게, 손목 카메라 1대와 3D 라이다 2대. 금형 판 6장을 가리킨 맨바닥에 놓는다 (모드 1).
예전 장면(v1~v4)을 만드는 코드는 old/old_scripts/build_scene.py 에 있다.
"""
import argparse
import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "scenes"

# ---- 치수 표 (docs/day06/mechanism_day06_v1.md)
#   놓을 곳은 작업자가 가리킨 지점 하나(x, y)로 받는다. 판 방향과 놓는 각도는 plan_path.py 가 그때 정한다
VERSIONS = {"v5": dict(
    robot="p3020",
    cart_top=0.60,                 # 카트 윗면(로봇 받침) 높이 m
    robot_xy=(0.20, 0.85),         # 로봇 위치 x, |y| m (오른쪽 통로는 y 음수)
    legs=(0.20, 0.20),             # 받침 다리: 앞뒤(x)와 통로 쪽(y)으로 카트보다 더 뻗은 길이 m (카트 넘어짐 대책)
    gap=0.35,                      # 금형 앞 틈 m (현장 30~40cm, 넓히면 50~60cm)
    plate_kg_per_cm=4.0,           # 판 무게: 두께 1cm 당 kg (현장 정보)
    # 집게 (ㄷ자 틀)
    post_len=0.10,                 # 손목 끝 → 위 가로대 세로 기둥 m
    top_gap=0.03,                  # 위 가로대와 판 윗면 사이 m
    arm_depth=0.0045,              # 좌우 팔·밑면 턱이 판 앞면 뒤로 들어가는 깊이 m (P3 1cm 를 잡아도 뒤 판과 5mm 이상)
    arm_front=0.025,               # 좌우 팔·밑면 턱이 판 앞면 앞(틈 쪽)으로 나오는 길이 m (당길 때 휘지 않게)
    arm_w=0.015,                   # 좌우 팔 폭 m
    lip=0.02,                      # 밑면 턱이 판 아래로 들어가는 길이 m
    drive_kg=1.8, grip_n=800.0,    # 집게 구동부 무게 kg (가정, 가로대에 더함 → 집게 4.0kg), 패드 한쪽이 누르는 힘 N
    wrist_cam=(-0.05, 0.09, 0.035, 20),   # 손목 카메라: 집게 좌표 x, y, z m 와 아래로 숙인 각도 °
    # 놓기
    lay_deg=25,                    # 놓는 각도 °: 집게 턱이 바닥에 안 닿고 판이 스스로 넘어갈 만큼만
    row_gap=0.05,                  # 줄과 줄 사이 틈 m
    zone_r=0.7,                    # 지정한 구역: 레이저로 가리킨 점에서 이 거리 m 안에만 놓는다 (판의 모서리까지)
    # 힘과 무게의 한계
    load_max=30.0,                 # 집게를 포함해 들 수 있는 무게 kg (제조사 허용 무게)
    wrist_max=55.0, lay_load=0.8,  # 손목 꺾기 한계 N·m (설명서의 J5 허용 모멘트), 넘으면 안 되는 비율 (임의로 정한 값)
    lift_max=800.0, elbow_max=460.0, lift_load=0.7,   # 어깨 들기·팔꿈치 한계 N·m (설명서의 최대 허용 토크), 그중 쓸 비율 (직접 정한 값)
    # 6장을 이어서 놓아 볼 때 쓰는 시험용 지점 x, y m. 다른 지점은 --plan P1:1.21/-0.83 처럼 준다
    spots=dict(right=((1.91, -0.79), (1.87, -1.24), (1.59, -1.13), (1.60, -0.64), (1.30, -1.03), (1.30, -0.64)),
               left=((1.85, 1.20), (1.91, 0.76), (1.61, 0.81), (1.58, 1.18), (1.28, 1.15), (1.21, 0.70))))}
DIE_R = [[-1, 0, 0], [0, 1, 0], [0, 0, -1]]   # 손 자세 (행 = 세계 x·y·z, 열 = 집게 x·y·z 축). 집게 x 는 금형 쪽, z 는 아래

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


def robot_parts(robot):
    """models/<robot>/<robot>.xml 에서 default, asset, 몸통(body), actuator 부분을 꺼낸다."""
    s = (ROOT / "models" / robot / f"{robot}.xml").read_text(encoding="utf-8")
    default = re.search(r"(<default>.*</default>)\s*<asset>", s, re.S).group(1)
    asset = re.search(r"<asset>(.*?)</asset>", s, re.S).group(1)
    body = re.search(r"<worldbody>(.*?)</worldbody>", s, re.S).group(1)
    actuator = re.search(r"<actuator>(.*?)</actuator>", s, re.S).group(1)
    return default, asset, body, actuator


# ---------------------------------------------------------------- 집게
def wrist_cam_xml(p):
    """손목 카메라: 집게 기둥 옆. 집게 좌표에서 +x(판 쪽)를 보고 z(아래)로 숙인다"""
    x, y, z, deg = p["wrist_cam"]
    c, sn = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return f'''
                    <geom name="wrist_cam_body" type="box" size="0.012 0.045 0.0125" pos="{x} {y} {z}" rgba="0.1 0.1 0.1 1" mass="0.1" group="1"/>
                    <camera name="wrist_cam" pos="{x + 0.02 * c:.4f} {y} {z + 0.02 * sn:.4f}" xyaxes="0 1 0 {sn:.4f} 0 {-c:.4f}" fovy="58"/>'''


def gripper_xml(p, pos, quat):
    """ㄷ자 틀 집게. 판을 위·좌우·아래 가장자리에서 감싸고, 앞면·뒷면·유로에는 닿지 않는다.
    국소 좌표: x = 판 쪽(금형 쪽, 판 두께 방향), y = 판 폭 방향, z = 손목에서 멀어지는 방향(쓸 때 아래).
    기준점 tip = 판 앞면 가운데. 손목은 tip 바로 위 H 만큼."""
    hw, hh = PLATE_W / 2, PLATE_H / 2
    post, gap_top, dep, lip = p["post_len"], p["top_gap"], p["arm_depth"], p["lip"]
    beam_t = 0.02
    H = post + beam_t + gap_top + hh                     # 손목 끝 → 판 가운데
    z_bot = H + hh                                       # 판 밑면 (집게 좌표 z)
    front, aw = p["arm_front"], p["arm_w"]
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
                    <geom name="beam" type="box" size="0.02 {arm_y + aw / 2:.4f} {beam_t / 2:.4f}" pos="0 0 {post + beam_t / 2:.4f}" rgba="0.55 0.55 0.55 1" mass="{0.6 + p["drive_kg"]:g}"/>
                    <geom name="arm_near" type="box" size="{xh:.4f} {aw / 2:.4f} {(arm_z1 - arm_z0) / 2:.4f}" pos="{xa:.4f} {-arm_y:.4f} {(arm_z0 + arm_z1) / 2:.4f}" rgba="0.35 0.35 0.35 1" mass="0.35"/>
                    <geom name="arm_far" type="box" size="{xh:.4f} {aw / 2:.4f} {(arm_z1 - arm_z0) / 2:.4f}" pos="{xa:.4f} {arm_y:.4f} {(arm_z0 + arm_z1) / 2:.4f}" rgba="0.35 0.35 0.35 1" mass="0.35"/>
                    <geom name="lip_near" type="box" size="{xh:.4f} {lip_half:.4f} 0.005" pos="{xa:.4f} {-lip_y:.4f} {lip_z:.4f}" rgba="0.35 0.35 0.35 1" mass="0.1"/>
                    <geom name="lip_far" type="box" size="{xh:.4f} {lip_half:.4f} 0.005" pos="{xa:.4f} {lip_y:.4f} {lip_z:.4f}" rgba="0.35 0.35 0.35 1" mass="0.1"/>
                    <site name="tip" pos="0 0 {H:.4f}" size="0.012" rgba="1 0 1 1"/>
                    <!-- 들고 있는 판(held): 평소엔 투명·충돌 없음. 집게 좌표 y = 판 폭, z = 판 높이 -->
                    <geom name="held" type="box" size="0.025 {hw:.4f} {hh:.4f}" pos="0.0255 0 {H:.4f}" rgba="0.91 0.64 0.24 0" contype="0" conaffinity="0" mass="0.001"/>{"".join(pads)}{wrist_cam_xml(p)}
                  </body>'''


def path_spec(p, s):
    """작업에 쓰는 값: 판 1장의 손끝 경유점(판 앞면 가운데 기준 dx, dy, dz), 놓을 곳, 힘의 한계. plan_path.py 가 읽는다."""
    return dict(pre=[["판 앞", 0.12, 0, 0]], post=[["15mm 빼냄", 0.015, 0, 0], ["앞으로 빼냄", 0.12, 0, 0]],
                plan=",".join(f"P{k}:?" for k in range(1, 7)),        # ?: 무작위로 한 곳을 가리키고, 그 뒤로는 기억한 곳에
                plate_h=PLATE_H, die_R=DIE_R, spots={nm: [x, y] for nm, x, y in lay_spots(p, s)}, lay_deg=p["lay_deg"],
                row_gap=p["row_gap"], zone_r=p["zone_r"], grip_n=p["grip_n"], load_max=p["load_max"],
                wrist_nm=p["wrist_max"] * p["lay_load"], lift_nm=p["lift_max"] * p["lift_load"], elbow_nm=p["elbow_max"] * p["lift_load"])


def lay_spots(p, s):
    """맨바닥 시험용 지점 (이름, x, y)"""
    return [(f"D{k}", *v) for k, v in enumerate(p["spots"]["right" if s < 0 else "left"], 1)]


def targets(p, s):
    """닿아야 할 곳 목록 (장면에 노란 점으로 표시). s = -1 오른쪽 통로, +1 왼쪽 통로."""
    sp, fr, t = path_spec(p, s), fronts(), []
    for tag, pl in (("1", "P1"), ("2", "P6")):
        xf = fr[pl]
        t.append(dict(name=f"A{tag} {pl} 잡기", func="F-03", pos=[xf, 0.0, PLATE_Z], R=DIE_R))
        for k, (nm, dx, dy, dz) in enumerate(sp["post"]):
            t.append(dict(name=f"{'BC'[k]}{tag} {pl} {nm}", func="F-09" if k == 0 else "F-12",
                          pos=[xf + dx, dy, PLATE_Z + dz], R=DIE_R))
    for nm, x, y in lay_spots(p, s):
        t.append(dict(name=f"{nm} 바닥 자리", func="F-20", pos=[x, y, 0.05 + PLATE_H / 2 + 0.35], R=DIE_R))   # 자리 위에 세워 든 높이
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


def scene_xml(p, s, default, asset, body, actuator, tg):
    rx, ry = p["robot_xy"]
    gap = p["gap"]
    m = re.search(r'<site name="attachment_site" pos="([^"]+)" quat="([^"]+)"/>', body)
    grip = gripper_xml(p, m.group(1), m.group(2))
    body = body.replace(m.group(0), m.group(0) + grip)
    env = []
    box = lambda n, c, h, rgba, extra="": env.append(
        f'<geom name="{n}" type="box" pos="{c[0]:.4f} {c[1]:.4f} {c[2]:.4f}" size="{h[0]:.4f} {h[1]:.4f} {h[2]:.4f}" rgba="{rgba}" {extra}/>')
    box("extruder", (-1.70, 0, 0.60), (1.50, 0.45, 0.60), "0.75 0.75 0.75 1")
    env.append('<geom name="barrel" type="cylinder" fromto="-3.0 0 1.5 -0.2 0 1.5" size="0.20" rgba="0.6 0.6 0.6 1"/>')
    box("die", (-0.10, 0, PLATE_Z), (0.10, 0.20, 0.20), "0.45 0.45 0.45 1")
    x = 0.0
    for name, th in PLATES:
        box(name, (x + th / 2, 0, PLATE_Z), (th / 2 - 0.0005, PLATE_W / 2, PLATE_H / 2), "0.91 0.64 0.24 1")
        x += th
    # 레이저 점: 평소엔 바닥 아래에 숨기고, 코드가 가리킨 곳으로 옮긴다
    env.append('<geom name="laser_dot" type="ellipsoid" size="0.001 0.01 0.0025" pos="0 0 -5" rgba="1 0.05 0.05 1" contype="0" conaffinity="0"/>')
    env += bolt_geoms(p, s)
    box("downstream", (STACK + gap + 2.0, 0, 0.80), (2.0, 0.40, 0.80), "0.81 0.89 0.95 1")     # 냉각수조
    for sg, nm in ((1, "neighbor_B"), (-1, "neighbor_A")):
        box(nm, (0.55, sg * 2.40, 0.85), (3.75, 0.45, 0.85), "0.85 0.85 0.85 1")
    box("cart", (rx, s * ry, p["cart_top"] / 2), (0.40, 0.35, p["cart_top"] / 2), "0.72 0.88 0.69 1")
    for nm, sx, sy in lay_spots(p, s):                       # 시험용 지점 표시 (보이기만 함)
        box(f"spot_{nm}", (sx, sy, 0.001), (0.03, 0.03, 0.001), "0.9 0.15 0.15 1", 'contype="0" conaffinity="0"')
    # 받침 다리: 카트를 세운 뒤 내림. 라인 쪽은 냉각수조에 막혀 카트 가장자리 그대로, 통로 쪽과 앞뒤로만 뻗음
    dx, dy = p["legs"]
    for k, (sx_, yy) in enumerate(((-1, ry - 0.30), (1, ry - 0.30), (-1, ry + 0.35 + dy), (1, ry + 0.35 + dy))):
        box(f"leg_{k + 1}", (rx + sx_ * (0.40 + dx), s * yy, 0.015), (0.04, 0.04, 0.015), "0.4 0.4 0.4 1")
    # 3D 라이다 2대: 카트 윗면의 마주 보는 두 귀퉁이. 1대가 팔에 가린 곳을 다른 1대가 본다
    # 1 = 앞·통로 쪽, 2 = 뒤·라인 쪽. 몸체는 뷰어에 처음부터 보이는 group 1. 광선 원점(site)은 높이 0.68m
    for k, (u, w) in enumerate(((0.35, 0.30), (-0.35, -0.30)), 1):
        lx, ly, top = rx + u, s * (ry + w), p["cart_top"]
        env.append(f'<geom name="lidar{k}" type="cylinder" pos="{lx:.4f} {ly:.4f} {top + 0.05:.4f}" size="0.04 0.05" rgba="0.15 0.35 0.8 1" group="1"/>')
        env.append(f'<site name="lidar{k}" pos="{lx:.4f} {ly:.4f} {top + 0.08:.4f}" size="0.01" rgba="0.15 0.35 0.8 1"/>')
    box("worker", (-0.60, -s * 1.20, 0.85), (0.15, 0.20, 0.85), "1 0.85 0.76 0.6", 'contype="0" conaffinity="0"')
    sites = "\n    ".join(
        f'<site name="T{i}" pos="{t["pos"][0]:.4f} {t["pos"][1]:.4f} {t["pos"][2]:.4f}" size="0.015" rgba="1 0.85 0 1"/>'
        for i, t in enumerate(tg))
    side = "right" if s < 0 else "left"
    hooks = ('<position name="hook_near" joint="hook_near" kp="500" ctrlrange="0 0.004"/>\n'
             '    <position name="hook_far" joint="hook_far" kp="500" ctrlrange="-0.004 0"/>')
    return f'''<mujoco model="die_change_{side}">
  <!-- scripts/build_scene.py 가 만든 파일. 직접 고치지 말고 스크립트의 치수 표를 고친다. -->
  <compiler angle="radian" meshdir="../models/{p["robot"]}/assets" autolimits="true"/>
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
    ap.add_argument("--version", default=None, choices=list(VERSIONS))
    a = ap.parse_args()
    OUT.mkdir(exist_ok=True)
    for ver, p in VERSIONS.items():
        if a.version and ver != a.version:
            continue
        default, asset, body, actuator = robot_parts(p["robot"])
        for s, side in ((-1, "right"), (1, "left")):
            tg = targets(p, s)
            (OUT / f"scene_{ver}_{side}.xml").write_text(scene_xml(p, s, default, asset, body, actuator, tg), encoding="utf-8")
            (OUT / f"targets_{ver}_{side}.json").write_text(
                json.dumps(dict(version=ver, side=side, params=p, path=path_spec(p, s), targets=tg),
                           ensure_ascii=False, indent=1), encoding="utf-8")
            print(f"scenes/scene_{ver}_{side}.xml  목표 {len(tg)}곳  ({p['robot']}, 틈 {p['gap']}m)")


if __name__ == "__main__":
    main()
