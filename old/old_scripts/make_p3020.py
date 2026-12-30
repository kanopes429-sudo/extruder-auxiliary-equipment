"""Doosan P3020 근사 모델 만들기 (models/p3020/p3020.xml, scene.xml).

두산로보틱스 공식 ROS 2 패키지(doosan-robot2, jazzy 브랜치)의 dsr_description2/urdf/p3020.urdf 값을 옮겼다.
- 관절 위치·축·범위·토크 한계: URDF 값 그대로 (joint_4 는 URDF 에서도 고정된 자리 표시용)
- 링크 질량·무게중심·관성: URDF 값 그대로
- 형상: URDF 는 STL 메시를 쓰지만 여기서는 받을 수 없어 캡슐·원기둥으로 단순화 (굵기는 추정)
MuJoCo 없이 파이썬 표준 라이브러리만으로 돈다.

    uv run python scripts/make_p3020.py
    uv run python scripts/check_p3020_fk.py     # URDF 값으로 계산한 손목 끝 위치와 모델이 맞는지 (MuJoCo 필요)
"""
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "old_models" / "p3020"
PI = math.pi

# ---- URDF 값 (p3020.urdf) ----
# 관절: (이름, 부모 몸체, 자식 몸체, xyz, rpy, 움직이는지, 범위 rad, 토크 한계 N·m, 최고 속도 rad/s)
JOINTS = [
    ("joint_1", "base_link", "link_1", (0, 0, 0.3943), (0, 0, 0), True, 6.2832, 459, 1.7453),
    ("joint_2", "link_1", "link_2", (0, 0.2351, 0), (0, -1.5708, -1.5708), True, 2.1817, 841, 1.3963),
    ("joint_3", "link_2", "link_3", (1.01, 0, 0), (0, 0, 1.5708), True, 2.7925, 484, 1.3963),
    ("joint_4", "link_3", "link_4", (0, -0.89, -0.1731), (1.5708, 0, 0), False, 0, 0, 0),
    ("joint_5", "link_4", "link_5", (0, 0.1459, 0), (-1.5708, 0, 0), True, 6.2832, 70, 3.4907),
    ("joint_6", "link_5", "link_6", (0, -0.13, 0), (1.5708, 0, 0), True, 6.2832, 50, 6.2832),
]
# 링크: 질량 kg, 무게중심 xyz, 관성 (ixx iyy izz ixy ixz iyz)
LINKS = {
    "base_link": (9.55, (6e-06, -0.007232, 0.10749), (0.01, 0.01, 0.01, 0.00001, 0.00001, 0.00001)),
    "link_1": (28.624, (-1.1e-05, 0.11205, -0.065579), (0.69287, 0.36715, 0.46086, 0, 0, 0)),
    "link_2": (30.357, (0.4005, 5e-06, 0.006736), (0.17985, 4.5411, 4.4825, 0.000214, 0.00018611, 0)),
    "link_3": (2.836, (1.8e-05, -0.010564, -0.12656), (0.01971, 0.017956, 0.017026, 0, 0, 3.5784e-06)),
    "link_4": (6.057, (-2.2e-05, -0.12656, -0.30746), (0.56389, 0.56341, 0.023517, 0, 0, 0)),
    "link_5": (2.959, (2.9e-05, -0.00224, -0.050131), (0.016572, 0.013688, 0.0099949, 0, 0, 0)),
    "link_6": (1.087, (-0.000232, -0.027102, -0.055618), (0.007557, 0.0071074, 0.0078136, 0, 0, 0)),
}
# 대기 자세: 어깨 회전 90°(오른쪽 통로에서 금형 쪽), 팔을 접고 플랜지가 아래를 봄 (j5 = 180° - j2 - j3)
HOME = (PI / 2, 0.0, 2.2, PI - 2.2, 0.0)

# ---- 형상 (추정, 몸체 좌표 기준. 캡슐 = fromto 두 점 + 반지름) ----
# 받침은 충돌을 끈다 (UR20 모델과 같음): 카트에 고정돼 움직이지 않고, 켜 두면 어깨와 늘 겹친 것으로 잡힘 (12-07)
GEOMS = {
    "base_link": ['<geom name="p_base" type="cylinder" fromto="0 0 0 0 0 0.36" size="0.12" material="p_dark" contype="0" conaffinity="0"/>'],
    "link_1": ['<geom name="p_shoulder" fromto="0 0 -0.03 0 0 0.03" size="0.115" material="p_white"/>',
               '<geom name="p_shoulder_side" fromto="0 0 0 0 0.16 0" size="0.10" material="p_white"/>'],
    "link_2": ['<geom name="p_j2" type="cylinder" fromto="0 0 -0.09 0 0 0.07" size="0.11" material="p_blue"/>',
               '<geom name="p_upper" fromto="0.10 0 0 0.92 0 0" size="0.085" material="p_white"/>'],
    "link_3": ['<geom name="p_j3" type="cylinder" fromto="0 0 0.06 0 0 -0.20" size="0.09" material="p_blue"/>',
               '<geom name="p_fore" fromto="0 -0.08 -0.1731 0 -0.82 -0.1731" size="0.07" material="p_white"/>'],
    "link_4": ['<geom name="p_wrist_side" fromto="0 0 0 0 0.12 0" size="0.07" material="p_white"/>'],
    "link_5": ['<geom name="p_j5" type="cylinder" fromto="0 0 -0.07 0 0 0.07" size="0.075" material="p_blue"/>',
               '<geom name="p_wrist_down" fromto="0 -0.02 0 0 -0.10 0" size="0.065" material="p_white"/>'],
    "link_6": ['<geom name="p_flange" type="cylinder" fromto="0 0 -0.02 0 0 0" size="0.063" material="p_dark"/>'],
}


def f(x):
    return f"{x:.6f}".rstrip("0").rstrip(".") if abs(x) > 1e-12 else "0"


def quat_rpy(r, p, y):
    """URDF rpy (고정축 x→y→z 회전, R = Rz(y)·Ry(p)·Rx(r)) → 쿼터니언 w x y z"""
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def inertial(name):
    m, c, (ixx, iyy, izz, ixy, ixz, iyz) = LINKS[name]
    return (f'<inertial pos="{f(c[0])} {f(c[1])} {f(c[2])}" mass="{m}" '
            f'fullinertia="{ixx} {iyy} {izz} {ixy} {ixz} {iyz}"/>')


def body_xml(name, depth):
    pad = "  " * depth
    lines = [pad + "  " + inertial(name)] + [pad + "  " + g for g in GEOMS[name]]
    if name == "link_6":
        lines.append(pad + '  <site name="attachment_site" pos="0 0 0" quat="1 0 0 0"/>')
    for jn, parent, child, xyz, rpy, act, rng, eff, _ in JOINTS:
        if parent != name:
            continue
        q = quat_rpy(*rpy)
        lines.append(f'{pad}  <body name="{child}" pos="{f(xyz[0])} {f(xyz[1])} {f(xyz[2])}" '
                     f'quat="{f(q[0])} {f(q[1])} {f(q[2])} {f(q[3])}">')
        if act:
            lines.append(f'{pad}    <joint name="{jn}" axis="0 0 1" range="{-rng} {rng}" class="{jn}"/>')
        lines.append(body_xml(child, depth + 1))
        lines.append(f"{pad}  </body>")
    return "\n".join(lines)


def p3020_xml():
    act = [j for j in JOINTS if j[5]]
    defaults = "\n".join(
        f'''      <default class="{jn}">
        <joint damping="{20 if eff > 100 else 5}" armature="0.3"/>
        <general forcerange="-{eff} {eff}" ctrlrange="{-rng} {rng}"/>
      </default>''' for jn, _, _, _, _, _, rng, eff, _ in act)
    actuators = "\n".join(f'    <general class="{jn}" name="{jn}" joint="{jn}"/>' for jn, *_ in act)
    home = " ".join(f(x) for x in HOME)
    return f'''<mujoco model="p3020">
  <!-- scripts/make_p3020.py 가 만든 근사 모델. 직접 고치지 말고 스크립트를 고친다.
       관절·질량·관성·토크 한계: 두산로보틱스 공식 URDF (doosan-robot2/dsr_description2/urdf/p3020.urdf).
       형상: 캡슐·원기둥 단순화 (실물 외형과 다름). -->
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast"/>

  <default>
    <default class="p3020">
      <general biastype="affine" gainprm="15000" biasprm="0 -15000 -1500"/>
      <geom type="capsule" group="0" density="0"/>
      <site size="0.001" rgba="0.5 0.5 0.5 0.3" group="4"/>
{defaults}
    </default>
  </default>

  <asset>
    <material name="p_white" rgba="0.92 0.92 0.92 1" specular="0.5" shininess="0.25"/>
    <material name="p_blue" rgba="0.15 0.35 0.65 1" specular="0.5" shininess="0.25"/>
    <material name="p_dark" rgba="0.2 0.2 0.2 1" specular="0.5" shininess="0.25"/>
  </asset>

  <worldbody>
    <body name="base_link" childclass="p3020">
{body_xml("base_link", 2)}
    </body>
  </worldbody>

  <actuator>
{actuators}
  </actuator>

  <keyframe>
    <key name="home" qpos="{home}" ctrl="{home}"/>
  </keyframe>
</mujoco>
'''


SCENE = '''<mujoco model="p3020 scene">
  <include file="p3020.xml"/>
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.1 0.1 0.1" specular="0 0 0"/>
    <global azimuth="120" elevation="-20"/>
  </visual>
  <asset>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3"
      markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>
  </worldbody>
</mujoco>
'''

README = '''# Doosan P3020 근사 모델

`scripts/make_p3020.py`가 만든 파일입니다. 직접 고치지 말고 스크립트를 고친 뒤 다시 만듭니다.

| 항목 | 출처·방법 |
|---|---|
| 관절 위치·축·범위 (5축: joint_1, 2, 3, 5, 6. joint_4는 고정된 자리 표시용) | 두산로보틱스 공식 URDF `doosan-robot2/dsr_description2/urdf/p3020.urdf` |
| 관절 토크 한계 (459 / 841 / 484 / 70 / 50 N·m) | 같은 URDF의 effort 값 |
| 관절 최고 속도 (100 / 80 / 80 / 200 / 360 °/s) | 같은 URDF의 velocity 값 (제조사 설명서와 같음) |
| 링크 질량·무게중심·관성 (합 약 81.5kg) | 같은 URDF |
| 형상 | URDF는 STL 메시를 쓰지만 받을 수 없어 캡슐·원기둥으로 단순화. 굵기는 추정 |

한계: 겉모양이 실물과 달라 부딪힘 판정은 근사입니다.

확인: `uv run python scripts/check_p3020_fk.py` (URDF 값으로 계산한 플랜지 위치와 모델이 맞는지)
'''


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "p3020.xml").write_text(p3020_xml(), encoding="utf-8")
    (OUT / "scene.xml").write_text(SCENE, encoding="utf-8")
    (OUT / "README.md").write_text(README, encoding="utf-8")
    print("models/p3020/p3020.xml, scene.xml, README.md")


if __name__ == "__main__":
    main()
