"""UR20 근사 모델 만들기 (models/ur20/ur20.xml, scene.xml).

MuJoCo 모델 모음(Menagerie)에 UR20 이 없어서 직접 만든다.
- 관절 치수: Universal Robots 공개 DH 값 (d1, a2, a3, d4, d5, d6)
- 몸체 구조: Menagerie UR10e 와 같게 (몸체·관절 이름, 관절 축, 좌표 잡는 법) → 기존 코드가 그대로 돈다
- 형상: 메시 없이 캡슐·원기둥으로 단순화. 굵기는 UR10e 형상을 d4 비율(약 1.16배)로 키움
- 질량: 공개 링크 질량. 관성은 원기둥 근사. 관절 힘 한계는 공개 자료가 없어 추정값
MuJoCo 없이 파이썬 표준 라이브러리만으로 돈다.

    uv run python scripts/make_ur20.py
    uv run python scripts/check_ur20_fk.py      # DH 값과 모델이 맞는지 확인 (numpy 만 필요)
"""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "old_models" / "ur20"

# ---- Universal Robots 공개 DH 값 (UR20) ----
D1, A2, A3, D4, D5, D6 = 0.2363, 0.8620, 0.7287, 0.2010, 0.1593, 0.1543
# 링크 질량 kg (공개값: 어깨, 위팔, 아래팔, 손목1, 손목2, 손목3). 받침은 전체 64kg 에서 뺀 값
MASS = dict(base=3.1, shoulder=16.343, upper=29.632, fore=7.879, w1=3.054, w2=3.126, w3=0.846)

# ---- UR10e(Menagerie) 형상을 키우는 비율 ----
K = D4 / 0.174                 # 굵기·옆 방향 오프셋 비율 (약 1.155)
KU = A2 / 0.613                # 위팔 길이 비율
KF = A3 / 0.571                # 아래팔 길이 비율
KW = D5 / 0.12                 # 손목2 길이 비율

# 옆 방향 오프셋: UR10e 0.176 / 0.137 / 0.135 를 K 배. 합(0.176-0.137+0.135)*K = d4
S1, S2, S3 = 0.176 * K, 0.137 * K, 0.135 * K

# 관절 힘 한계 N·m (추정: UR20 이 20kg 를 1.75m 에서 들 때 필요한 정적 토크에 여유를 둔 값)
FORCE = dict(big=900, elbow=350, wrist=120)


def f(x):
    return f"{x:.4f}".rstrip("0").rstrip(".") if abs(x) > 1e-9 else "0"


def cyl_inertia(m, r, half):
    """원기둥 (축 = z) 관성: Ixx = Iyy = m(3r²+h²)/12, Izz = m r²/2"""
    h = 2 * half
    i = m * (3 * r * r + h * h) / 12
    return f"{i:.5f} {i:.5f} {m * r * r / 2:.5f}"


def ur20_xml():
    r = lambda x: f(x * K)
    return f'''<mujoco model="ur20">
  <!-- scripts/make_ur20.py 가 만든 근사 모델. 직접 고치지 말고 스크립트를 고친다.
       관절 치수: Universal Robots 공개 DH 값. 구조: Menagerie UR10e 와 같음. 형상: 캡슐·원기둥 단순화.
       관절 힘 한계(forcerange)는 공개 자료가 없어 추정값. -->
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast"/>

  <default>
    <default class="ur20">
      <joint axis="0 1 0" range="-6.28319 6.28319" armature="0.3"/>
      <general biastype="affine" ctrlrange="-6.2831 6.2831" gainprm="15000" biasprm="0 -15000 -1500"/>
      <geom type="capsule" group="0" density="0"/>
      <default class="big">
        <joint damping="30"/>
        <general forcerange="-{FORCE['big']} {FORCE['big']}"/>
      </default>
      <default class="elbow">
        <joint damping="15" range="-3.1415 3.1415"/>
        <general forcerange="-{FORCE['elbow']} {FORCE['elbow']}" ctrlrange="-3.1415 3.1415"/>
      </default>
      <default class="wrist">
        <joint damping="5"/>
        <general forcerange="-{FORCE['wrist']} {FORCE['wrist']}"/>
      </default>
      <site size="0.001" rgba="0.5 0.5 0.5 0.3" group="4"/>
    </default>
  </default>

  <asset>
    <material name="ur20_blue" rgba="0.49 0.678 0.8 1" specular="0.5" shininess="0.25"/>
    <material name="ur20_gray" rgba="0.82 0.82 0.82 1" specular="0.5" shininess="0.25"/>
    <material name="ur20_dark" rgba="0.2 0.2 0.2 1" specular="0.5" shininess="0.25"/>
  </asset>

  <worldbody>
    <body name="base" quat="0 0 0 -1" childclass="ur20">
      <inertial mass="{MASS['base']}" pos="0 0 0.05" diaginertia="{cyl_inertia(MASS['base'], 0.1225, 0.05)}"/>
      <geom name="ur20_base" type="cylinder" size="0.1225 0.05" pos="0 0 0.05" material="ur20_dark" contype="0" conaffinity="0"/>
      <body name="shoulder_link" pos="0 0 {f(D1)}">
        <inertial pos="0 0 0" mass="{MASS['shoulder']}" diaginertia="{cyl_inertia(MASS['shoulder'], 0.10, 0.08)}"/>
        <joint name="shoulder_pan_joint" class="big" axis="0 0 1"/>
        <geom size="{r(0.078)} {r(0.05)}" pos="0 0 {r(-0.02)}" material="ur20_blue"/>
        <body name="upper_arm_link" pos="0 {f(S1)} 0" quat="1 0 1 0">
          <inertial pos="0 0 {f(A2 / 2)}" mass="{MASS['upper']}" diaginertia="{cyl_inertia(MASS['upper'], 0.085, A2 / 2)}"/>
          <joint name="shoulder_lift_joint" class="big"/>
          <geom pos="0 {r(-0.05)} 0" quat="1 1 0 0" size="{r(0.078)} {r(0.08)}" material="ur20_blue"/>
          <geom size="{r(0.06)} {f(0.3 * KU)}" pos="0 0 {f(0.3 * KU)}" material="ur20_gray"/>
          <body name="forearm_link" pos="0 {f(-S2)} {f(A2)}">
            <inertial pos="0 0 {f(A3 / 2)}" mass="{MASS['fore']}" diaginertia="{cyl_inertia(MASS['fore'], 0.06, A3 / 2)}"/>
            <joint name="elbow_joint" class="elbow"/>
            <geom pos="0 {r(0.08)} 0" quat="1 1 0 0" size="{r(0.058)} {r(0.065)}" material="ur20_blue"/>
            <geom size="{r(0.043)} {f(0.28 * KF)}" pos="0 0 {f(0.29 * KF)}" material="ur20_gray"/>
            <body name="wrist_1_link" pos="0 0 {f(A3)}" quat="1 0 1 0">
              <inertial pos="0 {f(S3)} 0" mass="{MASS['w1']}" diaginertia="{cyl_inertia(MASS['w1'], 0.065, 0.08)}"/>
              <joint name="wrist_1_joint" class="wrist"/>
              <geom pos="0 {r(0.06)} 0" quat="1 1 0 0" size="{r(0.05)} {r(0.07)}" material="ur20_blue"/>
              <body name="wrist_2_link" pos="0 {f(S3)} 0">
                <inertial pos="0 0 {f(D5)}" mass="{MASS['w2']}" diaginertia="{cyl_inertia(MASS['w2'], 0.065, 0.08)}"/>
                <joint name="wrist_2_joint" axis="0 0 1" class="wrist"/>
                <geom size="{r(0.046)} {f(0.065 * KW)}" pos="0 0 {f(0.05 * KW)}" material="ur20_blue"/>
                <geom pos="0 {r(0.028)} {f(D5)}" quat="1 1 0 0" size="{r(0.046)} {r(0.043)}" material="ur20_blue"/>
                <body name="wrist_3_link" pos="0 0 {f(D5)}">
                  <inertial pos="0 {f(D6 - 0.03)} 0" mass="{MASS['w3']}" diaginertia="{cyl_inertia(MASS['w3'], 0.05, 0.025)}"/>
                  <joint name="wrist_3_joint" class="wrist"/>
                  <geom type="cylinder" pos="0 {f(D6 - 0.02)} 0" quat="1 1 0 0" size="{r(0.046)} 0.02" material="ur20_gray"/>
                  <site name="attachment_site" pos="0 {f(D6)} 0" quat="-1 1 0 0"/>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>
  </worldbody>

  <actuator>
    <general class="big" name="shoulder_pan" joint="shoulder_pan_joint"/>
    <general class="big" name="shoulder_lift" joint="shoulder_lift_joint"/>
    <general class="elbow" name="elbow" joint="elbow_joint"/>
    <general class="wrist" name="wrist_1" joint="wrist_1_joint"/>
    <general class="wrist" name="wrist_2" joint="wrist_2_joint"/>
    <general class="wrist" name="wrist_3" joint="wrist_3_joint"/>
  </actuator>

  <keyframe>
    <key name="home" qpos="-1.5708 -1.5708 1.5708 -1.5708 -1.5708 0" ctrl="-1.5708 -1.5708 1.5708 -1.5708 -1.5708 0"/>
  </keyframe>
</mujoco>
'''


SCENE = '''<mujoco model="ur20 scene">
  <include file="ur20.xml"/>

  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.1 0.1 0.1" specular="0 0 0"/>
    <rgba haze="0.15 0.25 0.35 1"/>
    <global azimuth="120" elevation="-20"/>
  </visual>

  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072"/>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3"
      markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>

  <worldbody>
    <light pos="0 -1 2" dir="0 0.8 -0.6"/>
    <light pos="0 0 1.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>
  </worldbody>
</mujoco>
'''

README = '''# UR20 근사 모델

`scripts/make_ur20.py`가 만든 파일입니다. 직접 고치지 말고 스크립트를 고친 뒤 다시 만듭니다.

| 항목 | 출처·방법 |
|---|---|
| 관절 치수 (d1 0.2363, a2 0.8620, a3 0.7287, d4 0.2010, d5 0.1593, d6 0.1543 m) | Universal Robots 공개 DH 값 |
| 링크 질량 (16.343 / 29.632 / 7.879 / 3.054 / 3.126 / 0.846 kg) | Universal Robots 공개값. 받침 3.1kg는 전체 64kg에서 뺀 추정 |
| 몸체·관절 이름, 축, 좌표 잡는 법 | MuJoCo Menagerie `universal_robots_ur10e`와 같음 |
| 형상 | 메시 없이 캡슐·원기둥. UR10e 형상을 d4 비율(약 1.16배)로 키움 |
| 관성 | 원기둥 근사 |
| 관절 힘 한계 (900 / 900 / 350 / 120 / 120 / 120 N·m) | **추정값** (공개 자료 없음) |

한계: 실제 UR20과 겉모양이 다르고, 관절 힘 한계는 추정이라 무게 판정은 제조사 허용 무게(20kg, 조건부 25kg) 기준으로 합니다.

확인: `uv run python scripts/check_ur20_fk.py` (DH 값으로 계산한 손끝 위치와 모델이 맞는지)
'''


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "ur20.xml").write_text(ur20_xml(), encoding="utf-8")
    (OUT / "scene.xml").write_text(SCENE, encoding="utf-8")
    (OUT / "README.md").write_text(README, encoding="utf-8")
    print(f"models/ur20/ur20.xml, scene.xml, README.md  (옆 오프셋 {S1:.4f} / {S2:.4f} / {S3:.4f}, 합 {S1 - S2 + S3:.4f} = d4)")


if __name__ == "__main__":
    main()
