"""로봇 종류별 설정. 장면 파일을 읽은 뒤 detect(m) 로 고르면, 다른 스크립트는 R 의 값을 쓴다.

    import robots
    R = robots.detect(m)       # 모델의 관절 이름으로 UR(6축) / P3020(5축) 판단
    R.joints, R.ko, R.home, R.n, R.elbow, R.wrist ...
"""
import numpy as np

ROBOTS = {
    "ur": dict(
        label="UR (6축)",
        joints=["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"],
        ko=["어깨 회전", "어깨 들기", "팔꿈치", "손목1", "손목2", "손목3"],
        home=np.array([-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]),
        extended=np.array([0, 0, 0, -np.pi / 2, -np.pi / 2, 0.0]),   # 팔을 수평으로 끝까지 뻗은 자세 (기둥 수직, 0번은 어깨 회전 자리)
        elbow=2, wrist=4,                     # 팔 모양 구분에 쓰는 관절 번호 (팔꿈치 방향, 손목2 방향)
        base_bodies=("base", "shoulder_link"),
        speed_deg=np.array([120, 120, 150, 210, 210, 210.0]),     # UR20 제조사 관절 최고 속도
        payload=20.0,                         # UR20 제조사 허용 무게 kg (집게 포함)
        ft_range=(200.0, 20.0),               # 손목 힘·토크 센서 범위 N, N·m
    ),
    "p3020": dict(
        label="Doosan P3020 (5축)",
        joints=["joint_1", "joint_2", "joint_3", "joint_5", "joint_6"],
        ko=["어깨 회전", "어깨 들기", "팔꿈치", "손목 꺾기", "손목 회전"],
        home=np.array([np.pi / 2, 0.0, 2.2, np.pi - 2.2, 0.0]),
        extended=np.array([0, np.pi / 2, 0, np.pi / 2, 0.0]),
        elbow=2, wrist=None,                  # 손목 꺾기는 기둥 수직 조건으로 정해져 팔 모양 구분에 쓰지 않음
        base_bodies=("base_link", "link_1"),
        speed_deg=np.array([100, 80, 80, 200, 360.0]),            # URDF velocity (제조사 설명서와 같음)
        payload=30.0,                         # 제조사 허용 무게 kg (집게 포함)
        ft_range=None,                        # 손목 힘·토크 센서: 확인 못 함
    ),
}

BASE_BODIES = {b for r in ROBOTS.values() for b in r["base_bodies"]}   # 카트와 원래 붙어 있는 몸체


class _Robot:
    pass


R = _Robot()


def use(name):
    R.__dict__.clear()
    R.__dict__.update(ROBOTS[name])
    R.name, R.n = name, len(R.joints)
    return R


def detect(m):
    """모델에 joint_1 이 있으면 P3020, 아니면 UR"""
    import mujoco
    names = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(m.njnt)}
    return use("p3020" if "joint_1" in names else "ur")


def branch(q):
    """팔 모양: (팔꿈치 방향, 손목 방향). 같은 손끝 자세도 이 모양에 따라 관절값이 완전히 달라진다"""
    e = int(np.sign(q[R.elbow]))
    w = 0 if R.wrist is None else int(np.sign(np.sin(q[R.wrist])))
    return (e, w)


use("ur")
