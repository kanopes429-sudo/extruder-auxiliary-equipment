"""로봇 설정 (Doosan P3020, 5축). 다른 스크립트는 R 의 값을 쓴다."""
import mujoco
import numpy as np


class R:
    label = "Doosan P3020 (5축)"
    joints = ["joint_1", "joint_2", "joint_3", "joint_5", "joint_6"]
    ko = ["어깨 회전", "어깨 들기", "팔꿈치", "손목 꺾기", "손목 회전"]
    n = len(joints)
    home = np.array([np.pi / 2, 0.0, 2.2, np.pi - 2.2, 0.0])
    extended = np.array([0, np.pi / 2, 0, np.pi / 2, 0.0])    # 팔을 수평으로 끝까지 뻗은 자세
    speed_deg = np.array([100, 80, 80, 200, 360.0])           # URDF velocity (제조사 설명서와 같음)
    payload = 30.0                                            # 제조사 허용 무게 kg (집게 포함)


BASE_BODIES = {"base_link", "link_1"}                         # 카트와 원래 붙어 있는 몸체


def detect(m):
    """장면의 로봇이 P3020 인지 확인하고 설정을 돌려준다"""
    if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "joint_1") < 0:
        raise SystemExit("장면의 로봇이 P3020 이 아닙니다. 예전 장면은 old/old_scripts 의 코드로 엽니다.")
    return R


def branch(q):
    """팔 모양: 팔꿈치 방향 (1 또는 -1). 같은 손끝 자세도 이 모양에 따라 관절값이 완전히 달라진다"""
    return int(np.sign(q[2]))
