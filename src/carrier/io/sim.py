"""시뮬레이터와 잇는 곳. 인식, 이동, 집게가 함께 쓰는 장면 묶음을 정의한다.

장면은 run.py 나 시험이 만들어 perception.scene, arm.scene, gripper.scene 에 넣는다.

관련: docs/day09/software_day09_v1.md ④
"""

from dataclasses import dataclass


@dataclass
class Scene:
    """장면과, 시험에서 넣는 값."""

    model: object            # MuJoCo 모델 (MjModel)
    data: object             # MuJoCo 데이터 (MjData)
    side: str = "right"      # 통로. right 또는 left
    laser: tuple = None      # 레이저 점 x, y, z (m). 꺼져 있으면 None
    weight: float = 0.0      # 지금 든 판의 실제 무게 (kg)
    pull: float = 0.0        # 당기는 힘 (N)
    grip_force: float = 0.0  # 조이는 힘 (N)
    grip_pos: float = 0.0    # 집게 위치. 두 패드 사이의 간격 (mm)
