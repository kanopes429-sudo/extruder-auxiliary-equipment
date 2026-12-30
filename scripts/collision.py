"""충돌 검사.

    check(q, ...)     이 자세가 안전한가? 가장 가까운 장애물까지 몇 mm 인가?
    classify(...)     이미 계산된 접촉을 나눈다
고정 설비, 판의 두께와 위치, 통로 쪽, 틈은 장면의 값을 그대로 쓴다.
"""
import mujoco
import numpy as np

MARGIN_FREE = 0.030      # 빈 공간 이동: 주변 장비와 3cm 보다 가까우면 위험
MARGIN_FINE = 0.005      # 정밀 구간(틈 안, 잡기, 내려놓기): 5mm
GRIPPER = ("gripper", "hook_near", "hook_far")
from kinematics import pose  # noqa: E402
from robots import BASE_BODIES  # noqa: E402  받침 몸체 이름 (로봇마다 다름)


def no_midphase(m):
    """MuJoCo 의 사전 걸러내기(midphase)를 끈다. 켜 두면 실행 중에 바꾼 것(들고 있는 판, 놓은 판, 볼트 공간, 여유 거리)과
    닿는 물체를 놓친다. 12-16 확인: 집게가 냉각수조와 4mm 겹치는데 접촉 0 으로 나왔음. 끄면 조금 느려질 뿐 빠짐이 없다"""
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_MIDPHASE


class Checker:
    def __init__(self, m, d, qadr, mount_id):
        self.m, self.d, self.qadr, self.mount = m, d, qadr, mount_id
        no_midphase(m)
        self.robot = np.array([m.body_rootid[m.geom_bodyid[g]] == mount_id for g in range(m.ngeom)])
        # 로봇 쪽 블록에 여유 거리를 주면, MuJoCo 가 그 거리 안에 들어온 물체도 접촉 후보로 알려 준다
        for g in range(m.ngeom):
            if self.robot[g]:
                m.geom_margin[g] = MARGIN_FREE
        self.gname = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "" for g in range(m.ngeom)]
        self.bname = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or "?" for g in range(m.ngeom)]
        self.n_checks = 0
        self.where = []                                      # 마지막 검사에서 문제가 난 곳 x, y, z (뷰어에 표시)

    def _short(self, g):
        if self.gname[g] == "held":
            return "held_plate"
        if self.gname[g].startswith("zone_worker"):
            return "zone_worker"
        if self.gname[g].startswith("zone_"):
            return "zone_bolt"
        return self.gname[g] if self.m.geom_bodyid[g] == 0 else self.bname[g]

    def check(self, q, plate=None, margin=MARGIN_FREE, touch=()):
        """자세 q 검사. plate = 지금 잡는 판(갈고리와 닿아도 정상).
        반환: (안전한지, 주변 장비까지 최소 거리 mm (없으면 margin), 문제 목록[(부위, 거리 mm)])
          - 로봇 ↔ 주변: 거리 < margin 이면 위험
          - 들고 있는 판 ↔ touch 에 적은 것(빼내기 시작할 때 바로 뒤 판): 원래 맞닿아 있으므로 실제로 겹칠 때만 위험
          - 로봇 ↔ 로봇: 실제로 겹칠 때만 위험 (팔 부품끼리는 원래 가까이 붙어 있어서)
          - 로봇 ↔ 볼트 공간·작업자 영역(켜져 있을 때): 들어가면 위험"""
        m, d = self.m, self.d
        pose(m, d, self.qadr, q, full=False)
        mujoco.mj_collision(m, d)
        self.n_checks += 1
        return self.classify(plate, margin, touch)

    def classify(self, plate=None, margin=MARGIN_FREE, touch=()):
        """이미 계산된 d.contact 를 분류한다 (mj_forward 나 mj_collision 을 먼저 부른 뒤). 반환은 check 와 같음"""
        d = self.d
        safe, clear, bad = True, margin * 1000, []
        self.where = []
        for k in range(d.ncon):
            c = d.contact[k]
            g = tuple(int(x) for x in c.geom) if hasattr(c, "geom") else (int(c.geom1), int(c.geom2))
            r0, r1 = self.robot[g[0]], self.robot[g[1]]
            if not r0 and not r1:
                continue
            if not r0:
                g, r0, r1 = (g[1], g[0]), True, r0
            a, b = self._short(g[0]), self._short(g[1])
            dist = float(c.dist)
            if r1:                                            # 로봇끼리
                if dist < 0:
                    safe = False
                    bad.append((f"{a}-{b}", dist * 1000))
                    self.where.append(np.array(c.pos))
                continue
            if b in ("zone_bolt", "zone_worker"):             # 볼트 공간·작업자 영역: 들어가면 위험 (여유 없이)
                if dist < 0:
                    safe = False
                    bad.append((f"{a}-{b}", dist * 1000))
                    self.where.append(np.array(c.pos))
                continue
            if b == plate and a in GRIPPER:                   # 잡는 판과 갈고리: 정상
                continue
            if b == "cart" and a in BASE_BODIES:  # 받침과 카트: 원래 붙어 있음
                continue
            if a == "held_plate" and b in touch:              # 바로 뒤 판: 겹칠 때만 위험
                if dist < 0:
                    safe = False
                    bad.append((f"{a}-{b}", dist * 1000))
                    self.where.append(np.array(c.pos))
                continue
            clear = min(clear, dist * 1000)
            if dist < margin:
                safe = False
                bad.append((f"{a}-{b}", dist * 1000))
                self.where.append(np.array(c.pos))
        return safe, clear, bad
