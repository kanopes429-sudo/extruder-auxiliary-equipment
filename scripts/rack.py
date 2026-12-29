"""예전 방식(장면 v1~v4)의 놓기: 정해진 칸이나 거치대에 세워서, 또는 받침 위에 내려놓는다."""
import mujoco
import numpy as np

import build_scene as bs
from common import snap
from motion_old import BACK, SEAT


class Rack:
    def rack_xy(self):
        return next(t for t in self.tg if t["name"].split()[0] == self.slot)["pos"][:2]

    def rack_target(self, plate):
        """칸 위의 손끝 위치·자세와, 이어질 내려놓기 동작"""
        sx, sy = self.rack_xy()
        low = np.array([sx, sy, self.place_tip_z(dict(bs.PLATES)[plate])])
        return np.array([sx, sy, self.spec["up_z"]]), self.floor_q, ([(low, self.floor_q)], plate)

    def rack_down(self, plate):
        """내려놓기 (거치대는 받침에 얹기) → 집게를 물려 칸 위로 복귀"""
        tag, fq = f"{plate}→{self.slot}", self.floor_q
        above, _, ([(low, _)], _) = self.rack_target(plate)
        sx, sy, tz = low
        self.straight(f"{tag} 내려놓기", low, fq, plate)
        rack = self.spec["place"] == "rack"
        if rack:
            self.straight(f"{tag} 받침에 얹기", np.array([sx, sy, tz - SEAT]), fq, plate, touch=(f"rack_{self.slot}",))
        self.d.qpos[:] = 0
        self.d.qpos[self.ik[0]] = self.q
        mujoco.mj_kinematics(self.m, self.d)
        placed = dict(self.st["placed"])
        placed[plate] = self.W.place_pose(plate)
        self.st = dict(self.st, carry=None, placed=placed)
        self.frames[-1] = (self.frames[-1][0], snap(self.st), self.frames[-1][2])
        self.W.apply(self.st)
        if rack:
            # 집게 밑면 턱이 판 밑에 들어가 있어, 곧장 올리면 판과 4mm 겹친다 (12-23 확인) → 뒤로 물린 뒤 올라간다
            self.straight(f"{tag} 집게 물리기", np.array([sx + BACK, sy, tz - SEAT]), fq, plate)
            above = above + np.array([BACK, 0, 0])
        self.straight(f"{tag} 칸 위로 복귀", above, fq, plate)
        return True
