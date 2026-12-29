"""판을 15mm 뺀 채 멈춰서 무게를 재고, 그 무게에 맞춰 뻗어도 되는 거리와 놓을 곳을 다시 정한 뒤 앞으로 뺀다."""
import mujoco
import numpy as np

from see import ENOUGH

HOLD = 25            # 멈춰서 무게를 재는 시간 (칸 수, 1칸 0.02초 = 0.5초)


class Weigh:
    def arm_force(self, plate, kg):
        """지금 자세에서 이 무게를 들 때 어깨 들기·팔꿈치·손목 꺾기 관절의 힘 N·m"""
        self.W.mass = dict(self.mass, **{plate: kg})
        self.W.apply(self.st)
        self.d.qpos[:], self.d.qvel[:] = 0, 0
        self.d.qpos[self.ik[0]] = self.q
        mujoco.mj_forward(self.m, self.d)
        return self.d.qfrc_bias[self.ik[1][1:4]].copy()

    def measure_kg(self, plate):
        """관절 힘에서 판 무게를 거꾸로 구한다. 잰 힘은 시뮬레이션의 정답 값으로 대신한다 (실제 센서의 오차는 넣지 않음)"""
        sensed = self.arm_force(plate, self.real_kg(plate))
        empty = self.arm_force(plate, 0.0)
        per_kg = self.arm_force(plate, 1.0) - empty
        return float((sensed - empty) @ per_kg / (per_kg @ per_kg))

    def weigh(self, plate, pointed):
        tag = f"{plate}→{self.slot}"
        kg = self.measure_kg(plate)
        before = self.reach_limit(plate)                     # 어림한 무게로 정했던 거리
        self.mass = dict(self.mass, **{plate: kg})
        self.W.mass = self.mass
        self.W.apply(self.st)
        self.sync_pose()
        far = self.reach_limit(plate)
        self.add(f"{tag} 무게 재기", "정지", [self.q] * HOLD, plate,
                 note=f"잰 무게 {kg:.1f}kg → 뻗어도 되는 거리 {before:.2f} → {far:.2f}m")
        total = float(self.m.body_subtreemass[self.W.gid]) + kg
        now, sp = np.abs(self.arm_force(plate, kg)), self.spec
        self.W.mass = self.mass
        self.W.apply(self.st)
        self.sync_pose()
        names = [n for n, f, most in zip(("어깨 들기", "팔꿈치", "손목 꺾기"), now, (sp["lift_nm"], sp["elbow_nm"], sp["wrist_nm"])) if f > most]
        if names:
            self.add(f"{tag} 옮길 수 있나", "거절", [], None, miss=1,
                     note=f"{kg:.1f}kg 을 들면 금형 앞에서 이미 {', '.join(names)} 힘 제한을 넘음 → 붙잡은 채 멈추고 알림")
            return False
        if total > self.spec["load_max"] + 0.05:
            self.add(f"{tag} 옮길 수 있나", "거절", [], None, miss=1,
                     note=f"집게까지 {total:.1f}kg 으로 허용 {self.spec['load_max']:.0f}kg 을 넘음 → 붙잡은 채 멈추고 알림")
            return False
        there = np.hypot(*(np.array(self.spot(self.slot)) - self.arm_base))
        if there > far or not self.can_place(plate, self.slot) or not self.stays(plate, self.slot, pointed):
            for row in self.rows:                            # 정해 둔 자리를 취소하고, 잰 무게로 다시 찾는다
                row[:] = [x for x in row if x[0] != plate]
            self.rows = [row for row in self.rows if row]
            old, got = self.slot, self.choose_place(plate, pointed, held=True)
            if got is None:
                self.add(f"{tag} 옮길 수 있나", "거절", [], None, miss=1,
                         note=f"잰 무게로는 지정한 구역에 놓을 수 있는 자리가 없음 (뻗어도 되는 거리 {far:.2f}m) → 붙잡은 채 멈추고 알림")
                return False
            self.slot = got
            self.place_arm(self.q)                           # 판을 들고 있어 카메라로는 볼 수 없다
            clear = self.lidar_sees(self.floor_points(got)).mean()
            self.W.apply(self.st)
            self.sync_pose()
            self.segs[-1]["note"] += f" · 놓을 곳을 {old} 에서 {got} 로 바꿈" + ("" if clear >= ENOUGH else f" (라이다로 {100 * clear:.0f}%만 보임 → 작업자가 비었는지 확인한 뒤 옮김)")
        tag, w = f"{plate}→{self.slot}", self.spec["post"][1]
        return self.straight(f"{tag} {w[0]}", self.die_point(plate)(*w[1:]), self.die_q, plate)
