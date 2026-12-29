"""맨바닥에 내려놓는 동작: 손끝 자세, 기울이기, 모서리 대기, 풀기, 물러나기. 어디에 놓을지는 place_rule.py 가 정한다."""
import mujoco
import numpy as np

import build_scene as bs
import robots
from check_reach import POS_OK_MM, ROT_OK_DEG, solve_ik, unwrap
from collision import MARGIN_FINE, MARGIN_FREE
from common import STEP, branch, ik_candidates, quat_of, snap
from reach import STILL

LAY_HOLD = 75        # 집게를 천천히 푸는 시간 (칸 수, 1칸 0.02초 = 1.5초)
HIGH, LOW = 0.35, 0.06   # 자리 위에 세워 든 모서리 높이, 기울이기 시작하는 높이 m

HAND_HALF = 0.171    # 집게 폭의 절반 m


class Lay:
    # ---- 맨바닥이나 먼저 놓은 판 위에 눕혀 놓기 (v5)
    base = 0.0      # 지금 놓을 면의 높이 m (바닥 0, 판 더미 위면 그 윗면)

    def spot(self, slot):
        """놓을 지점 x, y: 시험용 지점 이름(D1) 또는 가리킨 좌표("1.21/-0.83")"""
        if slot in self.spec["spots"]:
            return self.spec["spots"][slot]
        return [float(v) for v in slot.split("/")]

    def arm_xy(self):
        """어깨 회전 축의 x, y"""
        return self.d.xanchor[self.m.joint(robots.R.joints[0]).id][:2]

    def arm_yaw(self, x, y):
        """팔이 이 지점으로 뻗는 방향 (rad). 팔이 어깨 축에서 옆으로 어긋나 있어 지점마다 하나로 정해진다"""
        if not hasattr(self, "arm_side"):
            m, d, sid = self.m, self.d, self.ik[4]
            d.qpos[:] = 0
            mujoco.mj_kinematics(m, d)
            j1, j2 = m.joint(robots.R.joints[0]).id, m.joint(robots.R.joints[1]).id
            self.arm_base = d.xanchor[j1][:2].copy()
            self.arm_side = abs(float((d.site_xpos[sid] - d.xanchor[j1]) @ d.xaxis[j2]))
        dx, dy = x - self.arm_base[0], y - self.arm_base[1]
        return float(np.arctan2(dy, dx) - np.arcsin(self.arm_side / np.hypot(dx, dy)))

    def lay_yaw(self, x, y):
        """판이 눕는 방향 (rad). 줄이 나란하도록, 모든 판을 팔이 가리킨 곳으로 뻗는 방향에 맞춘다"""
        return self.arm_yaw(*(self.spot(self.pointed) if self.pointed else (x, y)))

    def lay_pose(self, slot, th, deg, up, yaw=None):
        """기울기 deg, 판의 아래 모서리 높이 up 일 때 손끝 위치·자세. 판 앞면이 바깥, 뒷면이 바닥 쪽으로 눕는다.
        5축이라 기울이는 방향은 팔이 뻗은 방향뿐이다. 줄 방향과 어긋나면 한쪽이 낮아지므로, 집게 끝이 바닥에 닿지 않게 그만큼 높인다"""
        x, y = self.spot(slot)
        a, r = self.lay_yaw(x, y) if yaw is None else yaw, np.radians(deg)
        u, side, z = np.array([np.cos(a), np.sin(a), 0.0]), np.array([np.sin(a), -np.cos(a), 0.0]), np.array([0, 0, 1.0])
        edge = np.array([x, y, up + self.base]) + u * self.spec["plate_h"] / 2
        b = a
        for _ in range(4):                                       # 손끝 위치와 팔 방향이 서로 물려 있어 되풀이해 맞춘다
            c, w = np.array([np.cos(b), np.sin(b), 0.0]), np.array([-np.sin(b), np.cos(b), 0.0])
            T = np.outer(np.cos(r) * c + np.sin(r) * z, c) + np.outer(w, w) + np.outer(np.cos(r) * z - np.sin(r) * c, z)
            ax, ay, az = T @ -u, T @ side, T @ -z            # 손끝 x: 앞면 → 뒷면, y: 판의 폭, z: 손목 → 턱
            p = edge + z * abs(ay[2]) * HAND_HALF - ax * th - az * self.spec["plate_h"] / 2
            b = self.arm_yaw(*p[:2]) if yaw is None else yaw
        return p, quat_of(np.stack([ax, np.cross(az, ax), az], axis=1))

    def lay_move(self, name, slot, th, a, b, plate, touch=(), margin=MARGIN_FINE):
        """(기울기 °, 모서리 높이 m) a → b 를 가감속으로. 모서리의 x·y 는 고정하고 칸마다 이어 푼다"""
        qadr, dadr, lo, hi, sid = self.ik
        n = max(8, int(np.ceil(abs(b[0] - a[0]) / 1.5)), int(np.ceil(abs(b[1] - a[1]) / STEP * 1.5)))
        q, out = self.q, dict(qs=[], miss=0, bad=[], clear=MARGIN_FREE * 1000, jump=0)
        for i in range(1, n + 1):
            w = 0.5 - 0.5 * np.cos(np.pi * i / n)
            p, o = self.lay_pose(slot, th, a[0] + w * (b[0] - a[0]), a[1] + w * (b[1] - a[1]))
            qn, pe, re_ = solve_ik(self.m, self.d, qadr, dadr, lo, hi, sid, p, o, q, iters=150)
            qn = unwrap(qn, q, lo, hi)
            if not (pe < POS_OK_MM and re_ < ROT_OK_DEG) or np.abs(qn - q).max() > 0.25:
                out["miss"] = n - i + 1
                break
            _, cl, bad = self.ck.check(qn, plate, margin, touch)
            out["clear"] = min(out["clear"], cl)
            out["bad"] += bad
            out["qs"].append(qn)
            q = qn
        self.commit(name, "눕히기", [out], plate)
        return out["miss"] == 0

    def can_place(self, plate, slot):
        """잡기 전에: 가리킨 곳에서 눕혀 놓고 물러나는 동작이 끝까지 되는지 미리 풀어 본다 (지금 팔 모양 그대로)"""
        keep = (self.q, self.st, self.segs, self.frames)
        th, ok = dict(bs.PLATES)[plate], False
        self.st = dict(self.st, carry=plate, removed=self.st["removed"] + [plate], laying=True)
        self.W.apply(self.st)
        p, o = self.lay_pose(slot, th, 0, HIGH)
        safe, _ = ik_candidates(self.m, self.d, self.ik, self.ck, p, o, self.q, self.seeds, plate, MARGIN_FINE)
        for q in [q for q in safe if branch(q) == branch(keep[0])][:3]:
            self.q, self.segs, self.frames = q, [], [(q, snap(self.st), -1)]
            steps, _ = self.lay_steps()
            if all(self.lay_move("미리 보기", slot, th, a, b, plate, touch) for _, a, b, touch in steps) \
                    and not any(sg["bad"] for sg in self.segs) and self.force_ok():
                ok = True
                break
        self.q, self.st, self.segs, self.frames = keep
        self.W.apply(self.st)
        self.sync_pose()
        return ok

    def force_ok(self):
        """미리 풀어 본 동작에서 어깨 들기, 팔꿈치, 손목 꺾기 힘이 한계 안인가 (멈춰 있을 때의 힘)"""
        qadr, dadr = self.ik[0], self.ik[1]
        for q, _, _ in self.frames[::5]:
            self.d.qpos[:] = 0
            self.d.qpos[qadr] = q
            self.d.qvel[:] = 0
            mujoco.mj_forward(self.m, self.d)
            lift, elbow, wrist = np.abs(self.d.qfrc_bias[dadr[1:4]])
            if lift > STILL * self.spec["lift_nm"] or elbow > STILL * self.spec["elbow_nm"] or wrist > STILL * self.spec["wrist_nm"]:
                return False
        return True

    def lift_path(self, slot, th):
        """집게를 풀고 위로 빠지는 손끝 자세"""
        deg, up = self.lay_steps()[1]
        return [self.lay_pose(slot, th, deg, up + h) for h in np.linspace(0, 0.15, 16)]

    def lay_steps(self):
        """놓는 동작 [(이름, 시작, 끝 (기울기 °, 모서리 높이 m), 닿아도 되는 것)], 마지막 자세"""
        deg, rest = self.spec["lay_deg"], (self.spec["lay_deg"], 0.0005)
        return [("내리기", (0, HIGH), (0, LOW), ()), ("기울이기", (0, LOW), (deg, 0.05), ()),
                ("모서리 대기", (deg, 0.05), rest, ("floor", *self.st["placed"]))], rest

    def lay_target(self, plate):
        """자리 위에 세워 든 손끝 위치·자세와, 이어질 내리기 동작"""
        th = dict(bs.PLATES)[plate]
        return *self.lay_pose(self.slot, th, 0, HIGH), ([self.lay_pose(self.slot, th, 0, LOW)], plate)

    def lay_down(self, plate):
        """내리기 → 기울이기 → 모서리 대기 → 풀기 → 물러나기. 넘어갈 만큼만 기울이고, 눕는 것은 판에 맡긴다"""
        slot, th, tag = self.slot, dict(bs.PLATES)[plate], f"{plate}→{self.slot}"
        self.st = dict(self.st, laying=True)
        self.W.apply(self.st)
        steps, rest = self.lay_steps()
        end = rest[0]
        for nm, a, b, touch in steps:
            if not self.lay_move(f"{tag} {nm}", slot, th, a, b, plate, touch):
                self.add(f"{tag} 이후", "-", [], plate, note="눕히는 중에 멈춰 이 판은 중단")
                return False
        _, cl, bad = self.ck.check(self.q, plate, MARGIN_FINE, ("floor", *self.st["placed"]))
        # 집게를 풀면 물리로 쓰러뜨리고, 멈춘 자세를 그대로 쓴다. 다음 판은 그 위의 높이를 재서 놓는다
        poses, hit = self.pile.release(plate, self.lift_path(slot, th))
        self.drops.append(dict(how=self.how, plate=plate, slot=slot, base=self.base, deg=end, **hit))
        self.add(f"{tag} 천천히 풀기", "정지", [self.q] * LAY_HOLD, plate, bad=bad, clear=cl,
                 note=f"{self.how} · 높이 {self.base * 100:.1f}cm 위, {end:.1f}° 에서 놓음 · 충격 {hit['drop_cm']:.0f}cm 낙하와 같음")
        self.st = dict(self.st, carry=None, laying=None, placed=poses)
        self.frames[-1] = (self.frames[-1][0], snap(self.st), self.frames[-1][2])
        self.W.apply(self.st)
        self.lay_move(f"{tag} 집게 빼기", slot, th, rest, (end, rest[1] + 0.15), plate, margin=0.0)   # 겹칠 때만 문제로 본다
        self.lay_move(f"{tag} 자리 위로 복귀", slot, th, (end, rest[1] + 0.15), (0, HIGH), plate)
        return True
