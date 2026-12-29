"""바닥에 놓은 판 더미의 물리 계산. 놓는 자세를 정하지 않고, 집게를 풀었을 때 쓰러진 자세를 그대로 돌려준다.

경로 계산(plan_path.py, 장면 v5)이 판 1장을 놓을 때마다 부른다.
  height(점들)    가리킨 곳에서 판의 아래 모서리가 닿을 높이 m. 실제 로봇이 카메라·라이다로 잴 값을 대신한다
  release(...)   집게를 풀고 위로 뺀 뒤, 모든 판이 멈춘 자세와 충격(가장 빠르게 부딪힌 속도)을 돌려준다
가정: 마찰 계수 판-패드·판-판 0.3, 판-바닥 0.5. 판은 단단한 상자.
"""
import mujoco
import numpy as np

G = 9.81
MU, MU_FLOOR = 0.3, 0.5


class Pile:
    def __init__(self, m, plates, masses, size, grip=340.0):
        """m: 장면 모델(집게 모양을 읽음), plates: [(이름, 두께 m)], masses: {이름: kg}, size: (폭, 높이) m, grip: 패드 한쪽이 누르는 힘 N"""
        self.grip = grip
        self.th, self.names, self.size = dict(plates), [n for n, _ in plates], size
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        g, tip = m.body("gripper").id, d.site("tip")
        R = tip.xmat.reshape(3, 3).T
        hand = ""
        for b in range(m.nbody):
            if b != g and m.body_parentid[b] != g:
                continue
            for k in range(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b]):
                nm = m.geom(k).name
                if m.geom_type[k] != mujoco.mjtGeom.mjGEOM_BOX or nm in ("held", "wrist_cam_body") or nm.startswith("hook"):
                    continue
                p = R @ (d.geom_xpos[k] - tip.xpos)
                hand += f'<geom type="box" pos="{p[0]} {p[1]} {p[2]}" size="{" ".join(map(str, m.geom_size[k]))}" mass="0.3"/>'
        pads = "".join(f'<body name="pad{i}" pos="0.00275 {s * 0.154} 0"><joint name="pad{i}" type="slide" axis="0 {-s} 0" '
                       f'range="0 0.004" damping="60"/><geom type="box" size="0.00225 0.002 0.06" mass="0.2"/></body>'
                       for i, s in ((0, -1), (1, 1)))
        body = "".join(f'<body name="{n}" pos="0 {3 + i} 1"><freejoint name="{n}"/><geom name="{n}" type="box" '
                       f'size="{t / 2} {size[0] / 2} {size[1] / 2}" mass="{masses[n]}"/></body>' for i, (n, t) in enumerate(plates))
        self.m = mujoco.MjModel.from_xml_string(f'''<mujoco><option timestep="0.001" cone="elliptic" impratio="10"
            noslip_iterations="3" integrator="implicitfast"/><default><geom friction="{MU} 0.005 0.0001" solref="0.004 1" condim="4"/></default>
            <worldbody><geom name="floor" type="plane" size="5 5 0.1" friction="{MU_FLOOR} 0.005 0.0001" priority="1"/>
            <body name="mc" mocap="true"/><body name="hand" gravcomp="1"><freejoint name="hand"/>{hand}{pads}</body>{body}</worldbody>
            <equality><weld body1="mc" body2="hand" solref="0.002 1" solimp="0.999 0.9999 0.0001"/></equality>
            <contact><exclude body1="hand" body2="pad0"/><exclude body1="hand" body2="pad1"/></contact>
            <actuator><motor name="f0" joint="pad0"/><motor name="f1" joint="pad1"/></actuator></mujoco>''')
        self.d, self.masses, self.down = mujoco.MjData(self.m), masses, []
        self._park()

    def _q(self, n):
        a = self.m.joint(n).qposadr[0]
        return slice(a, a + 7)

    def _park(self):
        """아직 놓지 않은 판과 집게를 멀리 치운다 (계산에 영향 없게)"""
        for i, n in enumerate(self.names):
            if n not in self.down:
                self.d.qpos[self._q(n)] = [0, 30 + 3 * i, self.size[1] / 2 + 0.001, 1, 0, 0, 0]
        self.d.mocap_pos[0], self.d.mocap_quat[0] = [0, 20, 3], [1, 0, 0, 0]
        self.d.qpos[self._q("hand")] = [0, 20, 3, 1, 0, 0, 0]
        self.d.qvel[:] = 0
        mujoco.mj_forward(self.m, self.d)

    def poses(self):
        return {n: (self.d.qpos[self._q(n)][:3].copy(), self.d.qpos[self._q(n)][3:].copy()) for n in self.down}

    def save(self):
        return self.d.qpos.copy(), list(self.down)

    def load(self, keep):
        self.d.qpos[:], self.down = keep[0], list(keep[1])
        self._park()

    def lowest(self, n):
        """판 n 의 가장 낮은 모서리 높이 m"""
        b = self.m.body(n).id
        return float(self.d.xpos[b][2] - np.abs(self.d.xmat[b].reshape(3, 3)[2]) @ self.m.geom(n).size)

    def corners(self, n):
        """판 n 의 모서리 8곳 (x, y, z)"""
        b = self.m.body(n).id
        c = np.array([[a, b_, c] for a in (-1, 1) for b_ in (-1, 1) for c in (-1, 1)]) * self.m.geom(n).size
        return c @ self.d.xmat[b].reshape(3, 3).T + self.d.xpos[b]

    def height(self, pts):
        """점(x, y)들 가운데 가장 높은 윗면 높이 m (바닥이면 0)"""
        top, gid = 0.0, np.zeros(1, np.int32)
        for x, y in pts:
            ray = (self.m, self.d, np.array([x, y, 2.0]), np.array([0, 0, -1.0]), None, 1, -1, gid)
            try:
                t = mujoco.mj_ray(*ray)
            except TypeError:                                # 버전에 따라 인자가 하나 더 있음
                t = mujoco.mj_ray(*ray, None)
            top = max(top, 2.0 - t if t >= 0 else 0.0)
        return top

    def release(self, plate, path, hold=0.3, open_s=1.5, lift_s=1.0):
        """path: 집게 손끝 자세 [(위치, 쿼터니언)] — 첫 자세에서 풀고 나머지를 따라 빠진다"""
        m, d = self.m, self.d
        (p, o), th = path[0], self.th[plate]
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, o)
        self.down.append(plate)
        d.qpos[self._q("hand")] = [*p, *o]
        d.qpos[self._q(plate)] = [*(p + R.reshape(3, 3)[:, 0] * (th / 2 + 0.0002)), *o]
        d.mocap_pos[0], d.mocap_quat[0] = p, o
        for k in (0, 1):                                     # 패드를 판에 댄 상태에서 시작
            d.qpos[m.joint(f"pad{k}").qposadr[0]] = 0.002
        d.qvel[:], d.qacc_warmstart[:] = 0, 0
        mujoco.mj_forward(m, d)
        F = self.grip
        bid = m.body(plate).id
        corners = np.array([[a, b, c] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]) * m.geom(plate).size
        before = {n: self.d.qpos[self._q(n)][:3].copy() for n in self.down if n != plate}
        d.time = 0.0                                         # 앞서 몇 번 돌렸는지에 결과가 달라지지 않게
        log, hit, t0 = [], 0.0, d.time
        end = hold + open_s + lift_s
        vb = np.zeros(6)
        while d.time - t0 < end + 3.0:
            t = d.time - t0
            grip = np.clip(1 - (t - hold) / open_s, 0, 1) if t > hold else 1.0
            now = min(F, 340.0 + (F - 340.0) * t / 0.2) if F > 340.0 else F      # 한순간에 세게 조이면 판이 튕기므로 0.2초에 걸쳐 조인다
            d.ctrl[:] = now * grip if grip > 0 else -20.0
            if t > hold + open_s:
                w = min(1.0, (t - hold - open_s) / lift_s) * (len(path) - 1)
                k = min(int(w), len(path) - 2)
                d.mocap_pos[0] = path[k][0] + (w - k) * (path[k + 1][0] - path[k][0])
                d.mocap_quat[0] = path[k + 1][1]
            mujoco.mj_step(m, d)
            if grip < 1:                                     # 판 모서리 8곳이 내려오는 가장 빠른 속도 = 충격의 크기
                mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, bid, vb, 0)
                arm = corners @ d.xmat[bid].reshape(3, 3).T
                hit = max(hit, float(-(vb[5] + np.cross(vb[:3], arm)[:, 2]).min()))
            if int(t / 0.02) >= len(log):
                log.append(self.poses())
            if t > end + 0.3 and np.abs(d.qvel[:]).max() < 0.02:
                break
        out = self.poses()
        moved = max([np.linalg.norm(out[n][0] - before[n]) for n in before] or [0.0])
        self._park()
        return out, dict(speed=hit, drop_cm=hit ** 2 / (2 * G) * 100, moved_cm=moved * 100, log=log)
