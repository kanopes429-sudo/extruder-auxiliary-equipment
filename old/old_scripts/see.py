"""놓을 자리가 비었는지 보기: 라이다 2대와 손목 카메라를 함께 쓴다.

  라이다   늘 켜져 있다. 자리의 바닥 가운데 보이는 곳을 센다
  카메라   판을 잡기 전에, 팔이 자리를 내려다보는 자세로 가서 본다 (판을 들면 앞이 가려 볼 수 없다)
둘 중 하나라도 본 바닥은 확인된 것으로 친다. 다 합쳐 ENOUGH 보다 적게 보이면 그 자리에는 놓지 않는다.
시뮬레이션은 바닥이 가려지지 않고 화면 안에 들어오는지만 본다. 영상에서 물건을 알아보는 처리는 하지 않는다.
"""
import mujoco
import numpy as np

from check_reach import POS_OK_MM, ROT_OK_DEG, solve_ik
from collision import MARGIN_FINE
from common import branch

LIDAR_VIEW = (-52, 7)             # 라이다 위아래 시야각 ° (가정. 둘 중 불리한 값)
CAMERA_WIDE = 87                  # 카메라 가로 화각 ° (예전 후보 D455 의 값). 세로는 장면의 fovy
ENOUGH = 0.95                     # 자리의 바닥 가운데 이만큼은 보여야 한다
GLANCE, STARE = 5, 25             # 라이다만으로 될 때, 카메라로 볼 때 멈춰 있는 칸 수 (1칸 0.02초)


class See:
    def look(self, plate):
        """판을 잡으러 가기 전에 놓을 자리가 보이는지 확인한다. 라이다로 모자라면 카메라로 내려다본다"""
        tag, pts = f"{plate}→{self.slot}", self.floor_points(self.slot)
        self.place_arm(self.q)
        seen = self.lidar_sees(pts)
        how, wait = f"라이다 {100 * seen.mean():.0f}%", GLANCE
        if seen.mean() < ENOUGH:
            _, pose = self.look_pose(self.slot)
            self.W.apply(self.st)
            self.sync_pose()
            if pose is not None and self.travel(f"{tag} 자리 보러 가기", pose[0], pose[1], None):
                self.place_arm(self.q)
                eye = self.camera_sees(pts)
                seen = seen | eye
                how, wait = how + f" + 카메라 {100 * eye.mean():.0f}% → 합쳐서 {100 * seen.mean():.0f}%", STARE
        self.W.apply(self.st)
        self.sync_pose()
        ok = seen.mean() >= ENOUGH
        self.add(f"{tag} 자리 확인", "정지" if ok else "거절", [self.q] * wait, None, miss=0 if ok else 1,
                 note=how + ("" if ok else " → 자리를 다 볼 수 없어 잡지 않고 알림"))
        return ok

    def floor_points(self, slot):
        """판이 누울 바닥의 점들 (0.20 × 0.30m)"""
        x, y = self.spot(slot)
        a = self.lay_yaw(x, y)
        u, w = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
        return [np.array([*(np.array([x, y]) + i * u + j * w), 0.003]) for i in np.linspace(-0.1, 0.1, 5) for j in np.linspace(-0.15, 0.15, 7)]

    def clear_line(self, eye, p):
        """눈에서 점까지 막는 것이 없나. 먼저 놓은 판에 기댈 자리는 그 판이 보이면 본 것으로 친다"""
        v = p - eye
        dist = np.linalg.norm(v)
        gid = np.zeros(1, np.int32)
        args = (self.m, self.d, eye, v / dist, None, 1, -1, gid)
        try:
            t = mujoco.mj_ray(*args)
        except TypeError:                                    # 버전에 따라 인자가 하나 더 있음
            t = mujoco.mj_ray(*args, None)
        if t < 0 or t > dist - 0.01:
            return True
        return self.m.geom(gid[0]).name in self.st["placed"]

    def place_arm(self, q):
        self.W.apply(self.st)
        self.d.qpos[:] = 0
        self.d.qpos[self.ik[0]] = q
        mujoco.mj_forward(self.m, self.d)
        self.m.geom_rgba[self.m.geom("worker").id, 3] = 0

    def lidar_sees(self, pts):
        out = np.zeros(len(pts), bool)
        for k in (1, 2):
            eye, g = self.d.site(f"lidar{k}").xpos.copy(), self.m.geom(f"lidar{k}").id
            keep, self.m.geom_rgba[g, 3] = self.m.geom_rgba[g, 3], 0      # 자기 몸체에 막히지 않게
            for i, p in enumerate(pts):
                up = np.degrees(np.arcsin((p - eye)[2] / np.linalg.norm(p - eye)))
                out[i] |= LIDAR_VIEW[0] <= up <= LIDAR_VIEW[1] and self.clear_line(eye, p)
            self.m.geom_rgba[g, 3] = keep
        return out

    def camera_sees(self, pts):
        cam = self.d.camera("wrist_cam")
        eye, R = cam.xpos.copy(), cam.xmat.reshape(3, 3)
        high, wide = np.tan(np.radians(self.m.camera("wrist_cam").fovy[0] / 2)), np.tan(np.radians(CAMERA_WIDE / 2))
        out = np.zeros(len(pts), bool)
        for i, p in enumerate(pts):
            x, y, z = R.T @ (p - eye)
            out[i] = z < 0 and abs(x / z) <= wide and abs(y / z) <= high and self.clear_line(eye, p)
        return out

    def look_pose(self, slot):
        """자리를 카메라로 내려다보는 팔 자세. 자리 바깥쪽 위에서 팔 쪽을 돌아본다. 가까운 자세부터 살펴 가장 많이 보이는 것. 없으면 None"""
        qadr, dadr, lo, hi, sid = self.ik
        x, y = self.spot(slot)
        a, pts, best = self.lay_yaw(x, y), self.floor_points(slot), (0.0, None)
        u, keep = np.array([np.cos(a), np.sin(a)]), self.base
        self.base = 0.0
        for back in (0.35, 0.45, 0.25, 0.55, 0.15):
            for up in (0.35, 0.45, 0.25, 0.6):
                p, o = self.lay_pose(f"{x + back * u[0]}/{y + back * u[1]}", 0.0, 0, up)
                for q0 in [self.q, *self.seeds]:
                    q, pe, re_ = solve_ik(self.m, self.d, qadr, dadr, lo, hi, sid, p, o, q0)
                    if pe < POS_OK_MM and re_ < ROT_OK_DEG and branch(q) == branch(self.q):
                        break
                else:
                    continue
                if not self.ck.check(q, None, MARGIN_FINE)[0]:
                    continue
                self.place_arm(q)
                n = self.camera_sees(pts).mean()
                if n > best[0]:
                    best = (n, (p, o, q))
                if n == 1.0:
                    self.base = keep
                    return best
        self.base = keep
        return best
