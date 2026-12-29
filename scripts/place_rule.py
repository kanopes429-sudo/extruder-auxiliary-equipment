"""판을 어디에 어떤 순서로 놓을지 정하는 규칙. 놓는 규칙을 바꿀 때는 이 파일만 고친다."""
import numpy as np

import build_scene as bs

WALK = 1.29                                   # 놓는 곳의 |y| 상한 m. 이웃 라인 쪽에 사람이 지나갈 길 약 0.5m 를 남김
THIN = 0.02                                   # 이보다 얇은 판은 집게 턱이 바닥에 먼저 닿아 빈 바닥에 못 놓음 m
BESIDE = (0.01, 0.03, 0.05, 0.07, 0.09, 0.11, 0.13)  # 앞 판 끝에서 다음 판 모서리까지 m: 좁은 것부터, 처음으로 되는 것
ON_TOP = (0.0, -0.01, -0.02, -0.03)         # 얇은 판: 앞 판 끝에 걸침 (안쪽이면 집게 턱이 앞 판에 닿음) m
START_STEP = 0.05                             # 새 줄의 첫 자리를 카트 쪽부터 바깥으로 살펴보는 간격 m
LOW = 0.05                                    # 이보다 낮은 모서리를 줄의 끝으로 봄 m
PUSHED = 3.0                                  # 겹쳐 놓을 때 먼저 놓은 판이 이보다 밀리면 그 자리는 쓰지 않음 cm


class PlaceRule:
    def pick_point(self, plate):
        """작업자가 무작위로 한 곳을 가리킨다. 놓을 수 없는 곳이면 작업자가 다시 가리키듯 다시 고른다"""
        rng, side = np.random.default_rng(self.seed), np.sign(self.arm_xy()[1])
        while True:
            self.pointed = f"{rng.uniform(0.9, 2.1):.2f}/{side * rng.uniform(0.45, WALK):.2f}"
            if self.choose_place(plate, self.pointed, first=True):
                return True
            why = "놓을 수 없어" if self.zone_side(*self.spot(self.pointed)) else "카트 옆이라"
            print(f"가리킨 곳 {self.pointed}: {why} 거절 → 다시 가리킴")

    # ---- 지정한 구역: 레이저로 가리킨 점에서 zone_r 안. 카트 앞을 가리켰으면 카트 옆·뒤로 돌아가지 않는다
    def zone_side(self, x, y):
        """점이 카트 앞면보다 앞이면 1, 뒷면보다 뒤면 -1, 그 사이(카트 옆)나 라인 건너편이면 0"""
        g = self.m.geom("cart").id
        cx, cy, half = self.m.geom_pos[g][0], self.m.geom_pos[g][1], self.m.geom_size[g][0]
        if y * cy <= 0:
            return 0
        return 1 if x > cx + half else -1 if x < cx - half else 0

    def in_zone(self, points, slot):
        """점들이 모두 지정한 구역 안인가"""
        x, y = self.spot(self.pointed or slot)
        side = self.zone_side(x, y)
        return side != 0 and all(self.zone_side(px, py) == side and np.hypot(px - x, py - y) <= self.spec["zone_r"]
                                 for px, py in points)

    def spot_step(self, plate, slot):
        """이 판을 놓을 곳을 정해 self.slot 에 둔다"""
        got = self.choose_place(plate, slot)
        if got is None:
            self.add(f"{plate}→{slot} 놓을 수 있나", "거절", [], None, miss=1,
                     note="지정한 구역에 놓을 자리가 없음 (줄을 잇지도, 새 줄을 놓지도 못함) → 잡지 않고 알림")
            return False
        self.slot = got
        return True

    def surface(self, slot):
        """판의 아래 모서리가 닿을 면의 높이 m. 모서리 길이를 따라 재서 가장 높은 곳"""
        x, y = self.spot(slot)
        a = self.lay_yaw(x, y)
        u, v = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
        e = np.array([x, y]) + u * self.spec["plate_h"] / 2
        return self.pile.height([e - u * s + v * w for s in (0, 0.01, 0.02) for w in np.linspace(-0.15, 0.15, 13)])

    def choose_place(self, plate, slot, first=False):
        """이 판을 놓을 곳 "x/y" 와 놓을 면의 높이(self.base)를 정한다. 놓을 곳이 없으면 None.
        1) 있는 줄의 바깥쪽 끝 바닥에 모서리를 대고 앞 판에 기대게  2) 안 되면 나란한 새 줄을 카트에 가까운 쪽부터
        3) 바닥에 자리가 없을 때만 눕혀 둔 판 위에 겹쳐서 (2층까지)  얇은 판은 바닥에 못 놓으므로 줄의 끝 판 위부터.
        판의 수나 줄의 수는 정해 두지 않는다. 판의 크기·무게, 팔이 닿는 거리, 구역, 놓인 판을 잰 값으로만 정한다"""
        rows = range(0 if first else len(self.rows))
        if dict(bs.PLATES)[plate] < THIN:
            tries = [("판 위", k, c) for k in rows for c in self.next_in_row(k, ON_TOP)]
        else:
            tries = [("줄 잇기", k, c) for k in rows for c in self.next_in_row(k, BESIDE)] + [("새 줄", None, c) for c in self.new_row()]
        tries += [("겹치기", k, c) for k in rows for c in self.over_row(k)]
        far = self.reach_limit(plate)                        # 이 무게로 팔을 뻗어도 되는 거리
        for how, k, (x, y) in tries:
            if np.hypot(*(np.array([x, y]) - self.arm_base)) > far or abs(y) > WALK:
                continue
            if not self.in_zone([(x, y)], slot):               # 지정한 구역 밖은 보지 않는다
                continue
            s = f"{x:.3f}/{y:.3f}"
            self.base = 0.0
            self.base = self.surface(s)
            if (how in ("판 위", "겹치기")) != (self.base > 0) or how == "겹치기" and self.on_second(s):
                continue
            if self.can_place(plate, s) and self.stays(plate, s, slot, how):
                if not first:
                    if k is None:
                        self.rows.append([])
                    self.rows[-1 if k is None else k].append((plate, s))
                    self.how = how
                return s
        self.base = 0.0
        return None

    def row_axis(self, k):
        """k번째 줄의 첫 자리, 줄이 뻗는 방향, 줄의 옆 방향"""
        x, y = self.spot(self.rows[k][0][1])
        a = self.lay_yaw(x, y)
        return np.array([x, y]), np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])

    def next_in_row(self, k, offsets):
        """k번째 줄의 바깥쪽 끝(실제로 쓰러진 자세에서 잰 값)에서 offsets 만큼 떨어진 곳에 모서리를 대는 자리들"""
        p, u, _ = self.row_axis(k)
        ends = np.vstack([self.pile.corners(n) for n, _ in self.rows[k]])
        ends = ends[ends[:, 2] < LOW]                        # 바닥 가까이 있는 모서리만
        end = ((ends[:, :2] - p) @ u).max()
        return [p + u * (end + off - self.spec["plate_h"] / 2) for off in offsets]

    def new_row(self):
        """나란한 줄의 첫 자리들. 가리킨 곳을 지나는 선의 양옆 줄부터, 줄마다 카트에 가까운 쪽부터 바깥으로"""
        p, zone = np.array(self.spot(self.pointed)), self.spec["zone_r"]
        a = self.lay_yaw(*p)
        u, v, wide = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)]), bs.PLATE_W + self.spec["row_gap"]
        out = []
        for side in np.arange(wide / 2, zone, wide):
            for s in (1, -1):
                out += [c for t in np.arange(-zone, zone, START_STEP) if self.clear_floor(*(c := p + u * t + v * s * side))]
        return out

    def over_row(self, k):
        """k번째 줄에 눕혀 둔 판 위의 자리들. 카트에 가까운 쪽부터 바깥으로"""
        p, u, _ = self.row_axis(k)
        t = np.vstack([self.pile.corners(n) for n, _ in self.rows[k]])[:, :2] @ u - p @ u
        return [p + u * x for x in np.arange(t.min(), t.max() - self.spec["plate_h"] / 2, START_STEP)]

    def on_second(self, slot):
        """모서리가 닿을 곳이 이미 겹쳐 놓은 판 위인가 (3층이 되는가)"""
        x, y = self.spot(slot)
        a = self.lay_yaw(x, y)
        e = np.array([x, y]) + np.array([np.cos(a), np.sin(a)]) * self.spec["plate_h"] / 2
        v = np.array([-np.sin(a), np.cos(a)])
        for n in [d["plate"] for d in self.drops if d["how"] in ("판 위", "겹치기")]:
            b = self.pile.m.body(n).id
            R, c = self.pile.d.xmat[b].reshape(3, 3), self.pile.d.xpos[b]
            for w in np.linspace(-0.15, 0.15, 7):
                q = np.append(e + v * w - c[:2], 0.0)
                q[2] = -(q @ R[:, 0]) / R[2, 0] if abs(R[2, 0]) > 0.1 else 9.0      # 판의 넓은 면 위의 같은 x·y 점
                if abs(q @ R[:, 1]) < bs.PLATE_W / 2 and abs(q @ R[:, 2]) < self.spec["plate_h"] / 2:
                    return True
        return False

    def clear_floor(self, x, y):
        """판이 누울 자리에 먼저 놓은 판이 없나"""
        a = self.lay_yaw(x, y)
        u, v = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
        return self.pile.height([np.array([x, y]) + i * u + j * v for i in np.linspace(-0.12, 0.14, 6)
                                 for j in np.linspace(-0.17, 0.17, 7)]) == 0

    def stays(self, plate, slot, pointed, how):
        """미리 놓아 보고, 판이 미끄러져 떨어지거나 먼저 놓은 판을 떨어뜨리지 않는지, 모든 판이 구역 안에 남는지 본다"""
        th, keep = dict(bs.PLATES)[plate], self.pile.save()
        low = {n: self.pile.lowest(n) for n in self.pile.down}
        _, hit = self.pile.release(plate, self.lift_path(slot, th))
        ok = self.pile.lowest(plate) > self.base - 0.06 and all(self.pile.lowest(n) > z - 0.02 for n, z in low.items())
        if how == "겹치기":
            # 먼저 놓은 판이 밀리거나 시소처럼 들리지 않고, 아래 모서리가 아래층에 남아 있어야 한다 (올라타면 3층이 된다)
            ok = ok and hit["moved_cm"] < PUSHED and self.pile.lowest(plate) < self.base + 0.01 \
                and all(self.pile.lowest(n) < z + 0.01 for n, z in low.items())
        if how == "줄 잇기":                                          # 앞 판 위로 다 넘어가지 않고, 아래 모서리가 바닥에 남아 기대야 한다
            ok = ok and self.pile.lowest(plate) < 0.01
        ok = ok and all(self.in_zone(self.pile.corners(n)[:, :2], pointed) for n in self.pile.down)
        self.pile.load(keep)
        return ok
