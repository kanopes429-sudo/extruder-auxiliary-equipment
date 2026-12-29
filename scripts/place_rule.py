"""판을 어디에 어떤 순서로 놓을지 정하는 규칙. 놓는 규칙을 바꿀 때는 이 파일만 고친다."""
import numpy as np

import build_scene as bs

WALK = 1.29                                   # 놓는 곳의 |y| 상한 m. 이웃 라인 쪽에 사람이 지나갈 길 약 0.5m 를 남김
THIN = 0.02                                   # 이보다 얇은 판은 집게 턱이 바닥에 먼저 닿아 빈 바닥에 못 놓음 m
BESIDE = (0.01, 0.03, 0.05, 0.07, 0.09, 0.11, 0.13)  # 앞 판 끝에서 다음 판 모서리까지 m: 좁은 것부터, 처음으로 되는 것
ON_TOP = (0.0, -0.01, -0.02, -0.03)         # 얇은 판: 앞 판 끝에 걸침 (안쪽이면 집게 턱이 앞 판에 닿음) m
NEAR = 0.6                                    # 새 줄을 시작해 볼 가장 가까운 거리 (어깨 축에서) m
LOW = 0.05                                    # 이보다 낮은 모서리를 줄의 끝으로 봄 m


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
        x, y = self.spot(self.pointed or (self.rows[0][0][1] if self.rows else slot))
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

    def choose_place(self, plate, slot, first=False, held=False):
        """이 판을 놓을 곳 "x/y" 와 놓을 면의 높이(self.base)를 정한다. 놓을 곳이 없으면 None.
        1) 첫 판은 가리킨 곳  2) 다음 판은 앞 판 바로 바깥쪽 바닥에 모서리를 대고 앞 판에 기대게 (쓰러진 도미노 모양)
        3) 팔의 한계(거리, 어깨·손목 힘)에 걸리면 옆에 새 줄. 지정한 구역을 벗어나지 않는다  4) 얇은 판은 바닥에 못 놓으므로 줄의 마지막 판 위에
        held: 이미 잡고 무게를 잰 뒤에 다시 정할 때. 첫 판도 가리킨 곳이 안 되면 구역 안에서 팔 쪽으로 당겨 놓는다"""
        if first or not self.rows:
            tries = [] if dict(bs.PLATES)[plate] < THIN else [("첫 판", self.spot(slot))]
            if held and tries:
                p = np.array(self.spot(slot))
                back = (self.arm_base - p) / np.hypot(*(self.arm_base - p))
                tries += [("첫 판", p + back * k) for k in np.arange(0.05, self.spec["zone_r"], 0.05)]
        elif dict(bs.PLATES)[plate] < THIN:
            tries = [("판 위", c) for c in self.next_in_row(ON_TOP)]
        else:
            tries = [("줄 잇기", c) for c in self.next_in_row(BESIDE)] + [("새 줄", c) for c in self.new_row()]
        far = self.reach_limit(plate)                        # 이 무게로 팔을 뻗어도 되는 거리
        for how, (x, y) in tries:
            if np.hypot(*(np.array([x, y]) - self.arm_base)) > far:
                continue
            if not self.in_zone([(x, y)], slot):               # 지정한 구역 밖은 보지 않는다
                continue
            s = f"{x:.3f}/{y:.3f}"
            self.base = 0.0
            self.base = self.surface(s)
            if (how == "판 위") != (self.base > 0) or abs(y) > WALK:
                continue
            if self.can_place(plate, s) and self.stays(plate, s, slot, lean=how == "줄 잇기"):
                if not first:
                    if how in ("첫 판", "새 줄"):
                        self.rows.append([])
                    self.rows[-1].append((plate, s))
                    self.how = how
                return s
        self.base = 0.0
        return None

    def next_in_row(self, offsets):
        """지금 줄의 바깥쪽 끝(실제로 쓰러진 자세에서 잰 값)에서 offsets 만큼 떨어진 곳에 모서리를 대는 자리들"""
        x, y = self.spot(self.rows[-1][0][1])
        a = self.lay_yaw(x, y)
        u = np.array([np.cos(a), np.sin(a)])
        ends = np.vstack([self.pile.corners(n) for n, _ in self.rows[-1]])
        ends = ends[ends[:, 2] < LOW]                        # 바닥 가까이 있는 모서리만
        end = ((ends[:, :2] - [x, y]) @ u).max()
        return [np.array([x, y]) + u * (end + off - self.spec["plate_h"] / 2) for off in offsets]

    def new_row(self):
        """첫 줄 옆으로 줄 폭만큼 돌아간 빈 자리들. 옆 줄부터(양쪽 다), 팔에서 가까운 곳부터 → 바깥으로 길게 이어지고 어깨 힘도 덜 든다"""
        x, y = self.spot(self.rows[0][0][1])
        d = np.array([x, y]) - self.arm_base
        r0, a0 = np.hypot(*d), np.arctan2(d[1], d[0])
        out = []
        for k in range(1, 5):
            for r in np.arange(NEAR, r0 + 0.2, 0.1):
                turn = k * (bs.PLATE_W + self.spec["row_gap"]) / max(r - self.spec["plate_h"] / 2, 0.3)
                for s in (1, -1):
                    c = self.arm_base + r * np.array([np.cos(a0 + s * turn), np.sin(a0 + s * turn)])
                    if self.clear_floor(*c):
                        out.append(c)
        return out

    def clear_floor(self, x, y):
        """판이 누울 자리에 먼저 놓은 판이 없나"""
        a = self.lay_yaw(x, y)
        u, v = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
        return self.pile.height([np.array([x, y]) + i * u + j * v for i in np.linspace(-0.12, 0.14, 6)
                                 for j in np.linspace(-0.17, 0.17, 7)]) == 0

    def stays(self, plate, slot, pointed, lean=False):
        """미리 놓아 보고, 판이 미끄러져 떨어지거나 먼저 놓은 판을 떨어뜨리지 않는지, 모든 판이 구역 안에 남는지 본다"""
        th, keep = dict(bs.PLATES)[plate], self.pile.save()
        low = {n: self.pile.lowest(n) for n in self.pile.down}
        self.pile.release(plate, self.lift_path(slot, th))
        ok = self.pile.lowest(plate) > self.base - 0.06 and all(self.pile.lowest(n) > z - 0.02 for n, z in low.items())
        if lean:                                             # 앞 판 위로 다 넘어가지 않고, 아래 모서리가 바닥에 남아 기대야 한다
            ok = ok and self.pile.lowest(plate) < 0.01
        ok = ok and all(self.in_zone(self.pile.corners(n)[:, :2], pointed) for n in self.pile.down)
        self.pile.load(keep)
        return ok
