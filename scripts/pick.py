"""판 앞으로 가기(go)의 목표와, 잡기 → 볼트 해체 대기 → 15mm 빼내기(pick). 맨바닥 방식이 아니면 앞으로 빼내기까지."""
import numpy as np

import build_scene as bs


class Pick:
    def die_point(self, plate):
        """금형에 붙어 있는 판의 앞면 가운데에서 (dx, dy, dz) 떨어진 손끝 위치를 주는 함수"""
        xf = 0.0
        for n, th in bs.PLATES:
            xf += th
            if n == plate:
                break
        return lambda dx, dy, dz: np.array([xf + dx, dy, bs.PLATE_Z + dz])

    def go_target(self, plate):
        """판 앞(첫 접근점)의 손끝 위치·자세와, 이어질 잡기 동작"""
        at, dq, pre = self.die_point(plate), self.die_q, self.spec["pre"]
        approach = [(at(*w[1:]), dq) for w in pre[1:]] + [(at(0, 0, 0), dq)]
        return at(*pre[0][1:]), dq, (approach, plate)

    def go(self, plate):
        p, o, tail = self.go_target(plate)
        return self.travel(f"{plate}→{self.slot} →{self.spec['pre'][0][0]}", p, o, None, tail=tail)

    def pick(self, plate):
        at, dq, sp, tag = self.die_point(plate), self.die_q, self.spec, f"{plate}→{self.slot}"
        for w in sp["pre"][1:]:
            self.straight(f"{tag} {w[0]}", at(*w[1:]), dq, plate)
        if not self.straight(f"{tag} 잡기", at(0, 0, 0), dq, plate):
            self.add(f"{tag} 이후", "-", [], plate, note="잡기 전에 멈춰 이 판은 중단")
            return False
        self.bolt_hold(tag, plate, self.q)
        self.st = dict(self.st, carry=plate, removed=self.st["removed"] + [plate])
        self.W.apply(self.st)
        order = [n for n, _ in bs.PLATES]
        behind = order[order.index(plate) - 1] if order.index(plate) else "die"     # 바로 뒤에 맞닿아 있는 판 (P6 은 금형 몸체)
        for k, w in enumerate(sp["post"]):
            self.straight(f"{tag} {w[0]}", at(*w[1:]), dq, plate, touch=(behind,) if k == 0 else ())
            if sp["place"] == "lay":                         # 15mm 만 빼고 멈춘다. 이어서 weigh.py 가 무게를 재고 앞으로 뺀다
                break
        return True
