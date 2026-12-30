"""판 앞으로 가기(go)의 목표와, 잡기 → 볼트 해체 대기 → 15mm 빼내기(pick)."""
import numpy as np


class Pick:
    def back(self):
        """물건의 앞면에서 뒤쪽을 보는 방향 (집게가 다가가는 방향)"""
        return np.array(self.spec["die_R"], float)[:, 0]

    def die_point(self, item):
        """금형에 붙어 있는 물건의 앞면 가운데에서 (dx, dy, dz) 떨어진 손끝 위치를 주는 함수"""
        front = np.array(item.pos) - self.back() * item.thick / 2
        return lambda dx, dy, dz: front + [dx, dy, dz]

    def go_target(self, item):
        """물건 앞(첫 접근점)의 손끝 위치·자세와, 이어질 잡기 동작"""
        at, dq, pre = self.die_point(item), self.die_q, self.spec["pre"]
        approach = [(at(*w[1:]), dq) for w in pre[1:]] + [(at(0, 0, 0), dq)]
        return at(*pre[0][1:]), dq, (approach, self.name(item))

    def go(self, item):
        p, o, tail = self.go_target(item)
        return self.travel(f"{self.name(item)}→{self.slot} →{self.spec['pre'][0][0]}", p, o, None, tail=tail)

    def pick(self, item):
        plate = self.name(item)
        at, dq, sp, tag = self.die_point(item), self.die_q, self.spec, f"{plate}→{self.slot}"
        for w in sp["pre"][1:]:
            self.straight(f"{tag} {w[0]}", at(*w[1:]), dq, plate)
        if not self.straight(f"{tag} 잡기", at(0, 0, 0), dq, plate):
            self.add(f"{tag} 이후", "-", [], plate, note="잡기 전에 멈춰 이 판은 중단")
            return False
        self.bolt_hold(tag, plate, self.q)
        behind = self.W.pl.behind(item, self.back())         # 바로 뒤에 맞닿아 있는 판이나 금형 몸체
        self.st = self.taken(item)
        self.W.apply(self.st)
        w = sp["post"][0]                                    # 15mm 만 빼고 멈춘다. 이어서 weigh.py 가 무게를 재고 앞으로 뺀다
        self.straight(f"{tag} {w[0]}", at(*w[1:]), dq, plate, touch=(behind,))
        return True
