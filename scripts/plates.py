"""장면 속 판을 켜고 끄기(Plates)와, 부딪힘을 글로 적을 때 쓰는 이름."""
import mujoco

REMOVE_ORDER = ["P1", "P2", "P3", "P4", "P5", "P6"]   # 앞쪽 판부터 꺼낸다


class Plates:
    """장면 속 판의 상태를 바꾼다.
    - 이미 꺼낸 판: 숨기고 충돌도 끈다. 그 판의 유로 표시·볼트 머리(P1_hole, P1_bolt3 …)도 함께 숨긴다.
    - 들고 있는 판: 원래 자리의 판은 숨기고, 집게 안의 'held' 블록을 그 판 크기로 보이게 한다.
      held 는 집게 몸체에 붙어 있어서 팔과 함께 움직이고, 카트·바닥 등에 닿으면 부딪힘으로 잡힌다.
    - 볼트 공간·작업자 영역(zone_…): 평소엔 꺼 두고, 작업자가 볼트를 푸는 동안만 켠다 (set_zones)."""

    def __init__(self, m):
        self.m = m
        m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_MIDPHASE   # 판을 옮기거나 켜고 끄면 접촉을 놓쳐서 끔 (collision.no_midphase 참고)
        self.ids = {n: m.geom(n).id for n in REMOVE_ORDER}
        self.rgba0 = {n: m.geom_rgba[g].copy() for n, g in self.ids.items()}
        self.ct0 = {n: (m.geom_contype[g], m.geom_conaffinity[g]) for n, g in self.ids.items()}
        self.held = m.geom("held").id
        names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "" for g in range(m.ngeom)]
        self.extra = {n: [g for g, nm in enumerate(names) if nm.startswith(n + "_")] for n in REMOVE_ORDER}
        self.extra_rgba = {g: m.geom_rgba[g].copy() for gs in self.extra.values() for g in gs}
        self.zones = {n: [g for g, nm in enumerate(names) if nm.startswith(f"zone_{n}_") or nm == f"zone_worker_{n}"]
                      for n in REMOVE_ORDER}

    def _show(self, g, on, rgba=None):
        m = self.m
        if rgba is not None:
            m.geom_rgba[g] = rgba
        m.geom_rgba[g, 3] = m.geom_rgba[g, 3] if on else 0
        m.geom_contype[g] = m.geom_conaffinity[g] = 1 if on else 0

    def hide_plate(self, n):
        """판 n 을 원래 자리에서 없앤다 (판 + 유로 표시·볼트 머리)"""
        self._show(self.ids[n], False)
        for g in self.extra[n]:
            self.m.geom_rgba[g, 3] = 0

    def carry_plate(self, n):
        """판 n 을 집게 안 held 블록으로 보이게 한다"""
        m, h = self.m, self.held
        th, hy, hz = m.geom_size[self.ids[n]]                   # 판 반두께, 반폭, 반높이 (세계 x, y, z)
        m.geom_size[h] = [th, hy, hz]
        m.geom_pos[h, 0] = th + 0.0005
        self._show(h, True, self.rgba0[n])

    def set_zones(self, n):
        """판 n 의 볼트 공간·작업자 영역을 켠다 (n=None 이면 모두 끔). 켠 것은 화면에 옅게 보인다."""
        m = self.m
        for p, gs in self.zones.items():
            for g in gs:
                on = (p == n)
                m.geom_contype[g] = m.geom_conaffinity[g] = 1 if on else 0
                m.geom_rgba[g, 3] = 0.25 if on else 0

    def reset(self):
        for n, g in self.ids.items():
            self.m.geom_rgba[g] = self.rgba0[n]
            self.m.geom_contype[g], self.m.geom_conaffinity[g] = self.ct0[n]
        for g, c in self.extra_rgba.items():
            self.m.geom_rgba[g] = c
        self._show(self.held, False)
        self.set_zones(None)


# 그림·뷰어에 쓰는 짧은 이름
KO = {"held_plate": "들고 있는 판", "zone_bolt": "볼트 공간", "zone_worker": "작업자 영역", "stand": "받침대", "base_link": "받침", "link_1": "어깨", "link_2": "위팔", "link_3": "아래팔", "link_4": "손목", "link_5": "손목", "link_6": "플랜지", "gripper": "집게", "hook_near": "갈고리", "hook_far": "갈고리",
      "cart": "카트", "floor": "바닥", "downstream": "냉각수조", "die": "금형", "extruder": "압출기",
      "neighbor_A": "이웃 라인", "neighbor_B": "이웃 라인"}
EN = {"held_plate": "held plate", "zone_bolt": "bolt zone", "zone_worker": "worker zone", "downstream": "cooling tank", "gripper": "gripper", "link_2": "upper arm", "link_3": "forearm", "link_4": "wrist", "link_5": "wrist", "hook_near": "hook", "hook_far": "hook",
      "neighbor_A": "neighbor", "neighbor_B": "neighbor"}


def hit_text(hit, table=KO):
    """['link_3-cart', ...] → '아래팔-카트, ...' (같은 것은 한 번만)"""
    out = []
    for h in hit:
        if "-" not in h:                 # 부딪힘이 아닌 실패 이유 (못 닿음 등)
            if h not in out:
                out.append(h)
            continue
        a, b = h.split("-", 1)
        s = f"{table.get(a, a)}-{table.get(b, b)}"
        if s not in out:
            out.append(s)
    return ", ".join(out)
