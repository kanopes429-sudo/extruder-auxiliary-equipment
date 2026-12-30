"""여러 부분이 같이 쓰는 바탕. 판을 잡고 놓는 순서와 길 찾기는 모른다.

  도우미   손끝 방향 계산, 떨림 세기, 팔 모양, 상태 복사(snap)
  World    장면 속 판의 상태 (꺼낸 판, 들고 있는 판, 놓은 판, 무게)
  Base     구간 기록(add), 손끝 직선 이동(straight), 대기 자세(ready)
이 파일을 고치면 모든 부분을 다시 계산한다.
"""
import mujoco
import numpy as np

import metrics
import robots
from check_reach import POS_OK_MM, ROT_OK_DEG, Plates, make_seeds, solve_ik, unwrap
from collision import MARGIN_FINE, MARGIN_FREE, Checker

STEP = 0.01          # 직선 구간 간격 m
TILT_LIMIT_DEG = 2.0  # 판을 든 동안 기둥 기울기 기준 ° (R-09). 넘으면 그 구간은 실패
JITTER_AMP = 0.02    # 이보다 작은 폭으로 방향이 바뀌었다 돌아오면 '떨림' rad


# ---------------------------------------------------------------- 도우미
def quat_of(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, dtype=float).reshape(9))
    return q


def slerp(q0, q1, w):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    dot = float(np.dot(q0, q1))
    if dot < 0:
        q1, dot = -q1, -dot
    if dot > 0.9995:
        q = q0 + w * (q1 - q0)
        return q / np.linalg.norm(q)
    th = np.arccos(dot)
    return (np.sin((1 - w) * th) * q0 + np.sin(w * th) * q1) / np.sin(th)


def count_jitter(qs):
    """관절마다 방향이 바뀐 뒤 JITTER_AMP 보다 작게 움직이고 다시 바뀌는 횟수 (작은 왕복 = 떨림)"""
    if len(qs) < 4:
        return 0
    dq = np.diff(np.asarray(qs), axis=0)
    n = 0
    for j in range(dq.shape[1]):
        runs, cur, amp = [], 0, 0.0
        for v in dq[:, j]:
            sg = 0 if abs(v) < 1e-4 else (1 if v > 0 else -1)
            if sg == 0:
                continue
            if sg == cur:
                amp += abs(v)
            else:
                if cur != 0:
                    runs.append(amp)
                cur, amp = sg, abs(v)
        runs.append(amp)
        n += sum(1 for a in runs[1:-1] if a < JITTER_AMP)      # 양끝이 아닌 짧은 조각
    return n


class World:
    """판 상태: 꺼낸 판(숨김) / 들고 있는 판(집게 안 held) / 바닥에 놓은 판(그 자리에 표시) / 켜진 볼트 공간"""

    def __init__(self, m, d):
        self.m, self.d = m, d
        self.pl = Plates(m)
        for g in self.pl.ids.values():
            # 처음에 회전 없이 만든 블록은 MuJoCo 가 방향값(geom_quat)을 다시 읽지 않는다 → 읽게 바꿈
            if hasattr(m, "geom_sameframe"):
                m.geom_sameframe[g] = 0
        self.pos0 = {n: m.geom_pos[g].copy() for n, g in self.pl.ids.items()}
        self.quat0 = {n: m.geom_quat[g].copy() for n, g in self.pl.ids.items()}
        self.gid = m.body("gripper").id
        self.m0, self.ip0 = float(m.body_mass[self.gid]), m.body_ipos[self.gid].copy()
        self.mass = {}                                   # 로봇이 잰 판 무게 kg. 재기 전에는 두께로 어림한 값을 쓴다

    def payload(self, plate):
        """들고 있는 판 무게를 집게 몸체 질량·무게중심에 더한다 (토크 계산용). plate=None 이면 되돌림"""
        m, g = self.m, self.gid
        if plate is None:
            m.body_mass[g], m.body_ipos[g] = self.m0, self.ip0
            return
        mp = self.mass.get(plate)
        if mp is None:
            mp = metrics.plate_mass(2 * (m.geom_size[self.pl.ids[plate], 0] + 0.0005))
        hp = m.geom_pos[self.pl.held]
        m.body_mass[g] = self.m0 + mp
        m.body_ipos[g] = (self.m0 * self.ip0 + mp * hp) / (self.m0 + mp)

    def apply(self, st):
        m, pl = self.m, self.pl
        for n, g in pl.ids.items():
            m.geom_pos[g], m.geom_quat[g] = self.pos0[n], self.quat0[n]
        pl.reset()
        for n in st["removed"]:
            pl.hide_plate(n)
        for n, (pos, quat) in st["placed"].items():
            g = pl.ids[n]
            m.geom_pos[g], m.geom_quat[g] = pos, quat
            pl._show(g, True, pl.rgba0[n])
        if st["carry"]:
            pl.carry_plate(st["carry"])
        self.payload(st["carry"])
        pl.set_zones(st.get("zones"))

    def place_pose(self, plate):
        """들고 있는 판의 지금 자세 → 내려놓은 판 블록의 pos, quat (밑면을 아래 받침면에 앉힘)"""
        h = self.pl.held
        Rp = self.pl.held_to_plate(self.d.geom_xmat[h].reshape(3, 3))
        pos = self.d.geom_xpos[h].copy()
        half = np.abs(Rp) @ self.m.geom_size[self.pl.ids[plate]]
        pos[2] = self.base_z + half[2]
        return pos, quat_of(Rp)


def branch(q):
    """팔 모양: (팔꿈치 방향, 손목 방향). 로봇마다 쓰는 관절이 달라 robots.branch 에 둔다"""
    return robots.branch(q)


def branch_text(q):
    b = branch(q)
    return f"팔꿈치 {'+' if b[0] > 0 else '-'}, 손목 {'+' if b[1] > 0 else '-'}"


def snap(st):
    return dict(removed=list(st["removed"]), carry=st["carry"], zones=st.get("zones"), laying=st.get("laying"),
                placed={k: (np.array(v[0]), np.array(v[1])) for k, v in st["placed"].items()})


def ik_candidates(m, d, ik, ck, p, o, q_ref, seeds, plate, margin):
    """목표 손끝 자세 (p, o) 의 닿는 해를 모두 모아, 안전한 것과 아닌 것을 q_ref 에서 가까운 순으로"""
    qadr, dadr, lo, hi, sid = ik
    sols = []
    for q0 in [q_ref] + list(seeds):
        q, pe, re_ = solve_ik(m, d, qadr, dadr, lo, hi, sid, p, o, q0)
        if pe < POS_OK_MM and re_ < ROT_OK_DEG:
            q = unwrap(q, q_ref, lo, hi)
            if any(np.abs(q - x).max() < 0.05 for x, _ in sols):
                continue
            sols.append((q, ck.check(q, plate, margin)[0]))
    key = lambda q: np.abs(q - q_ref).max()
    return sorted([q for q, ok in sols if ok], key=key), sorted([q for q, ok in sols if not ok], key=key)


# ---------------------------------------------------------------- 공통 바탕
class Base:
    def __init__(self, m, d, tg, ik, mount, side, spec, seed):
        self.m, self.d, self.tg, self.ik, self.seed = m, d, tg, ik, seed
        self.s = -1 if side == "right" else 1
        self.spec = spec
        self.ck = Checker(m, d, ik[0], mount)
        self.W = World(m, d)
        self.seeds = make_seeds(ik[2], ik[3], 30)
        self.die_q = quat_of(spec["die_R"])
        self.floor_q = quat_of(spec["place_R"])
        self.W.base_z = {"stand": spec.get("stand_h", 0.0), "rack": spec.get("rack_h", 0.0)}.get(spec["place"], 0.0)
        self.frames, self.segs = [], []
        self.st = dict(removed=[], carry=None, placed={})

    def add(self, name, kind, qs, plate, miss=0, bad=(), clear=None, note=""):
        """구간 하나를 기록하고 재생용 프레임을 붙인다"""
        si = len(self.segs)
        for q in qs:
            self.frames.append((q.copy(), snap(self.st), si))
        bad = list(bad)
        tilt = self.carry_tilt(qs)
        if tilt > TILT_LIMIT_DEG:                         # 판을 든 채 기울면 실패 (R-09: 2°)
            bad.append((f"기울기 {tilt:.1f}°", 0.0))
            note = (note + " · " if note else "") + f"판을 든 채 기둥이 {tilt:.1f}° 기울어짐 (기준 {TILT_LIMIT_DEG:g}°)"
        deep = max((-dm for _, dm in bad), default=0.0)
        self.segs.append(dict(name=name, kind=kind, steps=len(qs), miss=miss, jitter=count_jitter(qs),
                              bad=sorted({p for p, _ in bad}), depth=max(0.0, deep), clear=clear, note=note,
                              tilt=tilt))

    def carry_tilt(self, qs):
        """판을 들고 있으면, 프레임 중 기둥이 수직에서 가장 많이 기운 각도(°). 안 들고 있거나 손 방향이 바뀌는 버전(v1)은 0"""
        zd, zp = np.array(self.spec["die_R"])[:, 2], np.array(self.spec["place_R"])[:, 2]
        if self.st["carry"] is None or self.st.get("laying") or not np.allclose(zd, zp) or len(qs) == 0:
            return 0.0
        d, sid, worst = self.d, self.ik[4], 0.0
        for q in qs:
            d.qpos[:] = 0
            d.qpos[self.ik[0]] = q
            mujoco.mj_kinematics(self.m, d)
            z = d.site_xmat[sid].reshape(3, 3)[:, 2]
            worst = max(worst, float(np.degrees(np.arccos(np.clip(z @ zd, -1, 1)))))
        return worst

    def ready(self):
        """대기 자세: 냉각수조·판 더미 바깥, 카트 위. 후보 중 3cm 여유로 안전한 첫 자세"""
        s = self.s
        for p in ([0.30, s * 0.75, 1.30], [0.10, s * 0.75, 1.20], [0.45, s * 0.65, 1.15], [0.20, s * 0.60, 1.40]):
            safe, _ = ik_candidates(self.m, self.d, self.ik, self.ck, np.array(p), self.die_q, robots.R.home.copy(),
                                    self.seeds, None, MARGIN_FREE)
            if safe:
                # 팔 모양: HOME 과 같은 모양(팔꿈치·손목 방향)을 먼저 고른다 → 이후 구간은 이 모양을 이어 간다
                home = robots.R.home
                safe.sort(key=lambda q: (branch(q) != branch(home), np.abs(q - home).max()))
                self.ready_p = np.array(p)
                print(f"대기 자세: 손끝 {p} (겹침 없음, 3cm 여유, 팔 모양 {branch_text(safe[0])})")
                return safe[0]
        raise SystemExit("대기 자세 후보가 모두 안전하지 않습니다. common.py 의 대기 자세 후보를 바꿔야 합니다.")

    def bolt_hold(self, tag, plate, q):
        """잡은 채 작업자가 볼트를 푸는 동안: 볼트 공간·작업자 영역을 켜고 지금 자세를 검사 (1초 동안 멈춰 보임)"""
        if not self.spec.get("bolts"):
            return
        self.st = dict(self.st, zones=plate)
        self.W.apply(self.st)
        ok, cl, bad = self.ck.check(q, plate, MARGIN_FINE)
        self.add(f"{tag} 볼트 해체 대기", "정지", [q] * 50, plate, bad=bad, clear=cl,
                 note="작업자가 볼트를 푸는 동안 잡고 있음 (볼트 공간·작업자 영역 검사)")
        self.st = dict(self.st, zones=None)
        self.W.apply(self.st)

    def sync_pose(self):
        """지금 관절값의 손끝 위치·자세"""
        d = self.d
        d.qpos[:] = 0
        d.qpos[self.ik[0]] = self.q
        mujoco.mj_kinematics(self.m, d)
        sid = self.ik[4]
        self.p = d.site_xpos[sid].copy()
        self.o = quat_of(d.site_xmat[sid].reshape(3, 3))

    def eased_line(self, q, p0, o0, p1, o1, plate, margin_fn, touch=()):
        """손끝 직선 p0→p1 을 가감속 간격으로 나눠 앞 칸 자세에서 이어 푼다"""
        qadr, dadr, lo, hi, sid = self.ik
        L = float(np.linalg.norm(p1 - p0))
        dang = 2 * np.degrees(np.arccos(min(1.0, abs(float(np.dot(o0, o1))))))
        n = max(2, int(np.ceil(L / STEP * 1.5)), int(np.ceil(dang / 5 * 1.5)))
        out = dict(qs=[], miss=0, bad=[], clear=MARGIN_FREE * 1000, jump=0)
        for i in range(1, n + 1):
            w = 0.5 - 0.5 * np.cos(np.pi * i / n)
            p = p0 + w * (p1 - p0)
            qn, pe, re_ = solve_ik(self.m, self.d, qadr, dadr, lo, hi, sid, p, slerp(o0, o1, w), q, iters=150)
            if not (pe < POS_OK_MM and re_ < ROT_OK_DEG):
                out["miss"] = n - i + 1
                break
            qn = unwrap(qn, q, lo, hi)
            if np.abs(qn - q).max() > 0.25:                  # 팔 모양이 바뀌려 함
                out["jump"] += 1
                out["miss"] = n - i + 1
                break
            _, cl, bad = self.ck.check(qn, plate, margin_fn(p), touch)
            out["clear"] = min(out["clear"], cl)
            out["bad"] += bad
            out["qs"].append(qn)
            q = qn
        return out

    def commit(self, name, kind, res, plate, note=""):
        qs = [q for r in res for q in r["qs"]]
        miss = sum(r["miss"] for r in res)
        jump = sum(r["jump"] for r in res)
        note = note + (f" · {miss}칸 못 닿아 멈춤" if miss else "") + (" · 팔 모양이 바뀌려 해 멈춤" if jump else "")
        self.add(name, kind, qs, plate, miss=miss, bad=[b for r in res for b in r["bad"]],
                 clear=min((r["clear"] for r in res), default=None), note=note.strip(" ·"))
        if qs:
            self.q = qs[-1]
        self.sync_pose()

    def straight(self, name, p1, o1, plate, touch=()):
        r = self.eased_line(self.q, self.p, self.o, p1, o1, plate, lambda p: MARGIN_FINE, touch)
        self.commit(name, "직선", [r], plate)
        return r["miss"] == 0
