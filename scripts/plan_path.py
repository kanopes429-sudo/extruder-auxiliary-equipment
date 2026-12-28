"""판 꺼내기 작업 경로 확인 (1단계: 설비 지도 + RRT-Connect + 정밀 구간 직선).

    uv run python scripts/plan_path.py --version v1 --side right            # 구간 표 + CSV
    uv run python scripts/plan_path.py --version v1 --side right --view     # 뷰어에서 경로 재생
    uv run python scripts/plan_path.py --version v1 --side right --plan P1:D5,P2:D6 --view

판 1장의 작업 (손끝 기준, 경유점은 targets json 의 path 에서 읽음):
    [계획] 대기 → 첫 접근점        v1: 판 옆(통로 쪽)          v2: 판 앞 12cm
    [직선] 접근점 → 잡기           v1: 판 옆 → 틈 안 → 잡기    v2: 판 앞 → 잡기
    [정지] 볼트 해체 대기 (v2: 볼트 공간·작업자 영역 검사)
    [직선] 빼내기                  v1: 15mm → 옆으로 꺼냄      v2: 15mm → 앞으로 12cm
    [계획] 꺼낸 판 → 칸 위 (손 방향 바꾸기도 여기서, 겹치지 않게)
    [직선] 칸 위 → 내려놓기 → 칸 위
    [계획] 칸 위 → 대기
[계획] = planner.py 의 RRT-Connect (주변 장비와 3cm 여유), [직선] = 손끝 직선 이동 (5mm 여유).
기본은 P1~P6 을 차례로 D1~D6 에 놓는다. 한 구간이 실패해도 표시만 하고 다음으로 넘어간다.

입력: scenes/scene_<버전>_<통로>.xml, scenes/targets_<버전>_<통로>.json
출력: logs/path_<버전>_<통로>.csv
"""
import argparse
import csv
import json
import time

import mujoco
import mujoco.viewer
import numpy as np

import build_scene as bs
import metrics
import optimizer
import planner
import robots
from check_reach import (EN, POS_OK_MM, REMOVE_ORDER, ROOT, ROT_OK_DEG, Plates,
                         draw_hits, hit_text, make_seeds, solve_ik, unwrap)
from collision import MARGIN_FINE, MARGIN_FREE, Checker

STEP = 0.01          # 직선 구간 간격 m
APPROACH = 0.045     # 판 앞에서 띄우는 거리 m (갈고리 깊이 3.5cm + 1cm)
PULL = 0.015         # 빼내는 거리 m
UP_Z = 0.90          # 칸 위 높이 m
SLOT_GAP = 0.01      # 내려놓을 때 판 밑면과 바닥 사이 m
TILT_LIMIT_DEG = 2.0  # 판을 든 동안 기둥 기울기 기준 ° (R-09). 넘으면 그 구간은 실패
JITTER_AMP = 0.02    # 이보다 작은 폭으로 방향이 바뀌었다 돌아오면 '떨림' rad
SEAT = 0.006         # 거치대: 판 밑면이 받침 위 6mm 인 곳에서 이만큼 더 내려 받침에 얹음 m
BACK = 0.035         # 거치대: 판을 놓은 뒤 집게를 앞(+x)으로 물려 밑면 턱을 판 밑에서 빼는 거리 m (12-23)
LAY_TILT = 25.0      # 맨바닥: 아래 모서리를 바닥에 대기 전에 기울이는 각도 ° (집게 턱이 바닥에 안 닿게, 12-28)
LAY_THIN = 0.02      # 맨바닥: 이보다 얇은 판은 모서리를 대지 않고 공중에서 눕힘 m (집게가 바닥에 부딪힘)
LAY_HOLD = 75        # 맨바닥: 집게를 천천히 푸는 시간 (칸 수, 1칸 0.02초 = 1.5초)
ESCAPE = 0.30        # 빈 공간 이동의 출발·도착 근처(관절 0.3rad 안)는 5mm 여유로 검사 (좁은 곳에서 빠져나오기)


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

    def payload(self, plate):
        """들고 있는 판 무게를 집게 몸체 질량·무게중심에 더한다 (토크 계산용). plate=None 이면 되돌림"""
        m, g = self.m, self.gid
        if plate is None:
            m.body_mass[g], m.body_ipos[g] = self.m0, self.ip0
            return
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


# ---------------------------------------------------------------- 자세 구하기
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


def run_line(m, d, ik, ck, q, pts, plate_seq, margin):
    """손끝 직선 구간들을 이어서 따라간다. pts = [(p0,o0), (p1,o1), ...], plate_seq[k] = k 번째 구간에서 잡는 판.
    못 닿는 칸이 나오면 거기서 멈춘다 (억지로 잇지 않음). 반환: 구간별 결과 목록, 끝까지 갔는지"""
    qadr, dadr, lo, hi, sid = ik
    segs, done = [], True
    for k in range(len(pts) - 1):
        (p0, o0), (p1, o1) = pts[k], pts[k + 1]
        n = max(1, int(np.ceil(np.linalg.norm(p1 - p0) / STEP)))
        dang = 2 * np.degrees(np.arccos(min(1.0, abs(float(np.dot(o0, o1))))))
        n = max(n, int(np.ceil(dang / 5)))
        info = dict(qs=[], miss=0, bad=[], clear=margin * 1000)
        for i in range(1, n + 1):
            w = i / n
            qn, pe, re_ = solve_ik(m, d, qadr, dadr, lo, hi, sid, p0 + w * (p1 - p0), slerp(o0, o1, w), q, iters=150)
            if not (pe < POS_OK_MM and re_ < ROT_OK_DEG):
                info["miss"] = n - i + 1
                done = False
                break
            qn = unwrap(qn, q, lo, hi)
            _, cl, bad = ck.check(qn, plate_seq[k], margin)
            info["clear"] = min(info["clear"], cl)
            info["bad"] += bad
            info["qs"].append(qn)
            q = qn
        segs.append(info)
        if not done:
            for _ in range(k + 1, len(pts) - 1):
                segs.append(dict(qs=[], miss=-1, bad=[], clear=margin * 1000))   # -1 = 앞에서 멈춰 시도 안 함
            break
    return segs, done


def best_line(m, d, ik, ck, q_ref, seeds, pts, plate_seq):
    """직선 구간 시작 자세 후보마다 끝까지 따라가 보고, 문제 없이 끝나는 후보를 고른다.
    없으면 가장 멀리·덜 겹치며 간 후보. 반환: (시작 자세, 구간 결과, 성공 여부)"""
    safe, unsafe = ik_candidates(m, d, ik, ck, pts[0][0], pts[0][1], q_ref, seeds, plate_seq[0], MARGIN_FREE)
    if not safe:   # 3cm 여유로 안전한 시작점이 없으면 5mm 기준으로 다시 나눈다
        safe, unsafe = ik_candidates(m, d, ik, ck, pts[0][0], pts[0][1], q_ref, seeds, plate_seq[0], MARGIN_FINE)
    best = None
    for q0 in (safe + unsafe)[:10]:
        segs, done = run_line(m, d, ik, ck, q0, pts, plate_seq, MARGIN_FINE)
        nbad = sum(len(s["bad"]) for s in segs)
        if done and nbad == 0:
            return q0, segs, True
        score = (not done, sum(max(s["miss"], 0) for s in segs), nbad)
        if best is None or score < best[0]:
            best = (score, q0, segs)
    if best is None:
        return None, None, False
    return best[1], best[2], False


# ---------------------------------------------------------------- 경로 만들기
class Job:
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

    def free_move(self, name, q0, q1, plate):
        """빈 공간 이동: RRT-Connect → 지름길 다듬기 → 가감속.
        출발·도착 근처(ESCAPE 안)는 5mm, 나머지는 3cm 여유로 검사한다."""
        ck = self.ck

        def margin_at(q):
            near = min(np.abs(q - q0).max(), np.abs(q - q1).max()) < ESCAPE
            return MARGIN_FINE if near else MARGIN_FREE

        def okf(q):
            return ck.check(q, plate, margin_at(q))[0]

        def edge(a, b, res=0.03):
            n = max(1, int(np.ceil(np.abs(b - a).max() / res)))
            return all(okf(a + (b - a) * k / n) for k in range(1, n + 1))

        n0 = ck.n_checks
        try:
            path = planner.rrt_connect(edge, okf, q0, q1, self.ik[2], self.ik[3], seed=self.seed)
            path = planner.shortcut(path, edge, seed=self.seed)
            qs = planner.smooth_time(path)
            clear = min(ck.check(q, plate, MARGIN_FREE)[1] for q in qs[:: max(1, len(qs) // 40)])
            self.add(name, "계획", qs[1:], plate, clear=clear,
                     note=f"경유 {len(path) - 2}개, 검사 {ck.n_checks - n0}회")
        except planner.PlanError as e:
            # 계획 실패: 관절값으로 곧장 이어 보여 주되, 겹침을 그대로 기록한다
            qs = planner.smooth_time([q0, q1])
            bad, clear = [], MARGIN_FREE * 1000
            for q in qs:
                _, cl, b = ck.check(q, plate, margin_at(q))
                bad += b
                clear = min(clear, cl)
            self.add(name, "계획 실패", qs[1:], plate, bad=bad, clear=clear, note=str(e))
        return q1

    def line_moves(self, names, q0, segs, plate_seq):
        q = q0
        for nm, sg, pl in zip(names, segs, plate_seq):
            if sg["miss"] == -1:
                self.add(nm, "직선", [], pl, note="앞 구간에서 멈춤")
                continue
            note = f"{sg['miss']}칸 못 닿아 멈춤" if sg["miss"] else ""
            self.add(nm, "직선", sg["qs"], pl, miss=sg["miss"], bad=sg["bad"], clear=sg["clear"], note=note)
            if sg["qs"]:
                q = sg["qs"][-1]
        return q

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
        raise SystemExit("대기 자세 후보가 모두 안전하지 않습니다. plan_path.py 의 대기 자세 후보를 바꿔야 합니다.")

    def place_tip_z(self, th):
        sp = self.spec
        if sp["place"] == "floor":
            return th + SLOT_GAP
        if sp["place"] == "rack":
            return sp.get("rack_h", 0.0) + 0.006 + sp["plate_h"] / 2
        return sp["stand_h"] + th + 0.005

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

    def plate_job(self, plate, slot, q):
        xf = 0.0
        for n, th in bs.PLATES:
            xf += th
            if n == plate:
                break
        th = dict(bs.PLATES)[plate]
        z = bs.PLATE_Z
        sx, sy, _ = next(t for t in self.tg if t["name"].split()[0] == slot)["pos"]
        tag = f"{plate}→{slot}"
        dq, fq, sp = self.die_q, self.floor_q, self.spec
        at = lambda dx, dy, dz: (np.array([xf + dx, dy, z + dz]), dq)

        # 1) 잡기 직선 구간: 접근점들 → 잡기
        pre = [at(*w[1:]) for w in sp["pre"]] + [at(0, 0, 0)]
        pre_names = [f"{tag} {w[0]}" for w in sp["pre"][1:]] + [f"{tag} 잡기"]
        self.W.apply(self.st)
        n_pre = len(pre) - 1
        q_pick, segs_a, ok_a = best_line(self.m, self.d, self.ik, self.ck, q, self.seeds, pre, [plate] * n_pre)
        if q_pick is None:
            self.add(f"{tag} 꺼내기", "직선", [], plate, note=f"{sp['pre'][0][0]} 자세에 닿는 해가 없음")
            return q
        q = self.free_move(f"{tag} 대기→{sp['pre'][0][0]}", q, q_pick, None)
        q = self.line_moves(pre_names, q, segs_a, [plate] * n_pre)
        if any(s_["miss"] for s_ in segs_a):
            self.add(f"{tag} 이후", "-", [], plate, note="잡기 전에 멈춰 이 판은 중단")
            return q

        # 2) 볼트 해체 대기 → 3) 빼내기 직선 구간 (들고 있음)
        self.bolt_hold(tag, plate, q)
        self.st = dict(self.st, carry=plate, removed=self.st["removed"] + [plate])
        self.W.apply(self.st)
        post = [at(0, 0, 0)] + [at(*w[1:]) for w in sp["post"]]
        segs_b, _ = run_line(self.m, self.d, self.ik, self.ck, q, post, [plate] * len(sp["post"]), MARGIN_FINE)
        q = self.line_moves([f"{tag} {w[0]}" for w in sp["post"]], q, segs_b, [plate] * len(sp["post"]))

        # 4) 칸 위로 (빈 공간 계획, 손 방향도 여기서 바뀜) → 5) 내려놓기 직선 구간
        tz = self.place_tip_z(th)
        up_z = sp["up_z"]
        place = [(np.array([sx, sy, up_z]), fq), (np.array([sx, sy, tz]), fq)]
        q_up, segs_c, _ = best_line(self.m, self.d, self.ik, self.ck, q, self.seeds, place, [plate])
        if q_up is None:
            self.add(f"{tag} 칸 위로", "계획 실패", [], plate, note=f"{slot} 위 자세에 닿는 해가 없음")
            return q
        q = self.free_move(f"{tag} 칸 위로", q, q_up, plate)
        q = self.line_moves([f"{tag} 내려놓기"], q, segs_c, [plate])
        # 놓기: 지금 들고 있는 자리에서 아래 받침면으로 내려앉힌다
        self.d.qpos[:] = 0
        self.d.qpos[self.ik[0]] = q
        mujoco.mj_kinematics(self.m, self.d)
        placed = dict(self.st["placed"])
        placed[plate] = self.W.place_pose(plate)
        self.st = dict(self.st, carry=None, placed=placed)
        self.frames[-1] = (self.frames[-1][0], snap(self.st), self.frames[-1][2])
        self.W.apply(self.st)
        up, names = [(np.array([sx, sy, tz]), fq), (np.array([sx, sy, up_z]), fq)], [f"{tag} 칸 위로 복귀"]
        if sp["place"] == "rack":                          # 밑면 턱이 판 밑에 있으므로 뒤로 물린 뒤 올라간다
            low = tz - SEAT
            up = [(np.array([sx, sy, tz]), fq), (np.array([sx, sy, low]), fq), (np.array([sx + BACK, sy, low]), fq),
                  (np.array([sx + BACK, sy, up_z]), fq)]
            names = [f"{tag} 받침에 얹기", f"{tag} 집게 물리기"] + names
        segs_d, _ = run_line(self.m, self.d, self.ik, self.ck, q, up, [plate] * len(names), MARGIN_FINE)
        return self.line_moves(names, q, segs_d, [plate] * len(names))

    def run(self, plan):
        self.W.apply(self.st)
        q_ready = self.ready()
        self.frames.append((q_ready.copy(), snap(self.st), -1))
        q = q_ready
        for plate, slot in plan:
            q = self.plate_job(plate, slot, q)
            self.W.apply(self.st)
            q = self.free_move(f"{plate}→{slot} 대기로", q, q_ready, None)
        self.W.apply(dict(removed=[], carry=None, placed={}))


class RuleJob(Job):
    """규칙 기반 움직임 (기본).
    1) 팔 모양 고정: 대기 자세의 팔 모양을 정하고, 이후 모든 구간을 앞 자세에서 이어서 푼다.
       한 칸에 관절이 크게 튀면(팔 모양이 바뀌려 하면) 그 길은 버린다.
    2) 손끝 직선 + 가감속: 모든 관절이 같이 출발해 같이 멈춘다.
    3) 빈 공간 이동은 정해진 패턴 순서로 시도: 곧장 → (옆으로 → 앞으로) → (앞으로 → 옆으로).
       같은 입력이면 항상 같은 길. 셋 다 안 될 때만 무작위 탐색(RRT).
    4) 판 사이에는 대기 자세로 돌아가지 않고 다음 판으로 바로 간다 (마지막에만 대기 자세로)."""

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

    def travel(self, name, p1, o1, plate, tail=None):
        """빈 공간 이동: 정해진 패턴을 순서대로 시험하고 처음으로 문제 없는 길을 쓴다"""
        p0, o0 = self.p.copy(), self.o.copy()
        zt = max(p0[2], p1[2])
        near = lambda p: MARGIN_FINE if min(np.linalg.norm(p - p0), np.linalg.norm(p - p1)) < 0.10 else MARGIN_FREE
        cands = [("곧장", [p0, p1])]
        for tag, mid in (("옆→앞", [p0[0], p1[1], zt]), ("앞→옆", [p1[0], p0[1], zt])):
            pts = [p0, np.array([p0[0], p0[1], zt]), np.array(mid, float), np.array([p1[0], p1[1], zt]), p1]
            clean = [pts[0]]
            for x in pts[1:]:
                if np.linalg.norm(x - clean[-1]) > 1e-4:
                    clean.append(x)
            cands.append((tag, clean))
        for tag, pts in cands:
            # 손 방향은 가장 긴 구간에서만 바꾼다
            lens = [np.linalg.norm(b - a) for a, b in zip(pts[:-1], pts[1:])]
            k_rot = int(np.argmax(lens))
            q, res, ok = self.q, [], True
            for k, (a, b) in enumerate(zip(pts[:-1], pts[1:])):
                oa = o0 if k <= k_rot else o1
                ob = o1 if k >= k_rot else o0
                r = self.eased_line(q, a, oa, b, ob, plate, near)
                res.append(r)
                if r["miss"] or r["bad"]:
                    ok = False
                    break
                q = r["qs"][-1] if r["qs"] else q
            if ok:
                self.commit(name, "규칙", res, plate, note=f"패턴: {tag}")
                return True
        # 마지막 수단: 무작위 탐색 (팔 모양이 같은 해를 먼저)
        safe, unsafe = ik_candidates(self.m, self.d, self.ik, self.ck, p1, o1, self.q, self.seeds, plate, MARGIN_FINE)
        pool = sorted(safe, key=lambda q: branch(q) != branch(self.q)) or unsafe
        if not pool:
            self.add(name, "계획 실패", [], plate, note="목표 자세에 닿는 해가 없음")
            return False
        self.q = self.free_move(name, self.q, pool[0], plate)
        self.segs[-1]["note"] = "패턴 3가지 모두 실패 → 무작위 탐색 · " + self.segs[-1]["note"]
        self.sync_pose()
        return True

    def plate_job(self, plate, slot, q_unused=None):
        xf = 0.0
        for n, th in bs.PLATES:
            xf += th
            if n == plate:
                break
        th = dict(bs.PLATES)[plate]
        z = bs.PLATE_Z
        if self.spec["place"] == "lay":
            sx, sy = self.spot(slot)
        else:
            sx, sy, _ = next(t for t in self.tg if t["name"].split()[0] == slot)["pos"]
        tag = f"{plate}→{slot}"
        dq, fq, sp = self.die_q, self.floor_q, self.spec
        at = lambda dx, dy, dz: np.array([xf + dx, dy, z + dz])
        self.W.apply(self.st)

        # 1) 첫 접근점까지 빈 공간 이동 → 직선으로 잡기
        approach = [(at(*w[1:]), dq) for w in sp["pre"][1:]] + [(at(0, 0, 0), dq)]
        if not self.travel(f"{tag} →{sp['pre'][0][0]}", at(*sp["pre"][0][1:]), dq, None, tail=(approach, plate)):
            return
        for w in sp["pre"][1:]:
            self.straight(f"{tag} {w[0]}", at(*w[1:]), dq, plate)
        if not self.straight(f"{tag} 잡기", at(0, 0, 0), dq, plate):
            self.add(f"{tag} 이후", "-", [], plate, note="잡기 전에 멈춰 이 판은 중단")
            return
        # 2) 볼트 해체 대기 → 3) 빼내기 (들고 있음)
        self.bolt_hold(tag, plate, self.q)
        self.st = dict(self.st, carry=plate, removed=self.st["removed"] + [plate])
        self.W.apply(self.st)
        order = [n for n, _ in bs.PLATES]
        behind = order[order.index(plate) - 1] if order.index(plate) else "die"     # 바로 뒤에 맞닿아 있는 판 (P6 은 금형 몸체)
        for k, w in enumerate(sp["post"]):
            self.straight(f"{tag} {w[0]}", at(*w[1:]), dq, plate, touch=(behind,) if k == 0 else ())
        if sp["place"] == "lay":
            return self.lay_down(tag, plate, slot, th)
        # 4) 칸 위로 → 5) 내려놓기 (거치대는 받침에 얹기) → 6) 집게를 물려 칸 위로 복귀
        above = np.array([sx, sy, sp["up_z"]])
        tz = self.place_tip_z(th)
        self.travel(f"{tag} 칸 위로", above, fq, plate, tail=([(np.array([sx, sy, tz]), fq)], plate))
        self.straight(f"{tag} 내려놓기", np.array([sx, sy, tz]), fq, plate)
        rack = sp["place"] == "rack"
        if rack:
            self.straight(f"{tag} 받침에 얹기", np.array([sx, sy, tz - SEAT]), fq, plate, touch=(f"rack_{slot}",))
        self.d.qpos[:] = 0
        self.d.qpos[self.ik[0]] = self.q
        mujoco.mj_kinematics(self.m, self.d)
        placed = dict(self.st["placed"])
        placed[plate] = self.W.place_pose(plate)
        self.st = dict(self.st, carry=None, placed=placed)
        self.frames[-1] = (self.frames[-1][0], snap(self.st), self.frames[-1][2])
        self.W.apply(self.st)
        if rack:
            # 집게 밑면 턱이 판 밑에 들어가 있어, 곧장 올리면 판과 4mm 겹친다 (12-23 확인) → 뒤로 물린 뒤 올라간다
            self.straight(f"{tag} 집게 물리기", np.array([sx + BACK, sy, tz - SEAT]), fq, plate)
            above = above + np.array([BACK, 0, 0])
        self.straight(f"{tag} 칸 위로 복귀", above, fq, plate)

    # ---- 맨바닥에 눕혀 놓기 (v5)
    def spot(self, slot):
        """놓을 지점 x, y: 시험용 지점 이름(D1) 또는 가리킨 좌표("1.21/-0.83")"""
        if slot in self.spec["spots"]:
            return self.spec["spots"][slot]
        return [float(v) for v in slot.split("/")]

    def lay_yaw(self, x, y):
        """가리킨 지점에서 판이 눕는 방향 (rad). 팔이 어깨 축에서 옆으로 어긋나 있어 지점마다 방향이 하나로 정해진다"""
        if not hasattr(self, "arm_side"):
            m, d, qadr, sid = self.m, self.d, self.ik[0], self.ik[4]
            d.qpos[:] = 0
            mujoco.mj_kinematics(m, d)
            j1, j2 = m.joint(robots.R.joints[0]).id, m.joint(robots.R.joints[1]).id
            self.arm_base = d.xanchor[j1][:2].copy()
            self.arm_side = abs(float((d.site_xpos[sid] - d.xanchor[j1]) @ d.xaxis[j2]))
        dx, dy = x - self.arm_base[0], y - self.arm_base[1]
        return float(np.arctan2(dy, dx) - np.arcsin(self.arm_side / np.hypot(dx, dy)))

    def lay_pose(self, slot, th, deg, up):
        """기울기 deg, 판 아래 모서리 높이 up 일 때 손끝 위치·자세. 판 앞면이 바깥, 뒷면이 바닥 쪽으로 눕는다"""
        x, y = self.spot(slot)
        a, r = self.lay_yaw(x, y), np.radians(deg)
        u = np.array([np.cos(a), np.sin(a), 0.0])
        edge = np.array([x, y, up]) + u * self.spec["plate_h"] / 2
        ax = -np.cos(r) * u - np.array([0, 0, np.sin(r)])        # 집게 x: 앞면 → 뒷면
        az = np.sin(r) * u - np.array([0, 0, np.cos(r)])         # 집게 z: 손목 → 턱
        R = np.stack([ax, np.cross(az, ax), az], axis=1)
        return edge - ax * th - az * self.spec["plate_h"] / 2, quat_of(R)

    def lay_move(self, name, slot, th, a, b, plate, touch=()):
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
            _, cl, bad = self.ck.check(qn, plate, MARGIN_FINE, touch)
            out["clear"] = min(out["clear"], cl)
            out["bad"] += bad
            out["qs"].append(qn)
            q = qn
        self.commit(name, "눕히기", [out], plate)
        return out["miss"] == 0

    def release_angle(self, slot, th):
        """기울이면서 손목 꺾기 힘을 보다가, 한계(× lay_load)를 넘기 직전 각도에서 멈춘다. 끝까지 괜찮으면 lay_deg.
        실제 로봇은 센서로 잰 힘을 쓴다. 여기서는 장면의 판 무게로 계산한 중력 토크로 대신한다 (바닥 받침은 빼고 셈)"""
        qadr, dadr, lo, hi, sid = self.ik
        m, d, k = self.m, self.d, 3                              # k: 손목 꺾기 (robots.R.joints 순서)
        aid = next(a for a in range(m.nu) if m.actuator_trnid[a, 0] == m.joint(robots.R.joints[k]).id)
        limit = m.actuator_forcerange[aid, 1] * self.spec["lay_load"]
        q, best = self.q, LAY_TILT
        for deg in np.arange(0, self.spec["lay_deg"] + 0.1, 0.5):
            p, o = self.lay_pose(slot, th, deg, 0.05)
            q, _, _ = solve_ik(m, d, qadr, dadr, lo, hi, sid, p, o, q, iters=150)
            d.qpos[:] = 0
            d.qpos[qadr] = q
            d.qvel[:] = 0
            mujoco.mj_forward(m, d)
            if deg > LAY_TILT and abs(d.qfrc_bias[dadr[k]]) > limit:
                break
            best = max(best, float(deg))
        self.sync_pose()
        return best

    def can_place(self, plate, slot):
        """잡기 전에: 가리킨 곳에서 눕혀 놓고 물러나는 동작이 끝까지 되는지 미리 풀어 본다 (지금 팔 모양 그대로)"""
        keep = (self.q, self.st, self.segs, self.frames)
        th, ok = dict(bs.PLATES)[plate], False
        self.st = dict(self.st, carry=plate, removed=self.st["removed"] + [plate], laying=True)
        self.W.apply(self.st)
        p, o = self.lay_pose(slot, th, 0, 0.35)
        safe, _ = ik_candidates(self.m, self.d, self.ik, self.ck, p, o, self.q, self.seeds, plate, MARGIN_FINE)
        for q in [q for q in safe if branch(q) == branch(keep[0])][:3]:
            self.q, self.segs, self.frames = q, [], [(q, snap(self.st), -1)]
            steps, _ = self.lay_steps(slot, th)
            if all(self.lay_move("미리 보기", slot, th, a, b, plate, touch) for _, a, b, touch in steps) \
                    and not any(sg["bad"] for sg in self.segs):
                ok = True
                break
        self.q, self.st, self.segs, self.frames = keep
        self.W.apply(self.st)
        self.sync_pose()
        return ok

    def lay_steps(self, slot, th):
        """놓는 동작 [(이름, 시작, 끝 (기울기 °, 모서리 높이 m), 닿아도 되는 것)], 마지막 자세"""
        thin = th < LAY_THIN
        end = self.spec["thin_deg"] if thin else self.release_angle(slot, th)
        up, low = (0, 0.35), (0, 0.15 if thin else 0.06)
        if thin:
            rest = (end, 0.012)
            return [("내리기", up, low, ()), ("공중에서 눕히기", low, (end, low[1]), ()),
                    ("바닥으로", (end, low[1]), rest, ())], rest
        rest = (end, 0.0005)
        return [("내리기", up, low, ()), ("기울이기", low, (LAY_TILT, 0.05), ()),
                ("모서리 대기", (LAY_TILT, 0.05), (LAY_TILT, 0.0005), ("floor",)),
                ("눕히기", (LAY_TILT, 0.0005), rest, ("floor",))], rest

    def lay_down(self, tag, plate, slot, th):
        """자리 위로 → 기울이기 → 모서리 대기 → 눕히기 → 천천히 풀기 → 물러나기. 얇은 판은 공중에서 눕혀 내린다"""
        up, low = (0, 0.35), (0, 0.15 if th < LAY_THIN else 0.06)
        p1, o1 = self.lay_pose(slot, th, *up)
        self.travel(f"{tag} 자리 위로", p1, o1, plate, tail=([self.lay_pose(slot, th, *low)], plate))
        self.st = dict(self.st, laying=True)
        self.W.apply(self.st)
        steps, rest = self.lay_steps(slot, th)
        end = rest[0]
        for nm, a, b, touch in steps:
            if not self.lay_move(f"{tag} {nm}", slot, th, a, b, plate, touch):
                self.add(f"{tag} 이후", "-", [], plate, note="눕히는 중에 멈춰 이 판은 중단")
                return
        _, cl, bad = self.ck.check(self.q, plate, MARGIN_FINE, ("floor",))
        self.add(f"{tag} 천천히 풀기", "정지", [self.q] * LAY_HOLD, plate, bad=bad, clear=cl, note=f"{end:.1f}° 에서 놓음")
        x, y = self.spot(slot)
        yaw = self.lay_yaw(x, y)
        u = np.array([np.cos(yaw), np.sin(yaw), 0.0])
        ax = np.array([0, 0, -1.0])
        pose = (np.array([x, y, th / 2]), quat_of(np.stack([ax, np.cross(u, ax), u], axis=1)))
        self.st = dict(self.st, carry=None, laying=None, placed=dict(self.st["placed"], **{plate: pose}))
        self.frames[-1] = (self.frames[-1][0], snap(self.st), self.frames[-1][2])
        self.W.apply(self.st)
        self.lay_move(f"{tag} 집게 빼기", slot, th, rest, (end, 0.15), plate)
        self.lay_move(f"{tag} 자리 위로 복귀", slot, th, (end, 0.15), up, plate)

    def run(self, plan):
        self.W.apply(self.st)
        self.q = self.ready()
        if self.spec["place"] == "lay":
            # 같은 자세를 0° 에 가까운 각도로 (266° → -94°). 어깨 회전이 한계 360° 에 걸리지 않게 (12-28)
            lo, hi = self.ik[2], self.ik[3]
            near0 = (self.q + np.pi) % (2 * np.pi) - np.pi
            self.q = np.where((near0 >= lo) & (near0 <= hi), near0, self.q)
        self.sync_pose()
        self.frames.append((self.q.copy(), snap(self.st), -1))
        for plate, slot in plan:
            if self.spec["place"] == "lay" and not self.can_place(plate, slot):
                self.add(f"{plate}→{slot} 놓을 수 있나", "거절", [], None, miss=1,
                         note="가리킨 곳에 놓을 수 없음 (닿지 않거나 부딪힘) → 잡지 않고 알림")
                break
            self.plate_job(plate, slot)
        self.W.apply(self.st)
        self.travel("대기로", self.ready_p, self.die_q, None)
        self.W.apply(dict(removed=[], carry=None, placed={}))



# 최적화 점수의 무게 (결과를 보고 조정)
W_HIT = 100.0      # 겹침 (한 번이라도 겹치면 큰 벌점 + 깊이)
W_CLEAR = 5.0      # 여유 부족 (여유 기준보다 가까운 만큼)
W_TAU = 0.5        # 관절 토크 (관절 힘 한계 대비 비율의 제곱 합)
W_TILT = 50.0      # 판을 든 동안 기둥 기울기 (허용 3° 를 넘는 만큼, rad)
W_SMOOTH = 5.0     # 매끄러움·이동량 (관절 속도·가속도 제곱 합)
TILT_OK = np.radians(3.0)


class OptJob(RuleJob):
    """최적화 움직임: 빈 공간 이동(판을 든 채 칸 위로, 칸 → 다음 판, 대기로)을 점수로 최적화한다.
    정밀 구간(잡기, 빼내기, 내려놓기)은 RuleJob 과 같은 손끝 직선.
    1) 도착 자세의 관절 해를 여러 개 구해 정적 점수(토크·여유)가 좋은 2개를 후보로
    2) 후보마다 처음 경로 = 관절 보간 직선, (그 직선이 겹치면) RRT-Connect 경로
    3) 처음 경로마다 STOMP 최적화 → 촘촘히 다시 검사해 겹침 없는 것 중 점수가 가장 낮은 경로
    4) 모두 실패하면 RuleJob 방식(패턴 → 무작위 탐색)으로"""

    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        m = self.m
        self.lim = np.ones(robots.R.n)
        for a in range(m.nu):
            j = m.actuator_trnid[a, 0]
            for k, jn in enumerate(robots.R.joints):
                if j == m.joint(jn).id and m.actuator_forcelimited[a]:
                    self.lim[k] = m.actuator_forcerange[a, 1]
        zd, zp = np.array(self.spec["die_R"])[:, 2], np.array(self.spec["place_R"])[:, 2]
        self.tilt_ref = zd if np.allclose(zd, zp) else None      # 금형 쪽과 놓는 쪽 손 방향이 같을 때만 기울기 검사
        self.opt_log = []

    def state_cost(self, plate, q0, q1, holding):
        m, d = self.m, self.d
        qadr, dadr, lo, hi, sid = self.ik
        ref = self.tilt_ref if holding else None

        def cost(q):
            d.qpos[:] = 0
            d.qpos[qadr] = q
            d.qvel[:] = 0
            mujoco.mj_forward(m, d)                  # 위치·충돌·중력 토크를 한 번에
            near = min(np.abs(q - q0).max(), np.abs(q - q1).max()) < ESCAPE
            margin = MARGIN_FINE if near else MARGIN_FREE
            _, clear, bad = self.ck.classify(plate, margin)
            c = 0.0
            if bad:
                c += W_HIT * (1.0 + sum(max(0.0, -dm) for _, dm in bad) / 10.0)
            c += W_CLEAR * max(0.0, margin * 1000 - clear) / (margin * 1000)
            tau = d.qfrc_bias[dadr] / self.lim
            c += W_TAU * float(tau @ tau)
            if ref is not None:
                z = d.site_xmat[sid].reshape(3, 3)[:, 2]
                ang = float(np.arccos(np.clip(z @ ref, -1, 1)))
                c += W_TILT * max(0.0, ang - TILT_OK)
            return c
        return cost

    def check_frames(self, frames, plate, q0, q1):
        bad, clear = [], MARGIN_FREE * 1000
        for q in frames:
            near = min(np.abs(q - q0).max(), np.abs(q - q1).max()) < ESCAPE
            _, cl, b = self.ck.check(q, plate, MARGIN_FINE if near else MARGIN_FREE)
            bad += b
            clear = min(clear, cl)
        return bad, clear

    def travel(self, name, p1, o1, plate, tail=None):
        t0 = time.time()
        lo, hi = self.ik[2], self.ik[3]
        holding = self.st["carry"] is not None
        q0 = self.q.copy()
        safe, _ = ik_candidates(self.m, self.d, self.ik, self.ck, p1, o1, q0, self.seeds, plate, MARGIN_FINE)
        if not safe:
            return super().travel(name, p1, o1, plate)
        # 도착 자세 후보: 정적 점수(토크·여유) + 관절 거리
        static = self.state_cost(plate, q0, q0, holding)
        goals = sorted(safe, key=lambda q: static(q) + 0.2 * float(np.abs(q - q0).sum()))[:2]
        best = None
        tried = 0
        for gi, qg in enumerate(goals):
            cost = self.state_cost(plate, q0, qg, holding)
            inits = [("관절 직선", [q0, qg])]
            lin_bad, _ = self.check_frames(optimizer.eased([q0, qg]), plate, q0, qg)
            if lin_bad and gi == 0:
                edge = lambda a, b: all(cost(a + (b - a) * k / max(1, int(np.ceil(np.abs(b - a).max() / 0.03)))) < W_HIT
                                        for k in range(1, max(1, int(np.ceil(np.abs(b - a).max() / 0.03))) + 1))
                try:
                    path = planner.rrt_connect(edge, lambda q: cost(q) < W_HIT, q0, qg, lo, hi, seed=self.seed)
                    inits.append(("RRT", planner.shortcut(path, edge, seed=self.seed)))
                except planner.PlanError:
                    pass
            for tag, init in inits:
                tried += 1
                start = optimizer.total_cost(optimizer.resample(init, 26), cost, W_SMOOTH)
                P, score, _ = optimizer.stomp(q0, qg, init, cost, lo, hi, n=24, iters=30, samples=10,
                                              w_smooth=W_SMOOTH, seed=self.seed + tried)
                frames = optimizer.eased(P)
                bad, clear = self.check_frames(frames, plate, q0, qg)
                cand = (bool(bad), score, tag, gi, P, frames, bad, clear, start)
                if best is None or cand[:2] < best[:2]:
                    best = cand
        hit, score, tag, gi, P, frames, bad, clear, start = best
        if hit:
            # 최적화로도 겹침을 못 없앰 → 규칙·무작위 탐색 방식으로
            return super().travel(name, p1, o1, plate)
        sec = time.time() - t0
        self.add(name, "최적화", frames, plate, bad=bad, clear=clear,
                 note=f"처음 경로 {tag}·도착 해 {gi + 1}번 · 점수 {start:.1f}→{score:.1f} · {sec:.0f}초")
        self.opt_log.append((name, start, score, sec))
        self.q = frames[-1].copy()
        self.sync_pose()
        return True



W_TRAVEL = 2.0     # 손끝 공간 최적화: 관절 이동량 (rad 합)
W_WORK = 0.05      # 손끝 공간 최적화: 관절이 한 일 (토크 × 돈 각도, J 당). 올렸다 내리는 동작에 비용이 붙음
W_TAU_HOLD = 0.2   # 손끝 공간 최적화: 판을 들고 있을 때만, 관절 토크(한계 대비)의 제곱 (무거운 짐을 멀리 오래 들지 않게)
W_SMOOTH_T = 50.0  # 손끝 공간 최적화: 손끝 경로 매끄러움
SUB = 2            # 최적화 중 점 사이를 몇 칸으로 나눠 이어 풀지 (검사와 기준을 맞추려고)
JUMP_F = 0.25      # 한 칸(약 1~5cm)에 관절이 이보다 많이 돌면 팔 모양이 바뀐 것으로 봄 (rad). 최적화·검사 공통


def rz(a):
    c, s_ = np.cos(a), np.sin(a)
    return np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])


class TaskJob(OptJob):
    """손끝 공간 최적화 (기본).
    판을 든 채 기둥이 수직이어야 하므로, 경로를 손끝 위치(x, y, z)와 수직축 회전으로만 바꾼다.
    점마다 역기구학으로 관절값을 구하므로 기둥 기울기는 늘 0° (조건으로 보장).
    점수 = 겹침·여유 + 관절이 한 일 + 관절 이동량 + 팔 모양 바뀜·못 닿음 + 손끝 경로 매끄러움
         (+ 판을 들고 있으면 관절 토크 제곱)
         + 뒤따르는 동작(내려놓기, 잡으러 들어가기)이 그 팔 모양으로 문제없는지
    최적화 중에도 점 사이를 SUB 칸으로 나눠 이어 풀고, 못 닿음·팔 모양 기준을 마지막 검사와 같게 둔다.
    처음 경로 3가지(곧장 / 필요한 만큼 올려 옮기기 / 몸 가까이 당겨 옮기기)를 모두 최적화하고,
    마지막 촘촘한 검사(1cm 간격)를 통과한 것 중 점수가 가장 낮은 경로를 쓴다.
    검사에서 떨어지면 더 촘촘하게(SUB×2) 한 번 더 최적화해 보고, 탈락 이유를 비고에 남긴다.
    금형 쪽과 놓는 쪽 손 방향이 다르면(v1) 관절 공간 최적화(OptJob)로 넘어간다."""

    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        self.Rref = np.array(self.spec["die_R"], dtype=float)

    def yaw_of(self, quat):
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, quat)
        Rrel = R.reshape(3, 3) @ self.Rref.T
        return float(np.arctan2(Rrel[1, 0], Rrel[0, 0]))

    def quat_yaw(self, yaw):
        return quat_of(rz(yaw) @ self.Rref)

    def point(self, q_prev, p, yaw, margin, plate, holding, iters=100):
        """손끝 점 하나: 앞 자세에서 이어 풀고 점수를 매긴다. 반환: (관절값, 점수, 문제 종류 또는 None)"""
        m, d = self.m, self.d
        qadr, dadr, lo, hi, sid = self.ik
        qn, pe, re_ = solve_ik(m, d, qadr, dadr, lo, hi, sid, p, self.quat_yaw(yaw), q_prev, iters=iters)
        qn = unwrap(qn, q_prev, lo, hi)
        c, why = 0.0, None
        if not (pe < POS_OK_MM and re_ < ROT_OK_DEG):
            c += W_HIT
            why = "못 닿음"
        step = np.abs(qn - q_prev)
        if step.max() > JUMP_F:
            c += W_HIT
            why = why or "팔 모양 바뀜"
        d.qpos[:] = 0
        d.qpos[qadr] = qn
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        _, clear, bad = self.ck.classify(plate, margin)
        if bad:
            c += W_HIT * (1.0 + sum(max(0.0, -dm) for _, dm in bad) / 10.0)
            why = why or ("겹침 " + hit_text(sorted({b for b, _ in bad})))
        c += W_CLEAR * max(0.0, margin * 1000 - clear) / (margin * 1000)
        tau = d.qfrc_bias[dadr]
        c += W_WORK * float(np.abs(tau) @ step) + W_TRAVEL * float(step.sum())
        if holding:
            t = tau / self.lim
            c += W_TAU_HOLD * float(t @ t)
        return qn, c, why

    def path_eval(self, plate, holding, q0, tail, sub=SUB):
        """손끝 경로 X((n+2)×4) → (중간 점 점수 n개, 끝점·뒤따르는 동작 점수)"""

        def ev(X):
            p0, p1 = X[0, :3], X[-1, :3]
            q, costs = q0, np.zeros(len(X))
            for i in range(1, len(X)):
                for k in range(1, sub + 1):                 # 점 사이를 sub 칸으로
                    x = X[i - 1] + (X[i] - X[i - 1]) * k / sub
                    near = min(np.linalg.norm(x[:3] - p0), np.linalg.norm(x[:3] - p1)) < 0.10
                    q, c, _ = self.point(q, x[:3], x[3], MARGIN_FINE if near else MARGIN_FREE, plate, holding)
                    costs[i] += c
            extra = costs[-1]
            if tail:
                pts, tplate = tail
                pa, ya = X[-1, :3], X[-1, 3]
                for tp, to in pts:                          # 뒤따르는 직선 동작: 몇 점만 찍어 본다
                    yb = self.yaw_of(to)
                    for w in (0.33, 0.66, 1.0):
                        q, c, _ = self.point(q, pa + w * (tp - pa), ya + w * (yb - ya), MARGIN_FINE, tplate, holding)
                        extra += c
                    pa, ya = tp, yb
            return costs[1:len(costs) - 1], extra
        return ev

    def validate(self, P, plate, holding):
        """최적화된 손끝 경로 → 재생 프레임 + 촘촘한 검사 (경로 전체 가감속, 1cm 안팎 간격, 앞 칸에서 이어 풂).
        반환: frames, 문제 목록(문자열), bad(겹침 목록), clear"""
        L = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(P[:, :3], axis=0), axis=1)
                                            + 0.3 * np.abs(np.diff(P[:, 3])))])
        k = max(2, int(np.ceil(L[-1] / STEP * 1.5)))
        w = (0.5 - 0.5 * np.cos(np.pi * np.arange(1, k + 1) / k)) * L[-1]
        q, frames, probs, bad_all, clear = self.q.copy(), [], {}, [], MARGIN_FREE * 1000
        p0, p1 = P[0, :3], P[-1, :3]
        for i, x in enumerate(w):
            pt = np.array([np.interp(x, L, P[:, j]) for j in range(4)])
            near = min(np.linalg.norm(pt[:3] - p0), np.linalg.norm(pt[:3] - p1)) < 0.10
            margin = MARGIN_FINE if near else MARGIN_FREE
            qn, _, why = self.point(q, pt[:3], pt[3], margin, plate, holding, iters=150)
            _, cl, bad = self.ck.classify(plate, margin)
            clear = min(clear, cl)
            bad_all += bad
            if why:
                if why not in probs:
                    probs[why] = [0, i + 1, pt[:3].copy()]
                probs[why][0] += 1
            frames.append(qn)
            q = qn
        txt = [f"{kind} {n}칸(처음 {i}/{len(w)}번째, 손끝 {p[0]:.2f},{p[1]:.2f},{p[2]:.2f})" for kind, (n, i, p) in probs.items()]
        return frames, txt, bad_all, clear

    def travel(self, name, p1, o1, plate, tail=None):
        if self.tilt_ref is None:                          # 손 방향이 바뀌는 버전(v1)은 관절 공간 최적화로
            return super().travel(name, p1, o1, plate, tail)
        t0 = time.time()
        holding = self.st["carry"] is not None
        p0 = self.p.copy()
        y0, y1 = self.yaw_of(self.o), self.yaw_of(o1)
        x0, x1 = np.concatenate([p0, [y0]]), np.concatenate([p1, [y1]])
        base = self.d.xpos[self.ck.mount][:2].copy()
        zt = max(p0[2], p1[2])
        zl = zt + 0.10                                      # 올려 옮기기: 필요한 만큼만
        mid = (p0[:2] + p1[:2]) / 2 - base
        body = base + 0.60 * mid / max(np.linalg.norm(mid), 1e-6)
        inits = [("곧장", [x0, x1]),
                 ("올려 옮기기", [x0, np.array([*p0[:2], zl, y0]), np.array([*p1[:2], zl, y1]), x1]),
                 ("몸 가까이", [x0, np.array([*body, zt, (y0 + y1) / 2]), x1]),
                 # ㄱ자 경로: 냉각수조 모서리를 비켜 가도록 한 방향씩 (12-07 추가)
                 ("옆 먼저", [x0, np.array([p0[0], p1[1], zt, (y0 + y1) / 2]), x1]),
                 ("앞 먼저", [x0, np.array([p1[0], p0[1], zt, (y0 + y1) / 2]), x1])]
        lo = np.array([-0.5, -2.0, 0.10, -np.pi])
        hi = np.array([2.0, 2.0, 2.10, np.pi])
        q_start = self.q.copy()
        results = []
        tries = list(enumerate(inits))
        if self.spec["place"] == "lay":
            # 맨바닥: 후보가 모두 탈락하면, 난수를 바꿔 두 번까지 더 찾아본다 (12-28)
            tries += [(k + 100 * r, x) for r in (1, 2) for k, x in enumerate(inits)]
        for k, (tag, init) in tries:
            if k >= 100 and k % 100 == 0 and any(not r[0] for r in results):
                break
            ev = self.path_eval(plate, holding, q_start, tail)
            P, score, start, acc = optimizer.stomp_task(x0, x1, init, ev, lo, hi, [0.04, 0.04, 0.04, 0.08], n=18,
                                                       iters=20, samples=6, w_smooth=W_SMOOTH_T, seed=self.seed + k)
            frames, probs, bad, clear = self.validate(P, plate, holding)
            if probs:                                      # 탈락 → 더 촘촘하게 한 번 더
                ev2 = self.path_eval(plate, holding, q_start, tail, sub=SUB * 2)
                P2, score2, _, acc2 = optimizer.stomp_task(x0, x1, P, ev2, lo, hi, [0.02, 0.02, 0.02, 0.04], n=18,
                                                          iters=10, samples=6, w_smooth=W_SMOOTH_T, seed=self.seed + 10 + k)
                f2, pr2, b2, c2 = self.validate(P2, plate, holding)
                if not pr2:
                    P, score, acc, frames, probs, bad, clear = P2, score2, acc + acc2, f2, pr2, b2, c2
                    tag += "(다시 다듬음)"
            results.append((bool(probs), score, tag, start, acc, P, frames, bad, clear, probs))
        results.sort(key=lambda r: r[:2])
        failed, score, tag, start, acc, P, frames, bad, clear, probs = results[0]
        summary = " / ".join(f"{r[2]} {r[3]:.0f}→{r[1]:.0f}" + (f" [탈락: {'; '.join(r[9])}]" if r[0] else "")
                             for r in results)
        if failed and holding:
            # 판을 든 채로는 관절 공간·패턴·무작위 탐색으로 넘어가지 않는다 (기둥 수직을 보장하지 못함 → 판이 기울거나 뒤집힘).
            # 가장 나은 후보를 보여 주되 실패로 기록하고, 실제라면 판을 든 채 멈추고 알린다.
            self.add(name, "최적화 실패", frames, plate, bad=bad + [(p, 0.0) for p in probs], clear=clear,
                     note=f"판을 든 채: 손끝 공간 후보 {len(results)}가지 모두 탈락 → 정지·알림 ({summary})")
            self.q = frames[-1].copy()
            self.sync_pose()
            return False
        if failed:
            note = f"손끝 공간 최적화 {len(results)}가지 모두 탈락 ({summary}) → 관절 공간 최적화로"
            ok = super().travel(name, p1, o1, plate, tail)
            self.segs[-1]["note"] = note + " · " + self.segs[-1]["note"]
            return ok
        sec = time.time() - t0
        self.add(name, "최적화", frames, plate, bad=bad, clear=clear,
                 note=f"손끝 공간 · 선택: {tag} ({start:.0f}→{score:.0f}, 개선 {acc}번) · 후보: {summary} · {sec:.0f}초")
        self.opt_log.append((name, start, score, sec))
        self.q = frames[-1].copy()
        self.sync_pose()
        return True


# ---------------------------------------------------------------- 보기
def verdict(sg):
    if sg["kind"] == "계획 실패" or sg["miss"] or sg["bad"]:
        return "실패"
    if sg["jitter"] or sg["steps"] == 0:
        return "주의"
    return "OK"


def play(m, d, qadr, mount, job, side, speed):
    s = -1 if side == "right" else 1
    for n, a in (("neighbor_A", 0.12), ("neighbor_B", 0.12), ("downstream", 0.35), ("worker", 0.3)):
        m.geom_rgba[m.geom(n).id, 3] = a
    for k in range(m.nsite):
        if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_SITE, k) or "").startswith("T"):
            m.site_rgba[k, 3] = 0
    print("\n뷰어: 경로를 재생합니다. 마우스 왼쪽 끌기 = 회전, 오른쪽 끌기 = 이동, 휠 = 확대. 창을 닫으면 끝납니다.")
    segs = job.segs
    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        v.cam.lookat[:] = [0.55, s * 0.45, 0.85]
        v.cam.distance = 3.6
        v.cam.azimuth = -120 * s
        v.cam.elevation = -25
        v.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = False
        while v.is_running():
            last_seg, last_key = None, None
            for q, st, si in job.frames:
                if not v.is_running():
                    break
                key = (st["carry"], tuple(st["removed"]), tuple(st["placed"]), st.get("zones"))
                if key != last_key:
                    job.W.apply(st)
                    last_key = key
                if si != last_seg and si >= 0:
                    sg = segs[si]
                    vd = verdict(sg)
                    extra = f" · 부딪힘 {hit_text(sg['bad'])}" if sg["bad"] else ""
                    print(f"  [{si + 1:>2}/{len(segs)}] {vd:<3} {sg['name']:<24}{sg['note']}{extra}")
                    kind_en = {"계획": "planned (random)", "규칙": "rule-based", "최적화": "optimized", "직선": "straight", "계획 실패": "PLAN FAILED",
                               "정지": "holding (bolts)"}.get(sg["kind"], "")
                    try:
                        v.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, f"{si + 1}/{len(segs)}",
                                     ("HIT " + hit_text(sg["bad"], EN)) if sg["bad"] else kind_en))
                    except Exception:
                        pass
                    last_seg = si
                plate = st["carry"] or (segs[si]["name"].split("→")[0] if si >= 0 else None)
                d.qpos[:] = 0
                d.qpos[qadr] = q
                draw_hits(v, m, d, mount, plate)
                v.sync()
                time.sleep(0.02 / speed)
            t_end = time.time() + 2.0
            while v.is_running() and time.time() < t_end:
                v.sync()
                time.sleep(0.05)


# ---------------------------------------------------------------- 실행
def run_case(version="v2", side="right", motion="task", plan=None, payload=None, cart_dx=0.0, cart_dy=0.0,
             seed=0, tag=None, quiet=False, write_logs=True):
    """한 조건으로 작업 경로를 만들고 결과(job, 지표 요약)를 돌려준다. sweep.py 가 여러 조건으로 부른다."""
    scene = ROOT / "scenes" / f"scene_{version}_{side}.xml"
    info = json.loads((ROOT / "scenes" / f"targets_{version}_{side}.json").read_text(encoding="utf-8"))
    tg = info["targets"]
    spec = info.get("path")
    if spec is None:
        raise SystemExit("targets json 에 경유점(path) 정보가 없습니다. 먼저 scripts/build_scene.py 를 다시 실행하세요.")
    m = mujoco.MjModel.from_xml_path(str(scene))
    d = mujoco.MjData(m)
    robots.detect(m)
    jid = [m.joint(n).id for n in robots.R.joints]
    qadr = np.array([m.jnt_qposadr[j] for j in jid])
    dadr = np.array([m.jnt_dofadr[j] for j in jid])
    ik = (qadr, dadr, m.jnt_range[jid, 0], m.jnt_range[jid, 1], m.site("tip").id)
    mount = m.body("robot_mount").id
    if cart_dx or cart_dy:                              # 카트(로봇 받침 포함) 위치 바꾸기
        m.body_pos[mount] += [cart_dx, cart_dy, 0]
        for g in range(m.ngeom):                        # 카트에 달린 것(다리·기둥·카메라·스캐너)도 함께 옮김
            if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith(("cart", "leg_", "sensor_mast", "rack_cam", "scanner", "lidar")):
                m.geom_pos[g] += [cart_dx, cart_dy, 0]
    metrics.PAYLOAD = payload
    metrics.KG_PER_CM = info.get("params", {}).get("plate_kg_per_cm")   # v3: 현장 정보(두께 1cm 당 약 4kg)
    plan_s = plan or spec.get("plan", "P1:D1,P2:D2,P3:D3,P4:D4,P5:D5,P6:D6")
    plan_l = [tuple(x.split(":")) for x in plan_s.split(",")]
    order = [p for p, _ in plan_l]
    assert order == REMOVE_ORDER[:len(order)], "판은 P1 부터 건너뛰지 않고 차례로 적어야 합니다 (예: P1:D5,P2:D6)"

    cond = f"카트 {cart_dx:+.2f},{cart_dy:+.2f}m · 판 무게 {'두께대로' if payload is None else f'{payload}kg'}"
    print(f"\n{scene.name}  작업: {plan_s}  움직임: {motion}  ({cond})")
    t0 = time.time()
    job = {"rule": RuleJob, "rrt": Job, "opt": OptJob, "task": TaskJob}[motion](m, d, tg, ik, mount, side, spec, seed)
    job.run(plan_l)
    sec = time.time() - t0
    print(f"계산 {sec:.0f}초, 충돌 검사 {job.ck.n_checks}회")

    if not quiet:
        print(f"\n{'결과':<4}{'구간':<26}{'방식':<7}{'칸':>5}{'못 닿음':>7}{'떨림':>5}{'최소 여유 mm':>12}{'겹침 mm':>9}  부딪힘 / 비고")
        for sg in job.segs:
            cl = "-" if sg["clear"] is None else f"{sg['clear']:.0f}"
            print(f"{verdict(sg):<4}{sg['name']:<26}{sg['kind']:<7}{sg['steps']:>5}{max(sg['miss'], 0):>7}{sg['jitter']:>5}"
                  f"{cl:>12}{sg['depth']:>9.1f}  {hit_text(sg['bad']) or ''} {sg['note']}")
    n_ok = sum(verdict(sg) == "OK" for sg in job.segs)
    print(f"구간 {len(job.segs)}개 중 OK {n_ok}개")

    if write_logs:
        (ROOT / "logs").mkdir(exist_ok=True)
        out = ROOT / "logs" / f"path_{version}_{side}.csv"
        with open(out, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["verdict", "segment", "method", "steps", "unreached_steps", "jitter", "min_clearance_mm",
                        "max_depth_mm", "contacts", "note"])
            for sg in job.segs:
                w.writerow([verdict(sg), sg["name"], sg["kind"], sg["steps"], max(sg["miss"], 0), sg["jitter"],
                            "" if sg["clear"] is None else f"{sg['clear']:.1f}", f"{sg['depth']:.1f}",
                            ";".join(sg["bad"]), sg["note"]])
        print(f"구간 표 저장: {out.relative_to(ROOT)}")

    summ = metrics.report(m, d, qadr, dadr, job, version, side, tag or motion, quiet=quiet, write=write_logs)
    summ.update(segments=len(job.segs), segments_ok=n_ok, seconds=sec,
                hits=sum(1 for sg in job.segs if sg["bad"]), fallbacks=sum("무작위" in sg["note"] for sg in job.segs))
    return dict(m=m, d=d, qadr=qadr, mount=mount, job=job, summary=summ)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--version", default="v2")
    ap.add_argument("--side", default="right", choices=["right", "left"])
    ap.add_argument("--plan", default=None, help="꺼낼 판:놓을 칸 (P1 부터 차례로). 없으면 버전 기본값. v5 는 칸 대신 x/y 도 됨 (P1:1.21/-0.83)")
    ap.add_argument("--motion", default="task", choices=["task", "opt", "rule", "rrt"],
                    help="task = 손끝 공간 최적화(기본), opt = 관절 공간 최적화, rule = 규칙 기반, rrt = 무작위 탐색 위주")
    ap.add_argument("--payload", type=float, default=None, help="판 무게를 모두 이 값(kg)으로 (없으면 두께대로)")
    ap.add_argument("--cart-dx", type=float, default=0.0, help="카트 위치 x 변경 m")
    ap.add_argument("--cart-dy", type=float, default=0.0, help="카트 위치 y 변경 m")
    ap.add_argument("--tag", default=None, help="지표 비교표에 남길 이름 (없으면 --motion 값)")
    ap.add_argument("--seed", type=int, default=0, help="난수 씨앗 (같으면 같은 경로)")
    ap.add_argument("--view", action="store_true", help="뷰어에서 경로 재생")
    ap.add_argument("--speed", type=float, default=1.0, help="재생 속도 배수")
    a = ap.parse_args()
    r = run_case(a.version, a.side, a.motion, a.plan, a.payload, a.cart_dx, a.cart_dy, a.seed, a.tag)
    if a.view:
        play(r["m"], r["d"], r["qadr"], r["mount"], r["job"], a.side, a.speed)


if __name__ == "__main__":
    main()
