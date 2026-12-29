"""예전 길 찾기 방식. 지금 방식(motion.py)이 실패했을 때와, --motion rrt/rule/opt 로 비교할 때 쓴다.

  Job        무작위 탐색(RRT) 위주. 순서까지 스스로 돈다
  RuleMove   규칙 기반 이동 / OptMove 관절 공간 최적화
"""
import time

import mujoco
import numpy as np

import build_scene as bs
import optimizer
import planner
import robots
from check_reach import POS_OK_MM, ROT_OK_DEG, solve_ik, unwrap
from collision import MARGIN_FINE, MARGIN_FREE
from common import STEP, Base, branch, ik_candidates, slerp, snap

SLOT_GAP = 0.01      # 내려놓을 때 판 밑면과 바닥 사이 m
SEAT = 0.006         # 거치대: 판 밑면이 받침 위 6mm 인 곳에서 이만큼 더 내려 받침에 얹음 m
BACK = 0.035         # 거치대: 판을 놓은 뒤 집게를 앞(+x)으로 물려 밑면 턱을 판 밑에서 빼는 거리 m (12-23)
ESCAPE = 0.30        # 빈 공간 이동의 출발·도착 근처(관절 0.3rad 안)는 5mm 여유로 검사 (좁은 곳에서 빠져나오기)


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


class Job(Base):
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

    def place_tip_z(self, th):
        sp = self.spec
        if sp["place"] == "floor":
            return th + SLOT_GAP
        if sp["place"] == "rack":
            return sp.get("rack_h", 0.0) + 0.006 + sp["plate_h"] / 2
        return sp["stand_h"] + th + 0.005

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


class RuleMove(Job):
    """규칙 기반 움직임 (기본).
    1) 팔 모양 고정: 대기 자세의 팔 모양을 정하고, 이후 모든 구간을 앞 자세에서 이어서 푼다.
       한 칸에 관절이 크게 튀면(팔 모양이 바뀌려 하면) 그 길은 버린다.
    2) 손끝 직선 + 가감속: 모든 관절이 같이 출발해 같이 멈춘다.
    3) 빈 공간 이동은 정해진 패턴 순서로 시도: 곧장 → (옆으로 → 앞으로) → (앞으로 → 옆으로).
       같은 입력이면 항상 같은 길. 셋 다 안 될 때만 무작위 탐색(RRT).
    4) 판 사이에는 대기 자세로 돌아가지 않고 다음 판으로 바로 간다 (마지막에만 대기 자세로)."""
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


# 최적화 점수의 무게 (결과를 보고 조정)
W_HIT = 100.0      # 겹침 (한 번이라도 겹치면 큰 벌점 + 깊이)
W_CLEAR = 5.0      # 여유 부족 (여유 기준보다 가까운 만큼)
W_TAU = 0.5        # 관절 토크 (관절 힘 한계 대비 비율의 제곱 합)
W_TILT = 50.0      # 판을 든 동안 기둥 기울기 (허용 3° 를 넘는 만큼, rad)
W_SMOOTH = 5.0     # 매끄러움·이동량 (관절 속도·가속도 제곱 합)
TILT_OK = np.radians(3.0)


class OptMove(RuleMove):
    """최적화 움직임: 빈 공간 이동(판을 든 채 칸 위로, 칸 → 다음 판, 대기로)을 점수로 최적화한다.
    정밀 구간(잡기, 빼내기, 내려놓기)은 RuleMove 과 같은 손끝 직선.
    1) 도착 자세의 관절 해를 여러 개 구해 정적 점수(토크·여유)가 좋은 2개를 후보로
    2) 후보마다 처음 경로 = 관절 보간 직선, (그 직선이 겹치면) RRT-Connect 경로
    3) 처음 경로마다 STOMP 최적화 → 촘촘히 다시 검사해 겹침 없는 것 중 점수가 가장 낮은 경로
    4) 모두 실패하면 RuleMove 방식(패턴 → 무작위 탐색)으로"""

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
