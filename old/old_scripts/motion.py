"""빈 공간에서 옮겨 가는 길 찾기 (지금 방식: 손끝 공간 최적화). 예전 방식은 motion_old.py."""
import time

import mujoco
import numpy as np

import optimizer
from check_reach import POS_OK_MM, ROT_OK_DEG, hit_text, solve_ik, unwrap
from collision import MARGIN_FINE, MARGIN_FREE
from common import STEP, quat_of
from motion_old import W_CLEAR, W_HIT, OptMove

W_TRAVEL = 2.0     # 손끝 공간 최적화: 관절 이동량 (rad 합)
W_WORK = 0.05      # 손끝 공간 최적화: 관절이 한 일 (토크 × 돈 각도, J 당). 올렸다 내리는 동작에 비용이 붙음
W_TAU_HOLD = 0.2   # 손끝 공간 최적화: 판을 들고 있을 때만, 관절 토크(한계 대비)의 제곱 (무거운 짐을 멀리 오래 들지 않게)
W_SMOOTH_T = 50.0  # 손끝 공간 최적화: 손끝 경로 매끄러움
SUB = 2            # 최적화 중 점 사이를 몇 칸으로 나눠 이어 풀지 (검사와 기준을 맞추려고)
JUMP_F = 0.25      # 한 칸(약 1~5cm)에 관절이 이보다 많이 돌면 팔 모양이 바뀐 것으로 봄 (rad). 최적화·검사 공통


def rz(a):
    c, s_ = np.cos(a), np.sin(a)
    return np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])


class TaskMove(OptMove):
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
        if holding and "elbow_nm" in self.spec:            # 든 무게로는 버틸 수 없는 자세 (팔을 너무 멀리 뻗음)
            lift, elbow, wrist = np.abs(tau[1:4])
            if lift > self.spec["lift_nm"] or elbow > self.spec["elbow_nm"] or wrist > self.spec["wrist_nm"]:
                c += W_HIT
                why = why or "힘 제한 넘음"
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
