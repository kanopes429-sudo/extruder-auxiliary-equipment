"""움직이는 빠르기 정하기: 가속하는 힘까지 넣어 관절 힘과 속도를 재고, 제한을 넘는 구간만 늦춘다. 길은 바꾸지 않는다.

  힘   = 중력을 버티는 힘 + 움직이며 더해지는 힘 (관절 각도의 변화에서 계산. 1칸 = 0.02초)
  제한 = 어깨 들기·팔꿈치·손목 꺾기 힘(targets json), 관절 최고 속도(robots.py)
경로를 잘게 나눠 풀며 생긴 떨림은 0.05초 폭으로 걸러서 잰다. 급정지와 감속기 마찰은 넣지 않는다.
"""
import mujoco
import numpy as np

import robots
from common import snap
from steps import CACHE, code_text, digest, save

DT = 0.02            # 1칸의 시간 s
WIDTH = 0.05         # 떨림을 거르는 폭 s
STEP_UP = 1.01       # 넘으면 이만큼씩 늦춰 본다 (필요 이상으로 늦추지 않게 1%씩)
SPEED_CAP = 0.5      # 관절 최고 속도 가운데 쓰는 비율 (안전 개념: 최고 50%)
# 천천히 해야 하는 구간의 가장 짧은 시간 s (임시값): 당기는 힘과 모서리가 닿은 것을 재며 멈출 수 있게
MIN_SEC = {"잡기": 1.5, "15mm 빼냄": 0.5, "앞으로 빼냄": 1.5, "모서리 대기": 1.0}
SLOWEST = 40.0       # 이보다 늦춰야 하면 포기 (멈춰 있어도 넘는 자세)


def resample(q, slow):
    """구간을 slow 배 느리게 다시 나눈다. 반환: 새 자세들, 원래 몇 번째 칸인지"""
    n = max(2, int(np.ceil((len(q) - 1) * slow)) + 1)
    t = np.linspace(0, len(q) - 1, n)
    return np.stack([np.interp(t, np.arange(len(q)), q[:, j]) for j in range(q.shape[1])], 1), t


def smooth(q):
    """떨림 거르기. 구간의 앞뒤는 멈춰 있는 것으로 본다"""
    r = int(4 * WIDTH / DT)
    k = np.exp(-0.5 * (np.arange(-r, r + 1) * DT / WIDTH) ** 2)
    p = np.vstack([np.repeat(q[:1], 2 * r, 0), q, np.repeat(q[-1:], 2 * r, 0)])
    return np.stack([np.convolve(p[:, j], k / k.sum(), "valid") for j in range(q.shape[1])], 1)


def measure(job, q):
    """구간 하나의 최대 관절 힘 N·m, 멈춰 있을 때의 힘 N·m, 속도 rad/s, 손끝 가속도 m/s²"""
    m, d, qadr, dadr, sid = job.m, job.d, job.ik[0], job.ik[1], job.ik[4]
    s = smooth(q)
    v = np.gradient(s, DT, axis=0)
    a = np.gradient(v, DT, axis=0)
    force, still, tip = np.zeros_like(s), np.zeros_like(s), np.zeros((len(s), 3))
    acc, extra = np.zeros(m.nv), np.zeros(m.nv)
    for i in range(len(s)):
        d.qpos[:], d.qvel[:] = 0, 0
        d.qpos[qadr] = s[i]
        mujoco.mj_forward(m, d)
        still[i], tip[i] = d.qfrc_bias[dadr], d.site_xpos[sid]
        d.qvel[dadr] = v[i]
        mujoco.mj_forward(m, d)
        acc[dadr] = a[i]
        mujoco.mj_mulM(m, d, extra, acc)
        force[i] = d.qfrc_bias[dadr] + extra[dadr]
    d.qvel[:] = 0
    pull = np.linalg.norm(np.gradient(np.gradient(tip, DT, axis=0), DT, axis=0), axis=1)
    return dict(force=np.abs(force).max(0), still=np.abs(still).max(0), speed=np.abs(v).max(0), tip=float(pull.max()))


def over(job, r):
    sp = job.spec
    f = r["force"]
    return (f[1] > sp["lift_nm"] or f[2] > sp["elbow_nm"] or f[3] > sp["wrist_nm"]
            or bool((np.degrees(r["speed"]) > SPEED_CAP * robots.R.speed_deg).any()))


def slow_down(job):
    """제한을 넘는 구간만 늦추고 job.frames 를 새 빠르기로 바꾼다. 구간별 결과를 job.timing 에 둔다"""
    groups, frames = [], job.frames
    for i, f in enumerate(frames):
        if groups and groups[-1][0] == f[2]:
            groups[-1][1].append(i)
        else:
            groups.append((f[2], [i]))
    key = digest([code_text("timing.py"), code_text("robots.py")], job.scene_key, [job.spec[k] for k in ("lift_nm", "elbow_nm", "wrist_nm")],
                 [f[0] for f in frames], [g[0] for g in groups])
    store = CACHE / f"timing_{key}.pkl"
    if store.exists() and not job.fresh:
        import pickle
        job.timing = pickle.loads(store.read_bytes())
    else:
        job.timing = []
        for si, idx in groups:
            if si < 0:
                continue
            q = np.array([frames[max(idx[0] - 1, 0)][0]] + [frames[i][0] for i in idx])
            job.W.apply(frames[idx[0]][1])
            slow, first = 1.0, measure(job, q)
            last, new = first, q
            least = next((s for k, s in MIN_SEC.items() if job.segs[si]["name"].endswith(" " + k)), 0.0)
            if (len(q) - 1) * DT < least:                    # 너무 빠른 구간은 먼저 정한 시간까지 늦춘다
                slow = least / ((len(q) - 1) * DT)
                new, _ = resample(q, slow)
                last = measure(job, new)
            stuck = over(job, dict(first, force=first["still"], speed=first["speed"] * 0))      # 멈춰 있어도 넘으면 늦춰도 소용없다
            while not stuck and over(job, last) and slow < SLOWEST:
                slow *= STEP_UP
                new, _ = resample(q, slow)
                last = measure(job, new)
            job.timing.append(dict(seg=si, name=job.segs[si]["name"], carry=frames[idx[0]][1]["carry"], slow=slow, first=first, last=last,
                                   sec=(len(q) - 1) * DT, new_sec=(len(new) - 1) * DT, ok=not over(job, last)))
        job.W.apply(dict(removed=[], carry=None, placed={}))
        save(store, job.timing)
    by = {t["seg"]: t for t in job.timing}
    out = []
    for si, idx in groups:
        t = by.get(si)
        if t is None or t["slow"] == 1.0:
            out += [frames[i] for i in idx]
            if t and not t["ok"]:
                job.segs[si]["bad"] = sorted(set(job.segs[si]["bad"]) | {"멈춰 있어도 힘 제한을 넘음"})
            continue
        q = np.array([frames[max(idx[0] - 1, 0)][0]] + [frames[i][0] for i in idx])
        new, at = resample(q, t["slow"])
        out += [(x, snap(frames[idx[max(int(np.floor(w + 1e-9)) - 1, 0)]][1]), si) for x, w in zip(new[1:], at[1:])]
        sg = job.segs[si]
        sg["steps"] = len(new) - 1
        sg["note"] = (sg["note"] + " · " if sg["note"] else "") + f"{t['slow']:.2f}배 늦춤 (힘·속도 제한, 천천히 할 구간)"
        if not t["ok"]:
            sg["bad"] = sorted(set(sg["bad"]) | {"늦춰도 힘 제한을 넘음"})
    job.frames = out
