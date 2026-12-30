"""닿는지 확인: 목표마다 역기구학을 풀어 모자란 거리를 mm 로 출력한다.

    uv run python scripts/check_reach.py --version v1 --side right          # 표 + 그림
    uv run python scripts/check_reach.py --version v1 --side right --view   # 뷰어에서 자세를 차례로 보기
    uv run python scripts/check_reach.py --version v1 --side right --view --only D   # 바닥 칸만 보기
    uv run python scripts/check_reach.py --version v1 --side right --contacts        # 접촉 쌍 전체 출력 (진단)

입력: scenes/scene_<버전>_<통로>.xml, scenes/targets_<버전>_<통로>.json (scripts/build_scene.py 가 만듦)
출력: logs/reach_<버전>_<통로>.csv, docs/img/reach_<버전>_<통로>.png
"""
import argparse
import csv
import json
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

import robots

ROOT = Path(__file__).resolve().parents[1]
# 관절 이름·대기 자세는 로봇마다 다르다 → robots.R.joints, robots.R.home (장면을 읽은 뒤 robots.detect(m))
POS_OK_MM, ROT_OK_DEG = 1.0, 1.0      # 닿음 판정 기준
W_ROT = 0.3                           # 자세 오차 가중치 (rad → m 눈금 맞추기)


def solve_ik(m, d, qadr, dadr, lo, hi, sid, tpos, tquat, q0, iters=500, lam=0.05):
    q = q0.copy()
    jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    cq, er_l = np.zeros(4), np.zeros(3)
    for _ in range(iters):
        d.qpos[qadr] = q
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        ep = tpos - d.site_xpos[sid]
        mujoco.mju_mat2Quat(cq, d.site_xmat[sid])
        mujoco.mju_subQuat(er_l, tquat, cq)          # 현재 자세 기준 회전 차이
        er = d.site_xmat[sid].reshape(3, 3) @ er_l
        if np.linalg.norm(ep) < 1e-4 and np.linalg.norm(er_l) < 1e-3:
            break
        mujoco.mj_jacSite(m, d, jp, jr, sid)
        J = np.vstack([jp[:, dadr], W_ROT * jr[:, dadr]])
        e = np.concatenate([ep, W_ROT * er])
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
        n = np.linalg.norm(dq)
        if n > 0.2:
            dq *= 0.2 / n
        q = np.clip(q + dq, lo, hi)
    d.qpos[qadr] = q
    mujoco.mj_kinematics(m, d)
    mujoco.mju_mat2Quat(cq, d.site_xmat[sid])
    mujoco.mju_subQuat(er_l, tquat, cq)
    return q, np.linalg.norm(tpos - d.site_xpos[sid]) * 1000, np.degrees(np.linalg.norm(er_l))


REMOVE_ORDER = ["P1", "P2", "P3", "P4", "P5", "P6"]   # 앞쪽 판부터 꺼낸다


class Plates:
    """목표마다 판 상태를 맞춘다.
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
        # held 블록의 축: v1 집게는 y = 판 높이, v2 집게는 y = 판 폭 (처음 크기로 알아낸다)
        hs = m.geom_size[self.held]
        self.held_y_is_height = hs[1] < hs[2]
        self.carry = None
        self.zone_on = None

    @staticmethod
    def plan(name):
        """목표 이름 → (대상 판, 들고 있는지). 바닥 칸은 P1 을 들고 간다고 본다."""
        tag, rest = name.split()[0], name.split()[1:]
        if tag.startswith("D"):
            return "P1", True
        return rest[0], not tag.startswith("A")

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
        m.geom_size[h] = [th, hz, hy] if self.held_y_is_height else [th, hy, hz]
        m.geom_pos[h, 0] = th + 0.0005
        self._show(h, True, self.rgba0[n])
        self.carry = n

    def held_to_plate(self, Rh):
        """held 블록의 자세 행렬 → 원래 판 블록(x=두께, y=폭, z=높이)의 자세 행렬"""
        if self.held_y_is_height:
            return np.column_stack([Rh[:, 0], Rh[:, 2], -Rh[:, 1]])
        return Rh.copy()

    def set_zones(self, n):
        """판 n 의 볼트 공간·작업자 영역을 켠다 (n=None 이면 모두 끔). 켠 것은 화면에 옅게 보인다."""
        m = self.m
        for p, gs in self.zones.items():
            for g in gs:
                on = (p == n)
                m.geom_contype[g] = m.geom_conaffinity[g] = 1 if on else 0
                m.geom_rgba[g, 3] = 0.25 if on else 0
        self.zone_on = n

    def reset(self):
        for n, g in self.ids.items():
            self.m.geom_rgba[g] = self.rgba0[n]
            self.m.geom_contype[g], self.m.geom_conaffinity[g] = self.ct0[n]
        for g, c in self.extra_rgba.items():
            self.m.geom_rgba[g] = c
        self._show(self.held, False)
        self.set_zones(None)
        self.carry = None

    def set(self, name):
        self.reset()
        plate, carry = self.plan(name)
        for n in REMOVE_ORDER[:REMOVE_ORDER.index(plate)]:      # 이미 꺼낸 판
            self.hide_plate(n)
        if carry:
            self.hide_plate(plate)
            self.carry_plate(plate)
        return plate


def unwrap(q, ref, lo, hi):
    """같은 자세를 뜻하는 각도(±2π) 중 ref 에 가장 가까운 것을 고른다."""
    q = q.copy()
    for i in range(len(q)):
        k = np.round((ref[i] - q[i]) / (2 * np.pi))
        if lo[i] <= q[i] + 2 * np.pi * k <= hi[i]:
            q[i] += 2 * np.pi * k
    return q


def scan(m, d, mount_id, plate=None):
    """지금 자세의 접촉을 모두 훑어 분류한다.
    반환: [dict(pair, depth_mm, kind, pos, a, b)]
      kind = 부딪힘(로봇·판 ↔ 주변) / 로봇끼리(팔이 자기 몸이나 집게와 겹침) / 잡는 판(정상) / 받침-카트(정상)
      a, b = 결과 표에 쓰는 짧은 이름 (로봇 쪽이 a)"""
    mujoco.mj_forward(m, d)
    out = []
    for k in range(d.ncon):
        c = d.contact[k]
        g = tuple(int(x) for x in c.geom) if hasattr(c, "geom") else (int(c.geom1), int(c.geom2))
        rob = [m.body_rootid[m.geom_bodyid[x]] == mount_id for x in g]
        if not rob[0] and not rob[1]:
            continue                                   # 주변끼리 (고정물끼리는 원래 검사 안 됨)
        if not rob[0]:
            g, rob = (g[1], g[0]), [True, rob[0]]
        def short(x):
            gn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, x) or ""
            if gn == "held":
                return "held_plate"
            if gn.startswith("zone_worker"):
                return "zone_worker"
            if gn.startswith("zone_"):
                return "zone_bolt"
            if m.geom_bodyid[x] == 0:
                return gn
            return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[x]) or "?"
        def full(x):
            gn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, x)
            bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[x]) or "?"
            return gn if (gn and m.geom_bodyid[x] == 0) else f"{bn}/{gn or '#' + str(x)}"
        a, b = short(g[0]), short(g[1])
        if rob[1]:
            kind = "로봇끼리"
        elif b == "zone_worker":
            kind = "작업자 영역"
        elif b == "zone_bolt":
            kind = "볼트 공간"
        elif b == plate and a in ("gripper", "hook_near", "hook_far"):
            kind = "잡는 판"
        elif b == "cart" and a in robots.BASE_BODIES:
            kind = "받침-카트"
        else:
            kind = "부딪힘"
        out.append(dict(pair=" ↔ ".join(sorted([full(g[0]), full(g[1])])), depth_mm=max(0.0, -float(c.dist)) * 1000,
                        dist_mm=float(c.dist) * 1000,
                        kind=kind, pos=np.array(c.pos), a=a, b=b))
    return out


PROBLEM = ("부딪힘", "로봇끼리", "볼트 공간", "작업자 영역")


def hit_score(m, d, qadr, q, mount_id, plate):
    """자세 q 의 겹침 점수: (문제 접촉 수, 가장 깊은 깊이 mm). (0, 0) 이면 겹침 없음."""
    d.qpos[:] = 0
    d.qpos[qadr] = q
    hs = [c for c in scan(m, d, mount_id, plate) if c["kind"] in PROBLEM]
    return len(hs), max((c["depth_mm"] for c in hs), default=0.0)


def make_seeds(lo, hi, n=40, seed=0):
    rng = np.random.default_rng(seed)
    home = robots.R.home
    return [home] + [np.clip(home + rng.normal(0, 1.2, len(home)), lo, hi) for _ in range(n - 1)]


def pick_solution(m, d, ik, tpos, tquat, q_prev, seeds, mount_id, plate):
    """여러 시작 자세로 풀어 닿는 해를 모으고 고른다.
    1) 겹치지 않는 해가 있으면 그중 q_prev 에서 관절이 가장 덜 움직이는 해
    2) 없으면 가장 덜 겹치는 해 (문제 접촉 수 → 깊이 순)
    3) 닿는 해가 없으면 위치·자세 오차가 가장 작은 해
    ik = (qadr, dadr, lo, hi, sid). 반환: q, 위치 오차 mm, 자세 오차 °, 겹침 없는 해가 있었는지, 닿는 해 개수"""
    qadr, dadr, lo, hi, sid = ik
    sols, best_fail = [], None
    for q0 in [q_prev] + list(seeds):
        q, pe, re_ = solve_ik(m, d, qadr, dadr, lo, hi, sid, tpos, tquat, q0)
        q = unwrap(q, q_prev, lo, hi)
        if pe < POS_OK_MM and re_ < ROT_OK_DEG:
            if any(np.abs(q - x[0]).max() < 0.05 for x in sols):
                continue                                 # 이미 찾은 해와 같은 자세
            sols.append((q, pe, re_, hit_score(m, d, qadr, q, mount_id, plate)))
        elif best_fail is None or pe + re_ < best_fail[1] + best_fail[2]:
            best_fail = (q, pe, re_)
    if not sols:
        q, pe, re_ = best_fail
        return q, pe, re_, False, 0
    free = [x for x in sols if x[3][0] == 0]
    if free:
        q, pe, re_, _ = min(free, key=lambda x: np.abs(x[0] - q_prev).max())
    else:
        q, pe, re_, _ = min(sols, key=lambda x: x[3])
    return q, pe, re_, bool(free), len(sols)


def contact_dump(m, d, mount_id, plate=None):
    """진단용: 접촉 쌍을 빠짐없이 (같은 쌍은 가장 깊은 것 하나). [(쌍, 깊이 mm, 분류)]"""
    best = {}
    for c in scan(m, d, mount_id, plate):
        if c["pair"] not in best or c["depth_mm"] > best[c["pair"]][0]:
            best[c["pair"]] = (c["depth_mm"], c["kind"])
    return sorted(((k, v[0], v[1]) for k, v in best.items()), key=lambda x: (x[2], -x[1]))


def contacts(m, d, mount_id, plate=None):
    """결과 표에 쓸 문제 접촉: 부딪힘 + 로봇끼리. 잡는 판·받침-카트는 정상이라 뺀다."""
    return sorted({f"{c['a']}-{c['b']}" for c in scan(m, d, mount_id, plate)
                   if c["kind"] in PROBLEM and c["dist_mm"] <= 0.5})


# 그림·뷰어에 쓰는 짧은 이름
KO = {"held_plate": "들고 있는 판", "zone_bolt": "볼트 공간", "zone_worker": "작업자 영역", "stand": "받침대", "base": "받침", "shoulder_link": "어깨", "upper_arm_link": "위팔", "forearm_link": "아래팔", "wrist_1_link": "손목1", "wrist_2_link": "손목2",
      "wrist_3_link": "손목3", "base_link": "받침", "link_1": "어깨", "link_2": "위팔", "link_3": "아래팔", "link_4": "손목", "link_5": "손목", "link_6": "플랜지", "gripper": "집게", "hook_near": "갈고리", "hook_far": "갈고리",
      "cart": "카트", "floor": "바닥", "downstream": "냉각수조", "die": "금형", "extruder": "압출기",
      "neighbor_A": "이웃 라인", "neighbor_B": "이웃 라인"}
EN = {"held_plate": "held plate", "zone_bolt": "bolt zone", "zone_worker": "worker zone", "downstream": "cooling tank", "upper_arm_link": "upper arm", "gripper": "gripper", "forearm_link": "forearm", "link_2": "upper arm", "link_3": "forearm", "link_4": "wrist", "link_5": "wrist", "hook_near": "hook", "hook_far": "hook",
      "neighbor_A": "neighbor", "neighbor_B": "neighbor"}
GREEN, ORANGE, RED = "#2e9e44", "#e8820c", "#d62728"


def hit_text(hit, table=KO):
    """['forearm_link-cart', ...] → '아래팔-카트, ...' (같은 것은 한 번만)"""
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


def status(r):
    if not r["ok"]:
        return "못 닿음", RED
    return ("닿지만 부딪힘", ORANGE) if r["hit"] else ("닿음", GREEN)


def plot(m, d, res, tg, mount_xy, out, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    from matplotlib import font_manager
    for name in ("Malgun Gothic", "NanumGothic", "Noto Sans CJK KR", "AppleGothic"):
        if any(name in f.name for f in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = name
            break
    plt.rcParams["axes.unicode_minus"] = False
    mujoco.mj_forward(m, d)
    # 옆 그림은 로봇 작업 띠만: 이웃 라인·작업자는 앞을 가려서 뺀다
    skip_side = ("neighbor_A", "neighbor_B", "worker")
    label_name = {"extruder": "압출기", "die": "금형", "downstream": "냉각수조", "cart": "카트", "stand": "받침대",
                  "zone": "내려놓기 구역", "neighbor_A": "이웃 라인", "neighbor_B": "이웃 라인", "worker": "작업자"}

    fig = plt.figure(figsize=(17, 10))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.25, 1], width_ratios=[1, 1])
    ax_top, ax_side, ax_tab = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, :])
    views = [(ax_top, 0, 1, "위에서 본 그림 (x-y)", (-0.45, 1.75), (-1.45, 0.55)),
             (ax_side, 0, 2, "옆에서 본 그림 (x-z) · 이웃 라인은 생략", (-0.45, 1.75), (-0.05, 2.0))]
    for ax, i, j, lab, xl, yl in views:
        for g in range(m.ngeom):
            if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_BOX or m.body_rootid[m.geom_bodyid[g]] != 0:
                continue
            gname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
            if j == 2 and gname in skip_side:
                continue
            if gname.startswith("zone_") or gname.endswith("_hole"):   # 투명 영역·표시용은 그리지 않음
                continue
            c, h = d.geom_xpos[g], m.geom_size[g]
            al = 0.35 if (j == 2 and gname == "downstream") else 0.85   # 옆 그림에서 하류 설비는 뒤쪽이라 옅게
            ax.add_patch(Rectangle((c[i] - h[i], c[j] - h[j]), 2 * h[i], 2 * h[j],
                                   fc=m.geom_rgba[g][:3], ec="0.45", lw=0.6, alpha=al, zorder=1))
            if gname not in label_name or (j == 2 and gname == "zone") or (j == 1 and gname == "worker"):
                continue
            x0, x1 = max(c[i] - h[i], xl[0]), min(c[i] + h[i], xl[1])
            y0, y1 = max(c[j] - h[j], yl[0]), min(c[j] + h[j], yl[1])
            if x0 >= x1 or y0 >= y1:          # 그림 밖 물체는 이름도 생략
                continue
            txt = label_name[gname] + (" (뒤쪽)" if j == 2 and gname == "downstream" else "")
            if gname in ("downstream",):      # 오른쪽 위 구석
                ax.text(x1 - 0.03, y1 - 0.03, txt, fontsize=9, color="0.3", ha="right", va="top", zorder=2, clip_on=True)
            else:                             # 왼쪽 아래 구석
                ax.text(x0 + 0.03, y0 + 0.03, txt, fontsize=9, color="0.3", ha="left", va="bottom", zorder=2, clip_on=True)
        ax.plot(mount_xy[i], mount_xy[j], "s", color="#1b5e20", ms=11, zorder=4)
        ax.annotate("로봇 받침", (mount_xy[i], mount_xy[j]), textcoords="offset points", xytext=(9, 4),
                    fontsize=9, color="#1b5e20", zorder=4)

        # 그림 위에서 4cm 안에 겹치는 점은 이름을 하나로 묶는다 (A1·B1, D1·D5 등)
        groups = []
        for k, t in enumerate(tg):
            p = np.array([t["pos"][i], t["pos"][j]])
            for gp in groups:
                if np.linalg.norm(gp["p"] - p) < 0.04:
                    gp["k"].append(k)
                    break
            else:
                groups.append(dict(p=p, k=[k]))
        groups.sort(key=lambda gp: (round(gp["p"][1], 2), gp["p"][0]))
        prev = None
        for gp in groups:
            rs = [res[k] for k in gp["k"]]
            worst = max(rs, key=lambda r: (not r["ok"], bool(r["hit"])))
            _, col = status(worst)
            mk = "X" if not worst["ok"] else "o"
            ax.plot(*gp["p"], mk, color=col, ms=11, mec="white", mew=1.2, zorder=5)
            name = "·".join(tg[k]["name"].split()[0] for k in gp["k"])
            # 옆 점과 가까우면 이름을 왼쪽/오른쪽으로 나눠 단다
            near = prev is not None and abs(prev[1] - gp["p"][1]) < 0.05 and abs(prev[0] - gp["p"][0]) < 0.3
            xy, ha = ((8, 8), "left") if near else (((-8, 8), "right") if any(
                abs(o["p"][1] - gp["p"][1]) < 0.05 and 0 < o["p"][0] - gp["p"][0] < 0.3 for o in groups) else ((0, 10), "center"))
            ax.annotate(name, gp["p"], textcoords="offset points", xytext=xy, ha=ha,
                        fontsize=9, fontweight="bold", color=col, zorder=6,
                        bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.85))
            prev = gp["p"]
        ax.set_aspect("equal"); ax.grid(True, color="0.92", zorder=0); ax.set_title(lab, fontsize=12)
        ax.set_xlim(*xl); ax.set_ylim(*yl)
        ax.set_xlabel("x (m) · 압출 방향 →"); ax.set_ylabel("y (m)" if j == 1 else "z (높이, m)")
    for lab, mk, col in (("닿음", "o", GREEN), ("닿지만 부딪힘", "o", ORANGE), ("못 닿음", "X", RED)):
        ax_top.plot([], [], mk, color=col, ms=10, label=lab)
    ax_top.legend(loc="lower right", fontsize=9, framealpha=0.95)

    # 아래: 결과 표
    ax_tab.axis("off")
    rows, colors = [], []
    for r in res:
        st, col = status(r)
        rows.append([r["name"], r["func"], st, "-" if r["ok"] else f"{r['pos_mm']:.0f} mm",
                     "-" if r["ok"] else f"{r['rot_deg']:.0f}°", r.get("free", "-"), hit_text(r["hit"]) or "-"])
        colors.append(col)
    tb = ax_tab.table(cellText=rows, colLabels=["목표", "기능", "결과", "모자란 거리", "자세 차이", "겹침 없는 자세", "부딪힘"],
                      colWidths=[0.16, 0.06, 0.10, 0.08, 0.07, 0.09, 0.28], loc="center", cellLoc="center")
    tb.auto_set_font_size(False); tb.set_fontsize(9.5); tb.scale(1, 1.25)
    for (rr, cc), cell in tb.get_celld().items():
        cell.set_edgecolor("0.8")
        if rr == 0:
            cell.set_facecolor("0.9"); cell.set_text_props(fontweight="bold")
        elif cc == 2:
            cell.set_text_props(color=colors[rr - 1], fontweight="bold")
    fig.suptitle(title, fontsize=14)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(f"그림 저장: {out.relative_to(ROOT)}")


def draw_hits(v, m, d, mount, plate):
    """문제 접촉(부딪힘·로봇끼리)이 난 곳에 빨간 공을 그린다. 정상 접촉(잡는 판 등)은 그리지 않는다."""
    # 여유 거리(margin)를 켠 경우 아직 안 닿은 접촉도 들어오므로, 실제로 닿거나 파고든 것만 그린다
    hits = [c for c in scan(m, d, mount, plate) if c["kind"] in PROBLEM and c["dist_mm"] <= 0.5]
    with v.lock():
        scn = v.user_scn
        scn.ngeom = 0
        for c in hits[: scn.maxgeom]:
            mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                                np.array([0.025, 0, 0]), c["pos"], np.eye(3).flatten(),
                                np.array([1, 0, 0, 0.9], dtype=np.float32))
            scn.ngeom += 1


def view(m, d, qadr, mount, plates, res, idx, hold, side):
    """뷰어: 자세 사이를 부드럽게 옮기며 보여 준다. 마우스로 시점을 돌릴 수 있다.
    금형 쪽(A·B·C)과 바닥(D) 사이를 오갈 때는 처음 자세(HOME)를 거친다."""
    s = -1 if side == "right" else 1
    # 앞을 가리는 물체는 반투명으로 (화면에서만, 계산에는 영향 없음)
    for n, a in (("neighbor_A", 0.12), ("neighbor_B", 0.12), ("downstream", 0.35), ("worker", 0.3)):
        m.geom_rgba[m.geom(n).id, 3] = a
    for k in range(m.nsite):           # 목표 점은 일단 모두 회색으로
        if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_SITE, k) or "").startswith("T"):
            m.site_rgba[k] = [0.6, 0.6, 0.6, 0.6]
    sites = [m.site(f"T{k}").id for k in idx]
    base_size = m.site_size[sites[0]].copy()

    def mark(cur):
        for k, sid in enumerate(sites):
            if k == cur:
                _, col = status(res[k])
                m.site_rgba[sid] = [int(col[1:3], 16) / 255, int(col[3:5], 16) / 255, int(col[5:7], 16) / 255, 1]
                m.site_size[sid] = base_size * 2.5
            else:
                m.site_rgba[sid] = [0.6, 0.6, 0.6, 0.6]
                m.site_size[sid] = base_size

    print("\n뷰어: 자세를 차례로 보여 줍니다. 마우스 왼쪽 끌기 = 회전, 오른쪽 끌기 = 이동, 휠 = 확대. 창을 닫으면 끝납니다.")
    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        v.cam.lookat[:] = [0.55, s * 0.45, 0.75]
        v.cam.distance = 3.6
        v.cam.azimuth = -120 * s           # 통로 쪽 뒤에서 금형 쪽을 비스듬히
        v.cam.elevation = -28
        v.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = False  # 기본 노란 원은 끄고 문제 접촉만 빨간 점으로
        q_prev = robots.R.home.copy()
        while v.is_running():
            for k, r in enumerate(res):
                if not v.is_running():
                    break
                mark(k)
                st, _ = status(r)
                msg = st if r["ok"] else f"{st} {r['pos_mm']:.0f}mm"
                if r["hit"]:
                    msg += f" · 부딪힘: {hit_text(r['hit'])}"
                print(f"  [{k + 1:>2}/{len(res)}] {r['name']:<16} {msg}")
                en = "OK" if r["ok"] else f"NOT REACHED {r['pos_mm']:.0f} mm"
                if r["hit"]:
                    en += " | HIT: " + hit_text(r["hit"], EN)
                try:   # 화면 왼쪽 위 글자 (MuJoCo 글꼴은 한글이 안 나와서 영문)
                    v.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                 f"{k + 1}/{len(res)}  {r['name'].split()[0]}", en))
                except Exception:
                    pass
                plates.set(r["name"])
                group = r["name"][0] == "D"
                path = [robots.R.home, r["q"]] if (k == 0 or group != (res[k - 1]["name"][0] == "D")) else [r["q"]]
                for q_to in path:
                    dq = np.abs(q_to - q_prev).max()
                    steps = int(np.clip(dq / 0.03, 25, 150))     # 많이 움직일수록 천천히
                    for n in range(1, steps + 1):
                        if not v.is_running():
                            break
                        w = 0.5 - 0.5 * np.cos(np.pi * n / steps)
                        d.qpos[:] = 0
                        d.qpos[qadr] = (1 - w) * q_prev + w * q_to
                        draw_hits(v, m, d, mount, plates.carry or Plates.plan(r["name"])[0])
                        v.sync()
                        time.sleep(0.02)
                    q_prev = q_to.copy()
                q_prev = r["q"].copy()
                t_end = time.time() + hold
                while v.is_running() and time.time() < t_end:
                    v.sync()
                    time.sleep(0.03)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--version", default="v1")
    ap.add_argument("--side", default="right", choices=["right", "left"])
    ap.add_argument("--view", action="store_true", help="뷰어에서 목표 자세를 차례로 보여 준다")
    ap.add_argument("--hold", type=float, default=2.5, help="뷰어에서 자세 하나를 보여 주는 시간(초)")
    ap.add_argument("--only", default="", help="뷰어에서 볼 목표만 (예: D 또는 D2,D3)")
    ap.add_argument("--contacts", action="store_true", help="목표마다 접촉 쌍을 모두 출력하고 logs 에 저장 (진단용)")
    a = ap.parse_args()
    scene = ROOT / "old_scenes" / f"scene_{a.version}_{a.side}.xml"
    tg = json.loads((ROOT / "old_scenes" / f"targets_{a.version}_{a.side}.json").read_text(encoding="utf-8"))["targets"]
    m = mujoco.MjModel.from_xml_path(str(scene))
    d = mujoco.MjData(m)
    robots.detect(m)
    jid = [m.joint(n).id for n in robots.R.joints]
    qadr = np.array([m.jnt_qposadr[j] for j in jid])
    dadr = np.array([m.jnt_dofadr[j] for j in jid])
    lo, hi = m.jnt_range[jid, 0], m.jnt_range[jid, 1]
    sid = m.site("tip").id
    mount = m.body("robot_mount").id

    res = []
    print(f"\n{scene.name}  목표 {len(tg)}곳")
    print(f"{'목표':<16}{'기능':<7}{'결과':<10}{'위치 오차 mm':>12}{'자세 오차 °':>12}  닿는 해  겹침 없는 해  부딪힘")
    plates = Plates(m)
    q_prev = robots.R.home.copy()
    dumps = []
    ik = (qadr, dadr, lo, hi, sid)
    seeds = make_seeds(lo, hi, 40)
    for t in tg:
        tq = np.zeros(4)
        mujoco.mju_mat2Quat(tq, np.array(t["R"], dtype=float).reshape(9))
        plate = plates.set(t["name"])
        if t["name"].startswith("A") and plates.zones.get(plate):
            plates.set_zones(plate)      # 잡은 채 작업자가 볼트를 푸는 자세: 볼트 공간·작업자 영역도 검사
        q, pe, re_, free, nsol = pick_solution(m, d, ik, np.array(t["pos"], dtype=float), tq, q_prev, seeds, mount, plate)
        d.qpos[:] = 0
        d.qpos[qadr] = q
        hit = contacts(m, d, mount, plate)
        if a.contacts:
            dumps.append((t["name"], contact_dump(m, d, mount, plate)))
        ok = pe < POS_OK_MM and re_ < ROT_OK_DEG
        free_txt = "-" if not ok else ("있음" if free else "없음")
        res.append(dict(name=t["name"], func=t["func"], ok=ok, pos_mm=pe, rot_deg=re_, hit=hit, q=q,
                        free=free_txt, nsol=nsol))
        state = "닿음" if ok else "못 닿음"
        print(f"{t['name']:<16}{t['func']:<7}{state:<10}{pe:>12.1f}{re_:>12.1f}  {nsol:>3}개  {free_txt:<4}  {', '.join(hit) if hit else '-'}")
        if ok:
            q_prev = q
    plates.reset()
    d.qpos[:] = 0
    mujoco.mj_forward(m, d)
    if a.contacts:
        print("\n접촉 쌍 전체 (뷰어의 노란 원 = 아래 한 줄씩)")
        rows = []
        for name, lst in dumps:
            print(f"\n[{name}]  {len(lst)}쌍" if lst else f"\n[{name}]  접촉 없음")
            for pair, dep, kind in lst:
                print(f"    {kind:<6} {dep:>6.1f} mm  {pair}")
                rows.append([name, kind, f"{dep:.1f}", pair])
        (ROOT / "old_logs").mkdir(exist_ok=True)
        cpath = ROOT / "old_logs" / f"contacts_{a.version}_{a.side}.csv"
        with open(cpath, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["target", "kind", "depth_mm", "pair"])
            w.writerows(rows)
        print(f"\n접촉 쌍 저장: {cpath.relative_to(ROOT)}")
    n_ok = sum(r["ok"] for r in res)
    n_hit = sum(bool(r["hit"]) for r in res)
    print(f"\n닿음 {n_ok}/{len(res)}, 닿았지만 부딪힘 {n_hit}곳")

    (ROOT / "old_logs").mkdir(exist_ok=True)
    with open(ROOT / "old_logs" / f"reach_{a.version}_{a.side}.csv", "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["target", "func", "reached", "pos_err_mm", "rot_err_deg", "n_solutions", "collision_free", "contacts", "q"])
        for r in res:
            w.writerow([r["name"], r["func"], r["ok"], f"{r['pos_mm']:.2f}", f"{r['rot_deg']:.2f}", r["nsol"], r["free"], ";".join(r["hit"]),
                        " ".join(f"{x:.4f}" for x in r["q"])])
    mount_xyz = d.xpos[mount].copy()
    plot(m, d, res, tg, mount_xyz, ROOT / "old_img" / f"reach_{a.version}_{a.side}.png",
         f"닿는지 확인 · {a.version} · {'오른쪽' if a.side == 'right' else '왼쪽'} 통로 · 닿음 {n_ok}/{len(res)}")

    if a.view:
        pick = [k for k, t in enumerate(tg) if not a.only or t["name"].startswith(tuple(a.only.split(",")))]
        view(m, d, qadr, mount, plates, [res[k] for k in pick], pick, a.hold, a.side)

if __name__ == "__main__":
    main()
