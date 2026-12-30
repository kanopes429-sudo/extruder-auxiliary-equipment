"""결과 보여 주기: 구간 판정, 뷰어 재생, 그림."""
import time

import mujoco
import mujoco.viewer
import numpy as np

from plates import EN, hit_text


def verdict(sg):
    if sg["miss"] or sg["bad"]:
        return "실패"
    if sg["jitter"] or sg["steps"] == 0:
        return "주의"
    return "OK"


def pick_font():
    """설치된 한글 글꼴 중 처음 것 (없는 글꼴을 찾다 경고가 나지 않게)"""
    from matplotlib import font_manager
    have = {f.name for f in font_manager.fontManager.ttflist}
    return next((n for n in ("Malgun Gothic", "NanumGothic", "Noto Sans CJK KR") if n in have), "DejaVu Sans")


def draw_hits(v, m, d, ck, plate):
    """부딪힌 곳에 빨간 공을 그린다. 여유 거리 안에 들어왔을 뿐 닿지 않은 것은 그리지 않는다"""
    mujoco.mj_forward(m, d)
    ck.classify(plate, margin=0.0005)
    with v.lock():
        scn = v.user_scn
        scn.ngeom = 0
        for p in ck.where[: scn.maxgeom]:
            mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.025, 0, 0]), p, np.eye(3).flatten(),
                                np.array([1, 0, 0, 0.9], dtype=np.float32))
            scn.ngeom += 1


def play(m, d, qadr, job, side, speed):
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
                    kind_en = {"최적화": "optimized", "직선": "straight", "정지": "holding (bolts)"}.get(sg["kind"], "")
                    try:
                        v.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, f"{si + 1}/{len(segs)}",
                                     ("HIT " + hit_text(sg["bad"], EN)) if sg["bad"] else kind_en))
                    except Exception:
                        pass
                    last_seg = si
                plate = job.name(st["carry"]) if st["carry"] else (segs[si]["name"].split("→")[0] if si >= 0 else None)
                d.qpos[:] = 0
                d.qpos[qadr] = q
                draw_hits(v, m, d, job.ck, plate)
                v.sync()
                time.sleep(0.02 / speed)
            t_end = time.time() + 2.0
            while v.is_running() and time.time() < t_end:
                v.sync()
                time.sleep(0.05)


def place_picture(job, path):
    """놓인 판을 위에서 본 그림과, 줄마다 옆에서 본 그림"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    if not job.drops:
        return "놓은 판 없음"
    n = len(job.rows)
    fig = plt.figure(figsize=(11, 2 + 2 * max(n, 2)), layout="constrained")
    gs = fig.add_gridspec(n, 2, width_ratios=[1, 1.3])
    top = fig.add_subplot(gs[:, 0])
    col = plt.get_cmap("tab10")

    def hull(p):
        p = p[np.lexsort((p[:, 1], p[:, 0]))]
        half = []
        for seq in (p, p[::-1]):
            h = []
            for x in seq:
                while len(h) > 1 and np.cross(np.append(h[-1] - h[-2], 0), np.append(x - h[-2], 0))[2] <= 0:
                    h.pop()
                h.append(x)
            half += h[:-1]
        return np.array(half)

    drop = {d["plate"]: d for d in job.drops}
    for r, row in enumerate(job.rows):
        x0 = np.array(job.spot(row[0][1]))
        a = job.lay_yaw(*x0)
        u = np.array([np.cos(a), np.sin(a)])
        ax = fig.add_subplot(gs[r, 1])
        for name, _ in row:
            if name not in drop:
                continue
            k, c = job.pile.names.index(name), job.pile.corners(name)
            top.add_patch(Polygon(hull(c[:, :2]), fc=col(k), ec="k", alpha=0.6))
            top.text(*c[:, :2].mean(0), name, ha="center", va="center")
            side = np.c_[(c[:, :2] - job.arm_base) @ u, c[:, 2]]
            ax.add_patch(Polygon(hull(side), fc=col(k), ec="k", alpha=0.7))
            ax.text(side[:, 0].mean(), side[:, 1].max() + 0.01, f"{name} {drop[name]['drop_cm']:.0f}cm", ha="center", fontsize=8)
        ax.axhline(0, color="k", lw=1)
        ax.set(xlim=(0.4, 2.1), ylim=(-0.02, 0.32), aspect="equal", title=f"row {r + 1} side view (label: impact as drop height)",
               xlabel="distance from arm m")
    top.plot(*job.arm_base, "k^")
    top.annotate("arm", job.arm_base)
    top.set(aspect="equal", xlabel="x m", ylabel="y m", title="top view")
    top.autoscale_view()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path
