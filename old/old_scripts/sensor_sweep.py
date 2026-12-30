"""스캐너 사각 전수 검사: 작업자를 10cm 간격으로 모두 세워 보고, 작업 경로 전체에서 스캐너가 놓치는 자리를 센다.

    uv run python scripts/sensor_sweep.py               # 지금 배치(윗면 네 귀퉁이 4대): 양쪽 통로, 1대 고장 (약 1분)
    uv run python scripts/sensor_sweep.py --compare     # 다른 배치와 비교 + 틈·카트 위치를 바꾼 조건 (약 5분)

세는 것
    위험 = 팔에서 0.5m 이내(R-04)이거나 금형 앞 틈 안인데, 작업 중 한 번이라도 못 본 자리
    주의 = 0.5~1.0m(R-05)인데 한 번이라도 못 본 자리
    설비 뒤(반대편 통로에서 냉각수조·압출기에 가려진 곳)는 뺀다. 팔이 그쪽으로 넘어가지 않기 때문 (따로 거리만 출력)
가정
    작업자 = 0.30 × 0.40 × 1.70m 상자, 광선 3개(3D 는 4개) 이상 닿으면 감지. 사람과 물건을 구별하는 문제는 다루지 않음
    다른 배치 비교와 틈·카트 조건은 오른쪽 통로 경로를 그대로 쓴다. '왼쪽'·'돌려 세움'은 센서 자리를 뒤집어 계산
    3D 라이다 360°×90°, 레이더 100°×60° 는 가정값 (제품 사양을 찾아본 값이 아님)
출력: 터미널 표, logs/sensor_sweep_v3.csv (--compare 는 logs/sensor_compare_v3.csv, docs/img/sensor_compare.png)
"""
import argparse
import csv

import mujoco
import numpy as np

import build_scene as bs
import sensor_check as sc
import sensor_view as sv
from check_reach import ROOT

HALF = np.array([0.15, 0.20, 0.85])
P = bs.VERSIONS["v3"]
RX, RY = P["robot_xy"]


def fan(deg):
    a = np.radians(np.arange(deg - sc.SCAN_FOV / 2, deg + sc.SCAN_FOV / 2 + 1e-9, sc.SCAN_STEP))
    return np.stack([np.cos(a), np.sin(a), 0 * a], axis=1)


def cone(az, width, el):
    a, e = np.meshgrid(np.radians(np.arange(az - width / 2, az + width / 2, 2.0)), np.radians(np.arange(el[0], el[1] + 1e-9, 3.0)))
    return np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], axis=-1).reshape(-1, 3)


# 센서 자리: 카트 중심 기준 (앞쪽 +, 라인 쪽 +, 높이, 보는 방향°: 0 = 앞, 90 = 라인 쪽), 종류
#   plain = 카트에 가려짐, open = 카트 모서리를 파서 넣음(카트에 안 가려짐), 3d = 3D 라이다, radar = 레이더
SENSORS = {}
for k_, (u_, w_) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1)), 1):
    diag = np.degrees(np.arctan2(w_, u_))
    SENSORS[f"윗{k_}"] = (u_ * 0.35, w_ * 0.30, 0.66, diag, "plain")
    SENSORS[f"판{k_}"] = (u_ * 0.37, w_ * 0.32, 0.30, diag, "open")
    SENSORS[f"면{k_}"] = (u_ * 0.44, w_ * 0.31, 0.30, 0 if u_ > 0 else 180, "plain")
SENSORS.update({"앞": (0.42, 0, 0.30, 0, "plain"), "뒤": (-0.42, 0, 0.30, 180, "plain"), "라인": (0, 0.37, 0.30, 90, "plain"),
                "통로": (0, -0.37, 0.30, -90, "plain"), "처음1": (0.30, 0.37, 0.15, 90, "plain"), "처음2": (0.42, -0.37, 0.30, -45, "plain"),
                "처음3": (-0.42, -0.37, 0.30, -135, "plain"), "3D": (-0.27, -0.22, 1.33, 0, "3d"), "레이더": (0.30, 0.37, 0.50, 90, "radar")})
LAYOUTS = {"윗면 네 귀퉁이 4대 (결정)": "윗1 윗2 윗3 윗4", "모서리를 파서 4대": "판1 판2 판3 판4", "앞·뒷면 양 끝 4대": "면1 면2 면3 면4",
           "4면 가운데 4대": "앞 뒤 라인 통로", "윗면 대각선 2대": "윗1 윗4", "앞·뒤 가운데 2대": "앞 뒤",
           "처음 배치 3대": "처음1 처음2 처음3", "처음 3대 + 레이더": "처음1 처음2 처음3 레이더", "3D 라이다 1대 (기둥 위)": "3D"}
POSES = {"오른쪽": (1, 1), "왼쪽": (1, -1), "돌려 세움": (-1, -1)}     # (앞뒤, 라인·통로) 뒤집기


def beams(name, pose, s, dx, dy):
    """센서 이름 → (원점, 광선 방향들, 감지에 필요한 광선 수, 종류). s = 카트가 선 쪽(-1 오른쪽)"""
    u, w, z, deg, kind = SENSORS[name]
    fu, fw = pose
    o = np.array([RX + dx + fu * u, s * RY + dy - s * fw * w, z])
    v = np.array([fu * np.cos(np.radians(deg)), -s * fw * np.sin(np.radians(deg))])
    az = np.degrees(np.arctan2(v[1], v[0]))
    if kind == "3d":
        return o, cone(0, 360, (-60, 30)), 4, kind
    if kind == "radar":
        return o, cone(az, 100, (-30, 30)), 4, kind
    return o, fan(az), sv.MIN_HITS, kind


def ranges(m, d, o, dirs):
    """작업자가 없을 때 방향별 거리"""
    gid, out = np.array([-1], dtype=np.int32), np.empty(len(dirs))
    for i, v in enumerate(dirs):
        t = sc.ray(m, d, o, v, gid)
        out[i] = sc.SCAN_MAX if (t < 0 or t > sc.SCAN_MAX) else t
    return out


def hits(o, dirs, rng, xy):
    """자리마다 작업자 상자에 닿는 광선 수 (상자와 광선의 교차를 식으로 계산)"""
    inv = 1 / np.where(np.abs(dirs) < 1e-12, 1e-12, dirs)
    out = np.empty(len(xy), int)
    for i, (x, y) in enumerate(xy):
        c = np.array([x, y, HALF[2]]) - o
        a, b = (c - HALF) * inv, (c + HALF) * inv
        t0, t1 = np.maximum(np.minimum(a, b).max(axis=1), 0), np.maximum(a, b).min(axis=1)
        out[i] = ((t1 >= t0) & (t0 < rng)).sum()
    return out


def sweep(side, layouts, poses, step, gap=None, dx=0.0, dy=0.0):
    """배치마다 (위험 자리 목록, 주의 자리 수, 가장 오래 못 본 시간 %). 추가 정보는 info 에"""
    sim = sv.Sim(side)
    m, d, s = sim.m, sim.d, sim.s
    gap = gap or P["gap"]
    front = bs.STACK + gap                                              # 냉각수조 앞면 x
    m.geom_pos[m.geom("downstream").id][0] += gap - P["gap"]
    cart = m.geom("cart").id
    m.geom_pos[cart][:2] += [dx, dy]
    solid = [m.geom(n).id for n in ("extruder", "downstream", "cart", "neighbor_A", "neighbor_B")]
    xs = np.unique(np.r_[np.round(np.arange(-1.5, 2.31, 0.1), 2), round(bs.STACK + gap / 2, 3)])
    xy = np.array([(x, y) for x in xs for y in np.round(np.arange(-1.75, 1.76, 0.1), 2)
                   if all(abs(x - m.geom_pos[g][0]) >= HALF[0] + m.geom_size[g][0] - 1e-9 or
                          abs(y - m.geom_pos[g][1]) >= HALF[1] + m.geom_size[g][1] - 1e-9 for g in solid)])
    far = xy[:, 1] * -s                                                 # 반대편 통로 쪽이 +
    behind = (far > 0.40) & ((xy[:, 0] > front + 0.12) | (xy[:, 0] < -0.35))
    ingap = (np.abs(xy[:, 1]) < 0.60) & (xy[:, 0] > 0.20) & (xy[:, 0] < front)
    zones = [g for g in range(m.ngeom) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("zone")]
    names = sorted({n for l in layouts.values() for n in l.split()})
    res = {(l, p): dict(bad=np.zeros(len(xy), int), warn=np.zeros(len(xy), int)) for l in layouts for p in poses}
    info = dict(behind=np.full(len(xy), 9.0), reach=-9.0)
    frames = range(0, len(sim.path["frames"]), step)
    for k in frames:
        sim.way, sim.arrived, sim.auto, sim.fi, sim.mode, sim.t_sense = [], True, False, float(k), "STOP", -1e9
        sim.step(0.0)
        m.geom_rgba[sim.wk, 3] = 0                                      # 광선 계산에서 작업자·판정용 영역은 뺌
        m.geom_rgba[zones, 3] = 0
        arm = [g for g in sim.arm if m.geom_rgba[g, 3] > 0]
        for g in arm:                                                   # 팔·집게·판이 반대편으로 나간 거리
            r = m.geom_size[g]
            half = r if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX else np.array([r[0], r[0], r[1] + r[0]])
            info["reach"] = max(info["reach"], -s * d.geom_xpos[g][1] + float(np.abs(d.geom_xmat[g].reshape(3, 3)[1]) @ half))
        dist = np.empty(len(xy))
        for i, (x, y) in enumerate(xy):
            d.geom_xpos[sim.wk] = [x, y, HALF[2]]
            dist[i] = min(mujoco.mj_geomDistance(m, d, g, sim.wk, 1.2, None) for g in arm)
        for n, _ in bs.PLATES:                                          # 놓인 판 위에는 설 수 없음
            g = m.geom(n).id
            if m.geom_rgba[g, 3] > 0 and d.geom_xpos[g][2] < 0.5:
                on = (np.abs(xy - d.geom_xpos[g][:2]) < HALF[:2] + m.geom_size[g][:2]).all(axis=1)
                dist[on] = 9.0
        info["behind"][behind] = np.minimum(info["behind"][behind], dist[behind])
        near = np.where(((dist < sv.SLOW_M) | ingap) & ~behind & (dist < 8.9))[0]
        cache = {}
        for pname, pose in poses.items():
            seen = {}
            for n in names:
                o, dirs, need, kind = beams(n, pose, s, dx, dy)
                key = (kind, *np.round(o, 3), round(float(dirs[0, 0]), 4), round(float(dirs[0, 1]), 4))
                if key not in cache:
                    m.geom_rgba[cart, 3] = 0 if kind == "open" else 1
                    cache[key] = hits(o, dirs, ranges(m, d, o, dirs), xy[near]) >= need
                    m.geom_rgba[cart, 3] = 1
                seen[n] = cache[key]
            for l, txt in layouts.items():
                miss = ~np.any([seen[n] for n in txt.split()], axis=0)
                danger = (dist[near] < sv.STOP_M) | ingap[near]
                res[l, pname]["bad"][near[miss & danger]] += 1
                res[l, pname]["warn"][near[miss & ~danger]] += 1
    out = {k: (xy[v["bad"] > 0], int(((v["warn"] > 0) & (v["bad"] == 0)).sum()), 100 * v["bad"].max() / len(frames)) for k, v in res.items()}
    corner = np.argmin(np.abs(xy[:, 0] - (front + 0.12)) + np.abs(far - 0.65))
    info.update(n=len(xy), frames=len(frames), corner=tuple(xy[corner]))
    return out, info


def figure(res, path):
    import matplotlib.pyplot as plt
    from torque_table import pick_font
    plt.rcParams["font.family"], plt.rcParams["axes.unicode_minus"] = pick_font(), False
    m = mujoco.MjModel.from_xml_path(str(ROOT / "old_scenes" / "scene_v3_right.xml"))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    m.geom_rgba[m.geom("worker").id, 3] = 0
    rows, cols = ("처음 배치 3대", "앞·뒤 가운데 2대", "윗면 네 귀퉁이 4대 (결정)"), ("오른쪽", "왼쪽")
    fig, axs = plt.subplots(3, 2, figsize=(12.5, 16.5), layout="constrained")
    for r, l in enumerate(rows):
        for c, pname in enumerate(cols):
            ax, f = axs[r, c], (-1 if pname == "왼쪽" else 1)             # 왼쪽 통로는 위아래를 뒤집어 그림
            for gname, col in (("extruder", "#DCDBD7"), ("downstream", "#DCDBD7"), ("neighbor_A", "#ECECEA"), ("neighbor_B", "#ECECEA"),
                               ("cart", "#C3C2B7"), ("die", "#A8A79F"), *((n, "#A8A79F") for n, _ in bs.PLATES)):
                g = m.geom(gname).id
                (x, y), (hx, hy) = m.geom_pos[g][:2], m.geom_size[g][:2]
                ax.add_patch(plt.Rectangle((x - hx, f * y - hy), 2 * hx, 2 * hy, fc=col, ec="#898781", lw=0.6))
            for x, y, t in ((-0.9, 0, "압출기"), (1.4, 0, "냉각수조"), (0.2, -0.85, "카트")):
                ax.text(x, f * y, t, ha="center", va="center", color="#666666", fontsize=11)
            for n, col in zip(LAYOUTS[l].split(), ("#257DE0", "#8A4FD0", "#0F9C8A", "#C2569B")):
                o, dirs, _, _ = beams(n, POSES[pname], -1, 0, 0)
                end = o + dirs * ranges(m, d, o, dirs)[:, None]
                for e in end[::4]:
                    ax.plot([o[0], e[0]], [f * o[1], f * e[1]], color=col, lw=0.35, alpha=0.45, zorder=2)
                ax.plot(o[0], f * o[1], "o", ms=10, color=col, mec="white", mew=1.6, zorder=6)
            bad = res[l, pname][0]
            for x, y in bad:
                ax.add_patch(plt.Rectangle((x - 0.046, f * y - 0.046), 0.092, 0.092, fc="#DC3C3D", lw=0, zorder=4))
            if len(bad):
                ax.plot(bad[:, 0], f * bad[:, 1], "x", color="white", ms=4, mew=1.1, zorder=5)
            ax.set(xlim=(-1.6, 2.2), ylim=(-2.2, 2.2), aspect="equal", xlabel="x (m)", ylabel="y (m)")
            ax.set_title(f"{l} — {pname} 통로\n위험한데 못 보는 자리 {len(bad)}곳", loc="left", fontsize=12)
    fig.suptitle("같은 카트를 양쪽 통로에 세웠을 때 (색 = 스캐너별 광선, × = 팔 0.5m 이내·틈 안인데 못 본 때가 있는 자리)", fontsize=13)
    fig.savefig(path, dpi=90)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--compare", action="store_true", help="다른 배치와 비교, 틈·카트 위치를 바꾼 조건")
    ap.add_argument("--step", type=int, default=20, help="경로를 몇 칸마다 볼지 (1칸 = 0.02초)")
    a = ap.parse_args()
    rows = []
    if not a.compare:
        four = LAYOUTS["윗면 네 귀퉁이 4대 (결정)"]
        lay = {"4대 모두": four, **{f"{k}번 고장": " ".join(n for n in four.split() if n != f"윗{k}") for k in (1, 2, 3, 4)}}
        for side, ko in (("right", "오른쪽 통로"), ("left", "왼쪽 통로")):
            res, info = sweep(side, lay, {"오른쪽": (1, 1)}, a.step)
            i = info["behind"]
            print(f"\n[{ko}] 작업자 자리 {info['n']}곳 × 시점 {info['frames']}개")
            for l in lay:
                bad, warn, t = res[l, "오른쪽"]
                print(f"  {l:<8} 위험 {len(bad):>3}곳 (가장 긴 자리 {t:4.1f}%)   주의 {warn:>3}곳")
                rows.append([side, l, len(bad), warn, f"{t:.1f}"])
            print(f"  설비 뒤에 선 작업자와 팔의 최소 거리 {i.min():.2f}m · 팔·집게·판이 반대편으로 가장 멀리 간 곳 {info['reach']:.2f}m (냉각수조 반대편 면 0.40m)")
            rows.append([side, "설비 뒤 최소 거리 m / 반대편으로 나간 거리 m", f"{i.min():.2f}", f"{info['reach']:.2f}", ""])
        out, head = ROOT / "old_logs" / "sensor_sweep_v3.csv", ["side", "case", "danger_cells", "warn_cells", "max_unseen_percent"]
    else:
        base, _ = sweep("right", LAYOUTS, POSES, a.step)
        print(f"\n{'배치':<26}" + "".join(f"{p:>16}" for p in POSES) + "    위험(주의) 자리 수")
        for l in LAYOUTS:
            print(f"{l:<26}" + "".join(f"{len(base[l, p][0]):>10}({base[l, p][1]:>3})" for p in POSES))
            rows += [["기준", l, p, len(base[l, p][0]), base[l, p][1], f"{base[l, p][2]:.1f}"] for p in POSES]
        sub = {l: LAYOUTS[l] for l in list(LAYOUTS)[:3] + ["처음 배치 3대"]}
        two = {p: POSES[p] for p in ("오른쪽", "왼쪽")}
        for cond, kw in (("틈 0.30m", dict(gap=0.30)), ("틈 0.60m", dict(gap=0.60)), ("카트 라인 쪽 3cm", dict(dy=0.03)),
                         ("카트 통로 쪽 5cm", dict(dy=-0.05)), ("카트 앞 5cm", dict(dx=0.05)), ("카트 뒤 5cm", dict(dx=-0.05)),
                         ("틈 0.30m + 카트 뒤 5cm·라인 쪽 3cm", dict(gap=0.30, dx=-0.05, dy=0.03))):
            res, _ = sweep("right", sub, two, a.step * 3, **kw)
            print(f"[{cond}] " + " · ".join(f"{l}: " + "/".join(str(len(res[l, p][0])) for p in two) for l in sub))
            rows += [[cond, l, p, len(res[l, p][0]), res[l, p][1], f"{res[l, p][2]:.1f}"] for l in sub for p in two]
        figure(base, ROOT / "old_img" / "sensor_compare.png")
        out = ROOT / "old_logs" / "sensor_compare_v3.csv"
        head = ["condition", "layout", "aisle", "danger_cells", "warn_cells", "max_unseen_percent"]
    with open(out, "w", newline="", encoding="utf-8-sig") as f:
        csv.writer(f).writerows([head, *rows])
    print("\n저장:", out.relative_to(ROOT), "· docs/img/sensor_compare.png" if a.compare else "")


if __name__ == "__main__":
    main()
