"""카트가 넘어지지 않는지 확인 (7일차 구동 확인, drive.md 7장).

    uv run python scripts/tip_check.py                 # 장면 v3, 오른쪽 통로, 판 6장 작업 경로 전체
    uv run python scripts/tip_check.py --battery-x 0.2 --battery-y 0.15   # 배터리 위치 바꿔 보기 (카트 중심 기준 m)

방법 (멈춘 상태, 정지 안정성)
  - 로봇(공식 URDF 질량) + 들고 있는 판 + 집게의 무게중심을 판 6장 작업 경로의 프레임마다 MuJoCo 로 계산한다.
  - 카트 본체(구조 + 제어기·인버터·PC 등)와 배터리의 무게중심을 더해, 전체 무게중심을 바닥에 내린 점이
    바퀴가 닿는 사각형(받침) 안에 있는지, 가장 가까운 가장자리까지 몇 cm 남는지 본다.
  - 가정 자세: 어깨 회전을 15° 씩 돌리며 팔을 수평으로 끝까지 뻗고 허용 30kg 을 든 경우도 본다 (가장 불리한 가정).
  - 움직일 때의 관성은 넣지 않았다 (8일차 동작 설계에서 가속을 정한 뒤 다시 본다).
출력: 터미널 표, logs/tip_<버전>_<통로>.csv, docs/img/tip_<버전>_<통로>.png
"""
import argparse
import csv

import matplotlib
import mujoco
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import metrics  # noqa: E402
import plan_path as pp  # noqa: E402
import robots  # noqa: E402
from check_reach import ROOT  # noqa: E402

# ---- 가정값 (drive.md 와 같게. 부품을 고르면 바꾼다) ----
CART_FRAME = 40.0          # 카트 구조물 kg (가정)
CART_GEAR = 20.0           # 카트 안 장치: 로봇 제어기·인버터·24V 변환기·제어 PC·집게 드라이버 kg (가정)
BATTERY = 16.0             # 배터리 kg (약 1.3kWh 급 리튬, 가정. 용량을 2배로 잡아 무게추 역할도 겸함, 12-07)
WHEEL_INSET = 0.05         # 바퀴(받침점)가 카트 가장자리에서 안쪽으로 들어온 거리 m (가정). 받침 다리가 장면에 있으면 다리 위치를 씀
GEAR_Z, BATT_Z = 0.25, 0.08   # 장치·배터리 무게중심 높이 m (배터리는 바닥 쪽)
G = 9.81


def in_sub(m, b, root):
    while b != 0:
        if b == root:
            return True
        b = m.body_parentid[b]
    return False


def robot_com(m, d, mount):
    """로봇 받침 아래 모든 몸체(로봇 + 집게)의 질량·무게중심 (판 무게는 World.apply 가 집게에 더해 둠)"""
    sub = [b for b in range(m.nbody) if in_sub(m, b, mount)]
    mass = float(sum(m.body_mass[b] for b in sub))
    com = sum(m.body_mass[b] * d.xipos[b] for b in sub) / mass
    return mass, com


def margin(p, rect):
    """점 p(x, y) 가 사각형 안에서 가장 가까운 가장자리까지 거리 m (밖이면 음수)와 그 가장자리 이름"""
    x0, x1, y0, y1 = rect
    ds = {"라인 방향(+x) 쪽": x1 - p[0], "금형 쪽(-x)": p[0] - x0, "+y 쪽": y1 - p[1], "-y 쪽": p[1] - y0}
    k = min(ds, key=ds.get)
    return ds[k], k


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--version", default="v3")
    ap.add_argument("--side", default="right", choices=["right", "left"])
    ap.add_argument("--battery-x", type=float, default=0.0, help="배터리 위치: 카트 중심에서 x m")
    ap.add_argument("--battery-y", type=float, default=0.0, help="배터리 위치: 카트 중심에서 y m")
    ap.add_argument("--seed", type=int, default=0, help="가리킬 곳을 정하는 난수 씨앗 (plan_path.py 와 같음)")
    ap.add_argument("--battery-kg", type=float, default=BATTERY, help="배터리 무게 kg")
    a = ap.parse_args()

    r = pp.run_case(a.version, a.side, "task", quiet=True, write_logs=False, seed=a.seed)
    m, d, qadr, mount, job = r["m"], r["d"], r["qadr"], r["mount"], r["job"]
    R = robots.R
    gid = m.body("gripper").id
    if hasattr(m, "body_sameframe"):              # 판 무게중심(ipos)을 바꿔도 다시 읽게
        m.body_sameframe[gid] = 0
    cart = m.geom("cart").id
    cx, cy = m.geom_pos[cart][:2]
    hx, hy = m.geom_size[cart][:2]
    rect = (cx - hx + WHEEL_INSET, cx + hx - WHEEL_INSET, cy - hy + WHEEL_INSET, cy + hy - WHEEL_INSET)
    legs = [m.geom_pos[g][:2] for g in range(m.ngeom)
            if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("leg_")]
    rect_wheel = rect
    if legs:                                       # 받침 다리를 내린 상태: 다리 4개가 받침
        lx, ly = [p_[0] for p_ in legs], [p_[1] for p_ in legs]
        rect = (min(lx), max(lx), min(ly), max(ly))
    fixed = [(CART_FRAME, np.array([cx, cy, m.geom_size[cart][2]])),
             (CART_GEAR, np.array([cx, cy, GEAR_Z])),
             (a.battery_kg, np.array([cx + a.battery_x, cy + a.battery_y, BATT_Z]))]
    m_fixed = sum(w for w, _ in fixed)
    c_fixed = sum(w * c for w, c in fixed) / m_fixed

    def total(mr, cr):
        M = mr + m_fixed
        return M, (mr * cr + m_fixed * c_fixed) / M

    # 1) 작업 경로 전체
    rows, worst, last = [], None, None
    for k, (q, st, si) in enumerate(job.frames):
        key = (st["carry"], tuple(st["removed"]), tuple(st["placed"]))
        if key != last:
            job.W.apply(st)
            last = key
        d.qpos[:] = 0
        d.qpos[qadr] = q
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        mr, cr = robot_com(m, d, mount)
        M, c = total(mr, cr)
        mg, edge = margin(c[:2], rect)
        name = job.segs[si]["name"] if si >= 0 else "대기"
        rows.append((k, name, st["carry"] or "", M, c[0], c[1], c[2], mg, edge))
        if worst is None or mg < worst[7]:
            worst = rows[-1]
    job.W.apply(dict(removed=[], carry=None, placed={}))

    # 2) 가정 자세: 팔을 수평으로 끝까지 뻗고 허용 무게를 듦, 어깨 회전 15° 간격
    m0, ip0 = float(m.body_mass[gid]), m.body_ipos[gid].copy()
    grip = float(sum(m.body_mass[b] for b in range(m.nbody) if in_sub(m, b, gid)))
    held = m.geom_pos[m.geom("held").id].copy()
    ext = []
    for load_name, mp in (("판 20kg", metrics.plate_mass(0.05) if metrics.KG_PER_CM else 20.0),
                          (f"허용 {R.payload:.0f}kg", R.payload - grip)):
        m.body_mass[gid] = m0 + mp
        m.body_ipos[gid] = (m0 * ip0 + mp * held) / (m0 + mp)
        for deg in range(0, 360, 15):
            q = R.extended.copy()
            q[0] = np.radians(deg)
            d.qpos[:] = 0
            d.qpos[qadr] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            mr, cr = robot_com(m, d, mount)
            M, c = total(mr, cr)
            mg, edge = margin(c[:2], rect)
            ext.append((load_name, deg, M, c[0], c[1], mg, edge))
    m.body_mass[gid], m.body_ipos[gid] = m0, ip0

    # ---- 출력
    what = "받침 다리" if legs else "바퀴 받침"
    print(f"\n{a.version} {a.side}  {R.label}  카트 {2 * hx:.2f} × {2 * hy:.2f} m, {what} {rect[1] - rect[0]:.2f} × {rect[3] - rect[2]:.2f} m"
          f" (x {rect[0]:.2f}~{rect[1]:.2f}, y {rect[2]:.2f}~{rect[3]:.2f})")
    print(f"가정: 카트 구조 {CART_FRAME:g}kg + 장치 {CART_GEAR:g}kg + 배터리 {a.battery_kg:g}kg "
          f"(배터리 위치 카트 중심 +{a.battery_x:.2f}, +{a.battery_y:.2f} m, 높이 {BATT_Z} m)")
    ms = [r_[7] for r_ in rows]
    print(f"\n[작업 경로 전체 {len(rows)} 프레임]  받침 가장자리까지 남는 거리: 최소 {min(ms) * 100:.1f} cm, 평균 {np.mean(ms) * 100:.1f} cm")
    print(f"  가장 가까운 순간: 프레임 {worst[0]} · {worst[1]} · 들고 있는 판 {worst[2] or '-'} · {worst[8]} 가장자리까지 {worst[7] * 100:.1f} cm"
          f" · 전체 무게중심 ({worst[4]:.3f}, {worst[5]:.3f}, {worst[6]:.3f}) m, 전체 {worst[3]:.1f} kg")
    print("\n[가정 자세: 팔을 수평으로 끝까지 뻗음]")
    for load_name in dict.fromkeys(e[0] for e in ext):
        sub = [e for e in ext if e[0] == load_name]
        w = min(sub, key=lambda e: e[5])
        print(f"  {load_name}: 가장 불리한 어깨 회전 {w[1]}° → {w[6]} 가장자리까지 {w[5] * 100:.1f} cm"
              f" ({'안' if w[5] > 0 else '밖 → 넘어짐'})")
    print("\n판정: 작업 경로 " + ("통과 (무게중심이 늘 받침 안)" if min(ms) > 0 else "넘어질 수 있음"))

    (ROOT / "logs").mkdir(exist_ok=True)
    out = ROOT / "logs" / f"tip_{a.version}_{a.side}.csv"
    with open(out, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["frame", "segment", "carry", "total_kg", "com_x", "com_y", "com_z", "margin_m", "nearest_edge"])
        for r_ in rows:
            w.writerow([r_[0], r_[1], r_[2], f"{r_[3]:.1f}", f"{r_[4]:.4f}", f"{r_[5]:.4f}", f"{r_[6]:.4f}", f"{r_[7]:.4f}", r_[8]])
        w.writerow([])
        w.writerow(["extended_load", "pan_deg", "total_kg", "com_x", "com_y", "margin_m", "nearest_edge"])
        for e in ext:
            w.writerow([e[0], e[1], f"{e[2]:.1f}", f"{e[3]:.4f}", f"{e[4]:.4f}", f"{e[5]:.4f}", e[6]])
    print("저장:", out.relative_to(ROOT))

    # 그림: 위에서 본 받침 사각형과 무게중심 궤적
    from torque_table import pick_font
    plt.rcParams["font.family"] = pick_font()
    plt.rcParams["axes.unicode_minus"] = False
    fig, ax = plt.subplots(figsize=(7.5, 6.5))
    ax.add_patch(plt.Rectangle((cx - hx, cy - hy), 2 * hx, 2 * hy, fc="#E8F4E8", ec="#3E8E3E", lw=1.5, label="카트"))
    if legs:
        ax.add_patch(plt.Rectangle((rect_wheel[0], rect_wheel[2]), rect_wheel[1] - rect_wheel[0], rect_wheel[3] - rect_wheel[2],
                                   fc="none", ec="#999", lw=1, ls=":", label="바퀴만 (다리를 올렸을 때)"))
        ax.plot([p_[0] for p_ in legs], [p_[1] for p_ in legs], "s", color="#444", ms=6, label="받침 다리")
    ax.add_patch(plt.Rectangle((rect[0], rect[2]), rect[1] - rect[0], rect[3] - rect[2], fc="none", ec="#C0392B", lw=1.5,
                               ls="--", label=f"{what} (넘어지지 않는 범위)"))
    xs, ys = [r_[4] for r_ in rows], [r_[5] for r_ in rows]
    ax.plot(xs, ys, color="#2C6FB7", lw=1, alpha=0.8, label="작업 경로의 전체 무게중심")
    ax.plot(worst[4], worst[5], "o", color="#2C6FB7", ms=7)
    for load_name, col in (("판 20kg", "#E67E22"), (f"허용 {R.payload:.0f}kg", "#8E44AD")):
        sub = [e for e in ext if e[0] == load_name]
        ax.plot([e[3] for e in sub] + [sub[0][3]], [e[4] for e in sub] + [sub[0][4]], ".-", color=col, lw=0.8, ms=4,
                label=f"가정 자세: 팔을 수평으로 뻗음 ({load_name})")
    ax.plot(cx + a.battery_x, cy + a.battery_y, "s", color="#555", ms=8, label="배터리")
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)  라인 방향 ▶")
    ax.set_ylabel("y (m)")
    ax.set_title(f"카트 넘어짐 확인 (위에서 봄) — {R.label}, 최소 여유 {min(ms) * 100:.1f} cm")
    ax.legend(loc="upper left", fontsize=8, bbox_to_anchor=(1.01, 1.0))
    ax.grid(alpha=0.3)
    fig.tight_layout()
    img = ROOT / "docs" / ("day07/img" if a.version == "v5" else "img") / f"tip_{a.version}_{a.side}.png"
    img.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(img, dpi=110)
    print("저장:", img.relative_to(ROOT))


if __name__ == "__main__":
    main()
