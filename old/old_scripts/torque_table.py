"""7일차 구동 확인: 자세마다 중력을 버티는 관절 토크, 손목 힘·토크 센서에 걸리는 값, 필요한 관절 속도.

    uv run python scripts/torque_table.py                 # 오른쪽 통로, 장면 v3 (P3020)
    uv run python scripts/torque_table.py --version v2    # UR20 근사 모델
    uv run python scripts/torque_table.py --side left

계산 조건 (직접 정한 값, drive.md 와 같게 둔다)
  - 자세: 실제로 쓰는 목표 12곳(A1~C2, D2~D4, D6~D8) + 팔을 수평으로 끝까지 뻗은 자세(기둥 수직, 충돌 무시 — 가장 불리한 경우)
  - 들고 있는 것: ① 집게만 ② 가장 무거운 판(5cm, 장면의 무게 기준) ③ 로봇 허용 무게 전부(집게 포함)를 채운 판
  - 멈춘 자세에서 중력만 (속도 0). 가속에 드는 힘은 여유 배수로 덮는다
  - 여유 배수 MARGIN = 2 (교육자료 예시값: 가속, 모델과 실물 차이, 낡음)
  - 필요한 관절 속도: 금형 앞(C1·C2)에서 각 칸 위까지 관절 변화 ÷ 이동 시간 T_MOVE
    (R-03 의 '이동·내려놓기 16초' 중 절반을 이동에 쓴다고 가정)
출력: 터미널 표, logs/torque_<버전>_<통로>.csv, docs/img/torque_<버전>_<통로>.png
"""
import argparse
import csv
import json

import matplotlib
import mujoco
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import metrics  # noqa: E402
import robots  # noqa: E402
from check_reach import POS_OK_MM, ROOT, ROT_OK_DEG, Plates, make_seeds, pick_solution  # noqa: E402

MARGIN = 2.0
T_MOVE = 8.0                                   # s
G = 9.81
# 허용 무게·관절 최고 속도·손목 센서 범위는 로봇마다 다르다 → robots.R
SKIP = ("D1", "D5")                            # v2 에서 쓰지 않는 칸


def set_payload(m, gid, m0, ip0, held_pos, mp):
    """집게 몸체에 판 질량 mp 를 판 중심(held 자리)에 더한다"""
    if hasattr(m, "body_sameframe"):                   # 무게중심이 원점과 같다고 표시된 몸체는 ipos 를 다시 읽지 않음 → 읽게
        m.body_sameframe[gid] = 0
    m.body_mass[gid] = m0 + mp
    m.body_ipos[gid] = (m0 * ip0 + mp * held_pos) / (m0 + mp) if mp > 0 else ip0


def in_subtree(m, b, root):
    """몸체 b 가 root 아래(자기 포함)에 있는지"""
    while b != 0:
        if b == root:
            return True
        b = m.body_parentid[b]
    return root == 0


def pick_font():
    """설치된 한글 글꼴 중 처음 것 (없는 글꼴을 찾다 경고가 나지 않게)"""
    from matplotlib import font_manager
    have = {f.name for f in font_manager.fontManager.ttflist}
    for name in ("Malgun Gothic", "NanumGothic", "Noto Sans CJK KR"):
        if name in have:
            return name
    return "DejaVu Sans"


def gravity(m, d, qadr, dadr, q):
    d.qpos[:] = 0
    d.qpos[qadr] = q
    d.qvel[:] = 0
    mujoco.mj_forward(m, d)
    return d.qfrc_bias[dadr].copy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--version", default="v3")
    ap.add_argument("--side", default="right", choices=["right", "left"])
    a = ap.parse_args()
    version = a.version
    scene = ROOT / "old_scenes" / f"scene_{version}_{a.side}.xml"
    info = json.loads((ROOT / "old_scenes" / f"targets_{version}_{a.side}.json").read_text(encoding="utf-8"))
    tg = info["targets"]
    metrics.KG_PER_CM = info.get("params", {}).get("plate_kg_per_cm")
    m = mujoco.MjModel.from_xml_path(str(scene))
    d = mujoco.MjData(m)
    R = robots.detect(m)
    JOINT_KO, n = R.ko, R.n
    jid = [m.joint(n_).id for n_ in R.joints]
    qadr = np.array([m.jnt_qposadr[j] for j in jid])
    dadr = np.array([m.jnt_dofadr[j] for j in jid])
    lo, hi = m.jnt_range[jid, 0], m.jnt_range[jid, 1]
    ik = (qadr, dadr, lo, hi, m.site("tip").id)
    mount = m.body("robot_mount").id
    gid = m.body("gripper").id
    lim = np.ones(n)
    for k, j in enumerate(jid):
        for act in range(m.nu):
            if m.actuator_trnid[act, 0] == j:
                lim[k] = m.actuator_forcerange[act, 1]

    # 1) 목표 자세 구하기 (check_reach 와 같은 방법: 겹치지 않는 해 우선)
    plates = Plates(m)
    seeds = make_seeds(lo, hi, 40)
    q_prev, poses = R.home.copy(), []
    for t in tg:
        short = t["name"].split()[0]
        if short in SKIP:
            continue
        tq = np.zeros(4)
        mujoco.mju_mat2Quat(tq, np.array(t["R"], dtype=float).reshape(9))
        plate = plates.set(t["name"])
        q, pe, re_, free, _ = pick_solution(m, d, ik, np.array(t["pos"], dtype=float), tq, q_prev, seeds, mount, plate)
        ok = pe < POS_OK_MM and re_ < ROT_OK_DEG
        poses.append((short, q, ok, free))
        if ok:
            q_prev = q
    plates.reset()
    bad = [n for n, _, ok, free in poses if not (ok and free)]
    if bad:
        print("주의: 닿지 않거나 겹침 없는 해가 없는 목표:", ", ".join(bad))

    # 팔을 수평으로 끝까지 뻗은 자세 (기둥 수직). 충돌은 따지지 않음
    q_ext = R.extended.copy()
    q_ext[0] = poses[0][1][0]

    # 2) 들고 있는 것별 토크
    m0, ip0 = float(m.body_mass[gid]), m.body_ipos[gid].copy()
    grip_mass = float(sum(m.body_mass[b] for b in range(m.nbody) if in_subtree(m, b, gid)))
    held_pos = m.geom_pos[m.geom("held").id].copy()
    heavy = metrics.plate_mass(0.05)
    loads = [("집게만", 0.0), (f"판 {heavy:.1f}kg", heavy), (f"허용 {R.payload:.0f}kg 채움", R.payload - grip_mass)]
    rows, table = [], {}
    for lname, mp in loads:
        set_payload(m, gid, m0, ip0, held_pos, mp)
        taus = {n: np.abs(gravity(m, d, qadr, dadr, q)) for n, q, ok, _ in poses if ok}
        work = np.max(np.array(list(taus.values())), axis=0)
        argw = [max(taus, key=lambda nm: taus[nm][k]) for k in range(n)]
        ext = np.abs(gravity(m, d, qadr, dadr, q_ext))
        need = MARGIN * np.maximum(work, ext)
        table[lname] = (work, ext, need)
        for k in range(n):
            rows.append([lname, JOINT_KO[k], f"{work[k]:.1f}", argw[k], f"{ext[k]:.1f}", f"{need[k]:.1f}",
                         f"{lim[k]:.0f}", f"{100 * need[k] / lim[k]:.0f}"])

    # 3) 손목 힘·토크 센서에 걸리는 값 (집게 + 판, 잡기 자세 A1)
    ft = []
    q_a1 = next(q for n, q, ok, _ in poses if n == "A1")
    for lname, mp in loads:
        set_payload(m, gid, m0, ip0, held_pos, mp)
        gravity(m, d, qadr, dadr, q_a1)
        # 집게에 속한 몸체(집게 + 그 아래 패드 등)마다 질량 × 무게중심 위치를 직접 더한다
        sub = [b for b in range(m.nbody) if in_subtree(m, b, gid)]
        mass = float(sum(m.body_mass[b] for b in sub))
        com = sum(m.body_mass[b] * d.xipos[b] for b in sub) / mass
        r = com - d.xpos[gid]                          # 손목 끝(집게 붙는 점) → 무게중심
        F = np.array([0, 0, -mass * G])
        tq = float(np.linalg.norm(np.cross(r, F)))
        print(f"  확인용 [{lname}] 손목 끝 {np.round(d.xpos[gid], 3)} 무게중심 {np.round(com, 3)} "
              f"(수평 {np.linalg.norm(r[:2]) * 1000:.0f} mm, 수직 {r[2] * 1000:.0f} mm)")
        ft.append((lname, mass, mass * G, tq, float(np.linalg.norm(r)) * 1000))
    set_payload(m, gid, m0, ip0, held_pos, 0.0)

    # 4) 필요한 관절 속도
    qc = [q for n, q, ok, _ in poses if n in ("C1", "C2") and ok]
    qd = [q for n, q, ok, _ in poses if n.startswith("D") and ok]
    dq = np.max([np.abs(c - dd) for c in qc for dd in qd], axis=0)
    speed = np.degrees(dq) / T_MOVE
    need_speed = MARGIN * speed

    # ---- 출력
    src = "공식 URDF 값" if R.name == "p3020" else "추정값"
    print(f"\n{scene.name}  {R.label}  여유 ×{MARGIN:g}  (토크 단위 N·m, 모델 한계는 {src})")
    for lname, (work, ext, need) in table.items():
        print(f"\n[{lname}]")
        print(f"{'관절':<8}{'작업 자세 최대':>14}{'수평으로 뻗음':>14}{'필요(×2)':>10}{'모델 한계':>10}{'비율 %':>8}")
        for k in range(n):
            print(f"{JOINT_KO[k]:<8}{work[k]:>14.1f}{ext[k]:>14.1f}{need[k]:>10.1f}{lim[k]:>10.0f}{100 * need[k] / lim[k]:>8.0f}")
    FT = R.ft_range
    print("\n손목 힘·토크 센서 (A1 잡기 자세, " + (f"범위 ±{FT[0]:.0f} N, ±{FT[1]:.0f} N·m)" if FT else "센서 사양 미확인)"))
    print(f"{'들고 있는 것':<16}{'질량 kg':>8}{'힘 N':>8}{'토크 N·m':>10}{'무게중심 거리 mm':>18}{'판정':>8}")
    for lname, mass, f_, t_, r_ in ft:
        okft = "-" if not FT else ("범위 안" if f_ <= FT[0] and t_ <= FT[1] else "범위 넘음")
        print(f"{lname:<16}{mass:>8.1f}{f_:>8.0f}{t_:>10.1f}{r_:>18.0f}{okft:>8}")
    print(f"\n관절 속도 (금형 앞 → 칸 위, 이동 {T_MOVE:g}초 가정)")
    print(f"{'관절':<8}{'최대 변화 °':>12}{'평균 속도 °/s':>14}{'필요(×2)':>10}{'최고 속도':>10}")
    for k in range(n):
        print(f"{JOINT_KO[k]:<8}{np.degrees(dq[k]):>12.0f}{speed[k]:>14.1f}{need_speed[k]:>10.1f}{R.speed_deg[k]:>10.0f}")

    (ROOT / "old_logs").mkdir(exist_ok=True)
    out = ROOT / "old_logs" / f"torque_{version}_{a.side}.csv"
    with open(out, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["load", "joint", "work_max_Nm", "work_max_pose", "extended_Nm", "required_Nm", "model_limit_Nm",
                    "required_pct_of_limit"])
        w.writerows(rows)
        w.writerow([])
        w.writerow(["load", "mass_kg", "flange_force_N", "flange_torque_Nm", "cog_from_flange_mm"])
        for lname, mass, f_, t_, r_ in ft:
            w.writerow([lname, f"{mass:.2f}", f"{f_:.1f}", f"{t_:.2f}", f"{r_:.0f}"])
        w.writerow([])
        w.writerow(["joint", "max_change_deg", "mean_speed_deg_s", "required_deg_s", "robot_max_deg_s"])
        for k in range(n):
            w.writerow([JOINT_KO[k], f"{np.degrees(dq[k]):.0f}", f"{speed[k]:.1f}", f"{need_speed[k]:.1f}", f"{R.speed_deg[k]:.0f}"])
    print("\n저장:", out.relative_to(ROOT))

    # 그림: 가장 무거운 판 기준
    plt.rcParams["font.family"] = pick_font()
    plt.rcParams["axes.unicode_minus"] = False
    work, ext, need = table[loads[1][0]]
    x = np.arange(n)
    fig, ax = plt.subplots(figsize=(10, 5.5))
    ax.bar(x - 0.2, work, 0.4, color="#9CC9E8", label="작업 자세 12곳 중 최대")
    ax.bar(x + 0.2, ext, 0.4, color="#3BA99C", label="팔을 수평으로 끝까지 뻗음")
    for k in range(n):
        ax.text(x[k], max(work[k], ext[k]) + 15, f"필요 {need[k]:.0f}", ha="center", fontsize=10,
                color="#B8860B", fontweight="bold")
        ax.plot([x[k] - 0.42, x[k] + 0.42], [lim[k], lim[k]], color="#C0392B", lw=1.5, ls="--")
    ax.plot([], [], color="#C0392B", ls="--", label=f"관절 토크 한계 ({src})")
    ax.set_xticks(x, JOINT_KO)
    ax.set_ylabel("중력을 버티는 토크 (N·m)")
    ax.set_title(f"관절마다 필요한 토크 — {R.label}, {loads[1][0]} + 집게, 필요 = 큰 값 × {MARGIN:g}")
    ax.legend(loc="upper right")
    ax.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    img = ROOT / "old_img" / f"torque_{version}_{a.side}.png"
    fig.savefig(img, dpi=110)
    print("저장:", img.relative_to(ROOT))


if __name__ == "__main__":
    main()
