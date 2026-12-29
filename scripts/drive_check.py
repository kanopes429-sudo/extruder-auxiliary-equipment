"""구동 설계서의 표와 그림: 관절 힘(멈춤·가속), 속도, 판당 시간, 판을 든 동안의 가속. 장면 v5, 양쪽 통로의 6장 작업 경로에서 잰다.

    uv run python scripts/drive_check.py              # seed 2, 0, 3
출력: 터미널 표, logs/drive_v5.csv, docs/day07/img/drive_torque_v1.png
"""
import argparse
import contextlib
import csv
import io

import matplotlib
import mujoco
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import plan_path as pp  # noqa: E402
import robots  # noqa: E402
from check_reach import ROOT  # noqa: E402
from torque_table import pick_font  # noqa: E402

LIMIT = np.array([430, 800, 460, 55, 45.0])     # 설명서: 관절별 최대 허용 토크 (손목 꺾기만 허용 모멘트 55) N·m


def stretched(job):
    """팔을 수평으로 끝까지 뻗고 20kg 판을 든 자세의 힘 (작업에서는 쓰지 않는 자세)"""
    job.W.apply(dict(removed=["P6"], carry="P6", placed={}))
    job.d.qpos[:], job.d.qvel[:] = 0, 0
    job.d.qpos[job.ik[0]] = robots.R.extended
    mujoco.mj_forward(job.m, job.d)
    return np.abs(job.d.qfrc_bias[job.ik[1]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="2,0,3")
    a = ap.parse_args()
    rows, ext = [], None
    for side in ("right", "left"):
        for seed in map(int, a.seeds.split(",")):
            with contextlib.redirect_stdout(io.StringIO()):
                job = pp.run_case("v5", side, "task", seed=seed, quiet=True, write_logs=False)["job"]
            ext = stretched(job)
            rows += [dict(t, side=side, seed=seed) for t in job.timing]
            mine = [t for t in rows if t["side"] == side and t["seed"] == seed]
            per = {}
            for t in mine:
                per[t["name"][:2]] = per.get(t["name"][:2], 0) + t["new_sec"]
            home = per.pop("대기", 0)
            print(f"{side} seed {seed}: 늦춘 구간 {sum(t['slow'] > 1 for t in mine)}개, 제한 넘음 {sum(not t['ok'] for t in mine)}개, "
                  f"판당 시간 {', '.join(f'{k} {v:.0f}초' for k, v in per.items())}, 대기로 {home:.0f}초")
    top = lambda key, k: np.max([t[k][key] for t in rows], axis=0)
    still, first, last = top("still", "last"), top("force", "first"), top("force", "last")
    v0, v1 = np.degrees(top("speed", "first")), np.degrees(top("speed", "last"))
    print(f"\n{'관절':<8}{'멈춤':>8}{'가속, 처음':>10}{'가속, 늦춘 뒤':>12}{'한계':>7}{'비율 %':>7}{'수평으로 뻗음':>12}{'속도 처음':>9}{'늦춘 뒤':>8}{'최고 속도':>8}")
    for k, nm in enumerate(robots.R.ko):
        print(f"{nm:<8}{still[k]:>8.1f}{first[k]:>10.1f}{last[k]:>12.1f}{LIMIT[k]:>7.0f}{100 * last[k] / LIMIT[k]:>7.0f}{ext[k]:>12.1f}"
              f"{v0[k]:>9.0f}{v1[k]:>8.0f}{robots.R.speed_deg[k]:>8.0f}")
    # 판을 든 동안의 가속 (집게 힘은 grip_check.py 가 이 값으로 계산)
    low = ("기울이기", "모서리 대기")
    for nm, pick in (("옮길 때", lambda t: not any(w in t["name"] for w in low)), ("25° 기울여 내릴 때", lambda t: any(w in t["name"] for w in low))):
        a_, seg = max((t["last"]["tip"], t["name"]) for t in rows if t["carry"] and pick(t))
        print(f"판을 든 동안 가장 큰 가속, {nm}: {a_:.1f} m/s² ({seg})")
    out = ROOT / "logs" / "drive_v5.csv"
    out.parent.mkdir(exist_ok=True)
    with open(out, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["side", "seed", "segment", "slow", "sec", "new_sec"] + [f"{p}_{j}" for p in ("still_Nm", "first_Nm", "slowed_Nm")
                                                                           for j in robots.R.joints])
        for t in rows:
            w.writerow([t["side"], t["seed"], t["name"], f"{t['slow']:.2f}", f"{t['sec']:.2f}", f"{t['new_sec']:.2f}"]
                       + [f"{x:.1f}" for x in (*t["last"]["still"], *t["first"]["force"], *t["last"]["force"])])
    plt.rcParams["font.family"], plt.rcParams["axes.unicode_minus"] = pick_font(), False
    fig, axes = plt.subplots(1, 3, figsize=(11, 4.6), layout="constrained")
    cap = {1: 560, 2: 322, 3: 44}
    for ax, k in zip(axes, (1, 2, 3)):
        vals = [still[k], first[k], last[k], ext[k]]
        ax.bar(["멈춤", "가속\n(처음)", "가속\n(늦춘 뒤)", "수평으로\n뻗음*"], vals, color=["#4C78A8", "#F2A541", "#59A14F", "#C9CDD2"])
        for i, x in enumerate(vals):
            ax.text(i, x, f"{x:.0f}", ha="center", va="bottom")
        ax.axhline(LIMIT[k], color="#C0392B", lw=1.5)
        ax.axhline(cap[k], color="#C0392B", lw=1.5, ls="--")
        ax.text(3.45, LIMIT[k], f"한계 {LIMIT[k]:.0f}", color="#C0392B", ha="right", va="bottom")
        ax.text(3.45, cap[k], f"제한 {cap[k]}", color="#C0392B", ha="right", va="bottom")
        ax.set_ylim(0, LIMIT[k] * 1.15)
        ax.set_title(robots.R.ko[k])
    axes[0].set_ylabel("관절 힘 (N·m)")
    fig.suptitle("P3020 관절 힘: 양쪽 통로 6장 작업에서 가장 큰 값 (* 작업에서는 쓰지 않는 자세)")
    img = ROOT / "docs" / "day07" / "img" / "drive_torque_v1.png"
    img.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(img, dpi=110)
    print("\n저장:", out.relative_to(ROOT), "·", img.relative_to(ROOT))


if __name__ == "__main__":
    main()
