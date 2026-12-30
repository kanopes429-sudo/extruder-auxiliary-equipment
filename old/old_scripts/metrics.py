"""관절별 이동량·부하 지표 (피드백 3: 불필요한 움직임으로 관절이 부하를 받는지 숫자로 보기).

plan_path.py 가 경로를 만든 뒤 자동으로 부른다. 1회 작업(판 여러 장) 전체에 대해 관절마다
    이동 합     : 관절이 돈 각도를 모두 더한 값 (°). 같은 일을 하는데 크면 불필요한 움직임이 많다는 뜻
    방향 바뀜   : 도는 방향이 바뀐 횟수
    떨림        : 2° 보다 작게 움직였다가 다시 방향이 바뀐 횟수 (작은 왕복)
    평균·최대 토크: 무게(팔 + 집게 + 들고 있는 판)를 버티는 데 드는 관절 힘 (N·m, 멈춰 있다고 보고 계산)
    한계 대비   : 최대 토크 / 모델의 관절 힘 한계 (UR20 은 추정값이라 참고용)
    일          : Σ |토크| × |돈 각도| (J). 관절이 실제로 한 일의 대략값
판 무게: v2 는 강철 30 × 20cm 판에서 유로·구멍으로 30% 빠진다고 보고, v3 는 현장 정보(두께 1cm 당 약 4kg)로 두께에서 계산한다.

    uv run python scripts/metrics.py --compare        # logs/metrics_compare.csv 의 기록을 이름(tag)별로 비교
"""
import argparse
import csv
from pathlib import Path

import numpy as np

import robots

ROOT = Path(__file__).resolve().parents[1]
# 관절 이름(영문·한글)은 로봇마다 다르다 → robots.R.joints, robots.R.ko
STEEL, SOLID = 7850.0, 0.70         # kg/m³, 유로·구멍을 뺀 비율
JITTER = np.radians(2.0)
PAYLOAD = None                      # 값을 넣으면 모든 판 무게를 이 값(kg)으로 (일반화 시험용)
KG_PER_CM = None                    # 값이 있으면 판 무게 = 두께(cm) × 이 값 (v3: 현장 정보, 두께 1cm 당 약 4kg)


def plate_mass(th):
    if PAYLOAD is not None:
        return float(PAYLOAD)
    if KG_PER_CM:
        return KG_PER_CM * th * 100
    return STEEL * 0.30 * 0.20 * th * SOLID


def count_moves(dq):
    """한 관절의 칸별 변화량 → (방향 바뀜, 떨림)"""
    runs, cur, amp = [], 0, 0.0
    for v in dq:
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
    return max(0, len(runs) - 1), sum(1 for a in runs[1:-1] if a < JITTER)


def compute(m, d, qadr, dadr, job):
    """프레임마다 중력 토크를 계산 (들고 있는 판 무게는 World.apply 가 집게에 더해 둠)"""
    import mujoco
    W = job.W
    lim = np.full(robots.R.n, np.nan)
    for a in range(m.nu):
        j = m.actuator_trnid[a, 0]
        for k, jn in enumerate(robots.R.joints):
            if j == m.joint(jn).id and m.actuator_forcelimited[a]:
                lim[k] = m.actuator_forcerange[a, 1]
    sid = m.site("tip").id
    zd, zp = np.array(job.spec["die_R"])[:, 2], np.array(job.spec["place_R"])[:, 2]
    ref = zd if np.allclose(zd, zp) else None
    qs, taus, carry, tilt, last = [], [], [], [], None
    for q, st, _ in job.frames:
        key = (st["carry"], tuple(st["removed"]), tuple(st["placed"]))
        if key != last:
            W.apply(st)
            last = key
        d.qpos[:] = 0
        d.qpos[qadr] = q
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        qs.append(np.array(q))
        taus.append(d.qfrc_bias[dadr].copy())
        carry.append(st["carry"] is not None)
        if st["carry"] is not None and ref is not None and not st.get("laying"):
            z = d.site_xmat[sid].reshape(3, 3)[:, 2]
            tilt.append(np.degrees(np.arccos(np.clip(z @ ref, -1, 1))))
    W.apply(dict(removed=[], carry=None, placed={}))
    qs, taus, carry = np.array(qs), np.abs(np.array(taus)), np.array(carry)
    dq = np.diff(qs, axis=0)
    cmask = carry[1:] & carry[:-1]                      # 판을 든 채 움직인 칸
    rows = []
    for k in range(robots.R.n):
        rev, jit = count_moves(dq[:, k])
        tmax = float(taus[:, k].max())
        rows.append(dict(joint=robots.R.ko[k], travel_deg=float(np.degrees(np.abs(dq[:, k]).sum())), reversals=rev,
                         jitter=jit, tau_mean=float(taus[:, k].mean()), tau_max=tmax,
                         tau_pct=100 * tmax / lim[k] if lim[k] == lim[k] else float("nan"),
                         work_J=float((taus[1:, k] * np.abs(dq[:, k])).sum()),
                         carry_travel_deg=float(np.degrees(np.abs(dq[cmask, k]).sum())),
                         carry_tau_mean=float(taus[carry, k].mean()) if carry.any() else 0.0))
    extra = dict(frames=len(qs), carry_frames=int(carry.sum()), tilt_max=float(max(tilt)) if tilt else float("nan"))
    return rows, extra


def report(m, d, qadr, dadr, job, version, side, tag, quiet=False, write=True):
    rows, ex = compute(m, d, qadr, dadr, job)
    n = ex["frames"]
    segs = job.segs
    n_ok = sum(1 for sg in segs if not (sg["miss"] or sg["bad"] or sg["kind"] == "계획 실패"))
    if not quiet:
        print(f"\n관절별 이동량·부하  ({tag}, 프레임 {n}개 중 판을 든 프레임 {ex['carry_frames']}개)")
        print(f"{'관절':<8}{'이동 합 °':>10}{'든 채 이동 °':>12}{'방향 바뀜':>9}{'떨림':>6}{'평균 토크':>10}"
              f"{'든 채 평균':>10}{'최대 토크':>10}{'한계 대비':>9}{'일 J':>9}")
        for r in rows:
            pct = "-" if r["tau_pct"] != r["tau_pct"] else f"{r['tau_pct']:.0f}%"
            print(f"{r['joint']:<8}{r['travel_deg']:>10.0f}{r['carry_travel_deg']:>12.0f}{r['reversals']:>9}{r['jitter']:>6}"
                  f"{r['tau_mean']:>10.1f}{r['carry_tau_mean']:>10.1f}{r['tau_max']:>10.1f}{pct:>9}{r['work_J']:>9.0f}")
        print(f"{'합계':<8}{sum(r['travel_deg'] for r in rows):>10.0f}{sum(r['carry_travel_deg'] for r in rows):>12.0f}"
              f"{sum(r['reversals'] for r in rows):>9}{sum(r['jitter'] for r in rows):>6}{'':>40}{sum(r['work_J'] for r in rows):>9.0f}")
        if ex["tilt_max"] == ex["tilt_max"]:
            print(f"판을 든 동안 기둥 기울기 최대 {ex['tilt_max']:.1f}°")
    if write:
        (ROOT / "old_logs").mkdir(exist_ok=True)
        path = ROOT / "old_logs" / "metrics_compare.csv"
        header = ["tag", "version", "side", "joint", "travel_deg", "reversals", "jitter", "tau_mean_Nm",
                  "tau_max_Nm", "tau_max_pct", "work_J", "frames", "segments", "segments_ok",
                  "carry_travel_deg", "carry_tau_mean_Nm", "carry_tilt_max_deg"]
        if path.exists():                               # 예전 형식(칸이 적은) 파일이면 칸을 맞춰 다시 씀
            old = list(csv.reader(open(path, encoding="utf-8-sig")))
            if old and old[0] != header:
                with open(path, "w", newline="", encoding="utf-8-sig") as f:
                    w = csv.writer(f)
                    w.writerow(header)
                    for row in old[1:]:
                        w.writerow(row + [""] * (len(header) - len(row)))
        new = not path.exists()
        with open(path, "a", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            if new:
                w.writerow(header)
            for r in rows:
                w.writerow([tag, version, side, r["joint"], f"{r['travel_deg']:.1f}", r["reversals"], r["jitter"],
                            f"{r['tau_mean']:.2f}", f"{r['tau_max']:.2f}", f"{r['tau_pct']:.1f}", f"{r['work_J']:.1f}",
                            n, len(segs), n_ok, f"{r['carry_travel_deg']:.1f}", f"{r['carry_tau_mean']:.2f}",
                            f"{ex['tilt_max']:.2f}"])
        if not quiet:
            print(f"지표 저장: {(path.relative_to(ROOT))} (이름: {tag})")
    by = {r["joint"]: r for r in rows}
    return dict(travel=sum(r["travel_deg"] for r in rows), carry_travel=sum(r["carry_travel_deg"] for r in rows),
                work=sum(r["work_J"] for r in rows), lift_carry_tau=by["어깨 들기"]["carry_tau_mean"],
                elbow_carry_tau=by["팔꿈치"]["carry_tau_mean"], lift_tau_max=by["어깨 들기"]["tau_max"],
                tilt_max=ex["tilt_max"], wrist_travel=sum(r["travel_deg"] for r in rows if r["joint"].startswith("손목")))


def compare():
    path = ROOT / "old_logs" / "metrics_compare.csv"
    if not path.exists():
        raise SystemExit("logs/metrics_compare.csv 가 없습니다. plan_path.py 를 먼저 실행하세요.")
    data = {}
    for r in csv.DictReader(open(path, encoding="utf-8-sig")):
        key = (r["tag"], r["version"], r["side"])
        data.setdefault(key, {})[r["joint"]] = r          # 같은 이름이면 마지막 기록
    keys = list(data)
    joints = list(dict.fromkeys(j for k in keys for j in data[k]))   # 로봇마다 관절이 달라 기록에 있는 순서대로
    print(f"{'관절':<8}" + "".join(f"{k[0] + ' ' + k[1]:>22}" for k in keys))
    for label, col, fmt in (("이동 합 °", "travel_deg", "{:.0f}"), ("든 채 이동 °", "carry_travel_deg", "{:.0f}"),
                            ("든 채 평균 토크", "carry_tau_mean_Nm", "{:.0f}"), ("방향 바뀜", "reversals", "{}"),
                            ("떨림", "jitter", "{}"), ("최대 토크", "tau_max_Nm", "{:.0f}"), ("일 J", "work_J", "{:.0f}")):
        print(f"\n[{label}]")
        for j in joints:
            vals = [data[k].get(j, {}).get(col, "") for k in keys]
            print(f"{j:<8}" + "".join(f"{(fmt.format(float(v)) if col != 'reversals' and col != 'jitter' else v):>22}" if v else f"{'-':>22}" for v in vals))
    print("\n[구간]")
    print(f"{'':<8}" + "".join(f"{(data[k][next(iter(data[k]))]['segments_ok'] + '/' + data[k][next(iter(data[k]))]['segments'] + ' OK'):>22}" for k in keys))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--compare", action="store_true")
    a = ap.parse_args()
    if a.compare:
        compare()
    else:
        print(__doc__)
