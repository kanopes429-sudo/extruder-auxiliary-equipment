"""관절별 이동량·부하 지표 (피드백 3: 불필요한 움직임으로 관절이 부하를 받는지 숫자로 보기).

plan_path.py 가 경로를 만든 뒤 자동으로 부른다. 1회 작업(판 여러 장) 전체에 대해 관절마다
    이동 합     : 관절이 돈 각도를 모두 더한 값 (°). 같은 일을 하는데 크면 불필요한 움직임이 많다는 뜻
    방향 바뀜   : 도는 방향이 바뀐 횟수
    떨림        : 2° 보다 작게 움직였다가 다시 방향이 바뀐 횟수 (작은 왕복)
    평균·최대 토크: 무게(팔 + 집게 + 들고 있는 판)를 버티는 데 드는 관절 힘 (N·m, 멈춰 있다고 보고 계산)
    한계 대비   : 최대 토크 / 모델의 관절 힘 한계
    일          : Σ |토크| × |돈 각도| (J). 관절이 실제로 한 일의 대략값
판 무게: 현장 정보(두께 1cm 당 약 4kg)로 두께에서 계산한다.
"""
import numpy as np

import robots
from kinematics import joint_limits, pose

JITTER = np.radians(2.0)
KG_PER_CM = None                    # 판 무게 = 두께(cm) × 이 값. targets json 의 plate_kg_per_cm 를 넣고 쓴다


def plate_mass(th):
    return KG_PER_CM * th * 100


def count_moves(dq, small=JITTER):
    """한 관절의 칸별 변화량 → (방향 바뀜, 떨림). 떨림 = small 보다 작게 움직였다가 다시 방향이 바뀐 횟수 (양끝은 뺌)"""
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
    return max(0, len(runs) - 1), sum(1 for a in runs[1:-1] if a < small)


def compute(m, d, qadr, dadr, job):
    """프레임마다 중력 토크를 계산 (들고 있는 판 무게는 World.apply 가 집게에 더해 둠)"""
    W = job.W
    lim = joint_limits(m, np.nan)
    sid = m.site("tip").id
    ref = np.array(job.spec["die_R"])[:, 2]
    qs, taus, carry, tilt, last = [], [], [], [], None
    for q, st, _ in job.frames:
        key = (st["carry"], tuple(st["removed"]), tuple(st["placed"]))
        if key != last:
            W.apply(st)
            last = key
        pose(m, d, qadr, q)
        qs.append(np.array(q))
        taus.append(d.qfrc_bias[dadr].copy())
        carry.append(st["carry"] is not None)
        if st["carry"] is not None and not st.get("laying"):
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


def report(m, d, qadr, dadr, job):
    """관절별 이동량과 부하를 표로 보여 준다"""
    rows, ex = compute(m, d, qadr, dadr, job)
    print(f"\n관절별 이동량·부하  (프레임 {ex['frames']}개 중 판을 든 프레임 {ex['carry_frames']}개)")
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
