"""일반화 확인: 카트 위치와 판 무게를 바꿔 가며 같은 코드로 경로를 만들고 결과를 한 표로 본다.
사람이 경로를 손대지 않아도 조건이 바뀌면 알아서 좋은 경로가 나오는지 확인하는 용도.

    uv run python scripts/sweep.py                       # 손끝 공간 최적화(task), 판 2장(P1·P2)
    uv run python scripts/sweep.py --plates all          # 판 6장 전부 (오래 걸림)
    uv run python scripts/sweep.py --motions task,rule   # 움직임 방식 비교도 함께

조건
    카트 위치: 기준 / x ±10cm / y ±10cm   (판 무게는 두께대로)
    판 무게  : 3.3 / 13.2 / 16.5 / 20kg   (카트는 기준 위치, 모든 판을 이 무게로)
출력: 터미널 표, logs/sweep_<버전>_<통로>.csv
"""
import argparse
import csv
import time

import plan_path as pp
from check_reach import ROOT

CARTS = [(0.0, 0.0), (0.10, 0.0), (-0.10, 0.0), (0.0, 0.10), (0.0, -0.10)]
PAYLOADS = [3.3, 13.2, 16.5, 20.0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--version", default="v2")
    ap.add_argument("--side", default="right", choices=["right", "left"])
    ap.add_argument("--motions", default="task", help="쉼표로: task,opt,rule,rrt")
    ap.add_argument("--plates", default="2", help="2 = P1·P2 만 (빠름), all = 6장")
    a = ap.parse_args()
    cases = [(f"카트 {dx:+.1f},{dy:+.1f}", dict(cart_dx=dx, cart_dy=dy)) for dx, dy in CARTS]
    cases += [(f"무게 {w:g}kg", dict(payload=w)) for w in PAYLOADS]
    rows = []
    t_all = time.time()
    for motion in a.motions.split(","):
        for label, kw in cases:
            r = pp.run_case(a.version, a.side, motion, plan=None if a.plates == "all" else _two(a.version, a.side),
                            tag=f"sweep-{motion}", quiet=True, write_logs=False, **kw)
            s = r["summary"]
            rows.append(dict(motion=motion, case=label, **s))
    print(f"\n일반화 확인 ({a.version} {a.side}, 판 {'6장' if a.plates == 'all' else 'P1·P2'}, 전체 {time.time() - t_all:.0f}초)")
    hdr = (f"{'방식':<5}{'조건':<16}{'OK 구간':>8}{'겹침':>5}{'무작위':>6}{'이동 합°':>9}{'든 채 이동°':>11}"
           f"{'손목 이동°':>10}{'어깨 든 채 N·m':>14}{'팔꿈치 든 채':>12}{'기울기°':>8}{'계산 s':>7}")
    print(hdr)
    for r in rows:
        tilt = "-" if r["tilt_max"] != r["tilt_max"] else f"{r['tilt_max']:.1f}"
        print(f"{r['motion']:<5}{r['case']:<16}{str(r['segments_ok']) + '/' + str(r['segments']):>8}{r['hits']:>5}"
              f"{r['fallbacks']:>6}{r['travel']:>9.0f}{r['carry_travel']:>11.0f}{r['wrist_travel']:>10.0f}"
              f"{r['lift_carry_tau']:>14.0f}{r['elbow_carry_tau']:>12.0f}{tilt:>8}{r['seconds']:>7.0f}")
    out = ROOT / "old_logs" / f"sweep_{a.version}_{a.side}.csv"
    with open(out, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"저장: {out.relative_to(ROOT)}")


def _two(version, side):
    """기본 작업 순서에서 앞의 두 판만"""
    import json
    spec = json.loads((ROOT / "old_scenes" / f"targets_{version}_{side}.json").read_text(encoding="utf-8"))["path"]
    return ",".join(spec["plan"].split(",")[:2])


if __name__ == "__main__":
    main()
