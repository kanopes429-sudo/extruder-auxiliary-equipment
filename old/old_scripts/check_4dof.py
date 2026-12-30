"""판을 든 채 집게 기둥을 수직으로 두면 6축 중 몇 개가 독립으로 움직이는지 확인 (기구 설계서 6장 근거).

    uv run python scripts/check_4dof.py

UR20 공개 DH 값으로 손끝 자세를 계산한다 (MuJoCo 없이 numpy 만 씀).
확인 1: 손목2와 '어깨 들기 + 팔꿈치 + 손목1' 합을 1° 간격으로 모두 바꿔, 도구 축이 아래로 수직이 되는 조합을 찾는다.
        (어깨 들기·팔꿈치·손목1 축은 서로 평행이라 도구 방향은 세 값의 합에만 따른다. 어깨 회전은 수직축이라 기울기와 무관)
확인 2: 손목2 = -90°, 손목1 = -90° - 어깨 들기 - 팔꿈치 로 두고 무작위 자세에서 늘 수직인지.
확인 3: 그때 판 방향(도구 x축의 수평 방향)이 '어깨 회전 - 손목3' 에만 따르는지 → 손목3도 판 방향과 어깨 회전으로 정해짐.
출력: 터미널, logs/check_4dof.csv (확인 1의 수직 조합)
"""
import csv
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
D = [0.2363, 0, 0, 0.2010, 0.1593, 0.1543]          # UR20 공개 DH 값 m
A = [0, -0.8620, -0.7287, 0, 0, 0]
ALPHA = [np.pi / 2, 0, 0, np.pi / 2, -np.pi / 2, 0]
TILT_OK = 0.5                                        # 수직으로 보는 기울기 °


def fk(q):
    """관절값 6개 → 도구 끝 4×4 변환"""
    T = np.eye(4)
    for i in range(6):
        ct, st, ca, sa = np.cos(q[i]), np.sin(q[i]), np.cos(ALPHA[i]), np.sin(ALPHA[i])
        T = T @ np.array([[ct, -st * ca, st * sa, A[i] * ct],
                          [st, ct * ca, -ct * sa, A[i] * st],
                          [0, sa, ca, D[i]],
                          [0, 0, 0, 1]])
    return T


def tilt_deg(T):
    """도구 축(z)과 아래 방향 사이 각도"""
    return float(np.degrees(np.arccos(np.clip(-T[2, 2], -1.0, 1.0))))


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def main():
    # 확인 1
    grid = np.arange(-180.0, 180.0, 1.0)
    found = []
    for s in grid:
        for w2 in grid:
            t = tilt_deg(fk(np.radians([0, 0, 0, s, w2, 0])))
            if t < TILT_OK:
                found.append((s, w2, t))
    combos = sorted({(round(s), round(w2)) for s, w2, _ in found})
    print(f"[확인 1] 조합 {len(grid) ** 2}개 중 도구가 아래로 수직({TILT_OK}° 안)인 것")
    for s, w2 in combos:
        print(f"    어깨 들기 + 팔꿈치 + 손목1 = {s:+.0f}°, 손목2 = {w2:+.0f}°")

    # 확인 2·3
    rng = np.random.default_rng(0)
    tilts, rel = [], []
    for _ in range(2000):
        q = rng.uniform(-np.pi, np.pi, 6)
        q[4] = -np.pi / 2
        q[3] = -np.pi / 2 - q[1] - q[2]
        T = fk(q)
        tilts.append(tilt_deg(T))
        heading = np.degrees(np.arctan2(T[1, 0], T[0, 0]))
        rel.append(wrap(heading - np.degrees(q[0] - q[5])))
    spread = float(np.ptp(np.unwrap(np.radians(rel))) * 180 / np.pi)
    print(f"[확인 2] 손목2 = -90°, 손목1 = -90° - 어깨 들기 - 팔꿈치, 무작위 자세 2000개: 최대 기울기 {max(tilts):.1e}°")
    print(f"[확인 3] 판 방향 - (어깨 회전 - 손목3) 의 흩어짐: {spread:.1e}° (0 이면 손목3 = 어깨 회전 - 판 방향 + 상수)")

    ok = len(combos) == 2 and max(tilts) < 1e-3 and spread < 1e-3
    print("결론:", "기둥 수직 조건에서 손목2는 고정, 손목1·손목3은 다른 관절에 따라 정해짐 → 독립 자유도 4개"
          if ok else "예상과 다름 — 결과를 확인하세요")

    out = ROOT / "old_logs" / "check_4dof.csv"
    out.parent.mkdir(exist_ok=True)
    with open(out, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["lift_elbow_wrist1_sum_deg", "wrist2_deg", "tilt_deg"])
        for s, w2, t in found:
            w.writerow([f"{s:.0f}", f"{w2:.0f}", f"{t:.4f}"])
    print("저장:", out)


if __name__ == "__main__":
    main()
