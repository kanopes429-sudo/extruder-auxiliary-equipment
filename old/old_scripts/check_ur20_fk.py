"""UR20 근사 모델 확인: 모델(ur20.xml)로 계산한 손끝 위치가 공개 DH 값으로 계산한 위치와 같은지.

MuJoCo 없이 numpy 만으로 돈다. 같은 방법으로 Menagerie UR10e 도 확인해서, 비교 방법 자체가 맞는지 함께 본다.

    uv run python scripts/check_ur20_fk.py
"""
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PI = np.pi
DH = {
    "ur20": [(0, 0.2363, PI / 2), (-0.8620, 0, 0), (-0.7287, 0, 0), (0, 0.2010, PI / 2), (0, 0.1593, -PI / 2), (0, 0.1543, 0)],
    "ur10e": [(0, 0.1807, PI / 2), (-0.6127, 0, 0), (-0.57155, 0, 0), (0, 0.17415, PI / 2), (0, 0.11985, -PI / 2), (0, 0.11655, 0)],
}


def qmat(q):
    q = np.asarray(q, float)
    q = q / np.linalg.norm(q)
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def axrot(a, t):
    a = np.asarray(a, float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(t) * k + (1 - np.cos(t)) * k @ k


def tf(R=None, p=(0, 0, 0)):
    m = np.eye(4)
    if R is not None:
        m[:3, :3] = R
    m[:3, 3] = p
    return m


def nums(s, default):
    return [float(x) for x in s.split()] if s else default


def mjcf_chain(path):
    """worldbody 의 첫 몸체부터 attachment_site 까지: [(pos, quat, 관절 축 또는 None)], (site pos, quat)"""
    root = ET.parse(path).getroot()
    default_axis = [0, 1, 0]                      # UR 모델 기본 관절 축
    body = root.find("worldbody").find("body")
    chain = []
    while body is not None:
        j = body.find("joint")
        axis = nums(j.get("axis"), default_axis) if j is not None else None
        chain.append((nums(body.get("pos"), [0, 0, 0]), nums(body.get("quat"), [1, 0, 0, 0]), axis))
        site = body.find("site[@name='attachment_site']")
        if site is not None:
            return chain, (nums(site.get("pos"), [0, 0, 0]), nums(site.get("quat"), [1, 0, 0, 0]))
        body = body.find("body")
    raise SystemExit("attachment_site 를 못 찾음")


def fk_model(chain, site, q):
    m, k = np.eye(4), 0
    for pos, quat, axis in chain:
        m = m @ tf(qmat(quat), pos)
        if axis is not None:
            m = m @ tf(axrot(axis, q[k]))
            k += 1
    return (m @ tf(qmat(site[1]), site[0]))[:3, 3]


def fk_dh(dh, q):
    m = np.eye(4)
    for (a, d, al), t in zip(dh, q):
        m = m @ tf(axrot([0, 0, 1], t)) @ tf(p=(0, 0, d)) @ tf(p=(a, 0, 0)) @ tf(axrot([1, 0, 0], al))
    return m[:3, 3]


def check(name, path, site_fix=None):
    chain, site = mjcf_chain(path)
    if site_fix is not None:                      # Menagerie UR10e 는 손끝 위치를 0.1 로 둬서 DH(0.11655)에 맞춰 비교
        site = ([0, site_fix, 0], site[1])
    rng = np.random.default_rng(0)
    err = max(np.linalg.norm(fk_model(chain, site, q) - fk_dh(DH[name], q))
              for q in (rng.uniform(-PI, PI, 6) for _ in range(200)))
    # 팔을 쭉 폈을 때 어깨 축에서 손목 중심까지 수평 거리 (팔 길이 확인용)
    stretch = abs(DH[name][1][0]) + abs(DH[name][2][0])
    print(f"{name:<6} 손끝 위치 차이 최대 {err * 1000:.2f} mm (자세 200개)   위팔+아래팔 {stretch:.3f} m")
    return err


def main():
    e10 = check("ur10e", ROOT / "old_models" / "ur10e" / "ur10e.xml", site_fix=0.11655)
    e20 = check("ur20", ROOT / "old_models" / "ur20" / "ur20.xml")
    print("\n판정:", "비교 방법 정상 (UR10e 1mm 안), " if e10 < 1.5e-3 else "비교 방법 확인 필요, ",
          "UR20 모델이 DH 값과 일치" if e20 < 1e-3 else "UR20 모델 확인 필요")


if __name__ == "__main__":
    main()
