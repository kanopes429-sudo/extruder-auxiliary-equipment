"""집게가 20kg 판을 놓치지 않으려면 패드 한쪽이 몇 N 으로 눌러야 하는지 구한다. 집게와 판만 계산한다 (전체 경로는 돌리지 않음).

    uv run python scripts/grip_check.py
상황의 가속은 drive_check.py 에서 나온 값: 옮길 때 3.7 m/s², 25° 기울여 내릴 때 2.9 m/s². 당겨 뺄 때는 100N (가정).
가속은 판이 턱에서 빠지는 쪽(뒤)으로 1초 동안 계속 걸린다고 본다 (실제보다 불리함).
0.3초 동안 서서히 조이고, 0.3초 동안 무게와 가속을 건다. 한순간에 조이면 판이 튕겨 결과가 틀린다.
"""
import mujoco
import numpy as np

import build_scene as bs
import metrics
from check_reach import ROOT
from drop_sim import G, Pile

CASES = (("세워서 멈춤", 0, 0.0, 0.0), ("옮길 때", 0, 3.7, 0.0), ("당겨 뺄 때", 0, 0.0, 100.0), ("25° 기울여 내릴 때", 25, 2.9, 0.0))
PLATE, RAMP, SEC = "P6", 0.3, 1.0
OK_MM, OK_DEG = 1.0, 1.0          # 이보다 적게 밀리고 적게 기울면 버틴 것으로 본다


def holds(scene, force, mu, deg, acc, pull):
    """이 힘과 마찰로 1초 동안 버티는가"""
    pile = Pile(scene, bs.PLATES, {n: metrics.plate_mass(t) for n, t in bs.PLATES}, (bs.PLATE_W, bs.PLATE_H))
    m, d = pile.m, pile.d
    m.opt.timestep, m.opt.noslip_iterations = 0.0005, 10
    m.geom_friction[:, 0] = mu
    hand, plate, r = m.body("hand").id, m.body(PLATE).id, np.radians(deg)
    p = np.array([0, 0, 5.0])
    d.qpos[pile._q("hand")] = [*p, 1, 0, 0, 0]
    d.mocap_pos[0], d.mocap_quat[0] = p, [1, 0, 0, 0]
    d.qpos[pile._q(PLATE)] = [pile.th[PLATE] / 2 + 0.0002, 0, p[2], 1, 0, 0, 0]
    for k in (0, 1):
        d.qpos[m.joint(f"pad{k}").qposadr[0]] = 0.002
    d.qvel[:], d.qacc_warmstart[:], d.time = 0, 0, 0.0
    start = None
    while d.time < 2 * RAMP + SEC:
        load = np.clip((d.time - RAMP) / RAMP, 0, 1)
        d.ctrl[:] = force * min(1.0, d.time / RAMP)
        m.opt.gravity[:] = [load * (G * np.sin(r) + acc), 0, -load * G * np.cos(r)]      # 집게에서 본 무게와 가속
        d.xfrc_applied[plate, 0] = load * pull
        mujoco.mj_step(m, d)
        if start is None and d.time >= RAMP:
            start = d.xpos[plate] - d.xpos[hand]
    moved = 1000 * np.linalg.norm(d.xpos[plate] - d.xpos[hand] - start)
    tilt = np.degrees(np.arccos(np.clip(d.xmat[plate].reshape(3, 3)[2, 2], -1, 1)))
    return moved < OK_MM and tilt < OK_DEG


def least(scene, mu, case):
    """버티는 가장 작은 힘 N (10N 단위로 올림)"""
    lo, hi = 50, 2500
    while hi - lo > 5:
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if holds(scene, mid, mu, *case[1:]) else (mid, hi)
    return int(np.ceil(hi / 10) * 10)


def main():
    metrics.KG_PER_CM = bs.VERSIONS["v5"]["plate_kg_per_cm"]
    scene = mujoco.MjModel.from_xml_path(str(ROOT / "old_scenes" / "scene_v5_right.xml"))
    print("20kg 판을 놓치지 않는 가장 작은 힘 (패드 한쪽, N)")
    print(f"{'마찰':<6}" + "".join(f"{c[0]:>16}" for c in CASES) + f"{'가장 큰 값':>12}{'× 2':>8}")
    for mu in (0.4, 0.3, 0.2):
        f = [least(scene, mu, c) for c in CASES]
        print(f"{mu:<6}" + "".join(f"{x:>18}" for x in f) + f"{max(f):>14}{2 * max(f):>9}")


if __name__ == "__main__":
    main()
