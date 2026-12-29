"""라이다 2대가 지금 작업 경로(장면 v5)에서 사람과 놓을 자리를 보는지 확인한다. 저장된 경로를 쓰므로 길은 다시 찾지 않는다.

    uv run python scripts/lidar_check.py            # 양쪽 통로, seed 3 (6장을 모두 놓는 경우)
1) 사람: 작업자 상자(0.30 × 0.40 × 1.70m)를 설 수 있는 자리마다 세우고, 팔에서 1.5m 안인데 광선이 3개보다 적게 닿는 때를 센다
2) 놓을 자리: 판을 든 채 자리 위에 왔을 때, 판이 누울 바닥(0.20 × 0.30m)이 라이다에 얼마나 보이는지 잰다
가정: 옆 360° 1° 간격, 위아래 2° 간격. 위아래 시야각은 두 가지로 본다. 사람인지 구별하는 처리는 하지 않는다 (닿는지만 본다)
"""
import argparse
import contextlib
import io

import mujoco
import numpy as np

import build_scene as bs
import plan_path as pp

HALF = np.array([0.15, 0.20, 0.85])
VIEWS = ((-52, 7), (-60, 30))
FAR, NEED, NEAR = 8.0, 3, 1.5     # 보는 거리 m, 감지로 볼 광선 수, 사람을 봐야 하는 팔과의 거리 m


def beams(low, high):
    a, e = np.meshgrid(np.radians(np.arange(0, 360, 1.0)), np.radians(np.arange(low, high + 0.1, 2.0)))
    return np.c_[(np.cos(e) * np.cos(a)).ravel(), (np.cos(e) * np.sin(a)).ravel(), np.sin(e).ravel()]


def depth(m, d, o, dirs):
    """방향마다 가장 가까운 것까지의 거리"""
    gid, out = np.zeros(len(dirs), np.int32), np.zeros(len(dirs))
    args = [m, d, o, dirs.ravel(), None, 1, -1, gid, out]
    try:
        mujoco.mj_multiRay(*args, len(dirs), FAR)
    except TypeError:                                        # 버전에 따라 인자가 하나 더 있음
        mujoco.mj_multiRay(*args, None, len(dirs), FAR)
    return np.where(out < 0, FAR, out)


def on_worker(o, dirs, xy):
    """자리마다 작업자 상자에 닿는 광선 번호와 거리"""
    inv, out = 1 / np.where(np.abs(dirs) < 1e-12, 1e-12, dirs), []
    for x, y in xy:
        c = np.array([x, y, HALF[2]]) - o
        a, b = (c - HALF) * inv, (c + HALF) * inv
        t0, t1 = np.maximum(np.minimum(a, b).max(1), 0), np.maximum(a, b).min(1)
        k = np.where((t1 >= t0) & (t0 < FAR))[0]
        out.append((k, t0[k]))
    return out


def standing(m, s):
    """작업자가 설 수 있는 자리 (10cm 간격). 라인 뒤에 가려 팔이 닿지 않는 반대편은 뺀다"""
    solid = [m.geom(n).id for n in ("extruder", "downstream", "cart", "neighbor_A", "neighbor_B")]
    xy = np.array([(x, y) for x in np.round(np.arange(-1.5, 2.31, 0.1), 2) for y in np.round(np.arange(-1.75, 1.76, 0.1), 2)
                   if all(abs(x - m.geom_pos[g][0]) >= HALF[0] + m.geom_size[g][0] - 1e-9 or
                          abs(y - m.geom_pos[g][1]) >= HALF[1] + m.geom_size[g][1] - 1e-9 for g in solid)])
    far = xy[:, 1] * -s
    return xy, (far > 0.40) & ((xy[:, 0] > bs.STACK + bs.VERSIONS["v5"]["gap"] + 0.12) | (xy[:, 0] < -0.35))


def check(side, seed, every):
    with contextlib.redirect_stdout(io.StringIO()):
        job = pp.run_case("v5", side, "task", seed=seed, quiet=True, write_logs=False)["job"]
    m, d, s = job.m, job.d, -1 if side == "right" else 1
    xy, behind = standing(m, s)
    wk, lid = m.geom("worker").id, [m.geom(f"lidar{k}").id for k in (1, 2)]
    arm = [g for g in range(m.ngeom) if job.ck.mount != m.geom_bodyid[g] and m.body_rootid[m.geom_bodyid[g]] == job.ck.mount]
    mujoco.mj_forward(m, d)
    eyes = [d.site(f"lidar{k}").xpos.copy() for k in (1, 2)]
    rays = [beams(*v) for v in VIEWS]
    body = [[on_worker(o, r, xy) for o in eyes] for r in rays]
    ways = ("둘 다", "1번만", "2번만")
    missed = {(v, w): set() for v in range(len(VIEWS)) for w in range(3)}

    def look(q, st):
        job.W.apply(st)
        d.qpos[:] = 0
        d.qpos[job.ik[0]] = q
        mujoco.mj_forward(m, d)
        m.geom_rgba[wk, 3] = 0
        out = []
        for r in rays:
            row = []
            for o, g in zip(eyes, lid):
                m.geom_rgba[g, 3] = 0                        # 자기 몸체에 막히지 않게
                row.append(depth(m, d, o, r))
                m.geom_rgba[g, 3] = 1
            out.append(row)
        return out

    frames = job.frames[::every]
    for q, st, _ in frames:
        deep = look(q, st)
        shown = [g for g in arm if m.geom_rgba[g, 3] > 0]
        lying = [m.geom(n).id for n in st["placed"]]
        for v in range(len(VIEWS)):
            seen = np.array([[(deep[v][e][k] > t).sum() >= NEED for k, t in body[v][e]] for e in (0, 1)])
            for w, ok in enumerate((seen.any(0), seen[0], seen[1])):
                for i in np.where(~ok & ~behind)[0]:
                    if i in missed[v, w]:
                        continue
                    if any((np.abs(xy[i] - d.geom_xpos[g][:2]) < HALF[:2] + 0.12).all() for g in lying):
                        continue                             # 놓인 판 위에는 서지 않는다
                    d.geom_xpos[wk] = [*xy[i], HALF[2]]
                    if min(mujoco.mj_geomDistance(m, d, g, wk, NEAR, None) for g in shown) < NEAR:
                        missed[v, w].add(int(i))
    print(f"\n{side}: 설 수 있는 자리 {len(xy)}곳 (라인 뒤 {int(behind.sum())}곳은 뺌), 자세 {len(frames)}개")
    for v, (lo, hi) in enumerate(VIEWS):
        print(f"  시야각 {lo}~{hi}°: 한 번이라도 놓친 자리  " + ", ".join(f"{n} {len(missed[v, w])}곳" for w, n in enumerate(ways)))
        if missed[v, 0]:
            print("    놓친 자리:", [tuple(map(float, xy[i])) for i in sorted(missed[v, 0])][:12])

    # 2) 든 판이 놓을 자리를 가리는가
    for si, sg in enumerate(job.segs):
        if not sg["name"].endswith(("자리 위로", "무게 재기")):
            continue
        plate, slot = sg["name"].split()[0].split("→")
        final = next(x["name"] for x in job.segs if x["name"].startswith(plate) and x["name"].endswith("자리 위로")).split()[0].split("→")[1]
        q, st, _ = [f for f in job.frames if f[2] == si][-1]
        x, y = job.spot(final)
        a = job.lay_yaw(x, y)
        u, w = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
        pts = [np.array([*(np.array([x, y]) + i * u + j * w), 0.003]) for i in np.linspace(-0.1, 0.1, 5) for j in np.linspace(-0.15, 0.15, 7)]
        look(q, st)
        gid, rate = np.zeros(1, np.int32), []
        for lo, hi in VIEWS:
            n = 0
            for p in pts:
                for o, g in zip(eyes, lid):
                    v = p - o
                    dist = np.linalg.norm(v)
                    if not lo <= np.degrees(np.arcsin(v[2] / dist)) <= hi:
                        continue
                    m.geom_rgba[g, 3] = 0
                    args = (m, d, o, v / dist, None, 1, -1, gid)
                    try:
                        t = mujoco.mj_ray(*args)
                    except TypeError:
                        t = mujoco.mj_ray(*args, None)
                    m.geom_rgba[g, 3] = 1
                    if t < 0 or t > dist - 0.06:             # 먼저 놓은 판에 기댈 자리는 그 판이 보여도 본 것으로 친다
                        n += 1
                        break
            rate.append(100 * n / len(pts))
        print(f"  {plate} {'옮기기 전 ' if sg['name'].endswith('무게 재기') else '자리 위에서'}: 놓을 자리가 보이는 비율 " + " / ".join(f"{r:.0f}%" for r in rate))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--every", type=int, default=20, help="몇 칸마다 볼지 (20칸 = 0.4초)")
    a = ap.parse_args()
    for side in ("right", "left"):
        check(side, a.seed, a.every)


if __name__ == "__main__":
    main()
