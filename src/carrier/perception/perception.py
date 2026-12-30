"""인식. 레이저 점과 물건, 놓을 자리를 찾는다.

실제라면 센서로 잴 위치를 장면의 값으로 대신한다. 장면에서 물건의 위치를 직접 읽는 파일은
이 파일과 판정에 쓰는 logger.summarize 뿐이다.

관련: docs/day09/software_day09_v1.md ③
"""

import copy
from dataclasses import dataclass

import mujoco
import numpy as np

from carrier.config import CONFIG
from carrier.control import arm             # scripts/ 를 불러올 수 있게 하는 것도 arm 이 한다
import plan_path  # noqa: E402
import plates  # noqa: E402
from collision import Checker  # noqa: E402
from kinematics import ray  # noqa: E402
from plates import THINNER  # noqa: E402
from see import ENOUGH  # noqa: E402

SET = CONFIG["perception"]

scene = None  # 장면 (carrier.io.sim 의 Scene). run.py 나 시험이 시작할 때 넣는다
_seen = None    # 아래 줄을 기억한 장면
_rows = []      # 놓은 물건의 줄 [[(장면의 이름, 자리)]]. scripts/place_rule.py 의 rows 와 같음


@dataclass
class Item:
    """가리킨 물건."""

    pos: tuple   # 가운데의 위치 x, y, z (m)
    quat: tuple  # 자세 쿼터니언 w, x, y, z
    size: tuple  # 크기: 두께, 폭, 높이 (mm)
    gap: float   # 앞의 틈 (m)


@dataclass
class Spot:
    """놓을 자리."""

    pos: tuple     # 자리 x, y (m)
    height: float  # 놓을 면의 높이 (m)
    yaw: float     # 놓는 방향 (rad)


def find_laser():
    """레이저 점을 찾는다. 장면에 둔 점의 위치로 대신한다.

    Returns:
        점의 위치 x, y, z (m). 없으면 None

    근거:
        docs/day05/functions_day05_v1.md F-02
    """
    return None if scene.laser is None else tuple(map(float, scene.laser))


def measure_item(point):
    """가리킨 물건을 잰다. 장면에 둔 물건의 위치와 크기로 대신한다.

    Args:
        point: 가리킨 점 x, y, z (m)

    Returns:
        Item (위치 m, 크기 mm). 물건이 없으면 None

    근거:
        docs/day05/functions_day05_v1.md F-04
    """
    m, pl = scene.model, plan_path.job_for(scene.model, scene.side, "see").W.pl
    back = np.array(plan_path.job_for(scene.model, scene.side, "see").back())
    hit = None
    for n, g in pl.ids.items():
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, m.geom_quat[g])
        local = R.reshape(3, 3).T @ (np.array(point) - m.geom_pos[g])
        if m.geom_contype[g] and np.linalg.norm(np.maximum(np.abs(local) - m.geom_size[g], 0)) <= SET["near_m"]:
            hit = n
    if hit is None:
        return None
    stack = [n for n, g in pl.ids.items() if m.geom_contype[g] and np.allclose(m.geom_pos[g], pl.pos0[n])]
    if hit in stack:                                       # 금형에 붙은 판이면 맨 앞 판
        hit = min(stack, key=lambda n: m.geom_pos[pl.ids[n]] @ back)
    g = pl.ids[hit]
    thick, wide, high = 2 * m.geom_size[g]
    pos, thick = m.geom_pos[g].copy(), thick + 2 * THINNER
    front = pos - back * (thick / 2 + 0.01)                # 볼트 머리 앞에서 잰다
    gaps = []
    for y in (-0.45, 0.0, 0.45):
        for z in (-0.45, 0.0, 0.45):
            t, _ = ray(m, scene.data, front + [0.0, y * wide, z * high], -back)
            gaps.append(t + 0.01 if t >= 0 else np.inf)
    size = tuple(round(1000 * float(x), 3) for x in (thick, wide, high))
    return Item(tuple(map(float, pos)), tuple(map(float, m.geom_quat[g])), size, float(min(gaps)))


def find_spot(item, point, weight):
    """구역 안에서 놓을 자리를 고르고, 95% 이상 보이는지 확인한다.

    Args:
        item: Item (위치 m, 크기 mm)
        point: 가리킨 점 x, y, z (m)
        weight: 무게 (kg)

    Returns:
        Spot (자리 m, 방향 rad). 놓을 자리가 없으면 None

    근거:
        docs/day05/functions_day05_v1.md F-03, F-05
    """
    global _rows, _seen
    if scene is not _seen:
        _seen, _rows = scene, []
    job = plan_path.job_for(scene.model, scene.side, "see")
    thing = plates.Item(tuple(item.pos), tuple(item.quat), tuple(item.size), item.gap)
    job.meet(thing, weight)
    ids, m = job.W.pl.ids, scene.model
    placed = {n: (m.geom_pos[ids[n]].copy(), m.geom_quat[ids[n]].copy()) for row in _rows for n, _ in row}
    job.st = dict(removed=list(placed), carry=None, placed=placed)
    job.pile.put(placed)
    job.W.apply(job.st)
    job.q, job.rows = job.ready_q.copy(), [list(row) for row in _rows]
    job.pointed = f"{point[0]}/{point[1]}"
    job.can_place = lambda x, s: arm.can_place(x, Spot(tuple(job.spot(s)), job.base, job.lay_yaw(*job.spot(s))), weight)
    job.reach_limit = lambda x: arm.reach_limit(x, weight)
    slot = job.choose_place(thing, job.pointed)
    if slot is None:
        return None
    points = job.floor_points(slot)
    job.place_arm(job.q)
    seen = job.lidar_sees(points)
    if seen.mean() < ENOUGH:                               # 라이다로 모자라면 내려다보는 자세에서 카메라로 본다
        _, look = job.look_pose(slot)
        if look is not None:
            job.place_arm(look[2])
            seen = seen | job.camera_sees(points)
    job.W.apply(job.st)
    if seen.mean() < ENOUGH:
        return None
    x, y = job.spot(slot)
    return Spot((x, y), float(job.base), float(job.lay_yaw(x, y)))


def is_clear(spot, path):
    """놓을 자리와 경로에 새로 들어온 것이 없는지 본다.

    Args:
        spot: Spot (자리 m, 방향 rad)
        path: Path (0.02초마다의 관절 각 rad)

    Returns:
        비어 있으면 True, 막혔으면 False

    근거:
        docs/day05/functions_day05_v1.md F-12, F-18
    """
    m, d = scene.model, scene.data
    job = plan_path.job_for(m, scene.side, "see")
    mine = set(job.W.pl.ids) | {"held"}                    # 판은 놓은 것이든 든 것이든 뺀다
    x, y = spot.pos
    u, w = np.array([np.cos(spot.yaw), np.sin(spot.yaw)]), np.array([-np.sin(spot.yaw), np.cos(spot.yaw)])
    for i in np.linspace(-0.1, 0.1, 5):                    # 자리의 바닥에서 위로
        for k in np.linspace(-0.15, 0.15, 7):
            t, g = ray(m, d, np.array([*(np.array([x, y]) + i * u + k * w), 0.003]), np.array([0.0, 0.0, 1.0]))
            robot = t >= 0 and m.body_rootid[m.geom_bodyid[g]] == job.ck.mount
            if 0 <= t < SET["over_m"] and not robot and m.geom(g).name.split("_")[0] not in mine:
                return False
    if path is not None:
        m2 = copy.copy(m)
        check = Checker(m2, mujoco.MjData(m2), job.ik[0], job.ck.mount)
        for q in path.q[::5]:                              # 0.1초마다. 실제로 겹칠 때만 막힌 것으로 본다
            _, _, bad = check.check(np.array(q), None, 0.0)
            if any(name.split("-", 1)[1] not in mine for name, _ in bad):
                return False
    return True


def is_placed(item, spot):
    """물건이 정한 자리에 놓였는지 본다. 장면에서 멈춘 위치로 대신한다.

    Args:
        item: Item (위치 m, 크기 mm)
        spot: Spot (자리 m, 방향 rad)

    Returns:
        정한 자리에 있으면 True, 아니면 False

    근거:
        docs/day05/functions_day05_v1.md F-21
    """
    global _rows, _seen
    if scene is not _seen:
        _seen, _rows = scene, []
    job = plan_path.job_for(scene.model, scene.side, "see")
    pl = job.W.pl
    name = pl.find(item)
    if name is None or not scene.model.geom_contype[pl.ids[name]]:              # 장면에 없거나 집게가 들고 있음
        return False
    away = np.hypot(*(scene.model.geom_pos[pl.ids[name]][:2] - spot.pos))
    if away > SET["placed_m"]:
        return False
    if name not in [n for row in _rows for n, _ in row]:                        # 다음 물건을 이 줄에 이어 놓게 기억한다
        slot, side = f"{spot.pos[0]}/{spot.pos[1]}", np.array([-np.sin(spot.yaw), np.cos(spot.yaw)])
        for row in _rows:
            if abs((np.array(spot.pos) - job.spot(row[0][1])) @ side) < SET["same_row_m"]:
                row.append((name, slot))
                break
        else:
            _rows.append([(name, slot)])
    return True
