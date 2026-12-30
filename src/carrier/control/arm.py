"""이동. 상태마다 그 부분의 경로를 계산하고 따라간다.

경로 계산은 새로 짜지 않고 scripts/ 의 코드를 불러 쓴다. 구간의 판정에 "실패"가 있으면 None 을 돌려준다.

관련: docs/day09/software_day09_v1.md ③
"""

import sys
from dataclasses import dataclass, field

import mujoco
import numpy as np

from carrier.config import CONFIG, ROOT

if str(ROOT / "scripts") not in sys.path:
    sys.path.append(str(ROOT / "scripts"))          # 경로 계산은 scripts/ 의 코드를 쓴다
import plan_path  # noqa: E402
import robots  # noqa: E402
from collision import MARGIN_FINE  # noqa: E402
from common import World, ik_candidates, snap  # noqa: E402
from kinematics import pose  # noqa: E402
from lay import HIGH  # noqa: E402
from plates import Item  # noqa: E402
from report import verdict  # noqa: E402
from timing import resample, slow_down  # noqa: E402
from weigh import HOLD  # noqa: E402

CYCLE, SPEED_MAX = CONFIG["cycle"]["sec"], CONFIG["safety"]["speed_max"]
DOWN, UP = CONFIG["arm"]["speed_down"], CONFIG["arm"]["speed_up"]
AIM, STARE = CONFIG["aim"], round(CONFIG["aim"]["stare_s"] / CYCLE)

scene = None  # 장면 (carrier.io.sim 의 Scene). run.py 나 시험이 시작할 때 넣는다
# follow 가 기억하는 것
_scene = _world = _path = None  # 장면, 장면 속 판의 상태, 따라가는 경로
_at = 0.0        # 경로의 몇 번째 칸에 있는지
_speed = None    # 지금 속도
_start = None    # 빼내기 시작한 손끝 위치 (m). 움직인 거리를 잰다


@dataclass
class Path:
    """계산한 경로."""

    q: list                  # 0.02초마다의 관절 각 (rad). 한 줄에 관절 5개
    part: str = ""           # 부분 이름
    st: dict = None          # 이 부분을 할 때 장면 속 판의 상태 (scripts/common.py 의 World)
    looks: list = field(default_factory=list)   # aim 에서 멈춰 보는 칸 [(item 또는 floor, 처음, 끝)]


@dataclass
class ArmState:
    """팔의 지금 상태."""

    q: list                  # 관절 각 (rad)
    tip: tuple               # 손끝 위치 x, y, z (m)
    weight: float            # 든 무게 (kg)
    pull: float              # 당기는 힘 (N)
    shoulder_torque: float   # 어깨 들기 힘 (N·m)
    elbow_torque: float      # 팔꿈치 힘 (N·m)
    wrist_torque: float      # 손목 꺾기 힘 (N·m)
    moved: float             # 움직인 거리 (mm)
    tilt: float              # 기울기 (°)


def plan(part, q, item, spot, weight):
    """한 부분의 경로를 계산한다.

    Args:
        part: 부분 이름. aim, look, go, approach, pull, carry, place, leave, home 가운데 하나
        q: 지금 관절 각 (rad)
        item: Item (위치 m, 크기 mm)
        spot: Spot (자리 m, 방향 rad)
        weight: 무게 (kg)

    Returns:
        Path (0.02초마다의 관절 각 rad). 갈 수 없으면 None

    근거:
        docs/day05/functions_day05_v1.md F-07, F-14, F-17, F-20, F-23
    """
    x, y = spot.pos
    thing = Item(tuple(item.pos), tuple(item.quat), tuple(item.size), item.gap)
    job = plan_path.job_for(scene.model, scene.side, "arm")
    job.meet(thing, weight)
    job.pointed = job.slot = f"{x}/{y}"
    job.base, job.yaw = spot.height, spot.yaw
    job.rows, job.how = [], ""
    name = job.name(thing)
    down = {n: pose for n, pose in job.st["placed"].items() if n != name}       # 먼저 놓은 물건
    job.st = dict(removed=list(down), carry=None, placed=down)
    if part in ("carry", "place"):
        job.st = job.taken(thing, laying=part == "place")
    elif part in ("leave", "home") and name in job.pile.down:
        job.st = dict(removed=[*down, name], carry=None, placed=job.pile.poses())
    job.W.apply(job.st)
    job.q = np.array(q, float)
    job.sync_pose()
    job.segs, job.frames = [], [(job.q.copy(), snap(job.st), -1)]
    tag, th = f"{name}→{job.slot}", thing.thick
    at = job.die_point(thing)
    away = (job.p - at(0, 0, 0)) @ -job.back()                                  # 물건 앞면에서 손끝까지의 거리
    before = job.spec["pre"][0][1:]                                             # 물건 앞 12cm
    beside = abs(away) < before[0] + 0.005 and np.linalg.norm(job.p - at(away, 0, 0)) < 0.01   # 물건 바로 앞에 있는지
    rest = (job.spec["lay_deg"], 0.0005)                                        # 모서리를 댄 자세: 기울기 °, 높이 m
    ok = True

    if part in ("go", "leave") and beside:                                      # 잡았던 물건에서 곧게 물러난다 (6-1, 6-2, 복구 6)
        job.st = dict(removed=list(down), carry=None, placed=down)
        job.W.apply(job.st)
        ok = job.straight(f"{tag} 물러나기", at(*before), job.die_q, name)
    elif part == "aim":
        views = AIM[scene.side]
        for k, (vx, vy, vz, turn) in enumerate(views):
            ok = ok and job.travel(f"보는 자세 {k + 1}", np.array([vx, vy, vz]), job.quat_yaw(np.radians(turn)), None)
            job.add(f"보는 자세 {k + 1} 찾기", "정지", [job.q] * STARE, None)
    elif part == "look":
        ok = job.look(name)
    elif part == "go":
        p, o, _ = job.go_target(thing)
        safe, _ = ik_candidates(job.m, job.d, job.ik, job.ck, p, o, job.q, job.seeds, None, MARGIN_FINE)
        ok = bool(safe) and job.go(thing)                                       # 닿지 않는 곳이면 길을 찾아보지 않는다
    elif part == "approach":
        for w in job.spec["pre"][1:]:
            ok = ok and job.straight(f"{tag} {w[0]}", at(*w[1:]), job.die_q, name)
        ok = ok and job.straight(f"{tag} 잡기", at(0, 0, 0), job.die_q, name)
    elif part == "pull":
        little, more = job.spec["post"]
        behind = job.W.pl.behind(thing, job.back())
        job.st = job.taken(thing)
        job.W.apply(job.st)
        ok = job.straight(f"{tag} {little[0]}", at(*little[1:]), job.die_q, name, touch=(behind,))
        job.add(f"{tag} 무게 재기", "정지", [job.q] * HOLD, name)
        ok = ok and job.straight(f"{tag} {more[0]}", at(*more[1:]), job.die_q, name)
    elif part == "carry":
        tilt = job.carry_tilt([job.q])
        if tilt > 0.5:                                                          # 내려놓다 만 자세면 먼저 세우며 들어 올린다 (10-1)
            job.st = dict(job.st, laying=True)
            up = job.p[2] - job.lay_pose(job.slot, th, tilt, 0.0)[0][2]         # 지금 모서리의 높이
            ok = job.lay_move(f"{tag} 다시 들어 올리기", job.slot, th, (tilt, up), (0, HIGH), name, ("floor", *down))
            job.st = dict(job.st, laying=False)
        p, o, tail = job.lay_target(thing)
        if np.linalg.norm(job.p - p) > 0.002:                                   # 이미 자리 위면 옮기지 않는다
            ok = ok and job.travel(f"{tag} 자리 위로", p, o, name, tail=tail)
    elif part == "place":
        for step, a, b, touch in job.lay_steps()[0]:
            ok = ok and job.lay_move(f"{tag} {step}", job.slot, th, a, b, name, touch)
    elif part == "leave":
        if name in job.pile.down:                                               # 다시 계산하면 앞의 결과를 지운다
            job.pile.put({n: pose for n, pose in job.pile.poses().items() if n != name})
        poses, _ = job.pile.release(name, job.lift_path(job.slot, th))          # 집게를 풀면 판이 쓰러져 멈추는 자세
        job.st = dict(removed=[*down, name], carry=None, placed=poses)
        job.W.apply(job.st)
        up = (rest[0], rest[1] + 0.15)
        ok = job.lay_move(f"{tag} 집게 빼기", job.slot, th, rest, up, name, margin=0.0)
        ok = ok and job.lay_move(f"{tag} 자리 위로 복귀", job.slot, th, up, (0, HIGH), name)
    elif part == "home":
        ok = job.travel("대기로", job.ready_p, job.die_q, None)
    else:
        raise ValueError(f"없는 부분 이름: {part}")

    if not ok or any(verdict(sg) == "실패" for sg in job.segs):
        return None
    st = snap(job.st)
    slow_down(job)                                                              # 힘과 속도 제한을 넘는 구간을 늦춘다
    if any(verdict(sg) == "실패" for sg in job.segs):
        return None
    q = np.array([f[0] for f in job.frames])
    fast = (np.abs(np.diff(q, axis=0)) / CYCLE / np.radians(SPEED_MAX * robots.R.speed_deg)).max(initial=0.0)
    slow = max(1.0, fast)                                                       # 한 칸이라도 최고 50% 를 넘으면 부분 전체를 늦춘다
    if slow > 1.0:
        q, _ = resample(q, slow)
    looks = []
    if part == "aim":
        for k in range(len(views)):                                             # 구간은 가기와 찾기가 번갈아 나온다
            at = [i for i, f in enumerate(job.frames) if f[2] == 2 * k + 1]
            looks.append(("floor" if k else "item", int(np.ceil(at[0] * slow)), int(at[-1] * slow)))
    return Path([list(map(float, x)) for x in q], part, st, looks)


def can_place(item, spot, weight):
    """그 자리에 기울여 놓고 물러날 수 있는지 미리 풀어 본다.

    Args:
        item: Item (위치 m, 크기 mm)
        spot: Spot (자리 m, 방향 rad)
        weight: 무게 (kg)

    Returns:
        놓을 수 있으면 True, 없으면 False

    근거:
        docs/day05/functions_day05_v1.md F-06
    """
    job = plan_path.job_for(scene.model, scene.side, "arm")
    thing = Item(tuple(item.pos), tuple(item.quat), tuple(item.size), item.gap)
    job.meet(thing, weight)
    job.q, job.base, job.yaw = job.ready_q.copy(), spot.height, spot.yaw         # 대기 자세의 팔 모양에서 푼다
    placed = job.st["placed"]
    job.st = dict(removed=list(placed), carry=None, placed=placed)
    return bool(job.can_place(thing, f"{spot.pos[0]}/{spot.pos[1]}"))


def reach_limit(item, weight):
    """이 무게로 팔을 뻗어도 되는 거리를 구한다.

    Args:
        item: Item (크기 mm)
        weight: 무게 (kg)

    Returns:
        거리 (m)

    근거:
        docs/day05/functions_day05_v1.md F-13
    """
    job = plan_path.job_for(scene.model, scene.side, "arm")
    job.q = job.ready_q.copy()                                                  # 대기 자세의 팔 모양에서 푼다
    return job.reach_limit(Item(tuple(item.pos), tuple(item.quat), tuple(item.size), item.gap), weight)


def follow(path, speed):
    """계산한 자세를 차례로 넣어, 경로를 한 주기만큼 따라간다.

    받은 속도까지 서서히 바꾸고, 0이면 멈춘다. 줄일 때는 1초에 83%, 올릴 때는 1초에 25%씩 바꾼다.

    Args:
        path: Path (0.02초마다의 관절 각 rad)
        speed: 낼 수 있는 속도 0.0~0.5 (관절 최고 속도에 대한 비율)

    Returns:
        끝에 도착했으면 True, 아니면 False

    근거:
        docs/day05/functions_day05_v1.md F-17, F-24
        docs/day08/behavior_day08_v1.md ②
    """
    global _scene, _world, _path, _at, _speed, _start
    if scene is not _scene:                                                     # 장면이 바뀌면 처음부터
        _scene, _world, _path, _at, _speed, _start = scene, World(scene.model, scene.data), None, 0.0, None, None
    m, d = scene.model, scene.data
    if path is not _path:
        _path, _at = path, 0.0
        if path.part in ("pull", "leave"):                                      # 판을 집게로 / 놓인 자세로 옮긴다
            _world.apply(path.st)
        mujoco.mj_kinematics(m, d)
        _start = d.site("tip").xpos.copy() if path.part == "pull" else None if path.part == "leave" else _start
    if _speed is None:
        _speed = speed
    elif speed < _speed:
        _speed = max(speed, _speed - DOWN * CYCLE)
    else:
        _speed = min(speed, _speed + UP * CYCLE)
    last = len(path.q) - 1
    _at = min(last, _at + _speed / SPEED_MAX)                                   # 속도 0.5 에서 한 주기에 한 칸
    k = min(int(_at), max(last - 1, 0))
    q0, q1 = np.array(path.q[k]), np.array(path.q[min(k + 1, last)])
    j = [m.joint(n).id for n in robots.R.joints]
    d.qpos[m.jnt_qposadr[j]] = q0 + (_at - k) * (q1 - q0)
    mujoco.mj_forward(m, d)
    return _at >= last


def state():
    """팔의 지금 상태를 잰다. 당기는 힘은 시험에서 넣은 값을 돌려준다.

    Returns:
        ArmState (관절 각 rad, 손끝 위치 m, 무게 kg, 당기는 힘 N, 어깨·팔꿈치·손목 힘 N·m,
        움직인 거리 mm, 기울기 °)

    근거:
        docs/day05/functions_day05_v1.md F-12, F-15, F-18
    """
    job = plan_path.job_for(scene.model, scene.side, "arm")
    m, d, hand = job.m, job.d, job.W.gid
    j = [scene.model.joint(n).id for n in robots.R.joints]
    q = scene.data.qpos[scene.model.jnt_qposadr[j]].copy()
    force = {}
    for kg in (0.0, 1.0, scene.weight):                                         # 빈손, 1kg, 실제 무게일 때의 관절 힘
        m.body_mass[hand] = job.W.m0 + kg
        m.body_ipos[hand] = (job.W.m0 * job.W.ip0 + kg * m.geom_pos[job.W.pl.held]) / (job.W.m0 + kg)
        pose(m, d, job.ik[0], q)
        force[kg] = d.qfrc_bias[job.ik[1][1:4]].copy()
    m.body_mass[hand], m.body_ipos[hand] = job.W.m0, job.W.ip0
    one, now = force[1.0] - force[0.0], force[scene.weight]
    weight = float((now - force[0.0]) @ one / (one @ one))                      # 관절 힘에서 거꾸로 구한 무게
    tip = d.site_xpos[job.ik[4]].copy()
    down = d.site_xmat[job.ik[4]].reshape(3, 3)[:, 2]
    tilt = np.degrees(np.arccos(np.clip(down @ np.array(job.spec["die_R"])[:, 2], -1, 1)))
    moved = 0.0 if _start is None else 1000 * np.linalg.norm(tip - _start)
    shoulder, elbow, wrist = np.abs(now)
    return ArmState([float(x) for x in q], tuple(map(float, tip)), weight, scene.pull, float(shoulder), float(elbow),
                    float(wrist), float(moved), float(tilt))
