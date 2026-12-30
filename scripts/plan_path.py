"""금형 판을 꺼내 가리킨 맨바닥에 놓는 작업 경로를 만들고 확인한다 (장면 v5).

    uv run python scripts/plan_path.py --side right                         # 구간 표 + CSV
    uv run python scripts/plan_path.py --side right --view                  # 뷰어에서 경로 재생
    uv run python scripts/plan_path.py --side right --plan P1:1.21/-0.70    # 가리킨 곳을 정해 1장만

바뀐 부분만 다시 계산한다 (steps.py). 고친 뒤 같은 명령을 다시 돌리면, 고친 부분과 그 영향을 받는 뒷부분만 계산한다.
한 부분만 볼 때 (전체를 한 번 돌린 뒤):
    uv run python scripts/plan_path.py --side right --seed 2 --only carry --plate P4
놓기만 6장 이어서 볼 때 (전체를 돌린 적이 없어도 됨):
    uv run python scripts/plan_path.py --side right --seed 2 --only place

판 1장의 일곱 부분은 steps.py 에 적혀 있다. 빈 공간 이동은 주변 장비와 3cm, 정밀한 직선 이동은 5mm 여유를 둔다.
P1 부터 차례로 옮긴다. 놓을 자리가 없거나 무게를 넘으면 거기서 멈추고, 그 밖의 실패는 표시한 뒤 다음으로 넘어간다.

입력: scenes/scene_v5_<통로>.xml, scenes/targets_v5_<통로>.json
출력: logs/path_v5_<통로>.csv
"""
import argparse
import copy
import csv
import json
import pickle
import time

import mujoco
import numpy as np

import build_scene as bs
import metrics
import robots
from collision import MARGIN_FINE, MARGIN_FREE
from common import branch, ik_candidates, snap
from drop_sim import Pile
from find_path import TaskMove
from kinematics import ROOT
from lay import Lay
from pick import Pick
from place_rule import PlaceRule
from plates import REMOVE_ORDER, Item, hit_text
from reach import Reach
from report import place_picture, play, verdict
from see import See
from steps import CACHE, PARTS, StepCache, digest, gap_text, same, save
from timing import slow_down
from weigh import Weigh


def scene_items(gap):
    """장면 v5 의 판 6장을 Item 으로. {판 이름: Item}. 앞의 틈 gap 은 m"""
    return {n: Item((front - th / 2, 0.0, bs.PLATE_Z), (1.0, 0.0, 0.0, 0.0),
                    (round(1000 * th, 3), 1000 * bs.PLATE_W, 1000 * bs.PLATE_H), gap)
            for (n, th), front in zip(bs.PLATES, bs.fronts().values())}


class Job(StepCache, PlaceRule, Reach, See, Pick, Weigh, Lay, TaskMove):
    """작업 순서. 판마다 spot(놓을 곳) → look(자리 확인) → go(판 앞으로) → pick(잡아 조금 빼기) → weigh(무게 재고 조정) → carry(자리 위로) → place(내려놓기)"""
    items = ()        # 옮길 물건 (Item)
    actual = {}       # 실제 무게 {Item: kg} (두께로 어림한 값과 다를 때만). 로봇은 weigh 에서 재기 전까지 모른다
    jump = False      # True 면 옮겨 가는 길을 찾지 않고 목표 자세로 바로 건너뛴다 (놓기만 빠르게 볼 때)

    def travel(self, name, p1, o1, plate, tail=None):
        if not self.jump:
            return super().travel(name, p1, o1, plate, tail)
        safe, _ = ik_candidates(self.m, self.d, self.ik, self.ck, p1, o1, self.q, self.seeds, plate, MARGIN_FINE)
        safe = [q for q in safe if branch(q) == branch(self.q)]
        if safe:
            self.q = safe[0]
            self.frames.append((self.q.copy(), snap(self.st), -1))
        self.sync_pose()
        return bool(safe)

    def ready(self):
        """대기 자세. 왼쪽 통로는 예전 자리에서 팔이 뒤로 꺾여 앞쪽 바닥으로 갈 수 없었다 → 카트 앞 가장자리 위로 옮김 (12-29)"""
        if self.s < 0:
            return super().ready()
        self.ready_p = np.array([0.50, 0.95, 1.15])
        safe, _ = ik_candidates(self.m, self.d, self.ik, self.ck, self.ready_p, self.die_q, robots.R.home.copy(), self.seeds, None, MARGIN_FREE)
        safe = [q for q in safe if branch(q) == branch(robots.R.home)]
        if not safe:
            raise SystemExit("왼쪽 통로의 대기 자세가 안전하지 않습니다. plan_path.py 의 ready 를 바꿔야 합니다.")
        print(f"대기 자세: 손끝 {self.ready_p} (겹침 없음, 3cm 여유)")
        return min(safe, key=lambda q: np.abs(np.sin((q - robots.R.home) / 2)).max())

    def begin(self):
        """대기 자세에서 시작할 준비"""
        m = self.m
        self.set_up([m.geom_type, m.geom_size, m.geom_pos, m.geom_quat, m.geom_contype, m.body_pos, m.body_quat, m.body_mass,
                     m.body_ipos, m.jnt_range, m.actuator_forcerange, m.site_pos])
        self.W.apply(self.st)
        self.q = self.ready()
        # 같은 자세를 0° 에 가까운 각도로 (266° → -94°). 어깨 회전이 한계 360° 에 걸리지 않게 (12-28)
        lo, hi = self.ik[2], self.ik[3]
        near0 = (self.q + np.pi) % (2 * np.pi) - np.pi
        self.q = np.where((near0 >= lo) & (near0 <= hi), near0, self.q)
        self.make_pile()
        self.lay_yaw(1.0, 1.0)                           # 어깨 축의 위치를 미리 재 둔다
        self.sync_pose()
        self.frames.append((self.q.copy(), snap(self.st), -1))

    def make_pile(self):
        """물건들로 바닥에 놓은 더미의 물리 계산을 준비한다"""
        self.by_name = {self.name(x): x for x in self.items}
        mass = {n: self.real_kg(x) for n, x in self.by_name.items()}
        self.pile = Pile(self.m, [(n, x.thick) for n, x in self.by_name.items()], mass, (bs.PLATE_W, bs.PLATE_H), self.spec["grip_n"])

    def meet(self, item, kg):
        """새로 잰 물건과 무게를 받는다. 먼저 놓은 물건은 그대로 둔다. 장면에 없는 물건은 더미에 넣지 않는다"""
        n = self.name(item)
        self.mass = self.W.mass = {**self.mass, item: kg}
        if n is None or (self.by_name.get(n) == item and self.actual.get(item) == kg):
            return
        self.actual = {**self.actual, item: kg}
        self.items = tuple(x for k, x in self.by_name.items() if k != n) + (item,)
        old = self.pile.poses()
        self.make_pile()
        self.pile.put(old)
        self.scene_key = digest(self.scene_key, self.items, list(self.actual.values()))

    def run_part(self, part, item, slot):
        """판 1장의 한 부분만 실행한다. slot 은 계획에 적힌 곳 (spot 만 씀)"""
        if part == "spot":
            return self.step(part, item, lambda: self.spot_step(item, slot), (slot, self.pile.save(), self.rows, self.mass))
        if part == "look":
            return self.step(part, item, lambda: self.look(self.name(item)), (self.slot, self.pointed))
        if part == "go":
            return self.step(part, item, lambda: self.go(item), self.go_target(item))
        if part == "pick":
            return self.step(part, item, lambda: self.pick(item))
        if part == "weigh":
            return self.step(part, item, lambda: self.weigh(item, slot),
                             (slot, self.slot, self.base, self.pile.save(), self.rows, self.mass, self.real_kg(item)))
        if part == "carry":
            p, o, tail = target = self.lay_target(item)
            name = f"{self.name(item)}→{self.slot} 자리 위로"
            return self.step(part, item, lambda: self.travel(name, p, o, self.name(item), tail=tail), (target, self.mass.get(item)))
        return self.step(part, item, lambda: self.lay_down(item), (self.pointed, self.slot, self.base, self.how, self.pile.save(), self.mass.get(item), self.real_kg(item)))

    def run(self, plan):
        """처음부터 끝까지. plan 은 [(Item, 가리킨 곳)]. 바뀌지 않은 부분은 저장된 결과를 쓴다"""
        self.begin()
        if any(s == "?" for _, s in plan):
            self.step("point", None, lambda: self.pick_point(plan[0][0]))
            print(f"가리킨 곳 {self.pointed}: 받음")
            plan = [(p, self.pointed if s == "?" else s) for p, s in plan]
        else:
            self.pointed = plan[0][1]
        for item, slot in plan:
            plate = self.name(item)
            self.slot = slot
            if self.jump:
                self.mass[item] = self.real_kg(item)       # 재는 동작을 건너뛰므로 잰 것으로 친다
            if not self.run_part("spot", item, slot):
                break
            if self.jump:                                    # 잡아서 뺀 것으로 치고 놓기로 건너뛴다
                self.st = self.taken(item)
                self.W.apply(self.st)
                p, o, tail = self.lay_target(item)
                self.travel(f"{plate} 자리 위로", p, o, plate, tail=tail)
            elif not self.run_part("look", item, slot):
                break
            elif not (self.run_part("go", item, slot) and self.run_part("pick", item, slot)):
                continue
            elif not self.run_part("weigh", item, slot):
                break                                        # 판을 붙잡은 채 멈추고 알린다
            else:
                self.run_part("carry", item, slot)
            self.run_part("place", item, slot)
        self.W.apply(self.st)
        if not self.jump and self.st["carry"] is None:
            self.step("home", None, lambda: self.travel("대기로", self.ready_p, self.die_q, None), self.ready_p)
        self.W.apply(dict(removed=[], carry=None, placed={}))

    def run_some(self, part, plates, plan, old):
        """지난번 전체 실행의 시작 상태를 불러와, 고른 판의 고른 부분만 실행하고 지난번 결과와 견준다"""
        self.begin()
        if old["scene"] != self.scene_key:
            print("주의: 장면이나 판 무게가 지난번 전체 실행과 다릅니다. 시작 상태는 지난번 것이라, 확인한 뒤 전체를 한 번 돌려야 합니다.")
        print()
        for item, slot in plan:
            plate = self.name(item)
            name = f"{plate}:{part}"
            if plate not in plates:
                continue
            if name not in old["steps"]:
                print(f"{name}: 지난번 전체 실행에서 여기까지 가지 못해 건너뜀")
                continue
            was = old["steps"][name]
            self.restore(was["start"])
            self.frames.append((self.q.copy(), snap(self.st), -1))
            self.run_part(part, item, old["pointed"] if slot == "?" else slot)
            now, used = self.last[name], " (저장된 결과)" if self.done[-1][1] else ""
            if now["ok"] == was["ok"] and same(now["end"], was["end"]):
                print(f"{name}{used}: 끝난 상태가 지난번과 같음 → 뒷부분은 다시 계산할 필요 없음")
            else:
                print(f"{name}{used}: 끝난 상태가 지난번과 다름 ({gap_text(was['end'], now['end'])}) → 전체 명령을 돌리면 영향받는 뒷부분만 다시 계산함")


def make_job(m, side, seed=0, version="v5"):
    """장면 모델 m 에서 경로를 계산할 Job 과, 통로의 설정(targets json)을 돌려준다"""
    info = json.loads((ROOT / "scenes" / f"targets_{version}_{side}.json").read_text(encoding="utf-8"))
    robots.detect(m)
    jid = [m.joint(n).id for n in robots.R.joints]
    qadr = np.array([m.jnt_qposadr[j] for j in jid])
    dadr = np.array([m.jnt_dofadr[j] for j in jid])
    ik = (qadr, dadr, m.jnt_range[jid, 0], m.jnt_range[jid, 1], m.site("tip").id)
    metrics.KG_PER_CM = info["params"]["plate_kg_per_cm"]                 # 현장 정보: 두께 1cm 당 약 4kg
    return Job(m, mujoco.MjData(m), ik, m.body("robot_mount").id, side, info["path"], seed), info


_jobs = {"model": None}      # job_for 가 만들어 둔 것


def job_for(model, side, who):
    """로봇 프로그램(src/carrier)이 쓸 Job. 장면의 사본에서 계산하므로 장면은 바뀌지 않는다.
    같은 장면에서는 who(부르는 쪽)마다 하나를 만들어 다시 쓴다. 사본은 장면을 처음 본 때의 모습이다"""
    if _jobs["model"] is not model:
        _jobs.clear()
        _jobs.update(model=model, first=copy.copy(model))
    if who not in _jobs:
        job, _ = make_job(copy.copy(_jobs["first"]), side)
        job.begin()
        job.ready_q = job.q.copy()
        _jobs[who] = job
    return _jobs[who]


def run_case(version="v5", side="right", plan=None, cart_dx=0.0, cart_dy=0.0,
             seed=0, quiet=False, write_logs=True, only=None, plate=None, fresh=False, actual=None):
    """한 조건으로 작업 경로를 만들고 결과(장면, job)를 돌려준다. 확인 도구들이 부른다."""
    scene = ROOT / "scenes" / f"scene_{version}_{side}.xml"
    m = mujoco.MjModel.from_xml_path(str(scene))
    mount = m.body("robot_mount").id
    if cart_dx or cart_dy:                              # 카트(로봇 받침 포함) 위치 바꾸기
        m.body_pos[mount] += [cart_dx, cart_dy, 0]
        for g in range(m.ngeom):                        # 카트에 달린 것(다리·라이다)도 함께 옮김
            if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith(("cart", "leg_", "lidar")):
                m.geom_pos[g] += [cart_dx, cart_dy, 0]
    job, info = make_job(m, side, seed, version)
    d, qadr, dadr, spec = job.d, job.ik[0], job.ik[1], job.spec
    plan_s = plan or spec["plan"]
    plan_l = [tuple(x.split(":")) for x in plan_s.split(",")]
    order = [p for p, _ in plan_l]
    assert order == REMOVE_ORDER[:len(order)], "판은 P1 부터 건너뛰지 않고 차례로 적어야 합니다 (예: P1:D5,P2:D6)"

    cond = f"카트 {cart_dx:+.2f},{cart_dy:+.2f}m"
    print(f"\n{scene.name}  작업: {plan_s}  ({cond})")
    t0 = time.time()
    last = CACHE / f"last_{version}_{side}_s{seed}.pkl"      # 지난번 전체 실행의 부분별 시작·끝 상태
    by_name = scene_items(info["params"]["gap"])
    job.items = tuple(by_name.values())
    plan_l = [(by_name[p], s) for p, s in plan_l]               # 명령에 적은 판 이름은 여기서만 Item 으로 바꾼다
    job.fresh, job.actual = fresh, {by_name[p]: kg for p, kg in (actual or {}).items()}
    if actual:                                       # 무게를 바꿔 본 결과로 평소 기록을 덮어쓰지 않는다
        last, write_logs = last.with_name(last.stem + "_actual.pkl"), False
    if only == "place" and not plate:
        job.jump = True
        job.run(plan_l)
    elif only:
        if not last.exists():
            raise SystemExit("지난번 결과가 없습니다. 같은 조건으로 --only 없이 전체를 한 번 먼저 돌리세요.")
        old = pickle.loads(last.read_bytes())
        job.run_some(only, plate.split(",") if plate else order, plan_l, old)
    else:
        job.run(plan_l)
        save(last, dict(scene=job.scene_key, steps=job.last, pointed=job.pointed))
        slow_down(job)                                   # 힘·속도 제한을 넘는 구간만 늦춘다
        late = [t for t in job.timing if t["slow"] > 1]
        print(f"늦춘 구간 {len(late)}개{': ' if late else ''}" + ", ".join(f"{t['name']} {t['sec']:.2f}→{t['new_sec']:.2f}초" for t in late))
    if only:
        write_logs = False                              # 일부만 돌린 결과로 기록을 덮어쓰지 않는다
    sec = time.time() - t0
    print(f"계산 {sec:.0f}초, 충돌 검사 {job.ck.n_checks}회")
    new = [n for n, used in job.done if not used]
    print(f"새로 계산한 부분 {len(new)}개{': ' + ', '.join(new) if new else ''} · 저장된 결과를 쓴 부분 {len(job.done) - len(new)}개")

    if not quiet:
        print(f"\n{'결과':<4}{'구간':<26}{'방식':<7}{'칸':>5}{'못 닿음':>7}{'떨림':>5}{'최소 여유 mm':>12}{'겹침 mm':>9}  부딪힘 / 비고")
        for sg in job.segs:
            cl = "-" if sg["clear"] is None else f"{sg['clear']:.0f}"
            print(f"{verdict(sg):<4}{sg['name']:<26}{sg['kind']:<7}{sg['steps']:>5}{max(sg['miss'], 0):>7}{sg['jitter']:>5}"
                  f"{cl:>12}{sg['depth']:>9.1f}  {hit_text(sg['bad']) or ''} {sg['note']}")
    n_ok = sum(verdict(sg) == "OK" for sg in job.segs)
    print(f"구간 {len(job.segs)}개 중 OK {n_ok}개")

    if write_logs:
        (ROOT / "logs").mkdir(exist_ok=True)
        out = ROOT / "logs" / f"path_{version}_{side}.csv"
        with open(out, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["verdict", "segment", "method", "steps", "unreached_steps", "jitter", "min_clearance_mm",
                        "max_depth_mm", "contacts", "note"])
            for sg in job.segs:
                w.writerow([verdict(sg), sg["name"], sg["kind"], sg["steps"], max(sg["miss"], 0), sg["jitter"],
                            "" if sg["clear"] is None else f"{sg['clear']:.1f}", f"{sg['depth']:.1f}",
                            ";".join(sg["bad"]), sg["note"]])
        print(f"구간 표 저장: {out.relative_to(ROOT)}")

    if not quiet:
        metrics.report(m, d, qadr, dadr, job)
    return dict(m=m, d=d, qadr=qadr, mount=mount, job=job)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--version", default="v5", choices=["v5"], help="예전 장면은 old/old_scripts 에서")
    ap.add_argument("--side", default="right", choices=["right", "left"])
    ap.add_argument("--plan", default=None, help="꺼낼 판:놓을 곳 (P1 부터 차례로). 놓을 곳은 x/y 나 시험용 지점 D1~D6. 없으면 무작위로 한 곳을 가리킴")
    ap.add_argument("--cart-dx", type=float, default=0.0, help="카트 위치 x 변경 m")
    ap.add_argument("--cart-dy", type=float, default=0.0, help="카트 위치 y 변경 m")
    ap.add_argument("--seed", type=int, default=0, help="난수 씨앗 (같으면 같은 경로)")
    ap.add_argument("--only", default=None, choices=PARTS,
                    help="한 부분만 실행: spot 놓을 곳, go 판 앞으로, pick 잡아 빼기, carry 자리 위로, place 내려놓기. "
                         "place 는 --plate 없이 쓰면 놓을 곳 정하기와 놓기만 6장 이어서 한다")
    ap.add_argument("--plate", default=None, help="--only 와 함께: 이 판만 (예: P4 또는 P4,P5). 지난번 전체 실행의 상태에서 시작")
    ap.add_argument("--actual", default=None, help="실제 판 무게 kg 를 어림값과 다르게 (예: P1:24,P5:26). 로봇은 잡아서 재 본 뒤에 안다")
    ap.add_argument("--fresh", action="store_true", help="저장된 결과를 쓰지 않고 다시 계산")
    ap.add_argument("--view", action="store_true", help="뷰어에서 경로 재생")
    ap.add_argument("--speed", type=float, default=1.0, help="재생 속도 배수")
    a = ap.parse_args()
    if a.plate and not a.only:
        ap.error("--plate 는 --only 와 함께 씁니다 (예: --only carry --plate P4)")
    r = run_case(a.version, a.side, a.plan, a.cart_dx, a.cart_dy, a.seed, only=a.only,
                 plate=a.plate, fresh=a.fresh,
                 actual={p: float(w) for p, w in (x.split(":") for x in a.actual.split(","))} if a.actual else None)
    if a.only in (None, "place") and r["job"].drops:
        print("놓은 모습 그림:", place_picture(r["job"], ROOT / "logs" / f"place_{a.side}.png"))
    if a.view:
        play(r["m"], r["d"], r["qadr"], r["job"], a.side, a.speed)


if __name__ == "__main__":
    main()
