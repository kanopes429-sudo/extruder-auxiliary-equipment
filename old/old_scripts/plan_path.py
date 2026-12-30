"""판 꺼내기 작업 경로 확인 (1단계: 설비 지도 + RRT-Connect + 정밀 구간 직선).

    uv run python scripts/plan_path.py --version v1 --side right            # 구간 표 + CSV
    uv run python scripts/plan_path.py --version v1 --side right --view     # 뷰어에서 경로 재생
    uv run python scripts/plan_path.py --version v1 --side right --plan P1:D5,P2:D6 --view

바뀐 부분만 다시 계산한다 (steps.py). 고친 뒤 같은 명령을 다시 돌리면, 고친 부분과 그 영향을 받는 뒷부분만 계산한다.
한 부분만 볼 때 (전체를 한 번 돌린 뒤):
    uv run python scripts/plan_path.py --version v5 --side right --seed 2 --only carry --plate P4
놓기만 6장 이어서 볼 때 (전체를 돌린 적이 없어도 됨):
    uv run python scripts/plan_path.py --version v5 --side right --seed 2 --only place

판 1장의 작업 (손끝 기준, 경유점은 targets json 의 path 에서 읽음):
    [계획] 대기 → 첫 접근점        v1: 판 옆(통로 쪽)          v2: 판 앞 12cm
    [직선] 접근점 → 잡기           v1: 판 옆 → 틈 안 → 잡기    v2: 판 앞 → 잡기
    [정지] 볼트 해체 대기 (v2: 볼트 공간·작업자 영역 검사)
    [직선] 빼내기                  v1: 15mm → 옆으로 꺼냄      v2: 15mm → 앞으로 12cm
    [계획] 꺼낸 판 → 칸 위 (손 방향 바꾸기도 여기서, 겹치지 않게)
    [직선] 칸 위 → 내려놓기 → 칸 위
    [계획] 칸 위 → 대기
[계획] = planner.py 의 RRT-Connect (주변 장비와 3cm 여유), [직선] = 손끝 직선 이동 (5mm 여유).
기본은 P1~P6 을 차례로 D1~D6 에 놓는다. 한 구간이 실패해도 표시만 하고 다음으로 넘어간다.

입력: scenes/scene_<버전>_<통로>.xml, scenes/targets_<버전>_<통로>.json
출력: logs/path_<버전>_<통로>.csv
"""
import argparse
import csv
import json
import pickle
import time

import mujoco
import numpy as np

import build_scene as bs
import metrics
import robots
from check_reach import REMOVE_ORDER, ROOT, hit_text
from collision import MARGIN_FINE, MARGIN_FREE
from common import World, branch, ik_candidates, snap  # noqa: F401  (World 는 sensor_view.py 가 씀)
from drop_sim import Pile
from lay import Lay
from motion import TaskMove
from motion_old import Job, OptMove, RuleMove
from pick import Pick
from place_rule import PlaceRule
from rack import Rack
from reach import Reach
from report import place_picture, play, verdict
from see import See
from steps import CACHE, PARTS, StepCache, gap_text, same, save
from timing import slow_down
from weigh import Weigh


class Steps(StepCache, PlaceRule, Reach, See, Pick, Weigh, Lay, Rack):
    """작업 순서. 판마다 spot(놓을 곳) → look(자리 확인) → go(판 앞으로) → pick(잡아 조금 빼기) → weigh(무게 재고 조정) → carry(자리 위로) → place(내려놓기)"""
    actual = {}       # 실제 판 무게 kg (두께로 어림한 값과 다를 때만). 로봇은 weigh 에서 재기 전까지 모른다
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
        if self.spec["place"] != "lay" or self.s < 0:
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
        self.lay = self.spec["place"] == "lay"
        m = self.m
        self.set_up([m.geom_type, m.geom_size, m.geom_pos, m.geom_quat, m.geom_contype, m.body_pos, m.body_quat, m.body_mass,
                     m.body_ipos, m.jnt_range, m.actuator_forcerange, m.site_pos])
        self.W.apply(self.st)
        self.q = self.ready()
        if self.lay:
            # 같은 자세를 0° 에 가까운 각도로 (266° → -94°). 어깨 회전이 한계 360° 에 걸리지 않게 (12-28)
            lo, hi = self.ik[2], self.ik[3]
            near0 = (self.q + np.pi) % (2 * np.pi) - np.pi
            self.q = np.where((near0 >= lo) & (near0 <= hi), near0, self.q)
            mass = {n: self.real_kg(n) for n, _ in bs.PLATES}
            self.pile = Pile(self.m, bs.PLATES, mass, (bs.PLATE_W, bs.PLATE_H), self.spec["grip_n"])
            self.lay_yaw(1.0, 1.0)                           # 어깨 축의 위치를 미리 재 둔다
        self.sync_pose()
        self.frames.append((self.q.copy(), snap(self.st), -1))

    def run_part(self, part, plate, slot):
        """판 1장의 한 부분만 실행한다. slot 은 계획에 적힌 곳 (spot 만 씀)"""
        if part == "spot":
            return self.step(part, plate, lambda: self.spot_step(plate, slot), (slot, self.pile.save(), self.rows, self.mass))
        if part == "look":
            return self.step(part, plate, lambda: self.look(plate), (self.slot, self.pointed))
        if part == "go":
            return self.step(part, plate, lambda: self.go(plate), self.go_target(plate))
        if part == "pick":
            return self.step(part, plate, lambda: self.pick(plate))
        if part == "weigh":
            return self.step(part, plate, lambda: self.weigh(plate, slot),
                             (slot, self.slot, self.base, self.pile.save(), self.rows, self.mass, self.real_kg(plate)))
        if part == "carry":
            p, o, tail = target = (self.lay_target if self.lay else self.rack_target)(plate)
            name = f"{plate}→{self.slot} {'자리' if self.lay else '칸'} 위로"
            return self.step(part, plate, lambda: self.travel(name, p, o, plate, tail=tail), (target, self.mass.get(plate)))
        if self.lay:
            return self.step(part, plate, lambda: self.lay_down(plate), (self.pointed, self.slot, self.base, self.how, self.pile.save(), self.mass.get(plate), self.real_kg(plate)))
        return self.step(part, plate, lambda: self.rack_down(plate), (self.slot, self.rack_xy()))

    def run(self, plan):
        """처음부터 끝까지. 바뀌지 않은 부분은 저장된 결과를 쓴다"""
        self.begin()
        if self.lay and any(s == "?" for _, s in plan):
            self.step("point", None, lambda: self.pick_point(plan[0][0]))
            print(f"가리킨 곳 {self.pointed}: 받음")
            plan = [(p, self.pointed if s == "?" else s) for p, s in plan]
        elif self.lay:
            self.pointed = plan[0][1]
        for plate, slot in plan:
            self.slot = slot
            if self.jump:
                self.mass[plate] = self.real_kg(plate)       # 재는 동작을 건너뛰므로 잰 것으로 친다
            if self.lay and not self.run_part("spot", plate, slot):
                break
            if self.jump:                                    # 잡아서 뺀 것으로 치고 놓기로 건너뛴다
                self.st = dict(self.st, carry=plate, removed=self.st["removed"] + [plate])
                self.W.apply(self.st)
                p, o, tail = self.lay_target(plate)
                self.travel(f"{plate} 자리 위로", p, o, plate, tail=tail)
            elif self.lay and not self.run_part("look", plate, slot):
                break
            elif not (self.run_part("go", plate, slot) and self.run_part("pick", plate, slot)):
                continue
            elif self.lay and not self.run_part("weigh", plate, slot):
                break                                        # 판을 붙잡은 채 멈추고 알린다
            else:
                self.run_part("carry", plate, slot)
            self.run_part("place", plate, slot)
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
        for plate, slot in plan:
            name = f"{plate}:{part}"
            if plate not in plates:
                continue
            if name not in old["steps"]:
                print(f"{name}: 지난번 전체 실행에서 여기까지 가지 못해 건너뜀")
                continue
            was = old["steps"][name]
            self.restore(was["start"])
            self.frames.append((self.q.copy(), snap(self.st), -1))
            self.run_part(part, plate, old["pointed"] if slot == "?" else slot)
            now, used = self.last[name], " (저장된 결과)" if self.done[-1][1] else ""
            if now["ok"] == was["ok"] and same(now["end"], was["end"]):
                print(f"{name}{used}: 끝난 상태가 지난번과 같음 → 뒷부분은 다시 계산할 필요 없음")
            else:
                print(f"{name}{used}: 끝난 상태가 지난번과 다름 ({gap_text(was['end'], now['end'])}) → 전체 명령을 돌리면 영향받는 뒷부분만 다시 계산함")


class RuleJob(Steps, RuleMove):
    pass


class OptJob(Steps, OptMove):
    pass


class TaskJob(Steps, TaskMove):
    pass


def run_case(version="v2", side="right", motion="task", plan=None, payload=None, cart_dx=0.0, cart_dy=0.0,
             seed=0, tag=None, quiet=False, write_logs=True, only=None, plate=None, fresh=False, actual=None):
    """한 조건으로 작업 경로를 만들고 결과(job, 지표 요약)를 돌려준다. sweep.py 가 여러 조건으로 부른다."""
    scene = ROOT / "old_scenes" / f"scene_{version}_{side}.xml"
    info = json.loads((ROOT / "old_scenes" / f"targets_{version}_{side}.json").read_text(encoding="utf-8"))
    tg = info["targets"]
    spec = info.get("path")
    if spec is None:
        raise SystemExit("targets json 에 경유점(path) 정보가 없습니다. 먼저 scripts/build_scene.py 를 다시 실행하세요.")
    m = mujoco.MjModel.from_xml_path(str(scene))
    d = mujoco.MjData(m)
    robots.detect(m)
    jid = [m.joint(n).id for n in robots.R.joints]
    qadr = np.array([m.jnt_qposadr[j] for j in jid])
    dadr = np.array([m.jnt_dofadr[j] for j in jid])
    ik = (qadr, dadr, m.jnt_range[jid, 0], m.jnt_range[jid, 1], m.site("tip").id)
    mount = m.body("robot_mount").id
    if cart_dx or cart_dy:                              # 카트(로봇 받침 포함) 위치 바꾸기
        m.body_pos[mount] += [cart_dx, cart_dy, 0]
        for g in range(m.ngeom):                        # 카트에 달린 것(다리·기둥·카메라·스캐너)도 함께 옮김
            if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith(("cart", "leg_", "sensor_mast", "rack_cam", "scanner", "lidar")):
                m.geom_pos[g] += [cart_dx, cart_dy, 0]
    metrics.PAYLOAD = payload
    metrics.KG_PER_CM = info.get("params", {}).get("plate_kg_per_cm")   # v3: 현장 정보(두께 1cm 당 약 4kg)
    plan_s = plan or spec.get("plan", "P1:D1,P2:D2,P3:D3,P4:D4,P5:D5,P6:D6")
    plan_l = [tuple(x.split(":")) for x in plan_s.split(",")]
    order = [p for p, _ in plan_l]
    assert order == REMOVE_ORDER[:len(order)], "판은 P1 부터 건너뛰지 않고 차례로 적어야 합니다 (예: P1:D5,P2:D6)"

    cond = f"카트 {cart_dx:+.2f},{cart_dy:+.2f}m · 판 무게 {'두께대로' if payload is None else f'{payload}kg'}"
    print(f"\n{scene.name}  작업: {plan_s}  움직임: {motion}  ({cond})")
    t0 = time.time()
    job = {"rule": RuleJob, "rrt": Job, "opt": OptJob, "task": TaskJob}[motion](m, d, tg, ik, mount, side, spec, seed)
    last = CACHE / f"last_{version}_{side}_{motion}_s{seed}.pkl"      # 지난번 전체 실행의 부분별 시작·끝 상태
    if motion == "rrt":
        if only or plate:
            raise SystemExit("--motion rrt 는 부분별로 돌릴 수 없습니다.")
        job.run(plan_l)
    else:
        job.fresh, job.actual = fresh, actual or {}
        if actual:                                       # 무게를 바꿔 본 결과로 평소 기록을 덮어쓰지 않는다
            last, write_logs = last.with_name(last.stem + "_actual.pkl"), False
        if only == "place" and not plate:
            if spec["place"] != "lay":
                raise SystemExit("판을 정하지 않은 --only place 는 장면 v5 에서만 됩니다. --plate 를 함께 적으세요.")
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
            if "elbow_nm" in spec:                       # 장면 v5: 힘·속도 제한을 넘는 구간만 늦춘다
                slow_down(job)
                late = [t for t in job.timing if t["slow"] > 1]
                print(f"늦춘 구간 {len(late)}개{': ' if late else ''}" + ", ".join(f"{t['name']} {t['sec']:.2f}→{t['new_sec']:.2f}초" for t in late))
    if only:
        write_logs = False                              # 일부만 돌린 결과로 기록을 덮어쓰지 않는다
    sec = time.time() - t0
    print(f"계산 {sec:.0f}초, 충돌 검사 {job.ck.n_checks}회")
    if motion != "rrt":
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
        (ROOT / "old_logs").mkdir(exist_ok=True)
        out = ROOT / "old_logs" / f"path_{version}_{side}.csv"
        with open(out, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["verdict", "segment", "method", "steps", "unreached_steps", "jitter", "min_clearance_mm",
                        "max_depth_mm", "contacts", "note"])
            for sg in job.segs:
                w.writerow([verdict(sg), sg["name"], sg["kind"], sg["steps"], max(sg["miss"], 0), sg["jitter"],
                            "" if sg["clear"] is None else f"{sg['clear']:.1f}", f"{sg['depth']:.1f}",
                            ";".join(sg["bad"]), sg["note"]])
        print(f"구간 표 저장: {out.relative_to(ROOT)}")

    summ = metrics.report(m, d, qadr, dadr, job, version, side, tag or motion, quiet=quiet, write=write_logs)
    summ.update(segments=len(job.segs), segments_ok=n_ok, seconds=sec,
                hits=sum(1 for sg in job.segs if sg["bad"]), fallbacks=sum("무작위" in sg["note"] for sg in job.segs))
    return dict(m=m, d=d, qadr=qadr, mount=mount, job=job, summary=summ)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--version", default="v2")
    ap.add_argument("--side", default="right", choices=["right", "left"])
    ap.add_argument("--plan", default=None, help="꺼낼 판:놓을 칸 (P1 부터 차례로). 없으면 버전 기본값. v5 는 칸 대신 x/y 도 됨 (P1:1.21/-0.83)")
    ap.add_argument("--motion", default="task", choices=["task", "opt", "rule", "rrt"],
                    help="task = 손끝 공간 최적화(기본), opt = 관절 공간 최적화, rule = 규칙 기반, rrt = 무작위 탐색 위주")
    ap.add_argument("--payload", type=float, default=None, help="판 무게를 모두 이 값(kg)으로 (없으면 두께대로)")
    ap.add_argument("--cart-dx", type=float, default=0.0, help="카트 위치 x 변경 m")
    ap.add_argument("--cart-dy", type=float, default=0.0, help="카트 위치 y 변경 m")
    ap.add_argument("--tag", default=None, help="지표 비교표에 남길 이름 (없으면 --motion 값)")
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
    r = run_case(a.version, a.side, a.motion, a.plan, a.payload, a.cart_dx, a.cart_dy, a.seed, a.tag, only=a.only,
                 plate=a.plate, fresh=a.fresh,
                 actual={p: float(w) for p, w in (x.split(":") for x in a.actual.split(","))} if a.actual else None)
    if a.version == "v5" and a.only in (None, "place") and r["job"].drops:
        print("놓은 모습 그림:", place_picture(r["job"], ROOT / "old_logs" / f"place_{a.side}.png"))
    if a.view:
        play(r["m"], r["d"], r["qadr"], r["mount"], r["job"], a.side, a.speed)


if __name__ == "__main__":
    main()
