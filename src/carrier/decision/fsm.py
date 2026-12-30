"""작업. 전이표에 따라 다음 상태와 할 일을 정한다.

관련: docs/day09/software_day09_v1.md ③
"""

from dataclasses import dataclass

from carrier.config import CONFIG
from carrier.control.arm import ArmState
from carrier.control.gripper import GripState
from carrier.io.remote import Buttons
from carrier.perception.perception import Item, Spot
from carrier.safety.safety import SafetyOutput

TAKE, LIMIT, TIME = CONFIG["take"], CONFIG["limit"], CONFIG["time"]
SPEED_MAX = CONFIG["safety"]["speed_max"]
# 상태마다 시키는 일: 찾을 것, 부분 이름, 집게. 없는 상태(S0, S5, S11 ~ S13)는 시키지 않는다
WORK = {"S1": ("pick", "aim", ""), "S2": ("place", "look", ""), "S3": ("", "go", ""), "S4": ("", "approach", ""),
        "S6": ("place", "pull", ""), "S7": ("", "carry", ""), "S8": ("", "place", ""), "S9": ("", "leave", ""),
        "S10": ("", "home", "")}


@dataclass
class Obs:
    """작업이 매 주기 받는 값."""

    t: float              # 시각 (s)
    buttons: Buttons      # 버튼과 신호
    point: tuple          # 찾은 레이저 점 x, y, z (m). 못 찾았으면 None
    item: Item            # 가리킨 물건. 가리킨 곳에 물건이 없으면 None
    spot: Spot            # 놓을 자리. 없으면 None
    clear: bool           # 자리와 경로가 비었는지
    placed: bool          # 제자리에 놓였는지
    arrived: bool         # 도착했는지
    path_found: bool      # 경로를 찾았는지
    arm: ArmState         # 팔의 상태
    grip: GripState       # 집게의 상태
    safety: SafetyOutput  # 안전이 정한 값


@dataclass
class Command:
    """작업이 내리는 할 일."""

    state: str      # 상태 이름 (S0 ~ S13)
    find: str       # 찾을 것. 없으면 빈 문자열
    part: str       # 경로의 부분 이름. 없으면 빈 문자열
    grip: str       # 집게. grasp(조이기), release(풀기). 없으면 빈 문자열
    touching: bool  # 모서리를 대는 중
    notice: str     # 알림 이름. 없으면 빈 문자열
    event: dict     # 로그에 남길 한 줄 (구조서 ⑤). 전이가 없으면 None. run 과 item_no 는 run.py 가 채운다


def can_take(item):
    """크기, 예상 무게, 물건 앞의 틈으로 잡아도 되는지 정한다.

    Args:
        item: Item (크기 mm, 앞의 틈 m)

    Returns:
        잡아도 되면 None, 안 되면 알림 이름

    근거:
        docs/day05/functions_day05_v1.md F-06
    """
    thick, width, height = item.size
    if not TAKE["width_min_mm"] <= width <= TAKE["width_max_mm"]:
        return "need_gripper"
    area = width * height / (TAKE["plate_w_mm"] * TAKE["plate_h_mm"])
    kg = TAKE["kg_per_cm"] * thick / 10 * area                  # 두께와 넓이로 어림한 무게
    if kg + TAKE["gripper_kg"] > TAKE["load_max_kg"] or item.gap < TAKE["gap_min_m"]:
        return "cannot_move"
    return None


class Fsm:
    """상태 기계. 전이표 한 줄이 규칙 하나다."""

    def __init__(self):
        self.state = "S0"
        self.t = None                       # 앞 주기의 시각 (s)
        self.sec = 0.0                      # 이 상태에서 움직인 시간 (s). 시간 제한과 견준다
        self.log_sec = 0.0                  # 앞 기록 뒤로 움직인 시간 (s). 로그에 적는다
        self.slowed = False                 # 이 상태에서 33% 로 느려진 적이 있는지
        self.item = self.place = None       # 기억한 물건과 놓을 곳
        self.tries = {"S4": 0, "S8": 0}     # 잡기와 내려놓기를 실패한 횟수
        self.kg = 0.0                       # S6 에서 잰 무게 (kg)
        self.why = ("", "")                 # S11 에 온 전이 번호와 알림
        self.back = ""                      # S12 에 오기 전 상태
        self.heavy = False                  # 무게가 넘어서 S12 에 왔는지
        self.stopped = ""                   # S13 에 오기 전 상태
        self.need_run = False               # 실행을 눌러야 풀리는 정지인지

    def step(self, obs):
        """전이표에서 맞는 줄을 찾아 다음 상태로 가고, 할 일을 정한다.

        시간 제한과 다시 시도한 횟수도 센다.

        Args:
            obs: Obs (시각 s 와 잰 값 묶음)

        Returns:
            Command (상태 이름, 부분 이름, 집게 조이기/풀기, 알림 이름)

        근거:
            docs/day08/behavior_day08_v1.md ③
            docs/day05/functions_day05_v1.md F-09, F-13, F-16, F-19, F-22
        """
        o, a, g, b, now = obs, obs.arm, obs.grip, obs.buttons, self.state
        # ---- 시간: 움직인 동안만 센다
        dt = 0.0 if self.t is None else o.t - self.t
        self.t = o.t
        if now != "S13" and o.safety.speed > 0:
            self.sec += dt
            self.log_sec += dt
            self.slowed |= o.safety.speed < SPEED_MAX
        late = now in TIME and self.sec > TIME[now] * (TIME["slow_times"] if self.slowed else 1.0)

        # ---- 전이표에서 맞는 줄 찾기: 정지 → 실패 → 정상 순서. rule 은 전이표의 번호
        rule, to, notice = "", now, ""
        too_heavy = a.weight + TAKE["gripper_kg"] > TAKE["load_max_kg"]
        if now == "S13":
            self.need_run |= o.safety.need_run
            if not o.safety.reason:
                rule, to = "정지 4" if self.need_run else "정지 3", self.stopped
        elif o.safety.reason:
            rule, to = "정지 2" if o.safety.need_run else "정지 1", "S13"

        elif now == "S0":
            if b.laser:
                rule, to = "1", "S1"
            elif b.run and self.item and self.place:
                rule, to = "2", "S2"
            elif b.run:
                rule, to, notice = "2-1", "S11", "need_place"

        elif now == "S1":
            if late or (o.arrived and o.point is None):
                rule, to, notice = "3-1", "S11", "need_place"
            elif o.point is not None:                            # 찾으면 남은 자세는 보지 않는다
                rule, to, notice = "3", "S0", "found"

        elif now == "S2":
            bad = can_take(self.item) or ("" if o.path_found else "cannot_move")
            if bad or late or (o.arrived and o.spot is None):
                rule, to, notice = "4-1", "S11", bad or "need_place"
            elif o.arrived:
                rule, to = "4", "S3"

        elif now == "S3":
            if late or not o.path_found:
                rule, to, notice = "5-1", "S11", "cannot_move"
            elif o.arrived:
                rule, to = "5", "S4"

        elif now == "S4":                                        # 집게가 다 조인 뒤(holding) 판정한다
            tight = g.force >= LIMIT["grip_n"] and abs(g.pos - self.item.size[1]) <= LIMIT["grip_pos_mm"]
            if late or (g.holding and not tight):
                self.tries[now] += 1
                if self.tries[now] == 1:
                    rule, to = "6-1", "S3"
                else:
                    rule, to, notice = "6-2", "S11", "need_gripper"
            elif g.holding:
                rule, to, notice = "6", "S5", "gripped"

        elif now == "S5":
            if b.run and not o.clear:
                rule, to, notice = "7-1", "S12", "need_clear"
            elif b.run:
                rule, to = "7", "S6"

        elif now == "S6":
            over = (a.pull > LIMIT["pull_n"] or a.tilt > LIMIT["tilt_deg"] or too_heavy
                    or a.shoulder_torque > LIMIT["shoulder_nm"] or a.elbow_torque > LIMIT["elbow_nm"]
                    or a.wrist_torque > LIMIT["wrist_nm"])
            if over or late or o.spot is None:
                rule, to, notice = "8-1", "S12", "cannot_move"
            elif o.arrived:
                rule, to = "8", "S7"

        elif now == "S7":
            if late or a.tilt > LIMIT["tilt_deg"]:
                rule, to, notice = "9-1", "S12", "cannot_move"
            elif o.arrived:
                rule, to = "9", "S8"

        elif now == "S8":                                        # arrived: 모서리가 놓을 면의 높이까지 내려감
            lighter = a.weight < self.kg - LIMIT["touch_kg"]
            if not o.clear:
                rule, to, notice = "10-2", "S12", "need_clear"
            elif a.wrist_torque > LIMIT["wrist_nm"]:
                rule, to, notice = "10-2", "S12", "cannot_move"
            elif late or o.arrived != lighter:                   # 둘 중 하나만 맞으면 닿지 않은 것
                self.tries[now] += 1
                if self.tries[now] == 1:
                    rule, to = "10-1", "S7"
                else:
                    rule, to, notice = "10-2", "S12", "cannot_move"
            elif o.arrived:
                rule, to = "10", "S9"

        elif now == "S9":
            if late or (o.arrived and g.holding):
                rule, to, notice = "11-2", "S12", "grip_stuck"
            elif o.arrived and not o.placed:
                rule, to, notice = "11-1", "S11", "misplaced"
            elif o.arrived:
                rule, to, notice = "11", "S10", "done"

        elif now == "S10":
            if late:
                rule, to, notice = "12-1", "S11", "timeout"
            elif o.arrived:
                rule, to = "12", "S0"

        elif now == "S11":
            if b.laser:
                rule, to = "복구 1", "S1"
            elif b.run and self.why == ("4-1", "need_gripper"):
                rule, to = "복구 2", "S2"
            elif b.run and self.why[0] == "6-2":
                rule, to = "복구 3", "S4"
            elif b.run:
                rule, to = "복구 4", "S10"

        elif now == "S12" and b.run:
            if self.heavy:                                       # 실린 무게가 없어져야 푼다
                if a.weight <= LIMIT["touch_kg"]:
                    rule, to = "복구 6", "S9"
            elif self.back != "S5":
                rule, to = "복구 5", self.back
            elif o.clear:                                        # 막힌 자리를 비웠으면 바로 옮기기 시작한다
                rule, to = "7", "S6"
            else:
                notice = "need_clear"

        # ---- 전이: 기록할 것을 만들고, 기억할 것을 바꾼다
        event = None
        if rule:
            values = {"weight_kg": a.weight, "pull_n": a.pull, "tilt_deg": a.tilt, "shoulder_nm": a.shoulder_torque,
                      "elbow_nm": a.elbow_torque, "wrist_nm": a.wrist_torque, "grip_n": g.force, "grip_mm": g.pos}
            event = {"run": None, "item_no": None, "t": o.t, "rule": rule, "from": now, "to": to, "sec": self.log_sec,
                     "values": values, "tries": self.tries.get(now, 0), "speed": o.safety.speed, "notice": notice}
            self.log_sec = 0.0
            if to == "S13":
                self.stopped, self.need_run = now, o.safety.need_run
            elif now != "S13":                                   # 정지에서 돌아오면 시간을 이어서 센다
                self.sec, self.slowed = 0.0, False
            if rule == "3" and o.item is not None:
                self.item = o.item
            elif rule == "3":
                self.place = o.point
            elif rule == "8":
                self.kg = a.weight
            elif rule in ("11", "11-1"):                         # 옮긴 물건은 잊는다. 잘못 놓았어도 다시 잡으러 가지 않는다
                self.item = None
            if rule in ("6", "10") or to in ("S11", "S12"):
                self.tries = {"S4": 0, "S8": 0}
            if to == "S11":
                self.why = (rule, notice)
            elif to == "S12":
                self.back, self.heavy = now, rule == "8-1" and too_heavy
            self.state = to

        # ---- 할 일
        find, part, grip = WORK.get(to, ("", "", ""))
        if to == "S11" and self.why[0] == "6-2":                 # 집게를 풀고 물건 앞으로 물러난다
            part = "go"
        if g.holding and (to in ("S3", "S9") or (to == "S11" and part)):
            part, grip = "", "release"                           # 다 풀린 뒤에 움직인다
        if to == "S4" and o.arrived and not rule:                # 전이한 주기의 arrived 는 앞 부분의 것이다
            part, grip = "", "grasp"
        touching = to == "S8" and a.tilt >= LIMIT["touch_tilt_deg"]
        return Command(to, find, part, grip, touching, notice, event)
