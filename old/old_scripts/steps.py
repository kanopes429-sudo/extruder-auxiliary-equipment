"""부분별로 나눠 돌리기: 판 1장의 일을 일곱 부분으로 나누고, 바뀌지 않은 부분은 저장된 결과를 다시 쓴다.

  부분     하는 일                       고치는 파일
  spot     놓을 곳 정하기                place_rule.py
  look     놓을 자리가 보이는지 확인     see.py
  go       판 앞으로 가기                motion.py
  pick     잡기, 볼트 대기, 15mm 빼내기  pick.py
  weigh    무게 재고 놓을 곳 조정, 빼내기  weigh.py, reach.py
  carry    놓을 자리 위로 옮기기         motion.py
  place    내려놓고 물러나기             lay.py, drop_sim.py  (예전 거치대는 rack.py)

부분마다 "코드 + 장면 + 설정 + 시작 상태"로 열쇠를 만들고, 열쇠가 같으면 logs/cache/ 의 결과를 쓴다.
앞 부분의 결과가 달라지면 시작 상태가 달라지므로, 영향을 받는 뒷부분만 저절로 다시 계산된다.
주석만 고친 것은 바뀐 것으로 치지 않는다. logs/cache/ 는 지워도 된다 (다음 실행 때 다시 계산).
"""
import ast
import copy
import hashlib
import pickle

import numpy as np

import build_scene as bs
import metrics
from check_reach import ROOT
from common import snap

CACHE = ROOT / "old_logs" / "cache"
PARTS = ("spot", "look", "go", "pick", "weigh", "carry", "place")
BASE = ("common.py", "check_reach.py", "collision.py", "robots.py")
MOVE = BASE + ("motion.py", "motion_old.py", "optimizer.py", "planner.py")
LAY = BASE + ("place_rule.py", "reach.py", "lay.py", "drop_sim.py")
# 부분마다: 결과를 정하는 코드, 결과를 정하는 설정, 끝난 뒤 바뀌는 상태
CODE = dict(point=LAY, spot=LAY, go=MOVE, pick=BASE + ("pick.py",), weigh=LAY + ("weigh.py", "see.py"), look=MOVE + ("see.py", "lay.py"), carry=MOVE, home=MOVE,
            place=BASE + ("lay.py", "drop_sim.py", "rack.py"))
MOVE_SET = ("place", "die_R", "place_R")
SPOT_SET = MOVE_SET + ("spots", "lay_deg", "row_gap", "zone_r", "wrist_nm", "lift_nm", "elbow_nm", "plate_h", "grip_n")
MOVE_LIMIT = MOVE_SET + ("lift_nm", "elbow_nm", "wrist_nm")
SETTING = dict(point=SPOT_SET, spot=SPOT_SET, go=MOVE_SET, look=MOVE_SET + ("plate_h",), pick=MOVE_SET + ("pre", "post", "bolts"), carry=MOVE_LIMIT,
               weigh=SPOT_SET + ("post", "load_max"),
               home=MOVE_SET, place=MOVE_SET + ("lay_deg", "plate_h", "up_z", "rack_h", "stand_h", "grip_n"))
CHANGES = dict(point=("pointed",), spot=("slot", "base", "how", "rows"), go=("q", "st"), look=("q", "st"), pick=("q", "st"),
               weigh=("q", "st", "mass", "slot", "base", "how", "rows"), carry=("q", "st"), home=("q", "st"), place=("q", "st", "pile", "drops"))


def code_text(name):
    """주석과 줄바꿈 방식을 뺀 코드 내용"""
    return ast.dump(ast.parse((ROOT / "old_scripts" / name).read_text(encoding="utf-8")))


def plain(x):
    """열쇠로 쓸 수 있게 배열을 글자로 바꾼다"""
    if isinstance(x, np.ndarray):
        return (x.shape, x.astype(float).tobytes())
    if isinstance(x, dict):
        return tuple((k, plain(v)) for k, v in sorted(x.items()))
    if isinstance(x, (list, tuple)):
        return tuple(plain(v) for v in x)
    return x.item() if isinstance(x, np.generic) else x


def digest(*xs):
    return hashlib.sha256(repr(plain(xs)).encode()).hexdigest()[:24]


def save(path, data):
    """도중에 멈춰도 반쪽짜리 파일이 남지 않게, 다 쓴 뒤 이름을 바꾼다"""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_bytes(pickle.dumps(data))
    tmp.replace(path)


def pack(frames, first):
    """재생용 프레임: 같은 판 상태가 이어지면 한 번만 적는다"""
    out, states, last = [], [], None
    for q, st, si in frames:
        now = plain(st)
        if now != last:
            states.append(st)
            last = now
        out.append((q, len(states) - 1, si - first if si >= 0 else -1))
    return out, states


class StepCache:
    fresh = False          # True 면 저장된 결과를 쓰지 않고 다시 계산한다
    pointed = slot = how = None
    pile, base = None, 0.0

    def set_up(self, scene_arrays):
        self.rows, self.drops, self.last, self.done, self.mass = [], [], {}, [], self.W.mass
        self.scene_key = digest(scene_arrays, bs.PLATES, [metrics.plate_mass(t) for _, t in bs.PLATES])
        self.codes = {}

    def capture(self):
        """지금 상태 전부. 이것만 있으면 여기서부터 이어서 돌릴 수 있다"""
        return copy.deepcopy(dict(q=self.q, st=snap(self.st), rows=self.rows, slot=self.slot, base=self.base, how=self.how,
                                  pointed=self.pointed, mass=self.mass, pile=self.pile and self.pile.save(),
                                  drops=[{k: v for k, v in d.items() if k != "log"} for d in self.drops]))

    def restore(self, state):
        for k, v in copy.deepcopy(state).items():
            if k == "pile":
                if v is not None:
                    self.pile.load(v)
            else:
                setattr(self, k, v)
        self.W.mass = self.mass
        self.W.apply(self.st)
        self.sync_pose()

    def key(self, part, plate, inputs):
        if part not in self.codes:
            self.codes[part] = digest([code_text(f) for f in CODE[part]])
        seed = self.seed if part in ("point", "look", "go", "carry", "home") else None      # 난수를 쓰는 부분만
        return digest(part, plate, self.codes[part], self.scene_key, {k: self.spec.get(k) for k in SETTING[part]},
                      seed, type(self).__name__, self.q, snap(self.st), inputs)

    def step(self, part, plate, fn, inputs=()):
        """한 부분을 실행한다. 저장된 결과가 있으면 그것을 쓴다. fn 은 되면 True 를 돌려준다"""
        name = f"{plate}:{part}" if plate else part
        start = self.capture()
        f = CACHE / f"{part}_{self.key(part, plate, inputs)}.pkl"
        ns, nf, nd = len(self.segs), len(self.frames), len(self.drops)
        tag = f"{plate}→{self.slot}"
        reuse = f.exists() and not self.fresh
        if reuse:
            c = pickle.loads(f.read_bytes())
            ok = c["ok"]
            self.segs += [dict(sg, name=sg["name"].replace(c["tag"], tag)) for sg in c["segs"]]
            self.frames += [(q, c["states"][k], ns + si if si >= 0 else -1) for q, k, si in c["frames"]]
            self.restore({k: v for k, v in c["end"].items() if k != "drops"})
            self.drops += c["drops"]
        else:
            ok = bool(fn())
            frames, states = pack(self.frames[nf:], ns)
            end = self.capture()
            save(f, dict(ok=ok, tag=tag, segs=self.segs[ns:], frames=frames, states=states, drops=self.drops[nd:],
                         end={k: end[k] for k in CHANGES[part]}))
        self.done.append((name, reuse))
        self.last[name] = dict(start=start, end=self.capture(), ok=ok)
        return ok


def same(a, b):
    """두 끝 상태가 같은가"""
    skip = ("drops", "pointed")
    return plain({k: v for k, v in a.items() if k not in skip}) == plain({k: v for k, v in b.items() if k not in skip})


def gap_text(a, b):
    """두 끝 상태가 얼마나 다른가"""
    out = []
    if a["slot"] != b["slot"]:
        out.append(f"놓을 곳 {a['slot']} → {b['slot']}")
    dq = np.degrees(np.abs(np.asarray(a["q"]) - b["q"]).max())
    if dq:
        out.append(f"끝난 팔 자세 최대 {dq:.2g}° 차이")
    pa, pb = a["st"]["placed"], b["st"]["placed"]
    mm = max([1000 * np.linalg.norm(np.asarray(pa[n][0]) - pb[n][0]) for n in pa if n in pb] or [0])
    if mm:
        out.append(f"놓인 판 최대 {mm:.2g}mm 차이")
    return ", ".join(out) or "그 밖의 상태가 다름"
