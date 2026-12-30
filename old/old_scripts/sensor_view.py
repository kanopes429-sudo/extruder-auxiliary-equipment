"""센서 시뮬레이션 뷰어: 로봇이 판 6장을 옮기는 동안 작업자가 돌아다니고, 스캐너가 작업자를 보는지 눈으로 확인한다.

    uv run python scripts/sensor_view.py               # 스캐너 4대 (카트 윗면 귀퉁이)
    uv run python scripts/sensor_view.py --at 6        # 작업자를 6번 자리(카트 바로 뒤)에 세워 두고 시작
    uv run python scripts/sensor_view.py --off 1       # 1번 스캐너를 끄고 시작 = 고장 났을 때 확인
    uv run python scripts/sensor_view.py --side left   # 왼쪽 통로
    uv run python scripts/sensor_view.py --speed 2     # 2배속

화면 보는 법
    빨강·파랑·보라·초록 선 = 스캐너 1번·2번·3번·4번 광선 (앞·라인 쪽, 앞·통로 쪽, 뒤·라인 쪽, 뒤·통로 쪽). 굵은 노란 선 = 작업자에 닿은 광선
    작업자 초록 = 감지됨, 빨강 = 아무 스캐너도 못 봄
키
    Space = 멈춤·계속      Enter = 작업자를 다음 자리로 (누른 뒤로는 그 자리에 계속 서 있음)
    Up = 끌 스캐너 바꾸기 (없음 → 1 → 2 → 3 → 4 → 없음)      Down = 광선 숨기기·보이기      Right = 로봇을 다음 판으로
    ] 와 [ = 카메라 바꾸기 (die_cam, rack_cam 이 보는 화면)      Esc = 자유 시점

로봇 반응 (R-04·R-05 를 보여 주기 위한 화면용 규칙. 실제 제어 코드는 아직 없음)
    감지된 작업자가 팔에서 0.5m 이내이거나 금형 앞 틈 안 → STOP,  1.0m 이내 → SLOW(속도 절반),  그 밖 → RUN
    감지하지 못하면 작업자가 가까워도 그대로 움직인다 = 사각이 왜 위험한지 보이는 부분
작업자는 라인을 가로질러 걸을 수 없어서, 반대편 통로와 카트 쪽 통로 사이는 건너뛰어 나타난다.

로봇 경로는 plan_path.py 로 계산해 logs/view_path_v3_<통로>.json 에 저장해 두고 다시 쓴다.
장면이나 경로 코드가 바뀌면 자동으로 다시 계산한다 (2~3분).
"""
import argparse
import hashlib
import json
import time

import mujoco
import mujoco.viewer
import numpy as np

import build_scene as bs
import metrics
import plan_path as pp
import robots
import sensor_check as sc
from check_reach import ROOT

DT = 0.02                          # 경로 한 칸의 시간 s (plan_path.py 재생과 같음)
SENSE_EVERY = 0.1                  # 스캐너 계산 간격 s
WALK = 0.9                         # 작업자 걷는 속도 m/s
DWELL = 5.0                        # 작업자가 한 자리에 머무는 시간 s
STOP_M, SLOW_M = 0.5, 1.0          # R-04, R-05
MIN_HITS = 3                       # 광선이 이만큼 닿으면 감지 (sensor_check.py 와 같음)
BEAM_RGBA = ([0.91, 0.30, 0.24, 0.30], [0.18, 0.53, 0.76, 0.30], [0.56, 0.27, 0.68, 0.30], [0.06, 0.61, 0.54, 0.30])
HIT_RGBA = [1.0, 0.85, 0.0, 1.0]
CODE = ("plan_path.py", "steps.py", "common.py", "motion.py", "motion_old.py", "pick.py", "rack.py", "check_reach.py", "collision.py",
        "optimizer.py", "planner.py", "robots.py")   # 바뀌면 경로를 다시 계산


def stops(s):
    """작업자가 들르는 자리: (한글 이름, 화면 글, 그 자리까지 걷는 점들). 점 목록 앞이 None 이면 건너뛰어 나타남"""
    return [("반대편 통로 대기", "far aisle", [None, (-0.60, -s * 1.20)]),
            ("금형 앞 틈 안 (볼트 해체)", "in die gap", [(0.41, -s * 1.20), (0.41, -s * 0.45)]),
            ("거치대 앞 (판 가져가기)", "front of rack", [None, (1.75, s * 0.85)]),
            ("카트 쪽 통로", "cart aisle", [(1.75, s * 1.55), (1.20, s * 1.55)]),
            ("카트 옆", "beside cart", [(0.20, s * 1.55)]),
            ("카트 바로 뒤", "behind cart", [(-0.60, s * 1.55), (-0.60, s * 0.85)])]


# ---------------------------------------------------------------- 로봇 경로 (저장해 두고 다시 씀)
def path_key(side):
    h = hashlib.sha256()
    for p in [ROOT / "old_scenes" / f"scene_v3_{side}.xml", ROOT / "old_scenes" / f"targets_v3_{side}.json",
              *(ROOT / "old_scripts" / n for n in CODE)]:
        h.update(p.read_text(encoding="utf-8").encode("utf-8"))      # 줄바꿈 형식(CRLF/LF)이 달라도 같은 값
    return h.hexdigest()


def load_path(side):
    f = ROOT / "old_logs" / f"view_path_v3_{side}.json"
    key = path_key(side)
    if f.exists():
        data = json.loads(f.read_text(encoding="utf-8"))
        if data["key"] == key:
            print(f"로봇 경로: 저장해 둔 {f.relative_to(ROOT)} 사용")
            return data
    print("로봇 경로를 계산합니다. 2~3분 걸리고, 다음 실행부터는 바로 시작합니다.")
    job = pp.run_case("v3", side, quiet=True, write_logs=False)["job"]
    states, index, frames = [], {}, []
    for q, st, si in job.frames:
        js = json.dumps(dict(removed=st["removed"], carry=st["carry"], zones=st.get("zones"),
                             placed={k: [np.round(v[0], 5).tolist(), np.round(v[1], 6).tolist()] for k, v in st["placed"].items()}))
        if js not in index:
            index[js] = len(states)
            states.append(json.loads(js))
        frames.append([np.round(q, 5).tolist(), index[js], si])
    data = dict(key=key, segments=[sg["name"] for sg in job.segs], states=states, frames=frames)
    f.parent.mkdir(exist_ok=True)
    f.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    print(f"로봇 경로 저장: {f.relative_to(ROOT)}")
    return data


# ---------------------------------------------------------------- 시뮬레이션
class Sim:
    def __init__(self, side, off=0):
        self.s = s = -1 if side == "right" else 1
        self.path = load_path(side)
        self.m = m = mujoco.MjModel.from_xml_path(str(ROOT / "old_scenes" / f"scene_v3_{side}.xml"))
        self.d = d = mujoco.MjData(m)
        R = robots.detect(m)
        self.qadr = [m.jnt_qposadr[m.joint(n).id] for n in R.joints]
        metrics.KG_PER_CM = bs.VERSIONS["v3"]["plate_kg_per_cm"]
        self.world = pp.World(m, d)
        self.wk = m.geom("worker").id
        mujoco.mj_forward(m, d)
        # 화면만: 앞을 가리는 물체는 반투명, 목표 점은 숨김
        for n, a in (("neighbor_A", 0.10), ("neighbor_B", 0.10), ("downstream", 0.35)):
            m.geom_rgba[m.geom(n).id, 3] = a
        for k in range(m.nsite):
            if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_SITE, k) or "").startswith("T"):
                m.site_rgba[k, 3] = 0
        # 팔 (카트에 고정된 받침은 빼고) : 작업자까지 거리를 잴 블록
        mount, base = m.body("robot_mount").id, {m.body(b).id for b in R.base_bodies}
        self.arm = [g for g in range(m.ngeom)
                    if m.body_rootid[m.geom_bodyid[g]] == mount and m.geom_bodyid[g] not in base | {mount}]
        self.scan = [sc.scan_beams(m, d, k) for k in (1, 2, 3, 4)]          # 스캐너 4대: 자리는 장면 파일에서 읽음
        self.off, self.beams_on, self.paused = off, True, False             # off = 꺼 둔 스캐너 번호 (0 = 없음)
        self.auto = True                                       # 작업자가 5초마다 저절로 옮겨 다님. Enter 를 누르면 꺼짐
        self.stops = stops(s)
        self.si, self.way, self.wait = -1, [], 0.0
        self.pos = np.array([-0.60, -s * 1.20])
        self.next_stop()
        self.fi, self.state, self.t_sense = 0.0, None, 1e9
        self.ends, self.hits, self.seen, self.dist, self.mode = [None] * 4, [0] * 4, False, 9.9, "RUN"
        self.last_msg = None
        self.step(0.0)

    # ---- 작업자
    def next_stop(self):
        if self.way:                                            # 걷는 중에 넘기면 지금 자리는 도착한 것으로 (설비를 뚫고 걷지 않게)
            self.pos = np.array(self.way[-1], float)
        self.si = (self.si + 1) % len(self.stops)
        self.way, self.wait = list(self.stops[self.si][2]), DWELL
        self.arrived = False

    def walk(self, dt):
        if self.way and self.way[0] is None:
            self.way.pop(0)
            self.pos = np.array(self.way.pop(0), float)
        left = WALK * dt
        while self.way and left > 0:
            v = np.array(self.way[0]) - self.pos
            n = np.linalg.norm(v)
            if n <= left:
                self.pos, left = np.array(self.way.pop(0), float), left - n
            else:
                self.pos, left = self.pos + v / n * left, 0
        if not self.way:
            if not self.arrived:
                self.arrived, self.t_sense = True, 1e9          # 도착하면 바로 다시 잰다
            self.wait -= dt
            if self.wait <= 0 and self.auto:
                self.next_stop()

    # ---- 로봇
    def next_plate(self):
        """다음 판의 첫 구간으로"""
        fr, seg = self.path["frames"], self.path["segments"]
        tag = lambda k: seg[fr[k][2]].split(" ")[0] if fr[k][2] >= 0 else ""
        k, now = int(self.fi), tag(int(self.fi))
        while k < len(fr) and tag(k) in (now, ""):
            k += 1
        self.fi = float(k if k < len(fr) else 0)

    # ---- 스캐너
    def sense(self):
        m, d, gid = self.m, self.d, np.array([-1], dtype=np.int32)
        for i, (o, dirs) in enumerate(self.scan):
            if i + 1 == self.off:
                self.ends[i], self.hits[i] = None, 0
                continue
            ends, on = np.empty((len(dirs), 3)), np.zeros(len(dirs), bool)
            for k, v in enumerate(dirs):
                t = sc.ray(m, d, o, v, gid)
                t = sc.SCAN_MAX if (t < 0 or t > sc.SCAN_MAX) else t
                ends[k] = o + v * t
                on[k] = gid[0] == self.wk and t < sc.SCAN_MAX
            self.ends[i], self.hits[i] = (ends, on), int(on.sum())
        self.seen = max(self.hits) >= MIN_HITS
        self.dist = min(mujoco.mj_geomDistance(m, d, g, self.wk, 3.0, None) for g in self.arm if m.geom_rgba[g, 3] > 0)
        gap = bs.VERSIONS["v3"]["gap"]
        in_gap = bs.STACK - 0.15 < self.pos[0] < bs.STACK + gap + 0.15 and abs(self.pos[1]) < 0.60
        self.mode = "RUN"
        if self.seen:
            self.mode = "STOP" if (self.dist < STOP_M or in_gap) else "SLOW" if self.dist < SLOW_M else "RUN"
        self.m.geom_rgba[self.wk] = [0.15, 0.70, 0.30, 0.6] if self.seen else [0.90, 0.10, 0.10, 0.7]

    def step(self, dt):
        """dt 초만큼 진행"""
        m, d = self.m, self.d
        self.walk(dt)
        m.geom_pos[self.wk] = [self.pos[0], self.pos[1], 0.85]
        self.fi += dt / DT * {"RUN": 1.0, "SLOW": 0.5, "STOP": 0.0}[self.mode]
        if self.fi >= len(self.path["frames"]):
            self.fi = 0.0
        q, st, self.seg = self.path["frames"][int(self.fi)]
        if st != self.state:
            x = self.path["states"][st]
            zones = tuple(x["zones"]) if isinstance(x["zones"], list) else x["zones"]
            self.world.apply(dict(x, zones=zones, placed={k: (np.array(v[0]), np.array(v[1])) for k, v in x["placed"].items()}))
            self.state = st
        d.qpos[:] = 0
        d.qpos[self.qadr] = q
        mujoco.mj_forward(m, d)
        self.t_sense += dt
        if self.t_sense >= SENSE_EVERY:
            self.t_sense = 0.0
            self.sense()

    # ---- 화면
    def draw(self, scn):
        """광선·스캐너 자리를 그린다. scn = 뷰어의 user_scn"""
        def add(kind, rgba, size=(0, 0, 0), pos=(0, 0, 0)):
            if scn.ngeom >= scn.maxgeom:
                return None
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, kind, np.array(size, float), np.array(pos, float), np.eye(3).flatten(), np.array(rgba, np.float32))
            scn.ngeom += 1
            return g
        for i, (o, _) in enumerate(self.scan):
            if self.ends[i] is None:
                continue
            add(mujoco.mjtGeom.mjGEOM_SPHERE, BEAM_RGBA[i][:3] + [1.0], (0.045, 0, 0), o)
            if not self.beams_on:
                continue
            ends, on = self.ends[i]
            for k in range(len(ends)):
                if on[k] or k % 3 == 0:                    # 닿은 광선은 모두, 나머지는 3개 중 1개만 그림 (계산은 전부)
                    g = add(mujoco.mjtGeom.mjGEOM_LINE, HIT_RGBA if on[k] else BEAM_RGBA[i])
                    if g is not None:
                        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_LINE, 4.0 if on[k] else 1.0, o, ends[k])

    def texts(self):
        """화면 글 (뷰어 글꼴에 한글이 없어 영어로)"""
        seg = f"{self.seg + 1}/{len(self.path['segments'])}" if self.seg >= 0 else "-"
        who = "+".join(str(i + 1) for i, n in enumerate(self.hits) if n >= MIN_HITS)
        left = "worker\nscanner 1/2/3/4 hits\ndetected\narm - worker\nrobot\nsegment"
        right = (f"{self.stops[self.si][1]}{'' if self.arrived else ' (walking)'}\n"
                 f"{' / '.join('off' if i + 1 == self.off else str(n) for i, n in enumerate(self.hits))}\n"
                 f"{'YES by ' + who if self.seen else 'NO - BLIND SPOT'}\n{self.dist:.2f} m\n"
                 f"{'PAUSED' if self.paused else self.mode}\n{seg}")
        return left, right

    def report(self):
        """작업자가 자리에 도착했거나 감지가 바뀌면 터미널에 한 줄"""
        msg = (self.si, self.seen, self.off)
        if not self.arrived or msg == self.last_msg:
            return
        self.last_msg = msg
        who = "·".join(f"{i + 1}번" for i, n in enumerate(self.hits) if n >= MIN_HITS)
        ko = {"RUN": "정상 속도", "SLOW": "절반 속도", "STOP": "정지"}[self.mode]
        warn = ""
        if not self.seen:
            warn = "  ← 사각" + (": 멈춰야 하는 거리인데 그대로 움직임" if self.dist < STOP_M
                               else ": 느려져야 하는 거리인데 그대로 움직임" if self.dist < SLOW_M else "")
        beams = " / ".join(f"{'-' if i + 1 == self.off else n:>3}" for i, n in enumerate(self.hits))
        print(f"  {self.stops[self.si][0]:<18} 광선 {beams}   "
              f"{'감지 (' + who + ')' if self.seen else '감지 못 함'}   팔까지 {self.dist:.2f}m   로봇 {ko}{warn}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", default="right", choices=["right", "left"])
    ap.add_argument("--off", type=int, default=0, choices=range(5), help="꺼 둘 스캐너 번호 (고장 확인)")
    ap.add_argument("--at", type=int, default=None, choices=range(1, 7),
                    help="작업자를 세워 둘 자리: 1 반대편 통로, 2 틈 안, 3 거치대 앞, 4 카트 쪽 통로, 5 카트 옆, 6 카트 바로 뒤")
    ap.add_argument("--speed", type=float, default=1.0, help="재생 속도 배수")
    a = ap.parse_args()
    sim = Sim(a.side, a.off)
    if a.at:
        sim.auto, sim.si, sim.way = False, a.at - 2, []
        sim.next_stop()
        sim.pos, sim.way = np.array(sim.way[-1], float), []
    todo = []                                              # 키 입력은 다른 스레드에서 오므로 모아 두고 아래 반복문에서 처리
    print("\nSpace 멈춤 · Enter 작업자 다음 자리 · Up 끌 스캐너 바꾸기 · Down 광선 숨기기 · Right 다음 판 · ] 카메라 · Esc 자유 시점")
    print("창을 닫으면 끝납니다.\n  작업자 자리          광선 1번/2번/3번/4번")
    with mujoco.viewer.launch_passive(sim.m, sim.d, key_callback=todo.append, show_left_ui=False, show_right_ui=False) as v:
        v.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        v.cam.lookat[:] = [0.45, sim.s * 0.45, 0.6]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 5.2, -120 * sim.s, -50
        v.opt.geomgroup[3] = 1                             # 센서 기둥·스캐너 보이기
        last = time.time()
        while v.is_running():
            now = time.time()
            dt, last = min(now - last, 0.1) * a.speed, now
            while todo:
                key = todo.pop(0)
                if key == 32:
                    sim.paused = not sim.paused
                elif key in (257, 335):
                    sim.auto = False
                    sim.next_stop()
                elif key == 265:
                    sim.off, sim.t_sense = (sim.off + 1) % 5, 1e9
                elif key == 264:
                    sim.beams_on = not sim.beams_on
                elif key == 262:
                    sim.next_plate()
            with v.lock():
                sim.step(0.0 if sim.paused else dt)
                v.user_scn.ngeom = 0
                sim.draw(v.user_scn)
            v.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT, *sim.texts()))
            sim.report()
            v.sync()
            time.sleep(max(0.0, 0.02 - (time.time() - now)))


if __name__ == "__main__":
    main()
