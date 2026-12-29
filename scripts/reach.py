"""든 무게에 따라 팔을 뻗어도 되는 거리(한계 가동 범위). 무거울수록 어깨 힘이 커져 가까운 곳에만 놓을 수 있다.

    uv run python scripts/reach.py          # 무게별 표와 그림 (docs/day07/img/reach_load_v1.png)
거리는 어깨 회전 축에서 놓을 자리까지의 수평 거리 m. 어깨·팔꿈치·손목 힘이 제한 안이고 손끝이 닿는 가장 먼 곳이다.
주변 장비와 부딪히는지는 보지 않는다 (그것은 놓을 때마다 lay.py 가 확인).
"""
import mujoco
import numpy as np

import build_scene as bs
import metrics
from check_reach import POS_OK_MM, ROT_OK_DEG, solve_ik
from common import branch

STEP_R = 0.02                     # 거리를 살피는 간격 m
START_R, END_R = 0.70, 2.10
STILL = 0.97                      # 자리를 정할 때, 멈춘 자세의 힘은 제한의 97% 까지만. 남긴 3% 로 천천히(약 2초에) 내릴 수 있다


class Reach:
    def real_kg(self, plate):
        """실제 판 무게 (시뮬레이션의 정답 값. 로봇은 재기 전에는 모름)"""
        return self.actual.get(plate, metrics.plate_mass(dict(bs.PLATES)[plate]))

    def reach_limit(self, plate, kg=None):
        """이 판을 들고 놓을 수 있는 가장 먼 거리 m. kg 를 주지 않으면 잰 무게(재기 전에는 어림값)로 계산"""
        if kg is None:
            kg = self.mass.get(plate, metrics.plate_mass(dict(bs.PLATES)[plate]))
        if not hasattr(self, "_far"):
            self._far = {}
        if (plate, round(kg, 2)) not in self._far:
            self._far[plate, round(kg, 2)] = self._scan(plate, kg)
        return self._far[plate, round(kg, 2)]

    def _scan(self, plate, kg):
        qadr, dadr, lo, hi, sid = self.ik
        m, d, sp, th = self.m, self.d, self.spec, dict(bs.PLATES)[plate]
        keep_mass, keep_base = self.W.mass, self.base
        self.W.mass, self.base = {plate: kg}, 0.0
        self.W.apply(dict(self.st, carry=plate, laying=True))
        self.lay_yaw(1.0, 1.0)
        shape = branch(self.q)
        qs, far = {}, 0.0
        for r in np.arange(START_R, END_R, STEP_R):
            slot = f"{self.arm_base[0] + r}/{self.arm_base[1]}"
            ok = True
            for k, (deg, up) in enumerate(((0, 0.35), (sp["lay_deg"], 0.0005))):
                p, o = self.lay_pose(slot, th, deg, up, yaw=self.arm_yaw(*self.spot(slot)))
                best = None
                for q0 in [qs[k]] if k in qs else [self.q] + list(self.seeds):
                    q, pe, re_ = solve_ik(m, d, qadr, dadr, lo, hi, sid, p, o, q0)
                    if pe < POS_OK_MM and re_ < ROT_OK_DEG and branch(q) == shape:
                        best = q
                        break
                if best is None:
                    ok = False
                    break
                qs[k] = best
                d.qpos[:], d.qvel[:] = 0, 0
                d.qpos[qadr] = best
                mujoco.mj_forward(m, d)
                lift, elbow, wrist = np.abs(d.qfrc_bias[dadr[1:4]])
                ok = ok and lift <= STILL * sp["lift_nm"] and elbow <= STILL * sp["elbow_nm"] and wrist <= STILL * sp["wrist_nm"]
            if ok:
                far = r
            elif far:
                break
        self.W.mass, self.base = keep_mass, keep_base
        self.W.apply(self.st)
        self.sync_pose()
        return round(float(far), 2)


def main():
    import contextlib
    import io

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    import plan_path as pp
    from check_reach import ROOT
    from torque_table import pick_font

    class Stop(Exception):
        pass
    got = {}

    def table(job, plan):
        job.begin()
        g = job.m.body("gripper").id
        full = float(job.m.body_subtreemass[g])
        body = float(job.m.body_mass[g])
        for grip in (full - bs.VERSIONS["v5"]["drive_kg"], full):
            job.W.m0 = body + grip - full
            job._far = {}
            for kg in range(0, 27, 2):
                got[round(grip, 1), kg] = job.reach_limit("P6", kg)
        raise Stop
    keep, pp.TaskJob.run = pp.TaskJob.run, table
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pp.run_case("v5", "right", quiet=True, write_logs=False)
    except Stop:
        pass
    pp.TaskJob.run = keep
    grips = sorted({k[0] for k in got})
    print("놓을 수 있는 가장 먼 거리 m (어깨 축에서. 부딪힘은 따로 확인)")
    print(f"{'판 무게 kg':<10}" + "".join(f"{'집게 ' + str(g) + 'kg':>14}" for g in grips))
    kgs = sorted({k[1] for k in got})
    for kg in kgs:
        print(f"{kg:<12}" + "".join(f"{got[g, kg]:>16.2f}" for g in grips))
    plt.rcParams["font.family"], plt.rcParams["axes.unicode_minus"] = pick_font(), False
    fig, ax = plt.subplots(figsize=(7.5, 4.4), layout="constrained")
    for g, c in zip(grips, ("#9AA5B1", "#4C78A8")):
        ax.plot(kgs, [got[g, k] for k in kgs], "o-", color=c, label=f"집게 {g}kg" + (" (구동부 없음)" if g == grips[0] else " (구동부 포함, 가정)"))
    for kg, nm in ((16, "4cm 판"), (20, "5cm 판")):
        ax.axvline(kg, color="#C0392B", lw=1, ls=":")
        ax.text(kg + 0.2, ax.get_ylim()[1], nm, color="#C0392B", va="top")
    ax.set(xlabel="판 무게 (kg)", ylabel="어깨 축에서 놓을 자리까지 (m)", title="무거울수록 가까운 곳에만 놓을 수 있다")
    ax.grid(alpha=0.3)
    ax.legend()
    img = ROOT / "docs" / "day07" / "img" / "reach_load_v1.png"
    img.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(img, dpi=110)
    print("저장:", img.relative_to(ROOT))


if __name__ == "__main__":
    main()
