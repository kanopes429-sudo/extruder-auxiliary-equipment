"""P3020 근사 모델 확인: URDF 값으로 직접 계산한 플랜지 위치·방향과 MuJoCo 모델이 같은지.

    uv run python scripts/check_p3020_fk.py

확인 1: 무작위 자세 200개에서 플랜지(attachment_site) 위치 차이 (정상: 0.01mm 미만)
확인 2: 손목(j5) = 180° - (어깨 j2 + 팔꿈치 j3) 이면 플랜지가 늘 아래를 보는지 (집게 기둥 수직 조건)
"""
import mujoco
import numpy as np

from make_p3020 import HOME, JOINTS, OUT


def rpy_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def urdf_fk(q):
    """URDF 관절표로 직접 계산 (MuJoCo 를 쓰지 않음). q = 움직이는 관절 5개"""
    T, k = np.eye(4), 0
    for _, _, _, xyz, rpy, act, *_ in JOINTS:
        A = np.eye(4)
        A[:3, :3], A[:3, 3] = rpy_mat(*rpy), xyz
        T = T @ A
        if act:
            c, s = np.cos(q[k]), np.sin(q[k])
            Rz = np.eye(4)
            Rz[:2, :2] = [[c, -s], [s, c]]
            T = T @ Rz
            k += 1
    return T


def main():
    m = mujoco.MjModel.from_xml_path(str(OUT / "p3020.xml"))
    d = mujoco.MjData(m)
    names = [j[0] for j in JOINTS if j[5]]
    qadr = [m.jnt_qposadr[m.joint(n).id] for n in names]
    sid = m.site("attachment_site").id
    rng = np.random.default_rng(0)
    errs, rerr = [], []
    for _ in range(200):
        q = rng.uniform(-np.pi, np.pi, 5)
        d.qpos[qadr] = q
        mujoco.mj_kinematics(m, d)
        T = urdf_fk(q)
        errs.append(np.linalg.norm(d.site_xpos[sid] - T[:3, 3]) * 1000)
        rerr.append(np.abs(d.site_xmat[sid].reshape(3, 3) - T[:3, :3]).max())
    print(f"[확인 1] 무작위 자세 200개: 플랜지 위치 차이 최대 {max(errs):.4f} mm, 방향 행렬 차이 최대 {max(rerr):.1e}")

    tilts = []
    for _ in range(500):
        q = rng.uniform(-1.5, 1.5, 5)
        q[3] = np.pi - q[1] - q[2]
        d.qpos[qadr] = q
        mujoco.mj_kinematics(m, d)
        z = d.site_xmat[sid].reshape(3, 3)[:, 2]
        tilts.append(np.degrees(np.arccos(np.clip(-z[2], -1, 1))))
    print(f"[확인 2] j5 = 180° - j2 - j3 로 둔 자세 500개: 플랜지가 아래에서 벗어난 각도 최대 {max(tilts):.1e}°")

    d.qpos[qadr] = HOME
    mujoco.mj_kinematics(m, d)
    print(f"대기 자세 플랜지 위치 (로봇 받침 기준) {np.round(d.site_xpos[sid], 3)} m, 로봇 질량 {m.body_subtreemass[1]:.1f} kg")
    ok = max(errs) < 0.01 and max(tilts) < 0.01      # URDF 가 90° 를 1.5708 로 적어 생기는 오차(약 0.001°)는 허용
    print("결론:", "모델이 URDF 와 같음" if ok else "차이가 있음 — 결과를 확인하세요")


if __name__ == "__main__":
    main()
