"""팔 계산의 바탕: 저장소 위치, 역기구학, 자세 놓기, 관절 힘 한계, 광선. 판과 작업 순서는 모른다."""
from pathlib import Path

import mujoco
import numpy as np

import robots

ROOT = Path(__file__).resolve().parents[1]
POS_OK_MM, ROT_OK_DEG = 1.0, 1.0      # 닿음 판정 기준
W_ROT = 0.3                           # 자세 오차 가중치 (rad → m 눈금 맞추기)


def solve_ik(m, d, qadr, dadr, lo, hi, sid, tpos, tquat, q0, iters=500, lam=0.05):
    q = q0.copy()
    jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    cq, er_l = np.zeros(4), np.zeros(3)
    for _ in range(iters):
        d.qpos[qadr] = q
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        ep = tpos - d.site_xpos[sid]
        mujoco.mju_mat2Quat(cq, d.site_xmat[sid])
        mujoco.mju_subQuat(er_l, tquat, cq)          # 현재 자세 기준 회전 차이
        er = d.site_xmat[sid].reshape(3, 3) @ er_l
        if np.linalg.norm(ep) < 1e-4 and np.linalg.norm(er_l) < 1e-3:
            break
        mujoco.mj_jacSite(m, d, jp, jr, sid)
        J = np.vstack([jp[:, dadr], W_ROT * jr[:, dadr]])
        e = np.concatenate([ep, W_ROT * er])
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
        n = np.linalg.norm(dq)
        if n > 0.2:
            dq *= 0.2 / n
        q = np.clip(q + dq, lo, hi)
    d.qpos[qadr] = q
    mujoco.mj_kinematics(m, d)
    mujoco.mju_mat2Quat(cq, d.site_xmat[sid])
    mujoco.mju_subQuat(er_l, tquat, cq)
    return q, np.linalg.norm(tpos - d.site_xpos[sid]) * 1000, np.degrees(np.linalg.norm(er_l))


def unwrap(q, ref, lo, hi):
    """같은 자세를 뜻하는 각도(±2π) 중 ref 에 가장 가까운 것을 고른다."""
    q = q.copy()
    for i in range(len(q)):
        k = np.round((ref[i] - q[i]) / (2 * np.pi))
        if lo[i] <= q[i] + 2 * np.pi * k <= hi[i]:
            q[i] += 2 * np.pi * k
    return q


def make_seeds(lo, hi, n=40, seed=0):
    rng = np.random.default_rng(seed)
    home = robots.R.home
    return [home] + [np.clip(home + rng.normal(0, 1.2, len(home)), lo, hi) for _ in range(n - 1)]


def pose(m, d, qadr, q, full=True):
    """팔을 자세 q 로 놓고 멈춘 상태로 계산한다. full=False 면 위치만 (힘과 충돌은 계산하지 않아 빠름)"""
    d.qpos[:] = 0
    d.qpos[qadr] = q
    if full:
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
    else:
        mujoco.mj_kinematics(m, d)


def joint_limits(m, missing):
    """관절마다 모델에 적힌 힘 한계 N·m. 적혀 있지 않으면 missing"""
    lim = np.full(robots.R.n, float(missing))
    for a in range(m.nu):
        j = m.actuator_trnid[a, 0]
        for k, jn in enumerate(robots.R.joints):
            if j == m.joint(jn).id and m.actuator_forcelimited[a]:
                lim[k] = m.actuator_forcerange[a, 1]
    return lim


def ray(m, d, start, way):
    """start 에서 way(길이 1) 쪽으로 쏜 광선이 처음 닿는 거리 m (없으면 -1)와 닿은 블록 번호"""
    gid = np.zeros(1, np.int32)
    args = (m, d, start, way, None, 1, -1, gid)
    try:
        t = mujoco.mj_ray(*args)
    except TypeError:                                        # MuJoCo 버전에 따라 인자가 하나 더 있음
        t = mujoco.mj_ray(*args, None)
    return t, int(gid[0])
