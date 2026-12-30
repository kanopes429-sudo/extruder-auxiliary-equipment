"""빈 공간 이동 경로 계획: RRT-Connect (관절 공간) + 지름길 다듬기.

    출발 자세와 도착 자세에서 나무를 하나씩 키운다. 무작위 자세를 하나 뽑아 한쪽 나무를 그쪽으로
    조금(step) 뻗고, 다른 쪽 나무는 그 점까지 이어질 때까지 계속 뻗는다. 두 나무가 만나면 경로.
    뻗을 때마다 collision.Checker 로 선분 전체를 검사하므로, 겹치는 길은 처음부터 만들지 않는다.

같은 난수 씨앗이면 같은 경로가 나온다.
"""
import numpy as np


class PlanError(Exception):
    pass


def _window(qs, qg, lo, hi):
    """무작위 자세를 뽑을 범위: 출발·도착 사이 ± 90°, 관절 범위 안 (±360° 로 크게 도는 해를 막는다)"""
    a = np.minimum(qs, qg) - np.pi / 2
    b = np.maximum(qs, qg) + np.pi / 2
    return np.maximum(a, lo), np.minimum(b, hi)


def rrt_connect(edge_ok, is_ok, qs, qg, lo, hi, seed=0, step=0.25, max_iter=3000):
    """edge_ok(q0, q1) / is_ok(q) 는 collision.Checker 를 감싼 함수. 반환: 관절 자세 목록 (qs … qg)"""
    if not is_ok(qs):
        raise PlanError("출발 자세가 안전하지 않음")
    if not is_ok(qg):
        raise PlanError("도착 자세가 안전하지 않음")
    if edge_ok(qs, qg):
        return [qs.copy(), qg.copy()]
    rng = np.random.default_rng(seed)
    wlo, whi = _window(qs, qg, lo, hi)
    trees = [([qs.copy()], [-1]), ([qg.copy()], [-1])]       # (자세 목록, 부모 번호)

    def nearest(tree, q):
        return int(np.argmin(np.linalg.norm(np.asarray(tree[0]) - q, axis=1)))

    def extend(tree, q):
        """tree 를 q 쪽으로 한 번 뻗는다. 반환: ('reached'|'advanced'|'trapped', 새 점 번호)"""
        i = nearest(tree, q)
        qn = tree[0][i]
        dv = q - qn
        dist = np.linalg.norm(dv)
        qnew = q.copy() if dist <= step else qn + dv * (step / dist)
        if not edge_ok(qn, qnew):
            return "trapped", -1
        tree[0].append(qnew)
        tree[1].append(i)
        return ("reached" if dist <= step else "advanced"), len(tree[0]) - 1

    def connect(tree, q):
        while True:
            st, j = extend(tree, q)
            if st != "advanced":
                return st, j

    def trace(tree, j):
        out = []
        while j != -1:
            out.append(tree[0][j])
            j = tree[1][j]
        return out

    a, b = 0, 1
    for it in range(max_iter):
        qr = qg.copy() if rng.random() < 0.1 else rng.uniform(wlo, whi)   # 10% 는 도착점 쪽으로
        st, ja = extend(trees[a], qr)
        if st != "trapped":
            st2, jb = connect(trees[b], trees[a][0][ja])
            if st2 == "reached":
                pa, pb = trace(trees[a], ja), trace(trees[b], jb)
                path = pa[::-1] + pb[1:] if a == 0 else pb[::-1] + pa[1:]
                return path
        a, b = b, a
    raise PlanError(f"{max_iter}번 안에 경로를 못 찾음")


def shortcut(path, edge_ok, seed=0, iters=150):
    """경로에서 임의의 두 점을 골라 그 사이를 곧장 이어도 안전하면 중간 점을 지운다 (불필요한 꺾임 제거)"""
    rng = np.random.default_rng(seed)
    path = [p.copy() for p in path]
    for _ in range(iters):
        if len(path) <= 2:
            break
        i, j = sorted(rng.choice(len(path), 2, replace=False))
        if j - i < 2:
            continue
        if edge_ok(path[i], path[j]):
            path = path[: i + 1] + path[j:]
    return path


def densify(path, res=0.02):
    """재생·검사용으로 촘촘하게: 한 칸에 관절이 res(rad) 이상 움직이지 않게"""
    out = [path[0].copy()]
    for q0, q1 in zip(path[:-1], path[1:]):
        n = max(1, int(np.ceil(np.abs(q1 - q0).max() / res)))
        for k in range(1, n + 1):
            out.append(q0 + (q1 - q0) * k / n)
    return out


def smooth_time(path, res=0.02):
    """꺾이는 점에서 덜컥거리지 않게, 각 직선 조각의 처음과 끝을 천천히 (코사인 가감속) 촘촘하게 만든다"""
    out = [path[0].copy()]
    for q0, q1 in zip(path[:-1], path[1:]):
        n = max(2, int(np.ceil(np.abs(q1 - q0).max() / res * 1.5)))
        for k in range(1, n + 1):
            w = 0.5 - 0.5 * np.cos(np.pi * k / n)
            out.append(q0 + (q1 - q0) * w)
    return out
