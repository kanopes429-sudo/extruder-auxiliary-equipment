"""경로 최적화 (STOMP 방식): 처음 경로를 조금씩 흔들어 보고 점수가 낮아지는 쪽으로 옮겨 간다.

    경로 = 출발 자세 + 중간 자세 N개 + 도착 자세 (관절 공간)
    점수 = 자세마다의 점수 합 (부딪힘·여유 부족, 관절 토크, 판 기울기, 관절 범위)
         + 매끄러움 점수 (관절 속도·가속도의 제곱 합 → 이동량과 덜컥거림을 함께 줄임)

    한 번 돌 때마다
      1) 매끄러운 잡음을 섞은 경로 K개를 만든다 (잡음도 매끄럽게 만들어 경로가 들쭉날쭉해지지 않게)
      2) 각 경로의 자세마다 점수를 매긴다
      3) 자세(시점)마다, 점수가 낮은 경로의 잡음에 더 큰 무게를 줘서 평균을 낸다
      4) 그 평균만큼 옮긴 경로가 전체 점수를 낮추면 받아들이고, 아니면 잡음 크기를 줄여 다시 찾는다
    미분이 필요 없어서 부딪힘처럼 갑자기 바뀌는 점수도 그대로 쓸 수 있다.
    처음 경로 근처에서 가장 좋은 경로(국소 최적)를 찾으므로, 처음 경로를 여러 개로 시작해 가장 좋은 것을 고른다.

같은 씨앗(seed)이면 같은 결과가 나온다.
"""
import numpy as np


def resample(path, n):
    """꺾은선 경로를 관절 거리 기준으로 고르게 n 개 점으로 다시 나눈다 (양 끝 포함)"""
    path = np.asarray(path, float)
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    if s[-1] < 1e-9:
        return np.repeat(path[:1], n, axis=0)
    t = np.linspace(0, s[-1], n)
    return np.stack([np.interp(t, s, path[:, j]) for j in range(path.shape[1])], axis=1)


def smooth_matrices(n):
    """중간 점 n 개에 대한 매끄러움 행렬 R (속도 + 가속도 차분) 과 잡음·갱신을 매끄럽게 하는 M"""
    m = n + 2
    V = np.zeros((m - 1, m))
    for i in range(m - 1):
        V[i, i], V[i, i + 1] = -1, 1
    A = np.zeros((m - 2, m))
    for i in range(m - 2):
        A[i, i], A[i, i + 1], A[i, i + 2] = 1, -2, 1
    R = (V.T @ V + 4.0 * A.T @ A)[1:-1, 1:-1]          # 양 끝(고정)은 뺀다
    Rinv = np.linalg.inv(R)
    M = Rinv / np.abs(Rinv).max(axis=0, keepdims=True) / n   # 열마다 정규화 → 갱신을 매끄럽게 퍼뜨림
    return R, Rinv, M


def stomp(q0, q1, init_path, state_cost, lo, hi, n=24, iters=40, samples=12, noise=0.12, h=10.0,
          w_smooth=1.0, seed=0, log=None):
    """q0 → q1 경로 최적화. init_path: 처음 경로(꺾은선, q0 … q1). state_cost(q) → 그 자세의 점수(스칼라).
    반환: (경로 (n+2)×6, 최종 점수, 점수 기록)"""
    rng = np.random.default_rng(seed)
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    theta = resample(init_path, n + 2)[1:-1].copy()
    theta[:] = np.clip(theta, lo, hi)
    R, Rinv, M = smooth_matrices(n)
    lin = np.linspace(q0, q1, n + 2)[1:-1]
    L = np.linalg.cholesky(Rinv * noise ** 2 / np.abs(Rinv).max())

    def full(th):
        return np.vstack([q0, th, q1])

    def smooth_cost(th):
        # 끝점까지 포함한 속도·가속도 제곱합
        P = full(th)
        v = np.diff(P, axis=0)
        a = np.diff(P, n=2, axis=0)
        return w_smooth * (float((v ** 2).sum()) + 4.0 * float((a ** 2).sum()))

    def costs(th):
        return np.array([state_cost(q) for q in th])

    cur = costs(theta)
    cur_total = cur.sum() + smooth_cost(theta)
    best_th, best = theta.copy(), cur_total
    hist = [best]
    for it in range(iters):
        eps = np.stack([L @ rng.standard_normal((n, len(q0))) for _ in range(samples)])     # K×n×6 매끄러운 잡음
        S = np.empty((samples, n))
        for k in range(samples):
            cand = np.clip(theta + eps[k], lo, hi)
            eps[k] = cand - theta
            S[k] = costs(cand)
        # 시점마다 점수가 낮은 잡음에 큰 무게
        smin, smax = S.min(axis=0), S.max(axis=0)
        P = np.exp(-h * (S - smin) / np.maximum(smax - smin, 1e-9))
        P /= P.sum(axis=0, keepdims=True)
        d = np.einsum("kn,knj->nj", P, eps)
        d = M @ d                                                  # 갱신도 매끄럽게
        # 매끄러움 점수를 줄이는 방향(= 관절 보간 직선 쪽)으로도 조금 끌어당김.
        # 매끄러움 점수의 최솟값은 출발·도착을 잇는 고른 직선이라, 그쪽으로 당기면 이동량이 줄어든다
        d -= 0.02 * (theta - lin)
        new = np.clip(theta + d, lo, hi)
        new_c = costs(new)
        total = new_c.sum() + smooth_cost(new)
        if total < cur_total:                       # 좋아졌을 때만 받아들임
            theta, cur, cur_total = new, new_c, total
            if total < best:
                best_th, best = theta.copy(), total
        else:                                       # 나빠지면 잡음을 줄여 더 가까운 곳을 찾음
            L *= 0.8
        hist.append(cur_total)
        if log is not None and (it % 10 == 0 or it == iters - 1):
            log(f"      최적화 {it + 1:>3}/{iters}  점수 {cur_total:9.2f}")
    return full(best_th), best, hist


def total_cost(path, state_cost, w_smooth=1.0):
    """경로 전체 점수 (비교용)"""
    P = np.asarray(path, float)
    v = np.diff(P, axis=0)
    a = np.diff(P, n=2, axis=0)
    return sum(state_cost(q) for q in P[1:-1]) + w_smooth * (float((v ** 2).sum()) + 4.0 * float((a ** 2).sum()))


def eased(path, res=0.02):
    """최적화된 경로를 처음과 끝만 천천히(코사인 가감속), 중간은 일정하게 재생할 프레임으로 만든다.
    꺾이는 점마다 멈추지 않는다 (경로 전체를 한 번에 가감속)."""
    P = np.asarray(path, float)
    seg = np.abs(np.diff(P, axis=0)).max(axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    total = s[-1]
    if total < 1e-9:
        return [P[-1].copy()]
    k = max(2, int(np.ceil(total / res * 1.5)))
    w = 0.5 - 0.5 * np.cos(np.pi * np.arange(1, k + 1) / k)
    t = w * total
    return [np.array([np.interp(x, s, P[:, j]) for j in range(P.shape[1])]) for x in t]


def stomp_task(x0, x1, init_path, path_eval, lo, hi, noise, n=20, iters=25, samples=8, h=10.0,
               w_smooth=50.0, seed=0):
    """손끝 공간(x, y, z, 수직축 회전) 경로 최적화.
    점마다 역기구학을 앞 점에서 이어 풀어야 해서 점수가 점끼리 독립이 아니다 → path_eval 이 경로 전체를 받아
    (중간 점마다 점수 배열 n개, 끝점·뒤따르는 동작의 점수 합) 을 돌려준다.
    noise: 차원별 잡음 크기 (예: [0.04, 0.04, 0.04, 0.08]).
    반환: (경로 (n+2)×4, 최종 점수, 처음 점수, 받아들인 횟수)"""
    rng = np.random.default_rng(seed)
    x0, x1 = np.asarray(x0, float), np.asarray(x1, float)
    D = len(x0)
    theta = np.clip(resample(init_path, n + 2)[1:-1], lo, hi)
    R, Rinv, M = smooth_matrices(n)
    base = np.linalg.cholesky(Rinv / np.abs(Rinv).max())
    scale = np.asarray(noise, float).copy()
    wdim = np.ones(D)
    if D == 4:
        wdim[3] = 0.3                                    # 회전(rad)은 위치(m)보다 덜 무겁게

    def full(th):
        return np.vstack([x0, th, x1])

    def smooth_cost(th):
        P = full(th) * wdim
        v = np.diff(P, axis=0)
        a = np.diff(P, n=2, axis=0)
        return w_smooth * (float((v ** 2).sum()) + 4.0 * float((a ** 2).sum()))

    def total(th):
        c, extra = path_eval(full(th))
        return c, float(c.sum()) + extra + smooth_cost(th)

    cur, cur_total = total(theta)
    start = cur_total
    best_th, best = theta.copy(), cur_total
    accepted = 0
    for it in range(iters):
        eps = np.stack([(base @ rng.standard_normal((n, D))) * scale for _ in range(samples)])
        S = np.empty((samples, n))
        for k in range(samples):
            cand = np.clip(theta + eps[k], lo, hi)
            eps[k] = cand - theta
            S[k], _ = total(cand)
        smin, smax = S.min(axis=0), S.max(axis=0)
        P = np.exp(-h * (S - smin) / np.maximum(smax - smin, 1e-9))
        P /= P.sum(axis=0, keepdims=True)
        dlt = M @ np.einsum("kn,knj->nj", P, eps) * n / 4.0     # 갱신을 매끄럽게 퍼뜨림
        new = np.clip(theta + dlt, lo, hi)
        new_c, new_total = total(new)
        # 잡음 후보 중 가장 좋은 경로도 함께 비교 (갱신 평균이 나쁠 때 대비)
        kbest = int(np.argmin(S.sum(axis=1)))
        alt = np.clip(theta + eps[kbest], lo, hi)
        alt_c, alt_total = total(alt)
        if alt_total < new_total:
            new, new_c, new_total = alt, alt_c, alt_total
        if new_total < cur_total:
            theta, cur, cur_total = new, new_c, new_total
            accepted += 1
            if new_total < best:
                best_th, best = theta.copy(), new_total
        else:
            scale *= 0.8
    return full(best_th), best, start, accepted
