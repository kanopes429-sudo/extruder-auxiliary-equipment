"""경로 최적화 (STOMP 방식): 처음 경로를 조금씩 흔들어 보고 점수가 낮아지는 쪽으로 옮겨 간다.

    경로 = 출발 점 + 중간 점 N개 + 도착 점 (손끝 위치 x·y·z 와 수직축 회전)
    점수 = 점마다의 점수 합 (find_path.py 가 매긴다)
         + 매끄러움 점수 (속도·가속도의 제곱 합 → 이동량과 덜컥거림을 함께 줄임)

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
    """꺾은선 경로를 거리 기준으로 고르게 n 개 점으로 다시 나눈다 (양 끝 포함)"""
    path = np.asarray(path, float)
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    if s[-1] < 1e-9:
        return np.repeat(path[:1], n, axis=0)
    t = np.linspace(0, s[-1], n)
    return np.stack([np.interp(t, s, path[:, j]) for j in range(path.shape[1])], axis=1)


def smooth_matrices(n):
    """중간 점 n 개에 대한 매끄러움 행렬(속도 + 가속도 차분)의 역행렬과, 잡음·갱신을 매끄럽게 하는 M"""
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
    return Rinv, M


def stomp_task(x0, x1, init_path, path_eval, lo, hi, noise, n=20, iters=25, samples=8, h=10.0,
               w_smooth=50.0, seed=0):
    """손끝 공간(x, y, z, 수직축 회전) 경로 최적화.
    점마다 역기구학을 앞 점에서 이어 풀어야 해서 점수가 점끼리 독립이 아니다 → path_eval 이 경로 전체를 받아
    (중간 점마다 점수 배열 n개, 끝점·뒤따르는 동작의 점수 합) 을 돌려준다.
    noise: 차원별 잡음 크기 (예: [0.04, 0.04, 0.04, 0.08]).
    반환: (경로 (n+2)×4, 최종 점수, 처음 점수, 받아들인 횟수)"""
    rng = np.random.default_rng(seed)
    x0, x1 = np.asarray(x0, float), np.asarray(x1, float)
    theta = np.clip(resample(init_path, n + 2)[1:-1], lo, hi)
    Rinv, M = smooth_matrices(n)
    base = np.linalg.cholesky(Rinv / np.abs(Rinv).max())
    scale = np.asarray(noise, float).copy()
    wdim = np.array([1, 1, 1, 0.3])                      # 회전(rad)은 위치(m)보다 덜 무겁게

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

    _, cur_total = total(theta)
    start = cur_total
    best_th, best = theta.copy(), cur_total
    accepted = 0
    for it in range(iters):
        eps = np.stack([(base @ rng.standard_normal((n, len(x0)))) * scale for _ in range(samples)])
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
        _, new_total = total(new)
        # 잡음 후보 중 가장 좋은 경로도 함께 비교 (갱신 평균이 나쁠 때 대비)
        kbest = int(np.argmin(S.sum(axis=1)))
        alt = np.clip(theta + eps[kbest], lo, hi)
        _, alt_total = total(alt)
        if alt_total < new_total:
            new, new_total = alt, alt_total
        if new_total < cur_total:
            theta, cur_total = new, new_total
            accepted += 1
            if new_total < best:
                best_th, best = theta.copy(), new_total
        else:
            scale *= 0.8
    return full(best_th), best, start, accepted
