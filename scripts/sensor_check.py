"""7일차 센서 확인: 장면 v3 에 넣은 카메라 2대와 레이저 스캐너 4대가 필요한 것을 보는지.

    uv run python scripts/sensor_check.py              # 오른쪽 통로
    uv run python scripts/sensor_check.py --side left

확인 1 금형 세트 카메라(die_cam, 깊이, 1280×720, 세로 화각 58°): 렌더링 그림 저장, 판 두께·금형 앞 틈이 몇 픽셀로 보이는지,
       판·틈의 확인 점이 화면 안에 있고 가려지지 않는지(카메라에서 광선을 쏴서 확인)
확인 2 거치대 카메라(rack_cam, 1280×720, 세로 화각 60°): 렌더링 그림 저장, 칸 8개가 화면 안에 있고 가려지지 않는지, 칸 바닥의 픽셀 크기
확인 3 레이저 스캐너 4대(카트 윗면 네 귀퉁이, 높이 0.66m, 270°, 0.5° 간격, 최대 8m): 작업자를 다섯 곳(틈 안, 카트 쪽 통로,
       반대편 통로 대기, 판 6장을 세워 둔 거치대 앞, 카트 바로 뒤)에 두고 광선이 작업자에 몇 개 닿는지. 하나라도 3개 이상 닿으면 감지
로봇 자세는 대기 자세(robots.R.home). 팔이 가리는 경우는 결과 비고에 적는다.
출력: 터미널 표, docs/img/sensor_die_cam.png, sensor_rack_cam.png, sensor_scanner.png, logs/sensor_v3_<통로>.csv
"""
import argparse
import csv
import json

import matplotlib
import mujoco
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import build_scene as bs  # noqa: E402
import robots  # noqa: E402
from check_reach import ROOT  # noqa: E402
from torque_table import pick_font  # noqa: E402

W, H = 1280, 720
SCAN_FOV, SCAN_STEP, SCAN_MAX = 270.0, 0.5, 8.0


def cam_project(m, d, cam, p):
    """세계 점 p → (u, v) 픽셀, 거리. 화면 밖이면 None"""
    cp, R = d.cam_xpos[cam], d.cam_xmat[cam].reshape(3, 3)
    v = R.T @ (np.asarray(p) - cp)                      # 카메라 좌표 (x 오른쪽, y 위, -z 앞)
    if v[2] >= 0:
        return None
    f = (H / 2) / np.tan(np.radians(m.cam_fovy[cam]) / 2)
    u, w = W / 2 + f * v[0] / -v[2], H / 2 - f * v[1] / -v[2]
    return (u, w, -v[2]) if 0 <= u < W and 0 <= w < H else None


def visible(m, d, cam, p, target_geom=None):
    """카메라에서 점 p 로 광선을 쏴서 p 앞에서 다른 물체에 막히지 않는지 (target_geom 에 먼저 닿으면 보임)"""
    o = d.cam_xpos[cam].copy()
    vec = np.asarray(p) - o
    dist = np.linalg.norm(vec)
    gid = np.array([-1], dtype=np.int32)
    t = ray(m, d, o, vec / dist, gid)
    if t < 0:
        return True, "-"
    hit = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, gid[0]) or f"#{gid[0]}"
    if target_geom is not None and gid[0] == target_geom:
        return True, hit
    return (t >= dist - 0.01), hit


GROUPS = np.array([1, 1, 1, 0, 1, 1], dtype=np.uint8)   # group 3(센서 기둥·스캐너 몸체)은 광선에서 뺀다


def ray(m, d, o, v, gid):
    """mj_ray (MuJoCo 버전에 따라 인자 수가 달라 두 가지로 시도). 투명(알파 0) 물체는 MuJoCo 가 건너뜀"""
    try:
        return mujoco.mj_ray(m, d, o, v, GROUPS, 1, -1, gid)
    except TypeError:
        return mujoco.mj_ray(m, d, o, v, GROUPS, 1, -1, gid, None)


def vis_poses(m, d, qadr, poses, cam, p, target):
    """자세마다 보이는지. 반환: (어느 한 자세에서라도 보이는지, '자세별 결과' 글)"""
    out, any_ok = [], False
    for label, q in poses:
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        ok, hit = visible(m, d, cam, p, target)
        any_ok |= ok
        out.append(f"{label} {'보임' if ok else '가림:' + hit}")
    d.qpos[qadr] = poses[-1][1]
    mujoco.mj_forward(m, d)
    return any_ok, " / ".join(out)


def scan_beams(m, d, k):
    """k 번 스캐너의 (위치, 광선 방향들). 카트 귀퉁이에서 바깥쪽 대각선을 가운데로 270°"""
    o = d.site_xpos[m.site(f"scanner{k}").id].copy()
    c = m.geom_pos[m.geom("cart").id]
    out = np.degrees(np.arctan2(np.sign(o[1] - c[1]), np.sign(o[0] - c[0])))
    a = np.radians(np.arange(out - SCAN_FOV / 2, out + SCAN_FOV / 2 + 1e-9, SCAN_STEP))
    return o, np.stack([np.cos(a), np.sin(a), 0 * a], axis=1)


def plates_on_rack(m, info, s):
    """판 6장을 작업 순서(info 의 plan)대로 거치대 칸에 세워 둔 위치로 옮긴다"""
    p = info["params"]
    pos, th = {nm: (x, y) for nm, x, y in bs.slots(p, s)}, dict(bs.PLATES)
    for pair in info["path"]["plan"].split(","):
        plate, slot = pair.split(":")
        x, y = pos[slot]
        m.geom_pos[m.geom(plate).id] = (x - th[plate] / 2, y, p["rack_h"] + bs.PLATE_H / 2)


def render(m, d, cam_name, path):
    m.vis.global_.offwidth, m.vis.global_.offheight = max(W, m.vis.global_.offwidth), max(H, m.vis.global_.offheight)
    r = mujoco.Renderer(m, H, W)
    r.update_scene(d, camera=cam_name)
    img = r.render()
    plt.imsave(path, img)
    r.close()
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", default="right", choices=["right", "left"])
    a = ap.parse_args()
    s = -1 if a.side == "right" else 1
    version = "v3"
    scene = ROOT / "scenes" / f"scene_{version}_{a.side}.xml"
    info = json.loads((ROOT / "scenes" / f"targets_{version}_{a.side}.json").read_text(encoding="utf-8"))
    m = mujoco.MjModel.from_xml_path(str(scene))
    d = mujoco.MjData(m)
    R = robots.detect(m)
    qadr = [m.jnt_qposadr[m.joint(n).id] for n in R.joints]
    q_die = R.home.copy()                                    # 대기 자세: 팔이 금형 쪽
    q_rack = R.home.copy()
    q_rack[0] = R.home[0] + s * np.pi / 2                    # 팔을 거치대(라인 방향) 쪽으로 돌린 자세
    poses = [("팔 금형 쪽", q_die), ("팔 거치대 쪽", q_rack)]
    d.qpos[qadr] = q_rack
    mujoco.mj_forward(m, d)
    rows = []

    # ---- 확인 1: 금형 세트 카메라
    cam = m.camera("die_cam").id
    render(m, d, "die_cam", ROOT / "docs" / "img" / "sensor_die_cam.png")
    fr = bs.fronts()
    edge_y = -bs.PLATE_W / 2 if s < 0 else bs.PLATE_W / 2       # 통로 쪽 판 옆면 y (오른쪽 통로: -0.15)
    top = bs.PLATE_Z + bs.PLATE_H / 2
    print(f"\n{scene.name}  {R.label}  (보임 판정: 팔 금형 쪽 / 팔 거치대 쪽 두 자세, 그림은 팔 거치대 쪽)")
    print("\n[확인 1] 금형 세트 카메라 die_cam  1280×720, 세로 화각 58°")
    print(f"{'대상':<16}{'두께·폭 mm':>10}{'픽셀':>8}{'mm/픽셀':>9}{'거리 m':>8}  보임")
    prev = 0.0
    for name, th in bs.PLATES:
        x0, x1 = prev, fr[name]
        prev = x1
        p0, p1 = cam_project(m, d, cam, (x0, edge_y, top)), cam_project(m, d, cam, (x1, edge_y, top))
        pm = ((x0 + x1) / 2, edge_y, top - 0.02)
        vis, hit = vis_poses(m, d, qadr, poses, cam, pm, m.geom(name).id)
        if p0 and p1:
            px = float(np.hypot(p1[0] - p0[0], p1[1] - p0[1]))
            print(f"{name + ' 두께':<16}{th * 1000:>10.0f}{px:>8.1f}{th * 1000 / px:>9.2f}{p1[2]:>8.2f}  {'예' if vis else '아니오'} ({hit})")
            rows.append(["die_cam", f"{name} 두께", th * 1000, f"{px:.1f}", f"{th * 1000 / px:.2f}", f"{p1[2]:.2f}", vis, hit])
        else:
            print(f"{name + ' 두께':<16}{th * 1000:>10.0f}{'화면 밖':>8}")
            rows.append(["die_cam", f"{name} 두께", th * 1000, "", "", "", False, "화면 밖"])
    gap = info["params"]["gap"]
    g0, g1 = cam_project(m, d, cam, (bs.STACK, edge_y, top)), cam_project(m, d, cam, (bs.STACK + gap, edge_y, top))
    vis_tank, hit_t = vis_poses(m, d, qadr, poses, cam, (bs.STACK + gap + 0.005, edge_y, 1.0), m.geom("downstream").id)
    if g0 and g1:
        px = float(np.hypot(g1[0] - g0[0], g1[1] - g0[1]))
        print(f"{'금형 앞 틈':<16}{gap * 1000:>10.0f}{px:>8.1f}{gap * 1000 / px:>9.2f}{g1[2]:>8.2f}  냉각수조 앞면: {hit_t}")
        rows.append(["die_cam", "금형 앞 틈", gap * 1000, f"{px:.1f}", f"{gap * 1000 / px:.2f}", f"{g1[2]:.2f}", vis_tank, hit_t])

    # ---- 확인 2: 거치대 카메라
    cam2 = m.camera("rack_cam").id
    render(m, d, "rack_cam", ROOT / "docs" / "img" / "sensor_rack_cam.png")
    print("\n[확인 2] 거치대 카메라 rack_cam  1280×720, 세로 화각 60°")
    print(f"{'칸':<6}{'화면 안':>8}{'거리 m':>8}{'바닥 mm/픽셀':>13}  보임")
    for nm, sx, sy in bs.slots(info["params"], s):
        pc = cam_project(m, d, cam2, (sx, sy, 0.03))
        px_ = cam_project(m, d, cam2, (sx + 0.1, sy, 0.03))
        vis, hit = vis_poses(m, d, qadr, poses, cam2, (sx, sy, 0.03), m.geom(f"rack_{nm}").id)
        mmpp = (100.0 / np.hypot(px_[0] - pc[0], px_[1] - pc[1])) if (pc and px_) else float("nan")
        use = "" if nm not in ("D1", "D5") else " (사용 안 함)"
        print(f"{nm:<6}{'예' if pc else '아니오':>8}{(pc[2] if pc else float('nan')):>8.2f}{mmpp:>13.2f}  {'예' if vis else '아니오'} ({hit}){use}")
        rows.append(["rack_cam", nm, "", "", f"{mmpp:.2f}", f"{pc[2]:.2f}" if pc else "", bool(pc) and vis, hit])

    # ---- 확인 3: 레이저 스캐너 4대 (하나라도 닿으면 감지)
    wk = m.geom("worker").id
    pos0 = m.geom_pos.copy()
    scanners = [(ko, *scan_beams(m, d, k)) for k, ko in enumerate(("1번", "2번", "3번", "4번"), 1)]      # (이름, 위치, 광선 방향들)
    # (이름, 작업자 위치, 거치대에 판 6장을 세워 두는지)
    cases = [("틈 안 (볼트 해체)", (bs.STACK + 0.03 + 0.15, -s * 0.30, 0.85), False),
             ("카트 쪽 통로", (1.20, s * 1.55, 0.85), False),
             ("반대편 통로 대기", (-0.60, -s * 1.20, 0.85), False),
             ("거치대 앞 (판 6장)", (1.75, s * 0.85, 0.85), True),
             ("카트 바로 뒤", (-0.60, s * 0.85, 0.85), False)]
    print(f"\n[확인 3] 레이저 스캐너 4대  높이 {scanners[0][1][2]:.2f}m, "
          f"{SCAN_FOV:.0f}°, {SCAN_STEP}° 간격, 최대 {SCAN_MAX:.0f}m")
    print(f"{'작업자 위치':<18}{'1번':>6}{'2번':>6}{'3번':>6}{'4번':>6}{'가장 가까운 거리 m':>18}  판정")
    scans = []
    gid = np.array([-1], dtype=np.int32)
    for label, wp, with_plates in cases:
        m.geom_pos[:] = pos0
        m.geom_pos[wk] = wp
        if with_plates:
            plates_on_rack(m, info, s)
        mujoco.mj_forward(m, d)
        hits, dists, beams = [], [], []
        for _, o, dirs in scanners:
            pts, n_hit, dmin = [], 0, float("inf")
            for v in dirs:
                t = ray(m, d, o, v, gid)
                t = SCAN_MAX if (t < 0 or t > SCAN_MAX) else t
                pts.append(o + v * t)
                if gid[0] == wk and t < SCAN_MAX:
                    n_hit += 1
                    dmin = min(dmin, t)
            hits.append(n_hit)
            dists.append(dmin)
            beams.append((o, np.array(pts)))
        who = [ko for (ko, _, _), n in zip(scanners, hits) if n >= 3]
        dmin = min(dists)
        near = f"{dmin:.2f}" if np.isfinite(dmin) else "-"
        print(f"{label:<18}{''.join(f'{n:>7}' for n in hits)}{near:>18}  {'감지 (' + '·'.join(who) + ' 스캐너)' if who else '감지 못 함'}")
        for (ko, _, _), n, dm in zip(scanners, hits, dists):
            rows.append([f"scanner {ko}", label, "", n, "", f"{dm:.2f}" if n else "", n >= 3, ""])
        scans.append((label, wp, beams, hits, m.geom_pos.copy()))
    m.geom_pos[:] = pos0

    out = ROOT / "logs" / f"sensor_{version}_{a.side}.csv"
    with open(out, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["sensor", "target", "size_mm", "pixels_or_hits", "mm_per_pixel", "distance_m", "visible_or_detected", "first_hit"])
        w.writerows(rows)
    print("\n저장:", out.relative_to(ROOT), "· docs/img/sensor_die_cam.png · sensor_rack_cam.png · sensor_scanner.png")

    # 그림: 스캐너 광선 (위에서 봄)
    plt.rcParams["font.family"] = pick_font()
    plt.rcParams["axes.unicode_minus"] = False
    fig, axs = plt.subplots(2, 3, figsize=(16, 12), layout="constrained")
    axs = axs.flatten()
    axs[-1].axis("off")
    for ax, (label, wp, beams, hits, gpos) in zip(axs, scans):
        for gname, col in (("extruder", "#BBB"), ("downstream", "#CFE2F3"), ("cart", "#D9EAD3"), ("neighbor_A", "#DDD"),
                           ("neighbor_B", "#DDD"), ("die", "#888"), *((nm, "#E8A33D") for nm, _ in bs.PLATES)):
            g = m.geom(gname).id
            (x, y), (hx, hy) = gpos[g][:2], m.geom_size[g][:2]
            ax.add_patch(plt.Rectangle((x - hx, y - hy), 2 * hx, 2 * hy, fc=col, ec="#666", lw=0.6))
        for (o, pts), col in zip(beams, ("#E74C3C", "#2E86C1", "#8E44AD", "#0F9C8A")):
            for p_ in pts[::2]:
                ax.plot([o[0], p_[0]], [o[1], p_[1]], color=col, lw=0.3, alpha=0.5)
            ax.plot(o[0], o[1], "o", color=col, mec="k", ms=6)
        ax.add_patch(plt.Rectangle((wp[0] - 0.15, wp[1] - 0.20), 0.30, 0.40, fc="#F5B041", ec="#A04000", lw=1))
        ax.set_xlim(-1.6, 2.4)
        ax.set_ylim(-2.2, 2.2)
        ax.set_aspect("equal")
        ax.set_title(f"{label}: {' / '.join(map(str, hits))}개", fontsize=11)
        ax.set_xlabel("x (m)")
    axs[0].set_ylabel("y (m)")
    fig.suptitle("레이저 스캐너 4대 (카트 윗면 귀퉁이, 높이 0.66m, 270°) — 테두리 있는 큰 주황 = 작업자, 광선: 빨강 = 1번, 파랑 = 2번, 보라 = 3번, 초록 = 4번", fontsize=12)
    fig.savefig(ROOT / "docs" / "img" / "sensor_scanner.png", dpi=100)


if __name__ == "__main__":
    main()
