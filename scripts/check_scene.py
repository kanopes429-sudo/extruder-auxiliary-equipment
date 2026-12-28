"""장면 v5(모드 1)와 v4(모드 2)가 구성표(docs/day04/scene_day04_v1.md)대로인지 숫자로 확인하고 스크린샷을 저장한다.

    uv run python scripts/check_scene.py                 # 오른쪽 통로
    uv run python scripts/check_scene.py --side left

정상 결과: 모드 1 은 "판 6장 92.0kg", 모드 2 는 "판 3장 36.0kg", 둘 다 카메라 1대, 라이다 2대.
출력: 터미널, docs/img/scene_v5_mode1_<통로>.png, docs/img/scene_v4_mode2_<통로>.png
"""
import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import mujoco
import numpy as np

import robots

ROOT = Path(__file__).resolve().parents[1]
KG_PER_CM = 4.0                                              # 현장 정보: 두께 1cm 당 약 4kg
EXPECT = {"모드 1": (6, 92.0), "모드 2": (3, 36.0)}
CAMERAS = ["wrist_cam"]                                      # 로봇에 달린 카메라 (화면용 overview 는 뺌)
LIDARS = ["lidar1", "lidar2"]
VIEW = {"right": [0.708, -0.577, 1.991, 0.603, 0.469],       # 보는 자세: 손목 카메라가 맨 앞 판 앞면을 봄 (12-23 계산)
        "left": [-0.838, -0.574, 1.983, 0.844, -1.215]}


def check(name, path, side, out):
    m = mujoco.MjModel.from_xml_path(str(path))
    d = mujoco.MjData(m)
    r = robots.detect(m)
    d.qpos[[m.jnt_qposadr[m.joint(j).id] for j in r.joints]] = VIEW[side]
    mujoco.mj_forward(m, d)

    names = [m.geom(i).name for i in range(m.ngeom)]
    plates = [n for n in names if len(n) == 2 and n[0] == "P" and n[1].isdigit()]
    kg = sum((2 * m.geom(n).size[0] + 0.001) * 100 * KG_PER_CM for n in plates)   # 장면의 판은 맞닿지 않게 1mm 얇음
    cams = [m.cam(i).name for i in range(m.ncam) if m.cam(i).name != "overview"]
    lidars = [n for n in names if n.startswith("lidar")]
    extra = [n for n in names if n.startswith(("scanner", "sensor_mast", "rack_cam"))]   # v4, v5 에는 없어야 하는 옛 센서
    ok = (len(plates), round(kg, 1)) == EXPECT[name] and cams == CAMERAS and lidars == LIDARS and not extra
    print(f"{name}  판 {len(plates)}장 {kg:.1f}kg  카메라 {len(cams)}대  라이다 {len(lidars)}대  {'정상' if ok else '구성표와 다름'}")

    m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    s = -1 if side == "right" else 1
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.7, s * 0.45, 0.75]
    cam.distance, cam.azimuth, cam.elevation = 4.6, (125 if s < 0 else -125), -32
    m.light_castshadow[:] = 0
    # 카트 쪽 이웃 라인은 화면을 가려 스크린샷에서만 숨긴다
    m.geom_rgba[m.geom("neighbor_A" if s < 0 else "neighbor_B").id, 3] = 0
    ren = mujoco.Renderer(m, 720, 1280)
    opt = mujoco.MjvOption()
    opt.sitegroup[:] = 0                                      # 목표 표시(노란 점)는 숨김
    opt.geomgroup[3] = 1
    ren.update_scene(d, camera=cam, scene_option=opt)
    plt.imsave(out, np.asarray(ren.render()))
    ren.close()
    print("저장:", out.relative_to(ROOT))
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", default="right", choices=["right", "left"])
    side = ap.parse_args().side
    sc, img = ROOT / "scenes", ROOT / "docs" / "img"
    img.mkdir(parents=True, exist_ok=True)
    good = [check("모드 1", sc / f"scene_v5_{side}.xml", side, img / f"scene_v5_mode1_{side}.png"),
            check("모드 2", sc / f"scene_v4_mode2_{side}.xml", side, img / f"scene_v4_mode2_{side}.png")]
    raise SystemExit(0 if all(good) else 1)


if __name__ == "__main__":
    main()
