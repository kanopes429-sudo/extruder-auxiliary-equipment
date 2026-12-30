"""시험이 함께 쓰는 것: 장면 만들기, 판 1장(Item)과 놓을 자리(Spot)의 값.

숫자는 장면 v5 오른쪽 통로의 값이다. 판 이름은 시험에서만 쓰고, 로봇 코드에는 위치와 크기만 넘긴다.
"""
import importlib

import mujoco
import pytest

from carrier.config import ROOT
from carrier.io.sim import Scene
from carrier.perception.perception import Item, Spot

SCENE = ROOT / "scenes" / "scene_v5_right.xml"
FREE = (1.21, -0.70)            # 비어 있고 팔이 닿는 바닥 x, y m. 가리키면 끝까지 놓이는 것을 확인한 곳 (12-30)
FAR = (5.0, -0.70)              # 팔이 닿지 않는 바닥


def make_scene(*boxes):
    """장면을 연다. boxes 는 더할 상자 [(가운데 x, y, z, 반 크기 x, y, z) m]"""
    spec = mujoco.MjSpec.from_file(str(SCENE))
    for pos, half in boxes:
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=pos, size=half)
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return Scene(model, data)


def make_item(thick=40.0, width=300.0, gap=0.35):
    """금형 맨 앞에 붙어 있는 판. 두께 mm, 폭 mm, 앞의 틈 m. 앞면은 x 0.23m, 가운데 높이는 1.50m"""
    return Item((0.23 - thick / 2000, 0.0, 1.5), (1.0, 0.0, 0.0, 0.0), (thick, width, 200.0), gap)


def make_spot(xy=FREE):
    """놓을 자리. 방향은 어깨 축에서 이 자리로 팔이 뻗는 방향"""
    return Spot(xy, 0.0, -0.058)


@pytest.fixture
def scene():
    return make_scene()


@pytest.fixture
def fresh():
    """파일을 새로 불러온다. 앞 시험에서 남은 상태(집게를 조인 정도, 지금 속도)를 지운다"""
    return lambda name: importlib.reload(importlib.import_module(name))
