"""U-02 ~ U-06: 인식 (R-03, R-06)"""
import numpy as np
import pytest

from carrier.control.arm import Path
from carrier.perception import perception
from conftest import FREE, make_item, make_scene, make_spot

FLOOR = (*FREE, 0.0)                                  # 바닥을 가리킨 점
BLOCK = ((*FREE, 0.25), (0.75, 0.75, 0.25))          # 구역을 모두 막는 상자
BOX = ((*FREE, 0.10), (0.10, 0.10, 0.10))            # 자리 위의 상자


@pytest.fixture
def see(monkeypatch):
    """장면을 인식과 이동에 넣는다 (find_spot 이 이동의 함수를 부른다)"""
    from carrier.control import arm

    def put(scene):
        monkeypatch.setattr(perception, "scene", scene)
        monkeypatch.setattr(arm, "scene", scene)
        return scene
    return put


def test_u02_find_laser(see, scene):
    see(scene).laser = (1.0, -0.8, 0.0)
    assert perception.find_laser() == pytest.approx((1.0, -0.8, 0.0))
    scene.laser = None
    assert perception.find_laser() is None


def test_u03_measure_item(see, scene):
    """맨 앞 판(두께 40mm)의 앞면을 가리킨다. 장면의 판은 맞닿지 않게 1mm 얇다"""
    see(scene)
    item, want = perception.measure_item((0.23, 0.05, 1.52)), make_item()
    assert item.pos == pytest.approx(want.pos, abs=0.001)
    assert item.size == pytest.approx(want.size, abs=1.01)


def test_u03_empty_floor(see, scene):
    see(scene)
    assert perception.measure_item(FLOOR) is None


def test_u04_find_spot(see, scene):
    see(scene)
    spot = perception.find_spot(make_item(), FLOOR, 16.0)
    assert np.hypot(spot.pos[0] - FREE[0], spot.pos[1] - FREE[1]) <= 0.7


def test_u04_all_blocked(see):
    see(make_scene(BLOCK))
    assert perception.find_spot(make_item(), FLOOR, 16.0) is None


@pytest.mark.parametrize("boxes, clear", [((), True), ((BOX,), False)], ids=["empty", "box"])
def test_u05_is_clear(see, boxes, clear):
    see(make_scene(*boxes))
    wait = [-0.032, -0.640, 2.524, 1.257, -0.032]     # 대기 자세 (rad)
    assert perception.is_clear(make_spot(), Path([wait] * 5)) is clear


@pytest.mark.parametrize("x, placed", [(FREE[0], True), (FREE[0] + 1.0, False)], ids=["in", "out"])
def test_u06_is_placed(see, scene, x, placed):
    """판을 자리에 / 구역(0.7m) 밖에 눕혀 둔다"""
    see(scene)
    flat, pos = (0.7071, 0.0, 0.7071, 0.0), (x, FREE[1], 0.02)
    g = scene.model.geom("P1").id
    scene.model.geom_sameframe[g] = 0                 # 옮긴 방향을 다시 읽게 함 (scripts/common.py 의 World 와 같음)
    scene.model.geom_pos[g], scene.model.geom_quat[g] = pos, flat
    item = make_item()
    item.pos, item.quat = pos, flat
    assert perception.is_placed(item, make_spot()) is placed
