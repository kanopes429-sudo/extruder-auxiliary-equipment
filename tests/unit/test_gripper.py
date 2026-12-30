"""U-13 ~ U-15: 집게 (R-01, R-08). 함수를 한 번 부르면 한 주기(0.02초)가 지난다"""
import pytest


@pytest.fixture
def grip(scene, fresh):
    g = fresh("carrier.control.gripper")
    g.scene = scene
    return g


def test_u13_grasp(grip):
    for _ in range(200):                 # 4초 (S4 의 시간 제한) 안에 끝나야 한다
        grip.grasp(0.5)
    assert grip.state().holding


def test_u13_grasp_stops_at_zero(grip):
    """조이는 중에 속도가 0이면 그 자리에서 멈추고, 풀리면 이어서 조인다"""
    grip.grasp(0.5)
    for _ in range(200):
        grip.grasp(0.0)
    assert not grip.state().holding
    for _ in range(200):
        grip.grasp(0.5)
    assert grip.state().holding


def test_u14_release(grip):
    """1.5초에 걸쳐 풀린다"""
    for _ in range(200):
        grip.grasp(0.5)
    for _ in range(70):                  # 1.4초
        grip.release(0.5)
    assert grip.state().holding
    for _ in range(10):                  # 1.6초
        grip.release(0.5)
    assert not grip.state().holding


def test_u15_state(grip):
    grip.scene.grip_force, grip.scene.grip_pos = 612.0, 299.5
    assert (grip.state().force, grip.state().pos) == (612.0, 299.5)
