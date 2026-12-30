"""U-01: 리모컨 (R-05, R-09)"""
from carrier.io import remote


def test_u01_press_at_time(monkeypatch):
    """적은 시각에 그 버튼만 눌린다"""
    monkeypatch.setattr(remote, "presses", [(1.0, "run"), (2.0, "stop")])
    assert remote.read(1.0).run and not remote.read(1.0).stop
    assert remote.read(2.0).stop and not remote.read(2.0).run
    for t in (0.5, 1.5, 3.0):
        b = remote.read(t)
        assert not (b.run or b.stop or b.laser or b.mode or b.estop)


def test_u01_signal_lost(monkeypatch):
    """신호가 끊기면 마지막 신호 시각이 그대로이고, 이어지면 다시 흐른다"""
    monkeypatch.setattr(remote, "presses", [(3.0, "lost"), (4.0, "back")])
    assert remote.read(2.0).last_signal == 2.0
    assert remote.read(3.6).last_signal == 3.0
    assert remote.read(4.5).last_signal == 4.5
