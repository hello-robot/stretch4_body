from types import SimpleNamespace

from stretch4_body.core import velocity_change
from stretch4_body.core.velocity_change import VelocityChange, NO_CHANGE


def test_velocity_change(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(velocity_change, 'time', SimpleNamespace(time=lambda: now[0]))
    vc = VelocityChange()
    assert vc.get_status() == NO_CHANGE
    assert vc.get_status() is not NO_CHANGE  # A copy: a client can't change what every joint reports

    vc.record(0.1, 0.1, 'limit_brake')  # Sent as requested
    assert vc.get_status() == NO_CHANGE

    vc.record(0.1, 0.05, 'limit_brake')
    assert vc.get_status() == {'requested': 0.1, 'sent': 0.05, 'reason': 'limit_brake', 'ts': now[0]}
    assert vc.get_status() is not vc.status  # A copy: later records don't change what was published

    vc.record(0.1, 0.1, 'max_speed')  # Goes through unchanged: over at once
    assert vc.get_status() == NO_CHANGE

    vc.record(0.1, 0.05, 'limit_brake')
    now[0] += 1.0  # No more commands
    assert vc.get_status() == NO_CHANGE
