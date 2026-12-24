from types import SimpleNamespace

from stretch4_body.core import velocity_change
from stretch4_body.core.velocity_change import VelocityChange, get_velocity_changes


def test_velocity_change(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(velocity_change, 'time', SimpleNamespace(time=lambda: now[0]))
    vc = VelocityChange()

    vc.record(0.1, 0.1, 'limit_brake')  # Sent as requested
    assert get_velocity_changes({'lift': vc.status}) == {}

    vc.record(0.1, 0.05, 'limit_brake')
    assert get_velocity_changes({'lift': vc.status}) == {
        'lift': {'requested': 0.1, 'sent': 0.05, 'reason': 'limit_brake', 'ts': now[0]}}

    vc.record(0.1, 0.1, 'max_speed')  # Goes through unchanged: over at once
    assert get_velocity_changes({'lift': vc.status}) == {}

    vc.record(0.1, 0.05, 'limit_brake')
    now[0] += 1.0  # No more commands
    assert get_velocity_changes({'lift': vc.status}) == {}
