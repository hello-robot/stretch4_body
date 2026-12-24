from types import SimpleNamespace

from stretch4_body.behavior.sentries import sentry_overload


def test_sentry_overload(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(sentry_overload, 'time', SimpleNamespace(time=lambda: now[0]))
    yaw = {'vel': 0.0, 'current_mA': 0.0}
    sentry = sentry_overload.SentryOverload(SimpleNamespace(end_of_arm=SimpleNamespace(status={'wrist_yaw': yaw})))
    warnings = []
    sentry.logger = SimpleNamespace(warning=warnings.append)

    def overloaded_after(seconds, vel, current_mA):
        yaw.update(vel=vel, current_mA=current_mA)
        for _ in range(int(seconds * 10)):
            now[0] += 0.1
            sentry.step()
        return list(sentry.status['overloaded'])

    assert overloaded_after(10, vel=0.0, current_mA=30.0) == []  # Holding still
    assert overloaded_after(10, vel=0.5, current_mA=250.0) == []  # Pushing, but moving
    assert overloaded_after(4, vel=0.0, current_mA=250.0) == []  # Not for long enough yet
    assert overloaded_after(10, vel=0.0, current_mA=250.0) == ['wrist_yaw']
    assert len(warnings) == 1
    assert overloaded_after(1, vel=0.0, current_mA=30.0) == []  # Let go
