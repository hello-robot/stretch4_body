#!/usr/bin/env python3
from types import SimpleNamespace as NS

import stretch4_body.behavior.sentries.sentry_guarded_contact_sound as sgs


def make(monkeypatch):
    played = []
    monkeypatch.setattr(sgs.hu, 'play_sound', lambda f: played.append(f))
    clock = NS(t=1000.0)
    monkeypatch.setattr(sgs.time, 'time', lambda: clock.t)
    lift = NS(status={'in_guarded_event': False, 'guarded_contact': {'source': None}})
    base = NS(status={'in_guarded_event': True, 'guarded_contact': {'source': 'model_0'}})  # Already in one at startup
    pitch = NS(status={'in_guarded_event': False, 'guarded_contact': {'source': None}})
    eoa = NS(status={}, motors={'wrist_pitch': pitch, 'gripper': NS(status={'pos': 0.0})})
    robot = NS(subsystems={'lift': lift, 'omnibase': base, 'end_of_arm': eoa, 'power_periph': NS(status={'v': 12})})
    s = sgs.SentryGuardedContactSound(robot)
    assert s.startup()
    return s, played, clock, lift, base, pitch


def test_watches_every_joint_with_guarded_contact(monkeypatch):
    s, *_ = make(monkeypatch)
    assert sorted(label for label, _ in s.watched) == ['lift', 'omnibase', 'wrist_pitch']


def test_plays_once_when_a_contact_starts(monkeypatch):
    s, played, clock, lift, base, pitch = make(monkeypatch)
    s.step()
    assert played == []  # The base's contact was there at startup
    lift.status.update({'in_guarded_event': True, 'guarded_contact': {'source': 'model_1'}})
    s.step()
    assert played == [sgs.hu.get_sounds_dir() + '/water_drop.wav'] and s.status['last_contact'] == 'lift (model_1)'
    for _ in range(10):
        clock.t += 0.01
        s.step()
    assert len(played) == 1  # Not again while it lasts


def test_contacts_close_together_share_a_sound(monkeypatch):
    s, played, clock, lift, base, pitch = make(monkeypatch)
    lift.status['in_guarded_event'] = True
    s.step()
    clock.t += 0.2
    pitch.status['in_guarded_event'] = True
    s.step()
    assert len(played) == 1 and s.status['contacts'] == 2
    lift.status['in_guarded_event'] = False
    s.step()
    clock.t += 1.0
    lift.status['in_guarded_event'] = True
    s.step()
    assert len(played) == 2


def test_contacts_made_while_paused_are_quiet(monkeypatch):
    s, played, clock, lift, base, pitch = make(monkeypatch)
    s.pause() if hasattr(s, 'pause') else None
    lift.status['in_guarded_event'] = True  # Homing against a hardstop
    s.unpause()
    s.step()
    assert played == []
