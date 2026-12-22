import time

import stretch4_body.core.hello_utils as hu
from stretch4_body.behavior.sentries.sentry import Sentry


class SentryGuardedContactSound(Sentry):
    """
    Plays a sound (the self collision one by default) when a guarded contact starts on any joint: the lift, arm and
    base (any of their guarded contact models, see core/guarded_contact.py) and the wrist joints.

    It watches every subsystem, and every end of arm joint, whose status has 'in_guarded_event', and plays on the
    cycle one goes from False to True. Contacts within min_interval_s of a sound (eg the base's wheels one after
    another) share it. Routines pause it, so homing against the hardstops is quiet.

    Runs under stretch_body_server, which steps it after SentryGuardedContactModel each control cycle.
    """
    def __init__(self, robot):
        Sentry.__init__(self, name='sentry_guarded_contact_sound', robot=robot)
        self.watched = []  # (label, object with a status dict)
        self.last = {}
        self.ts_last_sound = 0.0
        self.status = {'contacts': 0, 'last_contact': None}

    def startup(self):
        if not Sentry.startup(self):
            return False
        for name, subsystem in self.robot.subsystems.items():
            if isinstance(getattr(subsystem, 'status', None), dict) and 'in_guarded_event' in subsystem.status:
                self.watched.append((name, subsystem))
            for joint_name, joint in (getattr(subsystem, 'motors', None) or {}).items():
                if isinstance(getattr(joint, 'status', None), dict) and 'in_guarded_event' in joint.status:
                    self.watched.append((joint_name, joint))
        self._sync()
        return True

    def _sync(self):
        """Take the present contacts as known, so they make no sound (eg after a pause)."""
        self.last = {label: bool(obj.status.get('in_guarded_event')) for label, obj in self.watched}

    def unpause(self):
        self._sync()  # Contacts made while paused (eg homing) are not new

    def step(self):
        new = []
        for label, obj in self.watched:
            event = bool(obj.status.get('in_guarded_event'))
            if event and not self.last.get(label, False):
                source = (obj.status.get('guarded_contact') or {}).get('source')
                new.append(f'{label} ({source})' if source else label)
            self.last[label] = event
        if not new:
            return
        self.status['contacts'] += len(new)
        self.status['last_contact'] = ', '.join(new)
        now = time.time()
        if now - self.ts_last_sound >= self.params.get('min_interval_s', 0.5):
            hu.play_sound(hu.get_sounds_dir() + '/' + self.params.get('sound', 'water_drop.wav'))
            self.ts_last_sound = now
        self.logger.info(f"Guarded contact: {self.status['last_contact']}")
