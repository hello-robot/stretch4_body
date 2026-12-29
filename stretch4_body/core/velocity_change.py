import time

HOLD_S = 0.5  # If commands stop, keep reporting the last change for this long (s)


class VelocityChange:
    """
    Tells clients when a joint isn't getting the velocity they asked for, and why.
    Every joint has one. The server puts them all in status['velocity_changes'].

    status is empty when the joint gets the velocity asked for. Otherwise it holds:
      requested: the velocity asked for (m/s for the lift and arm, rad/s for the wrist)
      sent: the velocity the motor got instead
      reason: 'limit_brake'     slowed down to stop before the joint limit
              'max_speed'       more than the joint's max speed was asked for
              'self_collision'  stopped, or refused, by the self collision sentry
              'tilt'            stopped because the robot tilts
              'runstop'         stopped, or refused, by the runstop
              'watchdog'        wrist only: no command for 1 s. The lift and arm motors do this themselves and don't report it
              'not_homed'       refused because the joint is not homed
              'guarded_contact' wrist only: stopped, or refused, after a guarded contact
      ts: time of the last change (s)
    It is cleared when a command goes through unchanged, or HOLD_S after the last change if commands stop.
    """

    def __init__(self):
        self.status = {}

    def record(self, requested, sent, reason):
        """Call this every time a velocity is sent. Clears the status if nothing was changed."""
        if sent == requested:
            self.status.clear()
        else:
            self.status.update(requested=float(requested), sent=float(sent), reason=reason, ts=time.time())


def get_velocity_changes(*changes):
    """Return {joint: status} for only the joints being changed now. Takes one or more {joint: VelocityChange.status}."""
    ts = time.time()
    return {joint: dict(status)
            for c in changes for joint, status in c.items() if status and ts - status['ts'] < HOLD_S}
