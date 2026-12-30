import time

HOLD_S = 0.5  # If commands stop, keep reporting the last change for this long (s)
NO_CHANGE = {'requested': 0.0, 'sent': 0.0, 'reason': '', 'ts': 0.0}  # What a joint reports when it gets the velocity asked for


class VelocityChange:
    """
    Tells clients when a joint isn't getting the velocity they asked for, and why.
    Every joint has one, and reports get_status() in its own status['velocity_change'],
    eg. robot.lift.status['velocity_change'] or robot.end_of_arm.wrist_yaw.status['velocity_change'].

    It always has the same fields, so tools like stretch_status can list and plot them.
    When the joint gets the velocity asked for, it is NO_CHANGE: reason is '' and the rest 0.0. Otherwise:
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
        self.status = {}  # The last change, or empty if there is none

    def record(self, requested, sent, reason):
        """Call this every time a velocity is sent. Clears the status if nothing was changed."""
        if sent == requested:
            self.status.clear()
        else:
            self.status.update(requested=float(requested), sent=float(sent), reason=reason, ts=time.time())

    def get_status(self):
        """Return a copy of the change to report now, or of NO_CHANGE if there is none or it is older than HOLD_S."""
        if self.status and time.time() - self.status['ts'] < HOLD_S:
            return dict(self.status)
        return dict(NO_CHANGE)
