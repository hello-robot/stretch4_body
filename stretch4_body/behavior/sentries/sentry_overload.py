import time
from stretch4_body.behavior.sentries.sentry import Sentry


class SentryOverload(Sentry):
    """
    Warns when a wrist joint keeps pushing on something without moving, so someone can check the robot.
    It only warns. It doesn't stop the joint, as it may be pushing on purpose, eg. on a door.

    status['overloaded'] is empty when no joint is pushing. Otherwise it holds, for each joint:
      current_mA: how hard it is pushing
      since: when it started (s)
    """

    def __init__(self, robot):
        Sentry.__init__(self, name='sentry_overload', robot=robot)
        self.status = {'overloaded': {}}
        self._ts_start = {}  # When each joint that is pushing now started

    def step(self):
        overloaded = {}
        for name in self.params['joints']:
            joint = self.robot.end_of_arm.status.get(name)
            if joint is None:
                continue
            if abs(joint['vel']) > self.params['max_vel'] or joint['current_mA'] < self.params['min_current_mA']:
                self._ts_start.pop(name, None)
                continue
            since = self._ts_start.setdefault(name, time.time())
            if time.time() - since > self.params['min_time_s']:
                overloaded[name] = {'current_mA': joint['current_mA'], 'since': since}
                if name not in self.status['overloaded']:
                    self.logger.warning(f"{name} has been pushing on something for {self.params['min_time_s']:.0f} s "
                                        f"({joint['current_mA']:.0f} mA). Check the robot if this is not on purpose.")
        self.status['overloaded'] = overloaded
