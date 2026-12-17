from stretch4_body.behavior.safe_motions.safe_motion import SafeMotion

# ######################################################


class SafeMotionVelocityBrake(SafeMotion):
    """
    Monitor the lift and arm while in velocity mode, and brake them in time to stop before their soft motion limits.
    Overrides the commanded velocity with a safe velocity.
    """

    def __init__(self, robot):
        SafeMotion.__init__(self, name="safe_motion_velocity_brake", robot=robot)
        self.status = {
            'lift': {'in_vel_brake_zone': False, 'in_vel_mode': False},
            'arm': {'in_vel_brake_zone': False, 'in_vel_mode': False},
        }

    def step(self):
        # Return True if a velocity was overridden
        safe_motion_triggered = False
        for name in self.status:
            joint = self.robot.get_subsystem(name)
            if joint is None:
                continue
            self.status[name]['in_vel_brake_zone'] = False
            self.status[name]['in_vel_mode'] = joint.in_vel_mode
            if joint.in_vel_mode:
                v_curr = joint.status['vel']
                v_allowed = joint.get_safe_velocity(v_curr, v_deadband=.0005, pad_m=0.003)
                if v_curr != v_allowed:
                    joint.set_velocity(v_allowed)  # Override
                    self.status[name]['in_vel_brake_zone'] = True
                    safe_motion_triggered = True
        return safe_motion_triggered
