from stretch4_body.behavior.safe_motions.safe_motion import SafeMotion
from stretch4_body.core.safe_velocity import get_brake_velocity

# ######################################################


class SafeMotionVelocityBrake(SafeMotion):
    """
    Monitor joints in velocity mode using the safe_velocity logic, which anticipates collisions with the hardstop.
    Override the command velocity with a safe velocity.
    """

    def __init__(self, robot):
        SafeMotion.__init__(self, name="safe_motion_velocity_brake", robot=robot)
        self.status = {
            'lift': {'in_vel_brake_zone': False, 'in_vel_mode': False},
            'arm': {'in_vel_brake_zone': False, 'in_vel_mode': False},
            'end_of_arm': {}  # Filled in by step(), per joint
        }

    def step(self):
        # Return True if a velocity was overridden
        safe_motion_triggered = False
        for name in ['lift', 'arm']:
            joint = self.robot.get_subsystem(name)
            if joint is None:
                continue
            self.status[name]['in_vel_brake_zone'] = False
            self.status[name]['in_vel_mode'] = joint.in_vel_mode
            if joint.in_vel_mode:
                v_curr = joint.status['vel']
                v_requested = joint.v_requested
                v_brake = get_brake_velocity(v_curr, joint.get_safe_velocity(v_curr, v_deadband=.0005), v_requested)
                if v_brake is not None:
                    # Override. Brake with the acceleration of the last command
                    ts_v_requested = joint.ts_v_requested
                    joint.set_velocity(v_brake, a_m=joint.motor_rad_to_translate_m(joint.accel_r_last))
                    joint.v_requested, joint.ts_v_requested = v_requested, ts_v_requested  # Put back the client's velocity, set_velocity replaced it with the brake's
                    if joint._is_motor_runstopped():
                        joint.velocity_change.record(v_requested, 0.0, 'runstop')
                    else:
                        joint.velocity_change.record(v_requested, v_brake, 'limit_brake')
                    self.status[name]['in_vel_brake_zone'] = True
                    safe_motion_triggered = True

        end_of_arm = self.robot.get_subsystem('end_of_arm')
        if end_of_arm is not None:
            end_of_arm.step_safe_motion_velocity_brake(self.robot.status)
            joints = self.robot.status['end_of_arm'].get('safe_motion_velocity_brake', {})
            self.status['end_of_arm']['safe_motion_velocity_brake'] = joints
            for j in joints:
                safe_motion_triggered = safe_motion_triggered or joints[j]['safe_motion_triggered']

        return safe_motion_triggered
