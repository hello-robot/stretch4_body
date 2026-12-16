import stretch4_body.behavior.routines.routine as routine
from stretch4_body.utils.stow_utils import describe_unstowed_joints
from stretch4_body.behavior.routines.routine_homing import RoutineEndOfArmHome
import time

# ###############################################################3

WRIST_JOINTS = ['wrist_yaw', 'wrist_pitch', 'wrist_roll']


class RoutineRobotStow(routine.Routine):
    def __init__(self,robot):
        routine.Routine.__init__(self,name='routine_robot_stow',robot=robot)
        self.active_subroutine = None

    def cancel(self):
        if self.active_subroutine is not None:
            self.active_subroutine.cancel()
        super().cancel()

    def run(self,cmd_id,*args, **kwargs):
        """
        Cause the robot to move to its stow position.

        The wrist is homed first, as stowing from an arbitrary wrist orientation can hit the robot.
        Self-collision avoidance is paused while homing, and active for the rest of the stow.
        """

        super().run(cmd_id, *args, **kwargs)

        sm_paused, sentry_paused = self.pause_behaviors()
        try:
            success = self._run_stow(cmd_id, sentry_paused, *args, **kwargs)
        except Exception as e:
            self.logger.error(f"Stowing failed! {e=}")
            self.cancel()
            success = False
        finally:
            self.active_subroutine = None
            self.unpause_behaviors(sm_paused, sentry_paused)

        if not success and not self.is_canceled:
            self.logger.warning(f'Joints not at their stow position: {describe_unstowed_joints(self.robot)}')

        return success

    def _run_stow(self,cmd_id,sentry_paused,*args, **kwargs):

        tool=self.robot_params['robot']['tool']
        cfg=self.robot_params[tool]['stow']
        self.logger.info(f'Stowing robot for tool {tool}')

        if self.robot.is_stowed():
            self.logger.info('Robot is already stowed, nothing to do')
            return True

        self.check_runstop()
        if self.is_canceled:
            return False

        for joint in ('lift', 'arm'):
            if joint in self.robot.subsystems and not self.robot.subsystems[joint].is_homed():
                self.logger.warning(f'Not able to stow. The {joint} is not homed')
                return False

        if 'lift' in self.robot.subsystems:
            # Enough to clear the tool from hitting the base, while homing the wrist and stowing.
            # If already higher, hold the lift there so it doesn't droop while the wrist moves.
            pos_lift = max(cfg.get('lift_prestow', 0.35), self.robot.lift.status['pos'])
            self.logger.info('--------- Pre-Stowing Lift ----')
            self.robot.lift.move_to(pos_lift)
            at_setpoint = self.wait_until_at_setpoint(self.robot.lift.motor, timeout=10.0)
            # Check the position too, as the wrist homes without self-collision avoidance
            if not at_setpoint or self.robot.lift.status['pos'] < pos_lift - 0.02:
                self.logger.warning(f'Lift failed to reach final position when stowing. Expecting {pos_lift} but got {self.robot.lift.status["pos"]:.3f}')
                return False

        if self.robot.is_wrist_stowed():
            self.logger.info('Wrist is already stowed, not homing it')
        elif 'end_of_arm' in self.robot.subsystems:
            self.logger.info('--------- Homing Wrist ----')
            if not self._home_wrist(cmd_id):
                self.logger.warning('Wrist failed to home when stowing, aborting.')
                return False

        if not self._enable_self_collision(sentry_paused):
            return False

        if 'arm' in self.robot.subsystems:
            pos_arm = cfg['arm']
            threshold = 0.025
            # Bring in arm before bring down
            self.logger.info('--------- Stowing Arm ----')
            self.robot.arm.move_to(pos_arm)
            at_setpoint = self.wait_until_at_setpoint(self.robot.arm.motor, timeout=4.0)
            if self.is_canceled:
                return False
            # Check the position even if at the setpoint, as a collision stop replaces the commanded setpoint
            actual_pos = self.robot.arm.status['pos']
            within_threshold = abs(actual_pos - pos_arm) < threshold
            if not at_setpoint or not within_threshold:
                self.logger.warning(f'Arm failed to reach final position when stowing. Expecting {pos_arm} but got {actual_pos:.3f}. The arm is {"within" if within_threshold else "not within"} threshold, {"continuing" if within_threshold else "aborting"}.')

                if not within_threshold:
                    return False

        if 'end_of_arm' in self.robot.subsystems:
            cmd = ['end_of_arm', 'stow', cmd_id, args, kwargs]
            self.robot.eoa_loop.q_cmd.put(cmd)
            # Don't bring the lift down unless the wrist is folded in, eg. if a collision stop interrupted it.
            # The tool joint isn't checked, as a gripper holding something doesn't reach its stow position
            wrist_joints = [j for j in WRIST_JOINTS if j in cfg and j in self.robot.eoa_loop.status]
            if wrist_joints and not self.wait_on_cb(lambda: self.robot.is_stowed(joints=wrist_joints), timeout=10.0):
                self.logger.warning('Wrist failed to reach its stow position, aborting before lowering the lift.')
                return False

        if 'lift' in self.robot.subsystems:
            # Now bring lift down
            pos_lift = cfg['lift']
            self.logger.info('--------- Stowing Lift ----')
            self.robot.lift.move_to(pos_lift)
            if not self.wait_until_at_setpoint(self.robot.lift.motor, timeout=12.0):
                self.logger.warning(f'Lift failed to reach final position when stowing. Expecting {pos_lift} but got {self.robot.lift.status["pos"]:.3f}')
                return False

        stowed = self.robot.is_stowed()
        if not stowed:
            self.logger.warning('Stow finished but the robot is not at its stow positions')
        return stowed

    def _home_wrist(self, cmd_id):
        """Home the wrist joints, and the tool joints that aren't homed yet. Return True if success"""
        self.active_subroutine = RoutineEndOfArmHome(self.robot)
        try:
            success = self.active_subroutine._run_homing(cmd_id, skip_homed_tool=True)
            # The subroutine handles a runstop itself, so it doesn't cancel this routine
            return success and not self.active_subroutine.is_canceled and not self.is_canceled
        finally:
            self.active_subroutine = None

    def _enable_self_collision(self, sentry_paused):
        """
        Unpause self-collision avoidance, and wait for it to have checked the current pose.
        Return False if it isn't running. If it is disabled in the robot params, warn and return True.
        """
        name = 'sentry_self_collision'
        sentry = self.robot.sentry_manager.sentries.get(name)
        if sentry is None or not sentry.is_valid:
            self.logger.warning('Self-collision avoidance is not available, stowing without it.')
            return True

        self.logger.info('--------- Enabling Self-Collision Avoidance ----')
        ts = time.time()
        self.robot.sentry_manager.unpause([name])
        if name in sentry_paused:
            sentry_paused.remove(name) # Already unpaused
        if not self.wait_on_cb(lambda: sentry.status.get('ts_solver', 0) > ts, timeout=3.0):
            self.logger.warning('Self-collision avoidance is not running, aborting the stow.')
            return False
        return True
