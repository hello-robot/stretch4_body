
from typing import TypedDict

from stretch4_body.core.stepper import Stepper, StepperStatus
from stretch4_body.core.device import Device
from stretch4_body.core.guarded_contact_names import resolve_guarded_contact_name

import stretch4_body.core.hello_utils as hu
from stretch4_body.core.safe_velocity import get_safe_velocity_cap
from stretch4_body.core.velocity_change import VelocityChange, NO_CHANGE
import time
import sys


class PrismaticJoint(Device):
    """
    API to the Stretch Prismatic Joints
    """
    def __init__(self,name,usb=None,motor_name=None):
        Device.__init__(self,name )
        if usb is None:
            usb=self.params['usb_name']
        if motor_name is None:
            if name == 'lift':
                motor_name = 'hello-motor-lift'
            elif name == 'arm':
                motor_name = 'hello-motor-arm'
        self.motor = Stepper(usb=usb, name=motor_name)

        self.status_aux = {}

        self.thread_rate_hz = 5.0

        # Default controller params
        self.stiffness = 1.0
        self.i_feedforward=self.params['i_feedforward']
        self.i_feedforward_payload=0
        self.vel_r = self.translate_m_to_motor_rad(self.params['motion']['default']['vel_m'])
        self.accel_r = self.translate_m_to_motor_rad(self.params['motion']['default']['accel_m'])
        self.accel_r_last = self.accel_r
        self.soft_motion_limits = {'hard': [self.params['range_m'][0], self.params['range_m'][1]],
                                   'current': [self.params['range_m'][0], self.params['range_m'][1]],
                                   'user': [None, None]}

        self.status: "PrismaticJointStatus" = {'timestamp_pc': 0, 
                                               'pos': 0.0, 
                                               'vel': 0.0, 
                                               'force': 0.0, 
                                               'motor': self.motor.status, 
                                               'in_collision_stop':{'pos': False, 'neg': False},
                                               'braking_distance':0,
                                               'soft_motion_limits': self.get_soft_motion_limits(),
                                               'at_limit':{'pos': False, 'neg': False},
                                               'velocity_change': dict(NO_CHANGE)}

        self.in_vel_mode = False
        self.v_requested = 0.0  # Last velocity asked for (m/s), before any cap
        self.ts_v_requested = 0.0
        self.velocity_change = VelocityChange()
        self._was_runstopped = False
        self._prev_collision_update_ts = None
        self.watchdog_enabled = False
        self.ts_collision_stop = {'pos': 0, 'neg': 0}
        self.contact_sensitivity_pos = self.motor.params['guarded_contact']['medium_strength']['coeff_sensitivity_pos']
        self.contact_sensitivity_neg = self.motor.params['guarded_contact']['medium_strength']['coeff_sensitivity_neg']

    # ###########  Device Methods #############
    def startup(self):
        # Startup stepper first so that status is populated before this Device thread begins
        self.logger.info('Starting %s...'%self.name.capitalize())
        success = self.motor.startup()
        if success:
            Device.startup(self)
            self.__update_status()
            self.motor.set_motion_limits(self.translate_m_to_motor_rad(self.soft_motion_limits['current'][0]),
                                         self.translate_m_to_motor_rad(self.soft_motion_limits['current'][1]))
            if int(str(self.motor.board_info['protocol_version'])[1:]) >= 8:
                self.set_guarded_contact_sensitivity('medium_strength')
        else:
            self.logger.error('Failed to start %s'%self.name.capitalize())
        return success

    def stop(self):
        Device.stop(self)
        self.motor.stop()

    def pull_status(self,blocking=True):
        success=self.motor.pull_status(blocking)
        self.__update_status()
        return success

    def load_rpc_results(self,wait_on_result=True):
        success = True
        success = success and self.motor.load_rpc_results(wait_on_result)
        return success

    def __update_status(self):
        self.status['timestamp_pc'] = time.time()
        self.status['pos'] = self.motor_rad_to_translate_m(self.status['motor']['pos'])
        self.status['vel'] = self.motor_rad_to_translate_m(self.status['motor']['vel'])
        self.status['braking_distance']=self.get_braking_distance()
        self.status['soft_motion_limits'] = self.get_soft_motion_limits()
        self.status['at_limit'] = self.get_at_limit(self.status['pos'])
        self.status['velocity_change'] = self.velocity_change.get_status()

    def push_command(self,blocking=True):
        return self.motor.push_command(blocking)


    def pretty_print(self):
        print('----- %s ------ '%self.name.capitalize())
        print('Pos (m): ', self.status['pos'])
        print('Vel (m/s): ', self.status['vel'])
        print('Soft motion limits (m)', self.soft_motion_limits['current'])
        print('Timestamp PC (s):', self.status['timestamp_pc'])
        self.motor.pretty_print()

    # ###########  Rate Logging #############
    def enable_rate_logging(self,max_samples=1000):
        self.motor.enable_rate_logging(max_samples)

    def get_rate_log(self):
        return self.motor.get_rate_log()

    # ###################################################
    def enable_safety(self):
        self.motor.enable_safety()
        self.in_vel_mode = False  # Otherwise SafeMotionVelocityBrake can replace the safety stop with a velocity

    def disable_guarded_mode(self):
        self.motor.disable_guarded_mode()

    def enable_guarded_mode(self):
        self.motor.enable_guarded_mode()

    def disable_sync_mode(self):
        self.motor.disable_sync_mode()

    def enable_sync_mode(self):
        self.motor.enable_sync_mode()

    def disable_runstop(self):
        self.motor.disable_runstop()

    def enable_runstop(self):
        self.motor.enable_runstop()

    def get_at_limit(self, pos):
        joint_min, joint_max = self.get_soft_motion_limits()

        return {'pos': pos >= joint_max-0.01, 'neg': pos <= joint_min+0.01}

    def get_soft_motion_limits(self):
        """
            Return the currently applied soft motion limits: [min, max]

            The soft motion limit restricts joint motion to be <= its physical limits.

            There are two types of limits:
            Hard: The physical limits
            User: Limits set by the user software

            The joint is limited to the most restrictive range of the Hard / User values.
            Specifying a value of None for a limit indicates that no constraint exists for that limit type.
            This allows a User limits to be disabled.

        """
        return self.soft_motion_limits['current']

    def set_soft_motion_limit_min(self,x):
        """
        x: value to set a joints limit to
        """
        self.soft_motion_limits['user'][0]=x
        xn=max(filter(lambda x: x is not None, [self.soft_motion_limits['hard'][0],self.soft_motion_limits['user'][0]]))
        prev=self.soft_motion_limits['current'][:]
        self.soft_motion_limits['current'][0]=xn
        if xn != prev[0]:
            #print('New soft limit on min',xn)
            self.motor.set_motion_limits(self.translate_m_to_motor_rad(self.soft_motion_limits['current'][0]), self.translate_m_to_motor_rad(self.soft_motion_limits['current'][1]))

    def set_soft_motion_limit_max(self,x):
        """
        x: value to set a joints limit to
        """
        self.soft_motion_limits['user'][1]=x
        xn=min(filter(lambda x: x is not None, [self.soft_motion_limits['hard'][1],self.soft_motion_limits['user'][1]]))
        prev=self.soft_motion_limits['current'][:]
        self.soft_motion_limits['current'][1]=xn
        if xn != prev[1]:
            #print('New soft limit on max', xn)
            self.motor.set_motion_limits(self.translate_m_to_motor_rad(self.soft_motion_limits['current'][0]), self.translate_m_to_motor_rad(self.soft_motion_limits['current'][1]))

    # ###################################################



    def set_guarded_contact_sensitivity(self, mode_name=None):
        if self.motor.hw_valid and int(str(self.motor.board_info['protocol_version'])[1:]) < 8:
            raise NotImplementedError('This method not supported for firmware on protocol {0}.'.format(self.motor.board_info['protocol_version']))
        mode_name = resolve_guarded_contact_name(mode_name, self.logger)
        if mode_name == 'off':
            self.disable_guarded_mode()
            return
        if mode_name not in self.motor.params['guarded_contact']:
            self.logger.error(f'{self.name}: unknown guarded contact sensitivity {mode_name}, keeping the current one')
            return
        self.enable_guarded_mode()
        c_sens_p = self.contact_sensitivity_pos if self.motor.params['guarded_contact'][mode_name]['coeff_sensitivity_pos'] is None else self.motor.params['guarded_contact'][mode_name]['coeff_sensitivity_pos']
        c_sens_n = self.contact_sensitivity_neg if self.motor.params['guarded_contact'][mode_name]['coeff_sensitivity_neg'] is None else self.motor.params['guarded_contact'][mode_name]['coeff_sensitivity_neg']
        self.contact_sensitivity_pos = c_sens_p
        self.contact_sensitivity_neg = c_sens_n
        self.motor.set_guarded_contact_sensitivity(c_sens_p, c_sens_n)

    def set_velocity(self, v_m, a_m=None,stiffness=None, req_calibration=True,
                     contact_sensitivity_pos=None, contact_sensitivity_neg=None):
        """
        v_m: commanded joint velocity (m/s)
        a_m: acceleration for trapezoidal motion profile (m/s^2)
        stiffness: stiffness of motion. Range 0.0 (min) to 1.0 (max)
        req_calibration: Disallow motion prior to homing
        contact_sensitivity_pos: postive contact sensitivity factor (Range: 0.0 (max) to 1.0 (min))
        contact_sensitivity_neg: negative contact sensitivity factor (Range: 0.0 (max) to 1.0 (min))
        """

   
        if req_calibration:
            if not self.motor.status['pos_calibrated']:
                self.logger.warning('%s not calibrated'%self.name.capitalize())
                self.velocity_change.record(v_m, 0.0, 'not_homed')
                return

        if self.status['in_collision_stop']['pos'] and v_m > 0:
            self.logger.warning(
                'In collision. Motion disabled in direction %s for %s. Not executing set_velocity' % ('pos', self.name),
                extra={'throttle_s': 1.0}
            )
            self.velocity_change.record(v_m, 0.0, 'self_collision')
            return
        elif self.status['in_collision_stop']['neg'] and v_m < 0:
            self.logger.warning(
                'In collision. Motion disabled in direction %s for %s. Not executing set_velocity' % ('neg', self.name),
                extra={'throttle_s': 1.0}
            )
            self.velocity_change.record(v_m, 0.0, 'self_collision')
            return

        self.v_requested = v_m
        self.ts_v_requested = time.time()
        v_m=min(self.params['motion']['max']['vel_m'],v_m) if v_m>=0 else max(-1*self.params['motion']['max']['vel_m'],v_m)

        if stiffness is not None:
            stiffness = max(0.0, min(1.0, stiffness))
        else:
            stiffness = self.stiffness

        if a_m is not None:
            a_r = self.translate_m_to_motor_rad(min(abs(a_m), self.params['motion']['max']['accel_m']))
        else:
            a_r = self.accel_r

        self.accel_r_last = a_r
        v_max = v_m
        v_m = self.get_safe_velocity(v_m)  # After accel_r_last, so the cap uses the acceleration of this command
        if self._is_motor_runstopped():
            self.velocity_change.record(self.v_requested, 0.0, 'runstop')  # The motor ignores the command
        else:
            self.velocity_change.record(self.v_requested, v_m, 'limit_brake' if v_m != v_max else 'max_speed')
        v_r = self.translate_m_to_motor_rad(v_m)

        if contact_sensitivity_pos is None:
            contact_sensitivity_pos = self.contact_sensitivity_pos

        if contact_sensitivity_neg is None:
            contact_sensitivity_neg = self.contact_sensitivity_neg

        if self.params['use_vel_traj']:
            ctrl_mode = Stepper.MODE_VEL_TRAJ
        else:
            ctrl_mode = Stepper.MODE_VEL_PID

        self.motor.set_command(mode=ctrl_mode,
                            v_des=v_r,
                            a_des=a_r,
                            stiffness=stiffness,
                            i_feedforward=self.i_feedforward+self.i_feedforward_payload,
                            coeff_sensitivity_pos=contact_sensitivity_pos,
                            coeff_sensitivity_neg=contact_sensitivity_neg)
        self.in_vel_mode = True

    def is_sync_required(self,ts_last_motor_sync):
        return self.motor.is_sync_required(ts_last_motor_sync)

    def move_to(self,x_m,v_m=None, a_m=None, stiffness=None,
                req_calibration=True,contact_sensitivity_pos=None, contact_sensitivity_neg=None):
        """
        x_m: commanded absolute position (meters). x_m=0 is down. x_m=~1.1 is up
        v_m: velocity for trapezoidal motion profile (m/s)
        a_m: acceleration for trapezoidal motion profile (m/s^2)
        stiffness: stiffness of motion. Range 0.0 (min) to 1.0 (max)
        req_calibration: Disallow motion prior to homing
        contact_sensitivity_pos: postive contact sensitivity factor (Range: 0.0 (max) to 1.0 (min))
        contact_sensitivity_neg: negative contact sensitivity factor (Range: 0.0 (max) to 1.0 (min))
        """

        if req_calibration:
            if not self.motor.status['pos_calibrated']:
                self.logger.warning('%s not calibrated'%self.name.capitalize())
                return
            old_x_m = x_m
            x_m = min(max(self.soft_motion_limits['current'][0], x_m), self.soft_motion_limits['current'][1]) #Only clip motion when calibrated
            if x_m != old_x_m:
                self.logger.debug(f'Clipping move_to({old_x_m}) with soft limits {self.soft_motion_limits['current']}')

        if self.status['in_collision_stop']['pos'] and self.status['pos'] < x_m:
            self.logger.warning(
                'In collision. Motion disabled in direction %s for %s. Not executing move_by' % ('pos', self.name),
                extra={'throttle_s': 1.0}
            )
            return

        if self.status['in_collision_stop']['neg'] and self.status['pos'] > x_m:
            self.logger.warning(
                'In collision. Motion disabled in direction %s for %s. Not executing move_by' % ('neg', self.name),
                extra={'throttle_s': 1.0}
            )
            return

        if stiffness is not None:
            stiffness = max(0.0, min(1.0, stiffness))
        else:
            stiffness = self.stiffness

        if v_m is not None:
            v_r=self.translate_m_to_motor_rad(min(abs(v_m), self.params['motion']['max']['vel_m']))
        else:
            v_r = self.vel_r

        if a_m is not None:
            a_r = self.translate_m_to_motor_rad(min(abs(a_m), self.params['motion']['max']['accel_m']))
        else:
            a_r = self.accel_r

        self.accel_r_last = a_r

        if contact_sensitivity_pos is None:
            contact_sensitivity_pos = self.contact_sensitivity_pos
        if contact_sensitivity_neg is None:
            contact_sensitivity_neg = self.contact_sensitivity_neg

        self.motor.set_command(mode = Stepper.MODE_POS_TRAJ,
                                x_des=self.translate_m_to_motor_rad(x_m),
                                v_des=v_r,
                                a_des=a_r,
                                stiffness=stiffness,
                                i_feedforward=self.i_feedforward+self.i_feedforward_payload,
                                coeff_sensitivity_pos=contact_sensitivity_pos,
                                coeff_sensitivity_neg=contact_sensitivity_neg)
        self.in_vel_mode = False



    def move_by(self,x_m,v_m=None, a_m=None, stiffness=None,  req_calibration=True,
                contact_sensitivity_pos=None, contact_sensitivity_neg=None):
        """
        x_m: commanded incremental motion (meters).
        v_m: velocity for trapezoidal motion profile (m/s)
        a_m: acceleration for trapezoidal motion profile (m/s^2)
        stiffness: stiffness of motion. Range 0.0 (min) to 1.0 (max)
        req_calibration: Disallow motion prior to homing
        contact_sensitivity_pos: postive contact sensitivity factor (Range: 0.0 (max) to 1.0 (min))
        contact_sensitivity_neg: negative contact sensitivity factor (Range: 0.0 (max) to 1.0 (min))
        """

        if req_calibration:
            if not self.motor.status['pos_calibrated']:
                self.logger.warning('%s not calibrated'%self.name.capitalize())
                return
            else:
                old_x_m = x_m
                if self.status['pos'] + x_m < self.soft_motion_limits['current'][0]:  #Only clip motion when calibrated
                    x_m = self.soft_motion_limits['current'][0] - self.status['pos']
                if self.status['pos'] + x_m > self.soft_motion_limits['current'][1]:
                    x_m = self.soft_motion_limits['current'][1] - self.status['pos']
                if x_m != old_x_m:
                    self.logger.debug(
                        'Clipping {0} + move_by({1}) with soft limits {2}'.format(self.status['pos'], old_x_m,
                                                                                  self.soft_motion_limits['current']))

        # Handle collision logic
        if self.status['in_collision_stop']['pos'] and x_m > 0:
            self.logger.warning(
                'In collision. Motion disabled in direction %s for %s. Not executing move_by' % ('pos', self.name),
                extra={'throttle_s': 1.0}
            )
            return

        if self.status['in_collision_stop']['neg'] and x_m < 0:
            self.logger.warning(
                'In collision. Motion disabled in direction %s for %s. Not executing move_by' % ('neg', self.name),
                extra={'throttle_s': 1.0}
            )
            return

        if stiffness is not None:
            stiffness = max(0.0, min(1.0, stiffness))
        else:
            stiffness = self.stiffness

        if v_m is not None:
            v_r=self.translate_m_to_motor_rad(min(abs(v_m), self.params['motion']['max']['vel_m']))
        else:
            v_r = self.vel_r

        if a_m is not None:
            a_r = self.translate_m_to_motor_rad(min(abs(a_m), self.params['motion']['max']['accel_m']))
        else:
            a_r = self.accel_r

        self.accel_r_last = a_r

        if contact_sensitivity_pos is None:
            contact_sensitivity_pos = self.contact_sensitivity_pos
        if contact_sensitivity_neg is None:
            contact_sensitivity_neg = self.contact_sensitivity_neg
        self.motor.set_command(mode = Stepper.MODE_POS_TRAJ_INCR,
                                x_des=self.translate_m_to_motor_rad(x_m),
                                v_des=v_r,
                                a_des=a_r,
                                stiffness=stiffness,
                                i_feedforward=self.i_feedforward+self.i_feedforward_payload,
                                coeff_sensitivity_pos=contact_sensitivity_pos,
                                coeff_sensitivity_neg=contact_sensitivity_neg)
        self.in_vel_mode = False


    # ######### Utility ##############################


    def motor_rad_to_translate_m(self,ang): #Override
        self.logger.warning('motor_rad_to_translate_m not implemented in %s'%self.name)
        pass

    def translate_m_to_motor_rad(self, x):#Override
        self.logger.warning('motor_rad_to_translate_m not implemented in %s' % self.name)
        pass

    def wait_until_at_setpoint(self, timeout=15.0):
        return self.motor.wait_until_at_setpoint(timeout=timeout)

    def wait_while_is_moving(self,timeout=15.0, use_motion_generator=True):
        return self.motor.wait_while_is_moving(timeout=timeout, use_motion_generator=use_motion_generator)

    def wait_for_contact(self, timeout=5.0):
        ts=time.time()
        while (time.time()-ts<timeout):
            self.pull_status()
            if self.motor.status['in_guarded_event']:
                return True
            if self.motor.status['runstop_on']:
                return False
            time.sleep(0.01)
        return False

    def step_collision_avoidance(self,in_collision):
        """
        Disable the ability to command motion in the positive or negative direction
        If the joint is in motion in that direction, force it to stop
        Parameters
        ----------
        in_collision: {'pos': False, 'neg': False},etc
        """

        # if in_collision['pos'] and in_collision['neg']:
        #     print('Invalid IN_COLLISION for joint %s'%self.name)
        #     return
        if not self.is_homed():
            return

        for dir in ['pos', 'neg']:
            if in_collision[dir] and not self.status['in_collision_stop'][dir]:
                # Stop current motion
                self.record_velocity_stop('self_collision')
                self.enable_safety()
                self.push_command()
                self.status['in_collision_stop'][dir] = True
                self.ts_collision_stop[dir] = time.time()
                self.collision_till_zero_vel_counter = 0

            # Reset if out of collision (at least 1s after collision)
            if self.status['in_collision_stop'][dir] and not in_collision[dir] and time.time() - self.ts_collision_stop[dir] > 1.0:
                self.status['in_collision_stop'][dir] = False


    def get_braking_distance(self, v=None, acc=None):
        """
        Compute signed distance to brake the joint from velocity v (default current status['vel'])
        The sign is the direction of motion, which the self collision sentry relies on.
        """
        if v is None:
            v = self.status['vel']
        if acc is None:
            acc = self.params['motion']['max']['accel_m']
        if acc <= 0:
            return 0.0
        t_brake = abs(v / acc)  # How long to brake from speed (s)
        d_brake = t_brake * v / 2  # How far it will go before stopping (pos/neg)
        return d_brake

    # ############# Safe velocity control ###################

    def get_safe_velocity(self, v_des, v_deadband=.005, pad_m=None):
        """
        Return v_des, capped so the joint can still stop before its soft motion limit (see get_safe_velocity_cap).
        It slows down smoothly as it gets close, and reaches 0 at the pad.
        v_des: velocity to check (m/s)
        v_deadband: velocities below this are passed through, to filter noise if v_des is a measured velocity (m/s)
        pad_m: distance from the limit to stop at (m). Default: the safe_vel_pad_m param
        """
        if not self.params['set_safe_velocity'] or abs(v_des) < v_deadband: # m/s, filter noise if v_des is encoder signal, not controller setp
            return v_des
        if pad_m is None:
            pad_m = self.params['safe_vel_pad_m']

        x_curr = self.status['pos']
        lim_lower, lim_upper = self.get_soft_motion_limits()
        d = (lim_upper - x_curr if v_des > 0 else x_curr - lim_lower) - pad_m
        accel_m = abs(self.motor_rad_to_translate_m(self.accel_r_last))
        return get_safe_velocity_cap(v_des, d, accel_m, self.params['safe_vel_speed_pad_s'],
                                     self.params['motion']['vel_is_moving_thresh'], v_meas=self.status['vel'])

    def _is_motor_runstopped(self):
        return bool(self.motor.status['runstop_on'] and self.motor.gains['enable_runstop'])

    def record_velocity_stop(self, reason):
        """Record why the joint is about to be stopped. Does nothing if it isn't moving under a velocity command."""
        if self.in_vel_mode and time.time() - self.ts_v_requested < 1.0:  # After 1 s without a command, the motor has already stopped by itself
            self.velocity_change.record(self.v_requested, 0.0, reason)

    def step_sentry(self,robot_status):
        self.motor.step_sentry(robot_status)
        is_runstopped = self._is_motor_runstopped()
        if is_runstopped and not self._was_runstopped:
            self.record_velocity_stop('runstop')
        self._was_runstopped = is_runstopped

    def is_homed(self):
        return self.motor.status['pos_calibrated']

    def home(self):
        """
        Home the joint using the procedure selected by params['homing']['controller']:
          'imax': current-limited push into the hardstop with stall detection (see home_imax)
          'gc': guarded contact detection at the hardstop (see home_gc)
        Joints without a 'controller' param use 'gc'.
        Return True if successful
        """
        controller = self.params['homing'].get('controller', 'gc')
        if controller == 'imax':
            return self.home_imax()
        if controller == 'gc':
            return self.home_gc()
        self.logger.error(f'Unknown homing controller {controller} for {self.name.capitalize()}. '
                          f'Expected imax or gc')
        return False

    def home_imax(self):
        """
        Home by pushing into the hardstop with limited motor current, detecting the stall via joint velocity.
          1) Lower the motor current limits to homing.iMaxPos / homing.iMaxNeg and disable guarded contacts
          2) Command motion well past the hardstop
          3) Wait t_ignore, then monitor velocity until it is near zero (joint stalled at the hardstop)
          4) Keep pushing for t_settle, then mark the home position (without leaving the motion mode)
          5) Restore guarded contacts / current limits and move to homing.end_pos
        Return True if successful
        """
        t_ignore = 1.0        # Time after commanding motion before velocity monitoring starts (s)
        vel_thresh = 0.005    # |velocity| below which the joint is considered stalled (m/s)
        stall_samples = 3     # Consecutive samples below vel_thresh required to declare a stall
        t_settle = 0.5        # Time to keep pushing against the hardstop before marking (s)
        timeout_stall = 15.0  # Max time to wait for a stall (s)
        timeout_end = 10.0    # Max time to reach end_pos (s)
        dt = 0.01             # Status polling period (s)

        if not self.motor.hw_valid:
            self.logger.warning('Not able to home %s. Hardware not present' % self.name.capitalize())
            return False

        end_pos = self.params['homing']['end_pos']
        to_positive_stop = self.params['homing']['to_positive_stop']
        v_m = self.params['homing']['v_m']
        a_m = self.params['homing']['a_m']
        x_mark_m = self.params['range_m'][1] if to_positive_stop else self.params['range_m'][0]

        success = True
        print('Homing %s with imax controller...' % self.name.capitalize())
        self.pull_status()

        # Stash gains to restore afterwards
        prev_enable_guarded_mode = self.motor.gains['enable_guarded_mode']
        prev_enable_sync_mode = self.motor.gains['enable_sync_mode']
        prev_safety_hold = self.motor.gains['safety_hold']
        prev_safety_stiffness = self.motor.gains['safety_stiffness']
        prev_iMax_pos = self.motor.gains['iMax_pos']
        prev_iMax_neg = self.motor.gains['iMax_neg']

        try:
            # Limit current and disable guarded contacts
            self.motor.gains['iMax_pos'] = self.params['homing']['iMax_pos']
            self.motor.gains['iMax_neg'] = self.params['homing']['iMax_neg']
            self.motor.disable_guarded_mode()
            self.motor.disable_sync_mode()
            # self.motor.gains['safety_hold'] = self.params['homing']['safety_hold']
            # self.motor.gains['safety_stiffness'] = self.params['homing']['safety_stiffness']
            self.motor.set_gains()
            self.motor.reset_pos_calibrated()
            self.push_command()
            self.pull_status()
            # Command motion well past the hardstop
            x_goal = 5.0 if to_positive_stop else -5.0
            self.move_by(x_m=x_goal, v_m=v_m, a_m=a_m, req_calibration=False)
            self.push_command()

            # Wait, then monitor velocity until stalled at the hardstop. Then keep pushing to settle.
            ts = time.time()
            ts_stall = None
            n_below = 0
            while True:
                self.pull_status()
                t = time.time() - ts
                if self.motor.status['runstop_on']:
                    self.logger.warning('%s homing failed. Runstop active' % self.name.capitalize())
                    success = False
                    break
                if ts_stall is None:
                    if t > t_ignore:
                        n_below = n_below + 1 if abs(self.status['vel']) < vel_thresh else 0
                        if n_below >= stall_samples:
                            ts_stall = time.time()
                            self.logger.info(f'Hardstop detected at motor position (rad) {self.motor.status["pos"]}, '
                                             f'current {self.motor.status["current"]:+.3f} A')
                        elif t > t_ignore + timeout_stall:
                            self.logger.warning('%s homing failed. No stall detected' % self.name.capitalize())
                            success = False
                            break
                elif time.time() - ts_stall >= t_settle:
                    break
                time.sleep(dt)

            if success:
                # Mark the home position while still pushing against the hardstop.
                # Stepper.mark_position() refuses unless in MODE_SAFETY/HOLD, but that check is Python-side only:
                # the firmware applies TRIGGER_MARK_POS in any mode and resets the motion generator to the marked
                # position (stretch_firmware_ii hello_stepper2/HelloController.cpp), so set the trigger directly.
                #
                # Mark, gain restore and the move to end_pos are sent in ONE push_command(), which always sends
                # trigger -> gains -> command in that order. So the firmware marks first, then restores gains, then
                # starts the move in the newly marked frame. This avoids any window where the old incremental
                # target (in the uncalibrated frame) is still active with full current restored.
                #
                # Sync mode is restored only after the final move: with enable_sync_mode=1 the stepper waits for a
                # sync pulse (sent by the server/pimu, not in direct mode) before executing a new motion command.
                self.logger.info(f'Marking {self.name.capitalize()} position to {x_mark_m} (m)')
                self.motor._trigger_data = self.translate_m_to_motor_rad(x_mark_m)
                self.motor._trigger |= Stepper.TRIGGER_MARK_POS
                self.motor._dirty_trigger = True
                self.motor.set_pos_calibrated()

                self.motor.gains['enable_guarded_mode'] = prev_enable_guarded_mode
                self.motor.gains['safety_hold'] = prev_safety_hold
                self.motor.gains['safety_stiffness'] = prev_safety_stiffness
                self.motor.gains['iMax_pos'] = prev_iMax_pos
                self.motor.gains['iMax_neg'] = prev_iMax_neg
                self.motor.set_gains()

                self.move_to(x_m=end_pos, req_calibration=False)
                self.push_command()

                time.sleep(0.5)  # Let motion start before checking near_pos_setpoint
                if not self.motor.wait_until_at_setpoint(timeout=timeout_end):
                    self.logger.warning('%s failed to reach final position' % self.name.capitalize())
                    success = False
            else:
                self.motor.enable_safety()
                self.push_command()
        finally:
            # Restore all gains, including sync mode (also covers error / Ctrl-C paths)
            self.motor.gains['enable_guarded_mode'] = prev_enable_guarded_mode
            self.motor.gains['enable_sync_mode'] = prev_enable_sync_mode
            self.motor.gains['safety_hold'] = prev_safety_hold
            self.motor.gains['safety_stiffness'] = prev_safety_stiffness
            self.motor.gains['iMax_pos'] = prev_iMax_pos
            self.motor.gains['iMax_neg'] = prev_iMax_neg
            self.motor.set_gains()
            self.push_command()

        if success:
            self.logger.info(f'{self.name.capitalize()} homing successful')
        return success

    def home_gc(self):
        """
          Home using guarded contact detection at the hardstop.
          end_pos: position to end on
          to_positive_stop:
          -- True: Move to the positive direction stop and mark to range_m[1]
          -- False: Move to the negative direction stop and mark to range_m[0]
          v_m: max velocity to move by during homing
          a_m: accelration to move by during homing
          return True if successful
          """

        if not self.motor.hw_valid:
            self.logger.warning('Not able to home %s. Hardware not present' % self.name.capitalize())
            return False

        end_pos = self.params['homing']['end_pos']
        to_positive_stop = self.params['homing']['to_positive_stop']
        v_m = self.params['homing']['v_m']
        a_m = self.params['homing']['a_m']

        success = True
        print('Homing %s with guarded_contact controller...' % self.name.capitalize())
        self.pull_status()

        # Set contact behavior
        prev_enable_guarded_mode = self.motor.gains['enable_guarded_mode']
        prev_enable_sync_mode = self.motor.gains['enable_sync_mode']
        prev_safety_hold = self.motor.gains['safety_hold']
        prev_safety_stiffness = self.motor.gains['safety_stiffness']

        self.motor.enable_guarded_mode()
        self.motor.disable_sync_mode()
        self.motor.gains['safety_hold'] = self.params['homing']['safety_hold']
        self.motor.gains['safety_stiffness'] = self.params['homing']['safety_stiffness']

        self.motor.set_gains()

        self.motor.reset_pos_calibrated()
        self.push_command()
        self.pull_status()

        if to_positive_stop:
            x_goal_1 = 5.0  # Well past the stop
        else:
            x_goal_1 = -5.0
        self.move_by(x_m=x_goal_1, v_m=v_m, a_m=a_m,
                     contact_sensitivity_pos=self.params['homing']['contact_sensitivity'],
                     contact_sensitivity_neg=self.params['homing']['contact_sensitivity'], req_calibration=False)
        self.push_command()
        if to_positive_stop:
            x = self.translate_m_to_motor_rad(self.params['range_m'][1])
        else:
            x = self.translate_m_to_motor_rad(self.params['range_m'][0])

        time.sleep(0.5)
        self.motor.mark_position_on_contact(x)
        self.push_command()

        # Move to stop
        # self.motor.pretty_print()
        if self.wait_for_contact(timeout=15.0):  # timeout=15.0):
            # input('Enter to continue')  # Needs time to settle
            #time.sleep(1.0)
            self.pull_status()
            # self.motor.pretty_print()
            self.logger.info(f'Hardstop detected at motor position (rad) {self.motor.status["pos"]}')

            if to_positive_stop:
                self.logger.info(f'Marking {self.name.capitalize()} position to {self.params["range_m"][1]} (m)')
            else:
                self.logger.info(f'Marking {self.name.capitalize()} position to {self.params["range_m"][0]} (m)')
            self.motor.set_pos_calibrated()
            self.push_command()
        else:
            self.logger.warning('%s homing failed. Failed to detect contact' % self.name.capitalize())
            self.motor.reset_mark_position_on_contact()
            self.motor.enable_safety()
            self.push_command()
            success = False
        # input('Enter to continue2')
        time.sleep(1.0)
        if success:
            self.move_to(x_m=end_pos, req_calibration=False)
            self.push_command()
            # time.sleep(1.0)
            if not self.motor.wait_until_at_setpoint():
                self.logger.warning('%s failed to reach final position' % self.name.capitalize())
                success = False

        # Restore previous modes
        self.motor.gains['enable_guarded_mode'] = prev_enable_guarded_mode
        self.motor.gains['enable_sync_mode'] = prev_enable_sync_mode
        self.motor.gains['safety_hold'] = prev_safety_hold
        self.motor.gains['safety_stiffness'] = prev_safety_stiffness
        self.motor.set_gains()

        self.push_command()
        if success:
            self.logger.info(f'{self.name.capitalize()} homing successful')
        return success

    def home2(self):
        """
        end_pos: position to end on
        to_positive_stop:
        -- True: Move to the positive direction stop and mark to range_m[1]
        -- False: Move to the negative direction stop and mark to range_m[0]
        v_m: max velocity to move by during homing
        a_m: accelration to move by during homing
        return True if successful
        """

        if not self.motor.hw_valid:
            self.logger.warning('Not able to home %s. Hardware not present' % self.name.capitalize())
            return False

        end_pos = self.params['homing']['end_pos']
        to_positive_stop = self.params['homing']['to_positive_stop']
        v_m = self.params['homing']['v_m']
        a_m = self.params['homing']['a_m']

        success = True
        self.logger.info(f'Homing {self.name.capitalize()}...')
        self.pull_status()

        prev_enable_guarded_mode = self.motor.gains['enable_guarded_mode']
        prev_enable_sync_mode = self.motor.gains['enable_sync_mode']
        prev_safety_hold = self.motor.gains['safety_hold']
        prev_safety_stiffness = self.motor.gains['safety_stiffness']
        self.motor.enable_guarded_mode()
        self.motor.disable_sync_mode()

        self.motor.reset_pos_calibrated()
        self.push_command()
        self.pull_status()

        if to_positive_stop:
            x_goal_1 = 5.0  # Well past the stop
        else:
            x_goal_1 = -5.0

        # Move to stop

        self.move_by(x_m=x_goal_1, v_m=v_m, a_m=a_m,
                     contact_sensitivity_pos=self.params['homing']['contact_sensitivity'],
                     contact_sensitivity_neg=self.params['homing']['contact_sensitivity'], req_calibration=False)
        self.push_command()

        # self.motor.pretty_print()
        if self.wait_for_contact(timeout=15.0):  # timeout=15.0):
            # input('Enter to continue')  # Needs time to settle
            time.sleep(1.0)
            self.pull_status()
            # self.motor.pretty_print()
            self.logger.info(f'Hardstop detected at motor position (rad) {self.motor.status["pos"]}')
            x_dir_1 = self.status['pos']

            if to_positive_stop:
                x = self.translate_m_to_motor_rad(self.params['range_m'][1])
                self.logger.info(f'Marking {self.name.capitalize()} position to {self.params["range_m"][1]} (m)')
            else:
                x = self.translate_m_to_motor_rad(self.params['range_m'][0])
                self.logger.info(f'Marking {self.name.capitalize()} position to {self.params["range_m"][0]} (m)')
            self.motor.mark_position(x)
            self.motor.set_pos_calibrated()
            self.push_command()

        else:
            self.logger.warning('%s homing failed. Failed to detect contact' % self.name.capitalize())
            success = False
        # input('Enter to continue2')
        time.sleep(1.0)
        if success:
            self.move_to(x_m=end_pos, req_calibration=False)
            self.push_command()
            # time.sleep(1.0)
            if not self.motor.wait_until_at_setpoint():
                self.logger.warning('%s failed to reach final position' % self.name.capitalize())
                success = False

        # Restore previous settings
        self.motor.gains['enable_guarded_mode'] = prev_enable_guarded_mode
        self.motor.gains['enable_sync_mode'] = prev_enable_sync_mode
        self.motor.gains['safety_hold']=prev_safety_hold
        self.motor.gains['safety_stiffness'] = prev_safety_stiffness
        self.motor.set_gains()

        self.push_command()
        if success:
            self.logger.info(f'{self.name.capitalize()} homing successful')
        return success


class PrismaticJointCollisionStatus(TypedDict):
    pos:bool
    neg: bool
class PrismaticJointStatus(TypedDict):
    timestamp_pc: float
    pos:float
    vel: float 
    force: float 
    motor: StepperStatus
    in_collision_stop: PrismaticJointCollisionStatus
    braking_distance: float 
    velocity_change: dict
