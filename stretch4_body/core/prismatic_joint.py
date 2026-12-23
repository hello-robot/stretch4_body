
from typing import TypedDict

from stretch4_body.core.stepper import Stepper, StepperStatus
from stretch4_body.core.device import Device
from stretch4_body.core.guarded_contact_names import resolve_contact_strength
from stretch4_body.core.guarded_contact import GuardedContact
from stretch4_body.core.contact_response import ContactResponse

import stretch4_body.core.hello_utils as hu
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
        self.soft_motion_limits = {'hard': [self.params['range_m'][0], self.params['range_m'][1]],
                                   'current': [self.params['range_m'][0], self.params['range_m'][1]],
                                   'user': [None, None]}

        self.guarded_contact = GuardedContact(self.name, [self.motor], self.params.get('guarded_contact'), self.logger)
        self.contact_response = ContactResponse(self, (self.params.get('guarded_contact') or {}).get('response'))
        self.status: "PrismaticJointStatus" = {'timestamp_pc': 0, 
                                               'pos': 0.0, 
                                               'vel': 0.0, 
                                               'force': 0.0, 
                                               'motor': self.motor.status, 
                                               'in_collision_stop':{'pos': False, 'neg': False},
                                               'braking_distance':0,
                                               'soft_motion_limits': self.get_soft_motion_limits(),
                                               'at_limit':{'pos': False, 'neg': False},
                                               'in_guarded_event': False,
                                               'guarded_contact': self.guarded_contact.status,
                                               'contact_response': self.contact_response.status}

        self.in_vel_brake_zone = False
        self.in_vel_mode = False 
        self.dist_to_min_max = None # track dist to min,max limits
        self.vel_brake_zone_thresh = 0.02 # initial/minimum brake zone thresh value
        self._prev_set_vel_ts = None
        self._prev_collision_update_ts = None
        self.watchdog_enabled = False
        self.total_range = abs(self.params['range_m'][1] - self.params['range_m'][0])
        self.ts_collision_stop = {'pos': 0, 'neg': 0}

    # ###########  Device Methods #############
    def startup(self):
        # Startup stepper first so that status is populated before this Device thread begins
        self.logger.info('Starting %s...'%self.name.capitalize())
        success = self.motor.startup()
        if success:
            Device.startup(self)
            self.__update_status()
            self._sync_safety_feedforward()
            self.motor.set_motion_limits(self.translate_m_to_motor_rad(self.soft_motion_limits['current'][0]),
                                         self.translate_m_to_motor_rad(self.soft_motion_limits['current'][1]))
            if int(str(self.motor.board_info['protocol_version'])[1:]) >= 8:
                self.set_guarded_contact_sensitivity(self.guarded_contact.default_level)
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
        self.status['in_guarded_event'] = self.guarded_contact.update_status()['in_guarded_event']

    def push_command(self,blocking=True):
        self._sync_safety_feedforward()
        return self.motor.push_command(blocking)

    def get_i_feedforward(self):
        """Feedforward current (A) sent with every motion command: the joint's own term plus the payload term."""
        return self.i_feedforward+self.i_feedforward_payload

    def _sync_safety_feedforward(self):
        """
        Keep the motor's safety-mode feedforward equal to the motion feedforward, so the current does not
        step when the motor enters or leaves safety mode. Checked on every push, so a change to
        i_feedforward or i_feedforward_payload (by method or by attribute) reaches the motor with the
        next command. The value in the motor's flash is only the fallback when this class is not running.
        """
        ff=self.get_i_feedforward()
        if abs(self.motor.gains['i_safety_feedforward']-ff)>1e-6:
            self.motor.gains['i_safety_feedforward']=ff
            self.motor.set_gains()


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

    def enable_float(self):
        """
        Let the joint go limp without leaving its control mode: stiffness drops to 0, so the motor only
        applies the feedforward current. The firmware fades the PID out over a few control cycles and makes
        its motion generator follow the joint, so the next motion command starts cleanly from where the joint is.
        Needs firmware protocol P9 for the trajectory modes handled here; otherwise this falls back to safety mode.
        """
        m = self.motor
        c = m._command
        keep = dict(stiffness=0.0, i_feedforward=self.get_i_feedforward(), a_des=c['a_des'],
                    coeff_sensitivity_pos=c['coeff_sensitivity_pos'], coeff_sensitivity_neg=c['coeff_sensitivity_neg'])
        p9 = m.hw_valid and int(str(m.board_info['protocol_version'])[1:]) >= 9
        if p9 and c['mode'] == Stepper.MODE_POS_TRAJ:
            m.set_command(mode=c['mode'], x_des=m.status['pos'], v_des=c['v_des'], **keep)  # Retarget to here
        elif p9 and c['mode'] == Stepper.MODE_POS_TRAJ_INCR:
            m.set_command(mode=c['mode'], x_des=0.0, v_des=c['v_des'], **keep)  # An increment of zero
        elif p9 and c['mode'] == Stepper.MODE_VEL_TRAJ:
            m.set_command(mode=c['mode'], v_des=0.0, **keep)
        else:
            m.enable_safety()

    # ###########  Guarded contact #############
    # See core/guarded_contact.py. The motor's own enable/disable_guarded_mode() reach the firmware (model_0) only.

    @property
    def contact_strength_pos(self):
        """The firmware (model_0) contact strength coefficient now in use, positive direction."""
        return self.guarded_contact.coeff_pos

    @contact_strength_pos.setter
    def contact_strength_pos(self, value):
        self.guarded_contact.coeff_pos = value

    @property
    def contact_strength_neg(self):
        """The firmware (model_0) contact strength coefficient now in use, negative direction."""
        return self.guarded_contact.coeff_neg

    @contact_strength_neg.setter
    def contact_strength_neg(self, value):
        self.guarded_contact.coeff_neg = value

    # DEPRECATED names, kept for existing code
    contact_sensitivity_pos = contact_strength_pos
    contact_sensitivity_neg = contact_strength_neg

    def disable_guarded_mode(self):
        """Turn guarded contact off, for every model. Same as disable_guarded_contact()."""
        self.guarded_contact.disable()

    def enable_guarded_mode(self):
        """Turn guarded contact back on, at the level it had."""
        self.guarded_contact.enable()

    def enable_guarded_contact(self, mode_name=None):
        """Turn on guarded contact at a strength level ('low_strength', ...). None means medium_strength."""
        return self.set_guarded_contact_sensitivity(mode_name)

    def disable_guarded_contact(self):
        """Turn off guarded contact, for every model."""
        return self.set_guarded_contact_sensitivity('off')

    def get_guarded_contact_modes(self):
        """The names set_guarded_contact_sensitivity() takes."""
        return self.guarded_contact.get_modes()

    def start_software_guarded_contact(self):
        """
        Load the joint's software guarded contact models (those after model_0 in guarded_contact.models) and start running them.
        Called by SentryGuardedContactModel when stretch_body_server starts. Returns True if any loaded.
        """
        if not self.guarded_contact.load_software_models():
            return False
        self.guarded_contact.set_software_running(True)
        return True

    def step_software_guarded_contact(self):
        """
        Called every control cycle by SentryGuardedContactModel. On a contact the joint responds as its
        guarded_contact.response params say (float, stop or yield, see core/contact_response.py) until it is given
        a new motion command.
        """
        gc, response = self.guarded_contact, self.contact_response
        if response.check_takeover():
            gc.clear_software_events()  # A new motion command: watch it
        if not gc.enabled and response.state != 'idle':
            response.reset()
        name = gc.step_software(self.motor, self.status['pos'], self.status['vel'])
        if name is not None:
            response.on_contact(gc.software[name].contact_info())
            self.logger.info(f"{self.name.capitalize()}: guarded contact ({name}) at {self.status['pos']:.3f} m, "
                             f"{gc.software[name].describe_contact()}. Response: {response.type}")
        response.step()
        self.status['in_guarded_event'] = gc.status['in_guarded_event']

    def set_contact_response(self, name):
        """What the joint does on a software guarded contact: 'float', 'stop' or 'yield'. Returns False for an unknown name."""
        return self.contact_response.set_type(name)

    def _contact_latch_allows(self, direction, what):
        """False, with a message, if a motion command in direction (+1/-1/0) drives into a guarded contact just made."""
        if self.contact_response.allow(direction):
            return True
        self.logger.info(f"{self.name.capitalize()}: {what} toward the guarded contact ignored, until such commands stop for "
                         f"{self.contact_response.p['latch_release_s']} s or the joint is stopped or reversed",
                         extra={'throttle_s': 1.0})
        return False

    def pause_software_guarded_contact(self):
        """Stop running the software models (eg while a routine moves the joint). model_0 returns to the set level."""
        self.guarded_contact.set_software_running(False)
        self.contact_response.reset()

    def resume_software_guarded_contact(self):
        self.guarded_contact.set_software_running(True)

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
        """
        Set the guarded contact strength level ('very_low_strength', 'low_strength', 'medium_strength', 'high_strength'), which also
        turns guarded contact on, or 'off' to turn it off. None means medium_strength. The level goes to every
        model the joint runs. The deprecated sensitivity names are still accepted.
        Returns False, changing nothing, for an unknown name.
        """
        if self.motor.hw_valid and int(str(self.motor.board_info['protocol_version'])[1:]) < 8:
            raise NotImplementedError('This method not supported for firmware on protocol {0}.'.format(self.motor.board_info['protocol_version']))
        return self.guarded_contact.set_sensitivity(mode_name)

    def set_velocity(self, v_m, a_m=None,stiffness=None, req_calibration=True,
                     contact_sensitivity_pos=None, contact_sensitivity_neg=None,
                contact_strength_pos=None, contact_strength_neg=None):
        """
        v_m: commanded joint velocity (m/s)
        a_m: acceleration for trapezoidal motion profile (m/s^2)
        stiffness: stiffness of motion. Range 0.0 (min) to 1.0 (max)
        req_calibration: Disallow motion prior to homing
        contact_strength_pos: guarded contact strength for this motion, positive direction (firmware model_0 coefficient,
                              0.0 stops on the least force, 1.0 needs the most). None: the joint's present level
        contact_strength_neg: as contact_strength_pos, negative direction
        contact_sensitivity_pos, contact_sensitivity_neg: DEPRECATED names for contact_strength_pos/neg (same values)
        """
        contact_strength_pos, contact_strength_neg = resolve_contact_strength(
            contact_strength_pos, contact_strength_neg, contact_sensitivity_pos, contact_sensitivity_neg, self.logger, f'{self.name}.set_velocity')

   
        if req_calibration:
            if not self.motor.status['pos_calibrated']:
                self.logger.warning('%s not calibrated'%self.name.capitalize())
                return

        if self.status['in_collision_stop']['pos'] and v_m > 0:
            self.logger.warning(
                'In collision. Motion disabled in direction %s for %s. Not executing set_velocity' % ('pos', self.name),
                extra={'throttle_s': 1.0}
            )
            return
        elif self.status['in_collision_stop']['neg'] and v_m < 0:
            self.logger.warning(
                'In collision. Motion disabled in direction %s for %s. Not executing set_velocity' % ('neg', self.name),
                extra={'throttle_s': 1.0}
            )
            return

        if not self._contact_latch_allows((v_m > 0) - (v_m < 0), 'set_velocity'):
            return
        if v_m == 0 and self.contact_response.absorbs_stop():
            return  # Teleop sends zero velocity while idle: leave the contact response (hold, or limp) running

        v_m=min(self.params['motion']['max']['vel_m'],v_m) if v_m>=0 else max(-1*self.params['motion']['max']['vel_m'],v_m)
        v_r = self.translate_m_to_motor_rad(v_m)

        if stiffness is not None:
            stiffness = max(0.0, min(1.0, stiffness))
        else:
            stiffness = self.stiffness

        if a_m is not None:
            a_r = self.translate_m_to_motor_rad(min(abs(a_m), self.params['motion']['max']['accel_m']))
        else:
            a_r = self.accel_r


        if contact_strength_pos is None:
            contact_strength_pos = self.contact_strength_pos

        if contact_strength_neg is None:
            contact_strength_neg = self.contact_strength_neg

        if self.params['set_safe_velocity']==1 and self.in_vel_brake_zone: # only when sentry is active
            self._step_vel_braking(v_des=v_m,
                                a_des=a_r,
                                stiffness=stiffness,
                                i_feedforward=self.get_i_feedforward(),
                                contact_strength_pos=contact_strength_pos,
                                contact_strength_neg=contact_strength_neg)
        else:
            if self.params['use_vel_traj']:
                ctrl_mode = Stepper.MODE_VEL_TRAJ
            else:
                ctrl_mode = Stepper.MODE_VEL_PID

            self.motor.set_command(mode=ctrl_mode,
                                v_des=v_r,
                                a_des=a_r,
                                stiffness=stiffness,
                                i_feedforward=self.get_i_feedforward(),
                                coeff_sensitivity_pos=contact_strength_pos,
                                coeff_sensitivity_neg=contact_strength_neg)
            self._prev_set_vel_ts = time.time()

    def _step_vel_braking(self, v_des, a_des, stiffness, i_feedforward, contact_strength_pos=None, contact_strength_neg=None):
        """
        In velocity mode while using set_velocity() command, when the joint is in a braking zone,
        the input velocities are tapered till the joint limits  to zero and smoothly braked at the limits to 
        avoid hitting the hardstops.
        """

        if self._prev_set_vel_ts is None:
            self._prev_set_vel_ts = time.time()

        if self.status['timestamp_pc']>self._prev_set_vel_ts: # Braking control syncs with the pull status's freaquency for accurate motion control
            # Honor joint limits in velocity mode
            lim_lower = self.get_soft_motion_limits()[0]
            lim_upper = self.get_soft_motion_limits()[1]
            
            v_curr = self.status['vel']
            x_curr = self.status['pos']

            to_min = abs(x_curr - lim_lower)
            to_max = abs(x_curr - lim_upper)

            c1 = to_min<to_max and v_des>0 # if v_des -ve
            c2 = to_min>to_max and v_des<0 # if v_des +ve
            opp_vel = c1 or c2

            t_brake = abs(v_curr /self.params['motion']['max']['accel_m'])  # How long to brake from current speed (s)
            d_brake = t_brake * abs(v_curr) / 2  # How far it will go before breaking (pos/neg)
            d_brake = d_brake+0.003 #Pad out by 0.003m to give a bit of safety margin
            
            v = 0
            if opp_vel:
                v = v_des # allow input velocity if direction is opposite to nearest limit
            elif (v_des > 0 and x_curr + d_brake >= lim_upper) or (v_des <=0 and x_curr - d_brake <= lim_lower) or min(to_min,to_max)<0.001:
                v = 0  # apply brakes if the braking distance is >= limits
            else:
                taper = min(to_max,to_min)/self.vel_brake_zone_thresh # normalized (0~1) distance to limits
                v = v_des*taper # apply tapered velocity inside braking zone
            
            # convert to motor rad
            v_m=min(self.params['motion']['max']['vel_m'],v) if v>=0 else max(-1*self.params['motion']['max']['vel_m'],v)
            v_r = self.translate_m_to_motor_rad(v_m)

            # self.logger.warning(f"Applied safety brakes near limits. reduced set_vel={v_m} m/s")

            if self.params['use_vel_traj']:
                ctrl_mode = Stepper.MODE_VEL_TRAJ
            else:
                ctrl_mode = Stepper.MODE_VEL_PID

            if contact_strength_pos is None:
                contact_strength_pos = self.contact_strength_pos
            if contact_strength_neg is None:
                contact_strength_neg = self.contact_strength_neg

            self.motor.set_command(mode=ctrl_mode,
                            v_des=v_r,
                            a_des=a_des,
                            stiffness=stiffness,
                            i_feedforward=i_feedforward,
                            coeff_sensitivity_pos=contact_strength_pos,
                            coeff_sensitivity_neg=contact_strength_neg)
            self._prev_set_vel_ts = time.time()

    def bound_value(self, value, lower_bound, upper_bound):
        if value < lower_bound:
            return lower_bound
        elif value > upper_bound:
            return upper_bound
        else:
            return value

    def is_sync_required(self,ts_last_motor_sync):
        return self.motor.is_sync_required(ts_last_motor_sync)

    def move_to(self,x_m,v_m=None, a_m=None, stiffness=None,
                req_calibration=True,contact_sensitivity_pos=None, contact_sensitivity_neg=None,
                contact_strength_pos=None, contact_strength_neg=None):
        """
        x_m: commanded absolute position (meters). x_m=0 is down. x_m=~1.1 is up
        v_m: velocity for trapezoidal motion profile (m/s)
        a_m: acceleration for trapezoidal motion profile (m/s^2)
        stiffness: stiffness of motion. Range 0.0 (min) to 1.0 (max)
        req_calibration: Disallow motion prior to homing
        contact_strength_pos: guarded contact strength for this motion, positive direction (firmware model_0 coefficient,
                              0.0 stops on the least force, 1.0 needs the most). None: the joint's present level
        contact_strength_neg: as contact_strength_pos, negative direction
        contact_sensitivity_pos, contact_sensitivity_neg: DEPRECATED names for contact_strength_pos/neg (same values)
        """
        contact_strength_pos, contact_strength_neg = resolve_contact_strength(
            contact_strength_pos, contact_strength_neg, contact_sensitivity_pos, contact_sensitivity_neg, self.logger, f'{self.name}.move_to')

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

        dx = x_m - self.status['pos']
        if not self._contact_latch_allows((dx > 0.0005) - (dx < -0.0005), 'move_to'):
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


        if contact_strength_pos is None:
            contact_strength_pos = self.contact_strength_pos
        if contact_strength_neg is None:
            contact_strength_neg = self.contact_strength_neg

        self.motor.set_command(mode = Stepper.MODE_POS_TRAJ,
                                x_des=self.translate_m_to_motor_rad(x_m),
                                v_des=v_r,
                                a_des=a_r,
                                stiffness=stiffness,
                                i_feedforward=self.get_i_feedforward(),
                                coeff_sensitivity_pos=contact_strength_pos,
                                coeff_sensitivity_neg=contact_strength_neg)



    def move_by(self,x_m,v_m=None, a_m=None, stiffness=None,  req_calibration=True,
                contact_sensitivity_pos=None, contact_sensitivity_neg=None,
                contact_strength_pos=None, contact_strength_neg=None):
        """
        x_m: commanded incremental motion (meters).
        v_m: velocity for trapezoidal motion profile (m/s)
        a_m: acceleration for trapezoidal motion profile (m/s^2)
        stiffness: stiffness of motion. Range 0.0 (min) to 1.0 (max)
        req_calibration: Disallow motion prior to homing
        contact_strength_pos: guarded contact strength for this motion, positive direction (firmware model_0 coefficient,
                              0.0 stops on the least force, 1.0 needs the most). None: the joint's present level
        contact_strength_neg: as contact_strength_pos, negative direction
        contact_sensitivity_pos, contact_sensitivity_neg: DEPRECATED names for contact_strength_pos/neg (same values)
        """
        contact_strength_pos, contact_strength_neg = resolve_contact_strength(
            contact_strength_pos, contact_strength_neg, contact_sensitivity_pos, contact_sensitivity_neg, self.logger, f'{self.name}.move_by')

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

        if not self._contact_latch_allows((x_m > 0) - (x_m < 0), 'move_by'):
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


        if contact_strength_pos is None:
            contact_strength_pos = self.contact_strength_pos
        if contact_strength_neg is None:
            contact_strength_neg = self.contact_strength_neg
        self.motor.set_command(mode = Stepper.MODE_POS_TRAJ_INCR,
                                x_des=self.translate_m_to_motor_rad(x_m),
                                v_des=v_r,
                                a_des=a_r,
                                stiffness=stiffness,
                                i_feedforward=self.get_i_feedforward(),
                                coeff_sensitivity_pos=contact_strength_pos,
                                coeff_sensitivity_neg=contact_strength_neg)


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
                self.motor.enable_safety()
                self.push_command()
                self.status['in_collision_stop'][dir] = True
                self.ts_collision_stop[dir] = time.time()
                self.collision_till_zero_vel_counter = 0

            # Reset if out of collision (at least 1s after collision)
            if self.status['in_collision_stop'][dir] and not in_collision[dir] and time.time() - self.ts_collision_stop[dir] > 1.0:
                self.status['in_collision_stop'][dir] = False


    def get_braking_distance(self,acc=None):
        """Compute distance to brake the joint from the current velocity"""
        v_curr = self.status['vel']
        if acc is None:
            acc=self.params['motion']['max']['accel_m']
        t_brake = abs(v_curr / acc)  # How long to brake from current speed (s)
        d_brake = t_brake * v_curr / 2  # How far it will go before breaking (pos/neg)
        return d_brake


    def step_sentry(self,robot_status):
        self.motor.step_sentry(robot_status)

        delta1, delta2 = self.get_dist_to_limits() # calculate dist to min,max limits
        self.dist_to_min_max = [delta1, delta2]

        if self.dist_to_min_max[0] < self.vel_brake_zone_thresh or self.dist_to_min_max[1] < self.vel_brake_zone_thresh:
            self.logger.debug(f"In Vel-Braking Zone.")
            self.in_vel_brake_zone = True
        else:
            self.in_vel_brake_zone = False

        self._update_safety_vel_brake_zone()

    def _update_safety_vel_brake_zone(self):
        """
        dynamically update the braking zone thresh based on it is propotional nature to the 
        current velocity and the inverse of distance left to reach the nearest hardstop.
        """
        delta1,delta2 = self.dist_to_min_max 
        distance_to_limit = min(delta1,delta2)
        brake_zone_factor = self.params['motion']['vel_brakezone_factor'] # Propotional value
        if distance_to_limit!=0:
            brake_zone_thresh = brake_zone_factor*abs(self.status['vel'])/distance_to_limit
            brake_zone_thresh =  self.bound_value(brake_zone_thresh,0,self.total_range/2)
            brake_zone_thresh = brake_zone_thresh + 0.05 # 0.05m is minimum brake zone thresh  
            self._set_vel_brake_thresh(brake_zone_thresh)

    def _set_vel_brake_thresh(self, thresh):
        self.vel_brake_zone_thresh = thresh

    def get_dist_to_limits(self,threshold=0.2):
        current_position = self.status['pos']
        min_position = self.get_soft_motion_limits()[0]
        max_position = self.get_soft_motion_limits()[1]
        delta1 = abs(current_position - min_position)
        delta2 =  abs(current_position - max_position)
        
        if delta2<threshold or delta1<threshold:
            return delta1, delta2
        else:
            return delta1, delta2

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
                     contact_strength_pos=self.params['homing']['contact_sensitivity'],
                     contact_strength_neg=self.params['homing']['contact_sensitivity'], req_calibration=False)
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
                     contact_strength_pos=self.params['homing']['contact_sensitivity'],
                     contact_strength_neg=self.params['homing']['contact_sensitivity'], req_calibration=False)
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
    in_guarded_event: bool  # A contact from any guarded contact model (motor.in_guarded_event is the firmware's alone)
    guarded_contact: dict  # See core/guarded_contact.GuardedContact.update_status
    contact_response: dict  # See core/contact_response.ContactResponse.status
    braking_distance: float 