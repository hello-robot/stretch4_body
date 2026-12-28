#!/usr/bin/env python3
import importlib
import threading
import signal
import os
import sys
import traceback
from serial import SerialException
import time
from stretch4_body.robot.robot_core import RobotCore
from stretch4_body.utils.stow_utils import describe_unstowed_joints
from stretch4_body.core.guarded_contact_names import resolve_guarded_contact_name
import stretch4_body.core.hello_utils as hello_utils

class Robot(RobotCore):
    """
    Direct API to the Stretch Robot, similar to the original Stretch Body robot.py
    Designed to be compatible with existing scripts (eg, REx, etc)
    It requires the RobotServer to be paused or not running.
    """

    def __init__(self):
        RobotCore.__init__(self,)

        #Handl end_of_arm in Robot instead of RobotCore, as RobotServer will handle it differently
        if 'end_of_arm' in self.params['subsystems']:
            self.eoa_name = self.params['tool']
            module_name = self.robot_params[self.eoa_name]['py_module_name']
            class_name = self.robot_params[self.eoa_name]['py_class_name']

            from stretch4_body.core.robot_params import RobotParams
            mod = RobotParams.import_user_tool_module(self.eoa_name, module_name, is_server=True)
            self.subsystems['end_of_arm'] = getattr(mod, class_name)(self.eoa_name)
            self.end_of_arm = self.subsystems['end_of_arm']
            self.status['end_of_arm'] = self.subsystems['end_of_arm'].status
            self.status_aux['end_of_arm'] = self.subsystems['end_of_arm'].status_aux
            if 'lift' in self.params['subsystems']:
                self.lift.set_i_feedforward_payload(self.robot_params[self.eoa_name]['i_feedforward_payload'])


        self.dirty_push_command = False
        self.lock = threading.RLock()  # Prevent status thread from triggering motor sync prematurely
        self.body_thread = None
        self.end_of_arm_thread = None
        self.sys_thread = None
        self.event_loop_thread = None


        self.GLOBAL_EXCEPTIONS_LIST = []
        threading.excepthook = self.custom_excepthook

    def startup(self):
        if RobotCore.startup(self):
            # Register the signal handlers
            signal.signal(signal.SIGTERM, hello_utils.thread_service_shutdown)
            signal.signal(signal.SIGINT, hello_utils.thread_service_shutdown)

            self.body_thread = BodyStatusThread(self, target_rate_hz=self.params['direct']['BodyStatusThread_Hz'])
            self.end_of_arm_thread = EndOfArmStatusThread(self,
                                                          target_rate_hz=self.params['direct']['EOAStatusThread_Hz'])
            self.sys_thread = SystemMonitorThread(self,
                                                  target_rate_hz=self.params['direct']['SystemMonitorThread_Hz'])

            if self.params['direct']['start_body_thread']:
                self.body_thread.daemon = True
                self.body_thread.start()
                ts = time.time()
                while not self.body_thread.first_status and time.time() - ts < 3.0:
                    time.sleep(0.01)

            if self.params['direct']['start_eoa_thread']:
                self.end_of_arm_thread.daemon = True
                self.end_of_arm_thread.start()

            if self.params['direct']['start_sys_mon_thread']:
                self.sys_thread.daemon = True
                self.sys_thread.start()

            return True
        return False

    def custom_excepthook(self, args):
        thread_name = args.thread.name
        Exec = {}
        Exec[thread_name] = {
            'thread': args.thread,
            'exception': {
                'type': args.exc_type,
                'value': args.exc_value,
                'traceback': args.exc_traceback
            }
        }

        # Filter RuntimeError
        if Exec[thread_name]['exception']['type'] == RuntimeError:
            pass
        else:
            # print(f"Caught Exception in Thread: {thread_name}")
            # traceback.print_exception(args.exc_value)
            self.logger.error(f"Caught Exception in Thread: {thread_name}")
            self.logger.error(traceback.format_exception(args.exc_value))

        self.GLOBAL_EXCEPTIONS_LIST.append(Exec[thread_name])

    def get_stow_pos(self, joint):
        """
        Return the stow position of a joint.
        Allow the end_of_arm to override the defaults in order to accomodate stowing different tools
        """
        if self.get_subsystem('end_of_arm') is not None:
            if 'stow' in self.end_of_arm.params:
                if joint in self.end_of_arm.params['stow']:
                    return self.end_of_arm.params['stow'][joint]
        if self.get_subsystem(joint) is not None:
            return self.params['stow'][joint]

        return 0

    def wait_command(self, timeout=15.0, use_motion_generator=True):
        """Pause program execution until all motion complete.

        Queuing up motion and pushing it to the hardware with
        push_command() is designed to be asynchronous, enabling
        reactive control of the robot. However, you might want
        sychronous control, where each command's motion is completed
        entirely before the program moves on to the next command.
        This is where you would use wait_command()

        Parameters
        ----------
        timeout : float
            How long to wait for motion to complete. Must be > 0.1 sec.

        Returns
        -------
        bool
            True if motion completed, False if timed out before motion completed
        """
        time.sleep(0.1)
        timeout = max(0.0, timeout - 0.1)
        done = []
        def check_wait(wait_method):
            done.append(wait_method(timeout, use_motion_generator))
        start = time.time()
        threads = []
        threads.append(threading.Thread(target=check_wait, args=(self.arm.wait_while_is_moving,)))
        threads.append(threading.Thread(target=check_wait, args=(self.base.wait_while_is_moving,)))
        threads.append(threading.Thread(target=check_wait, args=(self.lift.wait_while_is_moving,)))
        [thread.start() for thread in threads]
        [thread.join() for thread in threads]
        return all(done)


    def stow(self):
        """
        Cause the robot to move to its stow position
        The wrist is homed first, as stowing from an arbitrary wrist orientation can hit the robot.
        Self-collision avoidance is not available here, it only runs in the RobotServer.
        Blocking.
        Returns True if the robot ends up stowed.
        """


        tool = self.params['tool']
        cfg = self.robot_params[tool]['stow']
        self.logger.info(f'Stowing robot for tool {tool}')

        self.pull_status()
        if self.is_stowed():
            self.logger.info('Robot is already stowed, nothing to do')
            return True
        pos_lift = cfg['lift']

        for joint in ('lift', 'arm'):
            if self.get_subsystem(joint) is not None and not self.get_subsystem(joint).is_homed():
                self.logger.warning(f'Not able to stow. The {joint} is not homed')
                return False

        lift_stowed = False
        if self.get_subsystem('lift') is not None:
            self.logger.info('--------- Pre-Stowing Lift ----')
            # Enough to clear the tool from hitting the base. If already higher, hold the lift there while the wrist moves
            pos_prestow = max(cfg.get('lift_prestow', 0.35), self.lift.status['pos'])
            self.lift.move_to(pos_prestow)
            self.push_command()
            time.sleep(0.25)
            ts = time.time()
            while not self.lift.motor.status['near_pos_setpoint'] and time.time() - ts < 10.0:
                time.sleep(0.1)
            self.pull_status()
            if self.lift.status['pos'] < pos_prestow - 0.02:
                self.logger.warning(f'Lift failed to reach {pos_prestow:.3f} when stowing, at {self.lift.status["pos"]:.3f}. Aborting.')
                return False

        if self.is_wrist_stowed():
            self.logger.info('Wrist is already stowed, not homing it')
        elif self.get_subsystem('end_of_arm') is not None:
            self.logger.info('--------- Homing Wrist ----')
            if not self.end_of_arm.home(skip_homed_tool=True):
                self.logger.warning('Wrist failed to home when stowing, aborting.')
                return False

        if self.get_subsystem('arm') is not None:
            # Bring in arm before bring down
            self.logger.info('--------- Stowing Arm ----')
            self.arm.move_to(self.get_stow_pos('arm'))
            self.push_command()
            time.sleep(0.25)
            ts = time.time()
            while not self.arm.motor.status['near_pos_setpoint'] and time.time() - ts < 6.0:
                time.sleep(0.1)

        if self.get_subsystem('end_of_arm') is not None:
            self.end_of_arm.stow()
            time.sleep(0.25)

        if self.get_subsystem('lift') is not None:
            # Now bring lift down
            if not lift_stowed:
                self.logger.info('--------- Stowing Lift ----')
                self.lift.move_to(pos_lift)
                self.push_command()
                time.sleep(0.5)
                ts = time.time()
                while not self.lift.motor.status['near_pos_setpoint'] and time.time() - ts < 12.0:
                    time.sleep(0.1)

        self.pull_status()
        stowed = self.is_stowed()
        if not stowed:
            self.logger.warning(f'Stow finished but the robot is not at its stow positions: {describe_unstowed_joints(self)}')
        return stowed


    def home(self):
        """
        Cause the robot to home its joints by moving to hardstops
        Blocking.
        Stops at the first joint that fails to home, as the server's RoutineRobotHome does.
        Returns True only if every joint homed successfully.
        """
        success = True
        if success and self.get_subsystem('lift') is not None:
            self.logger.info('--------- Homing Lift ----')
            success = bool(self.lift.home())

        # Home the arm
        if success and self.get_subsystem('arm') is not None:
            self.logger.info('--------- Homing Arm ----')
            success = bool(self.arm.home())

        if success and self.get_subsystem('end_of_arm') is not None:
            self.logger.info('--------- Homing EndOfArm ----')
            success = bool(self.end_of_arm.home())

        # Beep only if homing worked
        if success and self.get_subsystem('power_periph') is not None:
            self.power_periph.trigger_beep()
            self.push_command()

        if success:
            self.logger.info('Robot homing successful')
        else:
            self.logger.error('Robot homing failed')
        return success


    def stop(self):
        """
        To be called once before exiting a program
        Cleanly stops down motion and communication
        """
        if self.body_thread:
            if self.body_thread.running:
                self.body_thread.shutdown_flag.set()
                self.body_thread.join(1)
        if self.end_of_arm_thread:
            if self.end_of_arm_thread.running:
                self.end_of_arm_thread.shutdown_flag.set()
                self.end_of_arm_thread.join(1)
        if self.sys_thread:
            if self.sys_thread.running:
                self.sys_thread.shutdown_flag.set()
                self.sys_thread.join(1)


        RobotCore.stop(self)

    # ################ Helpers #################################

    def _pull_status_end_of_arm(self):
        try:
            if self.get_subsystem('end_of_arm') is not None:
                self.subsystems['end_of_arm'].pull_status()
        except SerialException:
            self.logger.warning('Serial Exception on Robot._pull_status_end_of_arm')



    def _pull_status_body(self):
        if self.get_subsystem('omnibase') is not None:
            self.subsystems['omnibase'].pull_status()
        if self.get_subsystem('power_periph') is not None:
            self.subsystems['power_periph'].pull_status()
        if self.get_subsystem('arm') is not None:
            self.subsystems['arm'].pull_status()
        if self.get_subsystem('lift') is not None:
            self.subsystems['lift'].pull_status()



    def _step_sentry(self):
        if self.get_subsystem('omnibase') is not None:
            self.subsystems['omnibase'].step_sentry(self.status)
        if self.get_subsystem('arm') is not None:
            self.subsystems['arm'].step_sentry(self.status)
        if self.get_subsystem('lift') is not None:
            self.subsystems['lift'].step_sentry(self.status)
        if self.get_subsystem('end_of_arm') is not None:
            self.subsystems['end_of_arm'].step_sentry(self.status)

    def set_guarded_contact_sensitivity(self, mode_name=None):
        """
        Set the guarded contact sensitivity: 'off', 'low_strength', 'medium_strength' or 'high_strength'.
        None resets to medium_strength. The old names are deprecated but still accepted, see guarded_contact_names.py.
        """
        mode_name = resolve_guarded_contact_name(mode_name, self.logger)
        if mode_name not in self.params['guarded_contact']:
            self.logger.error(f"set_guarded_contact_sensitivity: Invalid mode name: {mode_name}")
            return
        for s in self.subsystems:
            if hasattr(self.subsystems[s], 'set_guarded_contact_sensitivity') and s in self.params['guarded_contact'][mode_name]:
                self.subsystems[s].set_guarded_contact_sensitivity(self.params['guarded_contact'][mode_name][s])

class EndOfArmStatusThread(threading.Thread):
    """
    This thread polls the status data of the Feetech devices
    at 15Hz
    """

    def __init__(self, robot, target_rate_hz=15.0):
        threading.Thread.__init__(self, name=self.__class__.__name__)
        self.robot = robot
        self.robot_update_rate_hz = target_rate_hz
        self.stats = hello_utils.LoopStats(loop_name='EndOfArmStatusThread', target_loop_rate=self.robot_update_rate_hz)
        self.shutdown_flag = threading.Event()
        self.running = False

    def step(self):
        self.stats.mark_loop_start()
        self.robot._pull_status_end_of_arm()
        self.stats.mark_loop_end()

    def run(self):
        self.running = True
        while not self.shutdown_flag.is_set():
            self.stats.wait_until_ready_to_run()
            if not self.shutdown_flag.is_set():
                self.step()
        self.robot.logger.debug('Shutting down EndOfArmStatusThread')


class BodyStatusThread(threading.Thread):
    """
    This thread runs at 25Hz.
    It updates the status data of the Devices.
    It also steps the Sentry, Monitor functions
    """

    def __init__(self, robot, target_rate_hz=25.0):
        threading.Thread.__init__(self, name=self.__class__.__name__)
        self.robot = robot
        self.robot_update_rate_hz = target_rate_hz
        self.shutdown_flag = threading.Event()
        self.stats = hello_utils.LoopStats(loop_name='BodyStatusThread', target_loop_rate=self.robot_update_rate_hz)
        self.titr = 0
        self.first_status = False
        self.running = False

    def step(self):
        self.stats.mark_loop_start()
        self.robot._pull_status_body()
        self.stats.mark_loop_end()

    def run(self):
        self.running = True
        while not self.shutdown_flag.is_set():
            self.stats.wait_until_ready_to_run()
            if not self.shutdown_flag.is_set():
                self.step()
            self.first_status = True
        self.stop()
        self.robot.logger.debug('Shutting down BodyStatusThread')

    def stop(self):
        pass


class SystemMonitorThread(threading.Thread):
    """
    This thread runs at 25Hz.
    It updates the status data of the Devices.
    It also steps the Sentry, Monitor functions
    """

    def __init__(self, robot, target_rate_hz=25.0):
        threading.Thread.__init__(self, name=self.__class__.__name__)
        self.robot = robot
        self.robot_update_rate_hz = target_rate_hz
        self.monitor_downrate_int = int(robot.params['direct'][
                                            'SystemMonitorThread_monitor_downrate_int'])  # Step the monitor at every Nth iteration
        self.trace_downrate_int = int(
            robot.params['direct']['SystemMonitorThread_trace_downrate_int'])  # Step the trace at every Nth iteration
        self.sentry_downrate_int = int(
            robot.params['direct']['SystemMonitorThread_sentry_downrate_int'])  # Step the sentry at every Nth iteration

        self.shutdown_flag = threading.Event()
        self.stats = hello_utils.LoopStats(loop_name='SystemMonitorThread', target_loop_rate=self.robot_update_rate_hz)
        self.titr = 0
        self.running = False

    def step(self):
        self.titr = self.titr + 1
        self.stats.mark_loop_start()
        if self.robot.params['direct']['use_monitor']:
            if (self.titr % self.monitor_downrate_int) == 0:
                self.robot.monitor.step()
        if self.robot.params['direct']['use_trace']:
            if (self.titr % self.trace_downrate_int) == 0:
                self.robot.trace.step()
        if self.robot.params['direct']['use_sentries']:
            if (self.titr % self.sentry_downrate_int) == 0:
                self.robot._step_sentry()

        self.stats.mark_loop_end()

    def run(self):
        self.running = True
        while not self.shutdown_flag.is_set():
            self.stats.wait_until_ready_to_run()
            if not self.shutdown_flag.is_set():
                self.step()
        self.robot.logger.debug('Shutting down SystemMonitorThread')


if __name__ == '__main__':
    r = Robot()
    if r.startup():
        r.power_periph.trigger_beep()
        r.push_command()
        for i in range(100):
            r.pull_status()
            print('Voltage CPU',r.status['power_periph']['voltage_cpu'])
            time.sleep(.01)
        r.stop()

