#!/usr/bin/env python3

import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import click
import stretch4_body.core.gamepad_controller as gc
from stretch4_body.core import gamepad_joints
from stretch4_body.core.device import Device
from stretch4_body.core.feetech.feetech_SM_hello import FeetechCommError
from stretch4_body.core.flying_gripper import FlyingGripper, FlyingGripperCommands
from stretch4_body.core.gamepad_control_mappings import ControlMapping
from stretch4_body.core.gamepad_enums import *
from stretch4_body.core.hello_utils import *
from stretch4_body.core.robot_params import RobotParams
from stretch4_body.robot.robot import Robot
from stretch4_body.robot.robot_client import RobotClient
from stretch4_body.subsystem.end_of_arm.end_of_arm import GripperHandedness, get_handedness_lift_min, should_invert_pitch
from stretch4_body.utils.file_access_utils import (
    acquire_lock_if_available,
    setup_shared_directory,
)
from stretch4_body.utils.stretch_pose_models import RobotJoints

# Header constants
STEP_SLEEP = 1/15
CALIBRATION_MSG_INTERVAL = 100
TRIGGER_THRESHOLD = 0.9

# Button Hold Durations
TOP_BUTTON_HOLD_TIME_S = 2
START_BUTTON_HOLD_TIME_S = 3
SELECT_BUTTON_SHUTDOWN_TIME_S = 10
SELECT_BUTTON_MAPPING_TIME_S = 2
FN_BUTTON_DETECT_SPAN_S = 0.5

# Sound Delays
BEEP_DELAY_S = 0.5
SOUND_DELAY_MEDIUM_S = 1.0
SOUND_DELAY_LONG_S = 1.7

"""
The GamePadTeleop runs the Stretch's main gamepad controller that ships with
the robot. The GamePadController is used to listen to the gamepad's inputs
(button presses,analog stick, trigger) and convert them into robot motions
using the gamepad_joints library's motion command classes.

The gamepad controller key mappings can be customized by modifying `gamepad_control_mappings.py` to add or edit mappings.

Additionally this class provides other robot function through the gamepad to be
customized such as manage_shutdown(), manage_fn_button() and setting precision_mode.x`
"""



class GamePadTeleop(Device):
    def __init__(self, robot = None, lock=None, use_server=False,cb_loop=None):
        """
        Main controller for Stretch's gamepad that ships with the robot.

        Args:
            robot (robot.Robot, optional): A robot instance. If None, one will be created.
            lock (_thread.lock, optional): Pass on lock object to be used while calling robot instance methods.
            use_server (bool, optional): If True, use RobotClient instead of Robot.
            cb_loop (function, optional): A callback function to be called in the main loop.
        """
        Device.__init__(self, 'stretch_gamepad')

        self.motion_profile = MotionProfile.MEDIUM
        self.control_mapping = ControlMapping.JOINT_SPACE
        self.contact_sensitivity_profile = GuardedContactSensitivity.medium_strength

        self.gamepad_controller = gc.GamePadController()
        self.precision_mode = 0.0
        self.use_arm_lift_mode = False
        self.robot = robot
        self.use_server=use_server
        self.cb_loop=cb_loop
        if self.robot is None:
            if use_server:
                import stretch4_body.robot.robot_client as rc
                self.robot = rc.RobotClient(client_id='gamepad_teleop')
            else:
                import stretch4_body.robot.robot as rb
                self.robot = rb.Robot()
        self.controller_state = self.gamepad_controller.get_state()

        self.end_of_arm_tool =RobotParams().get_params()[1]['robot']['tool']

        self.sleep = STEP_SLEEP
        self.print_mode = False
        self._i = 0

        self.fn_button_command = self.params['function_cmd'] # command to execute on pressing X(left button) for N seconds
        self.fn_button_detect_span = self.params['press_time_span'] #s

        self._last_fn_btn_press = None
        self.start_button_counter = gc.ButtonPressCounter("start_button_pressed")
        self._start_press_runstopped = None # Runstop state when Start was pressed, None once it changes during the press
        self.top_button_counter = gc.ButtonPressCounter("top_button_pressed")
        self.bottom_button_counter = gc.ButtonPressCounter("bottom_button_pressed")
        self.right_button_counter = gc.ButtonPressCounter("right_button_pressed")
        self.select_button_counter = gc.ButtonPressCounter("select_button_pressed")
        self.is_gamepad_active = False
        self.gripper = None

        # Let A and B do nothing unless the tool's metadata resolves with actuated joints
        gripper_model = RobotJoints.gripper.gripper_model
        self.gripper_name = gripper_model.tool_name if gripper_model and gripper_model.actuated_joints else None
        if self.gripper_name is None:
            print(f"No actuated gripper for tool {RobotJoints.gripper.gripper_name}")
        self.use_devices={'arm':'arm' in self.robot.subsystems,
                          'eoa':'end_of_arm' in self.robot.subsystems,
                          'lift':'lift' in self.robot.subsystems,
                          'base':'omnibase' in self.robot.subsystems,
                          'gripper':'end_of_arm' in self.robot.subsystems and self.gripper_name is not None }



        self.effort_trackers = {
            'lift': gc.JointEffortTracker('lift', pos_thresholds=[34.0, 45.0], neg_thresholds= [25.0, 35.0]),
            'arm': gc.JointEffortTracker('arm', pos_thresholds=[10.0, 20.0], neg_thresholds=[10.0, 20.0]),
            'wrist_yaw_joint': gc.JointEffortTracker('eoa', pos_thresholds=[3.0, 10.0], neg_thresholds=[3.0, 10.0], joint_name='wrist_yaw'),
            'wrist_pitch_joint': gc.JointEffortTracker('eoa', pos_thresholds=[3.0, 10.0], neg_thresholds=[3.0, 10.0], joint_name='wrist_pitch'),
            'wrist_roll_joint': gc.JointEffortTracker('eoa', pos_thresholds=[3.0, 10.0], neg_thresholds=[3.0, 10.0], joint_name='wrist_roll'),
            self.gripper_name: gc.JointEffortTracker('eoa', pos_thresholds=[5.0, 20.0], neg_thresholds=[5.0, 20.0], joint_name=self.gripper_name),
        }


        print(f"Key mapped to End-Of-Arm Tool: {self.end_of_arm_tool}")
        self.lock = lock or threading.Lock()

        self.skip_x_button = False
        self.left_stick_button_fn = None
        self.right_stick_button_fn = None
        self.currently_stowing = False
        self._handedness_change_target = None # Set while change_gripper_handedness() is moving the wrist
        self._input_pitch_inverted = None # Pitch inversion used for input, held fixed while the user is rolling the wrist

        self.flying_gripper = FlyingGripper(self.robot)
        self._server_tool = None # The tool the server ran when first seen. See _restart_on_tool_change()
        self._logged_tool_message = None

        self.contact_sensitivity_profile.apply(self.robot)

        self.set_joint_command()

    @property
    def gripper_handedness(self):
        """
        Handedness derived from the wrist joint configuration (end_of_arm status['tool_right_handed']).
        Falls back to RIGHT when there is no wrist or it is not homed.
        """
        if not self.use_devices['eoa']:
            return GripperHandedness.RIGHT
        return GripperHandedness.from_status(self.robot.end_of_arm.status) or GripperHandedness.RIGHT

    @property
    def invert_pitch(self):
        """
        Whether pitch input is inverted. Follows the wrist roll (see should_invert_pitch), except while the user
        is holding a roll command, where it stays fixed so that crossing the inversion boundary does not
        flip the roll direction mid-motion. The new inversion takes effect once the roll input is released.
        """
        return self._input_pitch_inverted if self._input_pitch_inverted is not None else self._wrist_pitch_inverted()

    def _wrist_pitch_inverted(self):
        """Pitch inversion derived from the wrist roll. False when there is no wrist or roll is not calibrated."""
        if not self.use_devices['eoa']:
            return False
        roll = self.robot.end_of_arm.status.get('wrist_roll')
        if not roll or not roll.get('pos_calibrated', False):
            return False
        return should_invert_pitch(roll['pos'])

    def _is_roll_input_held(self):
        """Roll is commanded with Right Trigger held plus a shoulder button, in every control mapping"""
        state = self.controller_state
        return state.get('right_trigger_pulled', 0.0) > TRIGGER_THRESHOLD and \
            (state.get('left_shoulder_button_pressed') or state.get('right_shoulder_button_pressed'))

    def _update_input_pitch_inversion(self):
        """Track the wrist's pitch inversion, unless the user is mid-roll, in which case keep the inversion from when the roll began"""
        if self._input_pitch_inverted is None or not self._is_roll_input_held():
            self._input_pitch_inverted = self._wrist_pitch_inverted()

    def set_joint_command(self):
        self.base_command = gamepad_joints.CommandBase(motion_profile=self.motion_profile.get_name(), motion_profile_angular=self.motion_profile.get_one_lower_speed().get_name())
        self.lift_command = gamepad_joints.CommandLift(motion_profile=self.motion_profile.get_name() )
        if self.use_devices['arm']:
            self.arm_command = gamepad_joints.CommandArm(motion_profile=self.motion_profile.get_name() )
        if self.use_devices['eoa']:
            self.wrist_yaw_command = gamepad_joints.CommandWristYaw(motion_profile=self.motion_profile.get_name() )
            self.wrist_pitch_command = gamepad_joints.CommandWristPitch(motion_profile=self.motion_profile.get_name() )
            self.wrist_roll_command = gamepad_joints.CommandWristRoll(motion_profile=self.motion_profile.get_name() )
        if self.use_devices['gripper']:
            self.gripper = gamepad_joints.CommandToolPosition(name=self.gripper_name, motion_profile=self.motion_profile.get_name())
        if self.use_devices['arm'] and self.use_devices['eoa']:
            # The same commands as JOINT_SPACE mode, so that the speed profile and precision mode apply to both
            self.flying_gripper.commands = FlyingGripperCommands(
                base=self.base_command,
                lift=self.lift_command,
                arm=self.arm_command,
                wrist_yaw=self.wrist_yaw_command,
                wrist_pitch=self.wrist_pitch_command,
                wrist_roll=self.wrist_roll_command,
            )


    def cycle_motion_profile(self):
        self.motion_profile = self.motion_profile.cycle(is_forward=True)

        print(f'Switched to {self.motion_profile.name} motion_profile.')

        self.motion_profile.play_sound_file()
        duration = 150 * self.motion_profile.value
        self.gamepad_controller.vibrate(duration_ms=duration, strong_magnitude=1.0, weak_magnitude=1.0)
        self.set_joint_command()

    def cycle_mapping(self):
        self.control_mapping = self.control_mapping.cycle(is_forward=True)

        print(f'Switched to {self.control_mapping.name} gamepad mapping.')

        self.control_mapping.play_sound_file()
        if self.control_mapping == ControlMapping.FLYING_GRIPPER_IK:
            self.gamepad_controller.vibrate_sequence(sequence_ms=[150, 100, 150], strong_magnitude=1.0, weak_magnitude=1.0, tag="mapping_fg", cooldown=0.0)
        else:
            self.gamepad_controller.vibrate(duration_ms=300, strong_magnitude=1.0, weak_magnitude=1.0)

    def cycle_contact_sensitivity_profile(self):

        self.contact_sensitivity_profile = self.contact_sensitivity_profile.cycle(is_forward=True)

        print(f'Switched to {self.contact_sensitivity_profile.name} contact_sensitivity_profile.')

        self.contact_sensitivity_profile.play_sound_file()
        duration = 150 * self.contact_sensitivity_profile.value
        self.gamepad_controller.vibrate(duration_ms=duration, strong_magnitude=1.0, weak_magnitude=1.0)
        self.contact_sensitivity_profile.apply(self.robot)

    def _handle_vibration(self, actuated_joints):
        """
        Handle vibration feedback for the gamepad controller.

        Parameters
        ----------
        actuated_joints : Dict[str, JointState]
            Dictionary of actuated joints and their commands.
        """
        for joint_id, tracker in self.effort_trackers.items():
            is_actuated = joint_id in actuated_joints
            tracker.step(self.robot, is_actuated, actuated_joints.get(joint_id, 0))

            if not is_actuated: continue

            def trigger_vibrate(effort, j_id=joint_id, t=tracker):
                strong_mag = 1.0
                weak_mag = 1.0
                try:
                    thresholds = t.pos_thresholds if t.last_direction >= 0 else t.neg_thresholds
                    min_e, max_e = thresholds
                    abs_effort = abs(effort)
                    if max_e > min_e:
                        fraction = min(1.0, max(0.0, (abs_effort - min_e) / (max_e - min_e)))
                        strong_mag = 0.2 + 0.8 * fraction
                        weak_mag = strong_mag
                except Exception:
                    pass

                self.gamepad_controller.vibrate_sequence(
                    sequence_ms=[100, 50, 100],
                    strong_magnitude=strong_mag,
                    weak_magnitude=weak_mag,
                    tag=f"effort_{j_id}",
                    cooldown=0.1
                )
            tracker.trigger_on_hold(0.25, trigger_vibrate)

    def do_motion(self, state = None, robot = None):
        """
        This method should called in the control loop (mainloop())

        Parameters
        ----------
        state : Dict
            Override the gamepad controller state providing custom state, Checkout method GamePadController.get_state()
        robot : robot.Robot
            Valid robot instance

        Returns
        -------
        Whether the robot was commanded to do some motion
        """
        if not robot:
            robot = self.robot
        self._i = self._i + 1
        self._update_state(state)
        self._update_modes()
        with self.lock:
            if self.currently_stowing: # No control during stowing
                return False
            tool_message = self._tool_message(robot)
            if tool_message and tool_message != self._logged_tool_message:
                self.logger.warning(tool_message)
            self._logged_tool_message = tool_message
            if not robot.is_homed():
                qprint(tool_message or 'press the start button to calibrate the robot')

                # Vibrate if trying to move unhomed
                if self.controller_state:
                    state = self.controller_state
                    is_movement_attempt = (
                        abs(state['left_stick_x']) > 0.1 or
                        abs(state['left_stick_y']) > 0.1 or
                        abs(state['right_stick_x']) > 0.1 or
                        abs(state['right_stick_y']) > 0.1 or
                        state['left_shoulder_button_pressed'] or
                        state['right_shoulder_button_pressed'] or
                        state['bottom_button_pressed'] or
                        state['right_button_pressed'] or
                        state['left_pad_pressed'] or
                        state['right_pad_pressed'] or
                        state['top_pad_pressed'] or
                        state['bottom_pad_pressed']
                    )
                    if is_movement_attempt:
                        play_sound(get_sounds_dir()+('/missing_tool.wav' if tool_message else '/homing_required.wav'))
                        self.gamepad_controller.vibrate(duration_ms=400, strong_magnitude=1.0, weak_magnitude=1.0)

            if self.controller_state is None: # No control if gamepad not being controlled
                return False

            self.manage_start_button(robot)
            self._update_input_pitch_inversion()

            if robot.is_homed():
                if self.robot.is_runstopped():
                    if not self.controller_state['start_button_pressed']: # Holding Start clears the runstop, so don't warn
                        play_sound(get_sounds_dir()+f'/is_runstopped.wav')
                        # If the robot is runstopped, vibrate
                        self.gamepad_controller.vibrate(duration_ms=100, strong_magnitude=1.0, weak_magnitude=1.0)
                        self.logger.error("Robot is runstopped, cannot move.")
                    return False

                # Regular control
                if self.gamepad_controller.is_gamepad_active or state:
                    self.manage_fn_button(robot, self.controller_state['left_button_pressed'])

                    self.precision_mode = self.controller_state['left_trigger_pulled']
                    self.use_arm_lift_mode = self.controller_state['right_trigger_pulled'] > TRIGGER_THRESHOLD

                    actuated_joints = self.control_mapping.do_motion(robot, self)

                    if actuated_joints:
                        try:
                            collisions = robot.status['safety_layer']['sentry_manager']['sentry_self_collision']['collisions']
                            if collisions:
                                self.gamepad_controller.vibrate_sequence(sequence_ms=[150, 100, 200], strong_magnitude=1.0, weak_magnitude=1.0, tag="collision", cooldown=1.0)
                        except Exception:
                            pass

                        # if self.precision_mode:
                        #     self._handle_vibration(actuated_joints)

                    self.manage_settings_buttons(robot)

                    self.manage_left_stick_fn_button(self.controller_state['left_stick_button_pressed'])
                    self.manage_right_stick_fn_button(self.controller_state['right_stick_button_pressed'])
                else:
                    self._safety_stop(robot)
        return True

    def _update_state(self, state = None):
        with self.lock:
            self.controller_state = state if state else self.gamepad_controller.get_state()

    def startup(self, robot = None, ignore_singleton_check:bool=False):
        """Start the gamepad controller thread and robot thread if required.

        Args:
            robot (robot.Robot, optional): Valid robot instance if required.
        """
        if self.robot:
            robot = self.robot
        self.gamepad_controller.startup(ignore_singleton_check=ignore_singleton_check)
        if self.robot:
            if isinstance(self.robot, RobotClient):
                # The server may not be up yet, so wait for it instead of exiting
                print("Connecting to Stretch Body Server...")
                started = self.robot.startup(block_timeout_s=0)
                if started:
                    print("Connected to Stretch Body Server.")
            else:
                started = self.robot.startup()
            if started:
                pass #self.do_double_beep()
            else:
                print('Exiting...')
                sys.exit(0)
        else:
            self.do_double_beep(robot)


    def do_single_beep(self, robot=None):
        if self.robot:
            robot = self.robot
        robot.power_periph.trigger_beep()
        robot.push_command()

    def do_double_beep(self, robot = None):
        if self.robot:
            robot = self.robot
        robot.power_periph.trigger_beep()
        robot.push_command()
        time.sleep(0.5)
        robot.power_periph.trigger_beep()
        robot.push_command()
        time.sleep(0.5)


    def do_four_beep(self, robot = None):
        if self.robot:
            robot = self.robot
        robot.power_periph.trigger_beep()
        robot.push_command()
        time.sleep(0.5)
        robot.power_periph.trigger_beep()
        robot.push_command()
        time.sleep(0.5)
        robot.power_periph.trigger_beep()
        robot.push_command()
        time.sleep(0.5)
        robot.power_periph.trigger_beep()
        robot.push_command()
        time.sleep(0.5)

    def _update_modes(self):
        if self.use_devices['arm']:
            self.arm_command.precision_mode = self.precision_mode
        self.lift_command.precision_mode = self.precision_mode
        self.base_command.precision_mode = self.precision_mode
        if self.use_devices['gripper']:
            self.gripper.precision_mode = self.precision_mode
        if self.use_devices['eoa']:
            self.wrist_pitch_command.precision_mode = self.precision_mode
            self.wrist_roll_command.precision_mode = self.precision_mode
            self.wrist_yaw_command.precision_mode = self.precision_mode

    def manage_settings_buttons(self, robot):
        """
        Manage settings and mode switching.
        """
        rt_pulled = self.controller_state.get('right_trigger_pulled', 0.0) > TRIGGER_THRESHOLD

        self.top_button_counter.step(self.controller_state)
        self.bottom_button_counter.step(self.controller_state)
        self.right_button_counter.step(self.controller_state)
        self.select_button_counter.step(self.controller_state)

        def on_top_tap():
            self.cycle_mapping()
        self.top_button_counter.trigger_on_tap(on_top_tap)

        def on_bottom_tap():
            if rt_pulled:
                self.cycle_motion_profile()
        self.bottom_button_counter.trigger_on_tap(on_bottom_tap)

        def on_right_tap():
            if rt_pulled:
                self.cycle_contact_sensitivity_profile()
        self.right_button_counter.trigger_on_tap(on_right_tap)

        def on_select_tap():
            if rt_pulled:
                self.gripper_handedness.play_sound_file()
                time.sleep(SOUND_DELAY_MEDIUM_S)
                self.motion_profile.play_sound_file()
                time.sleep(SOUND_DELAY_LONG_S)
                self.contact_sensitivity_profile.play_sound_file()
                time.sleep(SOUND_DELAY_LONG_S)
                self.control_mapping.play_sound_file()
        self.select_button_counter.trigger_on_tap(on_select_tap)

        def on_select_hold():
            self.stow_robot()
        self.select_button_counter.trigger_on_hold(START_BUTTON_HOLD_TIME_S, on_select_hold)


    def change_gripper_handedness(self, robot):
        """
        Move the wrist to the opposite handedness (Left/Right) of its current configuration.
        Input inversion follows automatically, as invert_pitch is read from the wrist roll.

        Args:
            robot (robot.Robot): Valid robot instance.
        """
        if not robot.is_homed():
           return
        if not self.use_devices['eoa']:
            print("No eoa device")
            return

        if self.use_devices['lift'] and robot.lift.status['pos'] <= get_handedness_lift_min():
            print("Lift too low for handedness change")
            self.gamepad_controller.vibrate(duration_ms=400, strong_magnitude=1.0, weak_magnitude=1.0)
            return

        print('Switching gripper handedness')

        target = robot.end_of_arm.change_handedness()
        if target is None:
            return
        self._handedness_change_target = target

        target.play_sound_file()
        duration = 150 * (target.value + 1)
        self.gamepad_controller.vibrate(duration_ms=duration, strong_magnitude=1.0, weak_magnitude=1.0)

        robot.push_command()
        time.sleep(1)


    def manage_left_stick_fn_button(self, button_state):
        """
        Trigger custom user function for left stick button press.

        The function is executed if the button is held for FN_BUTTON_DETECT_SPAN_S.

        Args:
            button_state (bool): derived from controller_state['left_stick_button_pressed'].
        """
        if self.left_stick_button_fn == None:
            return

        if button_state:
            if not self._last_left_stick_fn_btn_press:
                self._last_left_stick_fn_btn_press = time.time()

            if time.time() - self._last_left_stick_fn_btn_press >= self.fn_button_detect_span:
                click.secho("Executing Left Stick Custom Function", fg="green", bold=True)
                self.left_stick_button_fn()
                self._last_left_stick_fn_btn_press = None
        else:
            self._last_left_stick_fn_btn_press = None

    def manage_right_stick_fn_button(self, button_state):
        """
        Trigger custom user function for right stick button press.

        The function is executed if the button is held for FN_BUTTON_DETECT_SPAN_S.

        Args:
            button_state (bool): derived from controller_state['right_stick_button_pressed'].
        """
        if self.right_stick_button_fn == None:
            return

        if button_state:
            if not self._last_right_stick_fn_btn_press:
                self._last_right_stick_fn_btn_press = time.time()

            if time.time() - self._last_right_stick_fn_btn_press >= self.fn_button_detect_span:
                click.secho("Executing right Stick Custom Function", fg="green", bold=True)
                self.right_stick_button_fn()
                self._last_right_stick_fn_btn_press = None
        else:
            self._last_right_stick_fn_btn_press = None

    def manage_fn_button(self, robot, button_state):
        """
        Detect function button press (Xbox button / Left button).

        Executes a localized shell command (params['function_cmd']) if the button is held
        for FN_BUTTON_DETECT_SPAN_S.

        Args:
            robot (robot.Robot): Valid robot instance.
            button_state (bool): derived from controller_state['left_button_pressed'].
        """
        if self.params['enable_fn_button']:
            if button_state:
                if not self._last_fn_btn_press:
                    self._last_fn_btn_press = time.time()

                if time.time() - self._last_fn_btn_press >= FN_BUTTON_DETECT_SPAN_S: #self.fn_button_detect_span
                    self._last_fn_btn_press = None
                    click.secho(f"Executing Function command: {self.fn_button_command}", fg="green", bold=True)
                    self.do_four_beep(robot)
                    self._execute_fn_cmd()
            else:
                self._last_fn_btn_press = None

    def _execute_fn_cmd(self):
        if self.fn_button_command:
            execute_command_non_blocking(self.fn_button_command)

    def _safety_stop(self, robot: Robot | RobotClient) -> None:
        """
        Stop all robot motions when the gamepad is inactive.

        Args:
            robot: Robot or RobotClient instance.

        Returns:
            None.
        """
        if self.use_devices['eoa']:
            self.wrist_yaw_command.stop_motion(robot)
            self.wrist_pitch_command.stop_motion(robot)
            self.wrist_roll_command.stop_motion(robot)
        if self.use_devices['arm']:
            self.arm_command.command_stick_to_motion(0, robot)
        if self.use_devices['lift']:
            self.lift_command.command_stick_to_motion(0, robot)
        if self.use_devices['base']:
            self.base_command.command_stick_to_motion(0, 0, 0, robot)

    def stow_robot(self):
        """
        Stow the robot to a safe position.

        Sets the wrist yaw motion parameters to default values before stowing.

        Args:
            robot (robot.Robot): Valid robot instance.
        """
        if self.robot.is_homed():
            # Reset motion params as fast for xbox
            self.currently_stowing = True
            params = RobotParams().get_params()[1]['wrist_yaw']
            v = params['motion']['default']['vel']
            a = params['motion']['default']['accel']
            # robot.end_of_arm.motors['wrist_yaw'].set_motion_params(v, a)
            self.wrist_yaw_command.max_vel = v
            self.wrist_yaw_command.acc = a
            self.robot.stow()
            self.do_single_beep(self.robot)
            self.currently_stowing = False

    def stop(self):
        """
        Stop the gamepad controller and the robot.
        """
        self.robot.stop()
        self.gamepad_controller.stop()


    def manage_start_button(self, robot:Robot|RobotClient):
        """
        Manage the state of the Start button.

        - If the robot is NOT homed, pressing Start triggers homing.
        - If the robot IS homed and runstopped, holding Start for START_BUTTON_HOLD_TIME_S (3s) clears the runstop.
        - If the robot IS homed, holding Start for START_BUTTON_HOLD_TIME_S (3s) changes gripper handedness with motion.

        A hold only counts if the runstop state did not change since Start was pressed. Otherwise, holding on after
        clearing the runstop would move the wrist, and a runstop triggered during a hold would be cleared right away.

        Args:
            robot (robot.Robot): Valid robot instance.
        """
        is_runstopped = robot.is_runstopped()
        if self.start_button_counter.is_released:
            self._start_press_runstopped = is_runstopped
        elif self._start_press_runstopped != is_runstopped:
            if self._start_press_runstopped: # The runstop is now cleared
                robot.power_periph.trigger_beep()
            self._start_press_runstopped = None
        self.start_button_counter.step(self.controller_state)

        if not robot.is_homed():
            def do_home():
                if self.robot.is_runstopped():
                    play_sound(get_sounds_dir()+f'/is_runstopped.wav')
                    self.logger.error("Robot is runstopped, cannot home.")
                    return
                tool_message = self._tool_message(robot)
                if tool_message:
                    play_sound(get_sounds_dir()+f'/missing_tool.wav')
                    self.logger.warning(tool_message)
                    return
                self.do_single_beep(robot)
                play_sound(get_sounds_dir()+f'/homing.wav')
                if self._only_gripper_needs_homing(robot):
                    # Through the routines client, as the end of arm's joint clients are not started with the robot client
                    robot.routines.routine_wrist_joint_home(self.gripper_name)
                else:
                    robot.home()
            self.start_button_counter.trigger_on_tap(do_home)
            return


        if self._start_press_runstopped is None: # Start must be released before it can be held again
            return

        if is_runstopped:
            self.start_button_counter.trigger_on_hold(START_BUTTON_HOLD_TIME_S, lambda:self.clear_runstop(robot))
        elif not self.currently_stowing:
            """If the user holds the start button, it will do the automatic handedness change motion"""
            self.start_button_counter.trigger_on_hold(START_BUTTON_HOLD_TIME_S, lambda:self.change_gripper_handedness(robot))

    def clear_runstop(self, robot:Robot|RobotClient):
        """
        Clear the runstop. Pushed here, as the main loop does not push commands while runstopped.
        Don't queue another power_periph command (eg. a beep) with it: RobotClient only keeps the last one per subsystem.

        Args:
            robot (robot.Robot): Valid robot instance.
        """
        self.logger.info('Clearing runstop')
        robot.clear_runstop()
        self._push_command(robot)

    @staticmethod
    def _tool_message(robot) -> str|None:
        """
        What to do while the end of arm tool is off the bus, or a tool is connected but could not be detected
        (see SentryToolSwap). None otherwise.
        """
        sentry = robot.status.get('safety_layer', {}).get('sentry_manager', {}).get('sentry_tool_swap', {})
        return sentry.get('message') if sentry.get('state') in ('detached', 'unresolved') else None

    def _only_gripper_needs_homing(self, robot) -> bool:
        """True if the gripper is the only joint that is not homed, eg. once a gripper was swapped over the quick connect"""
        if not self.use_server or not self.use_devices['gripper']:
            return False
        eoa = robot.end_of_arm
        others = [s for name, s in robot.subsystems.items() if name != 'end_of_arm' and hasattr(s, 'is_homed')]
        return (not eoa.is_homed(self.gripper_name)
                and all(eoa.is_homed(j) for j in eoa.joints if j != self.gripper_name)
                and all(s.is_homed() for s in others))

    def _restart_on_tool_change(self):
        """
        Restarts this app once the server was reinitialized with another tool (see SentryToolSwap), as the
        robot client, its params and the gamepad's gripper mappings are all built for the tool it started with.
        """
        tool = self.robot.status.get('server', {}).get('tool') if self.use_server else None
        if tool is None or tool == self._server_tool:
            return
        if self._server_tool is None:
            self._server_tool = tool
            return
        self.logger.warning(f'The Stretch Body Server now runs tool {tool}. Restarting to load it...')
        self.gamepad_controller.stop()
        self.robot.stop()
        os.execv(sys.executable, sys.orig_argv)

    def manage_select_button(self, robot):
        pass




    def _push_command(self, robot:Robot|RobotClient):
        if self.use_server:
            robot.push_command(ignore_control_lock=True,priority=1)
        else:
            robot.push_command()

    def step_mainloop(self,robot=None):
        """
        Execute a single step of the main control loop.

        This method:
        1. Calculates and sends motion commands based on gamepad input.
        2. Pushes commands to the robot.
        3. Sleeps for a short duration (STEP_SLEEP).

        Args:
            robot (robot.Robot, optional): Valid robot instance.
        """
        if not robot:
            robot = self.robot
        did_queue_motion = self.do_motion(robot=robot)
        if did_queue_motion:
            self._push_command(robot)
        time.sleep(self.sleep)
        if self.use_server:
            robot.pull_status()

        if self.cb_loop is not None:
            self.cb_loop()

    def mainloop(self):
        """
        Run the main control loop.

        This method runs indefinitely until a KeyboardInterrupt or SystemExit is received.
        It handles signal registration for graceful shutdown.
        """
        signal.signal(signal.SIGINT, signal_handler)
        signal.signal(signal.SIGTERM, signal_handler)
        try:
            while True:
                self.step_mainloop()
                self._restart_on_tool_change()
        except (ThreadServiceExit, KeyboardInterrupt, SystemExit, FeetechCommError):
            self.gamepad_controller.stop()
            self.robot.stop()

def signal_handler(signal_received, frame):
    time.sleep(0.5)
    sys.exit(0)

def execute_command_non_blocking(command):
    try:
        # Use subprocess.Popen to start the command in a separate process that wont get killed
        # when the main self process is killed
        process = subprocess.Popen(
            command,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            preexec_fn=os.setpgrp  # Detach the child process from the parent
        )

        # Optionally, you can save the process ID (PID) for later management if needed
        tmp_file = "/tmp/stretch_gamepad_teleop/gamepad_fn_command_process.pid"

        setup_shared_directory(Path(tmp_file).parent)

        if not acquire_lock_if_available(tmp_file, remove_if_exists_and_unused=True):
            raise Exception("Could not acquire lock file for gamepad teleop.")

        with open(tmp_file, "w") as pid_file:
            print(f"Process PID ID saved to `/tmp/gamepad_fn_command_process.pid`")
            pid_file.write(str(process.pid))

    except Exception as e:
        print(f"An error occurred: {e}")

if __name__ == "__main__":
   gamepad_teleop = GamePadTeleop()
   gamepad_teleop.startup()
   gamepad_teleop.mainloop()





