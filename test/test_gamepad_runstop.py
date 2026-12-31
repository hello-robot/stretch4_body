#!/usr/bin/env python3
"""
Hardware-free tests for clearing the runstop by holding the gamepad's Start button.
"""
from unittest.mock import MagicMock, PropertyMock, patch

import pytest

from stretch4_body.core import gamepad_controller as gc
from stretch4_body.core.gamepad_teleop import GamePadTeleop


class Rig:
    """Steps manage_start_button() against a fake robot and clock"""
    def __init__(self, use_server=True, homed=True, runstopped=True):
        self.now = 1000.0
        self.runstopped = runstopped
        self.robot = MagicMock()
        self.robot.status = {}
        self.robot.is_homed.return_value = homed
        self.robot.is_runstopped.side_effect = lambda: self.runstopped

        self.gamepad = GamePadTeleop.__new__(GamePadTeleop)
        self.gamepad.use_server = use_server
        self.gamepad.robot = self.robot
        self.gamepad.logger = MagicMock()
        self.gamepad.currently_stowing = False
        self.gamepad.start_button_counter = gc.ButtonPressCounter('start_button_pressed')
        self.gamepad._start_press_runstopped = None
        self.gamepad.change_gripper_handedness = MagicMock()

    def step(self, pressed, duration=0.1):
        self.gamepad.controller_state = {'start_button_pressed': pressed}
        with patch.object(gc.time, 'time', lambda: self.now):
            for _ in range(round(duration / 0.1)):
                self.gamepad.manage_start_button(self.robot)
                self.now += 0.1


@pytest.mark.parametrize('use_server, push_kwargs', [(True, {'ignore_control_lock': True, 'priority': 1}), (False, {})])
def test_hold_clears_runstop(use_server, push_kwargs):
    rig = Rig(use_server=use_server)
    rig.step(True, 2.5)
    rig.robot.clear_runstop.assert_not_called()
    rig.step(True, 1.0)
    rig.robot.clear_runstop.assert_called_once_with()
    rig.robot.push_command.assert_called_once_with(**push_kwargs)
    rig.gamepad.change_gripper_handedness.assert_not_called()


def test_clear_runstop_reaches_the_server():
    """RobotClient only keeps the last command queued per subsystem, so nothing may overwrite the clear"""
    from stretch4_body.core.subsystem_client import SubsystemClient
    from stretch4_body.robot.robot_client import RobotClient
    robot = RobotClient()
    robot.client = MagicMock()
    sent = []
    robot.client._do_send_cmd.side_effect = lambda cmd_dict, priority: sent.append([cmd_dict[k][:2] for k in cmd_dict.keys()])
    with patch.object(SubsystemClient, 'connected', new_callable=PropertyMock, return_value=True):
        Rig().gamepad.clear_runstop(robot)
    assert sent == [[['power_periph', 'clear_runstop']]]


def test_beeps_only_once_the_runstop_is_cleared():
    rig = Rig()
    rig.step(True, 3.5)
    rig.robot.clear_runstop.assert_called_once()
    rig.robot.power_periph.trigger_beep.assert_not_called()
    rig.runstopped = False
    rig.step(True, 1.0)
    rig.robot.power_periph.trigger_beep.assert_called_once()


@pytest.mark.parametrize('start_pressed', [True, False])
def test_runstop_warning_is_quiet_while_holding_start(start_pressed):
    rig = Rig()
    gamepad = rig.gamepad
    gamepad._i = 0
    gamepad._logged_tool_message = None
    gamepad.lock = MagicMock()
    gamepad.gamepad_controller = MagicMock()
    gamepad._update_modes = gamepad._update_input_pitch_inversion = MagicMock()
    with patch('stretch4_body.core.gamepad_teleop.play_sound') as play_sound:
        assert gamepad.do_motion(state={'start_button_pressed': start_pressed}) is False
    assert gamepad.gamepad_controller.vibrate.called is not start_pressed
    assert play_sound.called is not start_pressed


def test_tap_does_not_clear_runstop():
    rig = Rig()
    rig.step(True, 0.5)
    rig.step(False, 5.0)
    rig.robot.clear_runstop.assert_not_called()


def test_not_homed_does_not_clear_runstop():
    rig = Rig(homed=False)
    rig.step(True, 5.0)
    rig.robot.clear_runstop.assert_not_called()


def test_holding_on_after_clearing_does_not_change_handedness():
    rig = Rig()
    rig.robot.clear_runstop.side_effect = lambda: setattr(rig, 'runstopped', False)
    rig.step(True, 10.0)
    rig.robot.clear_runstop.assert_called_once()
    rig.gamepad.change_gripper_handedness.assert_not_called()

    rig.step(False)
    rig.step(True, 3.5)
    rig.gamepad.change_gripper_handedness.assert_called_once()


def test_runstop_triggered_during_a_hold_is_not_cleared():
    rig = Rig(runstopped=False)
    rig.step(True, 3.5)
    rig.gamepad.change_gripper_handedness.assert_called_once()
    rig.runstopped = True
    rig.step(True, 10.0)
    rig.robot.clear_runstop.assert_not_called()

    rig.step(False)
    rig.step(True, 3.5)
    rig.robot.clear_runstop.assert_called_once()


@pytest.mark.parametrize('state, sound', [('detached', '/missing_tool.wav'), ('unresolved', '/missing_tool.wav'), ('attached', '/homing.wav')])
def test_start_plays_missing_tool_when_the_tool_is_missing(state, sound):
    rig = Rig(homed=False, runstopped=False)
    rig.robot.status = {'safety_layer': {'sentry_manager': {'sentry_tool_swap': {'state': state, 'message': 'connect a tool'}}}}
    rig.gamepad.do_single_beep = MagicMock()
    rig.gamepad._only_gripper_needs_homing = MagicMock(return_value=False)
    with patch('stretch4_body.core.gamepad_teleop.play_sound') as play_sound:
        rig.step(True, 0.2)
        rig.step(False, 0.2)
    played = [c.args[0] for c in play_sound.call_args_list]
    assert [p[p.rindex('/'):] for p in played] == ([sound] if sound else [])
    assert rig.robot.home.called is (state == 'attached')


@pytest.mark.parametrize('state, sound', [('detached', '/missing_tool.wav'), ('unresolved', '/missing_tool.wav'), ('attached', '/homing_required.wav'), (None, '/homing_required.wav')])
def test_moving_unhomed_plays_missing_tool_when_the_tool_is_missing(state, sound):
    rig = Rig(homed=False, runstopped=False)
    gamepad = rig.gamepad
    if state:
        rig.robot.status = {'safety_layer': {'sentry_manager': {'sentry_tool_swap': {'state': state, 'message': 'connect a tool'}}}}
    gamepad._i = 0
    gamepad._logged_tool_message = None
    gamepad.lock = MagicMock()
    gamepad.gamepad_controller = MagicMock()
    gamepad._update_modes = gamepad._update_input_pitch_inversion = MagicMock()
    controls = dict.fromkeys(['left_stick_x', 'left_stick_y', 'right_stick_x', 'right_stick_y'], 0.0)
    controls.update(dict.fromkeys(['left_shoulder_button_pressed', 'right_shoulder_button_pressed', 'right_button_pressed',
                                   'left_pad_pressed', 'right_pad_pressed', 'top_pad_pressed', 'bottom_pad_pressed',
                                   'start_button_pressed'], False))
    controls['bottom_button_pressed'] = True
    with patch('stretch4_body.core.gamepad_teleop.play_sound') as play_sound:
        gamepad.do_motion(state=controls)
    played = [c.args[0] for c in play_sound.call_args_list]
    assert [p[p.rindex('/'):] for p in played] == [sound]
    gamepad.gamepad_controller.vibrate.assert_called_once()
