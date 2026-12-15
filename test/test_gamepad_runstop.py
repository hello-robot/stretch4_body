#!/usr/bin/env python3
"""
Hardware-free tests for clearing the runstop by holding the gamepad's Start button.
"""
from unittest.mock import MagicMock, patch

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
