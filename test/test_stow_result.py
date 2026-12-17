#!/usr/bin/env python3
"""Hardware-free tests for checking that the robot is stowed, and reporting the joints that are not."""
import math
from unittest.mock import MagicMock

import pytest

from stretch4_body.behavior.routines.routine_stow import RoutineRobotStow
from stretch4_body.robot.robot_client import RobotClient
from stretch4_body.robot.robot_core import RobotCore
from stretch4_body.utils.stow_utils import describe_unstowed_joints

STOW = {'arm': 0.0, 'lift': 0.15, 'wrist_yaw': 3.14, 'parallel_gripper': 0}


@pytest.fixture
def robot():
    r = RobotCore.__new__(RobotCore)  # Skip __init__ so no hardware or robot params are needed
    r.params = {'tool': 'tool'}
    r.robot_params = {'tool': {'stow': STOW}}
    r.subsystems = {'lift': None, 'arm': None, 'end_of_arm': None}
    r.status = {
        'lift': {'pos': 0.1508, 'motor': {'pos_calibrated': True}},
        'arm': {'pos': 0.0033, 'motor': {'pos_calibrated': True}},
        'end_of_arm': {
            'wrist_yaw': {'pos': 3.139, 'pos_calibrated': 1},
            'parallel_gripper': {'pos': 0.0, 'pos_calibrated': 1},
        },
    }
    return r


def test_stowed(robot):
    assert robot.is_stowed()
    assert describe_unstowed_joints(robot) == ''


def test_names_the_joint_that_is_not_homed(robot):
    robot.status['end_of_arm']['parallel_gripper'] = {'pos': -1.0753, 'pos_calibrated': 0}
    assert not robot.is_stowed()
    assert describe_unstowed_joints(robot) == 'parallel_gripper at -1.075, expected 0 (not homed)'


def test_names_every_joint_that_is_off(robot):
    robot.status['lift'] = {'pos': 0.5, 'motor': {'pos_calibrated': False}}
    robot.status['end_of_arm']['wrist_yaw']['pos'] = 1.0
    assert not robot.is_stowed()
    assert describe_unstowed_joints(robot) == 'lift at 0.500, expected 0.15 (not homed), wrist_yaw at 1.000, expected 3.14'


def test_wrist_angle_wraps(robot):
    robot.status['end_of_arm']['wrist_yaw']['pos'] = -math.pi
    assert robot.is_stowed()


def test_missing_joints_are_ignored(robot):
    del robot.subsystems['lift']
    del robot.status['end_of_arm']['parallel_gripper']
    assert robot.is_stowed()


def test_nothing_to_check_is_not_stowed(robot):
    robot.subsystems = {}
    robot.status = {}
    assert not robot.is_stowed()


def test_server_names_the_joints_when_the_stow_aborts_early(robot):
    """An arm that isn't homed aborts the stow before the final check, which must still name it."""
    robot.status['arm'] = {'pos': 0.071, 'motor': {'pos_calibrated': False}}
    routine = RoutineRobotStow.__new__(RoutineRobotStow)
    routine.robot = robot
    routine.logger = MagicMock()
    routine.pause_behaviors = lambda: ([], [])
    routine.unpause_behaviors = lambda *args: None
    routine._run_stow = lambda *args, **kwargs: False
    assert not routine.run('id')
    assert 'arm at 0.071, expected 0.0 (not homed)' in routine.logger.warning.call_args[0][0]


@pytest.mark.parametrize('success', [True, False])
def test_client_names_the_joints_only_when_the_stow_fails(robot, success, monkeypatch):
    robot.status['arm'] = {'pos': 0.071, 'motor': {'pos_calibrated': False}}
    monkeypatch.setattr(RobotClient, 'status', robot.status)  # A read-only property on the client
    client = RobotClient.__new__(RobotClient)
    client.params, client.robot_params, client.subsystems = robot.params, robot.robot_params, robot.subsystems
    client.logger = MagicMock()
    client.routines = MagicMock()
    client.routines.routine_robot_stow.return_value = (success, 'id')
    client.stow()
    errors = ' '.join(c[0][0] for c in client.logger.error.call_args_list)
    assert ('arm at 0.071, expected 0.0 (not homed)' in errors) != success
