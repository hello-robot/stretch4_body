#!/usr/bin/env python3
"""
Hardware-free tests that homing reports failure when a joint fails to home,
rather than reporting success once homing has merely ended.
"""
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from stretch4_body.behavior.routines.routine_homing import RoutineEndOfArmHome, RoutineWristJointHome
from stretch4_body.robot.robot import Robot
from stretch4_body.subsystem.end_of_arm.end_of_arm import EndOfArm


# ---------------------------------------------------------------- EndOfArm

def make_eoa_state():
    return SimpleNamespace(status={'is_homing': False, 'homing_result': {'count': 0, 'success': False}})


@pytest.mark.parametrize('result', [True, False])
def test_eoa_records_homing_result(result):
    eoa = make_eoa_state()
    assert EndOfArm._record_homing_result(eoa, lambda: result) is result
    assert eoa.status['homing_result'] == {'count': 1, 'success': result}
    assert eoa.status['is_homing'] is False


def test_eoa_records_failure_when_homing_raises():
    eoa = make_eoa_state()
    def boom():
        raise RuntimeError('servo fell off')
    with pytest.raises(RuntimeError):
        EndOfArm._record_homing_result(eoa, boom)
    assert eoa.status['homing_result'] == {'count': 1, 'success': False}
    assert eoa.status['is_homing'] is False


def test_eoa_home_all_joints_fails_when_canceled():
    eoa = MagicMock()
    eoa.status = {}
    eoa.motors = {'wrist_yaw': None, 'wrist_roll': None}
    eoa.cancel_homing_event = threading.Event()
    def home_joint(joint_name, set_homing_status):
        eoa.cancel_homing_event.set()
        return True
    eoa.home_joint.side_effect = home_joint
    assert EndOfArm._home_all_joints(eoa) is False
    assert eoa.home_joint.call_count == 1


# ---------------------------------------------------------------- Server routines

class FakeEoaQueue:
    """Stands in for the end_of_arm loop: finishes homing as soon as the command arrives"""
    def __init__(self, status, result):
        self.status = status
        self.result = result
        self.cmds = []

    def put(self, cmd):
        self.cmds.append(cmd)
        if self.result is not None and cmd[1] in ('home', 'home_joint'):
            self.status['homing_result'] = {'count': self.status['homing_result']['count'] + 1,
                                            'success': self.result}


def make_robot(result, count=3):
    status = {'is_homing': False, 'homing_result': {'count': count, 'success': True}}
    robot = MagicMock()
    robot.is_runstopped.return_value = False
    robot.cb_routine_update_controller.return_value = True
    robot.eoa_loop.is_valid = True
    robot.eoa_loop.status = status
    robot.eoa_loop.q_cmd = FakeEoaQueue(status, result)
    return robot


@pytest.mark.parametrize('result', [True, False])
def test_end_of_arm_home_routine_reports_result(result):
    # The stale result from an earlier homing says success; only the new one may count
    routine = RoutineEndOfArmHome(make_robot(result))
    assert routine._run_homing('cmd') is result


@pytest.mark.parametrize('result', [True, False])
def test_wrist_joint_home_routine_reports_result(result):
    routine = RoutineWristJointHome(make_robot(result))
    assert routine._run_homing('cmd', joint_name='wrist_yaw') is result


def test_end_of_arm_homing_that_never_reports_fails():
    robot = make_robot(result=None)
    routine = RoutineEndOfArmHome(robot)
    assert routine._run_end_of_arm_homing(['end_of_arm', 'home', 'cmd', (), {}], timeout=0.2) is False
    assert routine.is_canceled
    assert any(cmd[1] == 'cancel_homing' for cmd in robot.eoa_loop.q_cmd.cmds)


# ---------------------------------------------------------------- Direct Robot

def make_direct_robot(lift_ok=True, arm_ok=True, eoa_ok=True):
    robot = MagicMock()
    robot.get_subsystem.return_value = object()
    robot.lift.home.return_value = lift_ok
    robot.arm.home.return_value = arm_ok
    robot.end_of_arm.home.return_value = eoa_ok
    return robot


def test_direct_robot_home_succeeds():
    robot = make_direct_robot()
    assert Robot.home(robot) is True
    assert robot.power_periph.trigger_beep.call_count == 1


def test_direct_robot_home_fails_on_lift_and_stops():
    robot = make_direct_robot(lift_ok=False)
    assert Robot.home(robot) is False
    robot.arm.home.assert_not_called()
    robot.end_of_arm.home.assert_not_called()
    assert robot.power_periph.trigger_beep.call_count == 2


def test_direct_robot_home_fails_on_end_of_arm():
    assert Robot.home(make_direct_robot(eoa_ok=False)) is False
