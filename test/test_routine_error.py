#!/usr/bin/env python3
"""
Hardware-free tests that the reason a routine failed reaches the client, so it can show it directly.
"""
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from stretch4_body.behavior.routines.routine import Routine
from stretch4_body.behavior.routines.routine_homing import RoutineRobotHome
from stretch4_body.behavior.routines.routine_manager import RoutineManager
from stretch4_body.core.subsystem_client import SubsystemClient
from stretch4_body.robot.robot_client import RobotClient


class FakeRoutine(Routine):
    def __init__(self, body):
        Routine.__init__(self, name='routine_nop', robot=MagicMock(), req_params=False)
        self.body = body

    def run(self, cmd_id, *args, **kwargs):
        super().run(cmd_id, *args, **kwargs)
        return self.body(self)


def run(manager, body, rid):
    manager.routines['r'] = FakeRoutine(body)
    manager.next_routine, manager.next_routine_id = 'r', rid
    manager._routine_run_next()
    return manager.status


def make_manager():
    manager = RoutineManager.__new__(RoutineManager)
    manager.status, manager.routines = {}, {}
    manager.next_routine_args, manager.next_routine_kwargs = (), {}
    return manager


def test_manager_publishes_the_first_reason_and_clears_it():
    manager = make_manager()
    def fails(r):
        r.fail('The lift is not homed')
        r.cancel()
        return r.fail('Something that followed')
    assert run(manager, fails, 1)['last_routine_error'] == 'The lift is not homed'
    assert run(manager, lambda r: True, 2)['last_routine_error'] is None
    assert run(manager, lambda r: r.cancel() or False, 3)['last_routine_error'] == 'The routine was canceled'


@pytest.mark.parametrize('routines, expected', [
    ({'last_routine_id': 7, 'last_routine_error': 'The lift is not homed'}, 'Stowing failed: The lift is not homed'),
    ({'last_routine_id': 7}, 'Stowing failed: See the stretch_body_server log for details'), # Older server
    ({'last_routine_id': 6, 'last_routine_error': 'Not this routine'}, 'Stowing timed out before completion'),
])
def test_client_shows_the_reason(routines, expected):
    client = SimpleNamespace(status={'routines': routines}, logger=MagicMock())
    client._describe_routine_failure = lambda rid: SubsystemClient._describe_routine_failure(client, rid)
    RobotClient._log_routine_result(client, 'Stowing', False, 7)
    client.logger.error.assert_called_once_with(expected)


def test_robot_home_passes_on_the_joint_that_failed():
    robot = MagicMock()
    robot.is_runstopped.return_value = False
    robot.lift.name = 'lift'
    robot.lift.motor.hw_valid = False
    routine = RoutineRobotHome(robot)
    assert routine.run('cmd') is False
    assert routine.error == 'Lift hardware is not present'
