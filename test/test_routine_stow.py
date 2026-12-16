#!/usr/bin/env python3
"""
Hardware-free tests for the stow routine: the wrist is homed before anything else folds in, and self-collision
avoidance is active for the rest of the stow.
"""
import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from stretch4_body.behavior.routines.routine_stow import RoutineRobotStow
from stretch4_body.behavior.sentries.sentry_self_collision import SentrySelfCollision
from stretch4_body.core.robot_params import RobotParams
from stretch4_body.robot.robot_core import RobotCore
from stretch4_body.subsystem.end_of_arm.end_of_arm import EndOfArm

PARAMS = RobotParams.get_params()[1]
TOOL = PARAMS['robot']['tool']
STOW = PARAMS[TOOL]['stow']
WRIST = ['wrist_yaw', 'wrist_pitch', 'wrist_roll']


class FakeJoint:
    def __init__(self, robot, name, pos):
        self.robot, self.name = robot, name
        self.status = {'pos': pos}
        self.motor = SimpleNamespace(status={'near_pos_setpoint': True})
        self.homed = True
        self.stuck = False

    def is_homed(self):
        return self.homed

    def move_to(self, x):
        self.robot.log.append((self.name, round(x, 3), self.robot.collision_active))
        if not self.stuck:
            self.status['pos'] = x


class FakeSentryManager:
    def __init__(self, robot):
        self.robot = robot
        self.sentries = {'sentry_self_collision': SimpleNamespace(is_valid=True, status={}), 'sentry_other': None}

    def pause(self, names):
        if 'sentry_self_collision' in names:
            self.robot.collision_active = False

    def unpause(self, names):
        if 'sentry_self_collision' in names:
            self.robot.log.append(('collision_on',))
            self.robot.collision_active = True


class FakeRobot:
    """Stands in for RobotServer, with end of arm commands applied on the next control cycle"""
    is_stowed = RobotCore.is_stowed
    is_wrist_stowed = RobotCore.is_wrist_stowed
    get_subsystem = RobotCore.get_subsystem

    def __init__(self, lift=0.1, arm=0.3):
        self.log = []
        self.robot_params = PARAMS
        self.params = PARAMS['robot']
        self.collision_active = True
        self.runstopped = False
        self.homing_succeeds = True
        self.eoa_homed = True
        self.homing_ends = True
        self.wrist_stows = True
        self.solver_runs = True
        self.on_cycle = lambda: None
        self.lift, self.arm = FakeJoint(self, 'lift', lift), FakeJoint(self, 'arm', arm)
        eoa_status = {j: {'pos': 1.0} for j in STOW if j not in ('lift', 'arm')}
        eoa_status.update(is_homing=False, homing_result={'count': 0, 'success': False})
        self.eoa_loop = SimpleNamespace(status=eoa_status, is_valid=True, is_homed=lambda: self.eoa_homed,
                                        q_cmd=SimpleNamespace(put=self._eoa_cmd))
        self.subsystems = {'lift': self.lift, 'arm': self.arm, 'end_of_arm': self.eoa_loop}
        self.status = {'lift': self.lift.status, 'arm': self.arm.status, 'end_of_arm': eoa_status}
        self.sentry_manager = FakeSentryManager(self)
        self.safe_motion_manager = MagicMock(controllers={})

    def is_runstopped(self):
        return self.runstopped

    def _eoa_cmd(self, cmd):
        _, method, _, _, kwargs = cmd
        self.log.append((method, kwargs, self.collision_active))
        if method == 'home':
            count = self.eoa_loop.status['homing_result']['count']
            self.eoa_loop.status['homing_result'] = {'count': count + self.homing_ends, 'success': self.homing_succeeds}
        if method == 'stow' and self.wrist_stows:
            for j in STOW:
                if j in self.eoa_loop.status:
                    self.eoa_loop.status[j]['pos'] = STOW[j]

    def cb_routine_update_controller(self):
        self.on_cycle()
        if self.collision_active and self.solver_runs:
            self.sentry_manager.sentries['sentry_self_collision'].status['ts_solver'] = time.time()
        return True

    def steps(self):
        return [e[0] for e in self.log]


@pytest.fixture(autouse=True)
def fast_clock(monkeypatch):
    """Run the routines' waits in fake time: each look at the clock takes 10 ms"""
    clock = {'t': 1000.0}

    def now():
        clock['t'] += 0.01
        return clock['t']
    monkeypatch.setattr(time, 'time', now)


def test_homes_wrist_then_stows_with_collision_avoidance():
    robot = FakeRobot(lift=0.1)
    assert RoutineRobotStow(robot).run('id')
    assert robot.steps() == ['lift', 'home', 'collision_on', 'arm', 'stow', 'lift']
    assert robot.log[0][1] == max(STOW.get('lift_prestow', 0.35), 0.1)
    home, arm, stow, lift = (robot.log[i] for i in (1, 3, 4, 5))
    assert not home[2] # Homing pushes into the hardstops, so it runs without collision avoidance
    assert home[1]['skip_homed_tool']
    assert arm[2] and stow[2] and lift[2]


def test_high_lift_is_not_lowered_before_the_wrist_is_stowed():
    robot = FakeRobot(lift=0.9)
    assert RoutineRobotStow(robot).run('id')
    assert robot.log[0][:2] == ('lift', 0.9)


@pytest.mark.parametrize('stowed_joints, eoa_homed, homes', [
    (WRIST, True, False),      # The gripper isn't stowed, but the wrist is
    (WRIST[:2], True, True),   # All of the wrist has to be stowed
    (WRIST, False, True),      # Positions mean nothing until homed
])
def test_stowed_wrist_is_not_homed_again(stowed_joints, eoa_homed, homes):
    robot = FakeRobot()
    robot.eoa_homed = eoa_homed
    for j in stowed_joints:
        robot.eoa_loop.status[j]['pos'] = STOW[j]
    assert RoutineRobotStow(robot).run('id')
    assert robot.steps() == ['lift'] + ['home'] * homes + ['collision_on', 'arm', 'stow', 'lift']


def test_already_stowed_does_nothing():
    robot = FakeRobot()
    for j, x in STOW.items():
        if j in robot.status:
            robot.status[j]['pos'] = x
        elif j in robot.eoa_loop.status:
            robot.eoa_loop.status[j]['pos'] = x
    assert RoutineRobotStow(robot).run('id')
    assert robot.steps() == ['collision_on'] # Only the unpause at the end


@pytest.mark.parametrize('setup, last_step', [
    (lambda r: setattr(r, 'runstopped', True), None),
    (lambda r: setattr(r.lift, 'homed', False), None),
    (lambda r: setattr(r.lift, 'stuck', True), 'lift'),       # Too low to home the wrist
    (lambda r: setattr(r, 'homing_succeeds', False), 'home'),
    (lambda r: setattr(r, 'solver_runs', False), 'collision_on'),
    (lambda r: setattr(r.arm, 'stuck', True), 'arm'),         # eg. a collision stop
    (lambda r: setattr(r, 'wrist_stows', False), 'stow'),     # Don't lower the lift onto the base
])
def test_aborts(setup, last_step):
    robot = FakeRobot()
    setup(robot)
    assert not RoutineRobotStow(robot).run('id')
    steps = robot.steps()
    if steps[-1] == 'collision_on' and last_step != 'collision_on':
        steps.pop() # Unpaused at the end
    assert (steps[-1] if steps else None) == last_step
    assert robot.collision_active


@pytest.mark.parametrize('how', ['cancel', 'runstop'])
def test_stopping_during_homing_cancels_the_homing(how):
    robot = FakeRobot()
    robot.homing_ends = False # Still homing when stopped
    routine = RoutineRobotStow(robot)

    def on_cycle():
        if 'home' in robot.steps():
            routine.cancel() if how == 'cancel' else setattr(robot, 'runstopped', True)
    robot.on_cycle = on_cycle
    assert not routine.run('id')
    assert 'cancel_homing' in robot.steps()
    assert 'arm' not in robot.steps() and 'stow' not in robot.steps()


def test_disabled_collision_avoidance_still_stows():
    robot = FakeRobot()
    robot.solver_runs = False
    del robot.sentry_manager.sentries['sentry_self_collision']
    assert RoutineRobotStow(robot).run('id')


def test_unpausing_the_sentry_forgets_old_collisions():
    sentry = SimpleNamespace(self_collision_loop=MagicMock(), in_collision=True)
    SentrySelfCollision.unpause(sentry)
    sentry.self_collision_loop.clear_collisions.assert_called_once()
    assert not sentry.in_collision


# ---------------- EndOfArm.home() ----------------

def make_eoa(homed=(), req_calibration=1):
    eoa = EndOfArm.__new__(EndOfArm)
    eoa.name, eoa.logger = 'eoa', MagicMock()
    eoa.status = {'homing_result': {'count': 0, 'success': False}}
    eoa.cancel_homing_event = threading.Event()
    eoa.motors = {}
    for j in ['wrist_yaw', 'wrist_roll', 'gripper']:
        eoa.motors[j] = MagicMock(params={'req_calibration': req_calibration if j == 'gripper' else 1})
        eoa.motors[j].is_homed.return_value = j in homed
    eoa.homed_joints = []
    eoa.home_joint = lambda j, **kw: eoa.homed_joints.append(j) or True
    return eoa


@pytest.mark.parametrize('kwargs, homed, req_calibration, gripper_homes', [
    ({}, ['gripper'], 1, True),
    ({'skip_homed_tool': True}, ['gripper'], 1, False), # It may be holding something
    ({'skip_homed_tool': True}, [], 1, True),
    ({}, [], 0, False),
])
def test_home_tool_joint(kwargs, homed, req_calibration, gripper_homes):
    eoa = make_eoa(homed, req_calibration)
    assert eoa.home(**kwargs)
    assert eoa.homed_joints == ['wrist_yaw', 'wrist_roll'] + ['gripper'] * gripper_homes
    assert eoa.status['homing_result'] == {'count': 1, 'success': True} and not eoa.status['is_homing']


def test_home_reports_failure_and_stops_on_cancel():
    eoa = make_eoa()
    eoa.home_joint = lambda j, **kw: False
    assert not eoa.home()
    assert eoa.status['homing_result'] == {'count': 1, 'success': False}

    eoa = make_eoa()
    eoa.home_joint = lambda j, **kw: eoa.homed_joints.append(j) or eoa.cancel_homing_event.set() or True
    assert not eoa.home()
    assert eoa.homed_joints == ['wrist_yaw']
    assert eoa.status['homing_result'] == {'count': 1, 'success': False}
