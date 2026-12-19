#!/usr/bin/env python3
"""
Hardware-free tests for detecting end of arm servos that went offline (eg. a tool swapped over the quick
connect), and for SentryToolSwap auto-detecting the tool connected in its place.
"""
import time
from unittest.mock import MagicMock, PropertyMock, patch

import pytest

from stretch4_body.behavior.sentries import sentry_tool_swap
from stretch4_body.behavior.sentries.sentry_tool_swap import SentryToolSwap
from stretch4_body.core.feetech import feetech_SM_chain
from stretch4_body.core.feetech.feetech_SM_chain import FeetechSMChain
from stretch4_body.subsystem.end_of_arm.wrist_yaw import WristYaw


class FakeServo:
    """Stands in for a FeetechSMHello on the chain"""
    def __init__(self, name):
        self.name = name
        self.hw_valid = True
        self.online = True # Whether the servo is plugged in
        self.ts_last_comm_success = time.time()
        self.status = {'pos_calibrated': True}

    def pull_status(self, data=None):
        if self.hw_valid and self.online:
            self.ts_last_comm_success = time.time()

    def mark_offline(self):
        self.hw_valid = False
        self.status['pos_calibrated'] = False


def make_chain(joints=('wrist_pitch', 'wrist_roll', 'wrist_yaw', 'stretch_gripper')):
    chain = FeetechSMChain(usb='/dev/null', name='eoa_wrist_dw4_tool_sg4')
    chain.hw_valid = True
    chain.port_handler = MagicMock()
    chain.detect_offline = True
    for j in joints:
        chain.add_motor(FakeServo(j))
    return chain


def unplug(chain, joints):
    """Unplug joints and let them be detected as offline"""
    for j in joints:
        chain.motors[j].online = False
        chain.motors[j].ts_last_comm_success -= feetech_SM_chain.SERVO_OFFLINE_AFTER_S + 1
    chain.pull_status()


def test_gripper_falls_off():
    chain = make_chain()
    unplug(chain, ['stretch_gripper'])
    assert chain.offline_motors == {'stretch_gripper'}
    assert not chain.motors['stretch_gripper'].hw_valid
    assert chain.motors['wrist_yaw'].hw_valid


def test_transient_comm_error_is_not_offline():
    chain = make_chain()
    chain.motors['stretch_gripper'].online = False
    chain.pull_status() # Missed a read, but has not been silent for SERVO_OFFLINE_AFTER_S
    assert chain.offline_motors == set()


def test_not_detected_before_startup():
    chain = make_chain()
    chain.detect_offline = False
    unplug(chain, ['stretch_gripper'])
    assert chain.offline_motors == set()


def test_servo_mark_offline():
    servo = WristYaw()
    servo.hw_valid = True
    servo.status['pos_calibrated'] = True
    servo.mark_offline()
    assert not servo.hw_valid and not servo.is_homed()


# ##################### SentryToolSwap #####################

SG4, PG4, NIL, TABLET = 'eoa_wrist_dw4_tool_sg4', 'eoa_wrist_dw4_tool_pg4', 'eoa_wrist_dw4_tool_nil', 'eoa_wrist_dw4_tool_tablet'
WRIST_IDS = {20, 21, 22}
TOOL_IDS = {NIL: WRIST_IDS, TABLET: WRIST_IDS, SG4: WRIST_IDS | {23}, PG4: WRIST_IDS | {24}}


def make_sentry(tool, polls):
    """A sentry for a server running `tool`, whose bus pings return each set of IDs in `polls`, then stop it"""
    robot = MagicMock()
    robot.eoa_name = tool
    robot.reinit_requested = False
    robot.eoa_loop.status = {}
    sentry = SentryToolSwap(robot)
    sentry.params = dict(sentry.params, poll_period_s=0, warn_period_s=30.0)
    polls = list(polls)
    def ping(ids):
        if len(polls) == 1:
            sentry.do_exit.set()
        return set(polls.pop(0)) & ids
    sentry._ping = MagicMock(side_effect=ping)
    sentry._save_tool = MagicMock()
    sentry.logger = MagicMock()
    return sentry


@pytest.fixture(autouse=True)
def tool_ids():
    with patch('stretch4_body.tools.stretch_configure_tool.get_tool_ids', return_value=TOOL_IDS):
        yield


def test_falling_off_stops_end_of_arm_loop():
    sentry = make_sentry(SG4, [])
    sentry.step()
    sentry.robot.eoa_loop.stop.assert_not_called()

    sentry.robot.eoa_loop.status.update({'offline_motors': {'stretch_gripper': 23}, 'stretch_gripper': {'pos_calibrated': False},
                                         'wrist_yaw': {'pos_calibrated': True}})
    with patch.object(sentry_tool_swap.threading, 'Thread') as thread:
        sentry.step()
        sentry.step()
    sentry.robot.eoa_loop.stop.assert_called_once()
    assert sentry.robot.eoa_loop.status['is_homed'] is False
    assert 'stretch_gripper' not in sentry.robot.eoa_loop.status # The gripper is gone from the status
    assert 'wrist_yaw' in sentry.robot.eoa_loop.status
    assert sentry.status['state'] == 'detached'
    assert sentry.status['missing_joints'] == ['stretch_gripper']
    thread.assert_called_once()
    assert thread.call_args.kwargs['args'] == ({23},)


def failed_to_start(sentry):
    """The EndOfArmLoop of the sentry's SG4 tool failed to start, eg. the tool was swapped while the server was off"""
    sentry.robot_params = {SG4: {'devices': {'wrist_yaw': {}, 'wrist_pitch': {}, 'wrist_roll': {}, 'stretch_gripper': {}}},
                           'wrist_yaw': {'id': 20}, 'wrist_pitch': {'id': 21}, 'wrist_roll': {'id': 22}, 'stretch_gripper': {'id': 23},
                           'supported_eoa': list(TOOL_IDS)}
    sentry.robot.eoa_loop.status.update({'failed_to_start': True, 'is_homed': False, 'is_homing': False})


def test_tool_swapped_while_server_was_off():
    sentry = make_sentry(SG4, [TOOL_IDS[PG4]] * 4)
    failed_to_start(sentry)
    with patch.object(sentry_tool_swap.threading, 'Thread') as thread:
        sentry.step()
    assert sentry.status['missing_joints'] == ['stretch_gripper']
    assert sentry.status['state'] == 'detached'
    assert thread.call_args.kwargs['args'] == ({23},)
    sentry._wait_for_tool({23}) # Finds the PG4 in its place
    assert sentry.status['detected_tool'] == PG4
    assert sentry.robot.reinit_requested


def test_failed_to_start_with_the_tool_on_the_bus_reinitializes_once(monkeypatch):
    monkeypatch.delenv(SentryToolSwap.RESTARTED_ENV, raising=False)
    sentry = make_sentry(SG4, [TOOL_IDS[SG4]])
    failed_to_start(sentry)
    with patch.object(sentry_tool_swap.threading, 'Thread') as thread:
        sentry.step()
        sentry.step()
    thread.assert_not_called()
    assert sentry.status['state'] == 'detected'
    assert sentry.robot.reinit_requested
    assert sentry_tool_swap.os.environ[SentryToolSwap.RESTARTED_ENV] == '1'

    # The reinitialized server's sentry
    sentry = make_sentry(SG4, [TOOL_IDS[SG4]])
    assert sentry.restarted
    assert SentryToolSwap.RESTARTED_ENV not in sentry_tool_swap.os.environ
    failed_to_start(sentry)
    with patch.object(sentry_tool_swap.threading, 'Thread') as thread:
        sentry.step()
        sentry.step()
    thread.assert_not_called()
    assert sentry.status['state'] == 'unresolved'
    assert 'failed to start' in sentry.status['message']
    assert not sentry.robot.reinit_requested


def test_tool_missing_is_logged_periodically():
    sentry = make_sentry(PG4, [])
    sentry.robot.eoa_loop.status['offline_motors'] = {'parallel_gripper': 24}
    with patch.object(sentry_tool_swap.threading, 'Thread'):
        sentry.step()
        sentry.step()
        assert sentry.logger.warning.call_count == 1
        assert 'stretch_configure_tool' in sentry.logger.warning.call_args.args[0]
        sentry.ts_last_warning -= 31
        sentry.step()
    assert sentry.logger.warning.call_count == 2


def test_gripper_swapped_for_another():
    gripper = TOOL_IDS[SG4] - WRIST_IDS
    sentry = make_sentry(SG4, [WRIST_IDS, WRIST_IDS, TOOL_IDS[PG4], TOOL_IDS[PG4], TOOL_IDS[PG4]])
    sentry._wait_for_tool(gripper)
    assert sentry._ping.call_count == 4 # Waits for the bus to settle
    sentry._save_tool.assert_called_once_with(PG4)
    assert sentry.status['state'] == 'detected' and sentry.status['detected_tool'] == PG4
    assert sentry.robot.reinit_requested


def test_same_tool_reconnected():
    sentry = make_sentry(SG4, [TOOL_IDS[SG4], TOOL_IDS[SG4]])
    sentry._wait_for_tool(TOOL_IDS[SG4] - WRIST_IDS)
    sentry._save_tool.assert_not_called()
    assert sentry.robot.reinit_requested


def test_waits_for_a_new_servo():
    sentry = make_sentry(SG4, [WRIST_IDS] * 5) # The wrist is left, matching the bare wrist tool
    sentry._wait_for_tool(TOOL_IDS[SG4] - WRIST_IDS)
    assert not sentry.robot.reinit_requested
    assert sentry.status['state'] == 'detached'
    assert 'is missing' in sentry.status['message']
    assert sentry.logger.warning.call_count == 1


def test_unknown_servos():
    sentry = make_sentry(SG4, [TOOL_IDS[PG4] - WRIST_IDS] * 5) # A gripper, without a wrist
    sentry._wait_for_tool(TOOL_IDS[SG4])
    assert not sentry.robot.reinit_requested
    assert sentry.status['state'] == 'unresolved'
    assert 'do not match a supported tool' in sentry.status['message']
    assert sentry.logger.warning.call_count == 1


def test_tools_sharing_ids_are_never_guessed():
    # The bare wrist, tablet and calibration tools have the same servos
    sentry = make_sentry(SG4, [WRIST_IDS] * 3)
    sentry._wait_for_tool(TOOL_IDS[SG4])
    assert not sentry.robot.reinit_requested
    assert sentry.status['matching_tools'] == [NIL, TABLET]

    # Not even when the configured tool is one of them
    sentry = make_sentry(TABLET, [WRIST_IDS] * 3)
    sentry._wait_for_tool(WRIST_IDS)
    assert not sentry.robot.reinit_requested
    assert sentry.status['state'] == 'unresolved'


def test_built_in_and_user_tool_sharing_ids():
    tool_ids = dict(TOOL_IDS, custom_parallel_jaw=TOOL_IDS[PG4])
    sentry = make_sentry(SG4, [WRIST_IDS, WRIST_IDS] + [TOOL_IDS[PG4]] * 4)
    with patch('stretch4_body.tools.stretch_configure_tool.get_tool_ids', return_value=tool_ids):
        sentry._wait_for_tool(TOOL_IDS[SG4] - WRIST_IDS)
    assert not sentry.robot.reinit_requested
    sentry._save_tool.assert_not_called()
    assert sentry.status['state'] == 'unresolved'
    assert sentry.status['matching_tools'] == [PG4, 'custom_parallel_jaw']
    message = sentry.status['message']
    assert PG4 in message and 'custom_parallel_jaw' in message and 'stretch_configure_tool' in message
    assert 'is missing' not in message
    assert sentry.logger.warning.call_count == 2 # Missing, then the tie, each once


def test_unresolved_tool_removed_again():
    sentry = make_sentry(SG4, [WRIST_IDS, WRIST_IDS] + [TOOL_IDS[PG4] - WRIST_IDS | WRIST_IDS] * 2 + [WRIST_IDS] * 2)
    with patch('stretch4_body.tools.stretch_configure_tool.get_tool_ids', return_value=dict(TOOL_IDS, custom_parallel_jaw=TOOL_IDS[PG4])):
        sentry._wait_for_tool(TOOL_IDS[SG4] - WRIST_IDS)
    assert sentry.status['state'] == 'detached'
    assert sentry.logger.warning.call_count == 3 # Missing, the tie, missing again


def test_unresolved_is_logged_periodically():
    sentry = make_sentry(SG4, [])
    sentry._set_state('unresolved', 'run stretch_configure_tool')
    sentry.step()
    assert sentry.logger.warning.call_count == 1
    sentry.ts_last_warning -= 31
    sentry.step()
    assert sentry.logger.warning.call_count == 2


# ##################### Clients #####################

def test_client_drops_joints_the_server_no_longer_reports():
    from stretch4_body.core.subsystem_client import SubsystemClient
    from stretch4_body.robot.robot_client import RobotClient
    r = RobotClient()
    r.client = MagicMock()
    joint = r.end_of_arm.joints[-1] # Any joint of the configured tool
    status = {'server': {}, 'routines': {}, 'safety_layer': {},
              'end_of_arm': {joint: {'pos_calibrated': True, 'is_moving': False}}}
    r.client._do_recv_status.return_value = status
    with patch.object(SubsystemClient, 'connected', new_callable=PropertyMock, return_value=True):
        r.pull_status()
        assert r.end_of_arm.is_homed(joint)
        del status['end_of_arm'][joint] # It fell off the bus
        r.pull_status()
    assert joint not in r.status['end_of_arm']
    assert 'server' in r.status['end_of_arm']
    assert not r.end_of_arm.is_homed(joint)
    assert not getattr(r.end_of_arm, joint).is_homed()
    assert not r.end_of_arm.is_moving([joint])


def make_gamepad(gripper_name='stretch_gripper', use_server=True):
    from stretch4_body.core.gamepad_teleop import GamePadTeleop
    gamepad = GamePadTeleop.__new__(GamePadTeleop)
    gamepad.use_server = use_server
    gamepad.gripper_name = gripper_name
    gamepad.use_devices = {'gripper': gripper_name is not None}
    gamepad._server_tool = None
    gamepad.robot = MagicMock()
    gamepad.robot.status = {}
    gamepad.gamepad_controller = MagicMock()
    gamepad.logger = MagicMock()
    return gamepad


def make_homed_robot(unhomed=()):
    robot = MagicMock()
    eoa = MagicMock()
    eoa.joints = ['wrist_pitch', 'wrist_roll', 'wrist_yaw', 'stretch_gripper']
    eoa.is_homed.side_effect = lambda joint: joint not in unhomed
    robot.end_of_arm = eoa
    lift, arm = MagicMock(), MagicMock()
    lift.is_homed.return_value = 'lift' not in unhomed
    arm.is_homed.return_value = 'arm' not in unhomed
    robot.subsystems = {'lift': lift, 'arm': arm, 'end_of_arm': eoa}
    return robot


def test_gamepad_homes_only_the_gripper():
    gamepad = make_gamepad()
    assert gamepad._only_gripper_needs_homing(make_homed_robot(unhomed=['stretch_gripper']))
    assert not gamepad._only_gripper_needs_homing(make_homed_robot(unhomed=['stretch_gripper', 'wrist_pitch']))
    assert not gamepad._only_gripper_needs_homing(make_homed_robot(unhomed=['stretch_gripper', 'lift']))
    assert not gamepad._only_gripper_needs_homing(make_homed_robot(unhomed=['wrist_pitch']))
    assert not make_gamepad(use_server=False)._only_gripper_needs_homing(make_homed_robot(unhomed=['stretch_gripper']))
    assert not make_gamepad(gripper_name=None)._only_gripper_needs_homing(make_homed_robot(unhomed=['stretch_gripper']))


def test_gamepad_shows_the_tool_message():
    gamepad = make_gamepad()
    robot = MagicMock()
    robot.status = {}
    assert gamepad._tool_message(robot) is None
    for state in ('detached', 'unresolved'):
        robot.status = {'safety_layer': {'sentry_manager': {'sentry_tool_swap': {'state': state, 'message': 'run stretch_configure_tool'}}}}
        assert gamepad._tool_message(robot) == 'run stretch_configure_tool'
    robot.status['safety_layer']['sentry_manager']['sentry_tool_swap']['state'] = 'attached'
    assert gamepad._tool_message(robot) is None


def test_gamepad_restarts_on_tool_change():
    from stretch4_body.core import gamepad_teleop
    gamepad = make_gamepad()
    with patch.object(gamepad_teleop.os, 'execv') as execv:
        gamepad._restart_on_tool_change() # No status yet
        gamepad.robot.status = {'server': {'tool': PG4}}
        gamepad._restart_on_tool_change()
        gamepad._restart_on_tool_change()
        execv.assert_not_called()
        gamepad.robot.status = {'server': {'tool': SG4}} # The server was reinitialized with another tool
        gamepad._restart_on_tool_change()
    execv.assert_called_once()
    gamepad.robot.stop.assert_called_once()
    gamepad.gamepad_controller.stop.assert_called_once()


def test_server_warns_when_the_end_of_arm_failed_to_start():
    from stretch4_body.robot.robot_server import RobotServer
    server = MagicMock()
    server.params = {'tool': PG4}
    server.robot_params = {'supported_eoa_metadata': {PG4: {'name': 'Parallel Jaw Gripper'}}}
    server.eoa_loop.status = {}
    assert RobotServer._end_of_arm_warning(server) is None
    server.eoa_loop.status = {'failed_to_start': True}
    warning = RobotServer._end_of_arm_warning(server)
    assert PG4 in warning and 'Parallel Jaw Gripper' in warning
    assert 'eoa_wrist_dw4_tool_nil' in warning and 'eoa_wrist_dw4_tool_tablet' in warning


def test_server_starts_without_the_end_of_arm():
    import queue
    from stretch4_body.subsystem.end_of_arm import end_of_arm_loop
    loop = end_of_arm_loop.EndOfArmLoop()
    loop.q_status = MagicMock()
    loop.q_status.get.side_effect = queue.Empty
    with patch.object(end_of_arm_loop, 'Process'):
        loop.robot_params = dict(loop.robot_params, sentry_tool_swap={'enabled': 1})
        assert loop.startup() # SentryToolSwap takes over
        assert loop.status['failed_to_start'] and not loop.is_homed()

        loop.eoa_process = None
        loop.robot_params = dict(loop.robot_params, sentry_tool_swap={'enabled': 0})
        assert not loop.startup()
