#!/usr/bin/env python3
"""
Hardware-free tests for detecting end of arm servos that went offline (eg. a tool swapped over the quick
connect), and for SentryToolSwap auto-detecting the tool connected in its place.
"""
import time
from unittest.mock import MagicMock, patch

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
    sentry.params = dict(sentry.params, poll_period_s=0)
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

    sentry.robot.eoa_loop.status['offline_ids'] = [23] # The gripper
    with patch.object(sentry_tool_swap.threading, 'Thread') as thread:
        sentry.step()
        sentry.step()
    sentry.robot.eoa_loop.stop.assert_called_once()
    assert sentry.robot.eoa_loop.status['is_homed'] is False
    assert sentry.status['state'] == 'detached'
    thread.assert_called_once()
    assert thread.call_args.kwargs['args'] == ({23},)


def test_gripper_swapped_for_another():
    gripper = TOOL_IDS[SG4] - WRIST_IDS
    sentry = make_sentry(SG4, [WRIST_IDS, WRIST_IDS, TOOL_IDS[PG4], TOOL_IDS[PG4], TOOL_IDS[PG4]])
    sentry._wait_for_tool(gripper)
    assert sentry._ping.call_count == 4 # Waits for the bus to settle
    sentry._save_tool.assert_called_once_with(PG4)
    assert sentry.status == {'state': 'detected', 'detected_tool': PG4}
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


def test_unknown_servos():
    sentry = make_sentry(SG4, [TOOL_IDS[PG4] - WRIST_IDS] * 5) # A gripper, without a wrist
    sentry._wait_for_tool(TOOL_IDS[SG4])
    assert not sentry.robot.reinit_requested
    assert sentry.logger.warning.call_count == 1


def test_tools_sharing_ids():
    # The bare wrist, tablet and calibration tools have the same servos
    sentry = make_sentry(SG4, [WRIST_IDS] * 3)
    sentry._wait_for_tool(TOOL_IDS[SG4])
    assert not sentry.robot.reinit_requested

    sentry = make_sentry(TABLET, [WRIST_IDS] * 3)
    sentry._wait_for_tool(WRIST_IDS)
    assert sentry.status['detected_tool'] == TABLET
