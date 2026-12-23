#!/usr/bin/env python3
"""ContactResponse (core/contact_response.py) on an offline Lift, with a stand-in software model and a fake clock."""
import json
import os

import pytest

from stretch4_body.core.stepper import Stepper, Stepper_Protocol_P8, Stepper_Protocol_P9
import stretch4_body.core.contact_response as cr


class FakeModel:
    name = 'model_1'

    def __init__(self):
        self.in_event, self.trip, self.available = False, False, True
        self.onset = 0.40

    def set_level(self, name):
        return True

    def reset(self):
        self.in_event = False

    def clear_event(self):
        self.in_event = False

    def step(self, enabled, motor, pos, vel):
        if enabled and self.trip and not self.in_event:
            self.in_event, self.trip = True, False
            return True
        return False

    def contact_info(self):
        return {'pos': self.onset, 'direction': -1, 'force_per_amp_N': 25.0}

    def describe_contact(self):
        return ''

    def get_status(self):
        return {'in_guarded_event': self.in_event}


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


@pytest.fixture
def lift():
    import stretch4_body.subsystem.lift as ll
    j = ll.Lift()
    for p in (Stepper_Protocol_P8, Stepper_Protocol_P9):  # As startup() would for p9 firmware
        j.motor._expand_protocol_methods(p)
    gc = j.guarded_contact
    gc.software['model_1'] = FakeModel()
    gc.set_sensitivity('medium_strength')
    gc.set_software_running(True)
    j.contact_response.p = dict(cr.DEFAULT_PARAMS)  # Not the robot's user params
    j.contact_response.set_type('stop')
    j.contact_response.clock = Clock()
    j.contact_response.trace = None  # The trace test turns it on, writing to a temporary folder
    j.status['pos'], j.status['vel'] = 0.4012, -0.01  # Lowering, a little past where the contact began
    j.motor.status.update({'runstop_on': 0, 'in_guarded_event': 0, 'is_mg_moving': 0, 'current': 1.0})
    j.move_to(0.2, req_calibration=False)  # The motion that will meet the contact
    return j


def run(j, seconds, dt=0.01, each=None):
    clock = j.contact_response.clock
    for _ in range(int(round(seconds / dt))):
        clock.t += dt
        if each:
            each()
        j.step_software_guarded_contact()


def trip(j):
    j.guarded_contact.software['model_1'].trip = True
    j.step_software_guarded_contact()


def x_des_m(j):
    return j.motor_rad_to_translate_m(j.motor._command['x_des'])


def test_stop_switches_straight_to_hold_mode(lift):
    r = lift.contact_response
    assert r.type == 'stop' and r.p['stop_method'] == 'hold_mode'
    trip(lift)
    c = lift.motor._command
    assert r.state == 'holding' and lift.status['in_guarded_event']
    assert c['mode'] == Stepper.MODE_HOLD and c['stiffness'] == 1.0  # The firmware holds where the joint is
    assert c['i_feedforward'] == lift.get_i_feedforward()
    run(lift, 3.0)
    assert r.state == 'holding' and lift.motor._command['stiffness'] == 1.0 and lift.status['in_guarded_event']


def test_stop_by_release_goes_limp_then_holds_where_the_joint_is(lift):
    r = lift.contact_response
    r.p['stop_method'] = 'release'
    trip(lift)
    assert r.state == 'releasing'
    assert lift.motor._command['mode'] == Stepper.MODE_SAFETY  # Offline enable_float falls back to safety
    lift.status['pos'] = 0.4010  # Where the joint is once limp
    run(lift, 0.03)
    c = lift.motor._command
    assert r.state == 'holding' and c['mode'] == Stepper.MODE_POS_TRAJ and c['stiffness'] == 1.0
    assert x_des_m(lift) == pytest.approx(0.4010)  # No move: not back to where the contact began (0.40)
    run(lift, 3.0)
    assert r.state == 'holding' and lift.motor._command['stiffness'] == 1.0


def test_float_goes_limp_and_stays(lift):
    lift.set_contact_response('float')
    trip(lift)
    run(lift, 1.0)
    assert lift.contact_response.state == 'floating' and lift.motor._command['mode'] == Stepper.MODE_SAFETY
    assert not lift.set_contact_response('bounce')


def test_a_new_motion_command_ends_the_response_and_clears_the_contact(lift):
    r, m = lift.contact_response, lift.guarded_contact.software['model_1']
    trip(lift)
    run(lift, 0.5)
    assert r.state == 'holding' and m.in_event
    r.clock.t += 1.0  # Past the latch
    lift.move_to(0.1, req_calibration=False)
    lift.step_software_guarded_contact()
    assert r.state == 'idle' and not m.in_event and not lift.status['in_guarded_event']
    assert x_des_m(lift) == pytest.approx(0.1)  # The response leaves the user's command alone


def test_the_latch_refuses_teleop_into_the_contact_until_it_stops(lift):
    r = lift.contact_response
    trip(lift)
    held = dict(lift.motor._command)
    for _ in range(20):  # Teleop holding 'down' at 10 Hz for 2 s: every command refused
        r.clock.t += 0.1
        lift.set_velocity(-0.05, req_calibration=False)
        lift.step_software_guarded_contact()
    assert r.latch_dir == -1 and lift.motor._command['v_des'] != lift.translate_m_to_motor_rad(-0.05)
    assert r.state in ('releasing', 'holding')
    r.clock.t += 0.6  # Button released for longer than latch_release_s: the next press goes
    lift.set_velocity(-0.05, req_calibration=False)
    assert r.latch_dir == 0 and lift.motor._command['mode'] in (Stepper.MODE_VEL_TRAJ, Stepper.MODE_VEL_PID)
    assert held != lift.motor._command


def test_teleop_zero_velocity_while_idle_leaves_the_response_running(lift):
    r = lift.contact_response
    lift.set_contact_response('yield')
    trip(lift)
    for _ in range(30):  # Gamepad idle: set_velocity(0) every cycle
        r.clock.t += 0.01
        lift.set_velocity(0, req_calibration=False)
        lift.step_software_guarded_contact()
    assert r.state == 'yielding' and r.latch_dir == 0 and lift.motor._command['mode'] == Stepper.MODE_HOLD
    assert lift.motor._command['stiffness'] < 1.0  # Still relaxing
    lift.set_velocity(0.05, req_calibration=False)  # A real command takes over
    lift.step_software_guarded_contact()
    assert r.state == 'idle'


def test_the_latch_lets_the_joint_move_away_or_stop(lift):
    r = lift.contact_response
    trip(lift)
    assert not lift._contact_latch_allows(-1, 'test')
    assert lift._contact_latch_allows(1, 'test') and r.latch_dir == 0  # Away from the contact
    trip_again = lift.guarded_contact.software['model_1']
    trip_again.in_event = False
    trip(lift)
    assert lift._contact_latch_allows(0, 'test')  # A stop
    trip_again.in_event = False
    trip(lift)
    lift.guarded_contact.disable()  # Guarded contact off: no latch
    assert lift._contact_latch_allows(-1, 'test')


@pytest.mark.parametrize('method', ['hold_mode', 'release'])
def test_yield_stops_where_it_is_then_relaxes_to_limp(lift, method):
    r = lift.contact_response
    lift.set_contact_response('yield')
    r.p['stop_method'], r.p['yield_delay_s'], r.p['yield_ramp_s'] = method, 0.5, 2.0
    hold_mode = Stepper.MODE_HOLD if method == 'hold_mode' else Stepper.MODE_POS_TRAJ
    trip(lift)
    run(lift, 0.03)
    assert r.state == 'holding' and lift.motor._command['mode'] == hold_mode
    run(lift, 0.4)
    assert r.state == 'holding' and lift.motor._command['stiffness'] == 1.0  # Held for yield_delay_s
    run(lift, 0.2)
    assert r.state == 'yielding'
    stiffness = []
    run(lift, 1.6, each=lambda: stiffness.append(lift.motor._command['stiffness']))
    assert r.state == 'yielding' and all(a >= b for a, b in zip(stiffness, stiffness[1:]))  # Down smoothly
    assert lift.motor._command['stiffness'] == pytest.approx(1.0 - 1.7 / 2.0, abs=0.03)
    assert lift.motor._command['mode'] == hold_mode
    run(lift, 0.5)
    assert r.state == 'floating'
    if method == 'hold_mode':
        assert lift.motor._command['mode'] == Stepper.MODE_HOLD and lift.motor._command['stiffness'] == 0.0
    else:
        assert lift.motor._command['mode'] == Stepper.MODE_SAFETY  # Offline enable_float falls back to safety
    run(lift, 1.0)
    assert r.state == 'floating' and lift.status['in_guarded_event']  # Stays limp until the next command


def test_runstop_or_a_firmware_contact_leaves_the_joint_to_the_firmware(lift):
    r, ms = lift.contact_response, lift.motor.status
    trip(lift)
    ms['runstop_on'] = 1
    cmd = dict(lift.motor._command)
    run(lift, 0.5)
    assert r.state == 'passive' and lift.motor._command == cmd  # No hold commanded


def test_pausing_for_a_routine_ends_the_response_and_the_latch(lift):
    r = lift.contact_response
    trip(lift)
    lift.pause_software_guarded_contact()
    assert r.state == 'idle' and r.latch_dir == 0
    assert lift._contact_latch_allows(-1, 'homing')


def test_contacts_are_traced_to_a_file(lift, tmp_path, monkeypatch):
    monkeypatch.setattr(cr, 'trace_dir', lambda: str(tmp_path))
    r = lift.contact_response
    r.trace = cr.ContactTrace('lift', pre_s=0.5, post_s=0.3)
    run(lift, 1.0)
    trip(lift)
    run(lift, 0.4)
    import time
    for _ in range(200):
        if cr.latest_traces('lift'):  # Only whole files: they are written as .part, then renamed
            break
        time.sleep(0.01)
    [path] = cr.latest_traces('lift')
    name = os.path.basename(path)
    assert name.startswith('lift_contact_')
    with open(tmp_path / name) as f:
        tr = json.load(f)
    assert tr['events'][0]['source'] == 'software' and tr['events'][0]['response'] == 'stop'
    assert tr['events'][0]['sample'] == 50 and len(tr['samples']) == 50 + 30
    assert {'pos', 'current', 'state', 'cmd_mode'} <= set(tr['samples'][0])
    assert cr.latest_traces('lift') == [str(tmp_path / name)]


def test_unknown_response_type_falls_back_to_the_default():
    from types import SimpleNamespace as NS
    from unittest.mock import MagicMock
    j = NS(name='lift', logger=MagicMock())
    r = cr.ContactResponse(j, {'type': 'bounce', 'trace': 0})
    assert r.type == 'yield' and j.logger.warning.called


def test_yield_is_the_default_response():
    from types import SimpleNamespace as NS
    from unittest.mock import MagicMock
    assert cr.ContactResponse(NS(name='lift', logger=MagicMock()), {'trace': 0}).type == 'yield'
