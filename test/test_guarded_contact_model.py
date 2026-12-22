#!/usr/bin/env python3
import json
import os
import pytest
import stretch4_body.core.guarded_contact_model as gcm
import numpy as np
from stretch4_body.core.guarded_contact_model import GuardedContactMonitor

MODEL = {'joint_name': 'lift', 'model_type': 'fstate_table', 'friction_length_m': 0.001, 'max_vel_fit_mps': 0.3,
         'bin_centers_m': [0.0, 0.5, 1.0],
         'directions': {'pos': {'coeff_const_A': 3.0, 'coeff_vel_A_per_mps': 1.0, 'table_A': [0.0, 0.1, 0.0]},
                        'neg': {'coeff_const_A': 1.0, 'coeff_vel_A_per_mps': -0.5, 'table_A': [0.0, 0.0, 0.0]}}}


def write_model(dir, name):
    with open(os.path.join(dir, name), 'w') as f:
        json.dump(MODEL, f)


def test_latest_model_is_chosen_by_filename_timestamp(tmp_path):
    write_model(tmp_path, 'lift_fstate_table_20261221-090000.json')
    write_model(tmp_path, 'lift_fstate_table_20261221-101500.json')
    write_model(tmp_path, 'lift_fstate_table_20251231-235959.json')
    write_model(tmp_path, 'arm_fstate_table_20270101-000000.json')
    write_model(tmp_path, 'lift_notes.json')
    assert os.path.basename(gcm.find_latest_model_file('lift', tmp_path)) == 'lift_fstate_table_20261221-101500.json'
    assert gcm.find_latest_model_file('omnibase', tmp_path) is None


def test_save_then_load(tmp_path):
    path = gcm.save_model(MODEL, tmp_path)
    assert os.path.basename(path).startswith('lift_fstate_table_')
    predictor, loaded_path = gcm.load_latest_model('lift', tmp_path)
    assert loaded_path == path
    assert isinstance(predictor, gcm.FrictionStateTableModel)
    assert gcm.load_latest_model('arm', tmp_path) == (None, None)


def test_unsupported_model_type_raises(tmp_path):
    with open(os.path.join(tmp_path, 'lift_other_20261221-090000.json'), 'w') as f:
        json.dump(dict(MODEL, model_type='other'), f)
    with pytest.raises(ValueError):
        gcm.load_latest_model('lift', tmp_path)


def test_friction_state_follows_direction_and_holds_at_rest():
    fs = gcm.FrictionState(length_m=0.001)
    assert fs.uncertainty == 1.0
    x = 0.0
    for _ in range(100):
        x += 0.0005
        fs.step(x)
    assert fs.w == pytest.approx(1.0, abs=1e-3)
    assert fs.uncertainty < 0.02
    for i in range(1000):  # Sensor noise smaller than the deadband while stopped
        fs.step(x + (0.00001 if i % 2 else -0.00001))
    assert fs.w == pytest.approx(1.0, abs=1e-3)
    for _ in range(100):
        x -= 0.0005
        fs.step(x)
    assert fs.w == pytest.approx(0.0, abs=1e-3)


def test_prediction_blends_directions():
    model = gcm.FrictionStateTableModel(MODEL)
    assert not model.is_ready()
    x = 0.4
    for _ in range(100):
        x += 0.001
        i_up = model.step(x, 0.1)
    assert model.is_ready()
    assert i_up == pytest.approx(3.0 + 0.1 + 0.1, abs=1e-3)  # const + vel + table at 0.5m
    for _ in range(100):
        x -= 0.001
        i_down = model.step(x, -0.1)
    assert i_down == pytest.approx(1.0 - 0.05, abs=1e-3)


UNIT_DRIVE = {'force_per_amp_N': 1.0, 'efficiency': 1.0}  # 'Force' is then the current error in amps


def make_monitor(drive=UNIT_DRIVE):
    monitor = GuardedContactMonitor(gcm.FrictionStateTableModel(MODEL), persistence_samples=3, drive=drive)
    monitor.predictor.reset(w=1.0)
    return monitor


def test_contact_needs_persistence():
    monitor = make_monitor()
    expected = 3.0 + 0.1 + 0.1
    assert not monitor.step(0.5, 0.1, expected, 0.3, True)
    assert not monitor.step(0.5, 0.1, expected + 0.5, 0.3, True)  # Brief spike
    assert not monitor.step(0.5, 0.1, expected, 0.3, True)
    assert not monitor.step(0.5, 0.1, expected - 0.5, 0.3, True)
    assert not monitor.step(0.5, 0.1, expected - 0.5, 0.3, True)
    assert monitor.step(0.5, 0.1, expected - 0.5, 0.3, True)
    assert not monitor.step(0.5, 0.1, expected - 0.5, 0.3, True)  # Reported once


def test_no_contact_when_not_checking_or_state_unknown():
    monitor = make_monitor()
    for _ in range(10):
        assert not monitor.step(0.5, 0.1, 9.0, 0.3, False)
    monitor.reset()  # Friction state unknown until the joint travels
    for _ in range(10):
        assert not monitor.step(0.5, 0.1, 9.0, 0.3, True)
    assert not monitor.status['monitoring']


def test_contact_force_per_amp_depends_on_power_flow():
    # Lift going up: motor drives the load, losses work against it
    assert gcm.contact_force_per_amp(2.9, 1, 25.0, 0.8) == pytest.approx(20.0)
    # Lift going down: current still positive, the load drives the motor
    assert gcm.contact_force_per_amp(1.1, -1, 25.0, 0.8) == pytest.approx(31.25)
    # Arm retracting: current negative, motor drives the load
    assert gcm.contact_force_per_amp(-0.5, -1, 45.0, 0.8) == pytest.approx(36.0)


def test_same_force_trips_both_directions():
    drive = {'force_per_amp_N': 25.0, 'efficiency': 0.8}
    # Moving up: 10 N is 10/(25*0.8) = 0.5 A of error
    up = make_monitor(drive)
    expected_up = 3.0 + 0.1 + 0.1
    for _ in range(2):
        assert not up.step(0.5, 0.1, expected_up + 0.45, 10.0, True)
    up.n_over = 0
    trips = [up.step(0.5, 0.1, expected_up + 0.55, 10.0, True) for _ in range(3)]
    assert trips[-1]
    assert up.status['contact_force_N'] == pytest.approx(0.55 * 20.0)
    # Moving down: 10 N is only 10*0.8/25 = 0.32 A of error
    down = GuardedContactMonitor(gcm.FrictionStateTableModel(MODEL), persistence_samples=3, drive=drive)
    down.predictor.reset(w=0.0)
    expected_down = 1.0 - 0.05
    assert not any(down.step(0.5, -0.1, expected_down - 0.30, 10.0, True) for _ in range(5))
    trips = [down.step(0.5, -0.1, expected_down - 0.34, 10.0, True) for _ in range(3)]
    assert trips[-1]
    assert down.status['threshold_A'] == pytest.approx(0.32)


NOISY_MODEL = dict(MODEL, noise={'dist_edges_m': [0.0, 0.002, 0.01], 'pos': [1.0, 0.3, 0.1], 'neg': [0.5, 0.2, 0.05]})


def test_noise_lookup_by_distance_since_start():
    model = gcm.FrictionStateTableModel(NOISY_MODEL)
    assert model.noise(1, 0.0) == pytest.approx(1.0)
    assert model.noise(1, 0.005) == pytest.approx(0.3)
    assert model.noise(1, 0.5) == pytest.approx(0.1)
    assert model.noise(-1, 0.001) == pytest.approx(0.5)


def test_threshold_is_wide_at_motion_start_and_restarts_each_motion():
    monitor = GuardedContactMonitor(gcm.FrictionStateTableModel(NOISY_MODEL), persistence_samples=3, drive=UNIT_DRIVE, noise_margin=1.0)
    monitor.predictor.reset(w=1.0)
    expected = 3.0 + 0.1 + 0.1
    # Breakaway at the start of a motion: 0.8 A for 3 samples, within the start noise
    x = 0.5
    for _ in range(3):
        assert not monitor.step(x, 0.1, expected + 0.8, 0.0, True)
    # 2 cm into the motion the same error is a contact
    for _ in range(20):
        x += 0.001
        monitor.step(x, 0.1, expected, 0.0, True)
    trips = [monitor.step(x, 0.1, expected + 0.8, 0.0, True) for _ in range(3)]
    assert trips[-1]
    # A new motion (checking stopped and restarted) gets the start allowance again
    monitor.step(x, 0.0, expected, 0.0, False)
    assert not any(monitor.step(x, 0.1, expected + 0.8, 0.0, True) for _ in range(3))


def test_noise_envelope_is_largest_sustained_error_and_non_increasing():
    persistence = 3
    residual = np.array([0.0, 0.9, 0.9, 0.9, 0.1, 0.1, 0.1, 0.5, 0.1, 0.1, 0.1, 0.1])
    pos = np.arange(len(residual)) * 0.001
    checked = np.ones(len(residual), dtype=bool)
    dist, ok = gcm.motion_tracks(pos, checked, persistence)
    sustained = gcm.sustained_error(residual, ok, persistence)
    assert np.isnan(sustained[:2]).all()
    assert sustained[3] == pytest.approx(0.9)  # 0.9 held for 3 samples
    assert sustained[7] == pytest.approx(0.1)  # A single 0.5 spike is not sustained
    env = gcm.noise_envelope(sustained, np.ones(len(residual)), dist, [0.0, 0.002, 0.005])
    assert env['pos'] == pytest.approx([0.9, 0.9, 0.1])
    assert env['neg'] == pytest.approx([0.0, 0.0, 0.0])


def simulate_firmware_effort(u_per_cycle, effort_LPF, cycles_per_status, ts0_us=0):
    """Firmware: eff = a*eff + (1-a)*u at 5 kHz. Returns (eff, ts_us, mean u over the interval) per status."""
    a = np.exp(-2 * 3.14159 * effort_LPF / 5000.0)
    eff, out, last = 0.0, [], 0
    for i, u in enumerate(u_per_cycle):
        eff = a * eff + (1 - a) * u
        if (i + 1) % cycles_per_status == 0:
            out.append((eff, (ts0_us + (i + 1) * 200) & 0xFFFFFFFF, filter_weighted_mean(u_per_cycle[last:i + 1], a)))
            last = i + 1
    return out


def filter_weighted_mean(u, a):
    w = a ** np.arange(len(u))[::-1]  # Later cycles count slightly more
    return float(np.sum(w * u) / np.sum(w))


def test_effort_inverter_recovers_interval_mean_without_lag():
    from stretch4_body.core.stepper import EffortLPFInverter
    rng = np.random.default_rng(0)
    u = np.concatenate([np.full(1000, 1.0), np.full(1025, 3.0), 2.0 + 0.3 * rng.standard_normal(2000)])
    inv = EffortLPFInverter()
    samples = simulate_firmware_effort(u, 2.0, 50)
    rec = [inv.step(eff, ts, 2.0) for eff, ts, _ in samples]
    for k in range(1, len(samples)):
        assert rec[k] == pytest.approx(samples[k][2], abs=1e-6)
    # The filtered value lags the step badly; the reconstruction is at the new level on the first full interval
    assert samples[21][0] < 2.0 and rec[21] == pytest.approx(3.0)


def test_effort_inverter_missed_repeated_and_rollover_samples():
    from stretch4_body.core.stepper import EffortLPFInverter
    u = np.concatenate([np.full(600, 0.5), np.full(600, 2.5)])
    samples = simulate_firmware_effort(u, 2.0, 50, ts0_us=0xFFFFFFFF - 50000)  # Rolls over part way through
    inv = EffortLPFInverter()
    inv.step(*samples[0][:2], 2.0)
    inv.step(*samples[1][:2], 2.0)
    held = inv.step(*samples[1][:2], 2.0)  # Same status again: hold
    assert held == pytest.approx(samples[1][2])
    # Skip samples 2..12: the result is the average over the whole gap (part 0.5 A, part 2.5 A)
    r = inv.step(*samples[13][:2], 2.0)
    assert r == pytest.approx(filter_weighted_mean(u[100:700], np.exp(-2 * 3.14159 * 2.0 / 5000.0)), abs=1e-6)
    # A long gap (or board reset) falls back to the filtered value
    assert inv.step(samples[14][0], samples[14][1] + 5_000_000, 2.0) == samples[14][0]


def test_model_current_signal_defaults_to_filtered_for_old_models():
    assert gcm.FrictionStateTableModel(MODEL).current_signal == 'current'
    assert gcm.FrictionStateTableModel(dict(MODEL, current_signal='current_unfiltered')).current_signal == 'current_unfiltered'


def test_p9_status_reports_unfiltered_and_feedback_current():
    import struct
    from types import SimpleNamespace as NS
    from stretch4_body.core.stepper import Stepper_Protocol_P9, StepperBase
    fake = NS(effort_ticks_to_current=lambda e: e / 500.0, _command={'i_feedforward': 1.7})
    s = struct.pack('ff', 1400.0, 1000.0) + b'\x00' * 8
    st = {'current_unfiltered': 9.9}
    assert Stepper_Protocol_P9._unpack_status_effort(fake, s, 0, st) == 8
    assert st['current_unfiltered'] == pytest.approx(2.8)
    assert st['current_feedforward'] == pytest.approx(2.0)
    assert st['current_feedback'] == pytest.approx(0.8)
    # Older protocols: 6 unused bytes, and the feedforward is taken to be the commanded one
    st = {'current_unfiltered': 2.5}
    assert StepperBase._unpack_status_effort(fake, s, 0, st) == 6
    assert st['current_feedback'] == pytest.approx(0.8)


def test_p9_gains_default_friction_feedforward_to_off():
    import array, struct
    from types import SimpleNamespace as NS
    import stretch4_body.core.stepper as stp
    fake = NS(gains={'coeff_acc_pos': 1.0, 'coeff_intercept_pos': 2.0, 'coeff_acc_neg': 3.0, 'coeff_intercept_neg': 4.0,
                     'ff_friction_pos': 0.8})
    orig = stp.StepperBase._pack_gains
    stp.StepperBase._pack_gains = lambda self, s, sidx: sidx  # Only the P8 and P9 parts are under test
    try:
        buf = array.array('B', [0] * 64)
        n = stp.Stepper_Protocol_P9._pack_gains(fake, buf, 0)
    finally:
        stp.StepperBase._pack_gains = orig
    assert n == 36
    assert struct.unpack('9f', bytes(buf[:36])) == pytest.approx((1.0, 2.0, 3.0, 4.0, 0.8, 0.0, 0.0, 0.0, 0.0))


def test_enable_float_keeps_mode_and_falls_back_to_safety():
    from types import SimpleNamespace as NS
    from stretch4_body.core.prismatic_joint import PrismaticJoint
    from stretch4_body.core.stepper import Stepper

    def make(protocol, mode):
        calls = []
        motor = NS(hw_valid=True, board_info={'protocol_version': protocol}, status={'pos': 12.5},
                   _command={'mode': mode, 'v_des': 3.0, 'a_des': 5.0, 'coeff_sensitivity_pos': 0.1, 'coeff_sensitivity_neg': 0.2},
                   set_command=lambda **kw: calls.append(kw), enable_safety=lambda: calls.append('safety'))
        return NS(motor=motor, get_i_feedforward=lambda: 2.0), calls

    j, calls = make('p9', Stepper.MODE_POS_TRAJ)
    PrismaticJoint.enable_float(j)
    assert calls[0]['stiffness'] == 0.0 and calls[0]['x_des'] == 12.5 and calls[0]['mode'] == Stepper.MODE_POS_TRAJ
    assert calls[0]['i_feedforward'] == 2.0
    j, calls = make('p9', Stepper.MODE_VEL_TRAJ)
    PrismaticJoint.enable_float(j)
    assert calls[0]['stiffness'] == 0.0 and calls[0]['v_des'] == 0.0
    j, calls = make('p8', Stepper.MODE_POS_TRAJ)
    PrismaticJoint.enable_float(j)
    assert calls == ['safety']
    j, calls = make('p9', Stepper.MODE_POS_PID)
    PrismaticJoint.enable_float(j)
    assert calls == ['safety']


def test_signal_filter_matches_first_order_and_restarts():
    f = gcm.SignalFilter(2.0)
    a = np.exp(-2 * np.pi * 2.0 * 0.01)
    y = f.filter_series([0.0, 1.0, 1.0], [0.0, 0.01, 0.02])
    assert y == pytest.approx([0.0, 1 - a, 1 - a * a])
    assert f.step(5.0, 0.0) == 5.0  # Timestamp went backwards: restart at the sample
    assert gcm.SignalFilter(0.0).filter_series([1.0, 3.0], [0.0, 0.01]) == pytest.approx([1.0, 3.0])


def test_monitor_filters_the_signal_like_the_fit():
    model = dict(MODEL, signal_filter_hz=2.0)
    m = GuardedContactMonitor(gcm.FrictionStateTableModel(model), persistence_samples=1,
                              drive={'force_per_amp_N': 1.0, 'efficiency': 1.0}, noise_margin=0.0)
    m.step(0.5, 0.0, 0.0, 100.0, False, ts=0.0)
    m.step(0.5, 0.0, 1.0, 100.0, False, ts=0.01)
    assert m.signal_filter.y == pytest.approx(1 - np.exp(-2 * np.pi * 2.0 * 0.01))


# ---- Guarded contact framework (core/guarded_contact.py) ---------------------------------------------

from unittest.mock import MagicMock
from types import SimpleNamespace as NS


def lift_motor_params():
    from stretch4_body.core.robot_params import RobotParams
    return RobotParams.get_params()[1]['hello-motor-lift']


def fake_motor():
    return MagicMock(hw_valid=True, params=lift_motor_params(), status={'in_guarded_event': 0})


class FakeSoftwareModel:
    name = 'model_1'

    def __init__(self):
        self.level, self.in_event, self.resets, self.trip = None, False, 0, False
        self.available = True

    def set_level(self, name):
        self.level = name
        return True

    def reset(self):
        self.resets += 1
        self.in_event = False

    def step(self, enabled, motor, pos, vel):
        if enabled and self.trip:
            self.in_event, self.trip = True, False
            return True
        return False

    def get_status(self):
        return {'in_guarded_event': self.in_event}


def make_guarded_contact(software=False, can_enable=True):
    from stretch4_body.core.guarded_contact import GuardedContact
    motor = fake_motor()
    g = GuardedContact('lift', [motor], {'models': ['model_0', 'model_1'] if software else ['model_0']}, MagicMock(), can_enable=can_enable)
    if software:
        g.software['model_1'] = FakeSoftwareModel()
    return g, motor


def last_coeffs(motor):
    return motor.set_guarded_contact_sensitivity.call_args[0]


def test_firmware_uses_set_level_without_software_model_and_backstop_with_one():
    gc = lift_motor_params()['guarded_contact']
    g, motor = make_guarded_contact(software=True)
    g.set_sensitivity('low_strength')
    assert last_coeffs(motor) == (gc['low_strength']['coeff_sensitivity_pos'], gc['low_strength']['coeff_sensitivity_neg'])
    g.set_software_running(True)  # Under stretch_body_server
    assert g.firmware_level == 'high_strength'
    assert last_coeffs(motor) == (gc['high_strength']['coeff_sensitivity_pos'], gc['high_strength']['coeff_sensitivity_neg'])
    assert g.software['model_1'].level == 'low_strength'  # The software model gets the level that was set
    assert g.status['models'] == ['model_0', 'model_1']
    g.set_software_running(False)  # Paused, eg by a routine
    assert g.firmware_level == 'low_strength' and g.status['models'] == ['model_0']


def test_no_software_model_means_firmware_alone_even_if_asked_to_run():
    g, motor = make_guarded_contact(software=False)
    g.set_sensitivity('low_strength')
    g.set_software_running(True)
    assert not g.software_running and g.firmware_level == 'low_strength'


def test_off_turns_off_every_model_and_unknown_names_change_nothing():
    g, motor = make_guarded_contact(software=True)
    g.set_sensitivity('medium_strength')
    g.set_software_running(True)
    m = g.software['model_1']
    m.trip = True
    assert g.step_software(motor, 0.0, 0.1) == 'model_1'
    assert g.status['in_guarded_event'] and g.status['source'] == 'model_1'
    g.set_sensitivity('off')
    motor.disable_guarded_mode.assert_called()
    assert not g.enabled and not m.in_event and not g.status['in_guarded_event']
    m.trip = True
    assert g.step_software(motor, 0.0, 0.1) is None  # Off means off for software models too
    assert g.set_sensitivity('bogus') is False and not g.enabled
    assert g.set_sensitivity('sensitivity_high') and g.level == 'very_low_strength'  # Deprecated name still accepted


def test_firmware_contact_is_reported_with_its_source():
    g, motor = make_guarded_contact()
    g.set_sensitivity('medium_strength')
    motor.status['in_guarded_event'] = 1
    assert g.update_status()['in_guarded_event'] and g.status['source'] == 'model_0'


def test_base_guarded_contact_respects_its_enable_param():
    # Setting a sensitivity used to turn on the wheels' guarded mode even with enable_guarded_mode: 0
    g, motor = make_guarded_contact(can_enable=False)
    assert g.set_sensitivity('low_strength') is False
    motor.enable_guarded_mode.assert_not_called()
    assert not g.enabled
    g.disable()  # Turning off is always allowed
    motor.disable_guarded_mode.assert_called()


def test_joint_goes_limp_on_a_software_contact():
    from stretch4_body.core.prismatic_joint import PrismaticJoint
    from stretch4_body.core.contact_response import ContactResponse
    g, motor = make_guarded_contact(software=True)
    g.set_sensitivity('medium_strength')
    g.set_software_running(True)
    motor.status.update({'runstop_on': 0, 'is_mg_moving': 0, 'current': 0.0})
    motor._command = {'mode': 5, 'x_des': 0.0, 'v_des': 0.0, 'a_des': 0.0, 'stiffness': 1.0, 'incr_trigger': 0}
    j = NS(guarded_contact=g, motor=motor, status={'pos': 0.4, 'vel': 0.1, 'in_guarded_event': False},
           enable_float=MagicMock(), logger=MagicMock(), name='lift')
    j.contact_response = ContactResponse(j, {'type': 'float', 'trace': 0})
    g.software['model_1'].describe_contact = lambda: ''
    g.software['model_1'].contact_info = lambda: {'pos': 0.4, 'direction': 1, 'force_per_amp_N': 25.0}
    g.software['model_1'].clear_event = lambda: None
    PrismaticJoint.step_software_guarded_contact(j)
    j.enable_float.assert_not_called()
    g.software['model_1'].trip = True
    PrismaticJoint.step_software_guarded_contact(j)
    j.enable_float.assert_called_once()
    assert j.status['in_guarded_event']


def model_1_params(extra_N=None):
    lv = extra_N or {'low_strength': 0.0, 'medium_strength': 10.0, 'high_strength': 20.0}
    p = {k: {'extra_N': v} for k, v in lv.items()}
    p.update({'noise_margin': 1.0, 'fallback_noise_A': 0.5, 'persistence_samples': 3, 'overspeed_thresh_N_per_mps': 0.0,
              'drive': UNIT_DRIVE})
    return p


def test_model_1_levels_set_the_added_force(tmp_path):
    write_model(str(tmp_path), 'lift_fstate_table_20260101-000000.json')
    m = gcm.ModelGuardedContact('lift', model_1_params(), MagicMock())
    assert m.load(calibration_dir=str(tmp_path)) and m.available
    assert m.set_level('high_strength') and m.extra_N == 20.0
    assert not m.set_level('bogus') and m.level == 'high_strength'


def test_model_1_without_a_model_file_does_not_load(tmp_path):
    m = gcm.ModelGuardedContact('lift', model_1_params(), MagicMock())
    assert not m.load(calibration_dir=str(tmp_path)) and not m.available
    assert m.step(True, MagicMock(), 0.0, 0.0) is False


def test_model_1_trips_reports_where_the_contact_began_and_clears_when_told(tmp_path):
    from stretch4_body.core.stepper import Stepper
    write_model(str(tmp_path), 'lift_fstate_table_20260101-000000.json')
    m = gcm.ModelGuardedContact('lift', model_1_params(), MagicMock())
    m.load(calibration_dir=str(tmp_path))
    m.set_level('low_strength')
    status = {'pos_calibrated': 1, 'runstop_on': 0, 'in_guarded_event': 0, 'mode': Stepper.MODE_POS_TRAJ,
              'is_mg_moving': 1, 'current': 0.0, 'timestamp': 0.0}
    motor = NS(hw_valid=True, status=status, _command={'mode': Stepper.MODE_POS_TRAJ, 'stiffness': 1.0})
    tripped, x = False, 0.0
    for k in range(200):
        x += 0.001
        status['timestamp'] = k * 0.01
        status['current'] = 3.1 if k < 100 else 9.0  # About the prediction moving up, then far over it
        tripped = m.step(True, motor, x, 0.1) or tripped
        if tripped:
            break
    assert tripped and m.in_event and k >= 100
    info = m.contact_info()
    onset_k = 100  # The first sample over the threshold (persistence_samples is 3)
    assert info['direction'] == 1 and info['pos'] == pytest.approx(0.001 * (onset_k + 1)) and info['force_per_amp_N'] == 1.0
    motor._command['stiffness'] = 1.0  # A command alone no longer clears it: the joint's contact response decides
    assert m.step(True, motor, x, 0.0) is False and m.in_event
    m.clear_event()
    assert not m.in_event


def test_deprecated_contact_sensitivity_args_map_to_strength_and_warn_once():
    from stretch4_body.core.guarded_contact_names import resolve_contact_strength
    logger = MagicMock()
    assert resolve_contact_strength(None, None, 0.2, 0.3, logger, 'test.move_to') == (0.2, 0.3)
    assert resolve_contact_strength(0.7, None, 0.2, 0.3, logger, 'test.move_to') == (0.7, 0.3)  # New name wins
    assert logger.warning.call_count == 1
    assert resolve_contact_strength(0.4, 0.5, logger=logger, caller='test.move_by') == (0.4, 0.5)
    assert logger.warning.call_count == 1


def test_wrist_reports_the_common_guarded_contact_status():
    from stretch4_body.subsystem.end_of_arm.servo_guarded_contact import ServoGuardedContact
    g = ServoGuardedContact({'enable_guarded_mode': 1, 'medium_strength': {'contact_mA_pos': 100.0, 'contact_mA_neg': 100.0, 'contact_s': 0.1}})
    s = g.get_status()
    assert s['enabled'] is True and s['sensitivity'] == 'medium_strength' and s['models'] == ['servo_current']
    assert s['in_guarded_event'] is False and s['source'] is None
    assert g.get_modes() == ['off', 'medium_strength']


def test_models_param_lists_model_0_and_leaving_it_out_warns():
    from stretch4_body.core.guarded_contact import GuardedContact
    logger = MagicMock()
    g = GuardedContact('lift', [fake_motor()], {'models': ['model_0', 'model_1']}, logger)
    assert g.software_models == ['model_1'] and not logger.warning.called
    g = GuardedContact('lift', [fake_motor()], {'models': ['model_1']}, logger)
    assert g.software_models == ['model_1'] and logger.warning.called
    assert GuardedContact('lift', [fake_motor()], {}, logger).software_models == []


def test_default_strength_param_sets_the_starting_level():
    from stretch4_body.core.guarded_contact import GuardedContact
    logger = MagicMock()
    assert GuardedContact('lift', [fake_motor()], {}, logger).default_level == 'medium_strength'
    assert GuardedContact('lift', [fake_motor()], {'default_strength': 'low_strength'}, logger).default_level == 'low_strength'
    assert GuardedContact('lift', [fake_motor()], {'default_strength': 'off'}, logger).default_level == 'off'
    assert GuardedContact('lift', [fake_motor()], {'default_strength': 'sensitivity_low'}, logger).default_level == 'high_strength'
    assert not logger.error.called
    g = GuardedContact('lift', [fake_motor()], {'default_strength': 'bogus'}, logger)
    assert g.default_level == 'medium_strength' and logger.warning.called


def test_unused_sentry_params_in_yaml_are_reported():
    from stretch4_body.core.guarded_contact_names import unused_param_warnings
    msgs = unused_param_warnings({'sentry_guarded_contact_model': {'enabled': 1, 'sensitivity': {'lift': 0.5},
                                                                   'drive': {'lift': {}}}}, 'user.yaml')
    assert len(msgs) == 2 and 'default_strength' in msgs[0] and 'model_1.drive' in msgs[1]
    assert unused_param_warnings({'sentry_guarded_contact_model': {'enabled': 0}}) == []
    assert unused_param_warnings({}) == []


def test_every_joint_has_params_for_every_level():
    from stretch4_body.core.robot_params import RobotParams
    from stretch4_body.core.guarded_contact_names import STRENGTH_LEVELS, missing_levels
    p = RobotParams.get_params()[1]
    for name in ('hello-motor-lift', 'hello-motor-arm', 'hello-motor-omni-0', 'hello-motor-omni-1', 'hello-motor-omni-2',
                 'wrist_yaw', 'wrist_pitch', 'wrist_roll'):
        assert missing_levels(p[name]['guarded_contact']) == [], name
    for joint in ('lift', 'arm'):
        assert missing_levels(p[joint]['guarded_contact']['model_1']) == [], joint
    coeffs = [p['hello-motor-lift']['guarded_contact'][n]['coeff_sensitivity_pos'] for n in STRENGTH_LEVELS]
    assert coeffs == [0.0, 0.2, 0.5, 1.0]
    assert 'guarded_contact' not in p['robot']  # No robot-level profiles


def test_missing_level_params_are_reported():
    from stretch4_body.core.guarded_contact import GuardedContact
    params = dict(lift_motor_params())
    params['guarded_contact'] = {k: v for k, v in params['guarded_contact'].items() if k != 'very_low_strength'}
    logger = MagicMock()
    GuardedContact('lift', [MagicMock(hw_valid=True, params=params, status={'in_guarded_event': 0})], {}, logger)
    assert logger.error.called and 'very_low_strength' in logger.error.call_args[0][0]

def test_each_level_sets_its_own_firmware_coefficient():
    g, motor = make_guarded_contact()
    assert g.get_modes() == ['off', 'very_low_strength', 'low_strength', 'medium_strength', 'high_strength']
    for name, coeff in (('very_low_strength', 0.0), ('low_strength', 0.2), ('medium_strength', 0.5), ('high_strength', 1.0)):
        assert g.set_sensitivity(name) and last_coeffs(motor) == (coeff, coeff)
        assert g.status['sensitivity'] == name and g.status['model_0']['level'] == name

def test_model_1_levels_include_very_low_strength(tmp_path):
    write_model(str(tmp_path), 'lift_fstate_table_20260101-000000.json')
    m = gcm.ModelGuardedContact('lift', model_1_params({'very_low_strength': 0.0, 'low_strength': 5.0,
                                                         'medium_strength': 10.0, 'high_strength': 20.0}), MagicMock())
    assert m.set_level('very_low_strength') and m.extra_N == 0.0
    assert m.set_level('low_strength') and m.extra_N == 5.0


def test_se4_lift_defaults():
    from stretch4_body.robot.robot_params_SE4 import nominal_params
    gc = nominal_params['lift']['guarded_contact']
    assert gc['default_strength'] == 'low_strength'
    assert {k: v['extra_N'] for k, v in gc['model_1'].items() if k.endswith('_strength')} == \
        {'very_low_strength': 0.0, 'low_strength': 5.0, 'medium_strength': 10.0, 'high_strength': 20.0}
    assert gc['model_1']['drive'] == {'force_per_amp_N': 25.7, 'efficiency': 0.784}


def test_a_listed_model_without_a_model_file_leaves_model_0_alone_with_a_warning(tmp_path):
    from stretch4_body.core.guarded_contact import GuardedContact
    logger = MagicMock()
    motor = fake_motor()
    g = GuardedContact('lift', [motor], {'models': ['model_0', 'model_1'], 'model_1': model_1_params()}, logger)
    g.set_sensitivity('low_strength')
    assert g.load_software_models(calibration_dir=str(tmp_path)) == []  # No model file
    assert any('Using model_0' in c[0][0] for c in logger.warning.call_args_list)
    g.set_software_running(True)
    assert not g.software_running and g.status['models'] == ['model_0']
    assert g.status['model_0']['level'] == 'low_strength' and last_coeffs(motor) == (0.2, 0.2)  # No backstop
