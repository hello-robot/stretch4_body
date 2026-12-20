"""Alert rules: a case per rule, and the runs before three real battery deaths replayed. No hardware."""
import csv
import os

import pytest

from stretch4_body.core.alert_rules import RULES, AlertRules
from stretch4_body.core.power_state import PowerState
from stretch4_body.robot.robot_params_SE4 import nominal_params

PARAMS = nominal_params['data_collector']
DEATHS = os.path.join(os.path.dirname(__file__), 'fixtures', 'battery_deaths.csv')

OK = {'voltage': 26.6, 'battery_current': 4.0, 'battery_soc': 70, 'charger_is_charging': True,
      'adapter_voltage_present': True, 'voltage_36v0': 36.5, 'current_cpu': 1.5, 'temp': 40, 'loop_hz': 100.0,
      'base': (0.0, 0.0), 'cell_temp': 30, 'bms_alarms': [], 'bms_link': None, 'stalled': [], 'missing': [],
      'silent': False, 'throttled_ms': 0, 'servo_temps': {}, 'power_state': 'charging'}
ON_BATTERY = {'battery_current': -4.3, 'charger_is_charging': False, 'adapter_voltage_present': False,
              'voltage_36v0': 0.8, 'power_state': 'discharging', 'voltage': 26.1}

# rule: (what changes from OK, seconds until it must be up)
CASES = {
    'gauge_voltage': (dict(ON_BATTERY, battery_soc=90, voltage=25.6), 700),
    'no_input': (dict(ON_BATTERY), 40),
    'not_charging': (dict(battery_current=-3.4, power_state='on_power_discharging'), 190),
    'time_to_empty': (dict(ON_BATTERY, battery_soc=20, voltage=25.3), 400),
    'bms_alarm': (dict(bms_alarms=['cell_voltage_difference_high']), 20),
    'bms_link': (dict(bms_link={'id': 'bms_link_errors', 'level': 'warn', 'message': 'lost'}), 70),
    'temperature': (dict(cell_temp=56), 70),
    'servo_temperature': (dict(servo_temps={'parallel_gripper': 60}), 6),
    'usb_device': (dict(missing=['/dev/hello-motor-lift']), 1),
    'server_silent': (dict(silent=True), 1),
    'stall': (dict(stalled=['wrist_pitch']), 1),
    'throttled': (dict(throttled_ms=4000), 1),
    'loop_rate': (dict(loop_hz=80.0), 6),
    'cpu_current': (dict(current_cpu=3.1), 610),
}


def feed(h, t0, seconds, step=0.5, **changes):
    """Feeds a steady sample and returns {rule: seconds until it was raised}."""
    up = {}
    for i in range(int(seconds / step) + 1):
        for name, _, text in h.update(t0 + i * step, dict(OK, **changes)):
            if text:
                up[name] = i * step
    return up


@pytest.mark.parametrize('rule', CASES)
def test_rule_is_raised_in_time_and_clears(rule):
    changes, limit = CASES[rule]
    h = AlertRules(PARAMS['alerts'])
    assert feed(h, 0, 60) == {}
    assert feed(h, 61, limit, **changes).get(rule, limit + 1) <= limit
    feed(h, 2000, 400)
    assert h.active == {}


def test_no_input_is_quiet_when_the_robot_drove_off():
    h = AlertRules(PARAMS['alerts'])
    feed(h, 0, 10)
    assert 'no_input' not in feed(h, 11, 60, **dict(ON_BATTERY, base=(0.5, 0.0)))


def test_soc_jump_and_hard_stop_after_a_restart():
    h = AlertRules(PARAMS['alerts'], {'soc': 13, 'voltage': 24.86, 'clean': False, 'off_h': 0.5})
    assert set(feed(h, 0, 40)) == {'soc_jump', 'hard_stop'}
    feed(h, 3700, 10)
    assert h.active == {}


def test_charging_while_off_is_no_soc_jump():
    h = AlertRules(PARAMS['alerts'], {'soc': 13, 'voltage': 24.9, 'clean': True, 'off_h': 12})
    assert feed(h, 0, 40, battery_soc=98) == {}


def test_charger_restarts():
    h = AlertRules(PARAMS['alerts'])
    up = {}
    for i in range(8):
        up.update(feed(h, i * 60, 25, charger_is_charging=False))
        up.update(feed(h, i * 60 + 30, 25))
    assert 'charger_restarts' in up


def test_pack_resistance():
    h = AlertRules(PARAMS['alerts'])
    for i in range(50):
        h.update(i * 10, dict(OK, battery_current=2.0 + 3 * (i % 2), voltage=26.0 + 0.6 * (i % 2)))
    assert '200 mOhm' in h.active['pack_resistance'][2]


def test_pack_capacity():
    h = AlertRules(PARAMS['alerts'])
    feed(h, 0, 60, voltage=28.5)
    for i in range(1200):
        h.update(70 + i * 10, dict(OK, **dict(ON_BATTERY, voltage=max(26.3 - i * 0.0014, 24.9))))
    assert 'Ah from full to empty' in h.active['pack_capacity'][2]


def test_a_flickering_condition_is_one_alert():
    h = AlertRules(PARAMS['alerts'])
    changes = [c for i in range(600) for c in h.update(i / 2, dict(OK, stalled=['lift'] if i < 400 and i % 14 == 0 else []))]
    assert [(name, bool(text)) for name, _, text in changes] == [('stall', True), ('stall', False)]


def test_short_slowdowns_are_not_an_alert():
    h = AlertRules(PARAMS['alerts'])
    assert [c for i in range(7200) for c in h.update(i / 2, dict(OK, throttled_ms=i // 20 * 20))] == []


def test_every_rule_has_a_case():
    assert set(RULES) == set(CASES) | {'soc_jump', 'hard_stop', 'charger_restarts', 'pack_resistance', 'pack_capacity'}


# run: rules that must be up, and how long before its last row at least (minutes)
@pytest.mark.parametrize('run, expected', [
    ('robot A first', {'gauge_voltage': 30, 'time_to_empty': 30}),
    ('robot B', {'not_charging': 300, 'time_to_empty': 60}),
    ('robot A third', {'time_to_empty': 15}),
])
def test_real_battery_deaths_were_announced(run, expected):
    with open(DEATHS) as f:
        rows = [r for r in csv.DictReader(f) if r['run'] == run]
    h, power, up = AlertRules(PARAMS['alerts']), PowerState(PARAMS['power_state']), {}
    for r in rows:
        t = int(r['t'])
        s = dict(OK, base=None, loop_hz=None, current_cpu=None)
        s.update({k: None if v == '' else float(v) for k, v in r.items() if k not in ('run', 't')})
        s['power_state'] = power.update(t, s)['state']
        for name, _, text in h.update(t, s):
            if text:
                up.setdefault(name, t)
    for rule, minutes in expected.items():
        assert int(rows[-1]['t']) - up[rule] >= minutes * 60, rule
