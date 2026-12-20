"""The one answer to "is it charging": a case per state, the hold time and the witnesses. No hardware."""
from stretch4_body.core.power_state import PowerState
from stretch4_body.robot.robot_params_SE4 import nominal_params

PARAMS = nominal_params['data_collector']['power_state']


def status(amps, v36=36.5, charging=True, charger_a=7.0, soc=60, voltage=26.3, **diag):
    return {'battery_current': amps, 'voltage_36v0': v36, 'charger_is_charging': charging, 'current_charge': charger_a,
            'battery_soc': soc, 'voltage': voltage, 'power_diagnostics': diag}


def settle(pp, seconds=11, p=None, t0=0):
    p = p or PowerState(PARAMS)
    for i in range(seconds * 2 + 1):
        out = p.update(t0 + i / 2, pp)
    return out


def test_charging():
    out = settle(status(5.8))
    assert (out['state'], out['reason']) == ('charging', 'pack +5.8 A, input 36 V')


def test_discharging_even_though_charge_current_reads_over_1_a():
    out = settle(status(-4.4, v36=0.8, charging=False, charger_a=1.28))
    assert (out['state'], out['reason']) == ('discharging', 'pack -4.4 A, no input')


def test_resting_on_power():
    assert settle(status(0.0))['state'] == 'on_power_resting'
    assert settle(status(-2.3, charging=False, soc=99))['state'] == 'on_power_resting'


def test_on_power_but_discharging_although_the_charger_says_charging():
    assert settle(status(-3.4, charging=True, charger_a=0.0, soc=93))['state'] == 'on_power_discharging'


def test_check_when_a_witness_contradicts_the_pack():
    for pp in (status(5.8, v36=0.8), status(0.0, v36=0.8), status(5.8, charger_a=1.0), status(float('nan')),
               status(-3.0, bms_sample_age_s=20),
               status(5.8, validity={'ina_sample': True}, ina_current_ma=3000)):
        assert settle(pp)['state'] == 'check', pp


def test_check_when_the_voltage_moves_against_the_current():
    p = PowerState(PARAMS)
    for i in range(300):
        out = p.update(i, status(5.0, voltage=26.3 - i * 0.004))
    assert out['state'] == 'check'
    assert 'voltage went' in out['reason']


def test_a_state_shows_after_10_s_and_a_shorter_dip_never_does():
    p = PowerState(PARAMS)
    settle(status(5.8), p=p)
    assert settle(status(-2.0), 9, p, t0=20)['state'] == 'charging'
    assert settle(status(5.8), 5, p, t0=30)['state'] == 'charging'
    assert settle(status(-2.0), 11, p, t0=40)['state'] == 'on_power_discharging'
    for i in range(60):
        out = p.update(60 + i, status(-0.25 if i % 2 else -0.15))   # inside the band: stays
    assert out['state'] == 'on_power_discharging'
