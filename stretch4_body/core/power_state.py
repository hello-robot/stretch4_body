"""
Is the robot charging? One answer for every display.

The truth is the current into or out of the pack, battery_current, as the battery measures it.
charger_is_charging only says the charger is enabled with an input present, and current_charge can
read over 1 A with no input at all, so neither decides anything here. The other readings are
witnesses: when one contradicts the pack current the answer is 'check', never a guess. The PIMU's
system current is no witness, it is computed from the pack current. Thresholds are in robot_params
data_collector['power_state'].
"""
import collections
import math

LABELS = {
    'charging': 'Charging',
    'discharging': 'Discharging',
    'on_power_resting': 'On power, battery full or resting',
    'on_power_discharging': 'On power but discharging',
    'check': 'Check',
}


def input_present(pp, min_v):
    """Adapter or dock power really there: the 36 V rail when it is measured, else the PIMU's flag."""
    if pp.get('voltage_36v0') is None:
        return bool(pp.get('adapter_voltage_present'))
    return pp['voltage_36v0'] >= min_v


class PowerState:
    def __init__(self, params):
        self.p = params
        self.direction = 0      # +1 into the pack, -1 out of it
        self.history = collections.deque()   # (t, voltage, pack current) of the last trend_s
        self.candidate = None   # (state, since)
        self.state = 'check'
        self.since = None

    def update(self, t, pp):
        """Feed one power_periph status at t seconds; returns {'state', 'label', 'reason', 'since'}."""
        reason = self.disagreement(t, pp)
        state = 'check' if reason else self.judge(pp)
        if self.candidate is None or self.candidate[0] != state:
            self.candidate = (state, t)
        if self.since is None or state != self.state and t - self.candidate[1] >= self.p['hold_s']:
            self.state, self.since = state if self.since is not None else 'check', t
        if self.state != 'check':
            reason = self.numbers(pp)
        elif not reason:
            reason = 'readings agree, waiting %d s: %s' % (self.p['hold_s'], self.numbers(pp))
        return {'state': self.state, 'label': LABELS[self.state], 'reason': reason, 'since': self.since}

    def judge(self, pp):
        amps = pp['battery_current']
        if abs(amps) >= self.p['on_a']:
            self.direction = 1 if amps > 0 else -1
        elif abs(amps) <= self.p['off_a']:
            self.direction = 0
        if self.direction > 0:
            return 'charging'
        if not input_present(pp, self.p['input_v']):
            return 'discharging'
        if self.direction == 0 or not pp['charger_is_charging'] and pp['battery_soc'] >= self.p['full_soc']:
            return 'on_power_resting'   # a full battery carries the robot until the charger restarts
        return 'on_power_discharging'

    def disagreement(self, t, pp):
        """What contradicts the pack current, or None."""
        amps, volts = pp['battery_current'], pp['voltage']
        diag = pp.get('power_diagnostics') or {}
        if math.isnan(amps) or not volts or (diag.get('bms_sample_age_s') or 0) > self.p['stale_s']:
            self.history.clear()
            return 'no fresh battery reading'
        self.history.append((t, volts, amps))
        while t - self.history[0][0] > self.p['trend_s']:
            self.history.popleft()
        has_input = input_present(pp, self.p['input_v'])
        if amps >= self.p['on_a'] and not has_input:
            return 'pack says charging at %.1f A, but there is no input power' % amps
        if abs(amps) <= self.p['off_a'] and not has_input:
            return 'pack says %.1f A, but the robot is running with no input power' % amps
        if amps >= self.p['on_a'] and pp['current_charge'] < amps - self.p['agree_a']:
            return 'pack says charging at %.1f A, but the charger gives %.1f A' % (amps, pp['current_charge'])
        if (diag.get('validity') or {}).get('ina_sample'):
            board = -diag['ina_current_ma'] / 1000   # the board measures out of the pack as positive
            if abs(board - amps) > self.p['agree_a']:
                return 'pack says %+.1f A, the power board measures %+.1f A' % (amps, board)
        t0, v0, a0 = self.history[0]
        if (t - t0 >= self.p['trend_s'] * 0.9 and abs(amps) >= self.p['trend_min_a']
                and pp['battery_soc'] < self.p['full_soc']):   # above it the voltage swings with the charger
            drift = volts - v0 - (amps - a0) * self.p['pack_ohm']
            if drift * amps < 0 and abs(drift) > self.p['trend_v']:
                return 'pack says %+.1f A, but its voltage went %+.2f V in %d s' % (amps, volts - v0, t - t0)
        return None

    def numbers(self, pp):
        volts = pp.get('voltage_36v0')
        if not input_present(pp, self.p['input_v']):
            where = 'no input'
        else:
            where = 'input' if volts is None else 'input %.0f V' % volts
        return 'pack %+.1f A, %s' % (pp['battery_current'], where)
