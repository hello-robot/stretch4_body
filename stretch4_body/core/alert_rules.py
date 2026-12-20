"""
Alert rules for stretch_data_collector: what should worry the robot's owner.

RULES is the table; every threshold is in robot_params data_collector['alerts']. Each rule looks
at one sample (and what AlertRules remembers) and returns the sentence to log while it holds, else
None. A rule raises after hold_s and clears once it has not held for clear_s. docs/primer_data_collector.md
has the reasons and the back-test.
"""
import collections
import math
from statistics import median

from stretch4_body.core.power_state import input_present

SAMPLE_FIELDS = ('voltage', 'battery_current', 'battery_soc', 'charger_is_charging',
                 'adapter_voltage_present', 'voltage_36v0', 'current_cpu', 'temp')
CELL_TEMPS = ('battery_cell_temp_1_c', 'battery_cell_temp_2_c', 'battery_cell_temp_3_c', 'battery_mosfet_temp_c')


def sample_of(status, power_state, missing=(), silent=False, throttled_ms=0):
    """The part of a server status the rules use."""
    pp = status.get('power_periph') or {}
    diag = pp.get('power_diagnostics') or {}
    base = status.get('omnibase') or {}
    s = {k: pp.get(k) for k in SAMPLE_FIELDS}
    s['loop_hz'] = status['server']['control_loop']['avg_rate_hz']
    s['base'] = (base['x'], base['y']) if 'x' in base else None
    s['cell_temp'] = max((diag[k] for k in CELL_TEMPS if k in diag), default=None)
    s['bms_alarms'] = [k for k, on in (diag.get('bms_alarms') or {}).items() if on]
    s['bms_link'] = next((c for c in (pp.get('power_health') or {}).get('checks') or []
                          if c['id'] == 'bms_link_errors'), None)
    joints = dict(status.get('end_of_arm') or {}, lift=(status.get('lift') or {}).get('motor'),
                  arm=(status.get('arm') or {}).get('motor'), **{k: v for k, v in base.items() if k.startswith('wheel')})
    s['stalled'] = [n for n, j in joints.items() if isinstance(j, dict) and (j.get('stall_overload') or j.get('in_safety_event'))]
    s['servo_temps'] = {n: j['temp'] for n, j in (status.get('end_of_arm') or {}).items() if isinstance(j, dict) and 'temp' in j}
    s.update(power_state=power_state, missing=sorted(missing), silent=silent, throttled_ms=throttled_ms)
    return s


class AlertRules:
    def __init__(self, params, last=None):
        self.p = params
        self.last = last   # {'soc', 'voltage', 'clean', 'off_h'} from before this boot, None on the same boot
        self.start_t = None
        self.good = None   # the last sample with a battery reading
        self.window = collections.deque()   # (t, voltage, current, throttled ms) of the last window_s
        self.since = {}    # rule: when it began to hold
        self.active = {}   # rule: (since, level, text)
        self.held = {}     # rule: when it last held
        self.prev = None
        self.prev_t = None
        self.docked_base = None
        self.was_docked = False
        self.starts = collections.deque()   # charger starts in the last hour
        self.steps = collections.deque(maxlen=params['pack_resistance']['steps'])
        self.peak_v = 0.0      # highest voltage of the running charge
        self.used_ah = None    # taken out since the last full charge
        self.capacity_ah = None

    def update(self, t, s):
        """Feed one sample at t seconds; returns (rule, level, text) per alert raised, text None when cleared."""
        if math.isnan(s['battery_current']):   # battery link lost: the other rules go on with its last reading
            if self.good is None:
                return []
            s = dict(s, **{k: self.good[k] for k in ('voltage', 'battery_current', 'battery_soc')})
        self.good = s
        if self.start_t is None:
            self.start_t = t
        self.remember(t, s)
        out = []
        for name, rule in RULES.items():
            p = self.p[name]
            text = rule(self, s, p) if t - self.start_t <= p.get('only_s', t) else None
            if text is None:
                self.since.pop(name, None)
                if name in self.active and t - self.held[name] >= self.p['clear_s']:
                    out.append((name, self.active.pop(name)[1], None))
            elif t - self.since.setdefault(name, t) >= p['hold_s']:
                if name not in self.active:
                    out.append((name, p['level'], text))
                self.active[name] = (self.active.get(name, (self.since[name],))[0], p['level'], text)
                self.held[name] = t
        return out

    def remember(self, t, s):
        self.window.append((t, s['voltage'], s['battery_current'], s['throttled_ms']))
        while t - self.window[0][0] > self.p['window_s']:
            self.window.popleft()
        self.v = median(w[1] for w in self.window)
        self.amps = sum(w[2] for w in self.window) / len(self.window)
        if input_present(s, self.p['input_v']):
            self.was_docked, self.docked_base = True, s['base']
        prev, dt = self.prev, 0 if self.prev is None else t - self.prev_t
        if prev is not None and dt < self.p['trend_s']:
            return
        self.prev, self.prev_t = s, t
        if prev is None or dt > self.p['gap_s']:
            self.used_ah = None
            self.peak_v = s['voltage']
            return
        charging = s['charger_is_charging']
        if charging and not prev['charger_is_charging']:
            self.starts.append(t)
            self.peak_v = 0.0
        while self.starts and t - self.starts[0] > 3600:
            self.starts.popleft()
        step, r = s['battery_current'] - prev['battery_current'], self.p['pack_resistance']
        if abs(step) >= r['step_a'] and dt <= r['step_s'] and charging == prev['charger_is_charging']:
            self.steps.append((s['voltage'] - prev['voltage']) / step)
        c = self.p['pack_capacity']
        if s['battery_current'] > 0:
            self.peak_v = max(self.peak_v, s['voltage'])
            self.capacity_ah = None
            self.used_ah = 0.0 if self.peak_v >= c['full_v'] else None
        elif self.used_ah is not None:
            self.used_ah -= s['battery_current'] * dt / 3600
            if s['voltage'] <= c['empty_v'] and self.capacity_ah is None:
                self.capacity_ah = self.used_ah

    def expected_v(self, soc, amps):
        """Voltage of a healthy pack at this gauge value and current."""
        curve = self.p['curve']
        for (s0, v0), (s1, v1) in zip(curve, curve[1:]):
            if soc <= s1:
                break
        return v0 + (v1 - v0) * (soc - s0) / (s1 - s0) + (amps - self.p['curve_a']) * self.p['curve_ohm']

    def soc_by_voltage(self):
        """The gauge value at which a healthy pack would show this voltage at this current."""
        return next((soc for soc in range(100) if self.expected_v(soc, self.amps) >= self.v), 100)

    def minutes_left(self):
        """Minutes to empty at the mean current, by the lower of gauge and voltage; None unless discharging."""
        s = self.good
        if self.amps > -0.5 or s['battery_current'] > 0:
            return None
        left = max(min(s['battery_soc'], self.soc_by_voltage()) - self.p['empty_soc'], 0)
        return left / 100 * self.p['pack_ah'] / -self.amps * 60


def gauge_voltage(h, s, p):
    if h.amps > -1 or s['battery_soc'] < p['min_soc']:
        return None
    if h.expected_v(s['battery_soc'], h.amps) - h.v >= p['short_v']:
        return 'gauge %d %%, but %.2f V at %.1f A fits about %d %%' % (s['battery_soc'], h.v, h.amps, h.soc_by_voltage())


def soc_jump(h, s, p):
    charged = p['charge_per_h'] * h.last['off_h'] if h.last else 0   # the most it can have charged while off
    if h.last and not -p['points'] <= s['battery_soc'] - h.last['soc'] <= p['points'] + charged:
        return 'gauge %d %% before the restart, %d %% after' % (h.last['soc'], s['battery_soc'])


def hard_stop(h, s, p):
    if h.last and not h.last['clean']:
        return 'the robot lost power without shutting down, gauge was %d %% at %.2f V' % (h.last['soc'], h.last['voltage'])


def no_input(h, s, p):
    if input_present(s, h.p['input_v']) or not h.was_docked:
        return None
    if s['base'] and h.docked_base and max(abs(a - b) for a, b in zip(s['base'], h.docked_base)) > p['moved_m']:
        h.was_docked = False   # it drove off
        return None
    return 'input power lost at the dock, gauge %d %%' % s['battery_soc']


def not_charging(h, s, p):
    if s['power_state'] == 'on_power_discharging':
        return 'on power but the battery drains at %.1f A, gauge %d %%' % (-s['battery_current'], s['battery_soc'])


def time_to_empty(h, s, p):
    minutes = h.minutes_left()
    if minutes is not None and minutes < p['minutes']:
        return 'about %d min left at %.1f A, %.2f V, gauge %d %%' % (minutes, -h.amps, h.v, s['battery_soc'])


def pack_capacity(h, s, p):
    if h.capacity_ah is not None and h.capacity_ah < p['ah']:
        return '%.1f Ah from full to empty' % h.capacity_ah


def pack_resistance(h, s, p):
    if len(h.steps) == p['steps'] and median(h.steps) > p['ohm']:
        return '%d mOhm over the last %d load steps' % (median(h.steps) * 1000, p['steps'])


def charger_restarts(h, s, p):
    if len(h.starts) > p['per_hour']:
        return '%d charger starts in the last hour' % len(h.starts)


def bms_alarm(h, s, p):
    alarms = [a for a in s['bms_alarms'] if a not in p['ignore']]
    return 'battery alarm: %s' % ', '.join(alarms) if alarms else None


def bms_link(h, s, p):
    check = s['bms_link']
    return check['message'] if check and check['level'] in ('warn', 'fault') else None


def temperature(h, s, p):
    if (s['cell_temp'] or 0) > p['pack_c']:
        return 'battery at %d C' % s['cell_temp']
    if (s['temp'] or 0) > p['board_c']:
        return 'power board at %d C' % s['temp']


def servo_temperature(h, s, p):
    hot = ['%s at %d C' % (n, c) for n, c in s['servo_temps'].items() if c >= p['servo_c']]
    return 'servo hot: %s' % ', '.join(hot) if hot else None


def usb_device(h, s, p):
    return 'USB device gone: %s' % ', '.join(s['missing']) if s['missing'] else None


def server_silent(h, s, p):
    return 'the body server stopped publishing' if s['silent'] else None


def stall(h, s, p):
    return 'stalled or stopped by a safety limit: %s' % ', '.join(s['stalled']) if s['stalled'] else None


def throttled(h, s, p):
    ms = h.window[-1][3] - h.window[0][3]
    if ms > p['ms']:
        return 'the computer is too hot and slowing itself down, %.0f s in the last 5 min' % (ms / 1000)


def loop_rate(h, s, p):
    if s['loop_hz'] is not None and s['loop_hz'] < p['hz']:
        return 'control loop at %.0f Hz' % s['loop_hz']


def cpu_current(h, s, p):
    if (s['current_cpu'] or 0) > p['amps']:
        return 'computer drawing %.1f A' % s['current_cpu']


RULES = {f.__name__: f for f in (
    gauge_voltage, soc_jump, hard_stop, no_input, not_charging, time_to_empty, pack_capacity, pack_resistance,
    charger_restarts, bms_alarm, bms_link, temperature, servo_temperature, usb_device,
    server_silent, stall, throttled, loop_rate, cpu_current)}
