"""
What a stepper joint (lift, arm) does after one of its software guarded contact models (eg model_1) detects a contact.

Response types (the joint's guarded_contact.response.type param):
  float  Go limp at once (stiffness 0, see PrismaticJoint.enable_float). The joint is free to move: a person
         pushing on it moves it, and any force stored in the contact pushes it back out.
  stop   Back off to just before where the contact began, then hold there stiffly. Suits objects and surfaces.
  yield  As stop. Then, if something keeps pushing on the held joint (its current rises yield_force_N above the
         current it settled at, for yield_persist_s), go limp so it can be moved by hand. Once it has been still
         for yield_idle_s, hold again where it was left, and watch for the next push.

The response runs until the joint is given a motion command (any change to its motor command other than the
response's own; a zero velocity command does not count, see absorbs_stop), or until the runstop or the firmware
guarded contact (model_0) takes over.

After a contact, the latch refuses commands that drive further into the contact until such commands stop
arriving for latch_release_s, or a command stops or reverses the joint. Teleop sends commands many times a second
while a button is held, so without the latch the joint would push straight back into the contact.

Each contact (model_1 or model_0) can be logged (trace): the joint's signals for trace_pre_s before it to
trace_post_s after, saved as JSON under <fleet>/log/guarded_contact/. REx_joint_sweep --contacts plots them.
"""
import json
import os
import threading
import time
from collections import deque

import stretch4_body.core.hello_utils as hu
from stretch4_body.core.stepper import Stepper

RESPONSE_TYPES = ('float', 'stop', 'yield')

DEFAULT_PARAMS = {
    'type': 'stop',
    'backoff_m': 0.002,         # Hold this far short of where the contact began, back along the motion (m)
    'backoff_vel_m': 0.02,      # Speed (m/s) and acceleration (m/s^2) of the move back
    'backoff_accel_m': 0.2,
    'release_s': 0.02,          # Time limp before holding, so the firmware's motion generator starts from the joint
    'settle_s': 0.3,            # yield: time held still before the holding current is taken as the baseline
    'baseline_s': 0.1,          # yield: time the baseline current is averaged over
    'yield_force_N': 15.0,      # yield: push (N, from the current over the baseline) that makes the joint go limp...
    'yield_persist_s': 0.2,     # ...once it lasts this long
    'yield_idle_s': 1.0,        # yield: once limp, hold again after the joint has been still this long...
    'yield_idle_vel_m': 0.005,  # ...under this speed (m/s)
    'current_signal': 'current',  # Motor status current used for the push measure
    'latch_release_s': 0.5,     # 0 turns the latch off
    'trace': 1,
    'trace_pre_s': 1.0,
    'trace_post_s': 2.0,
}

IDLE, FLOATING, RELEASING, HOLDING, YIELDING, PASSIVE = 'idle', 'floating', 'releasing', 'holding', 'yielding', 'passive'
ACTIVE = (RELEASING, HOLDING, YIELDING)  # States in which the response commands the joint
CMD_KEYS = ('mode', 'x_des', 'v_des', 'a_des', 'stiffness', 'incr_trigger')  # The motor command fields that make a motion


class ContactResponse:
    """
    joint: the PrismaticJoint
    params: the joint's guarded_contact.response params (DEFAULT_PARAMS fills in the rest)
    clock: monotonic time (s), replaceable for tests

    The joint calls check_takeover(), on_contact() and step() from step_software_guarded_contact() every control
    cycle, and allow() before each motion command.
    """
    def __init__(self, joint, params=None, clock=time.monotonic):
        self.joint = joint
        self.p = dict(DEFAULT_PARAMS)
        self.p.update(params or {})
        if self.p['type'] not in RESPONSE_TYPES:
            joint.logger.warning(f"{joint.name}: unknown guarded_contact.response.type {self.p['type']}, "
                                 f"using stop. Choose from {', '.join(RESPONSE_TYPES)}")
            self.p['type'] = 'stop'
        self.clock = clock
        self.state = IDLE
        self.sent = None  # CMD_KEYS of the last command the response gave
        self.latch_dir = 0
        self.latch_ts = 0.0
        self.trace = ContactTrace(joint.name, self.p['trace_pre_s'], self.p['trace_post_s']) if self.p['trace'] else None
        self._firmware_event = False
        self._reset_hold()
        self.status = {'type': self.p['type'], 'state': self.state, 'latched_dir': 0, 'hold_pos_m': None,
                       'push_N': 0.0, 'contacts': 0, 'yields': 0}

    @property
    def type(self):
        return self.p['type']

    def set_type(self, name):
        """Change the response type. Returns False, changing nothing, for an unknown type."""
        if name not in RESPONSE_TYPES:
            return False
        self.p['type'] = name
        self.status['type'] = name
        return True

    # ---- called by the joint ---------------------------------------------------------------------------

    def check_takeover(self):
        """
        True if the joint has been given a motion command since the response last commanded it: the response
        ends, and the joint should clear the contact so the models watch the new motion.
        """
        if self.state == IDLE or self._motion_cmd() == self.sent:
            return False
        self._set_state(IDLE)
        return True

    def on_contact(self, info):
        """
        A software model detected a contact. info: {'pos': where the contact began (m), 'direction': the travel
        direction into it (+1/-1), 'force_per_amp_N': to convert current to force}
        """
        now = self.clock()
        d = 1 if info.get('direction', 0) >= 0 else -1
        self.latch_dir, self.latch_ts = d, now
        self.n_per_A = float(info.get('force_per_amp_N') or 1.0)
        self.status['contacts'] += 1
        self.joint.enable_float()
        self._sent_now()
        if self.p['type'] == 'float':
            self._set_state(FLOATING)
        else:
            onset = info.get('pos', self.joint.status['pos'])
            self.hold_target = self._clip(onset - d * self.p['backoff_m'])
            self._set_state(RELEASING, now)
        if self.trace is not None:
            self.trace.trigger(dict(info, source='software', response=self.p['type']))

    def step(self):
        """Every control cycle, after the models have been stepped."""
        now = self.clock()
        j, ms = self.joint, self.joint.motor.status
        firmware_event = bool(ms.get('in_guarded_event'))
        if firmware_event and not self._firmware_event and self.trace is not None:
            self.trace.trigger({'source': 'model_0', 'pos': j.status['pos']})
        self._firmware_event = firmware_event

        if self.state in ACTIVE and (ms['runstop_on'] or firmware_event):
            self._set_state(PASSIVE)  # The firmware has the joint in safety mode; a motion command takes it back
        elif self.state == RELEASING and now - self.t_state >= self.p['release_s']:
            self._hold_at(self.hold_target, self.p['backoff_vel_m'], self.p['backoff_accel_m'])
        elif self.state == HOLDING and self.p['type'] == 'yield':
            self._watch_for_push(now, ms)
        elif self.state == YIELDING:
            if abs(j.status['vel']) < self.p['yield_idle_vel_m']:
                if self.still_since is None:
                    self.still_since = now
                elif now - self.still_since >= self.p['yield_idle_s']:
                    # Limp, the motion generator follows the joint, so this holds where it is without a jump
                    self._hold_at(j.status['pos'], self.p['backoff_vel_m'], self.p['backoff_accel_m'])
            else:
                self.still_since = None

        self.status['state'] = self.state
        self.status['latched_dir'] = self.latch_dir
        if self.trace is not None:
            self.trace.step(self._sample(now, ms))

    def allow(self, direction):
        """
        The latch. Call before a motion command that moves the joint in direction (+1, -1, or 0 for one that stops
        it). Returns False if the command should be refused because it drives into a contact just made.
        """
        gc = self.joint.guarded_contact
        if self.latch_dir == 0 or self.p['latch_release_s'] <= 0 or not gc.enabled or not gc.software_running:
            self.latch_dir = 0
            return True
        now = self.clock()
        if direction == self.latch_dir and now - self.latch_ts < self.p['latch_release_s']:
            self.latch_ts = now  # Commands still arriving: wait for them to stop
            return False
        self.latch_dir = 0
        return True

    def absorbs_stop(self):
        """
        True if a zero velocity command should be dropped: the response already has the joint stopped (or limp on
        purpose), and teleop sends zero velocity all the time while idle, which would otherwise end the response.
        """
        return self.state in (FLOATING, RELEASING, HOLDING, YIELDING)

    def reset(self, clear_latch=True):
        """End any response without commanding the joint (eg a routine is taking over)."""
        self._set_state(IDLE)
        if clear_latch:
            self.latch_dir = 0

    # ---- internals -------------------------------------------------------------------------------------

    def _reset_hold(self):
        self.t_state = 0.0
        self.hold_target = None
        self.n_per_A = 1.0
        self.moving = False
        self.still_since = None
        self.baseline = None
        self.baseline_samples = []
        self.over_since = None

    def _set_state(self, state, now=None):
        self.state = state
        self.t_state = self.clock() if now is None else now
        if state in (IDLE, PASSIVE):
            self.status['push_N'] = 0.0
        if state == IDLE:
            self.status['hold_pos_m'] = None

    def _motion_cmd(self):
        c = self.joint.motor._command
        return tuple(c.get(k) for k in CMD_KEYS)

    def _sent_now(self):
        self.sent = self._motion_cmd()

    def _clip(self, x):
        lo, hi = self.joint.get_soft_motion_limits()
        return min(max(x, lo), hi)

    def _hold_at(self, x_m, v_m, a_m):
        j = self.joint
        c = j.motor._command
        x_m = self._clip(x_m)
        j.motor.set_command(mode=Stepper.MODE_POS_TRAJ, x_des=j.translate_m_to_motor_rad(x_m),
                            v_des=j.translate_m_to_motor_rad(v_m), a_des=j.translate_m_to_motor_rad(a_m),
                            stiffness=1.0, i_feedforward=j.get_i_feedforward(),
                            coeff_sensitivity_pos=c.get('coeff_sensitivity_pos'), coeff_sensitivity_neg=c.get('coeff_sensitivity_neg'))
        self._sent_now()
        self.hold_target = x_m
        self.moving, self.still_since, self.baseline, self.baseline_samples, self.over_since = True, None, None, [], None
        self.status['hold_pos_m'] = x_m
        self._set_state(HOLDING)

    def _watch_for_push(self, now, ms):
        if self.moving:
            if ms['is_mg_moving']:
                return
            self.moving, self.still_since = False, now
        current = ms.get(self.p['current_signal'], ms['current'])
        if self.baseline is None:
            t = now - self.still_since
            if t >= self.p['settle_s']:
                self.baseline_samples.append(current)
            if t >= self.p['settle_s'] + self.p['baseline_s'] and self.baseline_samples:
                self.baseline = sum(self.baseline_samples) / len(self.baseline_samples)
            return
        push = (current - self.baseline) * self.n_per_A
        self.status['push_N'] = push
        if abs(push) <= self.p['yield_force_N']:
            self.over_since = None
        elif self.over_since is None:
            self.over_since = now
        elif now - self.over_since >= self.p['yield_persist_s']:
            self.joint.enable_float()
            self._sent_now()
            self.still_since = None
            self.status['yields'] += 1
            self.joint.logger.info(f"{self.joint.name.capitalize()}: pushed while holding after a guarded contact "
                                   f"({push:.0f} N). Going limp until it is still for {self.p['yield_idle_s']} s")
            self._set_state(YIELDING, now)

    def _sample(self, now, ms):
        j, c = self.joint, self.joint.motor._command
        s = {'t': now, 'pos': j.status['pos'], 'vel': j.status['vel'], 'current': ms.get('current'),
             'current_unfiltered': ms.get('current_unfiltered'), 'current_feedback': ms.get('current_feedback'),
             'mode': ms.get('mode'), 'cmd_mode': c.get('mode'), 'cmd_stiffness': c.get('stiffness'),
             'is_mg_moving': bool(ms.get('is_mg_moving')), 'model_0_event': bool(ms.get('in_guarded_event')),
             'state': self.state, 'push_N': self.status['push_N']}
        gc = j.guarded_contact
        for name in gc.software:
            m = gc.status.get(name, {})
            s.update({'predicted': m.get('current_predicted'), 'force_N': m.get('contact_force_N'),
                      'threshold_N': m.get('threshold_N'), 'monitoring': m.get('monitoring'),
                      'software_event': m.get('in_guarded_event')})
            break
        return s


class ContactTrace:
    """
    Keeps the last pre_s of samples. On trigger() it goes on recording for post_s, then saves the lot as JSON
    (in a background thread, to keep file writes out of the control loop).
    """
    def __init__(self, joint_name, pre_s, post_s, rate_hz=100.0):
        self.joint_name = joint_name
        self.pre = deque(maxlen=max(1, int(pre_s * rate_hz)))
        self.post_n = max(1, int(post_s * rate_hz))
        self.active = None
        self.remaining = 0
        self.last_path = None

    def trigger(self, info):
        info = {k: v for k, v in info.items() if isinstance(v, (int, float, str, bool, type(None)))}
        if self.active is None:
            self.active = {'joint': self.joint_name, 'time': time.strftime('%Y-%m-%d %H:%M:%S'),
                           'events': [], 'samples': list(self.pre)}
            self.remaining = self.post_n
        info['sample'] = len(self.active['samples'])  # Index of the first sample after the event
        self.active['events'].append(info)

    def step(self, sample):
        self.pre.append(sample)
        if self.active is None:
            return
        self.active['samples'].append(sample)
        self.remaining -= 1
        if self.remaining <= 0:
            trace, self.active = self.active, None
            path = os.path.join(trace_dir(), f"{self.joint_name}_contact_{hu.create_time_string('%Y%m%d-%H%M%S')}.json")
            self.last_path = path
            threading.Thread(target=_save_json, args=(path, trace), daemon=True).start()


def trace_dir():
    return os.path.join(hu.get_fleet_path(), 'log', 'guarded_contact')


def _save_json(path, data):
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as f:
            json.dump(data, f)
    except OSError:
        pass


def latest_traces(joint_name, n=1):
    """Paths of the n most recent contact traces of the joint, newest last."""
    d = trace_dir()
    if not os.path.isdir(d):
        return []
    files = sorted(f for f in os.listdir(d) if f.startswith(f'{joint_name}_contact_') and f.endswith('.json'))
    return [os.path.join(d, f) for f in files[-n:]]


def plot_traces(paths):
    """Plot contact traces (one window each): position, velocity, current, and force against the threshold."""
    import warnings
    import matplotlib
    matplotlib.use('TkAgg')  # Not Qt: opencv-python, imported by the robot code, breaks Qt windows
    warnings.filterwarnings('ignore', message='Unable to import Axes3D')  # 2D only; the system matplotlib shadows the 3D part
    import matplotlib.pyplot as plt
    state_colors = {FLOATING: 'tab:red', RELEASING: 'tab:orange', HOLDING: 'tab:green', YIELDING: 'tab:purple', PASSIVE: '0.6'}
    for path in paths:
        with open(path) as f:
            tr = json.load(f)
        S, ev = tr['samples'], tr['events']
        if not S:
            continue
        t0 = S[ev[0]['sample']]['t'] if ev and ev[0]['sample'] < len(S) else S[0]['t']
        t = [s['t'] - t0 for s in S]
        col = lambda k: [s.get(k) if s.get(k) is not None else float('nan') for s in S]
        fig, ax = plt.subplots(4, 1, sharex=True, figsize=(11, 9))
        fig.canvas.manager.set_window_title(os.path.basename(path))
        ax[0].plot(t, [p * 1000 for p in col('pos')], label='position')
        ax[0].set_ylabel('Position (mm)')
        ax[1].plot(t, [v * 1000 for v in col('vel')])
        ax[1].set_ylabel('Velocity (mm/s)')
        ax[2].plot(t, col('current'), label='current')
        ax[2].plot(t, col('current_unfiltered'), alpha=0.4, label='current unfiltered')
        ax[2].plot(t, col('predicted'), '--', label='model_1 predicted')
        ax[2].set_ylabel('Current (A)')
        ax[3].plot(t, col('force_N'), label='model_1 force estimate')
        ax[3].plot(t, col('threshold_N'), 'k:', label='threshold')
        ax[3].plot(t, [-x for x in col('threshold_N')], 'k:')
        ax[3].plot(t, col('push_N'), label='push while held')
        ax[3].set_ylabel('Force (N)')
        ax[3].set_xlabel('Time from contact (s)')
        # Shade the response states
        i0 = 0
        for i in range(1, len(S) + 1):
            if i == len(S) or S[i]['state'] != S[i0]['state']:
                c = state_colors.get(S[i0]['state'])
                if c:
                    for a in ax:
                        a.axvspan(t[i0], t[min(i, len(S) - 1)], color=c, alpha=0.12, lw=0)
                i0 = i
        for e in ev:
            if e['sample'] < len(S):
                for a in ax:
                    a.axvline(t[e['sample']], color='k', lw=0.8)
                ax[0].annotate(e.get('source', ''), (t[e['sample']], ax[0].get_ylim()[1]), fontsize=8, va='top')
        handles = [matplotlib.patches.Patch(color=c, alpha=0.3, label=s) for s, c in state_colors.items()]
        ax[0].legend(handles=handles, loc='upper right', fontsize=8, ncol=5)
        for a in ax[2:]:
            a.legend(loc='upper left', fontsize=8)
        for a in ax:
            a.grid(True)
        e0 = ev[0] if ev else {}
        fig.suptitle(f"{tr['joint']} contact {tr['time']}: {e0.get('source', '')}, response {e0.get('response', '-')}"
                     + (f", began at {e0['pos'] * 1000:.1f} mm" if isinstance(e0.get('pos'), (int, float)) else ''))
        fig.tight_layout()
    plt.show()
