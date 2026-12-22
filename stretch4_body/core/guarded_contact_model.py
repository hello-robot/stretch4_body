"""
Predictive motor current models for guarded contact detection on the prismatic joints.

A model predicts the motor current the joint should need for its present motion. Current well away
from the prediction means something is pushing on the joint.

Models are fit by REx_joint_sweep (--model_sweep then --fit_model) and saved as calibration files in
<fleet directory>/calibration_guarded_contact/<joint>_<model type>_<YYYYMMDD-HHMMSS>.json
ModelGuardedContact (guarded contact 'model_1', see core/guarded_contact.py) loads the most recent file for each joint.
"""
import glob
import json
import math
import os
import re
import time

import numpy as np

import stretch4_body.core.hello_utils as hu

CALIBRATION_DIR_NAME = 'calibration_guarded_contact'
TIMESTAMP_FORMAT = '%Y%m%d-%H%M%S'
_FILENAME_RE = re.compile(r'^(?P<joint>[a-z]+)_(?P<model_type>\w+)_(?P<timestamp>\d{8}-\d{6})\.json$')


def get_calibration_dir():
    return os.path.join(hu.get_fleet_directory(), CALIBRATION_DIR_NAME)


def save_model(model, calibration_dir=None):
    """
    Save a model dict as a new timestamped calibration file. Requires 'joint_name' and 'model_type'.
    Returns the path written.
    """
    calibration_dir = get_calibration_dir() if calibration_dir is None else calibration_dir
    os.makedirs(calibration_dir, exist_ok=True)
    timestamp = time.strftime(TIMESTAMP_FORMAT)
    path = os.path.join(calibration_dir, f"{model['joint_name']}_{model['model_type']}_{timestamp}.json")
    with open(path, 'w') as f:
        json.dump(dict(model, timestamp=timestamp), f, indent=2)
    return path


def find_latest_model_file(joint_name, calibration_dir=None):
    """
    Return the path of the most recent model file for the joint, by the timestamp in the file name.
    Return None if there is none.
    """
    calibration_dir = get_calibration_dir() if calibration_dir is None else calibration_dir
    latest = None
    for path in glob.glob(os.path.join(calibration_dir, f'{joint_name}_*.json')):
        m = _FILENAME_RE.match(os.path.basename(path))
        if m is None or m.group('joint') != joint_name:
            continue
        if latest is None or m.group('timestamp') > latest[0]:
            latest = (m.group('timestamp'), path)
    return None if latest is None else latest[1]


def load_latest_model(joint_name, calibration_dir=None):
    """
    Return (predictor, path) for the most recent model file of the joint, or (None, None) if there is none.
    Raises ValueError if the file holds a model type that is not supported.
    """
    path = find_latest_model_file(joint_name, calibration_dir)
    if path is None:
        return None, None
    with open(path, 'r') as f:
        model = json.load(f)
    model_type = model.get('model_type')
    if model_type not in MODEL_TYPES:
        raise ValueError(f'Unsupported guarded contact model type {model_type} in {path}')
    return MODEL_TYPES[model_type](model), path


class FrictionState:
    """
    Tracks which way friction is acting on a joint, as w in [0,1].
    w=1: friction fully opposes positive travel. w=0: fully opposes negative travel.
    w relaxes toward the direction of travel over a travelled distance of length_m, so it
    covers reversals, and it holds its value while the joint is stopped.

    Position changes smaller than deadband_m are ignored so that sensor noise on a stopped
    joint does not erode the state.

    uncertainty is 1 when the state is unknown (at startup) and falls toward 0 as the joint travels.
    """
    def __init__(self, length_m, deadband_m=0.00002, w=None):
        self.length_m = length_m
        self.deadband_m = deadband_m
        self.reset(w)

    def reset(self, w=None):
        """w: known initial state. None if not known."""
        self.w = 0.5 if w is None else w
        self.uncertainty = 1.0 if w is None else 0.0
        self.x_ref = None

    def step(self, pos):
        if self.x_ref is None:
            self.x_ref = pos
            return self.w
        dx = pos - self.x_ref
        if abs(dx) > self.deadband_m:
            # Take up the deadband, then travel the rest
            travel = abs(dx) - self.deadband_m
            self.x_ref = pos - math.copysign(self.deadband_m, dx)
            decay = math.exp(-travel / self.length_m)
            target = 1.0 if dx > 0 else 0.0
            self.w = target + (self.w - target) * decay
            self.uncertainty *= decay
        return self.w


class SignalFilter:
    """
    First order low pass filter for the current signal, applied the same way when fitting and when monitoring.
    cutoff_hz <= 0 passes the signal through. dt comes from timestamps (s); a gap of over 1 s or a timestamp
    going backwards restarts the filter at the new sample.
    """
    def __init__(self, cutoff_hz):
        self.cutoff_hz = cutoff_hz or 0.0
        self.reset()

    def reset(self):
        self.y = None
        self.ts = None

    def step(self, x, ts):
        if self.cutoff_hz <= 0:
            return x
        if self.y is None or self.ts is None or not 0.0 <= ts - self.ts <= 1.0:
            self.y = x
        else:
            a = np.exp(-2.0 * np.pi * self.cutoff_hz * (ts - self.ts))
            self.y = a * self.y + (1.0 - a) * x
        self.ts = ts
        return self.y

    def filter_series(self, x, ts):
        """Filter a whole series from a fresh state."""
        self.reset()
        return np.array([self.step(xi, ti) for xi, ti in zip(x, ts)])


class FrictionStateTableModel:
    """
    Model type 'fstate_table'.
    For each direction of travel: current = const + coeff_vel*|vel| + table(pos).
    The two directions are blended by a FrictionState, which covers reversals, starts, stops and holding.
    """
    MODEL_TYPE = 'fstate_table'

    def __init__(self, model):
        self.model = model
        self.bin_centers = np.array(model['bin_centers_m'])
        self.directions = {}
        for d in ('pos', 'neg'):
            md = model['directions'][d]
            self.directions[d] = (md['coeff_const_A'], md['coeff_vel_A_per_mps'], np.array(md['table_A']))
        self.max_vel_fit = model.get('max_vel_fit_mps')  # Fastest motion in the fit data
        # Stepper status field the model was fit on:
        #  'current': the firmware's low pass filtered total current (also models made before there was a choice)
        #  'current_unfiltered': the total current command with no filter lag
        #  'current_feedback': the PID part only, what is left after the firmware's feedforward
        self.current_signal = model.get('current_signal', 'current')
        self.signal_filter_hz = model.get('signal_filter_hz', 0.0)  # Low pass on that signal before comparing, see SignalFilter
        # Total motor current when cruising in each direction. It says whether the motor drives the load or
        # the load drives the motor, which a model of the feedback current alone can not.
        self.total_const = {d: model['directions'][d].get('total_const_A', model['directions'][d]['coeff_const_A'])
                            for d in ('pos', 'neg')}
        self.friction_state = FrictionState(model['friction_length_m'], model.get('friction_deadband_m', 0.00002))
        # Largest sustained current error seen in calibration, by distance travelled since the motion started
        noise = model.get('noise')
        self.noise_edges = None if noise is None else np.array(noise['dist_edges_m'])
        self.noise_A = None if noise is None else {d: np.array(noise[d]) for d in ('pos', 'neg')}

    def has_noise(self):
        return self.noise_edges is not None

    def noise(self, travel_dir, dist_since_start_m):
        """
        Largest current error (A) sustained over the persistence window in calibration, for normal motion
        in travel_dir after travelling dist_since_start_m since the motion started.
        """
        i = int(np.searchsorted(self.noise_edges, dist_since_start_m, side='right')) - 1
        return float(self.noise_A['pos' if travel_dir > 0 else 'neg'][max(0, min(i, len(self.noise_edges) - 1))])

    def reset(self, w=None):
        self.friction_state.reset(w)

    def is_ready(self):
        """False until the joint has travelled far enough for the friction state to be known."""
        return self.friction_state.uncertainty < 0.02

    def travel_direction(self):
        """+1 if the joint is (or was last) moving in the positive direction, else -1."""
        return 1 if self.friction_state.w >= 0.5 else -1

    def total_current(self, travel_dir):
        """Typical total motor current (A) when moving in travel_dir (+1 / -1)."""
        return self.total_const['pos' if travel_dir > 0 else 'neg']

    def predict_direction(self, d, pos, vel):
        const, coeff_vel, table = self.directions[d]
        return const + coeff_vel * abs(vel) + float(np.interp(pos, self.bin_centers, table))

    def step(self, pos, vel):
        """Call once per control cycle with the joint position (m) and velocity (m/s). Returns predicted current (A)."""
        w = self.friction_state.step(pos)
        i_neg = self.predict_direction('neg', pos, vel)
        return i_neg + w * (self.predict_direction('pos', pos, vel) - i_neg)


def contact_force_per_amp(total_A, travel_dir, force_per_amp_N, efficiency):
    """
    Return the contact force (N) per amp of current error from prediction, for a joint moving in travel_dir (+1 / -1).

    A drive with efficiency eta loses force to friction that grows with its load. When the motor drives the load
    (motor force along the direction of travel, eg lift going up) an extra contact force F needs F/eta more motor
    force, so 1 A of error is eta*force_per_amp_N newtons. When the load drives the motor (motor force against the
    direction of travel, eg lift going down, holding back gravity) F needs only eta*F, so 1 A is force_per_amp_N/eta.

    total_A: total motor current expected for this motion (A); only its sign against travel_dir matters
    force_per_amp_N: motor force at the joint per amp with no losses (N/A)
    """
    motoring = total_A * travel_dir > 0
    return force_per_amp_N * efficiency if motoring else force_per_amp_N / efficiency


NOISE_DIST_EDGES_M = [0.0, 0.0005, 0.001, 0.002, 0.003, 0.005, 0.0075, 0.01, 0.015, 0.02, 0.03, 0.05]


def sustained_error(residual_A, sustained_ok, persistence_samples):
    """
    Per sample, the smallest |current error| over it and the persistence_samples-1 before it: a monitor with that
    persistence trips at a sample only if its threshold is below this. NaN where sustained_ok is False.
    sustained_ok: True if the sample and the persistence_samples-1 before it are in the same checked motion.
    """
    r = np.abs(np.asarray(residual_A))
    out = np.full(len(r), np.nan)
    for i in range(persistence_samples - 1, len(r)):
        if sustained_ok[i]:
            out[i] = r[i - persistence_samples + 1:i + 1].min()
    return out


def noise_envelope(sustained_A, travel_dir, dist_since_start_m, dist_edges_m=NOISE_DIST_EDGES_M):
    """
    Largest sustained current error per travel direction and distance-since-start bin: the threshold below which
    a monitor would have tripped on this data. Returns {'pos': [...], 'neg': [...]}, one value per bin,
    made non-increasing with distance. A bin with no data takes the value of the bin before it.
    """
    sustained_A = np.asarray(sustained_A)
    which = np.searchsorted(dist_edges_m, dist_since_start_m, side='right') - 1
    out = {}
    for d, name in ((1, 'pos'), (-1, 'neg')):
        env = np.zeros(len(dist_edges_m))
        for b in range(len(dist_edges_m)):
            m = (which == b) & (np.asarray(travel_dir) == d) & ~np.isnan(sustained_A)
            if m.any():
                env[b] = sustained_A[m].max()
            elif b > 0:
                env[b] = env[b - 1]
        # Non-increasing: noise near the start of motion is never less than further along
        out[name] = [float(x) for x in np.maximum.accumulate(env[::-1])[::-1]]
    return out


def motion_tracks(pos, checked, persistence_samples):
    """
    For a time series of one joint, return per sample (dist_since_start_m, sustained_ok) as the monitor sees them:
    a motion starts where checked goes from False to True, at the position of that sample.
    """
    n = len(pos)
    dist = np.zeros(n)
    sustained_ok = np.zeros(n, dtype=bool)
    x_start = None
    run = 0
    for i in range(n):
        if checked[i]:
            if x_start is None:
                x_start = pos[i]
                run = 0
            run += 1
            dist[i] = abs(pos[i] - x_start)
            sustained_ok[i] = run >= persistence_samples
        else:
            x_start = None
    return dist, sustained_ok


MODEL_TYPES = {FrictionStateTableModel.MODEL_TYPE: FrictionStateTableModel}


class GuardedContactMonitor:
    """
    Watches one prismatic joint. Compares its motor current to a model prediction, converts the error
    to an estimated contact force, and reports a contact once that force has been over the threshold
    for persistence_samples cycles.

    The threshold is: noise_margin * (model noise, as force) + extra_N
      model noise: the largest current error the calibration data sustained for persistence_samples, for the
                   present travel direction and distance travelled since the motion started (larger at the
                   start of a motion, where breakaway and controller transients are)
      extra_N: added force, eg from the sensitivity setting
    A motion starts each time checking begins (eg a new command, or a restart after a contact).

    drive: {'force_per_amp_N': motor force per amp with no losses (N/A), 'efficiency': drive efficiency (0-1]}
    fallback_noise_A: noise to use if the model has none (older model files)
    """
    def __init__(self, predictor, persistence_samples, drive, noise_margin=1.0, fallback_noise_A=0.0):
        self.predictor = predictor
        self.persistence_samples = persistence_samples
        self.drive = drive
        self.noise_margin = noise_margin
        self.fallback_noise_A = fallback_noise_A
        self.n_over = 0
        self.x_start = None
        self.onset_pos = None  # Position at the first sample of the latest run over the threshold: where the contact began
        self.onset_dir = 0  # Travel direction then
        self.signal_filter = SignalFilter(predictor.signal_filter_hz)
        self.status = {'in_guarded_event': False, 'guarded_events': 0, 'monitoring': False,
                       'current_predicted': 0.0, 'current_residual': 0.0, 'contact_force_N': 0.0,
                       'threshold_N': 0.0, 'threshold_A': 0.0, 'dist_since_start_m': 0.0, 'model_file': ''}

    def reset(self):
        self.predictor.reset()
        self.signal_filter.reset()
        self.n_over = 0
        self.x_start = None
        self.status['monitoring'] = False

    def noise_A(self, travel_dir, dist_since_start_m):
        if self.predictor.has_noise():
            return self.predictor.noise(travel_dir, dist_since_start_m)
        return self.fallback_noise_A

    def step(self, pos, vel, current, extra_N, check, ts=None):
        """
        Call every control cycle so the predictor tracks the joint.
        extra_N: force added to the noise threshold (N)
        check: False when the comparison should be skipped this cycle (not moving, guarded mode off, ...)
        ts: timestamp of the sample (s), for the signal filter when the model has one
        Returns True on the cycle a new contact is detected.
        """
        if ts is not None:
            current = self.signal_filter.step(current, ts)
        predicted = self.predictor.step(pos, vel)
        residual = current - predicted
        travel_dir = self.predictor.travel_direction()
        n_per_A = contact_force_per_amp(self.predictor.total_current(travel_dir), travel_dir,
                                            self.drive['force_per_amp_N'], self.drive['efficiency'])
        force = residual * n_per_A
        check = check and self.predictor.is_ready()
        if not check:
            self.x_start = None
        elif self.x_start is None:
            self.x_start = pos  # A new motion
        dist = 0.0 if self.x_start is None else abs(pos - self.x_start)
        threshold_N = self.noise_margin * self.noise_A(travel_dir, dist) * n_per_A + extra_N

        self.status['current_predicted'] = predicted
        self.status['current_residual'] = residual
        self.status['contact_force_N'] = force
        self.status['threshold_N'] = threshold_N
        self.status['threshold_A'] = threshold_N / n_per_A
        self.status['dist_since_start_m'] = dist
        self.status['monitoring'] = check
        if not check or abs(force) <= threshold_N:
            self.n_over = 0
            return False
        self.n_over += 1
        if self.n_over == 1:
            self.onset_pos, self.onset_dir = pos, travel_dir
        return self.n_over == self.persistence_samples


class ModelGuardedContact:
    """
    Guarded contact 'model_1': the joint's motor current is compared to a calibrated model of the current
    its present motion needs (FrictionStateTableModel, fit by REx_joint_sweep). See GuardedContactMonitor.

    It runs in software, so only where something steps it every control cycle at the rate it was calibrated
    for: under stretch_body_server, SentryGuardedContactModel calls PrismaticJoint.step_software_guarded_contact().
    It does no I/O. The joint acts on a contact (see core/contact_response.py).

    params: the joint's guarded_contact.model_1 params
        very_low_strength / low_strength / medium_strength / high_strength: {'extra_N': force added to the noise threshold (N)}
            A level without params uses the next stronger one
        noise_margin, fallback_noise_A, persistence_samples, overspeed_thresh_N_per_mps, drive: see robot_params_SE4.py

    A contact holds (in_event), and nothing more is checked, until the joint clears it (clear_event()) when it is
    given a new motion command.
    """
    name = 'model_1'

    def __init__(self, joint_name, params, logger=None):
        from stretch4_body.core.stepper import Stepper
        self.motion_modes = (Stepper.MODE_POS_TRAJ, Stepper.MODE_POS_TRAJ_INCR, Stepper.MODE_VEL_TRAJ,
                             Stepper.MODE_POS_TRAJ_WAYPOINT, Stepper.MODE_POS_PID, Stepper.MODE_VEL_PID)
        self.joint_name = joint_name
        self.params = params or {}
        self.logger = logger
        self.levels = {k: v for k, v in self.params.items() if k.endswith('_strength') and isinstance(v, dict)}
        self.level = None
        self.extra_N = 0.0
        self.monitor = None
        self.in_event = False
        self.n_events = 0

    def _log(self, level, msg):
        if self.logger is not None:
            getattr(self.logger, level)(msg)

    def load(self, calibration_dir=None):
        """Load the joint's most recent model. Returns False, so the model does not run, if there is none."""
        p = self.params
        try:
            predictor, path = load_latest_model(self.joint_name, calibration_dir)
        except (ValueError, KeyError, OSError) as e:
            self._log('warning', f'{self.joint_name} guarded contact model_1: could not load a model: {e}')
            return False
        if predictor is None:
            self._log('warning', f'{self.joint_name} guarded contact model_1: no model in {calibration_dir or get_calibration_dir()}. '
                                 f'Run REx_joint_sweep --model_sweep and --fit_model to make one.')
            return False
        persistence = p.get('persistence_samples', 5)
        if not predictor.has_noise():
            self._log('warning', f'{self.joint_name} guarded contact model_1: {path} has no noise calibration. '
                                 f'Using {p.get("fallback_noise_A", 0.6)} A.')
        elif predictor.model.get('persistence_samples', persistence) != persistence:
            self._log('warning', f'{self.joint_name} guarded contact model_1: {path} noise was calibrated for '
                                 f'persistence_samples={predictor.model["persistence_samples"]}, but it is {persistence}.')
        drive = p.get('drive', {'force_per_amp_N': 1.0, 'efficiency': 1.0})
        self.monitor = GuardedContactMonitor(predictor, persistence, drive, p.get('noise_margin', 1.0), p.get('fallback_noise_A', 0.0))
        self.monitor.status['model_file'] = path
        self._log('info', f'{self.joint_name} guarded contact model_1: {path} (on {predictor.current_signal})')
        return True

    @property
    def available(self):
        return self.monitor is not None

    def set_level(self, name):
        """Select a strength level. Returns False, leaving the present one, if this model has no such level."""
        from stretch4_body.core.guarded_contact_names import level_with_fallback
        lv = self.levels.get(level_with_fallback(name, self.levels))
        if lv is None:
            return False
        self.level = name
        self.extra_N = float(lv.get('extra_N', 0.0))
        return True

    def reset(self):
        """Forget the motion in progress and any contact, eg after the joint moved without being watched."""
        self.in_event = False
        if self.monitor is not None:
            self.monitor.reset()

    def extra_force(self, vel):
        extra = self.extra_N
        # The model is not calibrated above the fastest motion it was fit to. Loosen as speed goes past it.
        max_vel_fit = self.monitor.predictor.max_vel_fit
        if max_vel_fit is not None:
            extra += self.params.get('overspeed_thresh_N_per_mps', 0.0) * max(0.0, abs(vel) - max_vel_fit)
        return extra

    def step(self, enabled, motor, pos, vel):
        """
        Call every control cycle with the joint's latest status, so the predictor tracks the joint.
        enabled: the joint's guarded contact switch
        Returns True on the cycle a new contact is detected.
        """
        if self.monitor is None:
            return False
        ms = motor.status
        check = (enabled and motor.hw_valid and ms['pos_calibrated'] and not ms['runstop_on']
                 and not ms['in_guarded_event'] and not self.in_event
                 and ms['mode'] in self.motion_modes and ms['is_mg_moving'])
        current = ms.get(self.monitor.predictor.current_signal, ms['current'])  # Same signal the model was fit on
        if self.monitor.step(pos, vel, current, self.extra_force(vel), check, ts=ms['timestamp']):
            self.in_event = True
            self.n_events += 1
            self.monitor.status['last_current_A'] = current
            return True
        return False

    def clear_event(self):
        """End the contact, so the next motion is checked."""
        self.in_event = False

    def contact_info(self):
        """Where the latest contact began, for the joint's contact response (ContactResponse.on_contact)."""
        m = self.monitor
        return {'pos': m.onset_pos, 'direction': m.onset_dir, 'force_per_amp_N': m.drive['force_per_amp_N'],
                'force_N': m.status['contact_force_N'], 'threshold_N': m.status['threshold_N'], 'model': self.name}

    def describe_contact(self):
        m = self.monitor.status
        return (f"{m['dist_since_start_m']*1000:.1f} mm into the motion. Estimated force {m['contact_force_N']:.1f} N "
                f"(threshold {m['threshold_N']:.1f} N, {self.level}). Current {m['last_current_A']:.2f} A "
                f"({self.monitor.predictor.current_signal}), expected {m['current_predicted']:.2f} +/- {m['threshold_A']:.2f} A")

    def get_status(self):
        s = dict(self.monitor.status) if self.monitor is not None else {}
        s.update({'available': self.available, 'level': self.level, 'extra_N': self.extra_N,
                  'in_guarded_event': self.in_event, 'guarded_events': self.n_events})
        return s
