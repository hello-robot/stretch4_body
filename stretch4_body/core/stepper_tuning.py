"""
Stepper joint controller tuning: the test motions, the measures of ringing, tracking and settling, the comparison
of gain sets and saving the chosen gains. Used by REx_stepper_ctrl_tuning (and the test motions by REx_joint_sweep).

The device is a PrismaticJoint (lift or arm). Every function here talks to it from the calling thread only.
"""
import copy
import json
import os
import time

import numpy as np

import stretch4_body.core.hello_utils as hu


STROKE_LOG_KEYS = ['ts', 'pos', 'vel', 'current', 'current_unfiltered', 'current_feedforward', 'current_feedback', 'err', 'voltage', 'temperature', 'mg_moving', 'mg_accel', 'dir', 'sweep']

def run_strokes(device, x_start, x_end, v_des, a_des, n_cycle, rate_hz=None, on_sample=None):
    """
    Run n_cycle full cycles: x_start -> x_end -> x_start, logging one sample per loop.
    A stroke ends (and the joint reverses) only once the trajectory has finished and the
    joint is within tol_m of the stroke end, so each stroke covers the full commanded range.
    Each sample is tagged with its stroke index ('sweep') and direction ('dir', True = positive).
    The motion command is sent once per stroke so the trajectory is not disturbed mid-stroke.
    rate_hz: loop rate to hold (None = run as fast as the loop allows)
    on_sample: optional callback(log) run after every sample (eg live plotting)
    Returns a dict of per-sample lists, see STROKE_LOG_KEYS.
    """
    tol_m = 0.005  # How close to the stroke end counts as arrived
    stall_timeout_s = 2.0  # Reverse anyway if motion has stopped short of the end this long
    n_stroke = 2 * n_cycle
    stroke = 0
    dir_pos = True
    target = x_end
    ts_stalled = None
    send_cmd = True
    period = 1.0 / rate_hz if rate_hz else None

    device.move_to(x_m=x_start)
    device.push_command()
    device.pull_status()
    while abs(device.status['pos']-x_start) > tol_m:
        device.pull_status()
    time.sleep(0.5)

    log = {k: [] for k in STROKE_LOG_KEYS}
    ts_start = time.time()
    t_next = ts_start

    print(f'Cycle 1/{n_cycle}: positive stroke')
    while stroke < n_stroke:
        if send_cmd:
            device.move_to(x_m=target, v_m=v_des, a_m=a_des)
            device.push_command()
            send_cmd = False

        device.pull_status()
        m = device.motor.status
        log['ts'].append(time.time()-ts_start)
        log['pos'].append(device.status['pos'])
        log['vel'].append(device.status['vel'])
        log['current'].append(m['current'])
        log['current_unfiltered'].append(m['current_unfiltered'])
        log['current_feedforward'].append(m['current_feedforward'])
        log['current_feedback'].append(m['current_feedback'])
        log['err'].append(m['err'])
        log['voltage'].append(m['voltage'])
        log['temperature'].append(m['temperature'])
        log['mg_moving'].append(bool(m['is_mg_moving']))
        log['mg_accel'].append(bool(m['is_mg_accelerating']))
        log['dir'].append(dir_pos)
        log['sweep'].append(stroke)

        if on_sample is not None:
            on_sample(log)

        mg_done = not m['is_mg_moving']
        at_target = abs(device.status['pos'] - target) < tol_m
        stalled = False
        if mg_done and not at_target:
            if ts_stalled is None:
                ts_stalled = time.time()
            stalled = time.time() - ts_stalled > stall_timeout_s
        else:
            ts_stalled = None

        if mg_done and (at_target or stalled):
            if stalled:
                print(f'Warning: stroke {stroke} stopped at {device.status["pos"]:.4f} m, short of target {target:.4f} m')
            ts_stalled = None
            stroke = stroke + 1
            dir_pos = not dir_pos
            target = x_end if dir_pos else x_start
            send_cmd = True
            if stroke < n_stroke:
                print(f'Cycle {stroke // 2 + 1}/{n_cycle}: {"positive" if dir_pos else "negative"} stroke')

        if period is not None:
            t_next += period
            dt = t_next - time.time()
            if dt > 0:
                time.sleep(dt)
            else:
                t_next = time.time()  # Running behind, do not try to catch up
    return log


JOG_PROFILES = ['slow', 'default', 'fast']  # From the joint's motion params
JOG_LENGTHS_M = [0.005, 0.01, 0.02, 0.05, 0.1]
JOG_DWELL_S = [0.1, 0.5, 1.0, 2.0]
JOG_SAFETY_EVERY = 4  # Every Nth move starts from safety mode, as after a guarded contact
JOG_LOG_KEYS = STROKE_LOG_KEYS + ['v_des', 'a_des']

def _append_status(device, log, ts_start, dir_pos, index, v_des, a_des):
    """Pull the joint's status and append one sample to a JOG_LOG_KEYS log."""
    device.pull_status()
    m = device.motor.status
    log['ts'].append(time.time() - ts_start)
    log['pos'].append(device.status['pos'])
    log['vel'].append(device.status['vel'])
    log['current'].append(m['current'])
    log['current_unfiltered'].append(m['current_unfiltered'])
    log['current_feedforward'].append(m['current_feedforward'])
    log['current_feedback'].append(m['current_feedback'])
    log['err'].append(m['err'])
    log['voltage'].append(m['voltage'])
    log['temperature'].append(m['temperature'])
    log['mg_moving'].append(bool(m['is_mg_moving']))
    log['mg_accel'].append(bool(m['is_mg_accelerating']))
    log['dir'].append(dir_pos)
    log['sweep'].append(index)
    log['v_des'].append(v_des)
    log['a_des'].append(a_des)

def run_jog(device, n_moves, rate_hz, x_range, seed=0, on_sample=None):
    """
    Log n_moves short moves with random length, direction, speed profile and dwell, in the middle 70% of travel.
    Every JOG_SAFETY_EVERY-th move starts after 1 s in safety mode. 'sweep' is the move index and 'dir' its direction.
    x_range: (bottom, top) of the joint's travel used for testing (m). The moves stay in its middle 70%.
    """
    rng = np.random.default_rng(seed)
    xbottom, xtop = x_range
    span = xtop - xbottom
    region = (xbottom + 0.15 * span, xtop - 0.15 * span)
    log = {k: [] for k in JOG_LOG_KEYS}
    period = 1.0 / rate_hz
    ts_start = time.time()
    t_next = [ts_start]
    move = {'i': 0, 'dir': True, 'v': 0.0, 'a': 0.0}

    def sample():
        _append_status(device, log, ts_start, move['dir'], move['i'], move['v'], move['a'])
        if on_sample is not None:
            on_sample(log)
        t_next[0] += period
        dt = t_next[0] - time.time()
        if dt > 0:
            time.sleep(dt)
        else:
            t_next[0] = time.time()

    def run_move(x, v_m=None, a_m=None):
        device.move_to(x, v_m=v_m, a_m=a_m)
        device.push_command()
        t0 = time.time()
        while True:
            sample()
            if time.time() - t0 > 0.2 and not device.motor.status['is_mg_moving']:
                break
            if time.time() - t0 > 20.0:
                break

    move['dir'] = True
    run_move(0.5 * (region[0] + region[1]))
    for i in range(n_moves):
        if i % JOG_SAFETY_EVERY == JOG_SAFETY_EVERY - 1:
            device.motor.enable_safety()
            device.push_command()
            dwell = 1.0
        else:
            dwell = float(rng.choice(JOG_DWELL_S))
        t0 = time.time()
        while time.time() - t0 < dwell:
            sample()
        p = device.params['motion'][str(rng.choice(JOG_PROFILES))]
        length = float(rng.choice(JOG_LENGTHS_M))
        x = device.status['pos']
        d = 1 if rng.random() < 0.5 else -1
        if not region[0] <= x + d * length <= region[1]:
            d = -d
        move.update(i=i + 1, dir=d > 0, v=p['vel_m'], a=p['accel_m'])
        run_move(x + d * length, p['vel_m'], p['accel_m'])
        if (i + 1) % 10 == 0:
            print(f'Jog move {i+1}/{n_moves}')
    return log


def reversal_targets(x_range, n_points):
    """
    Targets for run_path that show how a telescoping joint's current depends on the path it took, not only its
    position: which link slides depends on where every link is, and that is only known at either end of travel.
      outward ladder: from fully in, out to each of n_points reversal positions and back fully in
      inward ladder:  from fully out, in to each reversal position and back fully out
      nested loops:   strokes between interior positions, where the link positions come from the motion before
    Returns (targets, kinds): kinds[i] names the part of the path that the move to targets[i] belongs to.
    Starts from fully in (the caller moves there first).
    """
    xbottom, xtop = x_range
    span = xtop - xbottom
    r = [xbottom + span * (k + 1) / (n_points + 1) for k in range(n_points)]
    targets, kinds = [], []
    for x in r:
        targets += [x, xbottom]
        kinds += ['outward', 'outward']
    targets.append(xtop)
    kinds.append('to_top')
    for x in reversed(r):
        targets += [x, xtop]
        kinds += ['inward', 'inward']
    # Nested loops, entered from fully out: shrinking, then growing, around the middle
    mid = 0.5 * (xbottom + xtop)
    for h in (0.3, 0.15, 0.05, 0.15, 0.3):
        targets += [mid - h * span, mid + h * span]
        kinds += ['nested', 'nested']
    targets.append(xbottom)
    kinds.append('to_bottom')
    return targets, kinds


def run_path(device, targets, v_des, a_des, rate_hz, dwell_s=0.3, on_sample=None):
    """
    Move through targets in order at one speed profile, logging every sample (JOG_LOG_KEYS), with a short dwell
    at each target. 'sweep' is the index of the move (the target it heads for) and 'dir' its direction.
    """
    log = {k: [] for k in JOG_LOG_KEYS}
    period = 1.0 / rate_hz
    ts_start = time.time()
    t_next = ts_start
    for i, x in enumerate(targets):
        device.pull_status()
        dir_pos = x > device.status['pos']
        device.move_to(x, v_m=v_des, a_m=a_des)
        device.push_command()
        t0 = time.time()
        t_done = None  # When the trajectory finished; dwell_s after it, the next move starts
        while t_done is None or time.time() - t_done < dwell_s:
            _append_status(device, log, ts_start, dir_pos, i, v_des, a_des)
            if on_sample is not None:
                on_sample(log)
            t_next += period
            dt = t_next - time.time()
            if dt > 0:
                time.sleep(dt)
            else:
                t_next = time.time()
            if t_done is None and time.time() - t0 > 0.2 and not device.motor.status['is_mg_moving']:
                t_done = time.time()
            if t_done is None and time.time() - t0 > 30.0:
                print(f'Warning: move {i} to {x:.3f} m did not finish')
                t_done = time.time()
        if (i + 1) % 10 == 0:
            print(f'Path move {i+1}/{len(targets)}')
    return log


TUNE_PROFILES = [(0.1, 0.5), (0.3, 0.5)]  # (v m/s, a m/s^2): one full cycle each per gain set
TUNE_ABORT_ERR_M = 0.005     # Abort a gain set if the tracking error passes this
TUNE_ABORT_FB_A = 2.5        # ... or the feedback current stays over this
TUNE_RING_BAND_HZ = (4.0, 15.0)  # Band for the ringing measure: above the position ripple, below the logging Nyquist
# A gain set is only recommended if it stays inside these limits...
TUNE_LIMIT_MAX_ERR_MM = 2.0     # largest tracking error while moving
TUNE_LIMIT_OVERSHOOT_MM = 0.3   # worst overshoot past a jog target
TUNE_LIMIT_REST_SHORT_MM = 0.2  # mean distance a jog stops short of (or past) its target
# ...and lowers the worst-case ringing by more than this against the current gains (about the run-to-run spread)
TUNE_MIN_RING_GAIN_A = 0.03

class TuneAbort(Exception):
    pass

def parse_gain_set(text, gains):
    out = {}
    for item in text.split(','):
        k, v = item.split('=')
        k = k.strip()
        if k not in gains:
            raise ValueError(f"Unknown gain '{k}'")
        out[k] = float(v)
    return out


def tune_metrics(log, m_per_rad, rate_hz):
    """Ringing, tracking and settling measures from one gain set's sweep and jog logs."""
    L = {k: np.array(v) for k, v in log.items()}
    out = {}
    prof, mv, acc = L['profile'], L['mg_moving'].astype(bool), L['mg_accel'].astype(bool)
    errmm = L['err'] * m_per_rad * 1000
    fb = L['current_feedback']
    for pi, (v, _) in enumerate(TUNE_PROFILES):
        for d, dn in ((True, 'up'), (False, 'dn')):
            idx = np.where((prof == pi) & mv & ~acc & (L['dir'] == d))[0]
            if len(idx) < 64:
                continue
            runs = np.split(idx, np.where(np.diff(idx) > 1)[0] + 1)
            r = max(runs, key=len)
            x = fb[r] - fb[r].mean()
            f = np.fft.rfftfreq(len(x), 1.0 / rate_hz)
            P = np.abs(np.fft.rfft(x * np.hanning(len(x)))) ** 2
            band = (f >= TUNE_RING_BAND_HZ[0]) & (f < TUNE_RING_BAND_HZ[1])
            out[f'ring_{v}_{dn}'] = float(np.std(x) * np.sqrt(P[band].sum() / P[1:].sum()))
            out[f'peak_{v}_{dn}'] = float(f[band][np.argmax(P[band])])
            out[f'err_{v}_{dn}'] = float(np.mean(errmm[r]))
    out['max_err_mm'] = float(np.max(np.abs(errmm[mv]))) if mv.any() else np.nan
    # Jog moves: after the motion generator stops, signed so that + means short of the target
    short, over, hold = [], [], {True: [], False: []}
    jog = prof < 0
    for i in np.unique(L['sweep'][jog]):
        idx = np.where(jog & (L['sweep'] == i))[0]
        stop = idx[~mv[idx]]
        stop = stop[stop > idx[mv[idx]].max()] if mv[idx].any() else []
        if len(stop) < 10:
            continue
        sgn = 1.0 if L['dir'][idx[0]] else -1.0
        se = sgn * errmm[stop]
        over.append(max(0.0, -se[:int(0.5 * rate_hz)].min()))
        short.append(float(np.mean(se[-5:])))
        hold[bool(L['dir'][idx[0]])].append(float(np.mean(L['current'][stop[-5:]])))
    out['rest_short_mm'] = float(np.mean(short)) if short else np.nan
    out['overshoot_mm'] = float(np.max(over)) if over else np.nan
    out['hold_gap_A'] = float(np.mean(hold[True]) - np.mean(hold[False])) if hold[True] and hold[False] else np.nan
    return out


def worst_ring(m):
    """The largest ringing over speeds and directions: the contact threshold has to clear the noisiest case."""
    r = [v for k, v in m.items() if k.startswith('ring_') and np.isfinite(v)]
    return max(r) if r else np.nan

def recommend_gain_set(results):
    """
    Pick the gain set to recommend, by fixed rules, and print why. Returns its index into results, or None
    to keep the current gains.
    A set qualifies if it finished and stays inside the TUNE_LIMIT_* limits. Of those, the one with the lowest
    worst-case ringing wins, but only if it beats the current gains by more than TUNE_MIN_RING_GAIN_A.
    """
    print(f"\nRecommendation rules: stay inside max err {TUNE_LIMIT_MAX_ERR_MM:g} mm, overshoot {TUNE_LIMIT_OVERSHOOT_MM:g} mm "
          f"and rest short {TUNE_LIMIT_REST_SHORT_MM:g} mm; then lowest worst-case ringing, if it beats the current gains "
          f"by more than {TUNE_MIN_RING_GAIN_A:g} A.")
    base = next((i for i, r in enumerate(results) if r['is_current'] and 'aborted' not in r['metrics']), None)
    ok = []
    for i, res in enumerate(results):
        m = res['metrics']
        if 'aborted' in m:
            continue
        why = []
        if not m.get('max_err_mm', np.inf) <= TUNE_LIMIT_MAX_ERR_MM:
            why.append(f"max err {m.get('max_err_mm', np.nan):.2f} mm")
        if not m.get('overshoot_mm', np.inf) <= TUNE_LIMIT_OVERSHOOT_MM:
            why.append(f"overshoot {m.get('overshoot_mm', np.nan):.2f} mm")
        if not abs(m.get('rest_short_mm', np.inf)) <= TUNE_LIMIT_REST_SHORT_MM:
            why.append(f"rest short {m.get('rest_short_mm', np.nan):+.2f} mm")
        if why and not res['is_current']:
            print(f"  #{i+1} {res['label']}: out, {', '.join(why)}")
        elif np.isfinite(worst_ring(m)):
            ok.append(i)
    if not ok:
        print("  No gain set qualified. Keep the current gains.")
        return None
    best = min(ok, key=lambda i: worst_ring(results[i]['metrics']))
    wb = worst_ring(results[best]['metrics'])
    if base is None:
        print(f"  The current gains were not measured, so nothing is recommended. Lowest ringing: #{best+1} {results[best]['label']} ({wb:.3f} A).")
        return None
    w0 = worst_ring(results[base]['metrics'])
    if best == base or w0 - wb <= TUNE_MIN_RING_GAIN_A:
        print(f"  Keep the current gains: worst ringing {w0:.3f} A; the best other set (#{best+1} {results[best]['label']}, "
              f"{wb:.3f} A) is not clearly better." if best != base else f"  Keep the current gains: worst ringing {w0:.3f} A is already the lowest.")
        return None
    print(f"  Recommended: #{best+1} {results[best]['label']}, worst ringing {wb:.3f} A against {w0:.3f} A with the current gains.")
    return best


def prompt_save_gains(motor_name, results, best, ask=input):
    """Offer to write a gain set under <motor_name>: gains: in stretch_user_params.yaml."""
    if best is None:
        ans = ask(f"\nSave a row's gains to {motor_name} in stretch_user_params.yaml? [row number, or Enter to skip] ").strip().lower()
    else:
        ans = ask(f"\nSave #{best+1} ({results[best]['label']}) to {motor_name} in stretch_user_params.yaml? "
                    f"[y/N, or a row number to save that row instead] ").strip().lower()
    if ans in ('y', 'yes') and best is not None:
        pick = best
    elif ans.isdigit() and 1 <= int(ans) <= len(results):
        pick = int(ans) - 1
    else:
        print("Nothing saved.")
        return
    res = results[pick]
    if 'aborted' in res['metrics']:
        print(f"#{pick+1} was abandoned. Nothing saved.")
        return
    if res['is_current']:
        print("Those are the current gains. Nothing to save.")
        return
    for line in save_gains(motor_name, res['gains']):
        print(line)
    print("Saved. Restart stretch_body_server (or any running program) to use them.")


def make_guard(device):
    """
    An on_sample callback for the test motions that abandons the test (raises TuneAbort) on the runstop, a tracking
    error over TUNE_ABORT_ERR_M, or a feedback current that stays over TUNE_ABORT_FB_A (an oscillation).
    """
    m_per_rad = device.motor_rad_to_translate_m(1.0)

    def guard(log):
        if device.motor.status['runstop_on']:
            raise TuneAbort("runstop")
        if abs(log['err'][-1] * m_per_rad) > TUNE_ABORT_ERR_M:
            raise TuneAbort(f"tracking error {log['err'][-1] * m_per_rad * 1000:.1f} mm")
        if len(log['current_feedback']) >= 10 and min(abs(c) for c in log['current_feedback'][-10:]) > TUNE_ABORT_FB_A:
            raise TuneAbort(f"feedback current over {TUNE_ABORT_FB_A} A")
    return guard


TUNE_LOG_KEYS = JOG_LOG_KEYS + ['profile']


def run_tune_test(device, x_range, rate_hz, n_jogs, profiles=None, on_sample=None):
    """
    The standard tuning test: one full-range cycle at each of TUNE_PROFILES (or those indexed by profiles), then
    n_jogs jog moves (the same ones every time; none if n_jogs is 0). Returns the log, with 'profile' the index into
    TUNE_PROFILES of each sample (-1 for the jog moves), as tune_metrics() takes it.
    on_sample(log) is called with the combined log after every sample; it may raise TuneAbort to stop the test.
    """
    profiles = range(len(TUNE_PROFILES)) if profiles is None else profiles
    log = {k: [] for k in TUNE_LOG_KEYS}

    def wrap(part_keys, part_profile):
        def cb(part):
            i = len(part['ts']) - 1
            for k in part_keys:
                log[k].append(part[k][i])
            log['profile'].append(part_profile)
            for k in TUNE_LOG_KEYS:
                if k not in part_keys and k != 'profile':
                    log[k].append(part_extra[k])
            if on_sample is not None:
                on_sample(log)
        return cb

    for pi in profiles:
        v, a = TUNE_PROFILES[pi]
        part_extra = {'v_des': v, 'a_des': a}
        run_strokes(device, x_range[0], x_range[1], v, a, 1, rate_hz=rate_hz, on_sample=wrap(STROKE_LOG_KEYS, pi))
    if n_jogs > 0:
        part_extra = {}
        run_jog(device, n_jogs, rate_hz, x_range, seed=1, on_sample=wrap(JOG_LOG_KEYS, -1))
    return log


def gain_label(gains):
    return ','.join(f'{k}={v:g}' for k, v in gains.items()) or 'current gains'


def compare_gain_sets(device, joint_name, gain_sets, x_range, rate_hz=100.0, n_jogs=16, tag='tune', ask=input):
    """
    Run the same standard test (run_tune_test) for each gain set, print ringing, tracking and settling for each,
    recommend one, save the results and offer to save the chosen gains to stretch_user_params.yaml.
    gain_sets: list of 'name=value,name=value' strings. The present gains are always measured too, as the baseline.
    """
    original = copy.deepcopy(device.motor.gains)
    sets = [parse_gain_set(t, original) for t in gain_sets]
    is_current = lambda gs: all(abs(original[k] - v) < 1e-9 for k, v in gs.items())
    if not any(is_current(gs) for gs in sets):
        sets.insert(0, {})
    m_per_rad = device.motor_rad_to_translate_m(1.0)
    guard = make_guard(device)
    results = []

    print("Keep a hand on the runstop. A gain set is abandoned if the joint tracks badly or oscillates.")
    try:
        for si, gs in enumerate(sets):
            label = gain_label(gs)
            print(f"\n=== Gain set {si+1}/{len(sets)}: {label} ===")
            apply_gains(device, original, gs)
            try:
                log = run_tune_test(device, x_range, rate_hz, n_jogs, on_sample=guard)
                r = tune_metrics(log, m_per_rad, rate_hz)
            except TuneAbort as e:
                device.motor.enable_safety()
                device.push_command()
                print(f"Abandoned: {e}")
                if str(e) == 'runstop':
                    ask("Release the runstop and press Enter to go on with the next gain set...")
                r, log = {'aborted': str(e)}, {}
            results.append({'gains': gs, 'label': label, 'metrics': r, 'samples': log, 'is_current': is_current(gs)})
    finally:
        apply_gains(device, original, {})
        device.motor.enable_safety()
        device.push_command()
        print("\nRestored the original gains.")

    print_comparison(results)
    best = recommend_gain_set(results)
    path = os.path.join(hu.get_fleet_path(), 'log', f'sweep_{joint_name}', 'tune', f"{tag}_tune.json")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        json.dump({'joint_name': joint_name, 'rate_hz': rate_hz, 'profiles': TUNE_PROFILES, 'base_gains': original,
                   'results': results, 'recommended': best}, f)
    print(f"\nSaved to {path}")
    prompt_save_gains(device.motor.name, results, best, ask=ask)
    return results, best


def apply_gains(device, base_gains, changes):
    """Set the motor gains to base_gains with changes applied, and send them."""
    device.motor.gains = copy.deepcopy(base_gains)
    device.motor.gains.update(changes)
    device.motor.set_gains()
    device.push_command()
    time.sleep(0.5)


METRICS_LEGEND = (
    f"Ringing: {TUNE_RING_BAND_HZ[0]:g}-{TUNE_RING_BAND_HZ[1]:g} Hz RMS of the feedback current at constant speed (A), and its peak (Hz).\n"
    "Err: mean tracking error at constant speed (mm, + = lagging). Max err: largest tracking error while moving (mm).\n"
    "Rest short: mean distance the jog moves stop short of the target (mm). Overshoot: worst past the target (mm).\n"
    "Hold gap: hold current after an up move minus after a down move (A), the direction memory.")


def comparison_table(results):
    """The results as text table lines."""
    v0, v1 = TUNE_PROFILES[0][0], TUNE_PROFILES[1][0]
    hdr = (f"{'#':>2} {'Gains':<34} | {'ring ' + str(v0) + ' up/dn':>15} | {'ring ' + str(v1) + ' up/dn':>15} | {'peak Hz':>9} | "
           f"{'err ' + str(v1) + ' up/dn':>14} | {'max err':>7} | {'rest short':>10} | {'overshoot':>9} | {'hold gap':>8}")
    lines = [hdr, '-' * len(hdr)]
    for ri, res in enumerate(results):
        m = res['metrics']
        if 'aborted' in m:
            lines.append(f"{ri+1:>2} {res['label']:<34} | abandoned: {m['aborted']}")
            continue
        g = lambda k: m.get(k, np.nan)
        lines.append(f"{ri+1:>2} {res['label']:<34} | {g(f'ring_{v0}_up'):6.3f} / {g(f'ring_{v0}_dn'):5.3f} | {g(f'ring_{v1}_up'):6.3f} / {g(f'ring_{v1}_dn'):5.3f} | "
                     f"{g(f'peak_{v1}_up'):4.1f}/{g(f'peak_{v1}_dn'):4.1f} | {g(f'err_{v1}_up'):+6.2f}/{g(f'err_{v1}_dn'):+6.2f} | "
                     f"{g('max_err_mm'):7.2f} | {g('rest_short_mm'):+10.2f} | {g('overshoot_mm'):9.2f} | {g('hold_gap_A'):+8.2f}")
    return lines


def print_comparison(results):
    print("\n" + METRICS_LEGEND + "\n")
    for line in comparison_table(results):
        print(line)


def save_gains(motor_name, gains):
    """Write gains under <motor_name>: gains: in stretch_user_params.yaml. Returns a line describing each change."""
    from stretch4_body.core.robot_params import RobotParams
    user_params = hu.read_fleet_yaml('stretch_user_params.yaml')
    saved = user_params.setdefault(motor_name, {}).setdefault('gains', {})
    lines = []
    for k, v in gains.items():
        lines.append(f"  {motor_name}.gains.{k}: {saved.get(k, '(not set)')} -> {v:g}")
        saved[k] = v
    hu.write_fleet_yaml('stretch_user_params.yaml', user_params, header=RobotParams.get_user_params_header())
    return lines
