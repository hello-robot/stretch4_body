#!/usr/bin/env python3
"""Guarded contact model_2: the link state, the link order model, its fit, and loading it as model_2."""
import json
import os
from unittest.mock import MagicMock

import numpy as np
import pytest

import stretch4_body.core.guarded_contact_model as gcm
import stretch4_body.core.guarded_contact_link_fit as lf

TRAVEL = [0.14, 0.14, 0.14, 0.13]


def test_links_slide_in_order_each_way_and_the_extension_follows_the_position():
    ls = gcm.LinkState(TRAVEL, order_pos=[0, 1, 2, 3], order_neg=[2, 1, 0, 3], deadband_m=0.0)
    ls.step(0.0)
    assert ls.synced  # At the inner end
    for x in np.arange(0.0, 0.3001, 0.001):
        ls.step(x)
    assert ls.e == pytest.approx([0.14, 0.14, 0.02, 0.0])
    assert ls.next_link(1) == 2 and ls.next_link(-1) == 2
    for x in np.arange(0.3, 0.0999, -0.001):
        ls.step(x)
    # Retracting 0.2 m in order 2, 1, 0: link index 2 gives its 0.02 m, index 1 its 0.14 m, index 0 the last 0.04 m
    assert ls.e == pytest.approx([0.10, 0.0, 0.0, 0.0], abs=1e-9)
    assert ls.next_link(1) == 0 and ls.next_link(-1) == 0


def test_extension_is_clamped_to_the_travel():
    ls = gcm.LinkState(TRAVEL, [0, 1, 2, 3], [3, 2, 1, 0], deadband_m=0.0)
    ls.step(0.0)
    for x in np.arange(0.0, 0.6, 0.005):  # Past the total travel of 0.55 m
        ls.step(x)
    assert ls.e == pytest.approx(TRAVEL)
    ls.step(0.556)  # Still past the end: nothing moves
    assert ls.e == pytest.approx(TRAVEL)
    ls.step(0.54)
    assert sum(ls.e) == pytest.approx(0.54)


def test_state_is_a_guess_until_an_end_and_again_after_a_jump():
    ls = gcm.LinkState(TRAVEL, [0, 1, 2, 3], [3, 2, 1, 0], deadband_m=0.0, sync_tol_m=0.005, max_jump_m=0.02)
    ls.step(0.3)
    assert not ls.synced
    assert ls.e == pytest.approx([0.14, 0.14, 0.02, 0.0])  # Guessed as extended from fully in
    for x in np.arange(0.3, 0.002, -0.002):
        ls.step(x)
    assert ls.synced
    ls.step(0.2)  # Moved 0.2 m in one step: it was not tracked
    assert not ls.synced


def test_link_orders_must_list_every_link():
    with pytest.raises(ValueError):
        gcm.LinkState(TRAVEL, [0, 1, 2], [0, 1, 2, 3])


def test_orders_that_only_swap_links_of_equal_travel_are_tried_once():
    assert len(lf.canonical_orders(TRAVEL)) == 96  # 24*24 / 3! relabelings of the three 140 mm links
    assert len(lf.canonical_orders([0.1, 0.2, 0.3])) == 36
    assert lf.canonical_key([0, 1, 2, 3], [2, 1, 0, 3], TRAVEL) == lf.canonical_key([1, 0, 2, 3], [2, 0, 1, 3], TRAVEL)
    assert lf.canonical_key([0, 1, 2, 3], [2, 1, 0, 3], TRAVEL) != lf.canonical_key([0, 1, 3, 2], [2, 1, 0, 3], TRAVEL)


# ---- A synthetic arm with a known order ----------------------------------------------------------------------

TRUE_ORDER = ([1, 0, 2, 3], [0, 2, 1, 3])  # Link 4 (index 3) stiffest, last each way
LEVEL = {'pos': [0.25, 0.1, 0.4, 0.8], 'neg': [-0.1, -0.35, -0.2, -0.7]}
SPRING = 0.9


def synthetic_sweep(rate_hz=50.0, v=0.1, seed=0):
    """Full strokes, outward and inward ladders and nested loops, like --model_sweep's path phase."""
    xb, xt = 0.003, 0.55
    targets = [xt, xb, xt, xb]
    r = [xb + (xt - xb) * (k + 1) / 7 for k in range(6)]
    for x in r:
        targets += [x, xb]
    targets.append(xt)
    for x in reversed(r):
        targets += [x, xt]
    for h in (0.3, 0.15, 0.3):
        targets += [0.276 - h * 0.547, 0.276 + h * 0.547]
    targets.append(xb)
    pos, vel, moving = [xb], [0.0], [False]
    for x in targets:
        x0 = pos[-1]
        n = max(2, int(abs(x - x0) / v * rate_hz))
        for p in np.linspace(x0, x, n)[1:]:
            pos.append(p); vel.append(np.sign(x - x0) * v); moving.append(True)
        for _ in range(int(0.3 * rate_hz)):
            pos.append(x); vel.append(0.0); moving.append(False)
    pos, vel, moving = np.array(pos), np.array(vel), np.array(moving)
    ls = gcm.LinkState(TRAVEL, *TRUE_ORDER, deadband_m=0.0)
    fs = gcm.FrictionState(0.00125, w=0.0)
    rng = np.random.default_rng(seed)
    cur = np.zeros(len(pos))
    w = np.zeros(len(pos))
    for i, x in enumerate(pos):
        w[i] = fs.step(x)
        ls.step(x)
        d = 'pos' if w[i] >= 0.5 else 'neg'
        link = ls.next_link(1 if d == 'pos' else -1)
        bump = 0.2 * np.exp(-((ls.e[link] - 0.12) / 0.004) ** 2) * (1 if d == 'pos' else -1)  # High point near each cuff
        cur[i] = LEVEL[d][link] + bump + SPRING * x + 0.3 * vel[i] + rng.normal(0, 0.02)
    return pos, vel, cur, w, moving


@pytest.fixture(scope='module')
def fitted():
    pos, vel, cur, w, moving = synthetic_sweep()
    train = moving & ((w > 0.99) | (w < 0.01))
    fields, search = lf.fit_link_order_model(pos, vel, cur, w, [np.arange(len(pos))], train, TRAVEL, log=lambda *a: None)
    return pos, vel, cur, w, moving, train, fields, search


def test_the_fit_finds_the_arms_link_order(fitted):
    *_, fields, search = fitted
    assert lf.canonical_key(fields['order_pos'], fields['order_neg'], TRAVEL) == lf.canonical_key(*TRUE_ORDER, TRAVEL)
    assert search[0]['train_rms_A'] < 0.04
    assert fields['coeff_spring_A_per_m'] == pytest.approx(SPRING, abs=0.15)


def test_the_model_runs_as_fit_and_predicts_the_sweep(fitted):
    pos, vel, cur, w, moving, train, fields, _ = fitted
    model = dict(fields, joint_name='arm', model_type='link_order_table', friction_length_m=0.00125)
    for d in ('pos', 'neg'):
        model['directions'][d]['total_const_A'] = 1.0
    pred, travel, synced = lf.predict_series(model, pos, vel, [np.arange(len(pos))])
    assert synced.all()
    assert np.sqrt(np.mean((cur - pred)[train] ** 2)) < 0.04
    assert np.array_equal(travel[train], np.where(w[train] > 0.5, 1, -1))


def link_model(noise=0.2, unsynced=0.6):
    tables = [[0.0] * (int(np.ceil(t / 0.005)) + 1) for t in TRAVEL]
    return {'joint_name': 'arm', 'model_type': 'link_order_table', 'link_travel_m': TRAVEL, 'x_in_m': 0.0, 'bin_m': 0.005,
            'order_pos': [0, 1, 2, 3], 'order_neg': [2, 1, 0, 3], 'coeff_spring_A_per_m': 1.0,
            'friction_length_m': 0.001, 'max_vel_fit_mps': 0.3, 'persistence_samples': 3,
            'directions': {'pos': {'coeff_const_A': 0.5, 'coeff_vel_A_per_mps': 0.0, 'tables_A': [[0.1] * len(t) for t in tables], 'total_const_A': 0.8},
                           'neg': {'coeff_const_A': -0.3, 'coeff_vel_A_per_mps': 0.0, 'tables_A': tables, 'total_const_A': -0.3}},
            'noise': {'pos': [noise] * 3, 'neg': [noise] * 3, 'dist_edges_m': [0.0, 0.01, 0.05]},
            'noise_unsynced': {'pos': [unsynced] * 3, 'neg': [unsynced] * 3}}


def test_noise_is_the_unsynced_noise_until_the_arm_reaches_an_end():
    p = gcm.LinkOrderTableModel(link_model())
    p.step(0.3, 0.0)
    assert not p.links.synced and p.noise(1, 0.02) == pytest.approx(0.6)
    for x in np.arange(0.3, 0.0, -0.002):
        p.step(x, -0.1)
    assert p.links.synced and p.noise(1, 0.02) == pytest.approx(0.2)
    p.reset()  # A monitor reset keeps the link state
    assert p.links.synced
    assert p.get_status()['links_synced'] is True


def test_prediction_uses_the_link_that_slides_and_the_spring():
    p = gcm.LinkOrderTableModel(link_model())
    p.reset(w=1.0)
    for x in np.arange(0.0, 0.2, 0.001):
        y = p.step(x, 0.1)
    assert y == pytest.approx(0.5 + 0.1 + 1.0 * 0.199, abs=1e-6)  # Extending: const + link table + spring


def test_model_1_and_model_2_each_load_their_own_type(tmp_path):
    with open(os.path.join(tmp_path, 'arm_link_order_table_20261222-100000.json'), 'w') as f:
        json.dump(link_model(), f)
    m2 = gcm.LinkModelGuardedContact('arm', {'low_strength': {'extra_N': 5.0}, 'drive': {'force_per_amp_N': 1.0, 'efficiency': 1.0}}, MagicMock())
    assert m2.load(calibration_dir=str(tmp_path))
    assert isinstance(m2.monitor.predictor, gcm.LinkOrderTableModel)
    assert 'link_extension_m' in m2.get_status()
    m1 = gcm.ModelGuardedContact('arm', {'low_strength': {'extra_N': 5.0}}, MagicMock())
    assert not m1.load(calibration_dir=str(tmp_path))  # Only a link order model there
    assert gcm.find_latest_model_file('arm', tmp_path, 'fstate_table') is None


def test_model_2_is_a_software_model_name():
    from stretch4_body.core.guarded_contact import software_model_classes
    assert software_model_classes()['model_2'] is gcm.LinkModelGuardedContact
