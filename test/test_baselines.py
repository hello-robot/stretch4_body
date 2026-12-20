"""Per-robot baselines: learned from healthy readings, then an alarm on a drift in the bad direction."""
from stretch4_body.core.baselines import Baselines

PARAMS = {'reading_s': 10, 'min_values': 5, 'readings_off': 3, 'spreads': 6,
          'metrics': {'current (A)': {'kind': 'motion', 'learn': 30, 'min_change': 0.5},
                      'lidar packets per s': {'kind': 'lidar', 'learn': 30, 'min_change': -100}}}
LIFT = ('current (A)', 'lift')
LIDAR = ('lidar packets per s', '')


def feed(b, t0, readings, values, healthy=True):
    out = []
    for i in range(readings * 20):
        out += b.update(t0 + i / 2, {k: v + 0.01 * (i % 3) for k, v in values.items()}, healthy)
    return out


def test_learns_then_warns_on_drift_and_clears():
    b = Baselines(PARAMS)
    assert feed(b, 0, 35, {LIFT: 1.8, LIDAR: 1500}) == []
    assert b.learned['current (A) lift'].keys() == {'normal', 'spread'}
    assert feed(b, 400, 10, {LIFT: 1.2, LIDAR: 1900}) == []   # better is no alarm
    raised = feed(b, 600, 5, {LIFT: 2.6, LIDAR: 900})
    assert [(m, k) for m, k, text in raised] == [('current (A) lift', 'motion'), ('lidar packets per s', 'lidar')]
    assert 'normal here 1.8' in raised[0][2]
    assert [text for _, _, text in feed(b, 800, 3, {LIFT: 1.8, LIDAR: 1500})] == [None, None]


def test_does_not_learn_while_something_is_wrong_and_keeps_what_it_learned():
    b = Baselines(PARAMS)
    feed(b, 0, 35, {LIFT: 9.0}, healthy=False)
    assert b.learned['current (A) lift'] == {'readings': []}
    feed(b, 400, 35, {LIFT: 1.8})
    again = Baselines(PARAMS, b.learned)
    assert feed(again, 0, 5, {LIFT: 9.0})[0][0] == 'current (A) lift'
