"""
Per-robot baselines for stretch_data_collector: learn what is normal on this robot, then say
when a number drifts off it.

A reading is the median of reading_s of values. The first readings of a metric, taken while no
alert is active, give its normal (median) and spread (scaled median deviation), which then stay
fixed, so slow wear shows up instead of being learned. Limits per metric are in robot_params
data_collector['baselines'].
"""
from statistics import median


class Baselines:
    def __init__(self, params, learned=None):
        self.p = params
        self.learned = learned or {}   # metric: {'readings': [...]} while learning, then {'normal', 'spread'}
        self.values = {}     # metric: values of the running reading
        self.reading_t = None
        self.off = {}        # metric: readings in a row off the baseline
        self.active = {}     # metric: (since, kind, text)
        self.latest = {}     # metric: its last reading

    def update(self, t, values, healthy):
        """values: {(kind, name): number}; returns (metric, kind, text) per alarm raised, text None when cleared."""
        if self.reading_t is None:
            self.reading_t = t
        for key, v in values.items():
            self.values.setdefault(key, []).append(v)
        if t - self.reading_t < self.p['reading_s']:
            return []
        out = []
        self.latest = {}
        for (kind, name), vals in self.values.items():
            if len(vals) >= self.p['min_values']:
                out += self.judge(kind, ' '.join(filter(None, (kind, name))), median(vals), healthy)
        self.values, self.reading_t = {}, t
        return out

    def judge(self, kind, metric, value, healthy):
        limits = self.p['metrics'][kind]
        self.latest[metric] = value
        b = self.learned.setdefault(metric, {'readings': []})
        if 'readings' in b:
            if healthy:
                b['readings'].append(round(value, 4))
            if len(b['readings']) >= limits['learn']:
                normal = median(b['readings'])
                self.learned[metric] = {'normal': normal,
                                        'spread': 1.48 * median(abs(r - normal) for r in b['readings'])}
            return []
        change = value - b['normal']
        worse = change if limits['min_change'] > 0 else -change
        off = worse > max(abs(limits['min_change']), self.p['spreads'] * b['spread'])
        self.off[metric] = self.off.get(metric, 0) + 1 if off else 0
        if off and (self.off[metric] >= self.p['readings_off'] or metric in self.active):
            new = metric not in self.active
            self.active[metric] = (self.active.get(metric, (self.reading_t,))[0], limits['kind'],
                                   '%s %.3g, normal here %.3g' % (metric, value, b['normal']))
            return [(metric, limits['kind'], self.active[metric][2])] if new else []
        if not off and self.active.pop(metric, None):
            return [(metric, limits['kind'], None)]
        return []
