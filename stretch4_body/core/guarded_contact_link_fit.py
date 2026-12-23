"""
Fitting guarded contact model_2 (LinkOrderTableModel, see core/guarded_contact_model.py) to an --arm --model_sweep.
Used by REx_joint_sweep --fit_model.

The arm's links slide one at a time, the one with the least friction first, so which link slides depends on where
every link is, and that depends on the path the arm took. Each arm's own friction decides the order, so it is fit
per robot: every order of the links (extending and retracting) is tried, and for each the link state is simulated
over the sweep and a linear model is fit to it (per direction a constant, a speed term and a friction table per
link, and a spring term shared by both). The order with the least error is kept.

Links of equal travel can not be told apart by the joint position, so orders that only swap them are the same model:
only one of each such set is tried.

The sweep must have the path phase (partial strokes from each end, see stepper_tuning.reversal_targets): on full
strokes alone the spring and the link tables can not be told apart.
"""
import itertools

import numpy as np

from stretch4_body.core.guarded_contact_model import LinkState, LinkOrderTableModel


def _swaps(travel_m, tol_m=0.001):
    """Relabelings of the links that map every link to one of equal travel."""
    n = len(travel_m)
    return [p for p in itertools.permutations(range(n)) if all(abs(travel_m[i] - travel_m[p[i]]) <= tol_m for i in range(n))]


def canonical_key(order_pos, order_neg, travel_m, swaps=None):
    """The same key for every pair of orders that only differ by swapping links of equal travel."""
    swaps = _swaps(travel_m) if swaps is None else swaps
    return min((tuple(s[i] for i in order_pos), tuple(s[i] for i in order_neg)) for s in swaps)


def canonical_orders(travel_m):
    """
    Every (order_pos, order_neg) pair of link orders, keeping one of each set that only swaps links of equal travel.
    """
    n = len(travel_m)
    swaps = _swaps(travel_m)
    seen, out = set(), []
    for po in itertools.permutations(range(n)):
        for pn in itertools.permutations(range(n)):
            key = canonical_key(po, pn, travel_m, swaps)
            if key not in seen:
                seen.add(key)
                out.append(key)
    return out


def simulate_links(pos, segments, travel_m, order_pos, order_neg, x_in_m=0.0):
    """
    Run a LinkState over each segment (index arrays, in time order, each starting with a fresh state as the Stretch
    Body Server would). Returns per sample the link extensions (n x links) and the link that slides next extending
    and retracting.
    """
    n = len(pos)
    ext = np.zeros((n, len(travel_m)))
    next_pos = np.zeros(n, dtype=int)
    next_neg = np.zeros(n, dtype=int)
    for idx in segments:
        ls = LinkState(travel_m, order_pos, order_neg, x_in_m)
        for i in idx:
            ls.step(pos[i])
            ext[i] = ls.e
            next_pos[i] = ls.next_link(1)
            next_neg[i] = ls.next_link(-1)
    return ext, next_pos, next_neg


class _Layout:
    """Columns of the linear model: per direction const, vel and a table per link; then the spring."""
    def __init__(self, travel_m, bin_m):
        self.n_bins = [int(np.ceil(t / bin_m)) + 1 for t in travel_m]
        self.cols = {}
        c = 0
        for d in ('pos', 'neg'):
            self.cols[(d, 'const')] = c
            self.cols[(d, 'vel')] = c + 1
            c += 2
            for i, nb in enumerate(self.n_bins):
                self.cols[(d, i)] = c
                c += nb
        self.cols['spring'] = c
        self.n = c + 1

    def table(self, coef, d, i):
        c = self.cols[(d, i)]
        return coef[c:c + self.n_bins[i]]

    def penalty(self):
        """Second differences within each table, so tables are smooth where the data is thin."""
        rows = []
        for d in ('pos', 'neg'):
            for i, nb in enumerate(self.n_bins):
                c = self.cols[(d, i)]
                for b in range(nb - 2):
                    r = np.zeros(self.n)
                    r[c + b], r[c + b + 1], r[c + b + 2] = 1.0, -2.0, 1.0
                    rows.append(r)
        return np.array(rows)


def _design(rows, pos, vel, w, ext, next_pos, next_neg, layout, bin_m, x_in_m):
    A = np.zeros((len(rows), layout.n))
    is_pos = w[rows] >= 0.5
    r = np.arange(len(rows))
    for d, sel, nxt in (('pos', is_pos, next_pos), ('neg', ~is_pos, next_neg)):
        k = r[sel]
        i = rows[sel]
        A[k, layout.cols[(d, 'const')]] = 1.0
        A[k, layout.cols[(d, 'vel')]] = np.abs(vel[i])
        link = nxt[i]
        e = ext[i, link]
        u = e / bin_m
        b = np.floor(u).astype(int)
        for li in np.unique(link):
            m = link == li
            nb = layout.n_bins[li]
            bb = np.clip(b[m], 0, nb - 2)
            fr = np.clip(u[m] - bb, 0.0, 1.0)
            c = layout.cols[(d, li)]
            A[k[m], c + bb] = 1.0 - fr
            A[k[m], c + bb + 1] = fr
    A[:, layout.cols['spring']] = pos[rows] - x_in_m
    return A


def fit_coefficients(train, pos, vel, cur, w, ext, next_pos, next_neg, layout, bin_m, x_in_m, smooth=0.02, ridge=1e-4):
    """Least squares fit of the linear model on the train samples. Returns (coef, train RMS)."""
    rows = np.where(train)[0]
    A = _design(rows, pos, vel, w, ext, next_pos, next_neg, layout, bin_m, x_in_m)
    y = cur[rows]
    P = layout.penalty()
    R = np.full(layout.n, ridge)
    for key in (('pos', 'const'), ('pos', 'vel'), ('neg', 'const'), ('neg', 'vel'), 'spring'):
        R[layout.cols[key]] = 1e-9  # Only the tables are pulled toward zero (they share an offset with the constant)
    coef = np.linalg.solve(A.T @ A + smooth * P.T @ P + np.diag(R) * len(rows), A.T @ y)
    return coef, float(np.sqrt(np.mean((y - A @ coef) ** 2)))


def fit_link_order_model(pos, vel, cur, w, segments, train, travel_m, x_in_m=0.0, bin_m=0.005, log=print):
    """
    Search the link orders and fit the model for each.
    pos, vel, cur: per sample position (m), velocity (m/s) and the current signal fit on (A)
    w: per sample friction state (FrictionState.w), which picks the direction of each sample
    segments: index arrays, one per run of the joint, in time order
    train: samples to fit on (moving, with friction fully developed)
    Returns (fields, search): the model's fitted fields, for a LinkOrderTableModel file, and the search results,
    best first, as dicts with order_pos, order_neg and train_rms_A.
    """
    layout = _Layout(travel_m, bin_m)
    results = []
    orders = canonical_orders(travel_m)
    log(f"Trying {len(orders)} link orders (extending, retracting)...")
    for po, pn in orders:
        ext, np_, nn_ = simulate_links(pos, segments, travel_m, po, pn, x_in_m)
        coef, rms = fit_coefficients(train, pos, vel, cur, w, ext, np_, nn_, layout, bin_m, x_in_m)
        results.append({'order_pos': list(po), 'order_neg': list(pn), 'train_rms_A': rms, 'coef': coef})
    results.sort(key=lambda r: r['train_rms_A'])
    best = results[0]
    coef = best['coef']
    fields = {'link_travel_m': [float(t) for t in travel_m], 'x_in_m': x_in_m, 'bin_m': bin_m,
              'order_pos': best['order_pos'], 'order_neg': best['order_neg'],
              'coeff_spring_A_per_m': float(coef[layout.cols['spring']]), 'directions': {}}
    for d in ('pos', 'neg'):
        fields['directions'][d] = {'coeff_const_A': float(coef[layout.cols[(d, 'const')]]),
                                   'coeff_vel_A_per_mps': float(coef[layout.cols[(d, 'vel')]]),
                                   'tables_A': [layout.table(coef, d, i).tolist() for i in range(len(travel_m))]}
    search = [{k: r[k] for k in ('order_pos', 'order_neg', 'train_rms_A')} for r in results]
    return fields, search


def predict_series(model, pos, vel, segments, w0=0.0):
    """
    Run the model as the Stretch Body Server does, over each segment from a fresh state (friction state w0: each
    segment starts just after a move to the bottom). Returns per sample (predicted current, travel direction, synced).
    """
    n = len(pos)
    pred = np.zeros(n)
    travel = np.zeros(n, dtype=int)
    synced = np.zeros(n, dtype=bool)
    for idx in segments:
        p = LinkOrderTableModel(model)
        p.reset(w0)
        for i in idx:
            pred[i] = p.step(pos[i], vel[i])
            travel[i] = p.travel_direction()
            synced[i] = p.links.synced
    return pred, travel, synced


def order_text(order):
    """An order of links as text, shoulder link 1."""
    return ' > '.join(str(i + 1) for i in order)
