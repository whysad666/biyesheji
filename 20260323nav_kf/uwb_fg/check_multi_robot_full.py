#!/usr/bin/env python3
"""Integration checks for the local 0614-3 benchmark and its saved outputs."""
import argparse
import csv
import json
from pathlib import Path
import tempfile

import numpy as np
import gtsam as g
import multi_robot_full as model


def check(cache, out):
    meta = json.loads((out/'settings.json').read_text())
    args = argparse.Namespace(**meta['params'])
    p0 = np.loadtxt(args.seed_nav)
    paths = np.genfromtxt(out/'variants.csv', names=True, delimiter=',')
    grid = paths['stamp']
    cut = meta['cut']
    assert np.all(np.diff(grid) > 0) and grid[0] == p0[0, 2] and grid[-1] == p0[-1, 2]
    assert len(grid) == len(np.unique(grid)) == 994
    mode = 'adaptive_baro'
    ref = np.column_stack([paths[f'{mode}_{j}'] for j in 'enu'])
    cache_name = 'mr0614raw_l3gnss.npz' if getattr(args, 'gnss156_bag', None) else 'mr0614raw.npz'
    with np.load(cache/cache_name) as raw:
        modified = dict(raw)
    f = modified['f156']
    mask = np.interp(f[:, 1], *modified['clock'].T[::-1]) >= cut
    f[mask, 2:] = np.nan
    enu, fixed, tracks, ranges, heights = model.prepare(modified, cut, grid)
    if getattr(args, 'network_shift', None) is not None:
        shift = np.asarray(args.network_shift, dtype=float)
        for node in (153, 154):
            t, xyz, quality = tracks[node]
            tracks[node] = (t, xyz + shift, quality)
        fixed = fixed + shift
        for node in heights:
            heights[node] = heights[node] + shift[2]
    assert max(tracks[156][0]) < cut
    records, _ = model.measurements(grid, cut, tracks, ranges, fixed, args.gate)
    assert len(set(row[:3] for row in records)) == len(records)
    assert len(set(row[:2] for row in records)) == 6
    pims = model.inertial(grid, modified['imu'])
    np.testing.assert_allclose([p.deltaTij() for p in pims], np.diff(grid), atol=1e-10)
    with tempfile.TemporaryDirectory() as tmp:
        args.out = Path(tmp)
        states, residuals, stats = model.optimize(grid, cut, p0, enu, fixed, tracks,
                                                 heights, pims, records, mode, args)
    np.testing.assert_allclose(states[156], ref, atol=1e-6, rtol=0.)
    assert stats[1] == 300 and stats[2] == len(records)
    keys = [model.point(154, i) for i in range(3)]
    values = g.Values()
    for i, key in enumerate(keys):
        values.insert(key, np.array([i*3., 2., 1.]))
    assert abs(model.smooth(keys, 1., 1.).error(values)) < 1e-10
    with (out/'metrics.csv').open() as stream:
        for row in csv.DictReader(stream):
            if row['period'] not in ('outage', 'all'):
                continue
            err = np.column_stack([paths[row['mode']+'_'+j]-paths['reference_'+j] for j in 'enu'])
            if row['frame'] == 'registered':
                err += meta['translation_enu_m']
            if row['period'] == 'outage':
                err = err[grid >= cut]
            assert len(err) == int(row['n'])
            for column, dim in [('h_rms', 2), ('xyz_rms', 3)]:
                value = np.linalg.norm(err[:, :dim])/np.sqrt(len(err))
                np.testing.assert_allclose(value, float(row[column]), atol=1e-9)
    print('PASS', mask.sum(), '156 GNSS rows masked after cut, maximum change (m)',
          np.max(abs(states[156]-ref)))
    print('PASS coverage, IMU intervals, peer smoothing, link uniqueness and RMS checks')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--cache', type=Path, required=True)
    ap.add_argument('--out', type=Path, default=model.OUT)
    opts = ap.parse_args()
    check(opts.cache, opts.out)
