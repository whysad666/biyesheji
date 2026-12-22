#!/usr/bin/env python3
"""0614-3 batch benchmark on the common navigation interval. Times in seconds."""
import argparse
import csv
import json
import math
import tempfile
from pathlib import Path

import gtsam as g
import numpy as np
import rosbag
from scipy.ndimage import median_filter
from scipy.stats import binned_statistic

from multi_robot_imu_graph import (BAG, EXT, ID_NODE, NODES, ROOT, STATIC_155,
                                   TRUTH_NAV, enu_fn, interp, pose_init)

OUT = ROOT / 'reports/multi_0614_3'
P0 = OUT / 'p0.txt'


def extract(path, gnss156_bag=None):
    arrays = {}
    with rosbag.Bag(str(BAG)) as bag:
        imu, clock = [], []
        for topic, msg, stamp in bag.read_messages(topics=['/zh_origin', '/gnss_origin']):
            d = msg.data
            if topic == '/zh_origin':
                imu.append([d[0], *d[2:8]])
            else:
                clock.append([d[0], d[6]])
    arrays.update(imu=np.asarray(imu), clock=np.asarray(clock))
    for node in NODES:
        fixes, ranges, pressure = [], [], []
        filename = EXT / f'{node}-3_uwb_imu_gnss_20260614.bag'
        with rosbag.Bag(str(filename)) as bag:
            topics = ['/gnss_origin', '/uwb', '/imu_origin']
            for topic, msg, stamp in bag.read_messages(topics=topics):
                d, t = msg.data, stamp.to_sec()
                if topic == '/gnss_origin':
                    fixes.append([t, d[6], d[1], d[3], d[2], d[4]])
                elif topic == '/imu_origin':
                    if len(d) >= 23 and 80000 < d[22] < 110000:
                        pressure.append((t, d[22]))
                else:
                    for i in range(min(round(d[5]), (len(d)-6)//5)):
                        j = 6+5*i
                        peer = ID_NODE.get(round(d[j]))
                        if peer and peer != node and 1 < d[j+2] < 300:
                            ranges.append([t, peer, d[j+2]])
        arrays[f'f{node}'] = np.asarray(fixes)
        arrays[f'r{node}'] = np.asarray(ranges)
        arrays[f'p{node}'] = np.asarray(pressure).reshape(-1, 2)
        print(node, len(fixes), len(ranges), len(pressure), flush=True)
    if gnss156_bag is not None:
        # Keep 156 UWB/pressure and all peer observations from their original
        # 0614-3 bags, while replacing only node 156's GNSS with L3 GNSS.
        original = arrays['f156'].copy()
        fixes = []
        clock = []
        with rosbag.Bag(str(gnss156_bag)) as bag:
            for _, msg, stamp in bag.read_messages(topics=['/gnss_origin']):
                d = msg.data
                if len(d) < 7:
                    continue
                fixes.append([d[0], d[6], d[1], d[3], d[2], d[4]])
                clock.append([d[0], d[6]])
        fixes = np.asarray(fixes)
        # The extracted 156 bags use a separate bag clock. Interpolate that
        # clock from the original 156 GNSS UTC field, then retain only the
        # overlap. This keeps /imu_origin and /uwb pressure timestamps usable.
        keep = (fixes[:, 1] >= original[0, 1]) & (fixes[:, 1] <= original[-1, 1])
        fixes = fixes[keep]
        fixes[:, 0] = np.interp(fixes[:, 1], original[:, 1], original[:, 0])
        arrays['f156'] = fixes
        arrays['clock'] = np.asarray(clock)
        print('156 GNSS override', gnss156_bag, len(fixes), flush=True)
    np.savez(path, **arrays)


def registration(path, cutoff):
    """Separate pre-cut L3 GNSS for evaluation in a common frame only."""
    with rosbag.Bag(str(ROOT/'prepared_bags/l3_mems_0611_2_nav_kf_input.bag')) as bag:
        data = []
        for _, msg, _ in bag.read_messages(topics=['/gnss_origin']):
            d = msg.data
            if d[0] >= cutoff:
                break
            if d[1] == 4:
                data.append([d[0], d[6], d[3], d[2], d[4]])
    np.save(path, np.array(data))


def blh(x):
    return np.c_[np.radians(x[:, :2]), x[:, 2]]


def positions(nav, enu):
    return enu(blh(nav[:, 11:14]))


def robust(sigma, k=1.5):
    return g.noiseModel.Robust.Create(g.noiseModel.mEstimator.Huber(k),
                                      g.noiseModel.Isotropic.Sigma(1, sigma))


def diagonal(*std):
    return g.noiseModel.Diagonal.Sigmas(np.array(std, float))


def X(i):
    return g.symbol('x', int(i))


def V(i):
    return g.symbol('v', int(i))


def point(n, i):
    return g.symbol({153: 'c', 154: 'd', 155: 's'}[n], int(i) if n != 155 else 0)


def grid_stats(t, z, grid, statistic='median'):
    edges = np.r_[grid-.5, grid[-1]+.5]
    return binned_statistic(t, z, bins=edges, statistic=statistic).statistic


def continuous(t, x, grid):
    if np.any(np.diff(t) <= 0) or grid[0] < t[0] or grid[-1] > t[-1]:
        raise ValueError('unordered or insufficient time coverage')
    return interp(grid, t, x)


def prepare(raw, cut, grid):
    # Clock fields provide offline synchronization only. Do not load post-cut
    # positions from the target GNSS into the estimation data.
    ct, utc = raw['clock'].T
    if np.any(np.diff(utc) <= 0) or np.any(np.diff(ct) <= 0):
        raise ValueError('non-monotonic UTC')
    origin = blh(raw['f156'][:1, 3:])[0]
    enu = enu_fn(origin)
    fixed = enu(blh(np.array([STATIC_155])))[0]
    tracks, ranges, heights = {}, {}, {}
    for n in NODES:
        f = raw[f'f{n}']
        if np.any(np.diff(f[:, 1]) <= 0) or np.any(np.diff(f[:, 0]) <= 0):
            raise ValueError(f'non-monotonic GNSS for {n}')

        def local(stamp):
            times = np.interp(stamp, f[:, 0], f[:, 1], left=np.nan, right=np.nan)
            return np.interp(times, utc, ct, left=np.nan, right=np.nan)

        t = local(f[:, 0])
        keep = np.isfinite(t) & ((t < cut) if n == 156 else True)
        tracks[n] = (t[keep], enu(blh(f[keep, 3:])), f[keep, 2])
        r = raw[f'r{n}']
        rt = local(r[:, 0])
        for dst in np.unique(r[:, 1]).astype(int):
            mask = (r[:, 1] == dst) & np.isfinite(rt)
            ranges[n, dst] = (rt[mask], r[mask, 2])
        if n == 153:
            continue
        pressure = raw[f'p{n}']
        pt = local(pressure[:, 0])
        good = np.isfinite(pt)
        med = grid_stats(pt[good], pressure[good, 1], grid)
        if not np.all(np.isfinite(med)):
            raise ValueError(f'missing pressure on {n}')
        # Fit the local log-pressure to height conversion on the climb only.
        t, pos, quality = tracks[n]
        valid = (quality == 4) & (t >= grid[0]) & (t < cut-1)
        h = np.log(med[0]/med)
        u = np.interp(t[valid], grid, h)
        scale, offset = np.polyfit(u, pos[valid, 2], 1)
        if not 7500 < scale < 9800:
            scale = 8600.
            offset = np.median(pos[valid, 2]-scale*u)
        heights[n] = h*scale+offset
        if n == 154:
            # The peer continues to receive RTK after 156 loses GNSS.
            fixed_idx = np.flatnonzero((quality == 4) & (t >= grid[0]) & (t <= grid[-1]))
            last = fixed_idx[-60:]
            drift = np.median(pos[last, 2]-np.interp(t[last], grid, heights[n]))
            if t[last[-1]] <= cut:
                raise ValueError("expected peer RTK past cutoff")
            heights[n] += np.clip((grid-cut)/(t[last[-1]]-cut), 0., 1.)*drift
        print('barometer', n, len(u), scale, offset)
    return enu, fixed, tracks, ranges, heights


def measurements(grid, cut, tracks, ranges, fixed, gate):
    """Pre-cut directed biases, then merge reciprocal packets at a grid epoch."""
    combined, calibration = {}, []
    for (n, b), (t, z) in sorted(ranges.items()):
        valid = (t >= grid[0]) & (t < cut-1)
        xyz = {}
        for a in (n, b):
            if a == 155:
                xyz[a] = fixed
                continue
            ft, pos, status = tracks[a]
            valid &= (t >= ft[0]) & (t <= ft[-1]) & (np.interp(t, ft, status) == 4)
            xyz[a] = interp(t, ft, pos)
        e = (z-np.linalg.norm(xyz[b]-xyz[n], axis=1))[valid]
        if len(e) < 10:
            raise ValueError(f'too few calibration packets on {n}->{b}')
        # Short-baseline ground samples mix antenna offsets with radio bias.
        # Prefer in-flight calibration beyond 30 m if the baseline varies.
        far = np.linalg.norm(xyz[b]-xyz[n], axis=1)[valid] > 30
        bias = np.median(e[far]) if far.sum() >= 100 else 1.7
        if b == 155:
            bias = 1.7
        # Local median rejects isolated jumps without consulting the EKF.
        local = median_filter(z, size=5, mode='nearest')
        keep = (abs(z-local) <= gate) & (t >= grid[0]) & (t <= grid[-1])
        calibration.append([n, b, len(e), far.sum(), bias, np.median(abs(e-bias)),
                            np.count_nonzero(t >= grid[0]) - np.count_nonzero(t > grid[-1]),
                            keep.sum()])
        key = tuple(sorted((n, b)))
        combined.setdefault(key, []).append(np.c_[t[keep], z[keep]-bias])
    data = []
    for (a, b), rows in sorted(combined.items()):
        t, z = np.vstack(rows).T
        # Robust local linear interpolation, never extrapolate across a long outage.
        order = np.argsort(t)
        t, z = t[order], z[order]
        for i, dt in enumerate(grid):
            lo, hi = np.searchsorted(t, [dt-.5, dt+.5])
            if hi-lo < 2:
                continue
            x, y = t[lo:hi]-dt, z[lo:hi]
            if np.min(abs(x)) > .25:
                continue
            slope = 0.
            if np.ptp(x) > .15:
                l = len(x)//2
                slope = (np.median(y[l:])-np.median(y[:l])) / max(.05, np.median(x[l:])-np.median(x[:l]))
            v = y-x*np.clip(slope, -20, 20)
            value = np.median(v)
            if np.median(abs(v-value)) < .8 and value > 0:
                data.append((a, b, i, value))
    return data, calibration


def inertial(grid, imu):
    params = g.PreintegrationParams.MakeSharedU(9.792)
    params.setAccelerometerCovariance(np.eye(3)*.012**2)
    params.setGyroscopeCovariance(np.eye(3)*.00012**2)
    params.setIntegrationCovariance(np.eye(3)*1e-8)
    bias = g.imuBias.ConstantBias()
    # Each record is one 5 ms increment. Use contiguous 200-sample blocks,
    # checking deviation against bag time so packet loss cannot go unnoticed.
    k0 = np.searchsorted(imu[:, 0], grid[0], side='right')
    k = k0+np.ceil((grid-grid[0])*200).astype(int)
    if k[-1] > len(imu) or np.any(np.diff(imu[:, 0]) <= 0):
        raise ValueError("invalid IMU time support")
    skew = np.max(abs(imu[k-1, 0]-grid))
    if skew > .06:
        raise ValueError(f'IMU grid skew {skew} s')
    print('max IMU time skew', skew)
    pims = []
    for i, (first, last) in enumerate(zip(k, k[1:])):
        pim = g.PreintegratedImuMeasurements(params, bias)
        duration = grid[i+1]-grid[i]
        rates = imu[first:last, 1:]*200
        for d in rates[:-1]:
            pim.integrateMeasurement(d[3:], d[:3], .005)
        d = rates[-1]
        pim.integrateMeasurement(d[3:], d[:3], duration-(len(rates)-1)*.005)
        pims.append(pim)
    return pims


def smooth(keys, sigma, ratio):
    eye = np.eye(3)
    jac = g.JacobianFactor(keys[0], ratio*eye, keys[1], -(1+ratio)*eye, keys[2], eye,
                           np.zeros(3), g.noiseModel.Isotropic.Sigma(3, sigma))
    origin = g.Values()
    for key in keys:
        origin.insert(key, np.zeros(3))
    return g.LinearContainerFactor(jac, origin)


def geometry_weight(grid, tracks, fixed):
    """Relative information scale for peer edges, from available GNSS only."""
    a = continuous(*tracks[153][:2], grid)
    b = continuous(*tracks[154][:2], grid)
    u, v = a-b, fixed-b
    denom = np.linalg.norm(u, axis=1)*np.linalg.norm(v, axis=1)
    sine = np.linalg.norm(np.cross(u, v), axis=1)/np.maximum(denom, 1.e-8)
    # det of the two unit LOS Gram matrix = sin(angle)^2.
    return np.clip(sine, .05, 1.)


def optimize(grid, cut, p0, enu, fixed, tracks, heights, pims, records, mode, args):
    graph, values = g.NonlinearFactorGraph(), g.Values()
    B = g.symbol('b', 0)
    bias = g.imuBias.ConstantBias()
    values.insert(B, bias)
    graph.add(g.PriorFactorConstantBias(B, bias, diagonal(*([.03]*3+[.0005]*3))))
    use_pressure = mode.endswith('_baro')
    topology = mode.split('_')[0]
    target_t, target_xyz, _ = tracks[156]
    all_times = grid
    if mode == 'imu':
        # Optimize the aided prefix alone. Exact open-loop propagation avoids
        # stopping a long unconstrained LM solve near the P0 initialization.
        grid = grid[grid < cut]
    gnss_nodes = np.flatnonzero((grid < cut) & (grid <= target_t[-1]))
    gnss = continuous(target_t, target_xyz, grid[gnss_nodes])
    seed_xyz = continuous(p0[:, 2], positions(p0, enu), grid)
    for i, t in enumerate(grid):
        row = p0[np.argmin(abs(t-p0[:, 2]))]
        pose, vel = pose_init(row, enu)
        pose = g.Pose3(pose.rotation(), seed_xyz[i])
        if args.shift and t >= cut:
            pose = g.Pose3(pose.rotation(), seed_xyz[i]+np.array([args.shift, -args.shift, 0.]))
        values.insert(X(i), pose)
        values.insert(V(i), vel)
        if i == 0:
            graph.add(g.PriorFactorPose3(X(0), pose, diagonal(.05, .05, .35, 5, 5, 5)))
            graph.add(g.PriorFactorVector(V(0), vel, diagonal(.3, .3, .3)))
        else:
            graph.add(g.ImuFactor(X(i-1), V(i-1), X(i), V(i), B, pims[i-1]))
        if i in gnss_nodes:
            graph.add(g.GPSFactor(X(i), gnss[i], diagonal(.2, .2, .4)))
        if use_pressure:
            graph.add(g.GPSFactor(X(i), np.array([0., 0., heights[156][i]]),
                                  diagonal(1e9, 1e9, args.height_sigma)))
    links = {'imu': set(), 'single': {(153, 156)}, 'direct': {(153, 156), (154, 156), (155, 156)},
             'full': {(a, b) for a, b, _, _ in records}}
    edges = links['full' if topology == 'adaptive' else topology]
    quality = geometry_weight(grid, tracks, fixed) if topology == 'adaptive' else np.ones(len(grid))
    for n in (153, 154, 155):
        if not any(n in pair for pair in edges):
            continue
        if n == 155:
            values.insert(point(n, 0), fixed)
            graph.add(g.PriorFactorPoint3(point(n, 0), fixed, diagonal(2, 2, 2)))
            continue
        t, pos, q = tracks[n]
        p = continuous(t, pos, grid)
        rtk = np.interp(grid, t, q) == 4
        for i, x in enumerate(p):
            key = point(n, i)
            values.insert(key, x)
            model = diagonal(.2, .2, .4) if rtk[i] else diagonal(6, 6, 12)
            graph.add(g.PriorFactorPoint3(key, x, model))
            if i and not rtk[i] and not rtk[i-1]:
                graph.add(g.BetweenFactorPoint3(point(n, i-1), key, x-p[i-1],
                                                diagonal(.15, .15, .25)))
            if n == 154 and use_pressure:
                graph.add(g.PriorFactorPoint3(key, np.array([0., 0., heights[n][i]]),
                                             diagonal(1e9, 1e9, args.height_sigma)))
            if i >= 2:
                graph.add(smooth([point(n, j) for j in range(i-2, i+1)], 1., grid[i]-grid[i-1]))
    # A static tag has a common position, but the three mobile antennas
    # can have different effective lever arms. Regularize each offset to zero.
    if (155, 156) in edges:
        for mobile in (153, 154, 156):
            if tuple(sorted((mobile,155))) in edges:
                key = g.symbol('l', mobile)
                values.insert(key, fixed)
                graph.add(g.BetweenFactorPoint3(point(155,0), key, np.zeros(3),
                                                diagonal(.5, .5, .5)))
    used, factors = [], []
    for a, b, i, z in records:
        if (a, b) not in edges:
            continue
        sigma = args.range_sigma*(1.5 if 155 in (a, b) else 1)
        noise = robust(sigma if b == 156 else sigma*args.peer_scale/quality[i])
        if b == 156:
            other = g.symbol('l', b) if a == 155 else point(a, i)
            factor = g.RangeFactor3D(X(i), other, z, noise)
        else:
            other = g.symbol('l', a) if b == 155 else point(b, i)
            factor = g.RangeFactor3(point(a, i), other, z, noise)
        graph.add(factor)
        used.append((a, b, i, z))
        factors.append(factor)
    params = g.LevenbergMarquardtParams()
    params.setMaxIterations(100)
    params.setRelativeErrorTol(1e-7)
    params.setAbsoluteErrorTol(1e-7)
    opt = g.LevenbergMarquardtOptimizer(graph, values, params)
    result = opt.optimize()
    print(mode, 'iterations', opt.iterations(), 'factors', len(used),
          'cost', graph.error(values), graph.error(result), flush=True)
    if opt.iterations() >= params.getMaxIterations() or not graph.error(result) <= graph.error(values):
        raise RuntimeError(f'check convergence for {mode}')
    states = {156: np.array([result.atPose3(X(i)).translation() for i in range(len(grid))])}
    if mode == 'imu':
        j = len(grid)-1
        state = g.NavState(result.atPose3(X(j)), result.atVector(V(j)))
        tail = []
        for pim in pims[j:]:
            state = pim.predict(state, result.atConstantBias(B))
            tail.append(state.position())
        states[156] = np.vstack([states[156], tail])
    if len(states[156]) != len(all_times) or not np.all(np.isfinite(states[156])):
        raise ValueError('invalid trajectory')
    for n in (153, 154, 155):
        if result.exists(point(n, 0)):
            states[n] = np.array([result.atPoint3(point(n, i)) for i in range(len(grid))])
    residuals = [[a, b, i, z, factor.unwhitenedError(result)[0]]
                 for (a, b, i, z), factor in zip(used, factors)]
    if 155 in states:
        rows = []
        for mobile in (153, 154, 156):
            key = g.symbol('l', mobile)
            if result.exists(key):
                rows.append([mobile, *states[155][0], *result.atPoint3(key)])
        table(args.out/f'anchor_{mode}.csv', 'mobile,shared_e,shared_n,shared_u,effective_e,effective_n,effective_u', rows)
    return states, residuals, [mode, len(gnss_nodes), len(used), opt.iterations(),
                               graph.error(values), graph.error(result), *result.atConstantBias(B).vector()]


def table(path, header, rows):
    with path.open('w', newline='') as fp:
        writer = csv.writer(fp)
        writer.writerow(header.split(','))
        writer.writerows(rows)


def translation(l3, tracks, start, cut, enu):
    # Only survey data in the common RTK prefix. No reference INS states.
    t, pos, q = tracks[156]
    mask = (t >= start) & (t < cut) & (q == 4) & (t >= l3[0, 0]) & (t <= l3[-1, 0])
    if mask.sum() < 30 or l3[-1, 0] >= cut:
        raise ValueError('invalid frame calibration interval')
    residual = continuous(l3[:, 0], enu(blh(l3[:, 2:])), t[mask])-pos[mask]
    return np.median(residual, axis=0), residual


def metrics(errors):
    h = np.linalg.norm(errors[:, :2], axis=1)
    d = np.linalg.norm(errors, axis=1)
    rms = lambda x: float(np.sqrt(np.mean(x*x)))
    return [len(h), rms(h), rms(errors[:, 2]), rms(d), np.percentile(h, 95),
            h.max(), h[-1], np.percentile(d, 95)]


def evaluate(out, grid, cut, paths, enu, delta, reference_156=False):
    if reference_156:
        t, b = [], []
        with rosbag.Bag(str(BAG)) as bag:
            for _, msg, _ in bag.read_messages(topics=['/gnss_origin']):
                d = msg.data
                t.append(float(d[0]))
                b.append([math.radians(float(d[3])), math.radians(float(d[2])), float(d[4])])
        ref = continuous(np.asarray(t), enu(np.asarray(b)), grid)
    else:
        reference = np.loadtxt(TRUTH_NAV)
        ref = continuous(reference[:, 2], positions(reference, enu), grid)
    elapsed = grid-grid[0]
    parts = {'all': np.ones(len(grid), bool), 'aided': grid < cut, 'outage': grid >= cut}
    for i in range(300, int(elapsed[-1]), 100):
        parts[str(i)] = (elapsed >= i) & (elapsed < i+100)
    rows = []
    for frame, offset in [('raw', np.zeros(3)), ('registered', delta)]:
        for name, xyz in paths.items():
            error = xyz+offset-ref
            for label, mask in parts.items():
                rows.append([frame, label, name, *metrics(error[mask])])
                if label == 'outage':
                    print(frame, label, name, np.round(rows[-1][4:8], 3))
    table(out/'metrics.csv', 'frame,period,mode,n,h_rms,u_rms,xyz_rms,h_p95,h_max,h_end,xyz_p95', rows)
    header = ['elapsed_s', 'stamp']+[f'{name}_{axis}' for name in ['reference', *paths] for axis in 'enu']
    table(out/'variants.csv', ','.join(header), np.column_stack([elapsed, grid, ref, *paths.values()]))
    plot(out, elapsed, paths, ref, delta, cut-grid[0])


def plot(out, t, paths, ref, delta, boundary):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    for ax, label in zip(axes, ['Horizontal error (m)', 'Horizontal error (m)', 'Vertical error (m)']):
        ax.axvspan(0, boundary, color='#dce8f1', alpha=.55)
        ax.axvline(boundary, ls='--', lw=1, color='#495969')
        ax.grid(alpha=.18)
        ax.set_ylabel(label)
        ax.set_xlim(0, t[-1])
    colors = {'p0': '#667585', 'full_baro': '#027b70', 'direct_baro': '#df7d16', 'full': '#5157b8', 'adaptive_baro': '#027b70', 'adaptive': '#5157b8'}
    preferred = next((n for n in ('adaptive_baro', 'full_baro', 'adaptive', 'full', 'direct_baro', 'direct', 'single', 'imu') if n in paths))
    for name in dict.fromkeys(['p0', 'adaptive', 'direct_baro', preferred]):
        if name not in paths:
            continue
        error = paths[name]-ref
        for i, ax in enumerate(axes):
            if (i == 0 and name not in ('p0', preferred)) or (i > 0 and name == 'p0'):
                continue
            e = error if i == 0 else error+delta
            y = np.linalg.norm(e[:, :2], axis=1) if i < 2 else e[:, 2]
            ax.plot(t, y, lw=1.35, color=colors.get(name, '#027b70'), label=name.replace('_', ' + '))
    for ax in axes[:2]:
        ax.legend(loc='upper right', ncol=3, fontsize=8)
    axes[0].set_title('0614-3   |   Original coordinates   |   156 GNSS disabled at 300 s', loc='left')
    axes[1].set_title('Common frame   |   One translation from pre-cut RTK for all estimates', loc='left')
    axes[-1].set_xlabel('Time since first P0 solution (s)')
    fig.tight_layout()
    fig.savefig(out/'errors.png', dpi=155)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, default=OUT)
    ap.add_argument('--seed-nav', type=Path, default=P0)
    ap.add_argument('--gnss156-bag', type=Path,
                    help='replace 156 GNSS with /gnss_origin from this bag, retaining 156 UWB observations')
    ap.add_argument('--network-shift', type=float, nargs=3, default=None,
                    metavar=('E', 'N', 'U'),
                    help='translate 153, 154 and fixed anchor into the 156/L3 GNSS ENU frame')
    ap.add_argument('--no-registration', action='store_true',
                    help='skip reading L3 GNSS for a score-only frame translation')
    ap.add_argument('--reference-156-gnss', action='store_true',
                    help='score against 156 GNSS samples in the input bag instead of the L3 reference file')
    ap.add_argument('--cache', type=Path, help='Optional directory for extracted data from this sortie')
    ap.add_argument('--range-sigma', type=float, default=.35)
    ap.add_argument('--height-sigma', type=float, default=4.)
    ap.add_argument('--peer-scale', type=float, default=2.)
    ap.add_argument('--gate', type=float, default=3.)
    ap.add_argument('--shift', type=float, default=0., help='post-cut initial guess perturbation in metres')
    choices = ['imu', 'single', 'direct', 'full', 'direct_baro', 'full_baro', 'adaptive', 'adaptive_baro']
    ap.add_argument('--modes', nargs='+', choices=choices, default=choices)
    args = ap.parse_args()
    if min(args.range_sigma, args.height_sigma, args.peer_scale, args.gate) <= 0:
        ap.error('noise and gate parameters must be positive')
    out = args.out
    out.mkdir(exist_ok=True, parents=True)
    p0 = np.loadtxt(args.seed_nav)
    t0, end = p0[0, 2], p0[-1, 2]
    if abs(t0-1780479391.59) > 1 or abs(end-1780480384.43) > 1:
        raise ValueError('expected complete 0614-3 P0 replay')
    cut = t0+300
    last_update = p0[np.where(np.diff(p0[:, 0]) > 0)[0][-1]+1, 2]
    if abs(last_update-cut) > .2:
        raise ValueError('P0 cutoff mismatch')
    grid = np.r_[t0+np.arange(0., end-t0), end]
    with tempfile.TemporaryDirectory() as tmp:
        cache = args.cache or Path(tmp)
        cache.mkdir(exist_ok=True, parents=True)
        src = cache/('mr0614raw_l3gnss.npz' if args.gnss156_bag else 'mr0614raw.npz')
        if not src.exists():
            extract(src, args.gnss156_bag)
        with np.load(src) as raw:
            origin = raw["f156"][0, 3:].tolist()
            enu, fixed, tracks, ranges, heights = prepare(raw, cut, grid)
            if args.network_shift is not None:
                shift = np.asarray(args.network_shift, dtype=float)
                for node in (153, 154):
                    t, xyz, quality = tracks[node]
                    tracks[node] = (t, xyz + shift, quality)
                fixed = fixed + shift
                for node in heights:
                    heights[node] = heights[node] + shift[2]
            table(out/'geometry.csv', 'elapsed_s,peer_weight_sqrt', zip(grid-t0, geometry_weight(grid, tracks, fixed)))
            records, cal = measurements(grid, cut, tracks, ranges, fixed, args.gate)
            pims = inertial(grid, raw['imu'])
        if len(records) == 0:
            raise ValueError('no range factors')
        table(out/'calibration.csv', 'source,target,n_fixed,n_far,bias_m,median_abs_dev_m,raw,kept', cal)
        paths = {'p0': continuous(p0[:, 2], positions(p0, enu), grid)}
        stats, errors = [], []
        for mode in args.modes:
            state, residual, log = optimize(grid, cut, p0, enu, fixed, tracks, heights,
                                            pims, records, mode, args)
            paths[mode] = state[156]
            stats.append(log)
            errors.extend([[mode, *r] for r in residual])
            if mode.startswith(('adaptive', 'full')):
                header = 'elapsed_s,'+','.join(f'n{n}_{j}' for n in sorted(state) for j in 'enu')
                table(out/f'nodes_{mode}.csv', header,
                      np.column_stack([grid-t0]+[state[n] for n in sorted(state)]))
        table(out/'solves.csv', 'mode,gnss156,ranges,iterations,cost0,cost1,bax,bay,baz,bgx,bgy,bgz', stats)
        table(out/'links.csv', 'mode,a,b,index,corrected_m,residual_m', errors)
        if args.no_registration:
            delta, samples = np.zeros(3), np.zeros((0, 3))
        else:
            l3file = cache/'mrreg.npy'
            if not l3file.exists():
                registration(l3file, cut)
            delta, samples = translation(np.load(l3file), tracks, t0, cut, enu)
        metadata = dict(start=t0, end=end, cut=cut, last_p0_update=last_update,
                        translation_enu_m=delta.tolist(), translation_n=len(samples),
                        translation_mad_m=np.median(abs(samples-delta), axis=0).tolist(),
                        origin_degrees_m=origin, params=vars(args))
        (out/'settings.json').write_text(json.dumps(metadata, indent=2, default=str))
        evaluate(out, grid, cut, paths, enu, delta, args.reference_156_gnss)


if __name__ == '__main__':
    main()
