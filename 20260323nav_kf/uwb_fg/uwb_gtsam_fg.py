#!/usr/bin/env python3
"""Offline GTSAM factor graph v2: IMU preintegration + delta-p UWB ranges.

Single constant IMU bias per window (truth-fit shows it is stable to ~1e-3 m/s^2
over 60-120 s).  States: Pose3/velocity at node_dt; one bias key.
"""
import argparse, math, time, json, os
import numpy as np
import gtsam

DATA_DIR = os.environ.get('UWBFG_DATA_DIR', '/tmp/fgdata')
TRUTH = os.path.join(DATA_DIR, 'truth.csv')
EKF = os.path.join(DATA_DIR, 'ekf.csv')
IMU = os.path.join(DATA_DIR, 'imu.csv')
RANGE = os.path.join(DATA_DIR, 'range.csv')
CUT = 271.0  # eval time a maps to truth_start + CUT + a (this dataset)
T_NED2ENU = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])


def quat_R(q):
    w, x, y, z = q
    n = w * w + x * x + y * y + z * z
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def load_csv(path):
    a = np.loadtxt(path, delimiter=',', skiprows=1)
    return a[np.argsort(a[:, 0])]


D_TRUTH = load_csv(TRUTH)
D_EKF = load_csv(EKF)
D_IMU = load_csv(IMU)
D_RNG = load_csv(RANGE)
T0 = D_TRUTH[0, 0]


def enu_pos(r):
    return np.array([r[2], r[1], -r[3]])


def enu_vel(r):
    return np.array([r[5], r[4], -r[6]])


def quat_slerp(qa, qb, u):
    qa = np.asarray(qa, float); qb = np.asarray(qb, float)
    d = float(qa @ qb)
    if d < 0:
        qb = -qb; d = -d
    if d > 0.9995:
        q = qa + u * (qb - qa)
        return q / np.linalg.norm(q)
    th0 = math.acos(max(-1.0, min(1.0, d)))
    th = th0 * u
    q2 = qb - qa * d
    q2 /= np.linalg.norm(q2)
    return qa * math.cos(th) + q2 * math.sin(th)


def state_at(D, t):
    j = int(np.searchsorted(D[:, 0], t))
    if j <= 0:
        return state_from(D[0])
    if j >= len(D):
        return state_from(D[-1])
    a, b = D[j - 1], D[j]
    u = (t - a[0]) / (b[0] - a[0])
    p = (1 - u) * enu_pos(a) + u * enu_pos(b)
    v = (1 - u) * enu_vel(a) + u * enu_vel(b)
    q = quat_slerp(a[7:11], b[7:11], u)
    R = gtsam.Rot3(T_NED2ENU @ quat_R(q))
    return gtsam.Pose3(R, gtsam.Point3(*p)), v


def state_from(row):
    R = gtsam.Rot3(T_NED2ENU @ quat_R(row[7:11]))
    return gtsam.Pose3(R, gtsam.Point3(*enu_pos(row))), enu_vel(row)


def range_factor(P_enu, raw, c, dp_enu, sigma, key):
    def err(this, values, jacobians, _P=P_enu, _raw=raw, _c=c, _dp=dp_enu):
        pose = values.atPose3(this.keys()[0])
        p = np.array(pose.translation())
        v = _P - p
        d = max(np.linalg.norm(v), 1e-3)
        u = v / d
        r = d + _c + float(u @ _dp) - _raw
        if jacobians is not None:
            Jp = -u - (_dp - u * float(u @ _dp)) / d
            J = np.zeros((1, 6))
            J[0, 3:6] = Jp @ pose.rotation().matrix()  # Pose3 tangent is body-frame
            jacobians[0] = J
        return np.array([r])
    return gtsam.CustomFactor(gtsam.noiseModel.Isotropic.Sigma(1, sigma), [key], err)


def position_prior_factor(P_ekf, cov, key):
    """World-frame position prior p - p_ekf with full 3x3 covariance."""
    def err(this, values, jacobians, _P=P_ekf):
        pose = values.atPose3(this.keys()[0])
        p = np.array(pose.translation())
        r = p - _P
        if jacobians is not None:
            J = np.zeros((3, 6))
            J[:, 3:6] = pose.rotation().matrix()  # Pose3 translation tangent is body-frame
            jacobians[0] = J
        return r
    return gtsam.CustomFactor(gtsam.noiseModel.Gaussian.Covariance(cov), [key], err)


def run(a, W, node_dt=0.1, sig_range=5.0, sig_pos0=10.0, sig_rot0_deg=3.0,
        sig_vel0=1.0, bias_acc=(0.0, 0.0, 0.0), bias_gyr=(0.0, 0.0, 0.0),
        sig_acc_bias0=0.2, sig_gyr_bias0=0.01, bias_fix=False,
        imu_gyr_sig=0.01, imu_acc_sig=0.1, init='ekf',
        max_iter=50, save=None, verbose=True,
        ekf_pos_prior=0.0, ekf_rot_prior_deg=0.0, ekf_vel_prior=0.0, cut=None,
        null_prior=False, null_sigma=2.0, obs_sigma=50.0, null_ratio=0.2,
        null_every=1, null_window=10.0):
    global CUT
    if cut is not None:
        CUT = cut
    t0 = T0 + CUT + a
    t1 = t0 + W
    N = int(round(W / node_dt)) + 1
    tn = t0 + node_dt * np.arange(N)
    D0 = D_TRUTH if init == 'truth' else D_EKF

    b0 = gtsam.imuBias.ConstantBias(np.array(bias_acc, float), np.array(bias_gyr, float))
    B = gtsam.symbol('b', 0)
    init_vals = gtsam.Values()
    init_vals.insert(B, b0)
    X = [gtsam.symbol('x', i) for i in range(N)]
    V = [gtsam.symbol('v', i) for i in range(N)]
    ekf_xyz, ekf_vel = np.zeros((N, 3)), np.zeros((N, 3))
    for i, t in enumerate(tn):
        pose, vel = state_at(D0, t)
        init_vals.insert(X[i], pose)
        init_vals.insert(V[i], vel)
        ep, ev = state_at(D_EKF, t)
        ekf_xyz[i] = np.array(ep.translation()); ekf_vel[i] = ev

    graph = gtsam.NonlinearFactorGraph()
    p0, v0 = state_at(D0, t0)
    graph.add(gtsam.PriorFactorPose3(X[0], p0, gtsam.noiseModel.Diagonal.Sigmas(
        np.r_[np.full(3, math.radians(sig_rot0_deg)), np.full(3, sig_pos0)])))
    graph.add(gtsam.PriorFactorVector(V[0], v0, gtsam.noiseModel.Isotropic.Sigma(3, sig_vel0)))
    if ekf_pos_prior > 0 or ekf_vel_prior > 0:
        # Reference-trajectory regularization: anchors the range nullspace to the
        # EKF state hold without preventing correction in observable directions.
        for i, t in enumerate(tn):
            ep, ev = state_at(D_EKF, t)
            if ekf_pos_prior > 0:
                graph.add(gtsam.PriorFactorPose3(X[i], ep, gtsam.noiseModel.Diagonal.Sigmas(
                    np.r_[np.full(3, math.radians(ekf_rot_prior_deg) if ekf_rot_prior_deg > 0 else 1e6),
                          np.full(3, ekf_pos_prior)])))
            if ekf_vel_prior > 0:
                graph.add(gtsam.PriorFactorVector(V[i], ev, gtsam.noiseModel.Isotropic.Sigma(3, ekf_vel_prior)))
    sb = np.full(6, 1e-5) if bias_fix else np.r_[np.full(3, sig_acc_bias0), np.full(3, sig_gyr_bias0)]
    graph.add(gtsam.PriorFactorConstantBias(B, b0, gtsam.noiseModel.Diagonal.Sigmas(sb)))

    params = gtsam.PreintegrationParams.MakeSharedU(9.81)
    params.setGyroscopeCovariance(np.eye(3) * imu_gyr_sig ** 2)
    params.setAccelerometerCovariance(np.eye(3) * imu_acc_sig ** 2)
    params.setIntegrationCovariance(np.eye(3) * 1e-8)

    ts = D_IMU[:, 0]
    dts = np.r_[np.diff(ts)[0], np.diff(ts)]
    imu_start = graph.size()
    for i in range(N - 1):
        ta, tb = tn[i], tn[i + 1]
        pim = gtsam.PreintegratedImuMeasurements(params, b0)
        k0 = np.searchsorted(ts, ta, side='right')
        k1 = np.searchsorted(ts, tb, side='right')
        for k in range(k0, k1):
            dt = dts[k]
            pim.integrateMeasurement(D_IMU[k, 4:7] / dt, D_IMU[k, 1:4] / dt, dt)
        graph.add(gtsam.ImuFactor(X[i], V[i], X[i + 1], V[i + 1], B, pim))

    range_start = graph.size()
    rng_info = []
    m = (D_RNG[:, 0] >= t0) & (D_RNG[:, 0] <= t1)
    for row in D_RNG[m]:
        i = int(round((row[0] - t0) / node_dt))
        if i < 0 or i >= N:
            continue
        P = np.array([row[3], row[2], -row[4]])
        dp = np.array([row[8], row[7], -row[9]])
        graph.add(range_factor(P, row[5], row[6], dp, sig_range, X[i]))
        rng_info.append((i, P, row[5], row[6], dp))

    null_info = None
    if null_prior:
        # Sliding-window range information, evaluated at the EKF reference.
        # Weak eigenvectors get a strong prior (state hold); strong eigenvectors
        # stay free so the factor graph can smooth/correct them.
        ii = np.array([x[0] for x in rng_info], dtype=int)
        PP = np.array([x[1] for x in rng_info]) if rng_info else np.zeros((0, 3))
        half = max(1, int(round(null_window / node_dt / 2)))
        ratios = []
        n_weak = 0
        for i in range(0, N, max(1, null_every)):
            sel = np.where(np.abs(ii - i) <= half)[0]
            H = PP[sel] - ekf_xyz[i]
            d = np.maximum(np.linalg.norm(H, axis=1, keepdims=True), 1e-3)
            H = H / d
            J = H.T @ H
            w, Vv = np.linalg.eigh(J)
            ratios.append(w[0] / max(w[-1], 1e-12))
            if w[-1] < 1e-9:
                sig = np.full(3, null_sigma)
            else:
                thr = null_ratio * w[-1]
                sig = np.where(w < thr, null_sigma, obs_sigma)
            if np.any(w < thr):
                n_weak += 1
            cov = Vv @ np.diag(sig ** 2) @ Vv.T
            graph.add(position_prior_factor(ekf_xyz[i], cov, X[i]))
        null_info = (np.array(ratios),)
        if verbose:
            print(f'  nullspace sliding {null_window:.1f}s: ratio min {np.min(ratios):.3f} '
                  f'med {np.median(ratios):.3f}; nodes with weak dir {n_weak}/{len(ratios)}')
    if verbose:
        print(f'window eval {a}..{a+W}  nodes={N}  IMU={sum(1 for t in ts if t0 < t <= t1)}  '
              f'ranges={len(rng_info)}  factors={graph.size()}')

    t_start = time.time()
    lm = gtsam.LevenbergMarquardtParams()
    lm.setMaxIterations(max_iter)
    lm.setRelativeErrorTol(1e-6)
    lm.setVerbosityLM('SILENT')
    result = gtsam.LevenbergMarquardtOptimizer(graph, init_vals, lm).optimize()
    dt_opt = time.time() - t_start

    def comp(vals):
        return (sum(graph.at(i).error(vals) for i in range(3, imu_start)),
                sum(graph.at(i).error(vals) for i in range(imu_start, range_start)),
                sum(graph.at(i).error(vals) for i in range(range_start, graph.size())))
    if verbose:
        print(f'opt {dt_opt:.1f}s  err {graph.error(init_vals):.1f} -> {graph.error(result):.1f}')
        print('  components init (priors/IMU/range):', [round(x, 1) for x in comp(init_vals)])
        print('  components opt  (priors/IMU/range):', [round(x, 1) for x in comp(result)])

    # errors vs truth
    fg_xyz = np.array([np.array(result.atPose3(X[i]).translation()) for i in range(N)])
    tt = np.array([t for t in D_TRUTH[:, 0] if t0 <= t <= t1])
    tp = np.array([enu_pos(r) for r in D_TRUTH[(D_TRUTH[:, 0] >= t0) & (D_TRUTH[:, 0] <= t1)]])
    fg_err = np.array([np.linalg.norm(fg_xyz[i] - tp[int(np.argmin(np.abs(tt - tn[i])))])
                       for i in range(N)])
    ekf_err = np.array([np.linalg.norm(ekf_xyz[i] - tp[int(np.argmin(np.abs(tt - tn[i])))])
                        for i in range(N)])

    def at_lag(lag):
        i = int(np.argmin(np.abs(tn - (t1 - lag))))
        return fg_err[i], ekf_err[i]
    out = dict(end_fg=float(fg_err[-1]), end_ekf=float(ekf_err[-1]),
               rms_fg=float(np.sqrt((fg_err ** 2).mean())),
               rms_ekf=float(np.sqrt((ekf_err ** 2).mean())),
               bias_acc=np.array(result.atConstantBias(B).accelerometer()).tolist(),
               bias_gyr=np.array(result.atConstantBias(B).gyroscope()).tolist(),
               dt_opt=dt_opt, N=N, nrng=len(rng_info), t0=float(t0), t1=float(t1))
    # range residual at result
    rr = []
    per_time = {}
    for (i, P, raw, c, dp) in rng_info:
        p = fg_xyz[i]
        v = P - p; d = np.linalg.norm(v); u = v / max(d, 1e-3)
        r = d + c + float(u @ dp) - raw
        rr.append(r)
        per_time.setdefault(i, []).append(r)
    rr = np.array(rr)
    out['range_rms'] = float(np.sqrt((rr ** 2).mean()))
    out['range_mean'] = float(rr.mean())
    # truth values cost for comparison
    truth_vals = gtsam.Values()
    truth_vals.insert(B, b0)
    for i, t in enumerate(tn):
        pose, vel = state_at(D_TRUTH, t)
        truth_vals.insert(X[i], pose); truth_vals.insert(V[i], vel)
    out['err_truth_init'] = float(graph.error(truth_vals))
    out['err_opt'] = float(graph.error(result))
    if verbose:
        print(f'  END FG {out["end_fg"]:.2f} EKF {out["end_ekf"]:.2f} | '
              f'lag10 FG {at_lag(10)[0]:.2f} EKF {at_lag(10)[1]:.2f} | '
              f'lag20 FG {at_lag(20)[0]:.2f} EKF {at_lag(20)[1]:.2f}')
        print(f'  RMS FG {out["rms_fg"]:.2f} EKF {out["rms_ekf"]:.2f} | '
              f'range rms {out["range_rms"]:.2f} | cost truth-init {out["err_truth_init"]:.1f} '
              f'opt {out["err_opt"]:.1f}')
        print('  bias acc', np.round(out['bias_acc'], 4), 'gyr', np.round(out['bias_gyr'], 5))
    if save:
        np.savez(save, t=tn, fg=fg_xyz, ekf=ekf_xyz, truth=tt, truth_xyz=tp,
                 fg_err=fg_err, ekf_err=ekf_err, bias_acc=out['bias_acc'],
                 bias_gyr=out['bias_gyr'], range_rows=np.array([(i, r) for (i, _, _, _, _), r in zip(rng_info, rr)]))
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--start', type=float, default=450.0)
    ap.add_argument('--win', type=float, default=60.0)
    ap.add_argument('--node-dt', type=float, default=0.1)
    ap.add_argument('--sig-range', type=float, default=5.0)
    ap.add_argument('--sig-pos0', type=float, default=10.0)
    ap.add_argument('--sig-rot0-deg', type=float, default=3.0)
    ap.add_argument('--sig-vel0', type=float, default=1.0)
    ap.add_argument('--bias-acc', type=float, nargs=3, default=[0.0, 0.0, 0.0])
    ap.add_argument('--bias-gyr', type=float, nargs=3, default=[0.0, 0.0, 0.0])
    ap.add_argument('--sig-acc-bias0', type=float, default=0.2)
    ap.add_argument('--sig-gyr-bias0', type=float, default=0.01)
    ap.add_argument('--bias-fix', action='store_true')
    ap.add_argument('--imu-gyr-sig', type=float, default=0.01)
    ap.add_argument('--imu-acc-sig', type=float, default=0.1)
    ap.add_argument('--init', choices=['ekf', 'truth'], default='ekf')
    ap.add_argument('--max-iter', type=int, default=50)
    ap.add_argument('--save', default=None)
    ap.add_argument('--ekf-pos-prior', type=float, default=0.0)
    ap.add_argument('--ekf-rot-prior-deg', type=float, default=0.0)
    ap.add_argument('--ekf-vel-prior', type=float, default=0.0)
    ap.add_argument('--null-prior', action='store_true')
    ap.add_argument('--null-sigma', type=float, default=2.0,
                    help='prior sigma along weak range directions [m]')
    ap.add_argument('--obs-sigma', type=float, default=50.0,
                    help='prior sigma along observable range directions [m]')
    ap.add_argument('--null-ratio', type=float, default=0.2,
                    help='eigenvalue ratio below which a direction is weak')
    ap.add_argument('--null-window', type=float, default=10.0,
                    help='sliding window for LOS information [s]')
    ap.add_argument('--null-every', type=int, default=1)
    ap.add_argument('--cut', type=float, default=271.0,
                    help='eval-time offset from truth start (default 271 s for this dataset)')
    args = ap.parse_args()
    run(args.start, args.win, args.node_dt, args.sig_range, args.sig_pos0,
        args.sig_rot0_deg, args.sig_vel0, args.bias_acc, args.bias_gyr,
        args.sig_acc_bias0, args.sig_gyr_bias0, args.bias_fix,
        args.imu_gyr_sig, args.imu_acc_sig, args.init, args.max_iter, args.save,
        ekf_pos_prior=args.ekf_pos_prior, ekf_rot_prior_deg=args.ekf_rot_prior_deg,
        ekf_vel_prior=args.ekf_vel_prior, cut=args.cut,
        null_prior=args.null_prior, null_sigma=args.null_sigma,
        obs_sigma=args.obs_sigma, null_ratio=args.null_ratio,
        null_every=args.null_every, null_window=args.null_window)
