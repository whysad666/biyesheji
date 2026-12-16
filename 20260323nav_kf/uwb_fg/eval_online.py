#!/usr/bin/env python3
"""Evaluate /tmp/uwb_smoothed.csv against truth, baseline, path_off and delta-p EKF.

Eval time a means truth_start + 271 + a (same convention as the reports).
"""
import argparse
import glob
import math
import os

import numpy as np

DEFAULT_TRUTH = '/home/whysad/实验数据处理/nav_outputs/1784029182nav.txt'
DEFAULT_BASE = '/home/whysad/实验数据处理/nav_outputs/uwb_comp_baseline_full_fix/1793970547nav.txt'
DEFAULT_PATH = '/home/whysad/实验数据处理/nav_outputs/uwb_comp_sb_long_path_off/1796042548nav.txt'
DEFAULT_DP = '/tmp/dp_confirm/1796901154nav.txt'
CUT = 271.0
R = 6378137.0


def load_nav(path):
    t, blh = [], []
    for line in open(path):
        q = line.split()
        if len(q) < 14:
            continue
        t.append(float(q[2]))
        blh.append([float(q[11]), float(q[12]), float(q[13])])
    t = np.array(t)
    blh = np.array(blh)
    o = np.argsort(t)
    return t[o], blh[o]


def load_smoothed(path):
    t, blh = [], []
    for line in open(path):
        q = line.split(',')
        if q[0] == 't' or len(q) < 4:
            continue
        t.append(float(q[0]))
        blh.append([float(q[1]), float(q[2]), float(q[3])])
    return np.array(t), np.array(blh)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--truth', default=DEFAULT_TRUTH)
    ap.add_argument('--baseline', default=DEFAULT_BASE)
    ap.add_argument('--pathoff', default=DEFAULT_PATH)
    ap.add_argument('--dp', default=DEFAULT_DP)
    ap.add_argument('--smoothed', default='/tmp/uwb_smoothed.csv')
    ap.add_argument('--ekf', default='', help='optional EKF nav txt from the smoother run')
    ap.add_argument('--dump-root', default='/tmp/uwb_smoother_test')
    args = ap.parse_args()

    rt, rb = load_nav(args.truth)
    lat0 = math.radians(rb[:, 0].mean())
    lon0 = math.radians(rb[:, 1].mean())
    alt0 = rb[:, 2].mean()

    def enu(b):
        return np.c_[(np.radians(b[:, 1]) - lon0) * R * math.cos(lat0),
                     (np.radians(b[:, 0]) - lat0) * R,
                     b[:, 2] - alt0]

    tp = enu(rb)
    st, sb = load_smoothed(args.smoothed)
    sp = enu(sb)

    runs = {
        'baseline': load_nav(args.baseline),
        'path_off(raw)': load_nav(args.pathoff),
        'delta_p EKF': load_nav(args.dp),
    }
    ekf_path = args.ekf
    if not ekf_path:
        cands = sorted(glob.glob(os.path.join(args.dump_root, '*nav.txt')),
                       key=os.path.getmtime)
        if cands:
            ekf_path = cands[-1]
    if ekf_path:
        runs['smoother-run EKF'] = load_nav(ekf_path)
        print('EKF nav:', ekf_path)

    print('smoothed CSV:', args.smoothed, 'points:', len(st))
    print('eval range: %.0f .. %.0f s' %
          (st[0] - rt[0] - CUT, st[-1] - rt[0] - CUT))
    print()

    def eval_window(lo, hi, label):
        tlo = rt[0] + CUT + lo
        thi = rt[0] + CUT + hi
        m = (st >= tlo) & (st <= thi)
        idx = np.where(m)[0]
        if len(idx) == 0:
            return
        print(f'--- eval {lo:.0f}-{hi:.0f} s  ({len(idx)} points) ---')
        print(f'{"run":18s} {"H RMS":>8s} {"3D RMS":>8s}')
        for name, (t, b) in runs.items():
            ep = enu(b)
            err_h, err_3d = [], []
            for i in idx:
                tt = st[i]
                if tt < t[0] or tt > t[-1]:
                    continue
                p = np.array([np.interp(tt, t, ep[:, j]) for j in range(3)])
                pt = np.array([np.interp(tt, rt, tp[:, j]) for j in range(3)])
                err_h.append(np.linalg.norm(p[:2] - pt[:2]))
                err_3d.append(np.linalg.norm(p - pt))
            if err_3d:
                print(f'{name:18s} {np.sqrt(np.mean(np.square(err_h))):8.2f} '
                      f'{np.sqrt(np.mean(np.square(err_3d))):8.2f}')
        err_h, err_3d = [], []
        for i in idx:
            tt = st[i]
            if tt < rt[0] or tt > rt[-1]:
                continue
            pt = np.array([np.interp(tt, rt, tp[:, j]) for j in range(3)])
            err_h.append(np.linalg.norm(sp[i][:2] - pt[:2]))
            err_3d.append(np.linalg.norm(sp[i] - pt))
        if err_3d:
            print(f'{"smoothed":18s} {np.sqrt(np.mean(np.square(err_h))):8.2f} '
                  f'{np.sqrt(np.mean(np.square(err_3d))):8.2f}')
        print()

    def eval_truth_window(lo, hi):
        tlo = rt[0] + lo
        thi = rt[0] + hi
        m = (st >= tlo) & (st <= thi)
        idx = np.where(m)[0]
        if len(idx) == 0:
            print(f'--- truth {lo:.0f}-{hi:.0f} s: no smoothed points ---')
            return
        print(f'--- truth {lo:.0f}-{hi:.0f} s  ({len(idx)} points) ---')
        print(f'{"run":18s} {"H RMS":>8s} {"3D RMS":>8s}')
        for name, (t, b) in runs.items():
            ep = enu(b)
            err_h, err_3d = [], []
            for i in idx:
                tt = st[i]
                if tt < t[0] or tt > t[-1]:
                    continue
                p = np.array([np.interp(tt, t, ep[:, j]) for j in range(3)])
                pt = np.array([np.interp(tt, rt, tp[:, j]) for j in range(3)])
                err_h.append(np.linalg.norm(p[:2] - pt[:2]))
                err_3d.append(np.linalg.norm(p - pt))
            if err_3d:
                print(f'{name:18s} {np.sqrt(np.mean(np.square(err_h))):8.2f} '
                      f'{np.sqrt(np.mean(np.square(err_3d))):8.2f}')
        err_h, err_3d = [], []
        for i in idx:
            tt = st[i]
            if tt < rt[0] or tt > rt[-1]:
                continue
            pt = np.array([np.interp(tt, rt, tp[:, j]) for j in range(3)])
            err_h.append(np.linalg.norm(sp[i][:2] - pt[:2]))
            err_3d.append(np.linalg.norm(sp[i] - pt))
        if err_3d:
            print(f'{"smoothed":18s} {np.sqrt(np.mean(np.square(err_h))):8.2f} '
                  f'{np.sqrt(np.mean(np.square(err_3d))):8.2f}')
        print()

    eval_window(-1e9, 1e9, 'all')
    eval_truth_window(0, 1005)
    eval_truth_window(0, 750)
    eval_truth_window(750, 1005)
    eval_truth_window(271, 1005)
    eval_window(450, 610, '')
    eval_window(450, 570, '')


if __name__ == '__main__':
    main()
