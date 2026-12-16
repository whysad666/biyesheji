#!/usr/bin/env python3
"""Export bag/INS states to CSV for uwb_gtsam_fg.py.

Outputs (in --out):
  truth.csv  t,pn,pe,pd,vn,ve,vd,qw,qx,qy,qz
  ekf.csv    same columns (use any nav result file as the "EKF" reference)
  imu.csv    t,dtx,dty,dtz,dvx,dvy,dvz   (per-sample body increments)
  range.csv  t,aid,px,py,pz,raw,c,dpn,dpe,dpd  (all NED)

Positions/origin use the mean lat/lon/alt of --ref. Peer UWB positions in
/range are lat/lon/alt; they are converted with the same origin.
--calib is a range_calib CSV with columns anchor_id,b_init,dp_n,dp_e,dp_d
(the delta-p calibration used by the EKF). Missing anchors get zeros.
"""
import argparse
import csv
import math
import os

import numpy as np
import rosbag

R = 6378137.0


def load_nav(path):
    t, vel, rpy, blh = [], [], [], []
    with open(path) as f:
        for line in f:
            q = line.split()
            if len(q) < 14:
                continue
            t.append(float(q[2]))
            rpy.append([float(q[5]), float(q[6]), float(q[7])])
            vel.append([float(q[8]), float(q[9]), float(q[10])])
            blh.append([float(q[11]), float(q[12]), float(q[13])])
    t = np.array(t)
    vel = np.array(vel)
    rpy = np.array(rpy)
    blh = np.array(blh)
    o = np.argsort(t)
    return t[o], vel[o], rpy[o], blh[o]


def q_from_rpy(r, p, y):
    cr, sr = math.cos(math.radians(r) / 2), math.sin(math.radians(r) / 2)
    cp, sp = math.cos(math.radians(p) / 2), math.sin(math.radians(p) / 2)
    cy, sy = math.cos(math.radians(y) / 2), math.sin(math.radians(y) / 2)
    # NED <- FRD: Rz(yaw) Ry(pitch) Rx(roll)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return np.array([w, x, y, z])


def load_calib(path):
    cal = {}
    if not path:
        return cal
    with open(path) as f:
        for row in csv.DictReader(f):
            aid = int(row['anchor_id'])
            cal[aid] = (float(row['b_init']),
                        float(row.get('dp_n', 0.0) or 0.0),
                        float(row.get('dp_e', 0.0) or 0.0),
                        float(row.get('dp_d', 0.0) or 0.0))
    return cal


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--ref', required=True, help='reference nav txt (truth)')
    ap.add_argument('--nav', required=True, help='nav txt to compare (EKF delta-p result)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--calib', default='', help='range_calib CSV with dp_n/dp_e/dp_d')
    ap.add_argument('--imu-topic', default='/zh_origin')
    ap.add_argument('--range-topic', default='/range')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    rt, rv, rr, rb = load_nav(args.ref)
    nt, nv, nr, nb = load_nav(args.nav)
    lat0 = math.radians(rb[:, 0].mean())
    lon0 = math.radians(rb[:, 1].mean())
    alt0 = rb[:, 2].mean()

    def ned(la, lo, al):
        return np.array([(la - lat0) * R,
                         (lo - lon0) * R * math.cos(lat0),
                         -(al - alt0)])

    with open(os.path.join(args.out, 'truth.csv'), 'w') as f:
        f.write('t,pn,pe,pd,vn,ve,vd,qw,qx,qy,qz\n')
        for i, t in enumerate(rt):
            p = ned(math.radians(rb[i, 0]), math.radians(rb[i, 1]), rb[i, 2])
            q = q_from_rpy(*rr[i])
            f.write(f'{t},{p[0]},{p[1]},{p[2]},{rv[i, 0]},{rv[i, 1]},{rv[i, 2]},'
                    f'{q[0]},{q[1]},{q[2]},{q[3]}\n')

    with open(os.path.join(args.out, 'ekf.csv'), 'w') as f:
        f.write('t,pn,pe,pd,vn,ve,vd,qw,qx,qy,qz\n')
        for i, t in enumerate(nt):
            p = ned(math.radians(nb[i, 0]), math.radians(nb[i, 1]), nb[i, 2])
            q = q_from_rpy(*nr[i])
            f.write(f'{t},{p[0]},{p[1]},{p[2]},{nv[i, 0]},{nv[i, 1]},{nv[i, 2]},'
                    f'{q[0]},{q[1]},{q[2]},{q[3]}\n')

    with open(os.path.join(args.out, 'imu.csv'), 'w') as f:
        f.write('t,dtx,dty,dtz,dvx,dvy,dvz\n')
        for _, m, _ in rosbag.Bag(args.bag, 'r').read_messages(topics=[args.imu_topic]):
            d = m.data
            if len(d) < 8:
                continue
            f.write(f'{d[0]},{d[2]},{d[3]},{d[4]},{d[5]},{d[6]},{d[7]}\n')

    cal = load_calib(args.calib)
    with open(os.path.join(args.out, 'range.csv'), 'w') as f:
        f.write('t,aid,px,py,pz,raw,c,dpn,dpe,dpd\n')
        for _, m, _ in rosbag.Bag(args.bag, 'r').read_messages(topics=[args.range_topic]):
            d = m.data
            if len(d) < 6:
                continue
            t = float(d[0])
            i = 1
            while i + 4 < len(d):
                aid = int(d[i])
                p = ned(float(d[i + 1]), float(d[i + 2]), float(d[i + 3]))
                raw = float(d[i + 4])
                c, dn, de, dd = cal.get(aid, (0.0, 0.0, 0.0, 0.0))
                f.write(f'{t},{aid},{p[0]},{p[1]},{p[2]},{raw},{c},{dn},{de},{dd}\n')
                i += 5
    print(f'exported to {args.out}')


if __name__ == '__main__':
    main()
