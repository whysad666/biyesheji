#!/usr/bin/env python3
"""Replay an offline nav txt as /gi_nav Float64MultiArray, driven by /zh_origin time."""
import math
import rospy
from std_msgs.msg import Float64MultiArray

import argparse
ap = argparse.ArgumentParser()
ap.add_argument('--nav', default='/tmp/dp_confirm/1796901154nav.txt')
ap.add_argument('--topic', default='/gi_nav')
ARGS = ap.parse_args()
NAV = ARGS.nav
R2D = 180.0 / math.pi
RS2DH = R2D * 3600.0


def load(path):
    rows = []
    for line in open(path):
        q = line.split()
        if len(q) < 35:
            continue
        rows.append(q)
    rows.sort(key=lambda q: float(q[2]))
    return rows


def main():
    rospy.init_node('nav_bridge')
    rows = load(NAV)
    pub = rospy.Publisher(ARGS.topic, Float64MultiArray, queue_size=200)
    idx = [0]
    print('loaded', len(rows), 'rows', rows[0][2], rows[-1][2])

    def cb(msg):
        if len(msg.data) < 1:
            return
        t = msg.data[0]
        out = 0
        while idx[0] < len(rows):
            q = rows[idx[0]]
            tr = float(q[2])
            if tr > t + 1e-4:
                break
            if tr < t - 1.0:
                idx[0] += 1
                continue
            lat = float(q[11]) / R2D
            m = Float64MultiArray()
            d = m.data
            d.extend([tr, float(q[3]), float(q[4]),
                      float(q[5]), float(q[6]), float(q[7]),
                      float(q[8]), float(q[9]), float(q[10]),
                      float(q[11]), float(q[12]), float(q[13])])
            # biases back to SI
            d.extend([float(q[14 + i]) / RS2DH for i in range(3)])
            d.extend([float(q[17 + i]) * 9.79e-6 for i in range(3)])
            # position sigma NED [m]
            d.append(float(q[32]) / R2D * 6378137.0)
            d.append(float(q[33]) / R2D * 6378137.0 * math.cos(lat))
            d.append(float(q[34]))
            pub.publish(m)
            idx[0] += 1
            out += 1
        if out and idx[0] % 100 == 0:
            print('published rows up to', idx[0], 't', t)

    rospy.Subscriber('/zh_origin', Float64MultiArray, cb, queue_size=2000)
    rospy.spin()


if __name__ == '__main__':
    main()
