#!/usr/bin/env python3
"""Compare a VINS replay with the flight controller's GPS position (stage 3a).

Usage: compare_vins_gps.py <vins.bag> [--vins /vins_estimator/odometry]
                            [--gps /mavros/local_position/odom] [--align-s 60]

Both frames are gravity-aligned, so VINS is aligned to GPS with yaw + translation (4 DoF),
least squares on matched positions (GPS interpolated at the VINS times). Printed:
  * whole run: alignment on the whole run, error RMSE / max (shape agreement; GPS noise
    of 1-2 m is included);
  * drift: alignment on the first --align-s seconds only, then the error at the end divided
    by the distance flown (stage 3a: <= 2 %). The distance is the VINS path sampled every
    second (the GPS path would count the GPS jitter as distance);
  * jumps: VINS steps faster than 5 m/s (divergence or restart).
The camera-to-FCU lever arm (a few cm) is ignored.
"""
import argparse
import sys

import numpy as np
import rosbag


def load(bag, topic):
    rows = [(m.header.stamp.to_sec(), m.pose.pose.position.x, m.pose.pose.position.y,
             m.pose.pose.position.z) for _, m, _ in bag.read_messages([topic])]
    return np.array(rows).reshape(-1, 4)


def align_4dof(src, dst):
    """yaw R and t minimising |R src + t - dst|."""
    ms, md = src.mean(0), dst.mean(0)
    a, b = src[:, :2] - ms[:2], dst[:, :2] - md[:2]
    yaw = np.arctan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return R, md - R @ ms, yaw


def main():
    p = argparse.ArgumentParser()
    p.add_argument('bag')
    p.add_argument('--vins', default='/vins_estimator/odometry')
    p.add_argument('--gps', default='/mavros/local_position/odom')
    p.add_argument('--align-s', type=float, default=60.0)
    a = p.parse_args()
    bag = rosbag.Bag(a.bag)
    v, g = load(bag, a.vins), load(bag, a.gps)
    if len(v) < 10 or len(g) < 10:
        sys.exit('not enough messages: VINS %d, GPS %d' % (len(v), len(g)))
    keep = (v[:, 0] >= g[0, 0]) & (v[:, 0] <= g[-1, 0])
    v = v[keep]
    t = v[:, 0]
    gi = np.stack([np.interp(t, g[:, 0], g[:, k]) for k in (1, 2, 3)], 1)
    vp = v[:, 1:]
    dur = t[-1] - t[0]
    sec = np.minimum(np.searchsorted(t, np.arange(t[0], t[-1], 1.0)), len(t) - 1)
    dist = np.linalg.norm(np.diff(vp[sec], axis=0), axis=1).sum()
    print('VINS %d msgs over %.0f s (%.1f Hz); path %.1f m' % (len(v), dur, len(v) / dur, dist))

    R, tr, yaw = align_4dof(vp, gi)
    e = np.linalg.norm(vp @ R.T + tr - gi, axis=1)
    print('whole run: yaw %.1f deg, error RMSE %.2f m, max %.2f m, end %.2f m'
          % (np.degrees(yaw), np.sqrt((e ** 2).mean()), e.max(), e[-1]))

    first = t <= t[0] + a.align_s
    if first.sum() >= 10 and np.ptp(gi[first, :2], axis=0).max() > 1.0:
        R, tr, _ = align_4dof(vp[first], gi[first])
        e = np.linalg.norm(vp @ R.T + tr - gi, axis=1)
        print('drift (aligned on the first %.0f s): end error %.2f m = %.1f %% of %.1f m '
              '(stage 3a: <= 2 %%); max %.2f m' % (a.align_s, e[-1], 100 * e[-1] / max(dist, 1e-6),
                                                   dist, e.max()))
    else:
        print('drift: the first %.0f s move less than 1 m, use a later start or a longer '
              '--align-s' % a.align_s)

    dt = np.diff(t)
    speed = np.linalg.norm(np.diff(vp, axis=0), axis=1) / np.maximum(dt, 1e-3)
    jumps = np.flatnonzero(speed > 5.0)
    gaps = np.flatnonzero(dt > 0.5)
    print('jumps > 5 m/s: %d%s; gaps > 0.5 s: %d' % (
        len(jumps), (' (first at +%.1f s)' % (t[jumps[0]] - t[0])) if len(jumps) else '', len(gaps)))


if __name__ == '__main__':
    main()
