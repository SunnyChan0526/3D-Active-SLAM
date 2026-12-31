#!/usr/bin/env python3
"""Kalibr <-> VINS-Fusion config for the D435i (setup/kalibr/README.md).

  kalibr_to_vins.py factory-camchain <vins_config.yaml> <camchain.yaml>
      Kalibr camchain from the intrinsics VINS uses now (left.yaml / right.yaml, the
      factory-rectified infrared images) and the stereo baseline in body_T_cam1. Input for
      kalibr_calibrate_imu_camera when the camera-only calibration is skipped.

  kalibr_to_vins.py apply <camchain-imucam.yaml> <vins_config.yaml> <new_config.yaml>
      Writes a copy of the VINS config with body_T_cam0 / body_T_cam1 = inverse of Kalibr's
      T_cam_imu and td = timeshift_cam_imu. Prints the old and new values and sanity checks:
      the IMU is inside the D435i, so each camera should be within a few cm and a few degrees
      of it, and the time offset within tens of ms. The original config is not changed.

Kalibr: t_imu = t_cam + timeshift_cam_imu. VINS: image clock + td = IMU clock. So td = timeshift.
"""
import math
import os
import re
import sys

import numpy as np
import yaml

MAT = r'({name}: !!opencv-matrix\s*\n\s*rows: 4\s*\n\s*cols: 4\s*\n\s*dt: d\s*\n\s*data: )\[([^\]]*)\]'


def read_cv_yaml(path):
    text = open(path).read()
    return yaml.safe_load(re.sub(r'^%YAML:1\.0\s*\n', '', text))


def get_matrix(text, name):
    m = re.search(MAT.format(name=name), text)
    if not m:
        sys.exit('no %s in the VINS config' % name)
    return np.array([float(v) for v in m.group(2).replace('\n', ' ').split(',')]).reshape(4, 4)


def set_matrix(text, name, T):
    rows = [', '.join('%.9f' % v for v in T[i]) for i in range(4)]
    data = '[' + ',\n          '.join(rows) + ']'
    return re.sub(MAT.format(name=name), lambda m: m.group(1) + data, text, count=1)


def get_td(text):
    return float(re.search(r'^td:\s*([-0-9.eE+]+)', text, re.M).group(1))


def rot_deg(T):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(T[:3, :3]) - 1) / 2))))


def intrinsics(config_path, key):
    text = open(config_path).read()
    name = re.search(r'^%s:\s*"([^"]+)"' % key, text, re.M).group(1)
    c = read_cv_yaml(os.path.join(os.path.dirname(config_path), name))
    p = c['projection_parameters']
    d = c.get('distortion_parameters', {})
    return ([p['fx'], p['fy'], p['cx'], p['cy']],
            [d.get('k1', 0.0), d.get('k2', 0.0), d.get('p1', 0.0), d.get('p2', 0.0)],
            [c['image_width'], c['image_height']])


def factory_camchain(config_path, out_path):
    text = open(config_path).read()
    b0, b1 = get_matrix(text, 'body_T_cam0'), get_matrix(text, 'body_T_cam1')
    chain = {}
    for i, key in enumerate(('cam0_calib', 'cam1_calib')):
        k, d, res = intrinsics(config_path, key)
        cam = {'camera_model': 'pinhole', 'intrinsics': k, 'distortion_model': 'radtan',
               'distortion_coeffs': d, 'resolution': res,
               'rostopic': '/camera/infra%d/image_rect_raw' % (i + 1)}
        if i == 1:
            cam['T_cn_cnm1'] = (np.linalg.inv(b1) @ b0).tolist()
        chain['cam%d' % i] = cam
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    yaml.safe_dump(chain, open(out_path, 'w'), default_flow_style=None)
    print('wrote %s (baseline %.4f m)' % (out_path, np.linalg.norm((np.linalg.inv(b1) @ b0)[:3, 3])))


def apply(imucam_path, config_path, out_path):
    chain = yaml.safe_load(open(imucam_path))
    text = open(config_path).read()
    warnings = []
    for i in (0, 1):
        cam = chain.get('cam%d' % i)
        if cam is None or 'T_cam_imu' not in cam:
            sys.exit('cam%d / T_cam_imu missing in %s' % (i, imucam_path))
        old = get_matrix(text, 'body_T_cam%d' % i)
        new = np.linalg.inv(np.array(cam['T_cam_imu'], dtype=float))
        t, ang = np.linalg.norm(new[:3, 3]), rot_deg(new)
        print('body_T_cam%d: translation %s m (was %s), rotation %.2f deg from IMU (was %.2f)'
              % (i, np.round(new[:3, 3], 4), np.round(old[:3, 3], 4), ang, rot_deg(old)))
        if t > 0.08:
            warnings.append('cam%d is %.3f m from the IMU (expected < 0.08 m inside the D435i)' % (i, t))
        if ang > 5.0:
            warnings.append('cam%d is rotated %.1f deg from the IMU (expected < 5 deg)' % (i, ang))
        k_old, _, _ = intrinsics(config_path, 'cam%d_calib' % i)
        k_new = cam.get('intrinsics')
        if k_new and abs(k_new[0] - k_old[0]) / k_old[0] > 0.01:
            warnings.append('cam%d fx %.1f differs from the VINS file (%.1f) by more than 1 %%: '
                            'update left/right.yaml too, or check the calibration'
                            % (i, k_new[0], k_old[0]))
        text = set_matrix(text, 'body_T_cam%d' % i, new)
    base = np.linalg.norm(np.linalg.inv(np.array(chain['cam1']['T_cam_imu']))[:3, 3]
                          - np.linalg.inv(np.array(chain['cam0']['T_cam_imu']))[:3, 3])
    print('stereo baseline %.4f m (D435i: 0.050)' % base)
    if abs(base - 0.050) > 0.003:
        warnings.append('baseline %.4f m, expected 0.050 +- 0.003' % base)
    td = float(chain['cam0'].get('timeshift_cam_imu', 0.0))
    print('td: %.4f s (was %.4f)' % (td, get_td(text)))
    if abs(td) > 0.03:
        warnings.append('time offset %.1f ms is large (expected within +-30 ms)' % (td * 1000))
    text = re.sub(r'^(td:\s*)[-0-9.eE+]+', lambda m: m.group(1) + '%.6f' % td, text, count=1, flags=re.M)
    text = re.sub(r'^(estimate_extrinsic:\s*)\d', lambda m: m.group(1) + '0', text, count=1, flags=re.M)
    open(out_path, 'w').write(text)
    print('wrote %s' % out_path)
    for w in warnings:
        print('WARNING: ' + w)
    return 1 if warnings else 0


def main():
    if len(sys.argv) == 4 and sys.argv[1] == 'factory-camchain':
        factory_camchain(sys.argv[2], sys.argv[3])
    elif len(sys.argv) == 5 and sys.argv[1] == 'apply':
        sys.exit(apply(sys.argv[2], sys.argv[3], sys.argv[4]))
    else:
        sys.exit(__doc__)


if __name__ == '__main__':
    main()
