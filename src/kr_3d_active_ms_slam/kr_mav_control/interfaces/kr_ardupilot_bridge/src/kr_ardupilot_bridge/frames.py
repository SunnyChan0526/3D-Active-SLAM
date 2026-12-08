"""VINS body frame -> vehicle body frame (FLU: x forward, y left, z up).

VINS-Fusion reports the pose of its IMU. With the D435i config
(body_T_cam0 = identity, imu_topic /camera/imu) that is the camera IMU optical
frame: x right, y down, z forward. MAVROS/ArduPilot (vision_pose), the trackers
and the planner (yaw = heading of body x) all expect FLU.

R_world_flu = R_world_sensor * R_sensor_flu, where R_sensor_flu holds the FLU
axes written in the sensor frame. Position is left at the sensor origin; set
VISO_POS_X/Y/Z to the sensor's offset from the centre of gravity instead.
"""
import math

# FLU axes in the optical frame: forward = +z, left = -x, up = -y (columns).
OPTICAL_FROM_FLU = ((0.0, -1.0, 0.0),
                    (0.0, 0.0, -1.0),
                    (1.0, 0.0, 0.0))
IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def matmul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def transpose(a):
    return tuple(tuple(a[j][i] for j in range(3)) for i in range(3))


def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def quat_to_matrix(x, y, z, w):
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def matrix_to_quat(m):
    """Returns (x, y, z, w) with w >= 0."""
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        w, x, y, z = (m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        w, x, y, z = (m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        w, x, y, z = (m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s
    n = math.sqrt(x * x + y * y + z * z + w * w)
    sign = 1.0 if w >= 0 else -1.0
    return tuple(sign * v / n for v in (x, y, z, w))


def sensor_from_flu(sensor_frame, mount_rpy=(0.0, 0.0, 0.0)):
    """R_sensor_flu for sensor_frame 'optical' or 'flu'.

    mount_rpy: the sensor's own FLU frame relative to the vehicle body (rad), e.g.
    pitch = +0.26 for a camera tilted 15 deg down. Zero for a level, forward camera.
    """
    if sensor_frame == 'optical':
        base = OPTICAL_FROM_FLU
    elif sensor_frame == 'flu':
        base = IDENTITY
    else:
        raise ValueError("sensor_frame must be 'optical' or 'flu', got %r" % sensor_frame)
    # R_sensor_body = R_sensor_sensorflu * R_sensorflu_body, R_sensorflu_body = R_body_sensorflu^T
    return matmul(base, transpose(rpy_matrix(*mount_rpy)))


def to_body(q_world_sensor, r_sensor_flu):
    """Quaternion (x, y, z, w) of the sensor -> quaternion of the vehicle body (FLU)."""
    return matrix_to_quat(matmul(quat_to_matrix(*q_world_sensor), r_sensor_flu))


def rotate_vec(m, v):
    return tuple(sum(m[i][k] * v[k] for k in range(3)) for i in range(3))


def yaw_of(q):
    """Heading of body x, as the planner computes it."""
    m = quat_to_matrix(*q)
    return math.atan2(m[1][0], m[0][0])
