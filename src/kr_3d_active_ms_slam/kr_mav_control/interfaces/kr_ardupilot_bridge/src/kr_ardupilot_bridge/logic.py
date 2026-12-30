"""ROS-free decision logic of the ArduPilot bridge, so it can be unit tested.

All positions are in the planner/odometry world frame (ENU, metres). MAVROS
converts ENU -> NED for both the vision pose and the setpoints, so as long as
the same world frame feeds EKF3 (vision_pose) and the trackers, ArduPilot's
local frame and the planner's frame coincide.
"""
import math

# mavros_msgs/PositionTarget type_mask bits
IGNORE_PX, IGNORE_PY, IGNORE_PZ = 1, 2, 4
IGNORE_VX, IGNORE_VY, IGNORE_VZ = 8, 16, 32
IGNORE_AFX, IGNORE_AFY, IGNORE_AFZ = 64, 128, 256
FORCE = 512
IGNORE_YAW, IGNORE_YAW_RATE = 1024, 2048


class Limits(object):
    def __init__(self, box_min, box_max, max_speed, max_accel, max_jump, cmd_timeout, vision_timeout):
        self.box_min = tuple(box_min)    # geofence (x, y, z) min, metres
        self.box_max = tuple(box_max)    # geofence (x, y, z) max, metres
        self.max_speed = max_speed       # m/s, velocity feed-forward is scaled down to this
        self.max_accel = max_accel       # m/s^2, acceleration feed-forward is scaled down to this
        self.max_jump = max_jump         # m, refuse targets this far from the vehicle
        self.cmd_timeout = cmd_timeout   # s, position_cmd older than this is not forwarded
        self.vision_timeout = vision_timeout  # s, vision older than this blocks forwarding


def type_mask(use_velocity, use_accel):
    mask = IGNORE_YAW_RATE
    if not use_velocity:
        mask |= IGNORE_VX | IGNORE_VY | IGNORE_VZ
    if not use_accel:
        mask |= IGNORE_AFX | IGNORE_AFY | IGNORE_AFZ
    return mask


def _scale(vec, limit):
    n = math.sqrt(sum(v * v for v in vec))
    if limit <= 0 or n <= limit:
        return tuple(vec)
    return tuple(v * limit / n for v in vec)


def decide(now, cmd, cmd_stamp, vehicle_pos, vision_stamp, limits, mode=None, required_mode=None):
    """Return (target, reason). target is None when nothing may be sent.

    cmd: dict with 'pos', 'vel', 'acc' (3-tuples) and 'yaw' (rad, ENU).
    vehicle_pos: latest vision position (3-tuple) or None.
    required_mode: if set (e.g. 'GUIDED'), nothing is sent unless mode equals it, so the
    bridge goes quiet as soon as the pilot switches out of GUIDED.
    """
    if required_mode and mode != required_mode:
        return None, 'mode %s, not %s: not sending' % (mode or '?', required_mode)
    if cmd is None:
        return None, 'no position_cmd yet'
    if now - cmd_stamp > limits.cmd_timeout:
        return None, 'position_cmd stale (%.2f s)' % (now - cmd_stamp)
    if vehicle_pos is None or vision_stamp is None:
        return None, 'no vision pose yet'
    if now - vision_stamp > limits.vision_timeout:
        return None, 'vision stale (%.2f s)' % (now - vision_stamp)
    pos = cmd['pos']
    if any(not math.isfinite(v) for v in tuple(pos) + tuple(cmd['vel']) + tuple(cmd['acc']) + (cmd['yaw'],)):
        return None, 'non-finite command'
    for i, axis in enumerate('xyz'):
        if not limits.box_min[i] <= pos[i] <= limits.box_max[i]:
            return None, 'target %s=%.2f outside geofence [%.2f, %.2f]' % (
                axis, pos[i], limits.box_min[i], limits.box_max[i])
    jump = math.sqrt(sum((p - q) ** 2 for p, q in zip(pos, vehicle_pos)))
    if jump > limits.max_jump:
        return None, 'target %.2f m from vehicle (limit %.2f)' % (jump, limits.max_jump)
    return {
        'pos': tuple(pos),
        'vel': _scale(cmd['vel'], limits.max_speed),
        'acc': _scale(cmd['acc'], limits.max_accel),
        'yaw': cmd['yaw'],
    }, 'ok'


def _rot_z(a, v):
    c, s = math.cos(a), math.sin(a)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1], v[2])


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def vins_to_fcu(target, origin_pos, origin_yaw, camera_offset=(0.0, 0.0, 0.0)):
    """Convert a target from the VINS-like world of fcu_odom_as_vins to the FC's local ENU frame.

    GPS mode (fcu_odom_as_vins.py): the planner and trackers work in a world whose origin is
    the camera position at take-off and whose x axis is the camera's right axis at take-off,
    while ArduPilot's GUIDED setpoints are in its own local ENU frame (EKF origin, x east).
      p_enu_camera = Rz(origin_yaw) * p_vins + origin_pos
    origin_pos and origin_yaw come from fcu_odom_as_vins' ~origin topic.
    The tracked position is the camera's; the setpoint is the vehicle's, so camera_offset
    (body FLU, metres, as given to fcu_odom_as_vins) is removed using the target yaw
    (tilt ignored: a few centimetres for a small offset).
    target: dict with 'pos', 'vel', 'acc' (3-tuples) and 'yaw' (yaw of body x, rad).
    """
    yaw = wrap_angle(target['yaw'] + origin_yaw)
    p_cam = _rot_z(origin_yaw, target['pos'])
    off = _rot_z(yaw, camera_offset)
    pos = tuple(p_cam[i] + origin_pos[i] - off[i] for i in range(3))
    return {
        'pos': pos,
        'vel': _rot_z(origin_yaw, target['vel']),
        'acc': _rot_z(origin_yaw, target['acc']),
        'yaw': yaw,
    }
