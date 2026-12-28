#!/usr/bin/env python3
"""List the final landmarks and the SLC goals in flight or replay bags.

  python3 setup/landmark_report.py <a.bag> [b.bag ...]

Positions are metres from the take-off point (x right, y forward at take-off). Compare them
with where the chairs stood, not only the count: one chair missing and one ghost also adds up.
"""
import math
import sys

LANDMARKS = '/factor_graph_atl/optimized_point_landmarks'
GOAL = '/planning_vis/handheld_goal'
CLOSE = 2.5   # m; the flight launch merges within 2.0 m, so a pair just above it is suspicious


def landmark_positions(markers):
    """One position per landmark (SLOAM can publish several markers at the same place)."""
    return sorted({(round(m.pose.position.x, 2), round(m.pose.position.y, 2), round(m.pose.position.z, 2))
                   for m in markers if m.action == 0})


def close_pairs(points):
    return [(i, j, math.dist(points[i][:2], points[j][:2]))
            for i in range(len(points)) for j in range(i + 1, len(points))
            if math.dist(points[i][:2], points[j][:2]) < CLOSE]


def is_slc(marker):
    """Purple = semantic loop closure goal, orange = frontier (handheld_fsm.cpp)."""
    return marker.action == 0 and marker.color.b > .9 and marker.color.g < .1


def summary(messages):
    """messages: (topic, message) in time order -> (landmark positions, distinct SLC goals
    in order of appearance)."""
    points, slc = [], {}
    for topic, msg in messages:
        if topic == LANDMARKS:
            points = landmark_positions(msg.markers)
        elif topic == GOAL and is_slc(msg):
            p = msg.pose.position
            slc[(round(p.x, 1), round(p.y, 1))] = True
    return points, list(slc)


def report(name, messages):
    points, slc = summary(messages)
    lines = ['== {}: {} landmarks, {} SLC goals'.format(name, len(points), len(slc))]
    lines += ['  {}: ({:.1f}, {:.1f})'.format(i, p[0], p[1]) for i, p in enumerate(points)]
    lines += ['  {} and {} are only {:.1f} m apart: same object?'.format(*pair) for pair in close_pairs(points)]
    lines += ['  SLC goal {}: ({:.1f}, {:.1f})'.format(i, x, y) for i, (x, y) in enumerate(slc, 1)]
    return '\n'.join(lines)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    import rosbag
    for path in sys.argv[1:]:
        with rosbag.Bag(path) as bag:
            print(report(path, ((t, m) for t, m, _ in bag.read_messages(topics=[LANDMARKS, GOAL]))))


if __name__ == '__main__':
    main()
