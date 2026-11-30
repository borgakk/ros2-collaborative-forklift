"""
Find people in a 2D LiDAR scan (no ROS).

A person is a small cluster of scan points that the static map does not explain and that
no robot of the fleet explains: the points are far from every wall and rack of the map, far from
the other robots and far from the places where pallets stand. The cluster must have the size of
a person (a body or a pair of legs: 0.15 to 0.7 m; a pallet is 0.8 m wide, a wall or a rack is
part of the map). The detection works with one scan; the coordinator keeps the people for a
short time (`HumanTracker`).

This is a simple detector. Limits: a person standing close to a wall (less than `min_clear`) or
at a pallet place is not found; a person that stands behind a robot is hidden from this robot
(the other robot may see them); a bag or a barrel of the size of a person is a person for it.
"""

import math


def scan_points(ranges, angle_min, angle_increment, pose, sensor_x=0.0, min_range=0.3,
                max_range=10.0):
    """Return [(x, y)] in the map frame of the valid beams, in scan order (None for a gap)."""
    x, y, yaw = pose
    sx, sy = x + sensor_x * math.cos(yaw), y + sensor_x * math.sin(yaw)
    points = []
    for i, r in enumerate(ranges):
        if not (min_range <= r <= max_range) or math.isnan(r):
            points.append(None)
            continue
        a = yaw + angle_min + i * angle_increment
        points.append((sx + r * math.cos(a), sy + r * math.sin(a)))
    return points


def detect_humans(points, cmap, exclude=(), min_clear=0.4, gap=0.25, min_points=3,
                  min_size=0.15, max_size=0.7):
    """
    Return the centres [(x, y)] of the person-sized clusters of the scan points.

    points: the output of scan_points; cmap: ClearanceMap of the static map; exclude: (x, y, r)
    circles that explain points (other robots, pallet places). Points with less than `min_clear`
    m of free space around them lie on a wall or a rack of the map and are not used.
    """
    clusters, current, last = [], [], None
    for p in points:
        keep = (p is not None and cmap.at(*p) >= min_clear
                and not any(math.dist(p, (e[0], e[1])) <= e[2] for e in exclude))
        if not keep:
            if current:
                clusters.append(current)
            current, last = [], None
            continue
        if last is not None and math.dist(p, last) > gap:
            clusters.append(current)
            current = []
        current.append(p)
        last = p
    if current:
        clusters.append(current)
    found = []
    for c in clusters:
        if len(c) < min_points:
            continue
        xs, ys = [p[0] for p in c], [p[1] for p in c]
        size = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        if min_size <= size <= max_size:
            found.append((sum(xs) / len(xs), sum(ys) / len(ys)))
    return found


class HumanTracker:
    """Keep the people that were seen in the last `timeout` s (merged within `merge` m)."""

    def __init__(self, timeout=1.5, merge=0.8):
        self.timeout, self.merge = timeout, merge
        self.people = []                 # [(t, (x, y))]

    def update(self, now, detections):
        self.people = [(t, p) for t, p in self.people if now - t <= self.timeout]
        for d in detections:
            for i, (t, p) in enumerate(self.people):
                if math.dist(p, d) <= self.merge:
                    self.people[i] = (now, d)
                    break
            else:
                self.people.append((now, d))

    def positions(self, now):
        return [p for t, p in self.people if now - t <= self.timeout]
