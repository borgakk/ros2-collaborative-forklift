"""Tests of the person detection in a LiDAR scan (no ROS)."""

import math

from forklift_fleet.humans import detect_humans, HumanTracker, scan_points
from forklift_fleet.pullover import ClearanceMap
import numpy as np


def hall():
    """Return a free hall of 20 x 20 m (origin -10, -10) with walls at the border."""
    img = np.full((400, 400), 254, dtype=np.uint8)
    img[:6, :] = img[-6:, :] = img[:, :6] = img[:, -6:] = 0
    return ClearanceMap.from_image(img, 0.05, (-10.0, -10.0))


def scan(pose, circles=(), boxes=(), n=381, fov=math.radians(190)):
    """Ranges of a scan in a hall with round obstacles (x, y, r) and square ones (x, y, half)."""
    x, y, yaw = pose
    a0 = -fov / 2
    inc = fov / (n - 1)
    ranges = []
    for i in range(n):
        a = yaw + a0 + i * inc
        dx, dy = math.cos(a), math.sin(a)
        best = 10.0
        for cx, cy, r in circles:
            fx, fy = x - cx, y - cy
            b = fx * dx + fy * dy
            disc = b * b - (fx * fx + fy * fy - r * r)
            if disc >= 0:
                t = -b - math.sqrt(disc)
                if 0 < t < best:
                    best = t
        for cx, cy, h in boxes:
            for t in [i / 1000 * 10 for i in range(1, 1000)]:
                px, py = x + t * dx, y + t * dy
                if abs(px - cx) <= h and abs(py - cy) <= h:
                    best = min(best, t)
                    break
        ranges.append(best if best < 10.0 else float('inf'))
    return ranges, a0, inc


def run(pose, **kw):
    ranges, a0, inc = scan(pose, **{k: v for k, v in kw.items() if k in ('circles', 'boxes')})
    pts = scan_points(ranges, a0, inc, pose)
    return detect_humans(pts, hall(), kw.get('exclude', ()))


def test_a_person_in_the_hall_is_found_at_the_right_place():
    found = run((0.0, 0.0, 0.0), circles=[(3.0, 0.5, 0.2)])
    assert len(found) == 1
    assert math.dist(found[0], (3.0, 0.5)) < 0.25


def test_two_people_are_two_detections():
    found = run((0.0, 0.0, 0.0), circles=[(3.0, 1.5, 0.2), (3.5, -1.5, 0.2)])
    assert len(found) == 2


def test_walls_are_not_people():
    assert run((0.0, 0.0, 0.0)) == []


def test_a_person_at_a_wall_is_not_found():
    # the body is 0.35 m from the wall (x = 9.7): the points count as wall (limit of the detector)
    assert run((5.0, 0.0, 0.0), circles=[(9.55, 0.0, 0.2)]) == []


def test_a_pallet_is_wider_than_a_person():
    assert run((0.0, 0.0, 0.0), boxes=[(3.0, 0.0, 0.4)]) == []


def test_a_robot_that_the_fleet_knows_is_not_a_person():
    assert run((0.0, 0.0, 0.0), circles=[(3.0, 0.0, 0.3)], exclude=[(3.0, 0.0, 1.0)]) == []


def test_the_tracker_keeps_a_person_for_a_moment_and_merges_detections():
    t = HumanTracker(timeout=1.5, merge=0.8, min_hits=3)
    t.update(0.0, [(1.0, 1.0)])
    t.update(0.2, [(1.1, 1.0)])
    t.update(0.4, [(1.3, 1.1)])               # the same person moved
    assert len(t.positions(0.4)) == 1
    assert len(t.positions(1.8)) == 1         # seen 1.4 s ago
    assert t.positions(2.1) == []             # gone


def test_a_ghost_of_one_scan_is_not_a_person():
    t = HumanTracker(timeout=1.5, merge=0.8, min_hits=3)
    t.update(0.0, [(5.0, 5.0)])
    t.update(0.2, [])
    t.update(0.4, [(5.0, 5.1)])               # two hits only
    assert t.positions(0.4) == []
