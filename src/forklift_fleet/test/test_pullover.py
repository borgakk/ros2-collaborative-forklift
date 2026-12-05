"""Tests of the pull-over spots (no ROS)."""

import math

from forklift_fleet.pullover import ClearanceMap, find_pullover, segment_distance
import numpy as np
import pytest


def hall(width_m=16.0, height_m=12.0, res=0.05, blocks=()):
    """Make a hall with walls and blocks (x0, y0, x1, y1), the origin at the south-west corner."""
    h, w = int(height_m / res), int(width_m / res)
    image = np.full((h, w), 254, np.uint8)
    image[:3, :], image[-3:, :], image[:, :3], image[:, -3:] = 0, 0, 0, 0
    for x0, y0, x1, y1 in blocks:
        image[h - int(y1 / res):h - int(y0 / res), int(x0 / res):int(x1 / res)] = 0
    return ClearanceMap.from_image(image, res, (0.0, 0.0))


def test_the_clearance_is_the_distance_to_the_nearest_obstacle():
    cmap = hall()
    # the walls are 0.15 m thick: the free space ends at their inner face
    assert cmap.at(8.0, 6.0) == pytest.approx(5.85, abs=0.1)     # the middle of the hall
    assert cmap.at(1.0, 6.0) == pytest.approx(0.85, abs=0.1)     # 1 m from the west wall
    assert cmap.at(-1.0, 6.0) == 0.0                              # outside the map
    unknown = np.full((100, 100), 254, np.uint8)
    unknown[40:60, 40:60] = 205                                   # unknown counts as an obstacle
    assert ClearanceMap.from_image(unknown, 0.05, (0, 0)).at(2.5, 2.5) == 0.0


def test_a_spot_beside_the_way_far_from_the_priority_robot_and_free_of_walls():
    cmap = hall()
    path = [(x / 2, 6.0) for x in range(8, 24)]                  # the priority robot drives east
    pose = (8.0, 6.3)                                            # the yielding robot stands in it
    spot = find_pullover(cmap, pose, path + [(4.0, 6.0)])
    assert spot is not None
    x, y, yaw = spot
    assert cmap.at(x, y) >= 1.8
    assert min(math.dist((x, y), p) for p in path) >= 3.2
    assert y > 6.3                                               # it goes away from the path
    assert math.dist(pose, (x, y)) < 5.0                         # and it is near


def test_the_way_to_the_spot_does_not_cross_the_path_of_the_priority_robot():
    cmap = hall()
    path = [(x / 2, 6.0) for x in range(4, 28)]
    pose = (8.0, 5.6)                                            # south of the path
    x, y, _ = find_pullover(cmap, pose, path)
    assert y < 6.0                                               # the spot is also south


def test_spots_in_an_avoided_zone_are_not_chosen():
    cmap = hall()
    pose = (8.0, 6.0)
    free = find_pullover(cmap, pose, [(8.0, 6.0)])
    zone = (free[0], free[1], 2.0)
    other = find_pullover(cmap, pose, [(8.0, 6.0)], avoid_zones=[zone])
    assert math.dist(other[:2], free[:2]) > 0.4
    assert math.dist(other[:2], (zone[0], zone[1])) >= 2.5


def test_no_spot_if_the_aisle_is_too_narrow():
    cmap = hall(blocks=[(0.0, 0.0, 16.0, 5.0), (0.0, 7.0, 16.0, 12.0)])    # a 2 m aisle
    assert find_pullover(cmap, (8.0, 6.0), [(2.0, 6.0)]) is None


def test_the_yaw_points_along_the_way():
    cmap = hall()
    x, y, yaw = find_pullover(cmap, (8.0, 6.3), [(8.0, 6.0)])
    assert yaw == pytest.approx(math.atan2(y - 6.3, x - 8.0))


def test_the_distance_to_a_segment():
    assert segment_distance((1.0, 1.0), (0.0, 0.0), (2.0, 0.0)) == pytest.approx(1.0)
    assert segment_distance((-1.0, 0.0), (0.0, 0.0), (2.0, 0.0)) == pytest.approx(1.0)  # the end
    assert segment_distance((3.0, 4.0), (0.0, 0.0), (0.0, 0.0)) == pytest.approx(5.0)    # a point


def test_a_spot_that_needs_a_small_turn_is_preferred():
    cmap = hall()
    pose = (8.0, 6.0)
    avoid = [(9.5, 6.0)]                 # a person ahead of a robot that looks to +x

    def turn(spot, heading):
        d = math.atan2(spot[1] - pose[1], spot[0] - pose[0]) - heading
        return abs(math.atan2(math.sin(d), math.cos(d)))
    without = find_pullover(cmap, pose, avoid, min_clear=1.0, corridor=2.5, max_distance=6.0)
    with_turn = find_pullover(cmap, pose, avoid, min_clear=1.0, corridor=2.5, max_distance=6.0,
                              heading=0.0, turn_cost=3.0)
    assert without is not None and with_turn is not None
    assert turn(with_turn, 0.0) <= math.pi / 2 + 0.1      # never a turn to the back
    assert turn(with_turn, 0.0) <= turn(without, 0.0) + 1e-6
