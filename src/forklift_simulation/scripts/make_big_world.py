#!/usr/bin/env python3
"""
Make the "big" warehouse (30 x 32 m), its map and its places from one list of shapes.

Nothing in these files is made by hand. The layout, from the north to the south:

  E  wall rack (one face, to the south) along the whole wall: 8 bays and a wide middle bay
     (3.6 m between the posts) for the 2.4 m joint load on its lower deck
     aisle 2 (6.5 m between the rack faces)
  D  island rack 2, north face   } back to back, 6 bays (x = -11, -8, -5, 5, 8, 11),
  C  island rack 2, south face   } a middle gap of 8.2 m
     aisle 1 (6.5 m)
  B  island rack 1, north face   } back to back, the same 6 bays and the same 8.2 m gap
  A  island rack 1, south face   }
     open floor with the homes of fleet.yaml at (-6, 0) and (5, 0)
     dock: 4 lanes for the incoming pallets (floor, west), the wide lane of the joint load (x = 0)
     and 4 ramps of 0.25 m for the outgoing pallets (east); doors and two trucks (visual only)

Each bay has two decks, at 0.30 m and 1.30 m (the two-level rack of warehouse.sdf, docs/racks.md).
The distances that the robots use are the ones of the normal hall: the load is 0.5 m behind the
face of its rack or platform, the places of a row are 3.0 m (or more) apart, and each staging
pose has 1.7 m of free floor around it. The robot code does not change.

The place names: A1..A6, B1..B6, C1..C6, D1..D6 (west to east) and E1..E8, each with _LOW and
_HIGH (a destination, and PICK_<name> for a pickup at the same deck); IN_1..IN_4 (incoming lanes,
pickups), OUT_1..OUT_4 (ramps, destinations), PICK_BIG_W/E (wide dock lane) and SHELF_BIG_W/E
(the two parts of the joint load in the middle bay of the wall rack, lower deck).

  python3 src/forklift_simulation/scripts/make_big_world.py            # write the files
  python3 src/forklift_simulation/scripts/make_big_world.py --check    # fail if not current

The files: worlds/warehouse_big.sdf (forklift_simulation), maps/warehouse_big.pgm/.yaml
(forklift_navigation) and config/warehouse_mission_big.yaml (forklift_task_manager: all places
and the four incoming boxes). warehouse_mission_big_out.yaml and warehouse_mission_big_carry.yaml
extend it and are written by hand.

The map is drawn in the style of the SLAM maps of the project (walls and the outlines of all
obstacles occupied, the inside of an obstacle unknown, the floor free). A scan of the real world
(scripts/build_map.py --world big) can replace it.
"""

import argparse
import pathlib
import sys

import cv2
import numpy as np

SIM = pathlib.Path(__file__).resolve().parents[1]
SRC = SIM.parent
WORLD_IN = SIM / 'worlds' / 'warehouse.sdf'
WORLD_OUT = SIM / 'worlds' / 'warehouse_big.sdf'
MAP_OUT = SRC / 'forklift_navigation' / 'maps' / 'warehouse_big.pgm'
YAML_OUT = SRC / 'forklift_navigation' / 'maps' / 'warehouse_big.yaml'
MISSION_OUT = SRC / 'forklift_task_manager' / 'config' / 'warehouse_mission_big.yaml'

X_MIN, X_MAX, Y_MIN, Y_MAX = -15.0, 15.0, -7.0, 25.1    # m, inside faces of the walls
WALL_T, WALL_H = 0.2, 3.0
LOAD_BEHIND_FACE = 0.5      # face_offset of all decks
LOW, HIGH = 0.30, 1.30      # deck heights of the racks
RACK_DEPTH = 1.2            # one rack; an island is two racks back to back
BAY_HALF = 0.9              # m from the bay centre to the end of the rack (outside the posts)
ISLAND_X = (-11.0, -8.0, -5.0, 5.0, 8.0, 11.0)          # middle gap 2 * (5.0 - 0.9) = 8.2 m
WALL_RACK_X = (-12.6, -9.6, -6.6, -3.6, 3.6, 6.6, 9.6, 12.6)
DOCK_IN_X = (-12.6, -9.6, -6.6, -3.6)
DOCK_OUT_X = (3.6, 6.6, 9.6, 12.6)
BIG_WIDTH = 2.8             # wide dock lane of the joint load (2.4 m load)
PLATFORM = (1.2, 1.0, 0.25)  # x, y, z of a ramp: as the storage platforms of warehouse.sdf
HOMES = ((-6.0, 0.0), (5.0, 0.0))   # fleet.yaml (the same for all worlds)
RES = 0.05                  # m per pixel of the map
MARGIN = 0.05               # m of the image outside the inside face of each wall


class Row:
    """One row of rack faces: the faces look to the south (yaw -90 deg) or to the north."""

    def __init__(self, tag, face_y, south, xs):
        self.tag, self.face_y, self.south, self.xs = tag, face_y, south, xs

    @property
    def load_y(self):
        return self.face_y + (LOAD_BEHIND_FACE if self.south else -LOAD_BEHIND_FACE)

    @property
    def yaw(self):
        return -1.5708 if self.south else 1.5708


# Island 1: y 6.1..8.5, island 2: y 15.0..17.4, wall rack: y 23.9..25.1 (the wall).
ISLAND_1, ISLAND_2 = (6.1, 8.5), (15.0, 17.4)
ROWS = (Row('A', ISLAND_1[0], True, ISLAND_X), Row('B', ISLAND_1[1], False, ISLAND_X),
        Row('C', ISLAND_2[0], True, ISLAND_X), Row('D', ISLAND_2[1], False, ISLAND_X),
        Row('E', Y_MAX - RACK_DEPTH, True, WALL_RACK_X))
DOCK_IN_Y = Y_MIN + 1.4                 # floor lanes: 1.4 m from the wall, as the pickups now
DOCK_OUT_LOAD_Y = Y_MIN + 0.7           # ramps: the platform is 0.2 m from the wall
WALL_RACK_ENDS = (-13.5, 13.5)          # one rack along the north wall
WALL_RACK_BAYS = tuple(sorted(WALL_RACK_X + (0.0,)))    # x = 0: the wide bay of the joint load

# The four incoming boxes of warehouse_mission_big.yaml (box, lane, destination).
IN_BOXES = (('BOX_N', 'IN_1', 'A2_LOW'), ('BOX_O', 'IN_2', 'C5_HIGH'),
            ('BOX_P', 'IN_3', 'B1_LOW'), ('BOX_Q', 'IN_4', 'E6_LOW'))

GREY = '<material><ambient>0.7 0.7 0.68 1</ambient><diffuse>0.8 0.8 0.78 1</diffuse></material>'
DARK = '<material><ambient>0.3 0.3 0.32 1</ambient><diffuse>0.35 0.35 0.38 1</diffuse></material>'
BLUE = '<material><ambient>0.1 0.25 0.6 1</ambient><diffuse>0.15 0.3 0.75 1</diffuse></material>'
NAVY = '<material><ambient>0.15 0.15 0.5 1</ambient><diffuse>0.2 0.2 0.6 1</diffuse></material>'
ORANGE = ('<material><ambient>0.6 0.3 0.05 1</ambient><diffuse>0.85 0.45 0.1 1</diffuse>'
          '</material>')
YELLOW = '<material><ambient>0.7 0.6 0.0 1</ambient><diffuse>0.9 0.8 0.1 1</diffuse></material>'
GREEN = '<material><ambient>0.1 0.5 0.1 1</ambient><diffuse>0.15 0.6 0.15 1</diffuse></material>'
WHITE = '<material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.9 0.9 0.9 1</diffuse></material>'
RED = '<material><ambient>0.5 0.08 0.08 1</ambient><diffuse>0.7 0.1 0.1 1</diffuse></material>'


def num(v):
    """Write a number for the SDF text (1 -> 1.0, 1.25 -> 1.25, 0.30000001 -> 0.3)."""
    v = round(v, 4)
    return f'{int(v)}.0' if v == int(v) else f'{v:g}'


def box(name, x, y, z, sx, sy, sz, material, collision=True):
    pose = f'<pose>{num(x)} {num(y)} {num(z)} 0 0 0</pose>'
    geo = f'<geometry><box><size>{num(sx)} {num(sy)} {num(sz)}</size></box></geometry>'
    lines = [f'        <collision name="{name}">{pose}{geo}</collision>'] if collision else []
    lines.append(f'        <visual name="{name}_v">{pose}{geo}\n          {material}</visual>')
    return '\n'.join(lines)


def model(name, parts, comment):
    return (f'    <!-- {comment} -->\n    <model name="{name}">\n      <static>true</static>\n'
            '      <link name="link">\n' + '\n'.join(parts) + '\n      </link>\n    </model>\n\n')


def spans(xs):
    """Split the bay centres into runs of one rack (bays 3 m apart): [(x0, x1), ...]."""
    runs, start = [], xs[0]
    for a, b in zip(xs, xs[1:]):
        if b - a > 3.0 + 1e-6:
            runs.append((start - BAY_HALF, a + BAY_HALF))
            start = b
    runs.append((start - BAY_HALF, xs[-1] + BAY_HALF))
    return runs


def rack(tag, x0, x1, y0, y1, xs):
    """
    Make a rack from x0 to x1, y0 to y1: a block up to 0.30 m, a deck at 1.30 m, posts.

    The posts are at the two ends and half way between the neighbouring bays (xs).
    """
    cx, cy, sx, sy = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    parts = [box(f'{tag}_lower', cx, cy, LOW / 2, sx, sy, LOW, NAVY),
             box(f'{tag}_upper', cx, cy, HIGH - 0.025, sx, sy, 0.05, NAVY),
             box(f'{tag}_top', cx, cy, 2.2, sx, sy, 0.05, NAVY, collision=False)]
    inside = [x for x in xs if x0 < x < x1]
    posts = [x0 + 0.04] + [(a + b) / 2 for a, b in zip(inside, inside[1:])] + [x1 - 0.04]
    for i, px in enumerate(posts):
        for side, py in (('f', y0 + 0.04), ('b', y1 - 0.04)):
            parts.append(box(f'{tag}_post_{i}{side}', px, py, 1.1, 0.08, 0.08, 2.2, ORANGE))
    return parts


def racks():
    out = []
    for name, (y0, y1) in (('island_1', ISLAND_1), ('island_2', ISLAND_2)):
        parts = []
        for i, (x0, x1) in enumerate(spans(ISLAND_X)):
            parts += rack(f'{name}_{"we"[i]}', x0, x1, y0, y1, ISLAND_X)
        out.append(model(name, parts, f'{name}: two racks back to back (faces to the south '
                                      'and to the north), decks at 0.30 m and 1.30 m'))
    parts = rack('wall_rack', *WALL_RACK_ENDS, Y_MAX - RACK_DEPTH, Y_MAX, WALL_RACK_BAYS)
    out.append(model('wall_rack', parts, 'Wall rack (face to the south) along the north wall; '
                                         'the middle bay (x = 0) is for the joint load'))
    sx, sy, sz = PLATFORM
    ramps = [box(f'ramp_{i + 1}', x, DOCK_OUT_LOAD_Y, sz / 2, sx, sy, sz, BLUE)
             for i, x in enumerate(DOCK_OUT_X)]
    out.append(model('dock_ramps', ramps, 'Dock ramps (destinations of the outgoing pallets), '
                                          'deck at 0.25 m, as the storage platforms'))
    return out


def lights():
    """Ceiling lights over the dock, in front of island 1 and over the two aisles."""
    rows = (('dock', Y_MIN + 4.0), ('front', ISLAND_1[0] - 2.2),
            ('aisle_1', sum(ISLAND_1[1:] + ISLAND_2[:1]) / 2),
            ('aisle_2', (ISLAND_2[1] + Y_MAX - RACK_DEPTH) / 2))
    out = []
    for tag, y in rows:
        for i in range(7):
            out.append(
                f'    <light type="point" name="light_{tag}_{i}">\n'
                f'      <pose>{num(-13.5 + 4.5 * i)} {num(y)} 3.5 0 0 0</pose>\n'
                '      <cast_shadows>false</cast_shadows>\n'
                '      <diffuse>0.55 0.55 0.52 1</diffuse>\n'
                '      <specular>0.05 0.05 0.05 1</specular>\n'
                '      <attenuation><range>9</range><constant>0.4</constant><linear>0.08'
                '</linear><quadratic>0.01</quadratic></attenuation>\n'
                '    </light>\n')
    return ''.join(out)


def floor_model():
    marks = [box(f'home_{i + 1}_marking', x, y, 0.001, 2.8, 1.4, 0.001, GREEN, False)
             for i, (x, y) in enumerate(HOMES)]
    marks += [box(f'in_{i + 1}_marking', x, DOCK_IN_Y, 0.001, 1.2, 1.2, 0.001, YELLOW, False)
              for i, x in enumerate(DOCK_IN_X)]
    marks.append(box('pick_big_marking', 0.0, DOCK_IN_Y, 0.001, BIG_WIDTH, 1.2, 0.001, YELLOW,
                     False))
    # white lines at the sides of the aisle crossings (the 8.2 m middle gaps)
    for y0, y1 in (ISLAND_1, ISLAND_2):
        for x in (-4.1, 4.1):
            marks.append(box(f'gap_line_{num(x)}_{num(y0)}', x, (y0 + y1) / 2, 0.001, 0.08,
                             y1 - y0, 0.001, WHITE, False))
    plane = '<geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>'
    return (
        '    <!-- ============================== Floor ============================== -->\n'
        '    <model name="floor">\n      <static>true</static>\n      <link name="link">\n'
        f'        <collision name="collision">\n          {plane}\n'
        '          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>\n'
        f'        </collision>\n        <visual name="visual">\n          {plane}\n'
        '          <material><ambient>0.45 0.45 0.47 1</ambient><diffuse>0.55 0.55 0.57 1'
        '</diffuse></material>\n        </visual>\n'
        '        <!-- Floor markings: visual only (no collision). Perception does not use '
        'them.-->\n' + '\n'.join(marks) + '\n      </link>\n    </model>\n\n')


def walls_model():
    cx, cy = (X_MIN + X_MAX) / 2, (Y_MIN + Y_MAX) / 2
    lx, ly = X_MAX - X_MIN + 2 * WALL_T, Y_MAX - Y_MIN
    parts = [box('north', cx, Y_MAX + WALL_T / 2, WALL_H / 2, lx, WALL_T, WALL_H, GREY),
             box('south', cx, Y_MIN - WALL_T / 2, WALL_H / 2, lx, WALL_T, WALL_H, GREY),
             box('east', X_MAX + WALL_T / 2, cy, WALL_H / 2, WALL_T, ly, WALL_H, GREY),
             box('west', X_MIN - WALL_T / 2, cy, WALL_H / 2, WALL_T, ly, WALL_H, GREY)]
    # dock doors: dark panels on the inside of the south wall (the wall stays solid)
    for i, x in enumerate((-8.1, 8.1)):
        parts.append(box(f'dock_door_{i + 1}', x, Y_MIN + 0.01, 1.25, 11.0, 0.01, 2.5, DARK,
                         False))
    return model('walls', parts, f'Walls: inside x from {num(X_MIN)} to {num(X_MAX)}, '
                                 f'y from {num(Y_MIN)} to {num(Y_MAX)}; dock doors in the south')


def trucks_model():
    """Two trucks outside the dock doors. Visual only: the robots never go there."""
    parts = []
    for i, x in enumerate((-8.1, 8.1)):
        y = Y_MIN - WALL_T - 0.3
        parts += [box(f'truck_{i + 1}_trailer', x, y - 6.0, 1.75, 2.5, 12.0, 2.7,
                      WHITE if i else RED, False),
                  box(f'truck_{i + 1}_chassis', x, y - 6.0, 0.55, 2.3, 12.0, 0.3, DARK, False),
                  box(f'truck_{i + 1}_cab', x, y - 13.4, 1.5, 2.5, 2.4, 2.4,
                      RED if i else WHITE, False)]
    return model('trucks', parts, 'Trucks at the dock doors (outside the hall, visual only)')


def make_world(base_text):
    """Keep the physics, plugins, scene and sun of warehouse.sdf; make all other items."""
    head = base_text.split('<sdf version', 1)[1]
    sdf_head = '<sdf version' + head[:head.index('    <!-- Ceiling lights')]
    header = ('<?xml version="1.0"?>\n'
              '<!-- scripts/make_big_world.py made this file (a hall of 30 x 32 m with a dock '
              'and rack aisles). Do not edit it: change the script and run it again. -->\n')
    body = ('    <!-- Ceiling lights over the dock, in front of island 1 and over the aisles. '
            'They light the QR labels.-->\n' + lights() + '\n' + floor_model() + walls_model()
            + ''.join(racks()) + trucks_model() + '  </world>\n</sdf>\n')
    return header + sdf_head + body


# ----------------------------------------------------------------------------- places / mission
def places():
    """Return (pickups, destinations): name -> (x, y, yaw, surface height or None)."""
    picks, dests = {}, {}
    for row in ROWS:
        for i, x in enumerate(row.xs):
            for level, h in (('LOW', LOW), ('HIGH', HIGH)):
                name = f'{row.tag}{i + 1}_{level}'
                dests[name] = picks[f'PICK_{name}'] = (x, row.load_y, row.yaw, h)
    for i, x in enumerate(DOCK_IN_X):
        picks[f'IN_{i + 1}'] = (x, DOCK_IN_Y, 1.5708, None)
    for i, x in enumerate(DOCK_OUT_X):
        dests[f'OUT_{i + 1}'] = (x, DOCK_OUT_LOAD_Y, 1.5708, PLATFORM[2])
    for side, x in (('W', -0.6), ('E', 0.6)):
        picks[f'PICK_BIG_{side}'] = (x, DOCK_IN_Y, 1.5708, None)
        dests[f'SHELF_BIG_{side}'] = (x, ROWS[-1].load_y, -1.5708, LOW)
    return picks, dests


def mission_yaml():
    picks, dests = places()

    def line(name, p):
        x, y, yaw, h = p
        extra = '' if h is None else f', surface_height: {h:.2f}, face_offset: 0.5'
        return f'  {name}: {{x: {num(x)}, y: {num(y)}, yaw: {yaw}{extra}}}\n'

    text = (
        '# Mission of the BIG hall (30 x 32 m, worlds/warehouse_big.sdf). DO NOT EDIT: the\n'
        '# script forklift_simulation/scripts/make_big_world.py writes this file (all places of\n'
        '# the hall and the four incoming boxes). Use it only with world:=big:\n#\n'
        '#   ros2 launch forklift_bringup multi_sim.launch.py world:=big mission:=big '
        'start_mission:=true\n#\n'
        '# The four incoming pallets go from the dock lanes IN_1..IN_4 to the racks. C5_HIGH is\n'
        '# the upper deck (1.30 m): only the high-lift robot. warehouse_mission_big_out.yaml and\n'
        '# warehouse_mission_big_carry.yaml extend this file.\n#\n'
        '# Rows (the load is 0.5 m behind the face; bays 1..6 from the west to the east):\n'
        + ''.join(f'#   {r.tag}: y = {num(r.load_y)}, face to the '
                  f'{"south" if r.south else "north"}, x = {", ".join(num(x) for x in r.xs)}\n'
                  for r in ROWS)
        + '#   IN_1..4 (floor lanes, pickups) and OUT_1..4 (ramps of 0.25 m) at the south wall\n'
        'extends: warehouse_mission.yaml\n\npickups:\n'
        + ''.join(line(k, v) for k, v in picks.items())
        + '\ndestinations:\n' + ''.join(line(k, v) for k, v in dests.items())
        + '\nboxes:\n'
        + ''.join(f'  - {{id: {b}, destination: {d}, pickup: {p}}}\n' for b, p, d in IN_BOXES))
    return text


# ------------------------------------------------------------------------------------------ map
def footprints():
    """Return the outlines (x, y corners) of all items that the LiDAR sees."""
    def rect(x0, x1, y0, y1):
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    shapes = []
    for y0, y1 in (ISLAND_1, ISLAND_2):
        shapes += [rect(x0, x1, y0, y1) for x0, x1 in spans(ISLAND_X)]
    shapes.append(rect(*WALL_RACK_ENDS, Y_MAX - RACK_DEPTH, Y_MAX))
    sx, sy, _ = PLATFORM
    shapes += [rect(x - sx / 2, x + sx / 2, DOCK_OUT_LOAD_Y - sy / 2, DOCK_OUT_LOAD_Y + sy / 2)
               for x in DOCK_OUT_X]
    return shapes


def map_origin():
    return X_MIN - MARGIN, Y_MIN - MARGIN


def make_map():
    ox, oy = map_origin()
    w = int(round((X_MAX - X_MIN + 2 * MARGIN) / RES))
    h = int(round((Y_MAX - Y_MIN + 2 * MARGIN) / RES))
    img = np.full((h, w), 254, np.uint8)
    border = int(round(2 * MARGIN / RES))           # the wall face is in this band
    img[:border, :] = img[-border:, :] = 0
    img[:, :border] = img[:, -border:] = 0

    def pixel(p):
        return [int(round((p[0] - ox) / RES)), h - int(round((p[1] - oy) / RES))]

    for shape in footprints():
        pts = np.array([pixel(p) for p in shape], np.int32)
        cv2.fillPoly(img, [pts], 205)
        cv2.polylines(img, [pts], True, 0, thickness=2)
    return img


def map_yaml():
    ox, oy = map_origin()
    return ('# scripts/make_big_world.py drew this map from the shapes of warehouse_big.sdf\n'
            '# (outlines occupied, inside unknown, as in the SLAM maps). The map frame is the\n'
            '# world/mission frame. scripts/build_map.py --world big can replace it by a scan.\n'
            f'image: {MAP_OUT.name}\nmode: trinary\nresolution: {RES}\norigin:\n'
            f'- {round(ox, 3)}\n- {round(oy, 3)}\n- 0\nnegate: 0\noccupied_thresh: 0.65\n'
            'free_thresh: 0.196\n')


def encode_pgm(image):
    return b'P5\n%d %d\n255\n' % (image.shape[1], image.shape[0]) + image.tobytes()


def build():
    world = make_world(WORLD_IN.read_text(encoding='utf-8'))
    assert '<world name="warehouse">' in world, 'the world name must stay "warehouse"'
    return {WORLD_OUT: world.encode(), MAP_OUT: encode_pgm(make_map()),
            YAML_OUT: map_yaml().encode(), MISSION_OUT: mission_yaml().encode()}


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--check', action='store_true', help='fail if the files are not current')
    args = parser.parse_args()
    stale = []
    for path, data in build().items():
        if args.check:
            if not path.exists() or path.read_bytes() != data:
                stale.append(path.name)
        else:
            path.write_bytes(data)
            print(f'wrote {path.relative_to(SRC.parent)}')
    if stale:
        print('not current: ' + ', '.join(stale) + ' (run make_big_world.py)')
        sys.exit(1)


if __name__ == '__main__':
    main()
