#!/usr/bin/env python3
"""
Make the "open" warehouse for the two-robot carry from the normal warehouse (nothing is edited by
hand, the normal world and map stay as they are).

Changes against worlds/warehouse.sdf and maps/warehouse.pgm:
  * no columns in the middle of the hall (a column 1.5 m from a robot blocked the turn of a
    forklift with a load for 100 to 270 s);
  * the platform SHELF_02 (north wall, x = 0) is 2.8 m wide instead of 1.2 m: the destination of
    the big load (2.4 m wide);
  * the yellow pickup marking PICK_02 (south, x = 0) is 2.8 m wide for the same load.
The world keeps the name "warehouse", so every topic and service name stays the same.

  python3 src/forklift_simulation/scripts/make_open_world.py            # write the files
  python3 src/forklift_simulation/scripts/make_open_world.py --check    # fail if not current
"""

import argparse
import pathlib
import re
import sys

import cv2
import numpy as np

SIM = pathlib.Path(__file__).resolve().parents[1]
NAV = SIM.parent / 'forklift_navigation'
WORLD_IN, WORLD_OUT = SIM / 'worlds' / 'warehouse.sdf', SIM / 'worlds' / 'warehouse_open.sdf'
MAP_IN, MAP_OUT = NAV / 'maps' / 'warehouse.pgm', NAV / 'maps' / 'warehouse_open.pgm'
YAML_IN, YAML_OUT = NAV / 'maps' / 'warehouse.yaml', NAV / 'maps' / 'warehouse_open.yaml'

PLATFORM_WIDTH = 2.8        # m, SHELF_02 and the pickup marking PICK_02 (the load is 2.4 m wide)
HEADER = ('<!-- scripts/make_open_world.py made this file from warehouse.sdf: no columns, a wide '
          'SHELF_02 and a wide PICK_02 marking. Do not edit it. -->\n')


def make_world(text):
    text, n = re.subn(r'\n    <!-- =+ Columns =+ -->\n    <model name="columns">.*?</model>\n',
                      '\n', text, flags=re.S)
    assert n == 1, 'columns model not found'
    for tag in ('shelf_02', 'shelf_02_v'):
        old = (f'name="{tag}"><pose>0.0 5.3 0.125 0 0 0</pose><geometry><box><size>1.2 1.0 0.25'
               f'</size>')
        assert text.count(old) == 1, tag
        text = text.replace(old, old.replace('1.2 1.0', f'{PLATFORM_WIDTH} 1.0'))
    old = ('<visual name="pick_02_marking">\n          <pose>0.0 -4.6 0.001 0 0 0</pose>\n'
           '          <geometry><box><size>1.2 1.2 0.001</size>')
    assert text.count(old) == 1, 'pick_02 marking'
    text = text.replace(old, old.replace('1.2 1.2', f'{PLATFORM_WIDTH} 1.2'))
    return text.replace('<sdf version', HEADER + '<sdf version', 1) if HEADER not in text else text


def make_map(image, meta_text):
    """Erase the two columns and draw the wide SHELF_02 in the style of the SLAM map."""
    res = float(re.search(r'^resolution:\s*([0-9.]+)', meta_text, re.M).group(1))
    ox, oy = [float(v) for v in re.findall(r'^- (-?[0-9.]+)$', meta_text, re.M)[:2]]
    h = image.shape[0]

    def col(x):
        return int(round((x - ox) / res))

    def row(y):
        return h - 1 - int(round((y - oy) / res))

    out = image.copy()
    for cx in (-1.5, 1.5):                                  # the columns (0.3 m square)
        out[row(0.35):row(-0.35) + 1, col(cx - 0.35):col(cx + 0.35) + 1] = 254
    # SHELF_02: erase the old outline, draw the wide one (outline occupied, inside unknown)
    half = PLATFORM_WIDTH / 2
    out[row(5.95):row(4.65) + 1, col(-1.5):col(1.5) + 1] = 254
    top, bottom, left, right = row(5.8), row(4.8), col(-half), col(half)
    out[top:bottom + 1, left:right + 1] = 205
    out[top:top + 2, left:right + 1] = 0
    out[bottom - 1:bottom + 1, left:right + 1] = 0
    out[top:bottom + 1, left:left + 2] = 0
    out[top:bottom + 1, right - 1:right + 1] = 0
    return out


def build():
    pgm_in = cv2.imread(str(MAP_IN), cv2.IMREAD_GRAYSCALE)
    meta = YAML_IN.read_text(encoding='utf-8')
    pgm = make_map(pgm_in, meta)
    yaml_text = ('# scripts/make_open_world.py made this map from warehouse.pgm: no columns, a '
                 'wide SHELF_02.\n'
                 + meta.replace('image: warehouse.pgm', 'image: warehouse_open.pgm'))
    return {WORLD_OUT: make_world(WORLD_IN.read_text(encoding='utf-8')).encode(),
            YAML_OUT: yaml_text.encode(), MAP_OUT: pgm}


def encode_pgm(image):
    return b'P5\n%d %d\n255\n' % (image.shape[1], image.shape[0]) + image.tobytes()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--check', action='store_true', help='fail if the files are not current')
    args = parser.parse_args()
    stale = []
    for path, content in build().items():
        data = encode_pgm(content) if isinstance(content, np.ndarray) else content
        if args.check:
            if not path.exists() or path.read_bytes() != data:
                stale.append(path.name)
        else:
            path.write_bytes(data)
            print(f'wrote {path.relative_to(SIM.parent.parent)}')
    if stale:
        print('not current: ' + ', '.join(stale) + ' (run make_open_world.py)')
        sys.exit(1)


if __name__ == '__main__':
    main()
