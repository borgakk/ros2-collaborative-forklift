"""Checks of the open world (no columns, wide places) made by scripts/make_open_world.py."""

import pathlib
import subprocess
import sys
import xml.etree.ElementTree as ET

import cv2

PKG = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = PKG / 'scripts' / 'make_open_world.py'
OPEN = PKG / 'worlds' / 'warehouse_open.sdf'
NAV = PKG.parent / 'forklift_navigation' / 'maps'


def model_names(path):
    return [m.get('name') for m in ET.parse(path).getroot().iter('model')]


def test_the_open_files_are_current():
    result = subprocess.run([sys.executable, str(SCRIPT), '--check'], capture_output=True,
                            text=True, check=False)
    assert result.returncode == 0, result.stdout


def test_the_open_world_has_no_columns_and_keeps_the_world_name():
    assert 'columns' in model_names(PKG / 'worlds' / 'warehouse.sdf')
    assert 'columns' not in model_names(OPEN)
    assert ET.parse(OPEN).getroot().find('world').get('name') == 'warehouse'


def test_shelf_02_and_the_pickup_marking_are_wide():
    text = OPEN.read_text()
    assert '<box><size>2.8 1.0 0.25</size>' in text.split('name="shelf_02"')[1][:200]
    assert '2.8 1.2 0.001' in text.split('pick_02_marking')[1][:200]
    assert '<box><size>1.2 1.0 0.25</size>' in text.split('name="shelf_01"')[1][:200]


def test_the_open_map_has_no_columns_and_a_wide_shelf():
    old = cv2.imread(str(NAV / 'warehouse.pgm'), cv2.IMREAD_GRAYSCALE)
    new = cv2.imread(str(NAV / 'warehouse_open.pgm'), cv2.IMREAD_GRAYSCALE)
    assert old.shape == new.shape
    res, ox, oy = 0.05, -8.023, -6.052

    def pixel(img, x, y):
        return int(img[old.shape[0] - 1 - int(round((y - oy) / res)), int(round((x - ox) / res))])

    for x in (-1.65, 1.65):                      # the faces of the columns
        assert pixel(old, x, 0.0) == 0
        assert pixel(new, x, 0.0) == 254
    assert pixel(new, -1.25, 5.3) == 205 and pixel(new, -1.4, 5.3) == 0   # the wide platform
    assert pixel(new, 0.0, 4.8) == 0
    assert pixel(new, -3.0, 5.3) == pixel(old, -3.0, 5.3)                  # SHELF_01 is the same
