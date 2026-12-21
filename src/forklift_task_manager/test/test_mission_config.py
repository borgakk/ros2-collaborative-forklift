"""Unit tests for the load of the mission configuration and the QR payload validation."""

import copy
import math
import pathlib

from forklift_task_manager.mission_config import (load_mission, MissionConfigError,
                                                  parse_mission)
import pytest
import yaml

MISSION_FILE = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'warehouse_mission.yaml'
RAW = yaml.safe_load(MISSION_FILE.read_text())


@pytest.fixture(scope='module')
def mission():
    return load_mission(MISSION_FILE)


def mutated(fn):
    data = copy.deepcopy(RAW)
    fn(data)
    return data


# ---------------------------------------------------------------- the mission in the package

def test_shipped_mission_is_valid(mission):
    assert mission.box_ids == ('BOX_A', 'BOX_B', 'BOX_C')
    assert [b.payload for b in mission.boxes] == [
        'BOX_A:SHELF_01', 'BOX_B:SHELF_03', 'BOX_C:SHELF_02']
    assert set(mission.destinations) == {
        'SHELF_01', 'SHELF_02', 'SHELF_03', 'RACK_W_LOW', 'RACK_W_HIGH', 'RACK_E_LOW',
        'RACK_E_HIGH'}
    assert mission.qr_edge_length == pytest.approx(0.30)


def test_load_geometry_admits_the_forks(mission):
    """The fork tines (0.10 m wide, 0.40 m apart, 0.04 m thick) fit in the pallet pockets."""
    load = mission.load
    fork_inner, fork_outer = 0.20 - 0.05, 0.20 + 0.05
    stringer_outer_edge_of_centre = load.stringer_width / 2
    stringer_inner_edge_of_side = load.stringer_y[2] - load.stringer_width / 2
    assert fork_inner > stringer_outer_edge_of_centre + 0.05     # side clearance of 5 cm or more
    assert fork_outer < stringer_inner_edge_of_side - 0.05
    # the lowered fork top at 0.05 m must go below the deck with clearance
    assert 0.05 + 0.03 < load.pocket_height


def test_qr_centre_is_on_the_box_front_face(mission):
    x, y, z = mission.load.qr_center
    assert x == pytest.approx(mission.load.box_depth / 2)
    assert y == 0.0
    assert z == pytest.approx(0.15 + 0.25)


# ---------------------------------------------------------------- staging poses

def test_pickup_staging_faces_the_load(mission):
    s = mission.pickup_staging('BOX_B')           # load at (0, -4.6), pointed to +y
    d = 0.40 + 0.8 + 1.38
    # The YAML file gives yaw as 1.5708 (not exactly pi/2): compare to 1e-4
    assert (s.x, s.y) == pytest.approx((0.0, -4.6 + d), abs=1e-4)
    assert s.yaw == pytest.approx(-math.pi / 2, abs=1e-4)


def test_destination_staging_faces_the_platform(mission):
    s = mission.destination_staging('SHELF_02')   # load pose (0, 5.3), pointed to -y
    assert (s.x, s.y) == pytest.approx((0.0, 5.3 - (0.40 + 0.8 + 1.38)), abs=1e-4)
    assert s.yaw == pytest.approx(math.pi / 2, abs=1e-4)


def test_fork_tips_stop_short_of_the_pallet(mission):
    for box in mission.boxes:
        s, p = mission.pickup_staging(box.box_id), mission.pickups[box.pickup]
        tip = (s.x + 1.38 * math.cos(s.yaw), s.y + 1.38 * math.sin(s.yaw))
        pallet_front = (p.x + 0.4 * math.cos(p.yaw), p.y + 0.4 * math.sin(p.yaw))
        assert math.dist(tip, pallet_front) == pytest.approx(mission.staging_gap)


# ---------------------------------------------------------------- payload validation

@pytest.mark.parametrize('payload,box,dest', [
    ('BOX_A:SHELF_01', 'BOX_A', 'SHELF_01'),
    ('BOX_B:SHELF_03', 'BOX_B', 'SHELF_03'),
    ('BOX_C:SHELF_02', 'BOX_C', 'SHELF_02'),
])
def test_valid_payloads(mission, payload, box, dest):
    r = mission.validate_payload(payload)
    assert r.valid and r.status == 'ok' and r.reason == ''
    assert (r.box_id, r.destination_id) == (box, dest)


@pytest.mark.parametrize('payload,status', [
    ('', 'empty'),
    (None, 'empty'),
    ('BOX_A', 'malformed'),
    ('BOX_A:SHELF_01:X', 'malformed'),
    ('box_a:shelf_01', 'malformed'),
    (':SHELF_01', 'malformed'),
    ('BOX_A:', 'malformed'),
    ('BOX-A:SHELF_01', 'malformed'),
    ('https://example.com', 'malformed'),
    ('BOX_A :SHELF_01', 'invalid_characters'),
    ('BOX_A:SHELF_01\n', 'invalid_characters'),
    ('BOX_Ä:SHELF_01', 'invalid_characters'),
    ('BOX_A:SHELF_01\x00', 'invalid_characters'),
    ('A' * 65, 'too_long'),
    ('BOX_Z:SHELF_01', 'unknown_box'),
    ('BOX_A:SHELF_99', 'unknown_destination'),
    ('BOX_A:SHELF_02', 'destination_mismatch'),
])
def test_invalid_payloads_rejected_with_reason(mission, payload, status):
    r = mission.validate_payload(payload)
    assert not r.valid
    assert r.status == status
    assert r.reason


# ---------------------------------------------------------------- config validation

@pytest.mark.parametrize('mutate,message', [
    (lambda d: d.update(version=2), 'unsupported mission version'),
    (lambda d: d['boxes'].append(dict(d['boxes'][0])), 'duplicate box id'),
    (lambda d: d['boxes'][0].update(destination='SHELF_09'), 'unknown destination'),
    (lambda d: d['boxes'][0].update(pickup='PICK_09'), 'unknown pickup'),
    (lambda d: d['boxes'][1].update(pickup='PICK_01'), 'already holds another box'),
    (lambda d: d['boxes'][0].update(id='box_a'), 'invalid id'),
    (lambda d: d['boxes'][0].pop('destination'), 'missing required key "destination"'),
    (lambda d: d.update(boxes=[]), 'non-empty list'),
    (lambda d: d['qr'].update(edge_length=-0.3), 'must be > 0'),
    (lambda d: d['qr'].update(edge_length=0.5), 'does not fit'),
    (lambda d: d['qr'].update(edge_length='big'), 'finite number'),
    (lambda d: d['pickups']['PICK_01'].update(x=float('nan')), 'finite number'),
    (lambda d: d['load']['pallet'].update(deck_thickness=0.2), 'deck_thickness'),
    (lambda d: d['load']['box'].update(width=1.0), 'box must fit'),
    (lambda d: d['destinations'].update(PICK_01=d['destinations']['SHELF_01']), 'distinct'),
    (lambda d: d['approach'].update(staging_gap=0), 'must be > 0'),
    (lambda d: d['destinations']['SHELF_01'].pop('face_offset'), 'missing required key'),
    (lambda d: d.pop('approach'), 'missing required key "approach"'),
])
def test_invalid_configs_rejected(mutate, message):
    with pytest.raises(MissionConfigError, match=message):
        parse_mission(mutated(mutate))


def test_invalid_yaml_rejected(tmp_path):
    f = tmp_path / 'bad.yaml'
    f.write_text('boxes: [unclosed')
    with pytest.raises(MissionConfigError, match='invalid YAML'):
        load_mission(f)


# ---------------------------------------------------------------- racks, variants, camera_verify

RACKS_FILE = MISSION_FILE.parent / 'warehouse_mission_racks.yaml'


def test_rack_destinations_have_two_levels_with_the_pose_of_the_shelves(mission):
    d = mission.destinations
    assert (d['RACK_W_LOW'].surface_height, d['RACK_W_HIGH'].surface_height) == (0.30, 1.30)
    assert (d['RACK_E_LOW'].surface_height, d['RACK_E_HIGH'].surface_height) == (0.30, 1.30)
    for k in ('RACK_W_LOW', 'RACK_W_HIGH'):
        assert (d[k].pose.x, d[k].pose.y) == (d['RACK_W_LOW'].pose.x, 5.3)   # same pose
        assert d[k].face_offset == 0.5 and d[k].pose.yaw == d['SHELF_01'].pose.yaw
    # the camera is on the carriage: every deck is checked by the camera unless it is disabled
    assert all(d[k].camera_verify for k in d)


def test_the_racks_mission_extends_the_default_mission():
    racks, default = load_mission(RACKS_FILE), load_mission(MISSION_FILE)
    assert racks.box_ids == ('BOX_D', 'BOX_E', 'BOX_F')
    assert [b.payload for b in racks.boxes] == [
        'BOX_D:RACK_W_HIGH', 'BOX_E:SHELF_02', 'BOX_F:RACK_W_LOW']
    assert racks.destinations == default.destinations and racks.pickups == default.pickups
    assert racks.load == default.load and racks.home == default.home
    assert racks.staging_gap == default.staging_gap


def test_extends_replaces_top_level_keys_and_detects_loops(tmp_path):
    from forklift_task_manager.mission_config import read_mission_data
    (tmp_path / 'base.yaml').write_text(MISSION_FILE.read_text())
    (tmp_path / 'child.yaml').write_text(
        'extends: base.yaml\nboxes:\n  - {id: BOX_X, destination: SHELF_01, pickup: PICK_01}\n')
    data = read_mission_data(tmp_path / 'child.yaml')
    assert [b['id'] for b in data['boxes']] == ['BOX_X'] and 'extends' not in data
    assert data['destinations'] == RAW['destinations']
    (tmp_path / 'a.yaml').write_text('extends: b.yaml\n')
    (tmp_path / 'b.yaml').write_text('extends: a.yaml\n')
    with pytest.raises(MissionConfigError, match='loop'):
        read_mission_data(tmp_path / 'a.yaml')


def test_camera_verify_must_be_a_boolean():
    parse_mission(mutated(lambda d: d['destinations']['SHELF_01'].update(camera_verify=False)))
    with pytest.raises(MissionConfigError, match='camera_verify'):
        parse_mission(mutated(lambda d: d['destinations']['SHELF_01'].update(camera_verify=1)))


def test_the_environment_variable_selects_the_mission_file(monkeypatch):
    from forklift_task_manager.mission_config import default_mission_path
    monkeypatch.setenv('FORKLIFT_MISSION_FILE', str(RACKS_FILE))
    assert default_mission_path() == str(RACKS_FILE)
    monkeypatch.delenv('FORKLIFT_MISSION_FILE')
    assert default_mission_path().endswith('warehouse_mission.yaml')


# ---------------------------------------------------------------- pickups on a deck (racks)

PICK_FILE = MISSION_FILE.parent / 'warehouse_mission_racks_pick.yaml'


def test_floor_pickups_have_no_surface_and_rack_pickups_have_the_deck_height(mission):
    assert mission.pickup_surface_height('PICK_01') == 0.0
    assert mission.box_pickup_surface_height('BOX_A') == 0.0
    assert mission.pickup_surface_height('PICK_RACK_W_LOW') == 0.30
    assert mission.pickup_surface_height('PICK_RACK_W_HIGH') == 1.30
    assert set(mission.pickup_surfaces) == {
        'PICK_RACK_W_LOW', 'PICK_RACK_W_HIGH', 'PICK_RACK_E_LOW', 'PICK_RACK_E_HIGH'}


def test_a_rack_pickup_has_the_pose_and_the_deck_of_the_rack_destination(mission):
    """The same slot is a pickup and a destination: the pose and the deck must agree."""
    for side in ('W', 'E'):
        for level in ('LOW', 'HIGH'):
            pick, dest = (mission.pickups[f'PICK_RACK_{side}_{level}'],
                          mission.destinations[f'RACK_{side}_{level}'])
            assert (pick.x, pick.y, pick.yaw) == (dest.pose.x, dest.pose.y, dest.pose.yaw)
            assert mission.pickup_surfaces[f'PICK_RACK_{side}_{level}'].surface_height == \
                dest.surface_height
            assert mission.pickup_surfaces[f'PICK_RACK_{side}_{level}'].face_offset == \
                dest.face_offset


def test_the_racks_pick_mission_starts_boxes_on_both_decks_and_the_floor():
    m = load_mission(PICK_FILE)
    assert [(b.box_id, m.box_pickup_surface_height(b.box_id)) for b in m.boxes] == [
        ('BOX_G', 1.30), ('BOX_H', 0.30), ('BOX_I', 0.0)]
    assert [b.payload for b in m.boxes] == [
        'BOX_G:SHELF_01', 'BOX_H:SHELF_03', 'BOX_I:SHELF_02']


def test_pickup_surface_options_are_validated():
    def pick(**kw):
        return lambda d: d['pickups'].update(PICK_X={'x': 0.0, 'y': 0.0, 'yaw': 0.0, **kw})
    assert 'PICK_X' not in parse_mission(mutated(pick(surface_height=0.0))).pickup_surfaces
    assert parse_mission(mutated(pick(surface_height=0.5))).pickup_surface_height('PICK_X') == 0.5
    with pytest.raises(MissionConfigError, match='surface_height'):
        parse_mission(mutated(pick(surface_height=-0.1)))
    with pytest.raises(MissionConfigError, match='face_offset needs'):
        parse_mission(mutated(pick(face_offset=0.5)))


# ---------------------------------------------------------------- joint loads (two forklifts)

CARRY_FILE = MISSION_FILE.parent / 'warehouse_mission_carry.yaml'


def carry_data(fn=lambda d: None):
    from forklift_task_manager.mission_config import read_mission_data
    data = copy.deepcopy(read_mission_data(CARRY_FILE))
    fn(data)
    return data


def test_the_carry_mission_has_one_joint_load_of_two_halves_1_2_m_apart():
    m = load_mission(CARRY_FILE)
    assert m.box_ids == ('BOX_M1', 'BOX_M2')
    (jl,) = m.joint_loads
    assert jl.parts == ('BOX_M1', 'BOX_M2') and jl.mass == pytest.approx(75.0)
    assert m.joint_of('BOX_M2') is jl and m.joint_of('BOX_A') is None
    pick, dest = m.joint_layout(jl), m.joint_destination_layout(jl)
    assert pick.spacing == pytest.approx(1.2) and pick.span == pytest.approx(1.2)
    assert (pick.pose.x, pick.pose.y) == pytest.approx((0.0, -4.6))
    assert (dest.pose.x, dest.pose.y) == pytest.approx((0.0, 5.3))
    # one rigid body: each half keeps its offset in the load frame (the load turns by 180 degrees)
    assert pick.offsets == pytest.approx(dest.offsets)
    # so the half of forklift_1 (west at the pickup) is east at the destination
    west_at_pickup = m.pickups[m.box('BOX_M1').pickup].x < 0
    east_at_destination = m.destinations[m.box('BOX_M1').destination].pose.x > 0
    assert west_at_pickup and east_at_destination


def test_the_staging_of_a_joint_part_is_navigated_0_2_m_wider_apart():
    m = load_mission(CARRY_FILE)
    m1, m2 = m.pickup_staging('BOX_M1'), m.pickup_staging('BOX_M2')
    a1, a2 = (m.apart_from_partners(b, s) for b, s in (('BOX_M1', m1), ('BOX_M2', m2)))
    assert math.dist((a1.x, a1.y), (m1.x, m1.y)) == pytest.approx(0.2)
    assert math.dist((a1.x, a1.y), (a2.x, a2.y)) == pytest.approx(
        math.dist((m1.x, m1.y), (m2.x, m2.y)) + 0.4)
    assert a1.yaw == m1.yaw
    # the destinations too, and a normal box does not move
    d = m.destination_staging(m.box('BOX_M1').destination)
    assert math.dist((d.x, d.y), (m.apart_from_partners('BOX_M1', d, True).x, d.y)) == \
        pytest.approx(0.2)
    normal = load_mission(MISSION_FILE)
    s = normal.pickup_staging('BOX_A')
    assert normal.apart_from_partners('BOX_A', s) == s


@pytest.mark.parametrize('mutate, message', [
    (lambda d: d['joint_loads'][0].update(parts=['BOX_M1']), 'two or more'),
    (lambda d: d['joint_loads'][0].update(parts=['BOX_M1', 'BOX_X']), 'not a box'),
    (lambda d: d['pickups']['PICK_BIG_E'].update(yaw=0.0), 'another yaw'),
    (lambda d: d['pickups']['PICK_BIG_E'].update(y=-4.0), 'not in one row'),
    (lambda d: (d['pickups']['PICK_BIG_E'].update(x=0.2),
                d['destinations']['SHELF_BIG_W'].update(x=-0.2)), 'at least'),
    (lambda d: d['destinations']['SHELF_BIG_E'].update(x=0.9), 'rigid body'),
    (lambda d: (d['boxes'][0].update(destination='SHELF_BIG_W'),
                d['boxes'][1].update(destination='SHELF_BIG_E')), 'rigid body'),
    (lambda d: d['joint_loads'].append(dict(d['joint_loads'][0], id='BIG_2')), 'another joint'),
    (lambda d: d['joint_loads'][0].update(mass=0), 'mass'),
])
def test_invalid_joint_loads_are_rejected(mutate, message):
    with pytest.raises(MissionConfigError, match=message):
        parse_mission(carry_data(mutate))


# ---------------------------------------------------------------- the mass of each box

def test_box_without_mass_uses_the_load_mass(mission):
    assert mission.box('BOX_A').mass is None
    assert mission.box_mass('BOX_A') == mission.load.mass


def test_box_mass_overrides_the_load_mass():
    cfg = parse_mission(mutated(lambda d: d['boxes'][0].update(mass=200.0)))
    assert cfg.box_mass(cfg.boxes[0].box_id) == 200.0
    assert cfg.box_mass(cfg.boxes[1].box_id) == cfg.load.mass


@pytest.mark.parametrize('bad', [-5.0, 0.0, 'heavy'])
def test_invalid_box_mass_rejected(bad):
    with pytest.raises(MissionConfigError, match='mass'):
        parse_mission(mutated(lambda d: d['boxes'][0].update(mass=bad)))
