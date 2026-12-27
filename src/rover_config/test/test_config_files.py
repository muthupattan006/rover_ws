"""Sanity checks for the centralized configuration files."""
import os

import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')


def _load(rel):
    with open(os.path.join(CONFIG, rel), 'r') as f:
        return yaml.safe_load(f)


def test_all_yaml_parse():
    for root, _, files in os.walk(CONFIG):
        for name in files:
            if name.endswith('.yaml'):
                with open(os.path.join(root, name)) as f:
                    assert yaml.safe_load(f) is not None, name


def test_dimensions_consistent():
    d = _load('hardware/robot_dimensions.yaml')['robot_dimensions']
    wheels = d['wheels']
    assert wheels['radius'] > 0.0
    assert len(wheels['x_positions']) == wheels['count_per_side']
    assert len(wheels['track_widths']) == wheels['count_per_side']
    fp = d['footprint']
    assert fp['min_x'] < fp['max_x'] and fp['min_y'] < fp['max_y']
    # base_link height should equal wheel centre depth + radius (flat-ground rest pose)
    assert abs(d['base_link_height'] - (-wheels['z_center'] + wheels['radius'])) < 1e-3


def test_extrinsics_shape():
    e = _load('hardware/sensor_extrinsics.yaml')['sensor_extrinsics']
    for name, s in e.items():
        assert len(s['xyz']) == 3, name
        assert len(s['rpy']) == 3, name


def test_magnetometer_disabled():
    """CAC rule: compass data must not be used."""
    assert _load('hardware/imu.yaml')['imu']['use_magnetometer'] is False


def test_arena_has_no_obstacle_positions():
    """CAC rule: obstacle locations must not be uploaded to the robot."""
    arena = _load('arena/cac_arena.yaml')['arena']
    forbidden = {'obstacles', 'boulders', 'craters', 'rocks'}
    assert not forbidden.intersection(arena.keys())
