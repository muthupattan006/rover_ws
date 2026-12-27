"""Helpers for reading the centralized YAML files in the rover_config package.

Usable from launch files and from nodes. Launch files pass the values on as
ROS parameters so nodes stay reusable without rover_config.
"""
import os

import yaml


def config_dir():
    """Absolute path of rover_config/config (installed share directory)."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('rover_config'), 'config')


def config_path(relative):
    """Absolute path of a file inside rover_config/config."""
    return os.path.join(config_dir(), relative)


def load_yaml(path):
    """Load a YAML file; raise a clear error if missing or empty."""
    if not os.path.isfile(path):
        raise FileNotFoundError('Configuration file not found: %s' % path)
    with open(path, 'r') as f:
        data = yaml.safe_load(f)
    if data is None:
        raise ValueError('Configuration file is empty: %s' % path)
    return data


def load_section(relative, section):
    """Load one top-level section (e.g. 'lidar') from a rover_config file."""
    data = load_yaml(config_path(relative))
    if section not in data:
        raise KeyError('Section %r missing in %s' % (section, relative))
    return data[section]


def flatten(params, prefix=''):
    """Flatten nested dicts to dotted ROS parameter names, dropping None values.

    ROS 2 parameters cannot be None, so unknown hardware values stay
    unset and nodes fall back to their own safe handling.
    """
    out = {}
    for key, value in params.items():
        name = prefix + str(key)
        if isinstance(value, dict):
            out.update(flatten(value, name + '.'))
        elif value is not None:
            out[name] = value
    return out


def write_params_file(data, name):
    """Write a (modified) ROS params dict to a temp YAML file and return its path.

    Used by launch files that adapt a base parameter file from rover_config
    values (e.g. the Nav2 footprint) instead of duplicating numbers.
    """
    import tempfile
    fd, path = tempfile.mkstemp(prefix=name + '_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)
    return path


def footprint_polygon(dims):
    """Nav2 footprint string from robot_dimensions['footprint'] (incl. padding)."""
    fp = dims['footprint']
    pad = float(fp.get('padding', 0.0))
    x0, x1 = fp['min_x'] - pad, fp['max_x'] + pad
    y0, y1 = fp['min_y'] - pad, fp['max_y'] + pad
    pts = [(x1, y1), (x1, y0), (x0, y0), (x0, y1)]
    return '[' + ', '.join('[%.3f, %.3f]' % p for p in pts) + ']'


def deep_merge(base, override):
    """Recursively merge `override` into `base` (in place) and return `base`.

    * dicts are merged key by key, lists and scalars replace;
    * a dict containing ``__replace__: true`` replaces the base dict entirely
      (used to swap a plugin's whole parameter block, e.g. DWB -> RPP).
    """
    for key, value in override.items():
        if isinstance(value, dict) and value.get('__replace__'):
            base[key] = {k: v for k, v in value.items() if k != '__replace__'}
        elif isinstance(value, dict) and isinstance(base.get(key), dict):
            deep_merge(base[key], value)
        else:
            base[key] = value
    return base


def iter_ros_parameters(params):
    """Yield every ``ros__parameters`` dict in a ROS params file (any nesting)."""
    if isinstance(params, dict):
        for key, value in params.items():
            if key == 'ros__parameters' and isinstance(value, dict):
                yield value
            else:
                yield from iter_ros_parameters(value)
