"""Load and save named locations (x, y, yaw in the map frame) as YAML.

File layout:

    map: real_map2
    locations:
      office: {x: 1.25, y: -3.4, yaw: 1.5708}

This module has no ROS imports so it can be unit tested on its own.
"""

import math
import os

import yaml

DEFAULT_FILE = '~/service_bot/locations.yaml'
ENV_VAR = 'SERVICE_BOT_LOCATIONS'


def default_path():
    """Return the locations file path: $SERVICE_BOT_LOCATIONS or the default."""
    return os.path.expanduser(os.environ.get(ENV_VAR, DEFAULT_FILE))


def load(path):
    """Return the whole file as a dict, with an empty 'locations' if missing."""
    path = os.path.expanduser(path)
    if not os.path.exists(path):
        return {'locations': {}}
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    data.setdefault('locations', {})
    if data['locations'] is None:
        data['locations'] = {}
    return data


def save(path, data):
    """Write the dict back to disk (creating the folder if needed)."""
    path = os.path.expanduser(path)
    folder = os.path.dirname(path)
    if folder:
        os.makedirs(folder, exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write('# Named locations in the map frame. x, y in metres, yaw in radians.\n')
        yaml.safe_dump(data, f, default_flow_style=None, sort_keys=False)
    os.replace(tmp, path)


def set_location(path, name, x, y, yaw, map_name=None):
    """Add or overwrite one location. Returns True if it replaced an old one."""
    data = load(path)
    replaced = name in data['locations']
    data['locations'][name] = {
        'x': round(float(x), 3),
        'y': round(float(y), 3),
        'yaw': round(normalize_angle(float(yaw)), 4),
    }
    if map_name:
        data['map'] = map_name
    save(path, data)
    return replaced


def remove_location(path, name):
    """Delete one location. Returns True if it existed."""
    data = load(path)
    if name not in data['locations']:
        return False
    del data['locations'][name]
    save(path, data)
    return True


def get(data, name):
    """Return (x, y, yaw) for a name, or raise KeyError listing known names."""
    locs = data.get('locations') or {}
    if name not in locs:
        known = ', '.join(sorted(locs)) or '(none saved yet)'
        raise KeyError(f"Unknown location '{name}'. Known: {known}")
    loc = locs[name]
    return float(loc['x']), float(loc['y']), float(loc.get('yaw', 0.0))


def pixel_to_map(map_yaml, px, py):
    """Convert an image pixel (column px, row py; row 0 = top) of a map_server
    map to map-frame metres, using the map YAML's resolution and origin."""
    map_yaml = os.path.expanduser(map_yaml)
    with open(map_yaml) as f:
        meta = yaml.safe_load(f)
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    image = os.path.join(os.path.dirname(map_yaml), meta['image'])
    _, height = pgm_size(image)
    # Centre of the pixel; image rows grow downwards, map y grows upwards.
    return ox + (px + 0.5) * res, oy + (height - py - 0.5) * res


def pgm_size(path):
    """Return (width, height) from a PGM (P2/P5) header."""
    tokens = []
    with open(path, 'rb') as f:
        while len(tokens) < 3:
            line = f.readline()
            if not line:
                break
            line = line.split(b'#', 1)[0]
            tokens += line.split()
    if not tokens or tokens[0] not in (b'P2', b'P5'):
        raise ValueError(f'{path} is not a PGM file')
    return int(tokens[1]), int(tokens[2])


def normalize_angle(a):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_to_quaternion(yaw):
    """Return (x, y, z, w) for a rotation of yaw radians about z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quaternion_to_yaw(x, y, z, w):
    """Return the yaw (rotation about z) of a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
