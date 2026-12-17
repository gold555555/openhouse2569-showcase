"""Load map-bound destinations without accepting coordinates from the LLM."""

import hashlib
import json
import math
from pathlib import Path

import yaml


DESTINATION_IDS = ('A', 'B', 'C', 'D')


def load_waypoints(filename):
    """Validate destinations and reject files belonging to a different map."""
    path = Path(filename).expanduser().resolve()
    data = json.loads(path.read_text())
    if data.get('schema_version') != 1 or data.get('frame_id') != 'map':
        raise ValueError('Expected waypoint schema_version=1 and frame_id=map')
    points = data.get('waypoints', {})
    if set(points) != set(DESTINATION_IDS):
        raise ValueError('Waypoint IDs must be exactly A, B, C, D')

    map_file = Path(data['map_yaml']).expanduser()
    if not map_file.is_absolute():
        map_file = path.parent / map_file
    if hashlib.sha256(map_file.read_bytes()).hexdigest() != data.get('map_yaml_sha256'):
        raise ValueError('Map metadata changed: revalidate A/B/C/D origin, resolution and thresholds')
    map_meta = yaml.safe_load(map_file.read_text())
    data['map_yaml'] = str(map_file.resolve())
    image = Path(map_meta['image'])
    if not image.is_absolute():
        image = map_file.parent / image
    digest = hashlib.sha256(image.read_bytes()).hexdigest()
    if digest != data.get('map_image_sha256'):
        raise ValueError('Map image changed: revalidate A/B/C/D before using this map')

    for name, point in points.items():
        values = [point['position'][key] for key in ('x', 'y', 'z')]
        quaternion = [point['orientation'][key] for key in ('x', 'y', 'z', 'w')]
        if not all(type(v) in (int, float) and math.isfinite(v)
                   for v in values + quaternion):
            raise ValueError(f'{name}: coordinates must be finite numbers')
        if abs(values[2]) > 1e-6:
            raise ValueError(f'{name}: ground navigation requires z=0')
        if abs(sum(v * v for v in quaternion) - 1.0) > 1e-4:
            raise ValueError(f'{name}: quaternion must be normalized')
    return data
