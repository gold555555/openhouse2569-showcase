"""Compare the runtime occupancy grid to the map bound to A/B/C/D."""
import math
from pathlib import Path

from PIL import Image
import yaml


class ExpectedMap:
    def __init__(self, filename):
        path = Path(filename).expanduser().resolve()
        meta = yaml.safe_load(path.read_text())
        if meta.get('mode', 'trinary') != 'trinary':
            raise ValueError('Waypoint verification currently requires a trinary map')
        image = Path(meta['image'])
        if not image.is_absolute():
            image = path.parent / image
        with Image.open(image) as source:
            if source.mode != 'L':
                raise ValueError('Waypoint verification requires an 8-bit grayscale map')
            self.width, self.height = source.size
            pixels = list(source.getdata())
        self.resolution = float(meta['resolution'])
        self.origin = tuple(float(v) for v in meta['origin'])
        if (self.resolution <= 0 or len(self.origin) != 3
                or not all(math.isfinite(v) for v in (self.resolution, *self.origin))):
            raise ValueError('Invalid map resolution/origin')
        free = float(meta['free_thresh'])
        occupied = float(meta['occupied_thresh'])
        if not 0 <= free < occupied <= 1:
            raise ValueError('Invalid map thresholds')
        cells = []
        for y in reversed(range(self.height)):
            for x in range(self.width):
                probability = pixels[y * self.width + x] / 255.0
                if not meta.get('negate', 0):
                    probability = 1.0 - probability
                cells.append(100 if probability > occupied else 0 if probability < free else -1)
        self.cells = cells

    def matches(self, msg):
        info = msg.info
        p, q = info.origin.position, info.origin.orientation
        yaw = self.origin[2]
        expected = (self.origin[0], self.origin[1], 0., 0., 0.,
                    math.sin(yaw / 2), math.cos(yaw / 2))
        actual = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        pose_ok = all(math.isfinite(v) for v in actual) and (
            all(abs(a-b) < 1e-6 for a, b in zip(actual, expected))
            or (all(abs(a-b) < 1e-6 for a, b in zip(actual[:3], expected[:3]))
                and all(abs(a+b) < 1e-6 for a, b in zip(actual[3:], expected[3:]))))
        return (msg.header.frame_id == 'map' and info.width == self.width
                and info.height == self.height and pose_ok
                and abs(info.resolution-self.resolution) < 1e-7
                and list(msg.data) == self.cells)
