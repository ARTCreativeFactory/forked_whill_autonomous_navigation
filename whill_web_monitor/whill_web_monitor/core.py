"""Pure functions for Nav2 map, route and browser payloads (no ROS dependency)."""
from dataclasses import dataclass
from pathlib import Path
import base64
import math
import struct
import zlib
import yaml

MAX_MAP_PIXELS = 25_000_000
MAX_COSTMAP_CELLS = 512 * 512


def _pgm_tokens(raw):
    """Yield PGM header tokens without consuming the first binary pixel byte."""
    pos = 0
    while pos < len(raw):
        while pos < len(raw) and raw[pos] in b' \r\n\t\f\v':
            pos += 1
        if pos < len(raw) and raw[pos] == 35:
            while pos < len(raw) and raw[pos] not in b'\r\n':
                pos += 1
            continue
        if pos >= len(raw):
            break
        start = pos
        while pos < len(raw) and raw[pos] not in b' \r\n\t\f\v#':
            pos += 1
        if start == pos:
            continue
        yield raw[start:pos], pos


def parse_pgm(raw):
    tokens = _pgm_tokens(raw)
    try:
        magic, _ = next(tokens)
        width, _ = next(tokens)
        height, _ = next(tokens)
        max_value, end = next(tokens)
        width, height, max_value = int(width), int(height), int(max_value)
    except (StopIteration, ValueError) as error:
        raise ValueError('Malformed PGM header') from error
    if magic not in (b'P5', b'P2') or not (width > 0 and height > 0 and width * height <= MAX_MAP_PIXELS):
        raise ValueError('Unsupported PGM or map dimensions')
    if not (1 <= max_value <= 255):
        raise ValueError('Only 8-bit PGM maps supported')
    pixels = width * height
    if magic == b'P5':
        if end >= len(raw) or raw[end] not in b' \r\n\t\f\v':
            raise ValueError('PGM raster separator missing')
        start = end + (2 if raw[end:end + 2] == b'\r\n' else 1)
        raster = raw[start:start + pixels]
        if len(raster) != pixels:
            raise ValueError('Incomplete PGM raster')
    else:
        try:
            values = [int(next(tokens)[0]) for _ in range(pixels)]
        except (StopIteration, ValueError) as error:
            raise ValueError('Incomplete P2 raster') from error
        if any(value < 0 or value > max_value for value in values):
            raise ValueError('Invalid PGM pixel')
        raster = bytes(values)
    if max_value != 255:
        raster = bytes(round(v * 255 / max_value) for v in raster)
    return width, height, raster


def png_gray(width, height, pixels):
    if len(pixels) != width * height:
        raise ValueError('Unexpected pixel buffer length')

    def chunk(name, data):
        body = name + data
        return struct.pack('!I', len(data)) + body + struct.pack('!I', zlib.crc32(body))

    filtered = b''.join(b'\0' + pixels[row * width:(row + 1) * width] for row in range(height))
    return (b'\x89PNG\r\n\x1a\n'
            + chunk(b'IHDR', struct.pack('!IIBBBBB', width, height, 8, 0, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(filtered, level=6))
            + chunk(b'IEND', b''))


@dataclass(frozen=True)
class MapAssets:
    metadata: dict
    png: bytes


def load_map(map_yaml):
    map_path = Path(map_yaml).expanduser().resolve(strict=True)
    with map_path.open('r', encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict) or not isinstance(config.get('image'), str):
        raise ValueError('Invalid Nav2 map.yaml')
    image_path = (map_path.parent / config['image']).expanduser().resolve(strict=True)
    if image_path.suffix.lower() != '.pgm':
        raise ValueError('Expected a PGM image in Nav2 map.yaml')
    resolution = float(config['resolution'])
    origin = [float(value) for value in config['origin']]
    if not (len(origin) == 3 and resolution > 0 and math.isfinite(resolution)
            and all(math.isfinite(value) for value in origin)):
        raise ValueError('Invalid resolution or origin')
    width, height, pixels = parse_pgm(image_path.read_bytes())
    metadata = {
        'width': width, 'height': height,
        'resolution': resolution, 'origin': origin,
        'image': '/map.png', 'frame_id': 'map',
    }
    return MapAssets(metadata=metadata, png=png_gray(width, height, pixels))


def load_route(route_yaml, map_yaml):
    if not route_yaml:
        return []
    route_file = Path(route_yaml).expanduser().resolve(strict=True)
    with route_file.open('r', encoding='utf-8') as stream:
        route = yaml.safe_load(stream)
    if not isinstance(route, dict) or route.get('version') not in (1, 2, 3) or route.get('frame_id') != 'map':
        raise ValueError('Invalid waypoint route version/frame')
    if Path(route.get('map_yaml', '')).expanduser().resolve() != Path(map_yaml).expanduser().resolve():
        raise ValueError('Waypoint route and 2D map do not match')
    records = route.get('waypoints')
    if not isinstance(records, list) or len(records) > 1000:
        raise ValueError('Invalid number of route waypoints')
    items, ids = [], set()
    for record in records:
        if not isinstance(record, dict) or not isinstance(record.get('id'), str):
            raise ValueError('Invalid waypoint entry')
        name = record['id']
        x, y = record.get('x'), record.get('y')
        if (name in ids or len(name) > 48 or not name or
                any(type(v) not in (float, int) or not math.isfinite(v) for v in (x, y))):
            raise ValueError('Invalid waypoint ID or coordinate')
        ids.add(name)
        skippable = record.get('skippable', True)
        yaw = record.get('yaw')
        orientation_required = record.get('orientation_required', False)
        speed = record.get('speed_limit_mps')
        description = record.get('description', '')
        version = route['version']
        if version < 3 and 'wait_for_input' in record:
            raise ValueError(f'{name}: Version 3 is required for input wait')
        if version == 3 and 'wait_time_sec' in record:
            raise ValueError(f'{name}: Legacy wait_time_sec is not allowed')
        if version == 2:
            legacy_wait = record.get('wait_time_sec', 0.0)
            if (type(legacy_wait) not in (int, float)
                    or not math.isfinite(legacy_wait) or legacy_wait < 0):
                raise ValueError(f'{name}: invalid legacy wait time')
            wait = legacy_wait > 0.0
        else:
            wait = record.get('wait_for_input', False)
        def valid_number(value):
            return type(value) in (int, float) and math.isfinite(value)
        if any(type(v) is not bool for v in (skippable, orientation_required, wait)):
            raise ValueError(f'{name}: invalid boolean property')
        if (yaw is not None and not valid_number(yaw)) or (orientation_required and yaw is None):
            raise ValueError(f'{name}: invalid yaw')
        if speed is not None and (not valid_number(speed) or speed <= 0):
            raise ValueError(f'{name}: invalid speed')
        if skippable and (wait or speed is not None):
            raise ValueError(f'{name}: control point cannot be skipped')
        if not isinstance(description, str):
            raise ValueError(f'{name}: invalid description')
        if route['version'] == 1 and any(k in record for k in ('wait_time_sec', 'wait_for_input', 'speed_limit_mps', 'description')):
            raise ValueError(f'{name}: Version 2 or later is required for control attributes')
        items.append({
            'id': name,
            'x': float(x),
            'y': float(y),
            'skippable': skippable,
            'yaw': None if yaw is None else float(yaw),
            'orientation_required': orientation_required,
            'wait_for_input': wait,
            'speed_limit_mps': None if speed is None else float(speed),
            'description': description})
    return items


def serialize_costmap(msg):
    """Compact, bounded OccupancyGrid encoding. -1 becomes unsigned 255."""
    width, height = msg.info.width, msg.info.height
    if not (0 < width * height <= MAX_COSTMAP_CELLS and width <= 512 and height <= 512):
        raise ValueError('Costmap dimensions exceed monitor limits')
    if len(msg.data) != width * height:
        raise ValueError('Invalid costmap raster length')
    q = msg.info.origin.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return {
        'width': width, 'height': height,
        'resolution': round(float(msg.info.resolution), 6),
        'origin': [float(msg.info.origin.position.x), float(msg.info.origin.position.y), yaw],
        'frame_id': msg.header.frame_id,
        'data_b64': base64.b64encode(bytes(v & 255 for v in msg.data)).decode('ascii'),
    }


def sample_path(msg, max_points=500):
    if msg.header.frame_id != 'map':
        return []
    poses = msg.poses
    if not poses:
        return []
    step = max(1, math.ceil(len(poses) / max_points))
    indices = list(range(0, len(poses), step))
    if indices[-1] != len(poses) - 1:
        indices.append(len(poses) - 1)
    return [[round(poses[i].pose.position.x, 3), round(poses[i].pose.position.y, 3)]
            for i in indices]
