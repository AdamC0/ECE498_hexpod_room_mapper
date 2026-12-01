from __future__ import absolute_import

import array
import base64
import json
import zlib


PROTOCOL_VERSION = 1


def _array_bytes(values):
    packed = array.array('b', (int(value) for value in values))
    return packed.tobytes() if hasattr(packed, 'tobytes') else packed.tostring()


def encode_cells(values):
    return base64.b64encode(zlib.compress(_array_bytes(values), 6)).decode('ascii')


def decode_cells(encoded, expected):
    raw = zlib.decompress(base64.b64decode(encoded.encode('ascii')))
    cells = array.array('b')
    if hasattr(cells, 'frombytes'):
        cells.frombytes(raw)
    else:
        cells.fromstring(raw)
    if len(cells) != int(expected):
        raise ValueError('grid payload has {} cells; expected {}'.format(len(cells), expected))
    return list(cells)


def validate_grid(grid):
    required = ('robot_id', 'session_id', 'revision', 'width', 'height', 'resolution',
                'origin_x', 'origin_y', 'origin_yaw', 'data')
    missing = [key for key in required if key not in grid]
    if missing:
        raise ValueError('missing grid fields: {}'.format(', '.join(missing)))
    width, height = int(grid['width']), int(grid['height'])
    if width <= 0 or height <= 0 or width * height > 16000000:
        raise ValueError('invalid grid dimensions')
    resolution = float(grid['resolution'])
    if not 0.01 <= resolution <= 1.0:
        raise ValueError('invalid grid resolution')
    if abs(float(grid['origin_yaw'])) > 1e-3:
        raise ValueError('rotated OccupancyGrid origins are not supported')
    return width, height


def pack_grid(grid):
    width, height = validate_grid(grid)
    data = grid['data']
    if len(data) != width * height:
        raise ValueError('grid data length does not match dimensions')
    packed = dict(grid)
    packed['protocol'] = PROTOCOL_VERSION
    packed['data'] = encode_cells(data)
    packed['encoding'] = 'zlib-int8-base64'
    return packed


def unpack_grid(packed):
    if int(packed.get('protocol', 0)) != PROTOCOL_VERSION:
        raise ValueError('unsupported shared-map protocol')
    if packed.get('encoding') != 'zlib-int8-base64':
        raise ValueError('unsupported grid encoding')
    grid = dict(packed)
    width, height = validate_grid(grid)
    grid['data'] = decode_cells(grid['data'], width * height)
    grid.pop('protocol', None)
    grid.pop('encoding', None)
    return grid


def dumps_grid(grid):
    return json.dumps(pack_grid(grid), separators=(',', ':')).encode('utf-8')


def loads_grid(payload):
    if not isinstance(payload, str):
        payload = payload.decode('utf-8')
    return unpack_grid(json.loads(payload))
