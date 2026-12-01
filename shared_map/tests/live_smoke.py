#!/usr/bin/env python3
"""No-motion end-to-end smoke test for the deployed coordinator."""

import argparse
import json
import os
import sys
import urllib.request

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from protocol import dumps_grid, unpack_grid


def request(base, token, path, body=None):
    req = urllib.request.Request(base.rstrip('/') + path, data=body,
                                 headers={'X-Shared-Map-Token': token,
                                          'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=10) as response:
        return json.loads(response.read().decode('utf-8'))


def make_grid(robot_id, origin):
    cells = np.full((80, 80), -1, np.int8)
    cells[10:65, 12] = 100
    cells[64, 12:58] = 100
    cells[25:55, 45] = 100
    cells[13:63, 13:45] = 0
    return {'robot_id': robot_id, 'session_id': 'no-motion-smoke', 'revision': 1,
            'width': 80, 'height': 80, 'resolution': 0.05,
            'origin_x': origin[0], 'origin_y': origin[1], 'origin_yaw': 0.0,
            'stamp': 0.0, 'frame_id': 'map', 'data': cells.ravel().tolist()}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--base', default='http://127.0.0.1:8765')
    parser.add_argument('--token-file', required=True)
    args = parser.parse_args()
    with open(args.token_file) as stream:
        token = stream.read().strip()
    request(args.base, token, '/v1/map', dumps_grid(make_grid('jethexa_room_mapper', (0.0, 0.0))))
    request(args.base, token, '/v1/map', dumps_grid(make_grid('jethexa_dashboard', (1.5, -0.5))))
    status = request(args.base, token, '/v1/status')
    assert status['robots']['jethexa_room_mapper']['transform']['status'] == 'anchor'
    assert status['robots']['jethexa_dashboard']['transform']['status'] == 'aligned'
    shared = unpack_grid(request(args.base, token, '/v1/shared_map'))
    assert shared['robot_id'] == 'shared'
    assert 100 in shared['data']
    print('no-motion shared-map smoke test passed at revision {}'.format(shared['revision']))


if __name__ == '__main__':
    main()
