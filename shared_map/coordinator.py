#!/usr/bin/env python3
from __future__ import absolute_import, print_function

import argparse
import binascii
import json
import math
import os
import struct
import threading
import time
import zlib
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
from urllib.parse import parse_qs, urlparse

import numpy as np
import yaml

from fusion import (configured_transform, estimate_transform, fuse_grids, identity_transform,
                    transform_points)
from protocol import dumps_grid, loads_grid, pack_grid


def render_grid_png(grid):
    """Render an OccupancyGrid as a cached, browser-friendly RGBA PNG."""
    width, height = int(grid['width']), int(grid['height'])
    cells = np.asarray(grid['data'], dtype=np.int16).reshape((height, width))
    cells = np.flipud(cells)
    rgba = np.empty((height, width, 4), dtype=np.uint8)
    rgba[:, :, :] = (17, 26, 34, 255)
    free = cells >= 0
    rgba[free] = (232, 240, 242, 255)
    occupied = cells >= 50
    rgba[occupied] = (244, 91, 74, 255)
    rows = b''.join(b'\x00' + row.tobytes() for row in rgba)

    def chunk(kind, payload):
        checksum = binascii.crc32(kind + payload) & 0xffffffff
        return struct.pack('>I', len(payload)) + kind + payload + struct.pack('>I', checksum)

    header = struct.pack('>IIBBBBB', width, height, 8, 6, 0, 0, 0)
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', header) +
            chunk(b'IDAT', zlib.compress(rows, 6)) + chunk(b'IEND', b''))


class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class SharedState(object):
    def __init__(self, config):
        self.lock = threading.RLock()
        self.config = config
        self.anchor = config['anchor_robot']
        self.grids = {}
        self.poses = {}
        self.transforms = {self.anchor: identity_transform()}
        self.transform_info = {self.anchor: {'score': 1.0, 'automatic': False, 'status': 'anchor'}}
        for robot_id, values in (config.get('manual_transforms') or {}).items():
            self.transforms[robot_id] = configured_transform(values)
            self.transform_info[robot_id] = {'score': 1.0, 'automatic': False, 'status': 'manual'}
        self.shared = None
        self.shared_info = None
        self.shared_png = None
        self.revision = 0
        self.updated = 0.0
        self.dirty = False
        self.condition = threading.Condition(self.lock)
        self.next_alignment = {}
        self.aligning = set()
        self.worker = threading.Thread(target=self._maintenance_loop)
        self.worker.daemon = True
        self.worker.start()

    def update(self, grid):
        robot_id = grid['robot_id']
        with self.lock:
            old = self.grids.get(robot_id)
            self.grids[robot_id] = grid
            if old is not None and old['session_id'] != grid['session_id'] and robot_id != self.anchor:
                if self.transform_info.get(robot_id, {}).get('automatic'):
                    self.transforms.pop(robot_id, None)
                    self.transform_info.pop(robot_id, None)
                    self.next_alignment.pop(robot_id, None)
            self.dirty = True
            self.condition.notify()

    def update_pose(self, pose):
        with self.lock:
            self.poses[pose['robot_id']] = pose

    def _estimate(self, robot_id, grids):
        settings = self.config.get('alignment') or {}
        result = estimate_transform(
            grids[self.anchor], grids[robot_id],
            yaw_step_deg=settings.get('yaw_step_deg', 5.0),
            min_score=settings.get('min_score', 0.52),
            min_overlap_cells=settings.get('min_overlap_cells', 35))
        return result

    def _maintenance_loop(self):
        retry = float((self.config.get('alignment') or {}).get('retry_period', 300.0))
        while True:
            with self.condition:
                while not self.dirty:
                    self.condition.wait(timeout=5.0)
                self.dirty = False
                grids = dict(self.grids)
                transforms = dict(self.transforms)
                aligning = set(self.aligning)
                next_alignment = dict(self.next_alignment)
            now = time.time()
            candidates = [robot_id for robot_id in grids if robot_id != self.anchor and
                          robot_id not in transforms and self.anchor in grids and
                          robot_id not in aligning and
                          now >= next_alignment.get(robot_id, 0.0)]
            if candidates:
                robot_id = candidates[0]
                with self.lock:
                    self.aligning.add(robot_id)
                    self.next_alignment[robot_id] = now + retry
                worker = threading.Thread(target=self._alignment_job,
                                          args=(robot_id, grids))
                worker.daemon = True
                worker.start()
            try:
                fused = fuse_grids(grids, transforms,
                                   resolution=float(self.config.get('resolution', 0.05)),
                                   max_cells=int(self.config.get('max_cells', 4000000)))
            except Exception as exc:
                with self.lock:
                    self.transform_info['_fusion'] = {'status': 'error', 'detail': str(exc)}
                continue
            if fused is None:
                continue
            with self.lock:
                self.revision += 1
                fused.update({'robot_id': 'shared', 'session_id': 'coordinator',
                              'revision': self.revision, 'stamp': time.time(),
                              'frame_id': 'shared_map'})
                self.shared = pack_grid(fused)
                self.shared_info = {key: fused[key] for key in (
                    'revision', 'width', 'height', 'resolution', 'origin_x', 'origin_y',
                    'origin_yaw', 'frame_id')}
                self.shared_png = render_grid_png(fused)
                self.updated = time.time()

    def _alignment_job(self, robot_id, grids):
        try:
            result = self._estimate(robot_id, grids)
            with self.lock:
                current = self.grids.get(robot_id)
                if current is not None and current['session_id'] == grids[robot_id]['session_id']:
                    if result is None:
                        self.transform_info[robot_id] = {
                            'status': 'unaligned', 'automatic': True, 'score': 0.0}
                    else:
                        self.transforms[robot_id] = result.pop('matrix')
                        result['status'] = 'aligned'
                        self.transform_info[robot_id] = result
                self.dirty = True
                self.condition.notify()
        except Exception as exc:
            with self.lock:
                self.transform_info[robot_id] = {
                    'status': 'error', 'automatic': True, 'score': 0.0,
                    'detail': str(exc)}
                self.dirty = True
                self.condition.notify()
        finally:
            with self.lock:
                self.aligning.discard(robot_id)

    def status(self):
        with self.lock:
            robots = {}
            for robot_id, grid in self.grids.items():
                transform = self.transform_info.get(robot_id, {'status': 'unaligned'})
                transform = dict(transform)
                if robot_id in self.transforms:
                    transform['matrix'] = self.transforms[robot_id].tolist()
                robot = {'session_id': grid['session_id'], 'revision': grid['revision'],
                         'received': grid.get('received', 0.0), 'transform': transform}
                pose = self.poses.get(robot_id)
                matrix = self.transforms.get(robot_id)
                if pose is not None and matrix is not None and pose['session_id'] == grid['session_id']:
                    point = transform_points(matrix, np.array([[pose['x'], pose['y']]], dtype=np.float64))[0]
                    rotation = math.atan2(matrix[1, 0], matrix[0, 0])
                    yaw = math.atan2(math.sin(pose['yaw'] + rotation),
                                     math.cos(pose['yaw'] + rotation))
                    robot['pose'] = {'x': float(point[0]), 'y': float(point[1]),
                                     'yaw': float(yaw), 'stamp': pose['stamp'],
                                     'received': pose.get('received', 0.0)}
                robots[robot_id] = robot
            return {'anchor_robot': self.anchor, 'revision': self.revision, 'updated': self.updated,
                    'shared_map': self.shared_info, 'robots': robots}


class Handler(BaseHTTPRequestHandler):
    server_version = 'JetHexaSharedMap/1'

    def log_message(self, fmt, *args):
        print('%s - %s' % (self.address_string(), fmt % args), flush=True)

    def _json(self, status, value):
        body = json.dumps(value, separators=(',', ':')).encode('utf-8')
        self._bytes(status, body, 'application/json')

    def _bytes(self, status, body, content_type, cache='no-store'):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Cache-Control', cache)
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _ui(self, name, content_type):
        path = os.path.join(self.server.ui_dir, name)
        try:
            with open(path, 'rb') as stream:
                body = stream.read()
        except IOError:
            return self._json(404, {'error': 'web UI asset not found'})
        self.send_response(200)
        self.send_header('Content-Type', content_type)
        self.send_header('Cache-Control', 'no-cache')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Security-Policy',
                         "default-src 'self'; connect-src 'self'; img-src 'self' blob:; "
                         "style-src 'self'; script-src 'self'; base-uri 'none'; frame-ancestors 'none'")
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        if self.path not in ('/v1/map', '/v1/pose'):
            return self._json(404, {'error': 'not found'})
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if length <= 0 or length > self.server.max_request_bytes:
                raise ValueError('invalid request size')
            payload = self.rfile.read(length)
            if self.path == '/v1/map':
                grid = loads_grid(payload)
                if grid['robot_id'] not in self.server.allowed_robots:
                    raise ValueError('robot is not allowed')
                grid['received'] = time.time()
                self.server.state.update(grid)
                return self._json(202, {'accepted': True, 'revision': self.server.state.revision})
            pose = json.loads(payload.decode('utf-8'))
            required = ('robot_id', 'session_id', 'stamp', 'x', 'y', 'yaw')
            if any(key not in pose for key in required):
                raise ValueError('pose fields are incomplete')
            if pose['robot_id'] not in self.server.allowed_robots:
                raise ValueError('robot is not allowed')
            for key in ('stamp', 'x', 'y', 'yaw'):
                pose[key] = float(pose[key])
                if not math.isfinite(pose[key]):
                    raise ValueError('pose contains a non-finite value')
            pose['received'] = time.time()
            self.server.state.update_pose(pose)
            self._json(202, {'accepted': True})
        except Exception as exc:
            self._json(400, {'error': str(exc)})

    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path
        if path in ('/', '/ui', '/index.html'):
            return self._ui('index.html', 'text/html; charset=utf-8')
        if path == '/styles.css':
            return self._ui('styles.css', 'text/css; charset=utf-8')
        if path == '/app.js':
            return self._ui('app.js', 'application/javascript; charset=utf-8')
        if path == '/v1/status':
            return self._json(200, self.server.state.status())
        if path == '/v1/shared_map':
            with self.server.state.lock:
                shared = self.server.state.shared
            if shared is None:
                return self._json(404, {'error': 'no shared map yet'})
            return self._json(200, shared)
        if path == '/v1/shared_map.png':
            with self.server.state.lock:
                preview = self.server.state.shared_png
            if preview is None:
                return self._json(404, {'error': 'no shared map yet'})
            return self._bytes(200, preview, 'image/png')
        if path == '/v1/robot_map':
            robot_id = (parse_qs(parsed.query).get('robot_id') or [''])[0]
            if robot_id not in self.server.allowed_robots:
                return self._json(404, {'error': 'robot map not found'})
            with self.server.state.lock:
                grid = self.server.state.grids.get(robot_id)
                packed = pack_grid(grid) if grid is not None else None
            if packed is None:
                return self._json(404, {'error': 'robot map not found'})
            return self._json(200, packed)
        self._json(404, {'error': 'not found'})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    args = parser.parse_args()
    with open(args.config, 'r') as stream:
        config = yaml.safe_load(stream)
    state = SharedState(config)
    server = ThreadingHTTPServer((config.get('bind', '0.0.0.0'), int(config.get('port', 8765))), Handler)
    server.state = state
    server.allowed_robots = set(config['allowed_robots'])
    server.max_request_bytes = int(config.get('max_request_bytes', 12000000))
    server.ui_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'web')
    print('shared-map coordinator listening on {}:{}'.format(*server.server_address), flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
