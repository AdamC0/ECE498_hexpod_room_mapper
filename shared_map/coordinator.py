#!/usr/bin/env python3
from __future__ import absolute_import, print_function

import argparse
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

import numpy as np
import yaml

from fusion import configured_transform, estimate_transform, fuse_grids, identity_transform
from protocol import dumps_grid, loads_grid, pack_grid


class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class SharedState(object):
    def __init__(self, config):
        self.lock = threading.RLock()
        self.config = config
        self.anchor = config['anchor_robot']
        self.grids = {}
        self.transforms = {self.anchor: identity_transform()}
        self.transform_info = {self.anchor: {'score': 1.0, 'automatic': False, 'status': 'anchor'}}
        for robot_id, values in (config.get('manual_transforms') or {}).items():
            self.transforms[robot_id] = configured_transform(values)
            self.transform_info[robot_id] = {'score': 1.0, 'automatic': False, 'status': 'manual'}
        self.shared = None
        self.revision = 0
        self.updated = 0.0
        self.dirty = False
        self.condition = threading.Condition(self.lock)
        self.next_alignment = {}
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
            now = time.time()
            candidates = [robot_id for robot_id in grids if robot_id != self.anchor and
                          robot_id not in transforms and self.anchor in grids and
                          now >= self.next_alignment.get(robot_id, 0.0)]
            if candidates:
                robot_id = candidates[0]
                result = self._estimate(robot_id, grids)
                with self.lock:
                    self.next_alignment[robot_id] = time.time() + retry
                    current = self.grids.get(robot_id)
                    if current is not None and current['session_id'] == grids[robot_id]['session_id']:
                        if result is None:
                            self.transform_info[robot_id] = {
                                'status': 'unaligned', 'automatic': True, 'score': 0.0}
                        else:
                            self.transforms[robot_id] = result.pop('matrix')
                            result['status'] = 'aligned'
                            self.transform_info[robot_id] = result
                    transforms = dict(self.transforms)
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
                self.updated = time.time()

    def status(self):
        with self.lock:
            robots = {}
            for robot_id, grid in self.grids.items():
                transform = self.transform_info.get(robot_id, {'status': 'unaligned'})
                transform = dict(transform)
                if robot_id in self.transforms:
                    transform['matrix'] = self.transforms[robot_id].tolist()
                robots[robot_id] = {'session_id': grid['session_id'], 'revision': grid['revision'],
                                    'received': grid.get('received', 0.0), 'transform': transform}
            return {'anchor_robot': self.anchor, 'revision': self.revision, 'updated': self.updated,
                    'robots': robots}


class Handler(BaseHTTPRequestHandler):
    server_version = 'JetHexaSharedMap/1'

    def log_message(self, fmt, *args):
        print('%s - %s' % (self.address_string(), fmt % args), flush=True)

    def _authorized(self):
        return self.headers.get('X-Shared-Map-Token', '') == self.server.token

    def _json(self, status, value):
        body = json.dumps(value, separators=(',', ':')).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        if not self._authorized():
            return self._json(403, {'error': 'forbidden'})
        if self.path != '/v1/map':
            return self._json(404, {'error': 'not found'})
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if length <= 0 or length > self.server.max_request_bytes:
                raise ValueError('invalid request size')
            grid = loads_grid(self.rfile.read(length))
            if grid['robot_id'] not in self.server.allowed_robots:
                raise ValueError('robot is not allowed')
            grid['received'] = time.time()
            self.server.state.update(grid)
            self._json(202, {'accepted': True, 'revision': self.server.state.revision})
        except Exception as exc:
            self._json(400, {'error': str(exc)})

    def do_GET(self):
        if not self._authorized():
            return self._json(403, {'error': 'forbidden'})
        if self.path == '/v1/status':
            return self._json(200, self.server.state.status())
        if self.path == '/v1/shared_map':
            with self.server.state.lock:
                shared = self.server.state.shared
            if shared is None:
                return self._json(404, {'error': 'no shared map yet'})
            return self._json(200, shared)
        self._json(404, {'error': 'not found'})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    args = parser.parse_args()
    with open(args.config, 'r') as stream:
        config = yaml.safe_load(stream)
    with open(config['token_file'], 'r') as stream:
        token = stream.read().strip()
    if len(token) < 24:
        raise ValueError('shared-map token is missing or too short')
    state = SharedState(config)
    server = ThreadingHTTPServer((config.get('bind', '0.0.0.0'), int(config.get('port', 8765))), Handler)
    server.state = state
    server.token = token
    server.allowed_robots = set(config['allowed_robots'])
    server.max_request_bytes = int(config.get('max_request_bytes', 12000000))
    print('shared-map coordinator listening on {}:{}'.format(*server.server_address), flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
