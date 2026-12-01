import os
import sys
import threading
import time
import unittest

try:
    from urllib.request import Request, urlopen
except ImportError:
    from urllib2 import Request, urlopen

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from coordinator import Handler, SharedState, ThreadingHTTPServer, render_grid_png


class CoordinatorTests(unittest.TestCase):
    def test_map_upload_returns_before_background_fusion(self):
        config = {'anchor_robot': 'r1', 'allowed_robots': ['r1'], 'resolution': 0.05,
                  'max_cells': 100000, 'alignment': {'retry_period': 300.0}}
        state = SharedState(config)
        cells = np.zeros((60, 60), dtype=np.int8)
        grid = {'robot_id': 'r1', 'session_id': 's1', 'revision': 1,
                'width': 60, 'height': 60, 'resolution': 0.05,
                'origin_x': 0.0, 'origin_y': 0.0, 'origin_yaw': 0.0,
                'data': cells.ravel().tolist()}

        started = time.time()
        state.update(grid)
        self.assertLess(time.time() - started, 0.1)

        deadline = time.time() + 2.0
        while state.revision == 0 and time.time() < deadline:
            time.sleep(0.01)
        self.assertEqual(1, state.revision)

    def test_slow_alignment_does_not_block_anchor_fusion(self):
        config = {'anchor_robot': 'r1', 'allowed_robots': ['r1', 'r2'],
                  'resolution': 0.05, 'max_cells': 100000,
                  'alignment': {'retry_period': 300.0}}
        state = SharedState(config)
        release = threading.Event()
        def slow_estimate(robot_id, grids):
            release.wait(2.0)
            return None
        state._estimate = slow_estimate
        cells = np.zeros((30, 30), dtype=np.int8)

        def grid(robot_id):
            return {'robot_id': robot_id, 'session_id': robot_id + '-session', 'revision': 1,
                    'width': 30, 'height': 30, 'resolution': 0.05,
                    'origin_x': 0.0, 'origin_y': 0.0, 'origin_yaw': 0.0,
                    'data': cells.ravel().tolist()}

        try:
            state.update(grid('r2'))
            state.update(grid('r1'))
            deadline = time.time() + 0.75
            while state.revision == 0 and time.time() < deadline:
                time.sleep(0.01)
            self.assertGreater(state.revision, 0)
        finally:
            release.set()

    def test_map_preview_is_png(self):
        grid = {'width': 2, 'height': 2, 'data': [-1, 0, 49, 100]}
        preview = render_grid_png(grid)
        self.assertTrue(preview.startswith(b'\x89PNG\r\n\x1a\n'))
        self.assertIn(b'IHDR', preview)
        self.assertTrue(preview.endswith(b'IEND\xaeB`\x82'))

    def test_robot_pose_is_transformed_into_shared_frame(self):
        config = {'anchor_robot': 'r1', 'allowed_robots': ['r1', 'r2'],
                  'manual_transforms': {'r2': {'x': 2.0, 'y': 3.0, 'yaw_deg': 90.0}},
                  'alignment': {'retry_period': 300.0}}
        state = SharedState(config)
        with state.lock:
            state.grids['r2'] = {'session_id': 's2', 'revision': 4, 'received': 10.0}
        state.update_pose({'robot_id': 'r2', 'session_id': 's2', 'stamp': 11.0,
                           'received': 12.0, 'x': 1.0, 'y': 0.0, 'yaw': 0.25})
        pose = state.status()['robots']['r2']['pose']
        self.assertAlmostEqual(2.0, pose['x'], places=6)
        self.assertAlmostEqual(4.0, pose['y'], places=6)
        self.assertAlmostEqual(0.25 + np.pi / 2.0, pose['yaw'], places=6)

    def test_web_ui_and_map_status_are_public(self):
        config = {'anchor_robot': 'r1', 'allowed_robots': ['r1'], 'resolution': 0.05,
                  'max_cells': 100000, 'alignment': {'retry_period': 300.0}}
        server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        server.state = SharedState(config)
        server.allowed_robots = {'r1'}
        server.max_request_bytes = 100000
        server.ui_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'web')
        thread = threading.Thread(target=server.serve_forever)
        thread.daemon = True
        thread.start()
        base = 'http://127.0.0.1:{}'.format(server.server_port)
        try:
            page = urlopen(base + '/', timeout=2)
            self.assertEqual('text/html', page.headers.get_content_type())
            self.assertIn(b'Shared Map Monitor', page.read())
            request = Request(base + '/v1/status')
            self.assertEqual(200, urlopen(request, timeout=2).getcode())
        finally:
            server.shutdown()
            server.server_close()


if __name__ == '__main__':
    unittest.main()
