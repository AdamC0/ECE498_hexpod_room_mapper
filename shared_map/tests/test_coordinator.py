import os
import sys
import threading
import time
import unittest

try:
    from urllib.error import HTTPError
    from urllib.request import Request, urlopen
except ImportError:
    from urllib2 import HTTPError, Request, urlopen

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

    def test_map_preview_is_png(self):
        grid = {'width': 2, 'height': 2, 'data': [-1, 0, 49, 100]}
        preview = render_grid_png(grid)
        self.assertTrue(preview.startswith(b'\x89PNG\r\n\x1a\n'))
        self.assertIn(b'IHDR', preview)
        self.assertTrue(preview.endswith(b'IEND\xaeB`\x82'))

    def test_web_ui_is_public_but_map_data_stays_authenticated(self):
        config = {'anchor_robot': 'r1', 'allowed_robots': ['r1'], 'resolution': 0.05,
                  'max_cells': 100000, 'alignment': {'retry_period': 300.0}}
        server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        server.state = SharedState(config)
        server.token = 'test-token-longer-than-twenty-four-characters'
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
            with self.assertRaises(HTTPError) as denied:
                urlopen(base + '/v1/status', timeout=2)
            self.assertEqual(403, denied.exception.code)
            denied.exception.close()
            request = Request(base + '/v1/status', headers={
                'X-Shared-Map-Token': server.token})
            self.assertEqual(200, urlopen(request, timeout=2).getcode())
        finally:
            server.shutdown()
            server.server_close()


if __name__ == '__main__':
    unittest.main()
