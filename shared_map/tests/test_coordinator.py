import os
import sys
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from coordinator import SharedState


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


if __name__ == '__main__':
    unittest.main()
