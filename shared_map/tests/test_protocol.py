import unittest

from shared_map.protocol import pack_grid, unpack_grid


class ProtocolTests(unittest.TestCase):
    def test_signed_occupancy_values_round_trip(self):
        grid = {'robot_id': 'r1', 'session_id': 's1', 'revision': 1, 'width': 3, 'height': 2,
                'resolution': 0.05, 'origin_x': -1.0, 'origin_y': 2.0, 'origin_yaw': 0.0,
                'data': [-1, 0, 100, 50, -1, 0]}
        self.assertEqual(grid, unpack_grid(pack_grid(grid)))

    def test_rotated_grid_origin_is_rejected(self):
        grid = {'robot_id': 'r1', 'session_id': 's1', 'revision': 1, 'width': 1, 'height': 1,
                'resolution': 0.05, 'origin_x': 0.0, 'origin_y': 0.0, 'origin_yaw': 0.1,
                'data': [0]}
        with self.assertRaisesRegex(ValueError, 'rotated'):
            pack_grid(grid)


if __name__ == '__main__':
    unittest.main()
