import unittest

import numpy as np

from shared_map.fusion import estimate_transform, fuse_grids, identity_transform


def grid(robot_id, cells, origin=(0.0, 0.0), resolution=0.05):
    cells = np.asarray(cells, dtype=np.int8)
    return {'robot_id': robot_id, 'session_id': 's', 'revision': 1,
            'width': cells.shape[1], 'height': cells.shape[0], 'resolution': resolution,
            'origin_x': origin[0], 'origin_y': origin[1], 'origin_yaw': 0.0,
            'data': cells.ravel().tolist()}


class FusionTests(unittest.TestCase):
    def test_manual_transform_fuses_without_erasing_occupied_cells(self):
        first = np.full((20, 20), -1, np.int8)
        first[3:17, 4] = 100
        first[3:17, 5:15] = 0
        second = np.full((20, 20), -1, np.int8)
        second[3:17, 4] = 100
        second[3:17, 5:15] = 0
        grids = {'r1': grid('r1', first), 'r2': grid('r2', second, origin=(1.0, 0.0))}
        transform = np.array([[1.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
        fused = fuse_grids(grids, {'r1': identity_transform(), 'r2': transform})
        result = np.asarray(fused['data']).reshape(fused['height'], fused['width'])
        self.assertGreaterEqual(int((result == 100).sum()), 14)
        self.assertEqual(0, int(((result == 0) & (np.indices(result.shape)[1] == 4)).sum()))

    def test_automatic_alignment_accepts_a_distinctive_overlapping_shape(self):
        first = np.full((80, 80), -1, np.int8)
        first[10:65, 12] = 100
        first[64, 12:58] = 100
        first[25:55, 45] = 100
        second = np.full((80, 80), -1, np.int8)
        second[10:65, 12] = 100
        second[64, 12:58] = 100
        second[25:55, 45] = 100
        result = estimate_transform(grid('r1', first), grid('r2', second, origin=(1.5, -0.5)),
                                    yaw_step_deg=10.0, min_score=0.45, min_overlap_cells=40)
        self.assertIsNotNone(result)
        mapped_origin = np.dot(result['matrix'][:, :2], np.array([1.5, -0.5])) + result['matrix'][:, 2]
        self.assertLess(float(np.linalg.norm(mapped_origin)), 0.15)

    def test_automatic_alignment_rejects_insufficient_geometry(self):
        cells = np.full((20, 20), -1, np.int8)
        cells[5:10, 5] = 100
        self.assertIsNone(estimate_transform(grid('r1', cells), grid('r2', cells)))


if __name__ == '__main__':
    unittest.main()
