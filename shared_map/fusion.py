from __future__ import absolute_import

import math

import cv2
import numpy as np


def identity_transform():
    return np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=np.float64)


def configured_transform(values):
    x = float(values.get('x', 0.0))
    y = float(values.get('y', 0.0))
    yaw = math.radians(float(values.get('yaw_deg', 0.0)))
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, x], [s, c, y]], dtype=np.float64)


def transform_points(transform, points):
    return np.dot(points, transform[:, :2].T) + transform[:, 2]


def _grid_array(grid):
    return np.asarray(grid['data'], dtype=np.int16).reshape(int(grid['height']), int(grid['width']))


def _occupied_crop(grid):
    cells = _grid_array(grid)
    occupied = cells >= 65
    ys, xs = np.nonzero(occupied)
    if len(xs) < 30:
        return None
    pad = 3
    x0, x1 = max(0, int(xs.min()) - pad), min(cells.shape[1], int(xs.max()) + pad + 1)
    y0, y1 = max(0, int(ys.min()) - pad), min(cells.shape[0], int(ys.max()) + pad + 1)
    return occupied[y0:y1, x0:x1].astype(np.uint8), (x0, y0)


def _rotate_expanded(image, angle):
    height, width = image.shape
    center = (0.5 * (width - 1), 0.5 * (height - 1))
    matrix = cv2.getRotationMatrix2D(center, float(angle), 1.0)
    c, s = abs(matrix[0, 0]), abs(matrix[0, 1])
    out_w = max(1, int(math.ceil(height * s + width * c)))
    out_h = max(1, int(math.ceil(height * c + width * s)))
    matrix[0, 2] += 0.5 * (out_w - 1) - center[0]
    matrix[1, 2] += 0.5 * (out_h - 1) - center[1]
    rotated = cv2.warpAffine(image, matrix, (out_w, out_h), flags=cv2.INTER_NEAREST,
                             borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    return rotated, matrix


def _candidate(reference, moving, angle):
    original_count = max(1, int((moving > 0).sum()))
    rotated, rotation = _rotate_expanded(moving, angle)
    rh, rw = reference.shape
    mh, mw = rotated.shape
    pad = max(mh, mw) + 4
    canvas = np.zeros((rh + 2 * pad, rw + 2 * pad), dtype=np.uint8)
    canvas[pad:pad + rh, pad:pad + rw] = reference
    tolerant = cv2.dilate(canvas, np.ones((3, 3), np.uint8))
    result = cv2.matchTemplate(tolerant.astype(np.float32), rotated.astype(np.float32), cv2.TM_CCORR_NORMED)
    _, correlation, _, location = cv2.minMaxLoc(result)
    x, y = location
    region = tolerant[y:y + mh, x:x + mw]
    hits = int(np.logical_and(region > 0, rotated > 0).sum())
    count = int((rotated > 0).sum())
    coverage = float(hits) / max(1, count)
    # Some OpenCV rotations can clip edge pixels at exactly 90/180 degrees. A
    # clipped fragment must not outscore the complete shape merely because that
    # fragment correlates well with one wall.
    retention = min(1.0, float(count) / original_count)
    score = (0.7 * coverage + 0.3 * float(correlation)) * retention
    affine = rotation.copy()
    affine[:, 2] += np.array([x - pad, y - pad], dtype=np.float64)
    return score, hits, affine


def estimate_transform(reference_grid, moving_grid, yaw_step_deg=5.0, min_score=0.52,
                       min_overlap_cells=35):
    """Estimate moving-map coordinates in the reference-map frame.

    The returned affine transform is metric and maps [x, y] in moving map coordinates
    into the reference map coordinates. A weak or ambiguous match returns None.
    """
    reference_crop = _occupied_crop(reference_grid)
    moving_crop = _occupied_crop(moving_grid)
    if reference_crop is None or moving_crop is None:
        return None
    reference, (ref_x0, ref_y0) = reference_crop
    moving, (mov_x0, mov_y0) = moving_crop
    ref_res, mov_res = float(reference_grid['resolution']), float(moving_grid['resolution'])
    if abs(mov_res - ref_res) > 1e-6:
        scale = mov_res / ref_res
        moving = cv2.resize(moving, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)

    candidates = []
    angle = -180.0
    while angle < 180.0:
        score, hits, affine = _candidate(reference, moving, angle)
        candidates.append((score, hits, angle, affine))
        angle += float(yaw_step_deg)
    candidates.sort(key=lambda item: item[0], reverse=True)
    coarse = candidates[0]
    refined = []
    angle = coarse[2] - float(yaw_step_deg)
    while angle <= coarse[2] + float(yaw_step_deg) + 1e-6:
        refined.append((_candidate(reference, moving, angle), angle))
        angle += 1.0
    score_data, best_angle = max(refined, key=lambda item: item[0][0])
    score, hits, affine = score_data
    second = next((item for item in candidates if abs(item[2] - coarse[2]) >= 15.0), None)
    ambiguous = second is not None and second[0] >= score * 0.97
    if score < float(min_score) or hits < int(min_overlap_cells) or ambiguous:
        return None

    # affine currently maps moving-crop cells (resampled to ref resolution) to reference-crop cells.
    affine[:, 2] += np.array([ref_x0, ref_y0], dtype=np.float64)
    scaled_mov_offset = np.array([mov_x0 * mov_res / ref_res, mov_y0 * mov_res / ref_res])
    affine[:, 2] -= np.dot(affine[:, :2], scaled_mov_offset)
    src_origin = np.array([moving_grid['origin_x'], moving_grid['origin_y']], dtype=np.float64)
    ref_origin = np.array([reference_grid['origin_x'], reference_grid['origin_y']], dtype=np.float64)
    metric = np.zeros((2, 3), dtype=np.float64)
    metric[:, :2] = affine[:, :2]
    metric[:, 2] = ref_origin + ref_res * affine[:, 2] - np.dot(metric[:, :2], src_origin)
    return {'matrix': metric, 'score': float(score), 'overlap_cells': int(hits),
            'yaw_deg': float(best_angle), 'automatic': True}


def _corners(grid):
    ox, oy = float(grid['origin_x']), float(grid['origin_y'])
    width = float(grid['width']) * float(grid['resolution'])
    height = float(grid['height']) * float(grid['resolution'])
    return np.array([[ox, oy], [ox + width, oy], [ox, oy + height], [ox + width, oy + height]])


def fuse_grids(grids, transforms, resolution=0.05, max_cells=4000000):
    active = [(robot_id, grid, transforms[robot_id]) for robot_id, grid in grids.items()
              if robot_id in transforms]
    if not active:
        return None
    all_corners = np.vstack([transform_points(transform, _corners(grid))
                             for _, grid, transform in active])
    minimum = np.floor(all_corners.min(axis=0) / resolution) * resolution
    maximum = np.ceil(all_corners.max(axis=0) / resolution) * resolution
    width, height = np.maximum(1, np.ceil((maximum - minimum) / resolution).astype(int))
    if int(width) * int(height) > int(max_cells):
        raise ValueError('fused map would exceed configured cell limit')
    evidence = np.zeros((height, width), dtype=np.float32)
    observed = np.zeros((height, width), dtype=np.uint16)
    occupied_votes = np.zeros((height, width), dtype=np.uint16)

    for _, grid, transform in active:
        cells = _grid_array(grid)
        ys, xs = np.nonzero(cells >= 0)
        if not len(xs):
            continue
        local = np.column_stack((float(grid['origin_x']) + (xs + 0.5) * float(grid['resolution']),
                                 float(grid['origin_y']) + (ys + 0.5) * float(grid['resolution'])))
        shared = transform_points(transform, local)
        ox = np.floor((shared[:, 0] - minimum[0]) / resolution).astype(np.int32)
        oy = np.floor((shared[:, 1] - minimum[1]) / resolution).astype(np.int32)
        valid = (ox >= 0) & (ox < width) & (oy >= 0) & (oy < height)
        ox, oy, values = ox[valid], oy[valid], cells[ys[valid], xs[valid]]
        occ = values >= 65
        delta = np.where(occ, 2.0, -0.65).astype(np.float32)
        np.add.at(evidence, (oy, ox), delta)
        np.add.at(observed, (oy, ox), 1)
        np.add.at(occupied_votes, (oy[occ], ox[occ]), 1)

    output = np.full((height, width), -1, dtype=np.int8)
    output[(observed > 0) & (evidence <= -0.4) & (occupied_votes == 0)] = 0
    output[(occupied_votes > 0) & (evidence >= 1.0)] = 100
    return {'width': int(width), 'height': int(height), 'resolution': float(resolution),
            'origin_x': float(minimum[0]), 'origin_y': float(minimum[1]), 'origin_yaw': 0.0,
            'data': output.ravel().tolist()}
