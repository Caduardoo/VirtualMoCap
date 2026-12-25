# Copyright 2026 Eduardo Carvalho
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from collections import deque
import csv
import json
import math
import os


def _hungarian_min_cost(cost_matrix):
    n_rows = len(cost_matrix)
    n_cols = len(cost_matrix[0]) if n_rows else 0
    if n_rows == 0 or n_cols == 0:
        return []

    transposed = n_rows > n_cols
    if transposed:
        mat = [[cost_matrix[r][c] for r in range(n_rows)] for c in range(n_cols)]
        n_rows, n_cols = n_cols, n_rows
    else:
        mat = cost_matrix

    u = [0.0] * (n_rows + 1)
    v = [0.0] * (n_cols + 1)
    p = [0] * (n_cols + 1)
    way = [0] * (n_cols + 1)

    for i in range(1, n_rows + 1):
        p[0] = i
        j0 = 0
        minv = [float('inf')] * (n_cols + 1)
        used = [False] * (n_cols + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = float('inf')
            j1 = 0
            for j in range(1, n_cols + 1):
                if not used[j]:
                    cur = mat[i0 - 1][j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(n_cols + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break

    pairs = []
    for j in range(1, n_cols + 1):
        if p[j] != 0:
            row, col = p[j] - 1, j - 1
            pairs.append((col, row) if transposed else (row, col))
    return pairs


def _euclidean(a, b):
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def compute_frame_metrics(detected_xyz, gt_xyz, max_match_distance_m=0.5):
    n_det = len(detected_xyz)
    n_gt = len(gt_xyz)
    if n_det == 0 or n_gt == 0:
        return {
            'detected_markers': n_det,
            'ground_truth_markers': n_gt,
            'matched_markers': 0,
            'rmse_m': float('nan'),
            'mae_m': float('nan'),
            'max_error_m': float('nan'),
            'detection_rate': 0.0,
            'precision': 0.0,
        }

    cost = [[_euclidean(d, g) for g in gt_xyz] for d in detected_xyz]
    pairs = _hungarian_min_cost(cost)
    matched_errors = [cost[r][c] for r, c in pairs if cost[r][c] <= max_match_distance_m]

    n_matched = len(matched_errors)
    if n_matched == 0:
        return {
            'detected_markers': n_det,
            'ground_truth_markers': n_gt,
            'matched_markers': 0,
            'rmse_m': float('nan'),
            'mae_m': float('nan'),
            'max_error_m': float('nan'),
            'detection_rate': 0.0,
            'precision': 0.0,
        }

    rmse = math.sqrt(sum(e * e for e in matched_errors) / n_matched)
    mae = sum(matched_errors) / n_matched
    max_err = max(matched_errors)
    return {
        'detected_markers': n_det,
        'ground_truth_markers': n_gt,
        'matched_markers': n_matched,
        'rmse_m': rmse,
        'mae_m': mae,
        'max_error_m': max_err,
        'detection_rate': n_matched / n_gt,
        'precision': n_matched / n_det,
    }


def _quat_to_rot_matrix(q):
    x, y, z, w = q
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ]


def compute_camera_pose_errors(estimated_poses, gt_poses):
    count = min(len(estimated_poses), len(gt_poses))
    if count == 0:
        return float('nan'), float('nan')

    trans_errors = []
    rot_errors_deg = []
    for idx in range(count):
        est_pos, est_quat = estimated_poses[idx]
        gt_pos, gt_quat = gt_poses[idx]
        trans_errors.append(_euclidean(est_pos, gt_pos))

        r_est = _quat_to_rot_matrix(est_quat)
        r_gt = _quat_to_rot_matrix(gt_quat)
        trace = sum(r_est[k][i] * r_gt[k][i] for i in range(3) for k in range(3))
        cos_angle = max(-1.0, min(1.0, (trace - 1.0) * 0.5))
        rot_errors_deg.append(math.degrees(math.acos(cos_angle)))

    return sum(trans_errors) / count, sum(rot_errors_deg) / count


class RollingPerformanceTracker:

    def __init__(self, window_size=100):
        self._intervals = deque(maxlen=window_size)
        self._last_time_s = None

    def update(self, arrival_time_s, stamp_time_s):
        latency_ms = max(0.0, (arrival_time_s - stamp_time_s) * 1000.0)
        if self._last_time_s is not None:
            dt = arrival_time_s - self._last_time_s
            if dt > 0.0:
                self._intervals.append(dt)
        self._last_time_s = arrival_time_s

        if not self._intervals:
            return latency_ms, 0.0, 0.0

        mean_dt = sum(self._intervals) / len(self._intervals)
        fps = 1.0 / mean_dt if mean_dt > 0.0 else 0.0
        variance = sum((dt - mean_dt) ** 2 for dt in self._intervals) / len(self._intervals)
        jitter_ms = math.sqrt(variance) * 1000.0
        return latency_ms, fps, jitter_ms

    def reset(self):
        self._intervals.clear()
        self._last_time_s = None


class MetricsRecorder:

    FIELDNAMES = [
        'stamp_s',
        'active_cameras',
        'detected_markers',
        'ground_truth_markers',
        'matched_markers',
        'rmse_m',
        'mae_m',
        'max_error_m',
        'detection_rate',
        'precision',
        'end_to_end_latency_ms',
        'effective_fps',
        'jitter_ms',
        'mean_reprojection_error_px',
        'mean_camera_translation_error_m',
        'mean_camera_rotation_error_deg',
    ]

    def __init__(self, max_rows=10000):
        maxlen = max_rows if (max_rows is not None and max_rows > 0) else None
        self._rows = deque(maxlen=maxlen)

    def append(self, row):
        self._rows.append(dict(row))

    def clear(self):
        self._rows.clear()

    def summary(self):
        if not self._rows:
            return {'samples': 0}

        stats = {'samples': len(self._rows)}
        numeric_keys = [
            'rmse_m',
            'mae_m',
            'max_error_m',
            'detection_rate',
            'precision',
            'end_to_end_latency_ms',
            'effective_fps',
            'jitter_ms',
            'mean_reprojection_error_px',
            'mean_camera_translation_error_m',
            'mean_camera_rotation_error_deg',
        ]
        for key in numeric_keys:
            vals = sorted(
                float(r[key])
                for r in self._rows
                if key in r and not math.isnan(float(r[key]))
            )
            if not vals:
                continue
            p95_idx = min(len(vals) - 1, int(0.95 * (len(vals) - 1)))
            stats[key] = {
                'mean': sum(vals) / len(vals),
                'median': vals[len(vals) // 2],
                'p95': vals[p95_idx],
                'max': vals[-1],
            }
        return stats

    def export(self, output_dir, prefix='arena_metrics'):
        os.makedirs(output_dir, exist_ok=True)
        csv_path = os.path.join(output_dir, f'{prefix}.csv')
        json_path = os.path.join(output_dir, f'{prefix}_summary.json')

        with open(csv_path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=self.FIELDNAMES)
            writer.writeheader()
            for row in self._rows:
                writer.writerow({k: row.get(k, '') for k in self.FIELDNAMES})

        with open(json_path, 'w', encoding='utf-8') as f:
            json.dump(self.summary(), f, indent=2)

        return csv_path, json_path
