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

import json
import math
import os

from mocap_server.metrics_core import compute_camera_pose_errors
from mocap_server.metrics_core import compute_frame_metrics
from mocap_server.metrics_core import MetricsRecorder
from mocap_server.metrics_core import RollingPerformanceTracker
from mocap_server.pointcloud_utils import pack_xyz_cloud
from mocap_server.pointcloud_utils import unpack_xyz_cloud


def test_frame_metrics_exact_match_permuted():
    gt = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)]
    det = [(0.0, 1.01, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]
    stats = compute_frame_metrics(det, gt, max_match_distance_m=0.1)

    assert stats['matched_markers'] == 3
    assert stats['detection_rate'] == 1.0
    assert stats['precision'] == 1.0
    assert math.isclose(stats['max_error_m'], 0.01, rel_tol=1e-5)
    assert math.isclose(stats['mae_m'], 0.01 / 3.0, rel_tol=1e-5)


def test_frame_metrics_with_ghost_and_miss():
    gt = [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0)]
    det = [(0.0, 0.0, 0.0), (5.0, 5.0, 5.0)]
    stats = compute_frame_metrics(det, gt, max_match_distance_m=0.2)

    assert stats['matched_markers'] == 1
    assert stats['detection_rate'] == 0.5
    assert stats['precision'] == 0.5
    assert stats['rmse_m'] == 0.0


def test_camera_pose_errors():
    est = [((1.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))]
    angle = math.radians(10.0)
    gt = [((1.05, 0.0, 0.0), (0.0, 0.0, math.sin(angle / 2.0), math.cos(angle / 2.0)))]
    trans_err, rot_err = compute_camera_pose_errors(est, gt)

    assert math.isclose(trans_err, 0.05, rel_tol=1e-5)
    assert math.isclose(rot_err, 10.0, rel_tol=1e-4)


def test_rolling_performance_tracker():
    tracker = RollingPerformanceTracker(window_size=10)
    lat1, fps1, jit1 = tracker.update(1.020, 1.000)
    lat2, fps2, jit2 = tracker.update(1.053333, 1.033333)

    assert math.isclose(lat1, 20.0, rel_tol=1e-3)
    assert fps1 == 0.0
    assert jit1 == 0.0
    assert math.isclose(lat2, 20.0, rel_tol=1e-3)
    assert math.isclose(fps2, 30.0, rel_tol=1e-2)
    assert math.isclose(jit2, 0.0, abs_tol=1e-3)


def test_metrics_recorder_export(tmp_path):
    recorder = MetricsRecorder()
    recorder.append(
        {
            'stamp_s': 1.0,
            'active_cameras': 4,
            'detected_markers': 3,
            'ground_truth_markers': 3,
            'matched_markers': 3,
            'rmse_m': 0.005,
            'mae_m': 0.004,
            'max_error_m': 0.008,
            'detection_rate': 1.0,
            'precision': 1.0,
            'end_to_end_latency_ms': 12.5,
            'effective_fps': 30.0,
            'jitter_ms': 0.8,
            'mean_reprojection_error_px': 0.3,
            'mean_camera_translation_error_m': 0.002,
            'mean_camera_rotation_error_deg': 0.1,
        }
    )
    csv_path, json_path = recorder.export(str(tmp_path), prefix='bench')
    assert os.path.isfile(csv_path)
    assert os.path.isfile(json_path)
    with open(json_path, 'r', encoding='utf-8') as f:
        summary = json.load(f)
    assert summary['samples'] == 1
    assert math.isclose(summary['rmse_m']['mean'], 0.005, rel_tol=1e-5)


def test_pointcloud_pack_unpack_roundtrip():
    pts = [(0.1, -0.2, 1.5), (2.0, 3.0, 4.0)]
    reproj = [0.25, 0.75]
    views = [4, 3]
    raw, step = pack_xyz_cloud(pts, reprojection_errors=reproj, num_views=views)
    assert step == 20
    decoded_pts, decoded_reproj = unpack_xyz_cloud(
        raw, step, len(pts), offsets=(0, 4, 8), reproj_offset=12
    )
    assert len(decoded_pts) == 2
    assert math.isclose(decoded_pts[0][2], 1.5, rel_tol=1e-5)
    assert math.isclose(decoded_reproj[1], 0.75, rel_tol=1e-5)


def test_metrics_recorder_bounded_rows():
    recorder = MetricsRecorder(max_rows=5)
    for i in range(12):
        recorder.append({'stamp_s': float(i), 'rmse_m': float(i)})
    summary = recorder.summary()
    assert summary['samples'] == 5
    assert math.isclose(summary['rmse_m']['mean'], 9.0, rel_tol=1e-5)


def test_triangulator_bounded_memory():
    import numpy as np
    from virtualmocap.vision.triangulator import Triangulator

    class _DummyMultipleView:
        n_cameras = 2

        @staticmethod
        def multivision_triangulation_logic(*_args, **_kwargs):
            return np.full((3, 1), np.nan)

    tri = Triangulator(_DummyMultipleView(), log_blobs=False, max_queue_size=3)
    for idx in range(10):
        tri.multivision_triangulation_pipeline(
            reference=0,
            frame_idx=idx,
            blobs_reference=np.array([[10.0, 20.0]], dtype=np.float32),
        )
    assert len(tri.blobs_lists[0]) == 0
    assert len(tri.blobs_queues[0]) <= 3
